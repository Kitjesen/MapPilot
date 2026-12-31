//! PCD voxelizer backed by `lingtu_map_io::pcd`.
//!
//! Delegates header, ASCII, binary (with PCL page padding), and LZF
//! `binary_compressed` parsing to `lingtu_map_io::pcd`, then performs
//! parallel sharded voxelization and sparse noise-cap/speckle filtering.

use std::fmt;
use std::path::Path;
use std::time::UNIX_EPOCH;

use lingtu_map_io::common::LtMapPointXyz;
use lingtu_map_io::pcd::{load_pcd_file, parse_pcd_bytes};

use crate::fast_grid::{fast_map_with_capacity, fast_set_with_capacity, FastHashMap, FastHashSet};
use crate::{LtMlsPoint, SurfaceCell};

const MAX_COORD_ABS: f64 = 100_000.0;
// 21-bit signed coordinate range [-1_048_576, 1_048_575] fits in 63 bits with
// exact lexicographic `(x, y, z)` sort order and leaves `u64::MAX` as sentinel.
const PACK_BIAS: i64 = 1 << 20;
const PACK_MASK: u64 = (1 << 21) - 1;
const PARALLEL_POINT_THRESHOLD: usize = 100_000;
const SHARD_SAMPLE_TARGET: usize = 2048;
const MAX_PCD_THREADS: usize = 8;

#[inline]
fn pack_coord_limit(resolution: f64) -> f64 {
    (((PACK_BIAS - 4) as f64) * resolution).min(MAX_COORD_ABS)
}

#[inline]
fn pack_cell(cx: i32, cy: i32, cz: i32) -> u64 {
    let ux = (i64::from(cx) + PACK_BIAS) as u64;
    let uy = (i64::from(cy) + PACK_BIAS) as u64;
    let uz = (i64::from(cz) + PACK_BIAS) as u64;
    (ux << 42) | (uy << 21) | uz
}

#[inline]
fn unpack_cell(key: u64) -> SurfaceCell {
    let cx = (((key >> 42) & PACK_MASK) as i64 - PACK_BIAS) as i32;
    let cy = (((key >> 21) & PACK_MASK) as i64 - PACK_BIAS) as i32;
    let cz = ((key & PACK_MASK) as i64 - PACK_BIAS) as i32;
    SurfaceCell::new(cx, cy, cz)
}

#[inline]
fn pack_xy_hi(
    x: f64,
    y: f64,
    z: f64,
    resolution: f64,
    pack_limit: f64,
    overflowed: &mut bool,
) -> Option<u64> {
    if !(x.is_finite()
        && y.is_finite()
        && z.is_finite()
        && x.abs() < pack_limit
        && y.abs() < pack_limit
        && z.abs() < pack_limit)
    {
        if x.is_finite()
            && y.is_finite()
            && z.is_finite()
            && x.abs() < MAX_COORD_ABS
            && y.abs() < MAX_COORD_ABS
            && z.abs() < MAX_COORD_ABS
        {
            *overflowed = true;
        }
        return None;
    }
    let cx = (x / resolution).floor() as i32;
    let cy = (y / resolution).floor() as i32;
    let ux = (i64::from(cx) + PACK_BIAS) as u64;
    let uy = (i64::from(cy) + PACK_BIAS) as u64;
    Some((ux << 42) | (uy << 21))
}

fn select_xy_pivots(mut samples: Vec<u64>, num_shards: usize) -> Vec<u64> {
    if num_shards <= 1 || samples.len() < 2 {
        return Vec::new();
    }
    samples.sort_unstable();
    let m = samples.len();
    let mut pivots = Vec::with_capacity(num_shards - 1);
    for s in 1..num_shards {
        pivots.push(samples[s * m / num_shards]);
    }
    pivots.dedup();
    pivots
}

#[inline]
fn shard_index(xy_hi: u64, pivots: &[u64]) -> usize {
    let mut idx = 0usize;
    for &p in pivots {
        idx += usize::from(xy_hi >= p);
    }
    idx
}

fn metric_bounds(point_count: usize, min: [f64; 3], max: [f64; 3]) -> MetricBounds {
    if point_count == 0 {
        MetricBounds::default()
    } else {
        MetricBounds {
            min: LtMlsPoint {
                x: min[0],
                y: min[1],
                z: min[2],
            },
            max: LtMlsPoint {
                x: max[0],
                y: max[1],
                z: max[2],
            },
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PcdError(pub String);

impl fmt::Display for PcdError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for PcdError {}

/// Axis-aligned metric bounding box of the finite points in a PCD map.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MetricBounds {
    pub min: LtMlsPoint,
    pub max: LtMlsPoint,
}

/// Voxelized point cloud and metric bounds produced directly from a PCD file.
#[derive(Clone, Debug, PartialEq)]
pub struct PcdVoxelMap {
    pub occupied: Vec<SurfaceCell>,
    /// Mean observed point Z (meters) inside each voxel, 1:1 aligned with `occupied`.
    pub occupied_z: Vec<f32>,
    /// Minimum observed point Z (meters) inside each voxel, 1:1 aligned with `occupied`.
    pub occupied_min_z: Vec<f32>,
    /// Maximum observed point Z (meters) inside each voxel, 1:1 aligned with `occupied`.
    pub occupied_max_z: Vec<f32>,
    pub bounds: MetricBounds,
    pub point_count: usize,
}

#[derive(Clone, Copy)]
struct VoxelStats {
    count: u32,
    min_z: f32,
    max_z: f32,
    sum_z: f64,
}

impl VoxelStats {
    #[inline]
    fn add_point(&mut self, z: f32) {
        self.count = self.count.saturating_add(1);
        if z < self.min_z {
            self.min_z = z;
        }
        if z > self.max_z {
            self.max_z = z;
        }
        self.sum_z += f64::from(z);
    }

    #[inline]
    fn merge(&mut self, other: Self) {
        self.count = self.count.saturating_add(other.count);
        if other.min_z < self.min_z {
            self.min_z = other.min_z;
        }
        if other.max_z > self.max_z {
            self.max_z = other.max_z;
        }
        self.sum_z += other.sum_z;
    }

    #[inline]
    fn surface_z(self) -> f32 {
        let m = (self.sum_z / f64::from(self.count.max(1))) as f32;
        let m = m.clamp(self.min_z, self.max_z);
        // Flat/noisy floor (`mean - min_z <= 0.035 m`): mean Z suppresses upward spikes.
        // Vertical curb/stair riser meeting a top surface: preserve `max_z` so curbs stay
        // blocked and stair treads do not sink into the riser.
        if m - self.min_z > 0.035 {
            self.max_z
        } else {
            m
        }
    }
}

trait VoxelKey: Copy {
    fn same_col_dz(self, lower: Self) -> Option<i64>;
    fn to_cell(self) -> SurfaceCell;
}

impl VoxelKey for u64 {
    #[inline(always)]
    fn same_col_dz(self, lower: Self) -> Option<i64> {
        ((self >> 21) == (lower >> 21)).then(|| (self - lower) as i64)
    }

    #[inline(always)]
    fn to_cell(self) -> SurfaceCell {
        unpack_cell(self)
    }
}

impl VoxelKey for SurfaceCell {
    #[inline(always)]
    fn same_col_dz(self, lower: Self) -> Option<i64> {
        (self.x == lower.x && self.y == lower.y).then(|| i64::from(self.z) - i64::from(lower.z))
    }

    #[inline(always)]
    fn to_cell(self) -> SurfaceCell {
        self
    }
}

/// Filter Gaussian-tail cap voxels and isolated 1-2pt floating speckles from sorted voxel runs.
/// Preserves >=3pt open-riser stair treads, walls, curbs, and sparse clouds (and >=2pt cells
/// at fine resolutions < 0.18 m where voxel area is 4x smaller).
fn filter_voxel_runs<K: VoxelKey>(
    runs: &[(K, VoxelStats)],
    resolution: f64,
) -> (Vec<SurfaceCell>, Vec<f32>, Vec<f32>, Vec<f32>) {
    let mut occupied = Vec::with_capacity(runs.len());
    let mut occupied_z = Vec::with_capacity(runs.len());
    let mut occupied_min_z = Vec::with_capacity(runs.len());
    let mut occupied_max_z = Vec::with_capacity(runs.len());
    let fine_grid = resolution.is_finite() && resolution > 0.0 && resolution < 0.18;
    let floor_dz_cap = if fine_grid {
        (1.0 / resolution).round().clamp(5.0, 14.0) as i64
    } else {
        5
    };
    let has_dense_floor = |key: K, mut j: usize, min_floor: u32, scaled_pts: u64| -> bool {
        while j > 0 {
            j -= 1;
            let (pk, ps) = runs[j];
            if key.same_col_dz(pk).is_none_or(|dz| dz > floor_dz_cap) {
                break;
            }
            if ps.count >= min_floor && scaled_pts <= u64::from(ps.count) {
                return true;
            }
        }
        false
    };
    for i in 0..runs.len() {
        let (key, stats) = runs[i];
        let count = stats.count;
        let has_below = i > 0 && key.same_col_dz(runs[i - 1].0) == Some(1);
        let has_above = i + 1 < runs.len() && runs[i + 1].0.same_col_dz(key) == Some(1);
        let has_dense_below = has_below
            && if fine_grid {
                count == 1 && runs[i - 1].1.count >= 12
            } else {
                u64::from(count) * 20 < u64::from(runs[i - 1].1.count)
                    || (count <= 2
                        && runs[i - 1].1.count >= 12
                        && u64::from(count) * 10 <= u64::from(runs[i - 1].1.count))
            };
        if has_dense_below && !has_above {
            continue;
        }
        let max_speckle = 2;
        // Drop isolated 1-2pt floating speckles or 1+1pt vertical streaks above a dense floor,
        // keeping >=3pt open-riser stair treads and real overhangs intact.
        let sparse_noise = if count <= max_speckle && !has_below && !has_above {
            has_dense_floor(key, i, if fine_grid { 12 } else { 10 }, u64::from(count) * 8)
        } else if count == 1 {
            if !has_below && has_above && runs[i + 1].1.count == 1 {
                let has_above2 =
                    i + 2 < runs.len() && runs[i + 2].0.same_col_dz(key) == Some(2);
                !has_above2 && has_dense_floor(key, i, 15, 20)
            } else if has_below && !has_above && runs[i - 1].1.count == 1 {
                let has_below2 =
                    i >= 2 && runs[i - 1].0.same_col_dz(runs[i - 2].0) == Some(1);
                !has_below2 && has_dense_floor(key, i - 1, 15, 20)
            } else {
                false
            }
        } else {
            false
        };
        if sparse_noise {
            continue;
        }
        occupied.push(key.to_cell());
        occupied_z.push(stats.surface_z());
        occupied_min_z.push(stats.min_z);
        occupied_max_z.push(stats.max_z);
    }
    (occupied, occupied_z, occupied_min_z, occupied_max_z)
}

struct ShardedPackedAccumulator<'a> {
    resolution: f64,
    pack_limit: f64,
    overflowed: bool,
    pivots: &'a [u64],
    shards: Vec<FastHashMap<u64, VoxelStats>>,
    shard_cap_hint: usize,
    last_key: u64,
    last_stats: VoxelStats,
    min: [f64; 3],
    max: [f64; 3],
    point_count: usize,
}

impl<'a> ShardedPackedAccumulator<'a> {
    fn new(resolution: f64, pivots: &'a [u64], chunk_hint: usize) -> Self {
        let num_shards = pivots.len() + 1;
        let max_cap = (4_000_000 / num_shards).max(64);
        let shard_cap_hint = (chunk_hint / (8 * num_shards)).clamp(64, max_cap);
        Self {
            resolution,
            pack_limit: pack_coord_limit(resolution),
            overflowed: false,
            pivots,
            shards: (0..num_shards).map(|_| FastHashMap::default()).collect(),
            shard_cap_hint,
            last_key: u64::MAX,
            last_stats: VoxelStats {
                count: 0,
                min_z: f32::INFINITY,
                max_z: f32::NEG_INFINITY,
                sum_z: 0.0,
            },
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
            point_count: 0,
        }
    }

    #[inline]
    fn insert_run(&mut self, key: u64, stats: VoxelStats) {
        let s = shard_index(key & !PACK_MASK, self.pivots);
        let map = &mut self.shards[s];
        if map.is_empty() {
            map.reserve(self.shard_cap_hint);
        }
        map.entry(key)
            .and_modify(|e| e.merge(stats))
            .or_insert(stats);
    }

    #[inline]
    fn push(&mut self, x: f64, y: f64, z: f64) -> bool {
        if !(x.is_finite()
            && y.is_finite()
            && z.is_finite()
            && x.abs() < self.pack_limit
            && y.abs() < self.pack_limit
            && z.abs() < self.pack_limit)
        {
            if x.is_finite()
                && y.is_finite()
                && z.is_finite()
                && x.abs() < MAX_COORD_ABS
                && y.abs() < MAX_COORD_ABS
                && z.abs() < MAX_COORD_ABS
            {
                self.overflowed = true;
                return false;
            }
            return true;
        }
        self.point_count += 1;
        self.min[0] = self.min[0].min(x);
        self.min[1] = self.min[1].min(y);
        self.min[2] = self.min[2].min(z);
        self.max[0] = self.max[0].max(x);
        self.max[1] = self.max[1].max(y);
        self.max[2] = self.max[2].max(z);
        // Preserve exact IEEE-754 division indexing.
        let cx = (x / self.resolution).floor() as i32;
        let cy = (y / self.resolution).floor() as i32;
        let cz = (z / self.resolution - 0.5).floor() as i32;
        let key = pack_cell(cx, cy, cz);
        let zf = z as f32;
        if key == self.last_key {
            self.last_stats.add_point(zf);
        } else {
            if self.last_key != u64::MAX {
                self.insert_run(self.last_key, self.last_stats);
            }
            self.last_key = key;
            self.last_stats = VoxelStats {
                count: 1,
                min_z: zf,
                max_z: zf,
                sum_z: f64::from(zf),
            };
        }
        true
    }

    fn flush(&mut self) {
        if self.last_key != u64::MAX {
            let key = self.last_key;
            let stats = self.last_stats;
            self.last_key = u64::MAX;
            self.last_stats = VoxelStats {
                count: 0,
                min_z: f32::INFINITY,
                max_z: f32::NEG_INFINITY,
                sum_z: 0.0,
            };
            self.insert_run(key, stats);
        }
    }
}

fn finish_shard_maps(
    mut maps: Vec<FastHashMap<u64, VoxelStats>>,
    resolution: f64,
) -> (Vec<SurfaceCell>, Vec<f32>, Vec<f32>, Vec<f32>) {
    if maps.is_empty() {
        return (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    }
    let best = maps
        .iter()
        .enumerate()
        .max_by_key(|(_, m)| m.len())
        .map_or(0, |(i, _)| i);
    let mut merged = maps.swap_remove(best);
    for other in maps {
        for (key, stats) in other {
            merged
                .entry(key)
                .and_modify(|e| e.merge(stats))
                .or_insert(stats);
        }
    }
    let mut runs: Vec<(u64, VoxelStats)> = merged.into_iter().collect();
    runs.sort_unstable_by_key(|&(key, _)| key);
    filter_voxel_runs(&runs, resolution)
}

fn finish_sharded_accumulators(
    partials: Vec<ShardedPackedAccumulator<'_>>,
    resolution: f64,
) -> PcdVoxelMap {
    let num_shards = partials.first().map_or(0, |p| p.shards.len());
    let mut by_shard: Vec<Vec<FastHashMap<u64, VoxelStats>>> = (0..num_shards)
        .map(|_| Vec::with_capacity(partials.len()))
        .collect();
    let mut point_count = 0usize;
    let mut min = [f64::INFINITY; 3];
    let mut max = [f64::NEG_INFINITY; 3];
    for mut part in partials {
        part.flush();
        if part.point_count == 0 {
            continue;
        }
        point_count += part.point_count;
        for axis in 0..3 {
            min[axis] = min[axis].min(part.min[axis]);
            max[axis] = max[axis].max(part.max[axis]);
        }
        for (s, map) in part.shards.into_iter().enumerate() {
            if !map.is_empty() {
                by_shard[s].push(map);
            }
        }
    }
    let bounds = metric_bounds(point_count, min, max);
    if point_count == 0 {
        return PcdVoxelMap {
            occupied: Vec::new(),
            occupied_z: Vec::new(),
            occupied_min_z: Vec::new(),
            occupied_max_z: Vec::new(),
            bounds,
            point_count: 0,
        };
    }

    let non_empty_count = by_shard.iter().filter(|v| !v.is_empty()).count();
    let shard_outputs: Vec<(Vec<SurfaceCell>, Vec<f32>, Vec<f32>, Vec<f32>)> =
        if non_empty_count <= 1 {
            by_shard
                .into_iter()
                .filter(|v| !v.is_empty())
                .map(|m| finish_shard_maps(m, resolution))
                .collect()
        } else {
            std::thread::scope(|scope| {
                let mut handles = Vec::with_capacity(non_empty_count);
                for shard_maps in by_shard {
                    if shard_maps.is_empty() {
                        continue;
                    }
                    handles.push(scope.spawn(move || finish_shard_maps(shard_maps, resolution)));
                }
                handles
                    .into_iter()
                    .map(|h| h.join().expect("PCD shard worker panicked"))
                    .collect()
            })
        };

    let (occupied, occupied_z, occupied_min_z, occupied_max_z) = if shard_outputs.len() == 1 {
        shard_outputs.into_iter().next().unwrap()
    } else {
        let total_cells: usize = shard_outputs.iter().map(|(o, _, _, _)| o.len()).sum();
        let mut occupied = Vec::with_capacity(total_cells);
        let mut occupied_z = Vec::with_capacity(total_cells);
        let mut occupied_min_z = Vec::with_capacity(total_cells);
        let mut occupied_max_z = Vec::with_capacity(total_cells);
        for (occ, occ_z, occ_min_z, occ_max_z) in shard_outputs {
            occupied.extend_from_slice(&occ);
            occupied_z.extend_from_slice(&occ_z);
            occupied_min_z.extend_from_slice(&occ_min_z);
            occupied_max_z.extend_from_slice(&occ_max_z);
        }
        (occupied, occupied_z, occupied_min_z, occupied_max_z)
    };
    PcdVoxelMap {
        occupied,
        occupied_z,
        occupied_min_z,
        occupied_max_z,
        bounds,
        point_count,
    }
}

struct VoxelAccumulator {
    resolution: f64,
    counts: FastHashMap<SurfaceCell, VoxelStats>,
    min: [f64; 3],
    max: [f64; 3],
    point_count: usize,
}

impl VoxelAccumulator {
    fn new(resolution: f64, capacity_hint: usize) -> Self {
        Self {
            resolution,
            counts: fast_map_with_capacity((capacity_hint / 8).clamp(64, 4_000_000)),
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
            point_count: 0,
        }
    }

    #[inline]
    fn push(&mut self, x: f64, y: f64, z: f64) {
        if !(x.is_finite()
            && y.is_finite()
            && z.is_finite()
            && x.abs() < MAX_COORD_ABS
            && y.abs() < MAX_COORD_ABS
            && z.abs() < MAX_COORD_ABS)
        {
            return;
        }
        self.point_count += 1;
        self.min[0] = self.min[0].min(x);
        self.min[1] = self.min[1].min(y);
        self.min[2] = self.min[2].min(z);
        self.max[0] = self.max[0].max(x);
        self.max[1] = self.max[1].max(y);
        self.max[2] = self.max[2].max(z);
        // Center each voxel's top surface `(cz + 1) * resolution` on sampled floor height.
        let cell = SurfaceCell::new(
            (x / self.resolution).floor() as i32,
            (y / self.resolution).floor() as i32,
            (z / self.resolution - 0.5).floor() as i32,
        );
        let zf = z as f32;
        self.counts
            .entry(cell)
            .and_modify(|e| e.add_point(zf))
            .or_insert(VoxelStats {
                count: 1,
                min_z: zf,
                max_z: zf,
                sum_z: f64::from(zf),
            });
    }

    fn finish(self) -> PcdVoxelMap {
        let mut runs: Vec<(SurfaceCell, VoxelStats)> = self.counts.into_iter().collect();
        runs.sort_unstable_by_key(|&(cell, _)| cell);
        let (occupied, occupied_z, occupied_min_z, occupied_max_z) =
            filter_voxel_runs(&runs, self.resolution);
        let bounds = metric_bounds(self.point_count, self.min, self.max);
        PcdVoxelMap {
            occupied,
            occupied_z,
            occupied_min_z,
            occupied_max_z,
            bounds,
            point_count: self.point_count,
        }
    }
}

#[inline]
fn try_pack_cell(cx: i32, cy: i32, cz: i32) -> Option<u64> {
    let bx = i64::from(cx).wrapping_add(PACK_BIAS);
    let by = i64::from(cy).wrapping_add(PACK_BIAS);
    let bz = i64::from(cz).wrapping_add(PACK_BIAS);
    let limit = 1_i64 << 21;
    if (bx | by | bz) >= 0 && bx < limit && by < limit && bz < limit {
        Some(((bx as u64) << 42) | ((by as u64) << 21) | (bz as u64))
    } else {
        None
    }
}

#[inline]
fn pack_xy(cx: i32, cy: i32) -> u64 {
    let ux = (i64::from(cx) + PACK_BIAS) as u64;
    let uy = (i64::from(cy) + PACK_BIAS) as u64;
    (ux << 21) | uy
}

#[inline]
fn trajectory_probe_radius(resolution: f64) -> i32 {
    ((0.25 / resolution).floor() as i32).clamp(1, 2)
}

#[inline]
fn has_close_lower_voxel(occupied_z: &[f32], col_start: usize, k: usize) -> bool {
    let zk = occupied_z[k];
    (col_start..k).rev().any(|p| {
        let dz = zk - occupied_z[p];
        (0.05..=0.45).contains(&dz)
    })
}

/// Estimate median sensor height above measured ground returns beneath `trajectory`.
pub(crate) fn estimate_trajectory_sensor_height(
    trajectory: &[[f64; 3]],
    resolution: f64,
    support_height_hint_m: f64,
    mut visit_column_z: impl FnMut(i32, i32, &mut dyn FnMut(f32)),
) -> Option<f32> {
    let r_probe = trajectory_probe_radius(resolution);
    let mut height_samples: Vec<f32> = Vec::with_capacity(trajectory.len());
    for &[px, py, pz] in trajectory {
        let cx0 = (px / resolution).floor() as i32;
        let cy0 = (py / resolution).floor() as i32;
        let pz_f = pz as f32;
        let mut best_gz = f32::NEG_INFINITY;
        for dx in -r_probe..=r_probe {
            for dy in -r_probe..=r_probe {
                visit_column_z(cx0 + dx, cy0 + dy, &mut |gz| {
                    let dh = pz_f - gz;
                    if (0.15..=2.30).contains(&dh) && gz > best_gz {
                        best_gz = gz;
                    }
                });
            }
        }
        if best_gz.is_finite() {
            height_samples.push(pz_f - best_gz);
        }
    }
    if height_samples.len() >= 3 {
        height_samples.sort_unstable_by(|a, b| a.total_cmp(b));
        Some(height_samples[height_samples.len() / 2])
    } else if support_height_hint_m.is_finite() && support_height_hint_m > 0.15 {
        Some(support_height_hint_m as f32)
    } else {
        None
    }
}

/// Carve dynamic robot-body and floating operator-torso ghosts ONLY inside the
/// physically walked trajectory corridor. Never runs without a loaded trajectory,
/// keeping open-atrium staircases, wall-mounted cabinets, low beams/ducts, lintels,
/// and tables 100% intact.
pub(crate) fn carve_trajectory_corridor_ghosts(
    map: &mut PcdVoxelMap,
    resolution: f64,
    trajectory: &[[f64; 3]],
    support_height_hint_m: f64,
) {
    let n = map.occupied.len();
    if trajectory.is_empty()
        || n < 10
        || map.occupied_z.len() != n
        || map.occupied_min_z.len() != n
        || map.occupied_max_z.len() != n
        || !resolution.is_finite()
        || resolution <= 0.0
        || resolution > 0.20
    {
        return;
    }

    let mut vox_map: FastHashMap<u64, u32> = fast_map_with_capacity(n);
    let mut cols: Vec<(i32, i32, u32, u32)> = Vec::with_capacity(n / 3 + 1);
    let mut col_map: FastHashMap<u64, u32> = fast_map_with_capacity(n / 3 + 1);
    let mut i = 0usize;
    while i < n {
        let cx = map.occupied[i].x;
        let cy = map.occupied[i].y;
        let mut j = i + 1;
        while j < n && map.occupied[j].x == cx && map.occupied[j].y == cy {
            j += 1;
        }
        for k in i..j {
            let Some(key) = try_pack_cell(cx, cy, map.occupied[k].z) else {
                return;
            };
            vox_map.insert(key, k as u32);
        }
        let col_idx = cols.len() as u32;
        cols.push((cx, cy, i as u32, j as u32));
        col_map.insert(pack_xy(cx, cy), col_idx);
        i = j;
    }

    // Estimate sensor height above ground from measured floor returns under trajectory poses.
    let Some(sensor_h) = estimate_trajectory_sensor_height(
        trajectory,
        resolution,
        support_height_hint_m,
        |cx, cy, visit| {
            if let Some(&cidx) = col_map.get(&pack_xy(cx, cy)) {
                let (_, _, cs, ce) = cols[cidx as usize];
                let col_start = cs as usize;
                for k in col_start..ce as usize {
                    // Skip stacked wall/leg/body voxels sitting 0.05..0.45 m above a floor.
                    if !has_close_lower_voxel(&map.occupied_z, col_start, k) {
                        visit(map.occupied_z[k]);
                    }
                }
            }
        },
    ) else {
        return;
    };

    // Dense-sample continuous trajectory segments (step <= 0.10 m).
    let mut samples: Vec<[f64; 3]> = Vec::with_capacity(trajectory.len() * 4);
    for idx in 0..trajectory.len() {
        let a = trajectory[idx];
        samples.push(a);
        if idx + 1 < trajectory.len() {
            let b = trajectory[idx + 1];
            let d3 = (b[0] - a[0]).hypot(b[1] - a[1]).hypot(b[2] - a[2]);
            if d3 > 0.10 && d3 <= 1.80 {
                let steps = (d3 / 0.10).ceil() as usize;
                for s in 1..steps {
                    let t = s as f64 / steps as f64;
                    samples.push([
                        a[0] + (b[0] - a[0]) * t,
                        a[1] + (b[1] - a[1]) * t,
                        a[2] + (b[2] - a[2]) * t,
                    ]);
                }
            }
        }
    }

    // Project walked trajectory proximity onto existing occupied columns only.
    const CORRIDOR_OUTER_R: f32 = 1.15;
    let r_cells = (f64::from(CORRIDOR_OUTER_R) / resolution).ceil() as i32;
    let r_probe = trajectory_probe_radius(resolution);
    let mut probe_gz: Vec<f32> = Vec::with_capacity(32);
    let mut col_traj: FastHashMap<u32, Vec<(f32, f32, f32, f32)>> =
        fast_map_with_capacity((samples.len() * 8).min(cols.len()));
    for &[sx, sy, sz] in &samples {
        let mut fz = sz as f32 - sensor_h;
        let pz = sz as f32;
        let cx0 = (sx / resolution).floor() as i32;
        let cy0 = (sy / resolution).floor() as i32;
        // Probe observed ground under the sample so crouched/lying poses never carve floor.
        probe_gz.clear();
        for dx in -r_probe..=r_probe {
            for dy in -r_probe..=r_probe {
                let Some(&cidx) = col_map.get(&pack_xy(cx0 + dx, cy0 + dy)) else {
                    continue;
                };
                let (_, _, cs, ce) = cols[cidx as usize];
                let col_start = cs as usize;
                for k in col_start..ce as usize {
                    let gz = map.occupied_z[k];
                    if gz < fz - 0.50 || gz > pz + 0.10 {
                        continue;
                    }
                    if !has_close_lower_voxel(&map.occupied_z, col_start, k) {
                        probe_gz.push(gz);
                    }
                }
            }
        }
        let gz_ref = if !probe_gz.is_empty() {
            probe_gz.sort_unstable_by(|a, b| a.total_cmp(b));
            let gz = probe_gz[probe_gz.len() / 2];
            if gz > fz + 0.12 {
                if pz - gz < 0.20 {
                    continue;
                }
                fz = fz.max(gz);
            }
            gz.max(fz)
        } else {
            fz
        };
        for dx in -r_cells..=r_cells {
            for dy in -r_cells..=r_cells {
                let cx = cx0 + dx;
                let cy = cy0 + dy;
                let Some(&cidx) = col_map.get(&pack_xy(cx, cy)) else {
                    continue;
                };
                let wx = (cx as f64 + 0.5) * resolution;
                let wy = (cy as f64 + 0.5) * resolution;
                let dxy = (wx - sx).hypot(wy - sy) as f32;
                if dxy > CORRIDOR_OUTER_R {
                    continue;
                }
                let list = col_traj.entry(cidx).or_default();
                if let Some(entry) = list.iter_mut().find(|e| (e.1 - fz).abs() < 1.50) {
                    if dxy < entry.0 {
                        *entry = (dxy, fz, pz, gz_ref);
                    }
                } else {
                    list.push((dxy, fz, pz, gz_ref));
                }
            }
        }
    }
    if col_traj.is_empty() {
        return;
    }

    let mut removed = vec![false; n];
    let mut cand_dxy = vec![f32::INFINITY; n];
    let mut cand_fz = vec![0.0_f32; n];

    // Check whether voxel `k` in sorted column `cidx` is vertically contiguous (<= 2-voxel
    // gap, tolerating a 1-voxel scanline miss) with floor-level structure (`fz + 0.12..0.35`)
    // or overhead ceiling/lintel structure (`fz + 1.80..2.00`). Per-voxel contiguity prevents
    // a normal 1.85-2.10 m doorway transom from protecting a floating post-DUFO ghost speck
    // 80+ cm below it while keeping real low lintels, table legs, and grounded walls intact.
    let voxel_attached = |cidx: u32, k: usize, fz: f32| -> bool {
        let (_, _, cs, ce) = cols[cidx as usize];
        let cs = cs as usize;
        let ce = ce as usize;
        debug_assert!(k >= cs && k < ce);
        let is_low = |j: usize| {
            map.occupied_max_z[j] > fz + 0.12 && map.occupied_min_z[j] < fz + 0.35
        };
        let is_hi = |j: usize| {
            map.occupied_max_z[j] > fz + 1.80 && map.occupied_min_z[j] < fz + 2.00
        };
        if is_low(k) || is_hi(k) {
            return true;
        }
        let mut j = k;
        while j > cs {
            if map.occupied[j].z - map.occupied[j - 1].z > 2 {
                break;
            }
            j -= 1;
            if is_low(j) {
                return true;
            }
        }
        let mut j = k;
        while j + 1 < ce {
            if map.occupied[j + 1].z - map.occupied[j].z > 2 {
                break;
            }
            j += 1;
            if is_hi(j) {
                return true;
            }
        }
        false
    };

    // Zone 1 (TGS filterExecutedBody) + Zone 2 floating operator-trail candidate marking.
    for (&cidx, entries) in &col_traj {
        let (_, _, cs, ce) = cols[cidx as usize];
        let col_start = cs as usize;
        for &(dxy, fz, pz, gz_ref) in entries {
            let zone1_hi = (pz + 0.12).min(fz + 0.55);
            for k in col_start..ce as usize {
                let zmin = map.occupied_min_z[k];
                let zmax = map.occupied_max_z[k];
                if dxy <= 0.25 && zmin >= fz + 0.12 && zmax <= zone1_hi {
                    if k == col_start && zmax <= gz_ref + 0.08 {
                        continue;
                    }
                    removed[k] = true;
                    continue;
                }
                if !removed[k]
                    && zmin >= fz + 0.30
                    && zmax <= fz + 1.85
                    && dxy < cand_dxy[k]
                    && !voxel_attached(cidx, k, fz)
                {
                    cand_dxy[k] = dxy;
                    cand_fz[k] = fz;
                }
            }
        }
    }

    // Zone 2: 26-connected floating operator-trail components strictly over walked corridor.
    let mut seen = vec![false; n];
    let mut queue: Vec<usize> = Vec::with_capacity(256);
    let mut members: Vec<usize> = Vec::with_capacity(256);
    let mut xy_seen: FastHashSet<u64> = fast_set_with_capacity(128);

    for seed in 0..n {
        if !cand_dxy[seed].is_finite() || seen[seed] || removed[seed] {
            continue;
        }
        queue.clear();
        members.clear();
        xy_seen.clear();
        seen[seed] = true;
        queue.push(seed);
        let mut q_head = 0usize;
        let mut min_dxy = f32::INFINITY;
        let mut rel_lo = f32::INFINITY;
        let mut rel_hi = f32::NEG_INFINITY;
        let mut outer_contacts = 0usize;
        let mut touches_ceil_above = 0usize;
        let mut touches_floor_below = 0usize;
        let mut touches_solid_wall6 = 0usize;
        let mut too_large = false;

        while q_head < queue.len() {
            let u = queue[q_head];
            q_head += 1;
            members.push(u);
            if members.len() > 4000 {
                too_large = true;
                break;
            }
            let c = map.occupied[u];
            let fz = cand_fz[u];
            xy_seen.insert(pack_xy(c.x, c.y));
            min_dxy = min_dxy.min(cand_dxy[u]);
            rel_lo = rel_lo.min(map.occupied_min_z[u] - fz);
            rel_hi = rel_hi.max(map.occupied_max_z[u] - fz);

            let mut u_touch_wall6 = false;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if dx == 0 && dy == 0 && dz == 0 {
                            continue;
                        }
                        let Some(key) = try_pack_cell(c.x + dx, c.y + dy, c.z + dz) else {
                            continue;
                        };
                        let Some(&nb_u32) = vox_map.get(&key) else {
                            continue;
                        };
                        let nb = nb_u32 as usize;
                        if removed[nb] {
                            continue;
                        }
                        if cand_dxy[nb].is_finite() {
                            if !seen[nb] {
                                seen[nb] = true;
                                queue.push(nb);
                            }
                        } else {
                            let nb_min = map.occupied_min_z[nb];
                            let nb_max = map.occupied_max_z[nb];
                            // Any 26-connected contact above 1.80 m (including sloped 30-45 deg
                            // open-atrium stairs climbing to 2F) vetoes ghost carving; floor
                            // support stays column-vertical so adjacent stair risers do not
                            // protect a walking operator on stairs.
                            if nb_max > fz + 1.80 {
                                touches_ceil_above += 1;
                            }
                            if dx == 0
                                && dy == 0
                                && dz < 0
                                && nb_max > fz + 0.08
                                && nb_max < fz + 0.35
                            {
                                touches_floor_below += 1;
                            }
                            let nb_col = col_map.get(&pack_xy(c.x + dx, c.y + dy)).copied();
                            let in_corridor = nb_col.is_some_and(|ci| {
                                col_traj.get(&ci).is_some_and(|lst| {
                                    lst.iter().any(|e| (e.1 - fz).abs() < 1.50)
                                })
                            });
                            if !in_corridor && nb_min >= fz + 0.30 && nb_max <= fz + 1.85 {
                                outer_contacts += 1;
                            }
                            if dx.abs() + dy.abs() + dz.abs() == 1 {
                                if let Some(ci) = nb_col {
                                    if voxel_attached(ci, nb, fz) {
                                        u_touch_wall6 = true;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if u_touch_wall6 {
                touches_solid_wall6 += 1;
            }
        }
        if too_large {
            // Drain remaining connected candidates so we don't re-seed the same large structure.
            while q_head < queue.len() {
                let u = queue[q_head];
                q_head += 1;
                let c = map.occupied[u];
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            if dx == 0 && dy == 0 && dz == 0 {
                                continue;
                            }
                            if let Some(key) = try_pack_cell(c.x + dx, c.y + dy, c.z + dz) {
                                if let Some(&nb_u32) = vox_map.get(&key) {
                                    let nb = nb_u32 as usize;
                                    if cand_dxy[nb].is_finite() && !seen[nb] {
                                        seen[nb] = true;
                                        queue.push(nb);
                                    }
                                }
                            }
                        }
                    }
                }
            }
            continue;
        }
        let sz = members.len();
        let vox_per_col = sz as f32 / xy_seen.len().max(1) as f32;
        let wall_ratio = touches_solid_wall6 as f32 / sz.max(1) as f32;
        let outer_ratio = outer_contacts as f32 / sz.max(1) as f32;
        let ceil_ratio = touches_ceil_above as f32 / sz.max(1) as f32;
        let floor_ratio = touches_floor_below as f32 / sz.max(1) as f32;
        // Tolerate bounded peripheral grazing (e.g. a walking operator's head grazing a
        // doorway transom by a few voxels) while requiring small clusters (< 50 voxels)
        // to remain strictly unattached to ceilings and floors.
        let is_operator_torso = sz >= 10
            && min_dxy <= 0.65
            && outer_contacts <= 10
            && outer_ratio <= 0.08
            && touches_ceil_above <= 8
            && ceil_ratio <= 0.02
            && touches_floor_below <= 2
            && floor_ratio <= 0.01
            && rel_lo >= 0.30
            && rel_hi <= 1.85
            && rel_hi >= 1.28
            && rel_hi - rel_lo >= 0.45
            && vox_per_col >= 1.5
            && wall_ratio <= 0.25;
        // Post-DUFO isolated mid-air ghost fragment suspended directly above a walked
        // corridor (zero floor/ceiling/wall/outer-corridor attachment, <= 8 voxels / <= 4 cols).
        let is_floating_dufo_speck = sz > 0
            && sz <= 8
            && xy_seen.len() <= 4
            && min_dxy <= 0.45
            && outer_contacts == 0
            && touches_ceil_above == 0
            && touches_floor_below == 0
            && touches_solid_wall6 == 0
            && rel_lo >= 0.30
            && rel_hi <= 1.85;
        if is_operator_torso || is_floating_dufo_speck {
            for &u in &members {
                removed[u] = true;
            }
        }
    }

    if removed.iter().any(|&r| r) {
        let mut w = 0usize;
        for r in 0..n {
            if !removed[r] {
                map.occupied[w] = map.occupied[r];
                map.occupied_z[w] = map.occupied_z[r];
                map.occupied_min_z[w] = map.occupied_min_z[r];
                map.occupied_max_z[w] = map.occupied_max_z[r];
                w += 1;
            }
        }
        map.occupied.truncate(w);
        map.occupied_z.truncate(w);
        map.occupied_min_z.truncate(w);
        map.occupied_max_z.truncate(w);
    }
}

fn pcd_worker_count(point_count: usize) -> usize {
    if point_count < PARALLEL_POINT_THRESHOLD {
        return 1;
    }
    std::thread::available_parallelism()
        .map_or(1, |n| n.get())
        .min(MAX_PCD_THREADS)
        .min(point_count / 50_000)
        .max(1)
}

fn voxelize_points(points: &[LtMapPointXyz], resolution: f64) -> PcdVoxelMap {
    if points.is_empty() {
        return PcdVoxelMap {
            occupied: Vec::new(),
            occupied_z: Vec::new(),
            occupied_min_z: Vec::new(),
            occupied_max_z: Vec::new(),
            bounds: MetricBounds::default(),
            point_count: 0,
        };
    }
    let mut map = None;
    let threads = pcd_worker_count(points.len());
    if threads <= 1 {
        let mut acc = ShardedPackedAccumulator::new(resolution, &[], points.len());
        for p in points {
            if !acc.push(f64::from(p.x), f64::from(p.y), f64::from(p.z)) {
                break;
            }
        }
        if !acc.overflowed {
            map = Some(finish_sharded_accumulators(vec![acc], resolution));
        }
    } else {
        let pack_limit = pack_coord_limit(resolution);
        let sample_step = (points.len() / SHARD_SAMPLE_TARGET).max(1);
        let mut samples = Vec::with_capacity(SHARD_SAMPLE_TARGET + 1);
        let mut overflowed = false;
        let mut i = 0usize;
        while i < points.len() {
            let p = points[i];
            if let Some(xy_hi) = pack_xy_hi(
                f64::from(p.x),
                f64::from(p.y),
                f64::from(p.z),
                resolution,
                pack_limit,
                &mut overflowed,
            ) {
                samples.push(xy_hi);
            }
            if overflowed {
                break;
            }
            i += sample_step;
        }
        if !overflowed {
            let pivots = select_xy_pivots(samples, threads);
            let pivots_ref = pivots.as_slice();
            let chunk_pts = points.len().div_ceil(threads).max(1);
            let partials: Vec<ShardedPackedAccumulator<'_>> = std::thread::scope(|scope| {
                let mut handles = Vec::with_capacity(threads);
                for chunk in points.chunks(chunk_pts) {
                    handles.push(scope.spawn(move || {
                        let mut acc =
                            ShardedPackedAccumulator::new(resolution, pivots_ref, chunk.len());
                        for p in chunk {
                            if !acc.push(f64::from(p.x), f64::from(p.y), f64::from(p.z)) {
                                break;
                            }
                        }
                        acc
                    }));
                }
                handles
                    .into_iter()
                    .map(|h| h.join().expect("PCD worker panicked"))
                    .collect()
            });
            if !partials.iter().any(|p| p.overflowed) {
                map = Some(finish_sharded_accumulators(partials, resolution));
            }
        }
    }

    map.unwrap_or_else(|| {
        let mut acc = VoxelAccumulator::new(resolution, points.len());
        for p in points {
            acc.push(f64::from(p.x), f64::from(p.y), f64::from(p.z));
        }
        acc.finish()
    })
}

/// Parse a PCD buffer via `lingtu_map_io::pcd` and voxelize all finite points
/// into sorted, deduplicated integer cells at `resolution` meters.
pub fn load_pcd_voxels_from_bytes(bytes: &[u8], resolution: f64) -> Result<PcdVoxelMap, PcdError> {
    if !resolution.is_finite() || resolution <= 0.0 {
        return Err(PcdError(
            "PCD voxelization resolution must be positive and finite".to_string(),
        ));
    }
    let points = parse_pcd_bytes(bytes).map_err(|e| PcdError(e.message))?;
    Ok(voxelize_points(&points, resolution))
}

/// Read raw finite/all XYZ points from a PCD file once (for adaptive resolution + voxelization).
pub(crate) fn load_pcd_points_from_path(path: impl AsRef<Path>) -> Result<Vec<LtMapPointXyz>, PcdError> {
    load_pcd_file(path.as_ref()).map_err(|e| PcdError(e.message))
}

/// Voxelize an already-loaded point buffer at `resolution` meters, optionally carving
/// dynamic ghosts strictly along a loaded walked trajectory.
pub(crate) fn voxelize_loaded_points(
    points: &[LtMapPointXyz],
    resolution: f64,
    trajectory: &[[f64; 3]],
    support_height_hint_m: f64,
) -> Result<PcdVoxelMap, PcdError> {
    if !resolution.is_finite() || resolution <= 0.0 {
        return Err(PcdError(
            "PCD voxelization resolution must be positive and finite".to_string(),
        ));
    }
    let mut map = voxelize_points(points, resolution);
    if !trajectory.is_empty() {
        carve_trajectory_corridor_ghosts(&mut map, resolution, trajectory, support_height_hint_m);
    }
    Ok(map)
}

/// Explicit voxel resolution override from `LINGTU_MLS_VOXEL_RESOLUTION_M` in `[0.05, 0.50]`.
pub(crate) fn env_voxel_resolution_override() -> Option<f64> {
    let raw = std::env::var("LINGTU_MLS_VOXEL_RESOLUTION_M").ok()?;
    let v = raw.trim().parse::<f64>().ok()?;
    (v.is_finite() && (0.05..=0.50).contains(&v)).then_some(v)
}

/// Choose adaptive voxel resolution from point density and occupied `1.0 m` XY cell area:
/// - `0.10 m` for dense buildings/stairs/courtyards (`occupied_m2 <= 3500`, `>= 50k` pts)
/// - `0.15 m` for medium urban blocks (`occupied_m2 <= 14000`, `>= 50k` pts)
/// - `0.20 m` for huge campuses or sparse/synthetic maps (`< 50k` pts)
/// Honors `LINGTU_MLS_VOXEL_RESOLUTION_M` when explicitly set in `[0.05, 0.50]`.
pub(crate) fn select_adaptive_voxel_resolution(points: &[LtMapPointXyz]) -> f64 {
    if let Some(v) = env_voxel_resolution_override() {
        return v;
    }
    if points.len() < 50_000 {
        return 0.20;
    }
    const SAMPLE_TARGET: usize = 131_072;
    let step = (points.len() / SAMPLE_TARGET).max(1);
    let mut occ_1m: FastHashSet<u64> = fast_set_with_capacity(4096);
    let mut valid_samples = 0usize;
    let mut i = 0usize;
    while i < points.len() {
        let p = points[i];
        let x = f64::from(p.x);
        let y = f64::from(p.y);
        if x.is_finite() && y.is_finite() && x.abs() < MAX_COORD_ABS && y.abs() < MAX_COORD_ABS {
            occ_1m.insert(pack_xy(x.floor() as i32, y.floor() as i32));
            valid_samples += 1;
        }
        i += step;
    }
    if valid_samples < 64 || occ_1m.is_empty() {
        return 0.20;
    }
    let occupied_m2 = occ_1m.len() as f64;
    let density = points.len() as f64 / occupied_m2;
    if occupied_m2 <= 3_500.0 && density >= 15.0 {
        0.10
    } else if occupied_m2 <= 14_000.0 && density >= 15.0 {
        0.15
    } else {
        0.20
    }
}

/// True unless `LINGTU_MLS_DISABLE_TRAJ_PRIOR` explicitly disables trajectory priors.
pub(crate) fn traj_prior_enabled() -> bool {
    !std::env::var("LINGTU_MLS_DISABLE_TRAJ_PRIOR")
        .ok()
        .is_some_and(|v| matches!(v.trim(), "1" | "true" | "TRUE" | "yes"))
}

fn parse_pose_line(line: &str) -> Option<[f64; 3]> {
    let trimmed = line.trim();
    if trimmed.is_empty() || trimmed.starts_with('#') {
        return None;
    }
    let mut it = trimmed.split_whitespace();
    let _id = it.next();
    let (Some(xs), Some(ys), Some(zs)) = (it.next(), it.next(), it.next()) else {
        return None;
    };
    let (Ok(x), Ok(y), Ok(z)) = (xs.parse::<f64>(), ys.parse::<f64>(), zs.parse::<f64>()) else {
        return None;
    };
    if x.is_finite()
        && y.is_finite()
        && z.is_finite()
        && x.abs() < MAX_COORD_ABS
        && y.abs() < MAX_COORD_ABS
        && z.abs() < MAX_COORD_ABS
    {
        Some([x, y, z])
    } else {
        None
    }
}

/// Strip leading/trailing stationary crouch/stand-up posture transitions
/// (`dxy < 0.08 m`, vertical shift `0.05..0.50 m`) so robot boot/shutdown
/// posture changes do not bias sensor-height estimation or ground priors.
pub(crate) fn trim_stationary_posture_ends(poses: Vec<[f64; 3]>) -> Vec<[f64; 3]> {
    if poses.len() < 4 {
        return poses;
    }
    let is_posture_step = |a: [f64; 3], b: [f64; 3]| -> bool {
        let dxy = (b[0] - a[0]).hypot(b[1] - a[1]);
        let dz = (b[2] - a[2]).abs();
        dxy < 0.08 && (0.05..=0.50).contains(&dz)
    };
    let mut start = 0usize;
    let max_trim = poses.len() / 4;
    while start + 1 < poses.len() && start < max_trim && is_posture_step(poses[start], poses[start + 1]) {
        start += 1;
    }
    let mut end = poses.len();
    while end > start + 2
        && (poses.len() - end) < max_trim
        && is_posture_step(poses[end - 2], poses[end - 1])
    {
        end -= 1;
    }
    if start == 0 && end == poses.len() {
        poses
    } else {
        poses[start..end].to_vec()
    }
}

fn parse_trajectory_poses(text: &str) -> Vec<[f64; 3]> {
    trim_stationary_posture_ends(text.lines().filter_map(parse_pose_line).collect())
}

fn has_parseable_pose_line(path: &Path) -> bool {
    use std::io::BufRead;
    let Ok(file) = std::fs::File::open(path) else {
        return false;
    };
    for line in std::io::BufReader::new(file).lines().take(64) {
        let Ok(line) = line else {
            return false;
        };
        if parse_pose_line(&line).is_some() {
            return true;
        }
    }
    false
}

/// O(1) cache stamp `(present_tag, file_size, mtime_ns, enabled)` for sibling trajectory.
/// `present_tag`: `0` = none/disabled, `1` = `poses.txt`, `2` = `trajectory.txt`.
pub(crate) fn sibling_trajectory_stamp(map_path: &Path) -> (u8, u64, i64, bool) {
    let enabled = traj_prior_enabled();
    if !enabled {
        return (0, 0, 0, false);
    }
    let Some(dir) = map_path.parent() else {
        return (0, 0, 0, true);
    };
    for (tag, name) in [(1u8, "poses.txt"), (2u8, "trajectory.txt")] {
        let p = dir.join(name);
        if !p.is_file() {
            continue;
        }
        let Ok(meta) = std::fs::metadata(&p) else {
            continue;
        };
        if meta.len() == 0 || !has_parseable_pose_line(&p) {
            continue;
        }
        let mtime_ns = meta
            .modified()
            .ok()
            .map(|m| match m.duration_since(UNIX_EPOCH) {
                Ok(d) => i64::try_from(d.as_nanos()).unwrap_or(i64::MAX),
                Err(e) => -(i64::try_from(e.duration().as_nanos()).unwrap_or(i64::MAX)),
            })
            .unwrap_or(0);
        return (tag, meta.len(), mtime_ns, true);
    }
    (0, 0, 0, true)
}

/// Load optional walked trajectory poses from sibling `poses.txt` (LingTu saved-map bundle)
/// or `trajectory.txt` (TUM format), falling through if `poses.txt` is empty or unparseable.
pub(crate) fn load_sibling_trajectory(map_path: &Path) -> Vec<[f64; 3]> {
    if !traj_prior_enabled() {
        return Vec::new();
    }
    let Some(dir) = map_path.parent() else {
        return Vec::new();
    };
    for name in ["poses.txt", "trajectory.txt"] {
        let path = dir.join(name);
        if !path.is_file() {
            continue;
        }
        if let Ok(text) = std::fs::read_to_string(&path) {
            let poses = parse_trajectory_poses(&text);
            if !poses.is_empty() {
                return poses;
            }
        }
    }
    Vec::new()
}

/// Read a PCD file via `lingtu_map_io::pcd` and voxelize it into integer cells.
pub fn load_pcd_voxels_from_path(
    path: impl AsRef<Path>,
    resolution: f64,
) -> Result<PcdVoxelMap, PcdError> {
    if !resolution.is_finite() || resolution <= 0.0 {
        return Err(PcdError(
            "PCD voxelization resolution must be positive and finite".to_string(),
        ));
    }
    let points = load_pcd_file(path.as_ref()).map_err(|e| PcdError(e.message))?;
    Ok(voxelize_points(&points, resolution))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ascii_pcd_parses_filters_and_voxelizes() {
        let pcd = b"# comment\n\
VERSION 0.7\n\
FIELDS intensity x y z\n\
SIZE 4 4 4 4\n\
TYPE F F F F\n\
COUNT 1 1 1 1\n\
WIDTH 6\n\
HEIGHT 1\n\
POINTS 6\n\
DATA ascii\n\
10.0 0.05 0.15 0.01\n\
11.0 0.12 0.08 -0.02\n\
12.0 0.19 0.02 0.19\n\
14.0 0.45 -0.10 1.25\n\
16.0 nan 0.0 0.0\n\
18.0 150000.0 0.0 0.0\n";
        let map = load_pcd_voxels_from_bytes(pcd, 0.20).unwrap();
        assert_eq!(map.point_count, 4);
        assert_eq!(
            map.occupied,
            vec![
                SurfaceCell::new(0, 0, -1),
                SurfaceCell::new(0, 0, 0),
                SurfaceCell::new(2, -1, 5),
            ]
        );
        assert!((map.bounds.min.x - 0.05).abs() < 1e-6);
        assert!((map.bounds.max.x - 0.45).abs() < 1e-6);
        assert!((map.bounds.min.y - (-0.10)).abs() < 1e-6);
        assert!((map.bounds.max.z - 1.25).abs() < 1e-6);
    }

    #[test]
    fn binary_pcd_handles_extra_fields_and_pcl_page_padding() {
        let mut bytes = Vec::from(
            b"VERSION 0.7\n\
FIELDS z y x intensity\n\
SIZE 4 4 4 4\n\
TYPE F F F F\n\
COUNT 1 1 1 1\n\
WIDTH 2\n\
HEIGHT 1\n\
POINTS 2\n\
DATA binary\n"
                .as_slice(),
        );
        for &(z, y, x, intensity) in &[(0.1f32, 0.25f32, -0.05f32, 1.0f32), (2.4, -0.5, 1.05, 2.0)]
        {
            bytes.extend_from_slice(&z.to_le_bytes());
            bytes.extend_from_slice(&y.to_le_bytes());
            bytes.extend_from_slice(&x.to_le_bytes());
            bytes.extend_from_slice(&intensity.to_le_bytes());
        }
        bytes.extend_from_slice(&[0u8; 37]);

        let map = load_pcd_voxels_from_bytes(&bytes, 0.20).unwrap();
        assert_eq!(map.point_count, 2);
        assert_eq!(
            map.occupied,
            vec![SurfaceCell::new(-1, 1, 0), SurfaceCell::new(5, -3, 11)]
        );
    }

    #[test]
    fn z_quantization_aligns_flat_floor_stairs_and_multifloor() {
        let pcd = b"VERSION 0.7\n\
FIELDS x y z\n\
SIZE 4 4 4\n\
TYPE F F F\n\
COUNT 1 1 1\n\
DATA ascii\n\
0.10 0.10 -0.04\n\
0.10 0.10 0.00\n\
0.10 0.10 0.04\n\
0.30 0.10 0.10\n\
0.50 0.10 0.20\n\
0.70 0.10 0.40\n\
0.10 0.10 1.80\n\
0.10 0.10 3.60\n";
        let map = load_pcd_voxels_from_bytes(pcd, 0.20).unwrap();
        assert_eq!(
            map.occupied,
            vec![
                SurfaceCell::new(0, 0, -1),
                SurfaceCell::new(0, 0, 8),
                SurfaceCell::new(0, 0, 17),
                SurfaceCell::new(1, 0, 0),
                SurfaceCell::new(2, 0, 0),
                SurfaceCell::new(3, 0, 1),
            ]
        );
    }

    #[test]
    fn suppresses_sparse_lidar_noise_cap_above_dense_surface_while_keeping_walls() {
        let mut pcd = String::from(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
        );
        for _ in 0..400 {
            pcd.push_str("0.10 0.10 0.03\n");
        }
        pcd.push_str("0.10 0.10 0.11\n0.10 0.10 0.114\n");
        for _ in 0..500 {
            pcd.push_str("0.10 0.10 3.60\n");
        }
        pcd.push_str("0.10 0.10 3.703\n");
        for _ in 0..400 {
            pcd.push_str("0.30 0.10 0.00\n");
        }
        pcd.push_str("0.30 0.10 0.12\n0.30 0.10 0.32\n");
        for _ in 0..400 {
            pcd.push_str("0.50 0.10 0.00\n");
        }
        for _ in 0..25 {
            pcd.push_str("0.50 0.10 0.14\n");
        }
        for _ in 0..4 {
            pcd.push_str("0.70 0.10 0.00\n");
        }
        pcd.push_str("0.70 0.10 0.12\n");

        let map = load_pcd_voxels_from_bytes(pcd.as_bytes(), 0.20).unwrap();
        assert_eq!(
            map.occupied,
            vec![
                SurfaceCell::new(0, 0, -1),
                SurfaceCell::new(0, 0, 17),
                SurfaceCell::new(1, 0, -1),
                SurfaceCell::new(1, 0, 0),
                SurfaceCell::new(1, 0, 1),
                SurfaceCell::new(2, 0, -1),
                SurfaceCell::new(2, 0, 0),
                SurfaceCell::new(3, 0, -1),
                SurfaceCell::new(3, 0, 0),
            ]
        );
    }

    #[test]
    fn binary_compressed_lzf_decodes_literals_and_overlapping_backrefs() {
        let mut raw = Vec::new();
        for &v in &[1.0f32, 1.0, 1.0, 2.0, 2.0, 2.0, 0.5, 0.5, 0.5] {
            raw.extend_from_slice(&v.to_le_bytes());
        }
        let mut compressed = Vec::new();
        for chunk in 0..3 {
            let base = chunk * 12;
            compressed.push(3u8);
            compressed.extend_from_slice(&raw[base..base + 4]);
            compressed.push(6u8 << 5);
            compressed.push(3u8);
        }
        let mut bytes = Vec::from(
            b"VERSION 0.7\n\
FIELDS x y z\n\
SIZE 4 4 4\n\
TYPE F F F\n\
COUNT 1 1 1\n\
WIDTH 3\n\
HEIGHT 1\n\
POINTS 3\n\
DATA binary_compressed\n"
                .as_slice(),
        );
        bytes.extend_from_slice(&(compressed.len() as u32).to_le_bytes());
        bytes.extend_from_slice(&(raw.len() as u32).to_le_bytes());
        bytes.extend_from_slice(&compressed);

        let map = load_pcd_voxels_from_bytes(&bytes, 0.20).unwrap();
        assert_eq!(map.point_count, 3);
        assert_eq!(map.occupied, vec![SurfaceCell::new(5, 10, 2)]);
    }

    #[test]
    fn malformed_pcd_is_rejected() {
        assert!(load_pcd_voxels_from_bytes(b"DATA binary\n", 0.20).is_err());
        assert!(load_pcd_voxels_from_bytes(
            b"FIELDS x y\nSIZE 4 4\nTYPE F F\nPOINTS 0\nDATA ascii\n",
            0.20
        )
        .is_err());
        assert!(load_pcd_voxels_from_bytes(
            b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS 2\nDATA binary\nshort",
            0.20
        )
        .is_err());
        assert!(load_pcd_voxels_from_bytes(
            b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nPOINTS 1\nDATA binary\n123456789012",
            0.0
        )
        .is_err());
    }

    #[test]
    fn sharded_parallel_and_utm_fallback_match_scalar() {
        let n = 120_000usize;
        let mut pcd = format!(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\nPOINTS {n}\nDATA binary\n"
        )
        .into_bytes();
        let mut scalar = VoxelAccumulator::new(0.20, n);
        for i in 0..n {
            let group = i / 6;
            let x = ((group % 80) as f32) * 0.20 + 0.05;
            let y = (((group / 80) % 50) as f32) * 0.20 - 5.0;
            let z = if group % 7 == 0 { 3.60_f32 } else { 0.00_f32 };
            pcd.extend_from_slice(&x.to_le_bytes());
            pcd.extend_from_slice(&y.to_le_bytes());
            pcd.extend_from_slice(&z.to_le_bytes());
            scalar.push(f64::from(x), f64::from(y), f64::from(z));
        }
        let expected = scalar.finish();
        let got = load_pcd_voxels_from_bytes(&pcd, 0.20).expect("parallel packed binary");
        assert_eq!(got.point_count, expected.point_count);
        assert_eq!(got.bounds, expected.bounds);
        assert_eq!(got.occupied, expected.occupied);
        assert!(got
            .occupied_z
            .iter()
            .map(|z| z.to_bits())
            .eq(expected.occupied_z.iter().map(|z| z.to_bits())));
        assert!(got
            .occupied_min_z
            .iter()
            .map(|z| z.to_bits())
            .eq(expected.occupied_min_z.iter().map(|z| z.to_bits())));

        // Coordinates exceeding the 21-bit packed limit at 0.001 m fall back cleanly.
        let tiny_pcd = b"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n\
1500.0 0.0 0.0\n\
-1500.0 0.0 0.0\n";
        assert!(pack_coord_limit(0.001) < 1500.0);
        let fallback = load_pcd_voxels_from_bytes(tiny_pcd, 0.001).expect("unpacked fallback");
        assert_eq!(fallback.point_count, 2);
        assert_eq!(fallback.occupied.len(), 2);
    }

    #[test]
    fn keeps_open_riser_stair_treads_and_drops_speckles() {
        let mut pts = Vec::new();
        for step in 1..=5 {
            let x = step as f64 * 0.20 + 0.05;
            for k in 0..40 {
                pts.push((x + (k % 4) as f64 * 0.01, 0.05, 0.0));
            }
            for k in 0..3 {
                pts.push((x + k as f64 * 0.02, 0.05, step as f64 * 0.20));
            }
        }
        // Isolated 2-pt floating speckle above dense floor at (0, 0) -> pruned.
        for i in 0..30 {
            pts.push((0.05 + (i % 5) as f64 * 0.01, 0.05, -0.41));
        }
        pts.push((0.08, 0.08, -0.01));
        pts.push((0.09, 0.08, -0.01));

        let mut pcd = format!(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {}\nHEIGHT 1\nPOINTS {}\nDATA ascii\n",
            pts.len(),
            pts.len()
        );
        for &(x, y, z) in &pts {
            use std::fmt::Write;
            let _ = writeln!(pcd, "{x:.3} {y:.3} {z:.3}");
        }
        let map = load_pcd_voxels_from_bytes(pcd.as_bytes(), 0.20).expect("stair+speckle");
        for step in 1..=5 {
            assert!(map.occupied.contains(&SurfaceCell::new(step, 0, step - 1)));
        }
        assert!(map.occupied.contains(&SurfaceCell::new(0, 0, -3)));
        assert!(!map.occupied.contains(&SurfaceCell::new(0, 0, -1)));
    }

    // Trajectory-swept ghost carving removes robot-body / operator-torso ghosts directly
    // over a walked path while keeping open-atrium stairs, wall-mounted fire cabinets,
    // 45-deg low beams/ducts, 0.65 m doorframe lintels, and 0.65 m 4-leg tables 100% intact.
    #[test]
    fn corridor_ghost_carve_keeps_structures() {
        let build = |extra: &[(f64, f64, f64)], traj: &[[f64; 3]]| -> PcdVoxelMap {
            let mut pts: Vec<LtMapPointXyz> = Vec::new();
            for ix in 0..60 {
                for iy in 0..60 {
                    pts.push(LtMapPointXyz {
                        x: ix as f32 * 0.10 + 0.05,
                        y: iy as f32 * 0.10 + 0.05,
                        z: 0.0,
                    });
                }
            }
            for &(x, y, z) in extra {
                pts.push(LtMapPointXyz {
                    x: x as f32,
                    y: y as f32,
                    z: z as f32,
                });
            }
            let mut map = voxelize_points(&pts, 0.10);
            carve_trajectory_corridor_ghosts(&mut map, 0.10, traj, 0.38);
            map
        };

        let straight_traj: Vec<[f64; 3]> =
            (2..=55).step_by(2).map(|ix| [ix as f64 * 0.10 + 0.05, 3.05, 0.38]).collect();

        // (0) Walked-corridor floating operator torso (0.52..1.55 m) + Zone 1 body hit -> carved.
        let mut ghost = Vec::new();
        for ix in 26..32 {
            for iy in 28..33 {
                for iz in 0..22 {
                    ghost.push((
                        ix as f64 * 0.10 + 0.05,
                        iy as f64 * 0.10 + 0.05,
                        0.52 + iz as f64 * 0.05,
                    ));
                }
            }
        }
        ghost.push((2.05, 3.05, 0.30)); // Zone 1 robot body ghost
        let map_ghost = build(&ghost, &straight_traj);
        assert!(
            map_ghost.occupied.iter().all(|c| c.z <= 0),
            "walked-corridor operator torso + Zone 1 ghost must be carved"
        );

        // (1) Open-atrium 30-deg 1.2 m-wide staircase over 1F floor -> 100% INTACT.
        let mut atrium_stair = Vec::new();
        let tan30 = 30.0_f64.to_radians().tan();
        for ix in 15..=48 {
            let x = ix as f64 * 0.10 + 0.05;
            let z = ((ix - 15) as f64 * 0.10) * tan30;
            for iy in 24..36 {
                let y = iy as f64 * 0.10 + 0.05;
                for dz in 0..3 {
                    atrium_stair.push((x, y, z + dz as f64 * 0.05));
                }
            }
        }
        let raw_stair = build(&atrium_stair, &[]);
        let carved_stair = build(&atrium_stair, &straight_traj);
        assert_eq!(
            carved_stair.occupied.iter().filter(|c| c.z >= 5).count(),
            raw_stair.occupied.iter().filter(|c| c.z >= 5).count(),
            "open-atrium 30-deg 1.2 m staircase must remain 100% intact"
        );

        // (2) Wall-mounted fire cabinet 0.60 x 0.80 x 0.80 m at z = 0.45..1.25 m -> 100% INTACT.
        let mut cabinet = Vec::new();
        for ix in 10..50 {
            let x = ix as f64 * 0.10 + 0.05;
            for iz in 1..=48 {
                cabinet.push((x, 2.05, iz as f64 * 0.05)); // solid wall at y=2.05
            }
        }
        for ix in 26..34 {
            for iy in 21..27 {
                for iz in 9..=25 {
                    cabinet.push((
                        ix as f64 * 0.10 + 0.05,
                        iy as f64 * 0.10 + 0.05,
                        iz as f64 * 0.05,
                    ));
                }
            }
        }
        let cab_traj: Vec<[f64; 3]> =
            (10..=50).step_by(2).map(|ix| [ix as f64 * 0.10 + 0.05, 3.05, 0.38]).collect();
        let raw_cab = build(&cabinet, &[]);
        let carved_cab = build(&cabinet, &cab_traj);
        let cab_count = |m: &PcdVoxelMap| {
            m.occupied
                .iter()
                .filter(|c| (26..34).contains(&c.x) && (21..27).contains(&c.y) && c.z >= 4)
                .count()
        };
        assert_eq!(
            cab_count(&carved_cab),
            cab_count(&raw_cab),
            "wall-mounted fire cabinet 0.60x0.80x0.80 m must remain 100% intact"
        );

        // (3) 45-deg rotated 3.0 m low beam/duct (0.40 m wide, z = 0.60..1.15 m) -> 100% INTACT.
        let mut beam = Vec::new();
        let inv_s2 = std::f64::consts::FRAC_1_SQRT_2;
        for iu in -15..=15 {
            for iv in -2..=2 {
                let u = iu as f64 * 0.10;
                let v = iv as f64 * 0.10;
                let x = 3.05 + (u - v) * inv_s2;
                let y = 3.05 + (u + v) * inv_s2;
                for iz in 12..=23 {
                    beam.push((x, y, iz as f64 * 0.05));
                }
            }
        }
        let raw_beam = build(&beam, &[]);
        let carved_beam = build(&beam, &straight_traj);
        assert_eq!(
            carved_beam.occupied.iter().filter(|c| c.z >= 5).count(),
            raw_beam.occupied.iter().filter(|c| c.z >= 5).count(),
            "45-deg rotated 3.0 m low beam/duct must remain 100% intact"
        );

        // (4a) Wall-attached doorframe + 0.65 m clearance lintel -> 100% INTACT.
        let mut lintel = Vec::new();
        for iy in 0..60 {
            let y = iy as f64 * 0.10 + 0.05;
            for iz in 2..=48 {
                let z = iz as f64 * 0.05;
                if y < 2.4 || y > 3.6 || z >= 0.65 {
                    lintel.push((3.05, y, z));
                }
            }
        }
        let map_lintel = build(&lintel, &straight_traj);
        assert!(
            map_lintel.occupied.iter().any(|c| c.x == 30 && c.y == 30 && c.z == 6),
            "wall-attached 0.65 m doorframe lintel must remain intact"
        );

        // (4b) 0.65 m clearance table with 4 legs touching floor -> 100% INTACT.
        let mut table = Vec::new();
        for ix in 24..=35 {
            for iy in 24..=35 {
                let x = ix as f64 * 0.10 + 0.05;
                let y = iy as f64 * 0.10 + 0.05;
                table.push((x, y, 0.65));
                table.push((x, y, 0.72));
            }
        }
        for &lx in &[2.45_f64, 3.55] {
            for &ly in &[2.45_f64, 3.55] {
                for iz in 1..=13 {
                    table.push((lx, ly, iz as f64 * 0.05));
                }
            }
        }
        let map_table = build(&table, &straight_traj);
        assert!(
            map_table.occupied.iter().any(|c| c.x == 30 && c.y == 30 && c.z == 6),
            "0.65 m 4-leg table must remain intact"
        );

        // (5) Isolated post-DUFO 2-voxel floating ghost speck at +0.70..0.76 m directly over
        // walked corridor underneath a normal 1.65..2.10 m doorway transom -> speck is carved
        // cleanly while the overhead transom remains 100% intact.
        let mut dufo_speck = Vec::new();
        for k in 0..6 {
            dufo_speck.push((3.05, 3.05, 0.70 + k as f64 * 0.008));
            dufo_speck.push((3.05, 3.15, 0.76 + k as f64 * 0.006));
        }
        for iz in 16..=21 {
            dufo_speck.push((3.05, 3.05, iz as f64 * 0.10 + 0.08));
            dufo_speck.push((3.05, 3.15, iz as f64 * 0.10 + 0.08));
        }
        let map_speck = build(&dufo_speck, &straight_traj);
        let leftover: Vec<SurfaceCell> = map_speck
            .occupied
            .iter()
            .copied()
            .filter(|c| c.z > 0 && c.z < 16)
            .collect();
        assert!(
            leftover.is_empty(),
            "isolated mid-air post-DUFO ghost speck under doorway transom must be carved, leftover={leftover:?}"
        );
        assert!(
            map_speck.occupied.iter().any(|c| c.x == 30 && c.y == 30 && c.z == 16),
            "overhead doorway transom above carved speck must remain intact"
        );
    }

    // L-shaped corridor with > 4500 m^2 AABB but small occupied 1 m^2 footprint stays at 0.10 m.
    #[test]
    fn adaptive_res_uses_occupied_area() {
        let mut pts = Vec::with_capacity(60_000);
        // Two 70 m x 3 m perpendicular wings: AABB = 4900 m^2 (> 3500), occupied_m2 ~ 410 m^2.
        for i in 0..30_000 {
            let x = (i % 700) as f32 * 0.10 + 0.05;
            let y = ((i / 700) % 30) as f32 * 0.10 + 0.05;
            pts.push(LtMapPointXyz { x, y, z: 0.0 });
        }
        for i in 0..30_000 {
            let x = ((i / 700) % 30) as f32 * 0.10 + 0.05;
            let y = (i % 700) as f32 * 0.10 + 0.05;
            pts.push(LtMapPointXyz { x, y, z: 0.0 });
        }
        if env_voxel_resolution_override().is_none() {
            assert_eq!(select_adaptive_voxel_resolution(&pts), 0.10);
        }
    }

    // Empty or unparseable poses.txt must fall through to trajectory.txt.
    #[test]
    fn sibling_traj_falls_through_empty_poses() {
        let dir = std::env::temp_dir().join(format!(
            "lingtu_mls_traj_fallback_{}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let pcd = dir.join("map.pcd");
        std::fs::write(&pcd, b"").unwrap();
        std::fs::write(dir.join("poses.txt"), b"# empty comment only\n\n").unwrap();
        std::fs::write(
            dir.join("trajectory.txt"),
            b"0.0 1.0 2.0 0.4 0 0 0 1\n1.0 2.0 2.0 0.4 0 0 0 1\n",
        )
        .unwrap();
        let poses = load_sibling_trajectory(&pcd);
        assert_eq!(poses.len(), 2);
        assert_eq!(poses[0], [1.0, 2.0, 0.4]);
        let (tag, sz, _, enabled) = sibling_trajectory_stamp(&pcd);
        assert!(enabled);
        assert_eq!(tag, 2);
        assert!(sz > 0);
        let _ = std::fs::remove_dir_all(&dir);
    }

    // Voxel elevation uses mean_z for floor height while preserving exact min_z/max_z bounds.
    #[test]
    fn voxel_mean_z_preserves_bounds() {
        let pts = vec![
            LtMapPointXyz { x: 0.05, y: 0.05, z: 0.00 },
            LtMapPointXyz { x: 0.05, y: 0.05, z: 0.00 },
            LtMapPointXyz { x: 0.05, y: 0.05, z: 0.00 },
            LtMapPointXyz { x: 0.05, y: 0.05, z: 0.04 },
        ];
        let map = voxelize_points(&pts, 0.10);
        assert_eq!(map.occupied.len(), 1);
        assert!((map.occupied_z[0] - 0.01).abs() < 1e-5);
        assert!((map.occupied_min_z[0] - 0.00).abs() < 1e-5);
        assert!((map.occupied_max_z[0] - 0.04).abs() < 1e-5);
    }

    // Crouched/lying poses (sz = 0.05 m) must not carve holes into the z = 0.00 m floor.
    #[test]
    fn crouched_pose_preserves_floor() {
        for res in [0.10_f64, 0.20_f64] {
            let mut pts: Vec<LtMapPointXyz> = Vec::new();
            let half = (2.0 / res).round() as i32;
            for ix in 0..half * 2 {
                for iy in 0..half * 2 {
                    pts.push(LtMapPointXyz {
                        x: (ix as f32 + 0.5) * res as f32,
                        y: (iy as f32 + 0.5) * res as f32,
                        z: 0.0,
                    });
                }
            }
            // Mixed standing (0.38 m) + crouched (0.05 m) trajectory.
            let mut mixed_traj: Vec<[f64; 3]> = (4..=24)
                .step_by(2)
                .map(|i| [i as f64 * 0.10 + 0.05, 2.05, 0.38])
                .collect();
            mixed_traj.extend([[2.65, 2.05, 0.05], [2.75, 2.05, 0.05], [2.85, 2.05, 0.05]]);

            let mut mixed_map = voxelize_points(&pts, res);
            let before = mixed_map.occupied.len();
            carve_trajectory_corridor_ghosts(&mut mixed_map, res, &mixed_traj, 0.38);
            assert_eq!(
                mixed_map.occupied.len(),
                before,
                "res={res}: mixed crouched pose must not carve floor voxels"
            );

            // All-crouched trajectory falling back to support_height_hint_m = 0.38 m.
            let crouched_only = [[1.85, 2.05, 0.05], [2.05, 2.05, 0.05], [2.25, 2.05, 0.05]];
            let mut crouched_map = voxelize_points(&pts, res);
            carve_trajectory_corridor_ghosts(&mut crouched_map, res, &crouched_only, 0.38);
            assert_eq!(
                crouched_map.occupied.len(),
                before,
                "res={res}: crouched-only trajectory must not carve floor voxels"
            );
        }
    }

    // Operator torso whose top grazes an overhead doorway transom by a few voxels is carved
    // along a walked corridor while transom, floor, and grounded doorway jamb stay intact.
    #[test]
    fn corridor_ghost_grazes_transom() {
        let res = 0.10_f64;
        let mut pts: Vec<LtMapPointXyz> = Vec::new();
        for ix in 0..60 {
            for iy in 0..60 {
                pts.push(LtMapPointXyz {
                    x: ix as f32 * 0.10 + 0.05,
                    y: iy as f32 * 0.10 + 0.05,
                    z: 0.0,
                });
            }
        }
        // Overhead doorway transom bar at x=3.0, y=2.0..4.0, z=1.90..2.20 (voxel centers).
        for iy in 20..=40 {
            for iz in 19..=22 {
                pts.push(LtMapPointXyz {
                    x: 3.05,
                    y: iy as f32 * 0.10 + 0.05,
                    z: iz as f32 * 0.10,
                });
            }
        }
        // Grounded doorframe jamb at x=3.0..3.2, y=2.0..2.1, z=0.10..1.80.
        for ix in 30..=32 {
            for iy in 20..=21 {
                for iz in 1..=18 {
                    pts.push(LtMapPointXyz {
                        x: ix as f32 * 0.10 + 0.05,
                        y: iy as f32 * 0.10 + 0.05,
                        z: iz as f32 * 0.10,
                    });
                }
            }
        }
        // Mid-air human torso (194 voxels) at x=2.6..2.9, y=2.9..3.2, z=0.50..1.60 plus
        // narrow head peak at (29, 30, z=1.68..1.78, cz=16..=17) laterally grazing transom
        // x=3.0, z=1.90 (cz=18): 3 transom contacts rejected by == 0, carved by bounded grazing.
        for ix in 26..=29 {
            for iy in 29..=32 {
                for iz in 5..=16 {
                    pts.push(LtMapPointXyz {
                        x: ix as f32 * 0.10 + 0.05,
                        y: iy as f32 * 0.10 + 0.05,
                        z: iz as f32 * 0.10,
                    });
                }
            }
        }
        pts.push(LtMapPointXyz { x: 2.95, y: 3.05, z: 1.68 });
        pts.push(LtMapPointXyz { x: 2.95, y: 3.05, z: 1.78 });
        let traj: Vec<[f64; 3]> = (5..=55)
            .step_by(2)
            .map(|i| [i as f64 * 0.10 + 0.05, 3.05, 0.38])
            .collect();
        let mut map = voxelize_points(&pts, res);
        carve_trajectory_corridor_ghosts(&mut map, res, &traj, 0.38);

        let torso_left = map
            .occupied
            .iter()
            .filter(|c| {
                (26..=29).contains(&c.x)
                    && (29..=32).contains(&c.y)
                    && (4..=17).contains(&c.z)
            })
            .count();
        assert_eq!(torso_left, 0, "transom-grazing operator torso must be carved");
        assert!(
            map.occupied.iter().any(|c| c.x == 30 && c.y == 30 && c.z == 18),
            "overhead doorway transom must remain intact"
        );
        assert!(
            map.occupied.iter().any(|c| c.x == 30 && c.y == 20 && c.z == 9),
            "grounded doorframe jamb must remain intact"
        );
    }
}
