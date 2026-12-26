//! PCD voxelizer backed by `lingtu_map_io::pcd`.
//!
//! Delegates header, ASCII, binary (with PCL page padding), and LZF
//! `binary_compressed` parsing to `lingtu_map_io::pcd`, then performs
//! parallel sharded voxelization and sparse noise-cap/speckle filtering.

use std::fmt;
use std::path::Path;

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
    /// Maximum observed point Z (meters) inside each voxel, 1:1 aligned with `occupied`.
    pub occupied_z: Vec<f32>,
    /// Minimum observed point Z (meters) inside each voxel, 1:1 aligned with `occupied`.
    pub occupied_min_z: Vec<f32>,
    pub bounds: MetricBounds,
    pub point_count: usize,
}

#[derive(Clone, Copy)]
struct VoxelStats {
    count: u32,
    min_z: f32,
    max_z: f32,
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
) -> (Vec<SurfaceCell>, Vec<f32>, Vec<f32>) {
    let mut occupied = Vec::with_capacity(runs.len());
    let mut occupied_z = Vec::with_capacity(runs.len());
    let mut occupied_min_z = Vec::with_capacity(runs.len());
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
        let max_speckle = if fine_grid { 1 } else { 2 };
        // Drop isolated floating speckles or 1+1pt vertical streaks above a dense floor,
        // keeping open-riser stair treads and real overhangs intact.
        let sparse_noise = if count <= max_speckle && !has_below && !has_above {
            has_dense_floor(key, i, 10, u64::from(count) * 8)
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
        occupied_z.push(stats.max_z);
        occupied_min_z.push(stats.min_z);
    }
    (occupied, occupied_z, occupied_min_z)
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
            };
            self.insert_run(key, stats);
        }
    }
}

fn finish_shard_maps(
    mut maps: Vec<FastHashMap<u64, VoxelStats>>,
    resolution: f64,
) -> (Vec<SurfaceCell>, Vec<f32>, Vec<f32>) {
    if maps.is_empty() {
        return (Vec::new(), Vec::new(), Vec::new());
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
            bounds,
            point_count: 0,
        };
    }

    let non_empty_count = by_shard.iter().filter(|v| !v.is_empty()).count();
    let shard_outputs: Vec<(Vec<SurfaceCell>, Vec<f32>, Vec<f32>)> = if non_empty_count <= 1 {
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

    let (occupied, occupied_z, occupied_min_z) = if shard_outputs.len() == 1 {
        shard_outputs.into_iter().next().unwrap()
    } else {
        let total_cells: usize = shard_outputs.iter().map(|(o, _, _)| o.len()).sum();
        let mut occupied = Vec::with_capacity(total_cells);
        let mut occupied_z = Vec::with_capacity(total_cells);
        let mut occupied_min_z = Vec::with_capacity(total_cells);
        for (occ, occ_z, occ_min_z) in shard_outputs {
            occupied.extend_from_slice(&occ);
            occupied_z.extend_from_slice(&occ_z);
            occupied_min_z.extend_from_slice(&occ_min_z);
        }
        (occupied, occupied_z, occupied_min_z)
    };
    PcdVoxelMap {
        occupied,
        occupied_z,
        occupied_min_z,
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
            });
    }

    fn finish(self) -> PcdVoxelMap {
        let mut runs: Vec<(SurfaceCell, VoxelStats)> = self.counts.into_iter().collect();
        runs.sort_unstable_by_key(|&(cell, _)| cell);
        let (occupied, occupied_z, occupied_min_z) = filter_voxel_runs(&runs, self.resolution);
        let bounds = metric_bounds(self.point_count, self.min, self.max);
        PcdVoxelMap {
            occupied,
            occupied_z,
            occupied_min_z,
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

const GHOST_FILTER_MIN_POINTS: usize = 50_000;
const GHOST_FILTER_MAX_RES_M: f64 = 0.15;

/// Offline static-PCD filter that removes mid-air floating operator/pedestrian torso ghosts
/// while keeping floors, tables with legs, shelves, doorframes, lintels, and bridges intact.
///
/// Pass A drops 100% 3D-isolated floating vertical blobs (zero 26-connected contact with any
/// structural floor, wall, leg, or ceiling). Pass B drops lightly wall-grazing vertical human
/// torso trails floating cleanly above an observed floor (`>= 0.28 m` air below and above,
/// `>= 0.50 m` vertical span, `>= 2.0` voxels/column, `min_xy >= 0.35 m`, `<= 14%` 6-connected
/// side graze, zero ceiling contact).
pub(crate) fn filter_floating_ghosts(
    occupied: &mut Vec<SurfaceCell>,
    occupied_z: &mut Vec<f32>,
    occupied_min_z: &mut Vec<f32>,
    resolution: f64,
) {
    let n = occupied.len();
    if n < 20
        || occupied_z.len() != n
        || occupied_min_z.len() != n
        || !resolution.is_finite()
        || resolution <= 0.0
    {
        return;
    }
    let res = resolution as f32;

    let mut vox_map: FastHashMap<u64, u32> = fast_map_with_capacity(n);
    let mut cols: Vec<(i32, i32, u32, u32)> = Vec::with_capacity(n / 3 + 1);
    let mut col_map: FastHashMap<u64, u32> = fast_map_with_capacity(n / 3 + 1);
    let mut floor_vals: Vec<f32> = Vec::with_capacity(n / 2 + 1);
    let mut floor_offs: Vec<u32> = Vec::with_capacity(n / 3 + 2);
    floor_offs.push(0);

    let mut i = 0usize;
    while i < n {
        let cx = occupied[i].x;
        let cy = occupied[i].y;
        let mut j = i + 1;
        while j < n && occupied[j].x == cx && occupied[j].y == cy {
            j += 1;
        }
        for k in i..j {
            let Some(key) = try_pack_cell(cx, cy, occupied[k].z) else {
                return;
            };
            vox_map.insert(key, k as u32);
            if k + 1 == j || occupied_min_z[k + 1] - occupied_z[k] >= 0.40 {
                floor_vals.push(occupied_z[k]);
            }
        }
        let col_idx = cols.len() as u32;
        cols.push((cx, cy, i as u32, j as u32));
        col_map.insert(pack_xy(cx, cy), col_idx);
        floor_offs.push(floor_vals.len() as u32);
        i = j;
    }

    let mut removed = vec![false; n];
    let mut local_fls: Vec<f32> = Vec::with_capacity(16);
    let gather_local_floors = |cx: i32, cy: i32, out: &mut Vec<f32>| {
        out.clear();
        if let Some(&cidx) = col_map.get(&pack_xy(cx, cy)) {
            let s = floor_offs[cidx as usize] as usize;
            let e = floor_offs[cidx as usize + 1] as usize;
            out.extend_from_slice(&floor_vals[s..e]);
        }
        for dx in -2..=2 {
            for dy in -2..=2 {
                if dx == 0 && dy == 0 {
                    continue;
                }
                let Some(&cidx) = col_map.get(&pack_xy(cx + dx, cy + dy)) else {
                    continue;
                };
                let s = floor_offs[cidx as usize] as usize;
                let e = floor_offs[cidx as usize + 1] as usize;
                for &fz in &floor_vals[s..e] {
                    if out.iter().all(|&ex| (fz - ex).abs() > 0.50) {
                        out.push(fz);
                    }
                }
            }
        }
        out.sort_unstable_by(|a, b| b.total_cmp(a));
    };

    // Pass A: identify 100% 3D-isolated floating vertical blobs (zero 26-connected structural contact).
    let mut can_float_a = vec![false; n];
    let mut has_floor_below_a = vec![false; n];
    for &(cx, cy, cs, ce) in &cols {
        let start = cs as usize;
        let end = ce as usize;
        let mut seg_s = start;
        let mut loaded_fls = false;
        while seg_s < end {
            let mut seg_e = seg_s + 1;
            while seg_e < end && occupied_min_z[seg_e] - occupied_z[seg_e - 1] < 0.28 {
                seg_e += 1;
            }
            let s_lo = occupied_min_z[seg_s];
            let gap_below = if seg_s > start {
                s_lo - occupied_z[seg_s - 1]
            } else {
                f32::INFINITY
            };
            if gap_below >= 0.35 {
                let mut below_3m = gap_below <= 3.00;
                if !below_3m {
                    if !loaded_fls {
                        gather_local_floors(cx, cy, &mut local_fls);
                        loaded_fls = true;
                    }
                    below_3m = local_fls.iter().any(|&fz| {
                        let d = s_lo - fz;
                        (0.35..=3.00).contains(&d)
                    });
                }
                for u in seg_s..seg_e {
                    can_float_a[u] = true;
                    has_floor_below_a[u] = below_3m;
                }
            }
            seg_s = seg_e;
        }
    }

    // 0 = unvisited, 1 = explored in current/isolated component, 2 = known attached to structure.
    let mut state_a = vec![0u8; n];
    let mut queue: Vec<usize> = Vec::with_capacity(256);
    let mut members: Vec<usize> = Vec::with_capacity(256);
    let mut xy_seen: FastHashSet<u64> = fast_set_with_capacity(128);

    for seed in 0..n {
        if !can_float_a[seed] || state_a[seed] != 0 {
            continue;
        }
        queue.clear();
        members.clear();
        state_a[seed] = 1;
        queue.push(seed);
        let mut q_head = 0usize;
        let mut attached = false;
        while q_head < queue.len() {
            let u = queue[q_head];
            q_head += 1;
            members.push(u);
            if members.len() > 800 {
                attached = true;
                break;
            }
            let c = occupied[u];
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
                        if !can_float_a[nb] || state_a[nb] == 2 {
                            attached = true;
                            break;
                        }
                        if state_a[nb] == 0 {
                            state_a[nb] = 1;
                            queue.push(nb);
                        }
                    }
                    if attached {
                        break;
                    }
                }
                if attached {
                    break;
                }
            }
            if attached {
                break;
            }
        }
        if attached {
            for &u in &queue {
                state_a[u] = 2;
            }
            continue;
        }
        let sz = members.len();
        if sz < 10 {
            continue;
        }
        xy_seen.clear();
        let mut min_z = f32::INFINITY;
        let mut max_z = f32::NEG_INFINITY;
        let mut any_floor = false;
        for &u in &members {
            let c = occupied[u];
            xy_seen.insert(pack_xy(c.x, c.y));
            min_z = min_z.min(occupied_min_z[u]);
            max_z = max_z.max(occupied_z[u]);
            any_floor |= has_floor_below_a[u];
        }
        let vox_per_col = sz as f32 / xy_seen.len().max(1) as f32;
        if any_floor && max_z - min_z >= 0.30 && vox_per_col >= 2.0 {
            for &u in &members {
                removed[u] = true;
            }
        }
    }

    // Pass B: remove lightly wall-grazing vertical floating human torsos above an observed floor.
    let mut midair_b = vec![false; n];
    let mut flz_b = vec![0.0_f32; n];
    for &(cx, cy, cs, ce) in &cols {
        let start = cs as usize;
        let end = ce as usize;
        let mut loaded_fls = false;
        let mut seg_s = start;
        while seg_s < end {
            if removed[seg_s] {
                seg_s += 1;
                continue;
            }
            let mut seg_last = seg_s;
            let mut cur = seg_s + 1;
            while cur < end {
                if !removed[cur] {
                    if occupied_min_z[cur] - occupied_z[seg_last] < 0.28 {
                        seg_last = cur;
                    } else {
                        break;
                    }
                }
                cur += 1;
            }
            let seg_e = cur;
            let s_lo = occupied_min_z[seg_s];
            let s_hi = occupied_z[seg_last];
            let mut prev_top = f32::NEG_INFINITY;
            let mut p = seg_s;
            while p > start {
                p -= 1;
                if !removed[p] {
                    prev_top = occupied_z[p];
                    break;
                }
            }
            if !loaded_fls {
                gather_local_floors(cx, cy, &mut local_fls);
                loaded_fls = true;
            }
            if let Some(&fz) = local_fls.iter().find(|&&fz| {
                let rel_lo = s_lo - fz;
                let rel_hi = s_hi - fz;
                (0.35..=1.40).contains(&rel_lo) && rel_hi <= 1.85 && prev_top <= fz + 0.25
            }) {
                for u in seg_s..seg_e {
                    if !removed[u] {
                        midair_b[u] = true;
                        flz_b[u] = fz;
                    }
                }
            }
            seg_s = seg_e;
        }
    }

    let mut seen_b = vec![false; n];
    for seed in 0..n {
        if !midair_b[seed] || seen_b[seed] {
            continue;
        }
        queue.clear();
        members.clear();
        seen_b[seed] = true;
        queue.push(seed);
        let mut q_head = 0usize;
        let mut touch6_u = 0usize;
        let mut touch_ceil = 0usize;
        let mut min_x = i32::MAX;
        let mut max_x = i32::MIN;
        let mut min_y = i32::MAX;
        let mut max_y = i32::MIN;
        let mut rel_lo = f32::INFINITY;
        let mut rel_hi = f32::NEG_INFINITY;
        xy_seen.clear();

        while q_head < queue.len() {
            let u = queue[q_head];
            q_head += 1;
            members.push(u);
            let c = occupied[u];
            xy_seen.insert(pack_xy(c.x, c.y));
            min_x = min_x.min(c.x);
            max_x = max_x.max(c.x);
            min_y = min_y.min(c.y);
            max_y = max_y.max(c.y);
            rel_lo = rel_lo.min(occupied_min_z[u] - flz_b[u]);
            rel_hi = rel_hi.max(occupied_z[u] - flz_b[u]);

            let mut u_has_touch6 = false;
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
                        if midair_b[nb] {
                            if !seen_b[nb] {
                                seen_b[nb] = true;
                                queue.push(nb);
                            }
                        } else {
                            if dx.abs() + dy.abs() + dz.abs() == 1 {
                                u_has_touch6 = true;
                            }
                            if dx == 0 && dy == 0 && dz > 0 {
                                touch_ceil += 1;
                            }
                        }
                    }
                }
            }
            if u_has_touch6 {
                touch6_u += 1;
            }
        }
        let sz = members.len();
        if !(20..=1500).contains(&sz) {
            continue;
        }
        let vox_per_col = sz as f32 / xy_seen.len().max(1) as f32;
        let min_xy = ((max_x - min_x + 1).min(max_y - min_y + 1)) as f32 * res;
        let ratio6 = touch6_u as f32 / sz as f32;
        if rel_lo >= 0.35
            && rel_hi <= 1.85
            && rel_hi - rel_lo >= 0.50
            && vox_per_col >= 2.0
            && touch_ceil == 0
            && min_xy >= 0.35
            && ratio6 <= 0.14
        {
            for &u in &members {
                removed[u] = true;
            }
        }
    }

    if removed.iter().any(|&r| r) {
        let mut w = 0usize;
        for r in 0..n {
            if !removed[r] {
                occupied[w] = occupied[r];
                occupied_z[w] = occupied_z[r];
                occupied_min_z[w] = occupied_min_z[r];
                w += 1;
            }
        }
        occupied.truncate(w);
        occupied_z.truncate(w);
        occupied_min_z.truncate(w);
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

    let mut out = map.unwrap_or_else(|| {
        let mut acc = VoxelAccumulator::new(resolution, points.len());
        for p in points {
            acc.push(f64::from(p.x), f64::from(p.y), f64::from(p.z));
        }
        acc.finish()
    });
    if resolution <= GHOST_FILTER_MAX_RES_M && out.point_count >= GHOST_FILTER_MIN_POINTS {
        filter_floating_ghosts(
            &mut out.occupied,
            &mut out.occupied_z,
            &mut out.occupied_min_z,
            resolution,
        );
    }
    out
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

/// Voxelize an already-loaded point buffer at `resolution` meters.
pub(crate) fn voxelize_loaded_points(
    points: &[LtMapPointXyz],
    resolution: f64,
) -> Result<PcdVoxelMap, PcdError> {
    if !resolution.is_finite() || resolution <= 0.0 {
        return Err(PcdError(
            "PCD voxelization resolution must be positive and finite".to_string(),
        ));
    }
    Ok(voxelize_points(points, resolution))
}

/// Choose adaptive voxel resolution from point density and outlier-trimmed XY footprint:
/// - `0.10 m` for dense buildings/stairs/courtyards (`core_area <= 3500 m^2`, `>= 50k` pts)
/// - `0.15 m` for medium urban blocks (`core_area <= 14000 m^2`, `>= 50k` pts)
/// - `0.20 m` for huge campuses or sparse/synthetic maps (`< 50k` pts)
/// Honors `LINGTU_MLS_VOXEL_RESOLUTION_M` when explicitly set in `[0.05, 0.50]`.
pub(crate) fn select_adaptive_voxel_resolution(points: &[LtMapPointXyz]) -> f64 {
    if let Ok(raw) = std::env::var("LINGTU_MLS_VOXEL_RESOLUTION_M") {
        if let Ok(v) = raw.trim().parse::<f64>() {
            if v.is_finite() && (0.05..=0.50).contains(&v) {
                return v;
            }
        }
    }
    if points.len() < 50_000 {
        return 0.20;
    }
    const SAMPLE_TARGET: usize = 4096;
    let step = (points.len() / SAMPLE_TARGET).max(1);
    let mut xs = Vec::with_capacity(SAMPLE_TARGET + 1);
    let mut ys = Vec::with_capacity(SAMPLE_TARGET + 1);
    let mut i = 0usize;
    while i < points.len() {
        let p = points[i];
        let x = f64::from(p.x);
        let y = f64::from(p.y);
        if x.is_finite() && y.is_finite() && x.abs() < MAX_COORD_ABS && y.abs() < MAX_COORD_ABS {
            xs.push(x);
            ys.push(y);
        }
        i += step;
    }
    if xs.len() < 64 {
        return 0.20;
    }
    xs.sort_unstable_by(|a, b| a.total_cmp(b));
    ys.sort_unstable_by(|a, b| a.total_cmp(b));
    let lo = xs.len() / 50;
    let hi = xs.len().saturating_sub(lo + 1);
    let span_x = (xs[hi] - xs[lo]).max(1.0);
    let span_y = (ys[hi] - ys[lo]).max(1.0);
    let core_area = span_x * span_y;
    let density = points.len() as f64 / core_area;
    if core_area <= 3_500.0 && density >= 15.0 {
        0.10
    } else if core_area <= 14_000.0 && density >= 15.0 {
        0.15
    } else {
        0.20
    }
}

/// Load optional walked trajectory poses from sibling `poses.txt` (LingTu saved-map bundle)
/// or `trajectory.txt` (TUM format). Both carry sensor XYZ in whitespace tokens `[1..4]`.
pub(crate) fn load_sibling_trajectory(map_path: &Path) -> Vec<[f64; 3]> {
    if std::env::var("LINGTU_MLS_DISABLE_TRAJ_PRIOR")
        .ok()
        .is_some_and(|v| matches!(v.trim(), "1" | "true" | "TRUE" | "yes"))
    {
        return Vec::new();
    }
    let Some(dir) = map_path.parent() else {
        return Vec::new();
    };
    let traj_path = ["poses.txt", "trajectory.txt"]
        .into_iter()
        .map(|name| dir.join(name))
        .find(|p| p.is_file());
    let Some(path) = traj_path else {
        return Vec::new();
    };
    let Ok(text) = std::fs::read_to_string(path) else {
        return Vec::new();
    };
    let mut poses = Vec::new();
    for line in text.lines() {
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let mut it = trimmed.split_whitespace();
        let _id = it.next();
        let (Some(xs), Some(ys), Some(zs)) = (it.next(), it.next(), it.next()) else {
            continue;
        };
        if let (Ok(x), Ok(y), Ok(z)) = (xs.parse::<f64>(), ys.parse::<f64>(), zs.parse::<f64>()) {
            if x.is_finite()
                && y.is_finite()
                && z.is_finite()
                && x.abs() < MAX_COORD_ABS
                && y.abs() < MAX_COORD_ABS
                && z.abs() < MAX_COORD_ABS
            {
                poses.push([x, y, z]);
            }
        }
    }
    poses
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

    // Offline ghost filter removes an isolated mid-air blob while preserving a
    // wall-attached 0.65 m lintel/doorframe and a 0.65 m 4-leg table 100% intact.
    #[test]
    fn ghost_filter_keeps_lintel_and_table() {
        let build_and_filter = |extra: &[(f64, f64, f64)]| -> PcdVoxelMap {
            let mut pts: Vec<LtMapPointXyz> = Vec::new();
            for ix in 0..40 {
                for iy in 0..40 {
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
            filter_floating_ghosts(
                &mut map.occupied,
                &mut map.occupied_z,
                &mut map.occupied_min_z,
                0.10,
            );
            map
        };

        // (a) Isolated floating mid-air ghost blob (0.62..1.42 m above floor) -> filtered out.
        let mut ghost = Vec::new();
        for ix in 16..22 {
            for iy in 16..22 {
                for iz in 0..17 {
                    ghost.push((ix as f64 * 0.10 + 0.05, iy as f64 * 0.10 + 0.05, 0.62 + iz as f64 * 0.05));
                }
            }
        }
        let map_a = build_and_filter(&ghost);
        assert!(
            map_a.occupied.iter().all(|c| c.z <= 0),
            "isolated floating mid-air ghost must be removed"
        );

        // (b) Wall-attached doorframe + 0.65 m clearance lintel -> 100% preserved.
        let mut lintel = Vec::new();
        for iy in 0..40 {
            let y = iy as f64 * 0.10 + 0.05;
            for iz in 2..=44 {
                let z = iz as f64 * 0.05;
                if y < 1.4 || y > 2.6 || z >= 0.65 {
                    lintel.push((2.05, y, z));
                }
            }
        }
        let map_b = build_and_filter(&lintel);
        assert!(
            map_b.occupied.iter().any(|c| c.x == 20 && c.y == 20 && c.z == 6),
            "wall-attached 0.65 m doorframe lintel must remain intact"
        );

        // (c) 0.65 m clearance table with 4 legs touching floor -> 100% preserved.
        let mut table = Vec::new();
        for ix in 14..=25 {
            for iy in 14..=25 {
                let x = ix as f64 * 0.10 + 0.05;
                let y = iy as f64 * 0.10 + 0.05;
                table.push((x, y, 0.65));
                table.push((x, y, 0.72));
            }
        }
        for &lx in &[1.45_f64, 2.55] {
            for &ly in &[1.45_f64, 2.55] {
                for iz in 1..=13 {
                    table.push((lx, ly, iz as f64 * 0.05));
                }
            }
        }
        let map_c = build_and_filter(&table);
        assert!(
            map_c.occupied.iter().any(|c| c.x == 20 && c.y == 20 && c.z == 6),
            "tabletop supported by legs at 0.65 m clearance must remain intact"
        );
    }
}
