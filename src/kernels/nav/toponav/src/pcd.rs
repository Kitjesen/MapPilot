//! PCD voxelizer backed by `lingtu_map_io::pcd`.
//!
//! Delegates header, ASCII, binary (with PCL page padding), and LZF
//! `binary_compressed` parsing to `lingtu_map_io::pcd`, then performs
//! parallel sharded voxelization and sparse noise-cap/speckle filtering.

use std::fmt;
use std::path::Path;

use lingtu_map_io::common::LtMapPointXyz;
use lingtu_map_io::pcd::load_pcd_file;

use crate::fast_grid::{
    fast_map_with_capacity, fast_set_with_capacity, ColumnGrid, FastHashMap, FastHashSet,
};
use crate::{LtTopoPoint, SurfaceCell};

const MAX_COORD_ABS: f64 = 100_000.0;
const PACK_BIAS: i64 = 1 << 20;
const SIBLING_TRAJ_FILES: [(u8, &str); 2] = [(1, "poses.txt"), (2, "trajectory.txt")];

#[inline]
fn coord_in_range(x: f64, y: f64, z: f64) -> bool {
    x.is_finite()
        && y.is_finite()
        && z.is_finite()
        && x.abs() < MAX_COORD_ABS
        && y.abs() < MAX_COORD_ABS
        && z.abs() < MAX_COORD_ABS
}

fn metric_bounds(point_count: usize, min: [f64; 3], max: [f64; 3]) -> MetricBounds {
    if point_count == 0 {
        MetricBounds::default()
    } else {
        MetricBounds {
            min: LtTopoPoint {
                x: min[0],
                y: min[1],
                z: min[2],
            },
            max: LtTopoPoint {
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
    pub min: LtTopoPoint,
    pub max: LtTopoPoint,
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
        self.min_z = self.min_z.min(z);
        self.max_z = self.max_z.max(z);
        self.sum_z += f64::from(z);
    }

    #[inline]
    fn merge(&mut self, other: Self) {
        self.count = self.count.saturating_add(other.count);
        self.min_z = self.min_z.min(other.min_z);
        self.max_z = self.max_z.max(other.max_z);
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

#[inline(always)]
fn same_col_dz(upper: SurfaceCell, lower: SurfaceCell) -> Option<i64> {
    (upper.x == lower.x && upper.y == lower.y).then(|| i64::from(upper.z) - i64::from(lower.z))
}

/// Filter Gaussian-tail cap voxels and isolated 1-2pt floating speckles from sorted voxel runs.
/// Preserves >=3pt open-riser stair treads, walls, curbs, and sparse clouds (and >=2pt cells
/// at fine resolutions < 0.18 m where voxel area is 4x smaller).
fn filter_voxel_runs(
    runs: &[(SurfaceCell, VoxelStats)],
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
    let has_dense_floor = |cell: SurfaceCell, mut j: usize, min_floor: u32, scaled_pts: u64| -> bool {
        while j > 0 {
            j -= 1;
            let (pc, ps) = runs[j];
            if same_col_dz(cell, pc).is_none_or(|dz| dz > floor_dz_cap) {
                break;
            }
            if ps.count >= min_floor && scaled_pts <= u64::from(ps.count) {
                return true;
            }
        }
        false
    };
    for i in 0..runs.len() {
        let (cell, stats) = runs[i];
        let count = stats.count;
        let has_below = i > 0 && same_col_dz(cell, runs[i - 1].0) == Some(1);
        let has_above = i + 1 < runs.len() && same_col_dz(runs[i + 1].0, cell) == Some(1);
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
        let sparse_noise = if count <= 2 && !has_below && !has_above {
            has_dense_floor(cell, i, if fine_grid { 12 } else { 10 }, u64::from(count) * 8)
        } else if count == 1 {
            if !has_below && has_above && runs[i + 1].1.count == 1 {
                let has_above2 =
                    i + 2 < runs.len() && same_col_dz(runs[i + 2].0, cell) == Some(2);
                !has_above2 && has_dense_floor(cell, i, 15, 20)
            } else if has_below && !has_above && runs[i - 1].1.count == 1 {
                let has_below2 =
                    i >= 2 && same_col_dz(runs[i - 1].0, runs[i - 2].0) == Some(1);
                !has_below2 && has_dense_floor(cell, i - 1, 15, 20)
            } else {
                false
            }
        } else {
            false
        };
        if sparse_noise {
            continue;
        }
        occupied.push(cell);
        occupied_z.push(stats.surface_z());
        occupied_min_z.push(stats.min_z);
        occupied_max_z.push(stats.max_z);
    }
    (occupied, occupied_z, occupied_min_z, occupied_max_z)
}

const PARALLEL_VOXEL_MIN_POINTS: usize = 32_768;
const VOXEL_L1_SLOTS: usize = 16_384;
const VOXEL_L1_MASK: usize = VOXEL_L1_SLOTS - 1;

#[repr(C)]
#[derive(Clone, Copy)]
struct VoxelEntry {
    cell: SurfaceCell,
    count: u32,
    min_z: f32,
    max_z: f32,
    sum_z: f64,
}

impl VoxelEntry {
    const EMPTY: Self = Self {
        cell: SurfaceCell { x: 0, y: 0, z: 0 },
        count: 0,
        min_z: 0.0,
        max_z: 0.0,
        sum_z: 0.0,
    };

    #[inline(always)]
    fn single(cell: SurfaceCell, z: f32) -> Self {
        Self {
            cell,
            count: 1,
            min_z: z,
            max_z: z,
            sum_z: f64::from(z),
        }
    }

    #[inline(always)]
    fn add_point(&mut self, z: f32) {
        self.count = self.count.saturating_add(1);
        self.min_z = self.min_z.min(z);
        self.max_z = self.max_z.max(z);
        self.sum_z += f64::from(z);
    }

    #[inline(always)]
    fn stats(self) -> VoxelStats {
        VoxelStats {
            count: self.count,
            min_z: self.min_z,
            max_z: self.max_z,
            sum_z: self.sum_z,
        }
    }
}

#[inline(always)]
fn voxel_l1_slot(c: SurfaceCell) -> usize {
    let h = (c.x as u32 as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15)
        ^ (c.y as u32 as u64).wrapping_mul(0xbf58_476d_1ce4_e5b9)
        ^ (c.z as u32 as u64).wrapping_mul(0x94d0_49bb_1331_11eb);
    ((h ^ (h >> 32)) as usize) & VOXEL_L1_MASK
}

#[inline(always)]
fn shard_of_cx(cx: i32, splitters: &[i32]) -> usize {
    splitters.partition_point(|&s| cx >= s)
}

fn voxelize_points_serial(points: &[LtMapPointXyz], resolution: f64) -> PcdVoxelMap {
    let mut counts: FastHashMap<SurfaceCell, VoxelStats> =
        fast_map_with_capacity((points.len() / 8).clamp(64, 4_000_000));
    let (mut min, mut max, mut point_count) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3], 0usize);
    let mut last: Option<(SurfaceCell, VoxelStats)> = None;
    let flush = |counts: &mut FastHashMap<SurfaceCell, VoxelStats>, (lc, ls): (SurfaceCell, VoxelStats)| {
        counts.entry(lc).and_modify(|e| e.merge(ls)).or_insert(ls);
    };

    for p in points {
        let coords = [f64::from(p.x), f64::from(p.y), f64::from(p.z)];
        if !coord_in_range(coords[0], coords[1], coords[2]) {
            continue;
        }
        point_count += 1;
        for k in 0..3 {
            min[k] = min[k].min(coords[k]);
            max[k] = max[k].max(coords[k]);
        }
        // Center each voxel's top surface `(cz + 1) * resolution` on sampled floor height.
        let cell = SurfaceCell::new(
            (coords[0] / resolution).floor() as i32,
            (coords[1] / resolution).floor() as i32,
            (coords[2] / resolution - 0.5).floor() as i32,
        );
        match last.as_mut() {
            Some((lc, ls)) if *lc == cell => ls.add_point(p.z),
            _ => {
                let fresh = VoxelStats { count: 1, min_z: p.z, max_z: p.z, sum_z: f64::from(p.z) };
                if let Some(prev) = last.replace((cell, fresh)) {
                    flush(&mut counts, prev);
                }
            }
        }
    }
    if let Some(prev) = last {
        flush(&mut counts, prev);
    }
    let mut runs: Vec<(SurfaceCell, VoxelStats)> = counts.into_iter().collect();
    runs.sort_unstable_by_key(|&(cell, _)| cell);
    let (occupied, occupied_z, occupied_min_z, occupied_max_z) =
        filter_voxel_runs(&runs, resolution);
    PcdVoxelMap {
        occupied,
        occupied_z,
        occupied_min_z,
        occupied_max_z,
        bounds: metric_bounds(point_count, min, max),
        point_count,
    }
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
    // Physical-core count avoids SMT L2 thrashing of the 256 KB per-worker combiner.
    let workers = if points.len() >= PARALLEL_VOXEL_MIN_POINTS {
        crate::fast_grid::compute_workers().min(8)
    } else {
        1
    };
    if workers <= 1 {
        return voxelize_points_serial(points, resolution);
    }

    // Build balanced cx quantile splitters so every (cx, cy) column stays within one shard
    // and shards are strictly ordered by cx (eliminating any global sort or merge).
    let target_shards = (workers * 3).clamp(16, 24);
    let mut sample_cx = Vec::with_capacity(512);
    let sample_step = (points.len() / 512).max(1);
    let mut si = 0usize;
    while si < points.len() {
        let p = points[si];
        let (x, y, z) = (f64::from(p.x), f64::from(p.y), f64::from(p.z));
        if coord_in_range(x, y, z) {
            sample_cx.push((x / resolution).floor() as i32);
        }
        si += sample_step;
    }
    sample_cx.sort_unstable();
    let mut splitters = Vec::with_capacity(target_shards);
    if sample_cx.len() >= 2 {
        for k in 1..target_shards {
            let v = sample_cx[(k * sample_cx.len()) / target_shards];
            if splitters.last() != Some(&v) {
                splitters.push(v);
            }
        }
    }
    let num_shards = splitters.len() + 1;
    let splitters_ref = splitters.as_slice();

    // Phase 1: parallel chunk scan with a 32-byte x 16384 (512 KB) L2-resident combiner per worker.
    let chunk_len = points.len().div_ceil(workers);
    let pre_cap = (chunk_len / (num_shards * 4)).clamp(128, 16_384);
    let phase1: Vec<(Vec<Vec<VoxelEntry>>, [f64; 3], [f64; 3], usize)> =
        crate::fast_grid::parallel_map_workers(workers, |tid, _| {
            let start = tid * chunk_len;
            let end = (start + chunk_len).min(points.len());
            let slice = if start < end { &points[start..end] } else { &[] };
            let mut cache = vec![VoxelEntry::EMPTY; VOXEL_L1_SLOTS];
            let mut shards: Vec<Vec<VoxelEntry>> = (0..num_shards)
                .map(|_| Vec::with_capacity(pre_cap))
                .collect();
            let (mut min, mut max, mut count) =
                ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3], 0usize);
            for p in slice {
                let coords = [f64::from(p.x), f64::from(p.y), f64::from(p.z)];
                if !coord_in_range(coords[0], coords[1], coords[2]) {
                    continue;
                }
                count += 1;
                min[0] = min[0].min(coords[0]);
                max[0] = max[0].max(coords[0]);
                min[1] = min[1].min(coords[1]);
                max[1] = max[1].max(coords[1]);
                min[2] = min[2].min(coords[2]);
                max[2] = max[2].max(coords[2]);
                let cell = SurfaceCell::new(
                    (coords[0] / resolution).floor() as i32,
                    (coords[1] / resolution).floor() as i32,
                    (coords[2] / resolution - 0.5).floor() as i32,
                );
                let slot = voxel_l1_slot(cell);
                let entry = &mut cache[slot];
                if entry.count == 0 {
                    *entry = VoxelEntry::single(cell, p.z);
                } else if entry.cell == cell {
                    entry.add_point(p.z);
                } else {
                    let s = shard_of_cx(entry.cell.x, splitters_ref);
                    shards[s].push(*entry);
                    *entry = VoxelEntry::single(cell, p.z);
                }
            }
            for entry in cache {
                if entry.count != 0 {
                    let s = shard_of_cx(entry.cell.x, splitters_ref);
                    shards[s].push(entry);
                }
            }
            (shards, min, max, count)
        });

    let (mut min, mut max, mut point_count) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3], 0usize);
    for (_, tmin, tmax, tc) in &phase1 {
        point_count += *tc;
        for k in 0..3 {
            min[k] = min[k].min(tmin[k]);
            max[k] = max[k].max(tmax[k]);
        }
    }

    // Phase 2: parallel per-shard L2-hot reduction, sort, and column noise filtering.
    // Move shard buckets into per-shard Mutex slots so workers consume and drop Phase 1 buffers
    // in parallel instead of sequentially freeing 40+ MB on the main thread.
    let mut shard_inputs: Vec<Vec<Vec<VoxelEntry>>> =
        (0..num_shards).map(|_| Vec::with_capacity(workers)).collect();
    for (mut sh, _, _, _) in phase1 {
        for (s, bucket) in sh.drain(..).enumerate() {
            if !bucket.is_empty() {
                shard_inputs[s].push(bucket);
            }
        }
    }
    let shard_slots: Vec<std::sync::Mutex<Option<Vec<Vec<VoxelEntry>>>>> = shard_inputs
        .into_iter()
        .map(|v| std::sync::Mutex::new(Some(v)))
        .collect();
    let next_shard = std::sync::atomic::AtomicUsize::new(0);
    let slots_ref = shard_slots.as_slice();
    let next_ref = &next_shard;
    let shard_workers = workers.min(num_shards);
    let per_worker_out: Vec<Vec<(usize, Vec<SurfaceCell>, Vec<f32>, Vec<f32>, Vec<f32>)>> =
        crate::fast_grid::parallel_map_workers(shard_workers, |_, _| {
            let mut out = Vec::new();
            loop {
                let s = next_ref.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                if s >= num_shards {
                    break;
                }
                let buckets = slots_ref[s]
                    .lock()
                    .unwrap_or_else(|e| e.into_inner())
                    .take()
                    .unwrap_or_default();
                let est: usize = buckets.iter().map(Vec::len).sum();
                if est == 0 {
                    continue;
                }
                let mut counts: FastHashMap<SurfaceCell, VoxelStats> =
                    fast_map_with_capacity((est / 2).max(64));
                for bucket in buckets {
                    for e in bucket {
                        let st = e.stats();
                        counts
                            .entry(e.cell)
                            .and_modify(|cur| cur.merge(st))
                            .or_insert(st);
                    }
                }
                let mut runs: Vec<(SurfaceCell, VoxelStats)> = counts.into_iter().collect();
                runs.sort_unstable_by_key(|&(cell, _)| cell);
                let (occ, occ_z, occ_min_z, occ_max_z) = filter_voxel_runs(&runs, resolution);
                out.push((s, occ, occ_z, occ_min_z, occ_max_z));
            }
            out
        });

    let mut ordered: Vec<(usize, Vec<SurfaceCell>, Vec<f32>, Vec<f32>, Vec<f32>)> =
        per_worker_out.into_iter().flatten().collect();
    ordered.sort_unstable_by_key(|e| e.0);
    let total_occ: usize = ordered.iter().map(|e| e.1.len()).sum();
    let mut occupied = Vec::with_capacity(total_occ);
    let mut occupied_z = Vec::with_capacity(total_occ);
    let mut occupied_min_z = Vec::with_capacity(total_occ);
    let mut occupied_max_z = Vec::with_capacity(total_occ);
    for (_, occ, oz, omin, omax) in ordered {
        occupied.extend_from_slice(&occ);
        occupied_z.extend_from_slice(&oz);
        occupied_min_z.extend_from_slice(&omin);
        occupied_max_z.extend_from_slice(&omax);
    }

    PcdVoxelMap {
        occupied,
        occupied_z,
        occupied_min_z,
        occupied_max_z,
        bounds: metric_bounds(point_count, min, max),
        point_count,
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
fn col_range(grid: &ColumnGrid<(i32, u32)>, cx: i32, cy: i32) -> Option<(usize, usize)> {
    let lvls = grid.get(cx, cy)?;
    let cs = lvls[0].1 as usize;
    Some((cs, cs + lvls.len()))
}

#[inline]
fn for_each_floor_voxel(occupied_z: &[f32], cs: usize, ce: usize, mut f: impl FnMut(f32)) {
    for k in cs..ce {
        let zk = occupied_z[k];
        // Skip stacked wall/leg/body voxels sitting 0.05..0.45 m above a floor.
        let has_close_lower = (cs..k).rev().any(|p| (0.05..=0.45).contains(&(zk - occupied_z[p])));
        if !has_close_lower {
            f(zk);
        }
    }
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

    let grid = ColumnGrid::from_sorted_indexed(&map.occupied);

    // Estimate sensor height above ground from measured floor returns under trajectory poses.
    let Some(sensor_h) = estimate_trajectory_sensor_height(
        trajectory,
        resolution,
        support_height_hint_m,
        |cx, cy, visit| {
            if let Some((cs, ce)) = col_range(&grid, cx, cy) {
                for_each_floor_voxel(&map.occupied_z, cs, ce, visit);
            }
        },
    ) else {
        return;
    };

    let (mut samples, mut probe_gz) = (Vec::with_capacity(trajectory.len() * 4), Vec::with_capacity(32));
    for (idx, &a) in trajectory.iter().enumerate() {
        samples.push(a);
        if let Some(&b) = trajectory.get(idx + 1) {
            let d3 = (b[0] - a[0]).hypot(b[1] - a[1]).hypot(b[2] - a[2]);
            if d3 > 0.10 && d3 <= 1.80 {
                let steps = (d3 / 0.10).ceil() as usize;
                for s in 1..steps {
                    let t = s as f64 / steps as f64;
                    samples.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]);
                }
            }
        }
    }

    // Project walked trajectory proximity onto existing occupied columns keyed by `cs`.
    const CORRIDOR_OUTER_R: f32 = 1.15;
    let r_cells = (f64::from(CORRIDOR_OUTER_R) / resolution).ceil() as i32;
    let r_probe = trajectory_probe_radius(resolution);
    let mut col_traj: FastHashMap<u32, (u32, Vec<(f32, f32, f32, f32)>)> =
        fast_map_with_capacity((samples.len() * 8).min(n / 3 + 1));
    for &[sx, sy, sz] in &samples {
        let (mut fz, pz) = (sz as f32 - sensor_h, sz as f32);
        let (cx0, cy0) = ((sx / resolution).floor() as i32, (sy / resolution).floor() as i32);
        // Probe observed ground under the sample so crouched/lying poses never carve floor.
        probe_gz.clear();
        for dx in -r_probe..=r_probe {
            for dy in -r_probe..=r_probe {
                if let Some((cs, ce)) = col_range(&grid, cx0 + dx, cy0 + dy) {
                    for_each_floor_voxel(&map.occupied_z, cs, ce, |gz| {
                        if gz >= fz - 0.50 && gz <= pz + 0.10 {
                            probe_gz.push(gz);
                        }
                    });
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
                let (cx, cy) = (cx0 + dx, cy0 + dy);
                let Some((cs, ce)) = col_range(&grid, cx, cy) else {
                    continue;
                };
                let dxy = ((cx as f64 + 0.5) * resolution - sx)
                    .hypot((cy as f64 + 0.5) * resolution - sy) as f32;
                if dxy > CORRIDOR_OUTER_R {
                    continue;
                }
                let (_, list) = col_traj.entry(cs as u32).or_insert_with(|| (ce as u32, Vec::new()));
                match list.iter_mut().find(|e| (e.1 - fz).abs() < 1.50) {
                    Some(entry) if dxy < entry.0 => *entry = (dxy, fz, pz, gz_ref),
                    Some(_) => {}
                    None => list.push((dxy, fz, pz, gz_ref)),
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

    // Check whether voxel `k` in sorted column `cs..ce` is vertically contiguous (<= 2-voxel
    // gap) with floor-level structure (`fz + 0.12..0.35`) or overhead ceiling (`fz + 1.80..2.00`).
    let voxel_attached = |cs: usize, ce: usize, k: usize, fz: f32| -> bool {
        let is_low = |j: usize| map.occupied_max_z[j] > fz + 0.12 && map.occupied_min_z[j] < fz + 0.35;
        let is_hi = |j: usize| map.occupied_max_z[j] > fz + 1.80 && map.occupied_min_z[j] < fz + 2.00;
        if is_low(k) || is_hi(k) {
            return true;
        }
        let mut j = k;
        while j > cs && map.occupied[j].z - map.occupied[j - 1].z <= 2 {
            j -= 1;
            if is_low(j) {
                return true;
            }
        }
        let mut j = k;
        while j + 1 < ce && map.occupied[j + 1].z - map.occupied[j].z <= 2 {
            j += 1;
            if is_hi(j) {
                return true;
            }
        }
        false
    };

    // Zone 1 (TGS filterExecutedBody) + Zone 2 floating operator-trail candidate marking.
    for (&cs_u32, &(ce_u32, ref entries)) in &col_traj {
        let (cs, ce) = (cs_u32 as usize, ce_u32 as usize);
        for &(dxy, fz, pz, gz_ref) in entries {
            let zone1_hi = (pz + 0.12).min(fz + 0.55);
            for k in cs..ce {
                let (zmin, zmax) = (map.occupied_min_z[k], map.occupied_max_z[k]);
                if dxy <= 0.25 && zmin >= fz + 0.12 && zmax <= zone1_hi {
                    if k == cs && zmax <= gz_ref + 0.08 {
                        continue;
                    }
                    removed[k] = true;
                } else if !removed[k]
                    && zmin >= fz + 0.30
                    && zmax <= fz + 1.85
                    && dxy < cand_dxy[k]
                    && !voxel_attached(cs, ce, k, fz)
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
        let (mut min_dxy, mut rel_lo, mut rel_hi) = (f32::INFINITY, f32::INFINITY, f32::NEG_INFINITY);
        let (mut outer_contacts, mut touches_ceil_above, mut touches_floor_below, mut touches_solid_wall6) =
            (0usize, 0usize, 0usize, 0usize);
        let mut too_large = false;

        while q_head < queue.len() {
            let u = queue[q_head];
            q_head += 1;
            if !too_large {
                members.push(u);
                if members.len() > 4000 {
                    too_large = true;
                }
            }
            let c = map.occupied[u];
            let fz = cand_fz[u];
            if !too_large {
                xy_seen.insert(pack_xy(c.x, c.y));
                min_dxy = min_dxy.min(cand_dxy[u]);
                rel_lo = rel_lo.min(map.occupied_min_z[u] - fz);
                rel_hi = rel_hi.max(map.occupied_max_z[u] - fz);
            }
            let mut u_touch_wall6 = false;
            for dx in -1..=1 {
                for dy in -1..=1 {
                    let Some((nb_cs, nb_ce)) = col_range(&grid, c.x + dx, c.y + dy) else {
                        continue;
                    };
                    for dz in -1..=1 {
                        if dx == 0 && dy == 0 && dz == 0 {
                            continue;
                        }
                        let Some(nb) = grid.find_index(SurfaceCell::new(c.x + dx, c.y + dy, c.z + dz))
                        else {
                            continue;
                        };
                        if removed[nb] {
                            continue;
                        }
                        if cand_dxy[nb].is_finite() {
                            if !seen[nb] {
                                seen[nb] = true;
                                queue.push(nb);
                            }
                        } else if !too_large {
                            let (nb_min, nb_max) = (map.occupied_min_z[nb], map.occupied_max_z[nb]);
                            if nb_max > fz + 1.80 {
                                touches_ceil_above += 1;
                            }
                            if dx == 0 && dy == 0 && dz < 0 && nb_max > fz + 0.08 && nb_max < fz + 0.35 {
                                touches_floor_below += 1;
                            }
                            let in_corridor = col_traj
                                .get(&(nb_cs as u32))
                                .is_some_and(|(_, lst)| lst.iter().any(|e| (e.1 - fz).abs() < 1.50));
                            if !in_corridor && nb_min >= fz + 0.30 && nb_max <= fz + 1.85 {
                                outer_contacts += 1;
                            }
                            if dx.abs() + dy.abs() + dz.abs() == 1
                                && voxel_attached(nb_cs, nb_ce, nb, fz)
                            {
                                u_touch_wall6 = true;
                            }
                        }
                    }
                }
            }
            if !too_large && u_touch_wall6 {
                touches_solid_wall6 += 1;
            }
        }
        if too_large {
            continue;
        }
        let sz = members.len();
        let sz_f = sz.max(1) as f32;
        let is_operator_torso = sz >= 10
            && min_dxy <= 0.65
            && outer_contacts <= 10
            && (outer_contacts as f32 / sz_f) <= 0.08
            && touches_ceil_above <= 8
            && (touches_ceil_above as f32 / sz_f) <= 0.02
            && touches_floor_below <= 2
            && (touches_floor_below as f32 / sz_f) <= 0.01
            && rel_lo >= 0.30
            && rel_hi <= 1.85
            && rel_hi >= 1.28
            && rel_hi - rel_lo >= 0.45
            && (sz as f32 / xy_seen.len().max(1) as f32) >= 1.5
            && (touches_solid_wall6 as f32 / sz_f) <= 0.25;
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
        let rm_indices: Vec<usize> = (0..n).filter(|&i| removed[i]).collect();
        crate::state::compact_without_indices(
            &mut map.occupied,
            [&mut map.occupied_z, &mut map.occupied_min_z, &mut map.occupied_max_z],
            &rm_indices,
        );
    }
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

/// Explicit voxel resolution override from `LINGTU_TOPO_VOXEL_RESOLUTION_M` in `[0.05, 0.50]`.
pub(crate) fn env_voxel_resolution_override() -> Option<f64> {
    let raw = std::env::var("LINGTU_TOPO_VOXEL_RESOLUTION_M").ok()?;
    let v = raw.trim().parse::<f64>().ok()?;
    (v.is_finite() && (0.05..=0.50).contains(&v)).then_some(v)
}

/// Choose adaptive voxel resolution from point density and occupied `1.0 m` XY cell area:
/// - `0.10 m` for dense buildings/stairs/courtyards (`occupied_m2 <= 3500`, `>= 50k` pts)
/// - `0.15 m` for medium urban blocks (`occupied_m2 <= 14000`, `>= 50k` pts)
/// - `0.20 m` for huge campuses or sparse/synthetic maps (`< 50k` pts)
/// Honors `LINGTU_TOPO_VOXEL_RESOLUTION_M` when explicitly set in `[0.05, 0.50]`.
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

/// True unless `LINGTU_TOPO_DISABLE_TRAJ_PRIOR` explicitly disables trajectory priors.
pub(crate) fn traj_prior_enabled() -> bool {
    !std::env::var("LINGTU_TOPO_DISABLE_TRAJ_PRIOR")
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
    coord_in_range(x, y, z).then_some([x, y, z])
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
    if !traj_prior_enabled() {
        return (0, 0, 0, false);
    }
    let Some(dir) = map_path.parent() else {
        return (0, 0, 0, true);
    };
    for (tag, name) in SIBLING_TRAJ_FILES {
        let p = dir.join(name);
        if !p.is_file() {
            continue;
        }
        let Some((len, mtime_ns)) = crate::offline::file_cache_stamp(&p) else {
            continue;
        };
        if len > 0 && has_parseable_pose_line(&p) {
            return (tag, len, mtime_ns, true);
        }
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
    for (_, name) in SIBLING_TRAJ_FILES {
        let path = dir.join(name);
        if path.is_file() {
            if let Ok(text) = std::fs::read_to_string(&path) {
                let poses = parse_trajectory_poses(&text);
                if !poses.is_empty() {
                    return poses;
                }
            }
        }
    }
    Vec::new()
}

#[cfg(test)]
mod tests {
    use super::*;
    use lingtu_map_io::pcd::parse_pcd_bytes;

    pub(crate) fn load_pcd_voxels_from_bytes(
        bytes: &[u8],
        resolution: f64,
    ) -> Result<PcdVoxelMap, PcdError> {
        if !resolution.is_finite() || resolution <= 0.0 {
            return Err(PcdError(
                "PCD voxelization resolution must be positive and finite".to_string(),
            ));
        }
        let points = parse_pcd_bytes(bytes).map_err(|e| PcdError(e.message))?;
        Ok(voxelize_points(&points, resolution))
    }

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
    fn large_binary_and_fine_coord_voxelize() {
        let n = 120_000usize;
        let mut pcd = format!(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH {n}\nHEIGHT 1\nPOINTS {n}\nDATA binary\n"
        )
        .into_bytes();
        for i in 0..n {
            let group = i / 6;
            let x = ((group % 80) as f32) * 0.20 + 0.05;
            let y = (((group / 80) % 50) as f32) * 0.20 - 5.0;
            let z = if group % 7 == 0 { 3.60_f32 } else { 0.00_f32 };
            pcd.extend_from_slice(&x.to_le_bytes());
            pcd.extend_from_slice(&y.to_le_bytes());
            pcd.extend_from_slice(&z.to_le_bytes());
        }
        let got = load_pcd_voxels_from_bytes(&pcd, 0.20).expect("large binary");
        assert_eq!(got.point_count, n);
        assert!(got.occupied.windows(2).all(|w| w[0] < w[1]));
        assert_eq!(got.occupied.len(), got.occupied_z.len());

        // Fine-resolution large coordinates work directly without 21-bit pack overflow.
        let fine_pcd = b"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n\
1500.0 0.0 0.0\n\
-1500.0 0.0 0.0\n";
        let fine = load_pcd_voxels_from_bytes(fine_pcd, 0.001).expect("fine coord");
        assert_eq!(fine.point_count, 2);
        assert_eq!(fine.occupied.len(), 2);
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
            "lingtu_toponav_traj_fallback_{}",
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

#[cfg(test)]
pub(crate) use tests::load_pcd_voxels_from_bytes;
