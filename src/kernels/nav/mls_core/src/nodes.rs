use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Barrier, Mutex};

use crate::adjacency::CsrAdjacency;
use crate::fast_grid::{
    fast_map_with_capacity, ColumnGrid, DenseCols, DenseZCols, FastHashMap, OrderedF32,
};
use crate::surfaces::neighbors;
#[cfg(test)]
use crate::surfaces::squared_distance;
use crate::{GraphConfig, SurfaceCell};

pub(crate) const MIN_COMPONENT_CELLS: usize = 4;

const PARALLEL_WALL_CELLS: usize = 131_072;
const DELTA_STEP_MIN_CELLS: usize = 65_536;
const PARALLEL_COVER_CELLS: usize = 131_072;
const PARALLEL_STAIR_EXEMPT_CELLS: usize = 131_072;
const MAX_WALL_THREADS: usize = 4;
const MAX_DENSE_COARSE_BUCKETS: i64 = 4_000_000;
const RADIX_SORT_MIN_CELLS: usize = 4096;

type MinQueue = BinaryHeap<Reverse<(OrderedF32, u32)>>;

fn finish_wall_dijkstra(
    mut distance: Vec<f32>,
    mut queue: MinQueue,
    adjacency: &CsrAdjacency,
) -> Vec<f32> {
    if queue.is_empty() {
        return vec![0.0; distance.len()];
    }
    while let Some(Reverse((OrderedF32(cost), current_u32))) = queue.pop() {
        let current = current_u32 as usize;
        if cost > distance[current] + 1e-6 {
            continue;
        }
        for &(next_u32, edge_cost) in adjacency.neighbors(current) {
            let next = next_u32 as usize;
            let next_cost = cost + edge_cost;
            if next_cost + 1e-6 < distance[next] {
                distance[next] = next_cost;
                queue.push(Reverse((OrderedF32(next_cost), next_u32)));
            }
        }
    }
    distance
}

struct DeltaShared<'a> {
    p: usize,
    strip_len: usize,
    adjacency: &'a CsrAdjacency,
    barrier: Barrier,
    mailboxes: Vec<Mutex<Vec<(u32, f32)>>>,
    // Double-buffered by step parity so resetting the next slot cannot race with
    // sibling strips reading the previous slot after barrier 2.
    next_bucket: [AtomicUsize; 2],
}

// Exact strip-partitioned Delta-Stepping (delta = 1.0): every CsrAdjacency edge has
// cost >= 1.0, so bucket `k` ([k, k + 1)) vertices already hold their final distance
// before bucket `k` starts and only relax vertices into buckets >= k + 1.
fn run_delta_strip(
    tid: usize,
    shared: &DeltaShared<'_>,
    d_ch: &mut [f32],
    init_seeds: Vec<(u32, f32)>,
) {
    let p = shared.p;
    let strip_len = shared.strip_len;
    let s_start = tid * strip_len;
    let strip_count = d_ch.len();
    let mut finalized = vec![0u8; strip_count];
    let mut buckets: Vec<Vec<u32>> = Vec::with_capacity(64);
    for (idx_u32, seed_d) in init_seeds {
        let li = idx_u32 as usize - s_start;
        if seed_d + 1e-6 < d_ch[li] {
            d_ch[li] = seed_d;
            let b = seed_d.max(0.0) as usize;
            if b >= buckets.len() {
                buckets.resize_with(b + 1, Vec::new);
            }
            buckets[b].push(idx_u32);
        }
    }
    let mut local_out: Vec<Vec<(u32, f32)>> = (0..p).map(|_| Vec::new()).collect();
    let mut k = 0usize;
    let mut step = 0usize;

    loop {
        if k < buckets.len() && !buckets[k].is_empty() {
            let cur_bucket = std::mem::take(&mut buckets[k]);
            for u_u32 in cur_bucket {
                let u = u_u32 as usize;
                let li = u - s_start;
                if finalized[li] != 0 {
                    continue;
                }
                finalized[li] = 1;
                let d = d_ch[li];
                for &(next_u32, edge_cost) in shared.adjacency.neighbors(u) {
                    debug_assert!(edge_cost >= 1.0);
                    let next = next_u32 as usize;
                    let nd = d + edge_cost;
                    let nli = next.wrapping_sub(s_start);
                    if nli < strip_count {
                        if nd + 1e-6 < d_ch[nli] {
                            d_ch[nli] = nd;
                            let b = (nd as usize).max(k + 1);
                            if b >= buckets.len() {
                                buckets.resize_with(b + 1, Vec::new);
                            }
                            buckets[b].push(next_u32);
                        }
                    } else {
                        let dst = next / strip_len;
                        local_out[dst].push((next_u32, nd));
                    }
                }
            }
        }

        for (dst, out) in local_out.iter_mut().enumerate() {
            if !out.is_empty() {
                let mut mb = shared.mailboxes[tid * p + dst].lock().unwrap();
                std::mem::swap(&mut *mb, out);
            }
        }
        let slot = step & 1;
        if tid == 0 {
            shared.next_bucket[slot].store(usize::MAX, Ordering::Relaxed);
        }

        shared.barrier.wait();

        for src in 0..p {
            if src == tid {
                continue;
            }
            let mut mb = shared.mailboxes[src * p + tid].lock().unwrap();
            if mb.is_empty() {
                continue;
            }
            for &(next_u32, nd) in mb.iter() {
                let nli = next_u32 as usize - s_start;
                if nd + 1e-6 < d_ch[nli] {
                    d_ch[nli] = nd;
                    let b = (nd as usize).max(k + 1);
                    if b >= buckets.len() {
                        buckets.resize_with(b + 1, Vec::new);
                    }
                    buckets[b].push(next_u32);
                }
            }
            mb.clear();
        }

        let mut local_next = usize::MAX;
        for (b, bucket) in buckets.iter().enumerate().skip(k + 1) {
            if !bucket.is_empty() {
                local_next = b;
                break;
            }
        }
        if local_next != usize::MAX {
            shared.next_bucket[slot].fetch_min(local_next, Ordering::Relaxed);
        }

        shared.barrier.wait();

        let global_next = shared.next_bucket[slot].load(Ordering::Relaxed);
        if global_next == usize::MAX {
            break;
        }
        k = global_next;
        step += 1;
    }
}

fn delta_step_wall_distances(
    n: usize,
    adjacency: &CsrAdjacency,
    strip_len: usize,
    seeds_per_strip: Vec<Vec<(u32, f32)>>,
) -> Vec<f32> {
    let p = seeds_per_strip.len();
    debug_assert!(p >= 2 && strip_len > 0 && n > 0);
    debug_assert_eq!(p, n.div_ceil(strip_len));
    let mut distance = vec![f32::INFINITY; n];
    let shared = DeltaShared {
        p,
        strip_len,
        adjacency,
        barrier: Barrier::new(p),
        mailboxes: (0..p * p).map(|_| Mutex::new(Vec::new())).collect(),
        next_bucket: [
            AtomicUsize::new(usize::MAX),
            AtomicUsize::new(usize::MAX),
        ],
    };
    std::thread::scope(|scope| {
        let mut chunks = distance.chunks_mut(strip_len).zip(seeds_per_strip);
        let (first_d_ch, first_seeds) = chunks.next().unwrap();
        let shared_ref = &shared;
        let mut handles = Vec::with_capacity(p - 1);
        for (offset, (d_ch, init_seeds)) in chunks.enumerate() {
            let tid = offset + 1;
            handles.push(scope.spawn(move || {
                run_delta_strip(tid, shared_ref, d_ch, init_seeds);
            }));
        }
        run_delta_strip(0, shared_ref, first_d_ch, first_seeds);
        for h in handles {
            h.join().expect("wall delta-step worker panicked");
        }
    });
    distance
}

/// Metric occupied-voxel clearance context for Z-phase-invariant wall detection.
#[derive(Clone, Copy)]
pub(crate) struct MetricOccClearance<'a> {
    pub(crate) grid: &'a ColumnGrid<(i32, u32)>,
    pub(crate) min_z: &'a [f32],
    pub(crate) max_z: &'a [f32],
    pub(crate) clearance_m: f32,
}

#[derive(Clone, Copy)]
struct DenseMetricOcc<'a> {
    dense: DenseCols<'a>,
    min_z: &'a [f32],
    max_z: &'a [f32],
    clearance_m: f32,
}

/// Computes surface-graph distance to physical walls and drop-offs.
///
/// When `occupied_clearance` is supplied (`(occupied_columns, body_clearance_cells)`),
/// any neighbor column with an occupied voxel at body height
/// `(cell.z + 1)..=(cell.z + body_clearance_cells)` is immediately a physical wall
/// (even for thin 1-cell partitions). Otherwise, a missing same-layer neighbor is
/// treated as a wall/drop-off unless the same floor layer resumes within 4 cells
/// (ignoring unrelated upper/lower floor decks such as 2F ceilings above 1F shadows).
#[cfg(test)]
pub(crate) fn wall_distances_grid_with_occupied(
    cells: &[SurfaceCell],
    adjacency: &CsrAdjacency,
    columns: &ColumnGrid<(i32, u32)>,
    step_cells: i32,
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
    metric_step: Option<(&[f32], f32)>,
) -> Vec<f32> {
    wall_distances_grid_with_occupied_metric(
        cells,
        adjacency,
        columns,
        step_cells,
        occupied_clearance,
        None,
        metric_step,
        0.20,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn wall_distances_grid_with_occupied_metric(
    cells: &[SurfaceCell],
    adjacency: &CsrAdjacency,
    columns: &ColumnGrid<(i32, u32)>,
    step_cells: i32,
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
    metric_occ: Option<MetricOccClearance<'_>>,
    metric_step: Option<(&[f32], f32)>,
    resolution: f64,
) -> Vec<f32> {
    let metric_step = metric_step.filter(|(zs, limit)| zs.len() == cells.len() && *limit > 0.0);
    let metric_occ = metric_occ.filter(|m| m.clearance_m > 0.0 && metric_step.is_some());
    let threads = if cells.len() >= PARALLEL_WALL_CELLS {
        std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .clamp(1, MAX_WALL_THREADS)
    } else {
        1
    };
    let dense_cols = columns.as_dense();
    if let Some(mocc) = metric_occ {
        let clr_cells = occupied_clearance.map_or(1, |(_, c)| c.max(1));
        let dense_mocc = mocc.grid.as_dense().map(|d| {
            (
                DenseMetricOcc {
                    dense: d,
                    min_z: mocc.min_z,
                    max_z: mocc.max_z,
                    clearance_m: mocc.clearance_m,
                },
                clr_cells,
            )
        });
        let mocc_arg = Some((mocc, clr_cells));
        return wall_distances_dispatch(
            cells,
            adjacency,
            columns,
            dense_cols,
            step_cells,
            mocc_arg,
            dense_mocc,
            metric_step,
            resolution,
            threads,
        );
    }
    let dense_occ = occupied_clearance.and_then(|(g, clr)| g.as_dense_z().map(|d| (d, clr)));
    wall_distances_dispatch(
        cells,
        adjacency,
        columns,
        dense_cols,
        step_cells,
        occupied_clearance,
        dense_occ,
        metric_step,
        resolution,
        threads,
    )
}

#[allow(clippy::too_many_arguments)]
fn wall_distances_dispatch<O: OccLookup + Send + Sync, OD: OccLookup + Send + Sync>(
    cells: &[SurfaceCell],
    adjacency: &CsrAdjacency,
    columns: &ColumnGrid<(i32, u32)>,
    dense_cols: Option<DenseCols<'_>>,
    step_cells: i32,
    occ: Option<(O, i32)>,
    dense_occ: Option<(OD, i32)>,
    metric_step: Option<(&[f32], f32)>,
    resolution: f64,
    threads: usize,
) -> Vec<f32> {
    if threads <= 1 {
        let mut distance = vec![f32::INFINITY; cells.len()];
        let mut queue = MinQueue::new();
        if let Some(dc) = dense_cols {
            let has_occ = occ.is_some();
            if !has_occ || dense_occ.is_some() {
                for (index, &cell) in cells.iter().enumerate() {
                    if let Some(sd) = wall_seed_distance(
                        index,
                        cell,
                        dc,
                        step_cells,
                        dense_occ,
                        metric_step,
                        resolution,
                    ) {
                        distance[index] = sd;
                        queue.push(Reverse((OrderedF32(sd), index as u32)));
                    }
                }
            } else {
                for (index, &cell) in cells.iter().enumerate() {
                    if let Some(sd) = wall_seed_distance(
                        index,
                        cell,
                        columns,
                        step_cells,
                        occ,
                        metric_step,
                        resolution,
                    ) {
                        distance[index] = sd;
                        queue.push(Reverse((OrderedF32(sd), index as u32)));
                    }
                }
            }
        } else {
            for (index, &cell) in cells.iter().enumerate() {
                if let Some(sd) = wall_seed_distance(
                    index,
                    cell,
                    columns,
                    step_cells,
                    occ,
                    metric_step,
                    resolution,
                ) {
                    distance[index] = sd;
                    queue.push(Reverse((OrderedF32(sd), index as u32)));
                }
            }
        }
        return finish_wall_dijkstra(distance, queue, adjacency);
    }

    let chunk_size = cells.len().div_ceil(threads);
    let use_dense = dense_cols.is_some() && (occ.is_none() || dense_occ.is_some());
    let seeds_per_chunk: Vec<Vec<(u32, f32)>> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(threads);
        for t in 0..threads {
            let start = t * chunk_size;
            if start >= cells.len() {
                break;
            }
            let end = (start + chunk_size).min(cells.len());
            handles.push(scope.spawn(move || {
                let mut local = Vec::new();
                if use_dense {
                    let dc = dense_cols.unwrap();
                    for (offset, &cell) in cells[start..end].iter().enumerate() {
                        if let Some(sd) = wall_seed_distance(
                            start + offset,
                            cell,
                            dc,
                            step_cells,
                            dense_occ,
                            metric_step,
                            resolution,
                        ) {
                            local.push(((start + offset) as u32, sd));
                        }
                    }
                } else {
                    for (offset, &cell) in cells[start..end].iter().enumerate() {
                        if let Some(sd) = wall_seed_distance(
                            start + offset,
                            cell,
                            columns,
                            step_cells,
                            occ,
                            metric_step,
                            resolution,
                        ) {
                            local.push(((start + offset) as u32, sd));
                        }
                    }
                }
                local
            }));
        }
        handles
            .into_iter()
            .map(|h| h.join().expect("wall seed worker panicked"))
            .collect()
    });
    if seeds_per_chunk.iter().all(Vec::is_empty) {
        return vec![0.0; cells.len()];
    }
    if cells.len() >= DELTA_STEP_MIN_CELLS && seeds_per_chunk.len() >= 2 {
        return delta_step_wall_distances(cells.len(), adjacency, chunk_size, seeds_per_chunk);
    }
    let mut distance = vec![f32::INFINITY; cells.len()];
    let mut queue = MinQueue::new();
    for chunk in seeds_per_chunk {
        for (idx_u32, sd) in chunk {
            let idx = idx_u32 as usize;
            if sd + 1e-6 < distance[idx] {
                distance[idx] = sd;
                queue.push(Reverse((OrderedF32(sd), idx_u32)));
            }
        }
    }
    finish_wall_dijkstra(distance, queue, adjacency)
}

#[inline(always)]
fn cell_step_ok(
    za: i32,
    idx_a: usize,
    zb: i32,
    idx_b: u32,
    step_cells: i32,
    metric_step: Option<(&[f32], f32)>,
) -> bool {
    if (zb - za).abs() > step_cells {
        return false;
    }
    let Some((zs, limit)) = metric_step else {
        return true;
    };
    (zs[idx_b as usize] - zs[idx_a]).abs() <= limit + 1e-4
}

#[inline(always)]
fn levels_step_ok(
    levels: &[(i32, u32)],
    za: i32,
    idx_a: usize,
    step_cells: i32,
    metric_step: Option<(&[f32], f32)>,
) -> bool {
    levels
        .iter()
        .any(|&(tz, nb_idx)| cell_step_ok(za, idx_a, tz, nb_idx, step_cells, metric_step))
}

#[inline(always)]
fn levels_step_ok_span(
    levels: &[(i32, u32)],
    za: i32,
    idx_a: usize,
    step_cells: i32,
    distance: i32,
    metric_step: Option<(&[f32], f32)>,
) -> bool {
    let max_dz = step_cells.saturating_mul(distance);
    let scaled_metric = metric_step.map(|(zs, limit)| (zs, limit * (distance as f32)));
    levels
        .iter()
        .any(|&(tz, nb_idx)| cell_step_ok(za, idx_a, tz, nb_idx, max_dz, scaled_metric))
}

/// Returns true if diagonal candidate `(dz, d_idx)` is monotonically bridged through
/// cardinal corner `corner_levels` as a real 2-step stair transition (`cell -> corner -> diag`).
/// Sheer box/curb corners, pits, walls, and flat-floor noise cannot satisfy the intermediate
/// step separation threshold (`>= 0.35 * limit` on both hops).
#[inline]
fn corner_bridges_stair(
    za: i32,
    idx_a: usize,
    dz: i32,
    d_idx: u32,
    corner_levels: &[(i32, u32)],
    step_cells: i32,
    metric_step: Option<(&[f32], f32)>,
) -> bool {
    for &(cz, c_idx) in corner_levels {
        if !cell_step_ok(za, idx_a, cz, c_idx, step_cells, metric_step)
            || !cell_step_ok(cz, c_idx as usize, dz, d_idx, step_cells, metric_step)
        {
            continue;
        }
        if let Some((zs, limit)) = metric_step {
            let z0 = zs[idx_a];
            let zc = zs[c_idx as usize];
            let z1 = zs[d_idx as usize];
            let d0 = zc - z0;
            let d1 = z1 - zc;
            let min_hop = 0.35 * limit;
            if ((d0 >= min_hop && d1 >= min_hop) || (d0 <= -min_hop && d1 <= -min_hop))
                && (z1 - z0).abs() <= 2.0 * limit + 1e-4
            {
                return true;
            }
        } else if (za < cz && cz < dz) || (za > cz && cz > dz) {
            return true;
        }
    }
    false
}

trait LevelLookup<'a>: Copy {
    fn levels_at(self, x: i32, y: i32) -> Option<&'a [(i32, u32)]>;
}

impl<'a> LevelLookup<'a> for DenseCols<'a> {
    #[inline(always)]
    fn levels_at(self, x: i32, y: i32) -> Option<&'a [(i32, u32)]> {
        self.get_levels(x, y)
    }
}

impl<'a> LevelLookup<'a> for &'a ColumnGrid<(i32, u32)> {
    #[inline(always)]
    fn levels_at(self, x: i32, y: i32) -> Option<&'a [(i32, u32)]> {
        self.get(x, y)
    }
}

trait OccLookup: Copy {
    fn occupied_above(self, x: i32, y: i32, z_excl_lo: i32, z_incl_hi: i32, base_z_m: f32) -> bool;
    fn surface_within_clearance(self, tz: i32, band_hi: i32, nb_z_m: f32, base_z_m: f32) -> bool;
}

impl OccLookup for DenseZCols<'_> {
    #[inline(always)]
    fn occupied_above(self, x: i32, y: i32, z_excl_lo: i32, z_incl_hi: i32, _base_z_m: f32) -> bool {
        self.has_in_band(x, y, z_excl_lo, z_incl_hi)
    }

    #[inline(always)]
    fn surface_within_clearance(self, tz: i32, band_hi: i32, _nb_z_m: f32, _base_z_m: f32) -> bool {
        tz <= band_hi
    }
}

impl OccLookup for &ColumnGrid<i32> {
    #[inline(always)]
    fn occupied_above(self, x: i32, y: i32, z_excl_lo: i32, z_incl_hi: i32, _base_z_m: f32) -> bool {
        self.get(x, y)
            .is_some_and(|zs| zs.iter().any(|&oz| oz > z_excl_lo && oz <= z_incl_hi))
    }

    #[inline(always)]
    fn surface_within_clearance(self, tz: i32, band_hi: i32, _nb_z_m: f32, _base_z_m: f32) -> bool {
        tz <= band_hi
    }
}

impl OccLookup for DenseMetricOcc<'_> {
    #[inline(always)]
    fn occupied_above(self, x: i32, y: i32, _z_excl_lo: i32, _z_incl_hi: i32, base_z_m: f32) -> bool {
        let Some(lvls) = self.dense.get_levels(x, y) else {
            return false;
        };
        let lo = base_z_m + 0.05;
        let hi = base_z_m + self.clearance_m - 1e-4;
        lvls.iter().any(|&(_, idx)| {
            let i = idx as usize;
            self.max_z[i] > lo && self.min_z[i] < hi
        })
    }

    #[inline(always)]
    fn surface_within_clearance(self, _tz: i32, _band_hi: i32, nb_z_m: f32, base_z_m: f32) -> bool {
        // Ignore lower-story floors (> 1.20 m below) so a 1-cell LiDAR shadow on an upper
        // floor/mid-landing does not stamp a fake cliff; true open drop-offs still fail
        // `resumes_same_layer` in the shadow scan and return `Some(0.0)`.
        nb_z_m > base_z_m - 1.20 && nb_z_m < base_z_m + self.clearance_m - 1e-4
    }
}

impl OccLookup for MetricOccClearance<'_> {
    #[inline(always)]
    fn occupied_above(self, x: i32, y: i32, _z_excl_lo: i32, _z_incl_hi: i32, base_z_m: f32) -> bool {
        let Some(lvls) = self.grid.get(x, y) else {
            return false;
        };
        let lo = base_z_m + 0.05;
        let hi = base_z_m + self.clearance_m - 1e-4;
        lvls.iter().any(|&(_, idx)| {
            let i = idx as usize;
            self.max_z[i] > lo && self.min_z[i] < hi
        })
    }

    #[inline(always)]
    fn surface_within_clearance(self, _tz: i32, _band_hi: i32, nb_z_m: f32, base_z_m: f32) -> bool {
        // Ignore lower-story floors (> 1.20 m below) so a 1-cell LiDAR shadow on an upper
        // floor/mid-landing does not stamp a fake cliff; true open drop-offs still fail
        // `resumes_same_layer` in the shadow scan and return `Some(0.0)`.
        nb_z_m > base_z_m - 1.20 && nb_z_m < base_z_m + self.clearance_m - 1e-4
    }
}

/// Returns the seed wall distance in grid cells when `cell` borders a wall,
/// cliff, open void, or wall-foot LiDAR shadow.
///
/// - Adjacent body-height obstacle (`occupied_above`) or incompatible lower
///   surface/cliff at `d = 1`: `Some(0.0)`.
/// - Open void where neither floor nor wall appears within `0.80 m`: `Some(0.0)`.
/// - Wall-foot LiDAR shadow (`d = 1` empty, real `occupied_above` wall at
///   `2 <= d <= wall_foot_scan` with no drop-off in between): `Some((d - 1) as f32)`
///   so doorway shadows are not double-deducted as concrete walls.
#[inline]
fn wall_seed_distance<'a, C: LevelLookup<'a>, O: OccLookup>(
    cell_idx: usize,
    cell: SurfaceCell,
    columns: C,
    step_cells: i32,
    occupied_clearance: Option<(O, i32)>,
    metric_step: Option<(&[f32], f32)>,
    resolution: f64,
) -> Option<f32> {
    let cell_z_m = metric_step.map_or(0.0_f32, |(zs, _)| zs[cell_idx]);
    let shadow_scan = if resolution.is_finite() && resolution > 0.0 {
        ((0.80 / resolution).round() as i32).clamp(4, 8)
    } else {
        4
    };
    let wall_foot_scan = if resolution.is_finite() && resolution > 0.0 {
        ((0.45 / resolution).round() as i32).clamp(2, 5)
    } else {
        2
    };
    let mut best_seed: Option<f32> = None;

    for (neighbor_x, neighbor_y) in neighbors(cell.x, cell.y) {
        let nb_levels = columns.levels_at(neighbor_x, neighbor_y);
        if nb_levels
            .is_some_and(|lvls| levels_step_ok(lvls, cell.z, cell_idx, step_cells, metric_step))
        {
            continue;
        }
        // Check if a cardinal neighbor failing the 1-hop step limit is actually a
        // 2-step stair tread monotonically bridged via a perpendicular side cell.
        if let Some(lvls) = nb_levels {
            let dx = neighbor_x - cell.x;
            let dy = neighbor_y - cell.y;
            let max_bridge_dz = step_cells.saturating_mul(2);
            let side_a = columns.levels_at(cell.x - dy, cell.y + dx);
            let side_b = columns.levels_at(cell.x + dy, cell.y - dx);
            let side_c = columns.levels_at(neighbor_x - dy, neighbor_y + dx);
            let side_d = columns.levels_at(neighbor_x + dy, neighbor_y - dx);
            let stair_bridged = lvls.iter().any(|&(tz, nb_idx)| {
                if (tz - cell.z).abs() > max_bridge_dz {
                    return false;
                }
                if let Some((occupied, clearance_cells)) = occupied_clearance {
                    let band_hi = cell.z + clearance_cells.max(1);
                    let top_z_m = metric_step
                        .map_or(cell_z_m, |(zs, _)| cell_z_m.max(zs[nb_idx as usize]));
                    if occupied.occupied_above(
                        neighbor_x,
                        neighbor_y,
                        tz.max(cell.z),
                        band_hi,
                        top_z_m,
                    ) {
                        return false;
                    }
                }
                [side_a, side_b, side_c, side_d].iter().any(|side| {
                    side.is_some_and(|sl| {
                        corner_bridges_stair(
                            cell.z,
                            cell_idx,
                            tz,
                            nb_idx,
                            sl,
                            step_cells,
                            metric_step,
                        )
                    })
                })
            });
            if stair_bridged {
                continue;
            }
        }
        if let Some((occupied, clearance_cells)) = occupied_clearance {
            let band_hi = cell.z + clearance_cells.max(1);
            if occupied.occupied_above(neighbor_x, neighbor_y, cell.z, band_hi, cell_z_m) {
                return Some(0.0);
            }
            // Immediate neighbor already has an observed surface at/below clearance height
            // that failed step check -> real cliff/ledge, not a LiDAR floor shadow.
            if nb_levels.is_some_and(|lvls| {
                lvls.iter().any(|&(tz, nb_idx)| {
                    let nb_z_m = metric_step.map_or(0.0_f32, |(zs, _)| zs[nb_idx as usize]);
                    occupied.surface_within_clearance(tz, band_hi, nb_z_m, cell_z_m)
                })
            }) {
                return Some(0.0);
            }
        } else if nb_levels.is_some() {
            return Some(0.0);
        }
        let direction = (neighbor_x - cell.x, neighbor_y - cell.y);
        let mut resumes_same_layer = false;
        let mut wall_foot_seed: Option<f32> = None;
        for distance in 2..=shadow_scan {
            let sx = cell.x + direction.0 * distance;
            let sy = cell.y + direction.1 * distance;
            if let Some(levels) = columns.levels_at(sx, sy) {
                if levels_step_ok_span(levels, cell.z, cell_idx, step_cells, distance, metric_step)
                {
                    resumes_same_layer = true;
                    break;
                }
                // Incompatible surface at/below clearance height (cliff/ledge) stops the shadow scan.
                let blocks_shadow = match occupied_clearance {
                    Some((occupied, clearance_cells)) => {
                        let band_hi = cell.z + clearance_cells.max(1);
                        levels.iter().any(|&(tz, nb_idx)| {
                            let nb_z_m =
                                metric_step.map_or(0.0_f32, |(zs, _)| zs[nb_idx as usize]);
                            occupied.surface_within_clearance(tz, band_hi, nb_z_m, cell_z_m)
                        })
                    }
                    None => true,
                };
                if blocks_shadow {
                    return Some(0.0);
                }
            }
            if distance <= wall_foot_scan {
                if let Some((occupied, clearance_cells)) = occupied_clearance {
                    let band_hi = cell.z + clearance_cells.max(1);
                    if occupied.occupied_above(sx, sy, cell.z, band_hi, cell_z_m) {
                        wall_foot_seed = Some((distance - 1) as f32);
                        break;
                    }
                }
            }
        }
        if !resumes_same_layer {
            if let Some(sd) = wall_foot_seed {
                best_seed = Some(best_seed.map_or(sd, |b| b.min(sd)));
            } else {
                return Some(0.0);
            }
        }
    }
    // Exact Euclidean corner offset for a cell diagonally adjacent to an occupied wall
    // voxel (`sqrt(2)/2 - 0.5 ≈ 0.2071` cells beyond a cardinal wall=0 cell).
    const DIAG_CORNER_SEED: f32 = std::f32::consts::FRAC_1_SQRT_2 - 0.5;
    // Also mark diagonal wall corners (`DIAG_CORNER_SEED`) and concave pit/cliff corners
    // whose diagonal neighbor is a real drop-off or incompatible ledge.
    for (dx, dy) in [(1, 1), (1, -1), (-1, 1), (-1, -1)] {
        let nx = cell.x + dx;
        let ny = cell.y + dy;
        let diag_levels = columns.levels_at(nx, ny);
        if let Some(lvls) = diag_levels {
            if levels_step_ok(lvls, cell.z, cell_idx, step_cells, metric_step) {
                continue;
            }
            let max_bridge_dz = step_cells.saturating_mul(2);
            let corner_x = columns.levels_at(cell.x + dx, cell.y);
            let corner_y = columns.levels_at(cell.x, cell.y + dy);
            let bridged = lvls.iter().any(|&(dz, d_idx)| {
                (dz - cell.z).abs() <= max_bridge_dz
                    && (corner_x.is_some_and(|cl| {
                        corner_bridges_stair(
                            cell.z,
                            cell_idx,
                            dz,
                            d_idx,
                            cl,
                            step_cells,
                            metric_step,
                        )
                    }) || corner_y.is_some_and(|cl| {
                        corner_bridges_stair(
                            cell.z,
                            cell_idx,
                            dz,
                            d_idx,
                            cl,
                            step_cells,
                            metric_step,
                        )
                    }))
            });
            if bridged {
                continue;
            }
        }
        if let Some((occupied, clearance_cells)) = occupied_clearance {
            let band_hi = cell.z + clearance_cells.max(1);
            if occupied.occupied_above(nx, ny, cell.z, band_hi, cell_z_m) {
                best_seed = Some(best_seed.map_or(DIAG_CORNER_SEED, |b| b.min(DIAG_CORNER_SEED)));
                continue;
            }
            if diag_levels.is_some_and(|lvls| {
                lvls.iter().any(|&(tz, nb_idx)| {
                    let nb_z_m = metric_step.map_or(0.0_f32, |(zs, _)| zs[nb_idx as usize]);
                    occupied.surface_within_clearance(tz, band_hi, nb_z_m, cell_z_m)
                })
            }) {
                return Some(0.0);
            }
        } else if diag_levels.is_some() {
            return Some(0.0);
        }
        let mut resumes_same_layer = false;
        let mut wall_foot_seed: Option<f32> = None;
        for distance in 2..=shadow_scan {
            let sx = cell.x + dx * distance;
            let sy = cell.y + dy * distance;
            if let Some(lvls) = columns.levels_at(sx, sy) {
                if levels_step_ok_span(lvls, cell.z, cell_idx, step_cells, distance, metric_step) {
                    resumes_same_layer = true;
                    break;
                }
                let blocks_shadow = match occupied_clearance {
                    Some((occupied, clearance_cells)) => {
                        let band_hi = cell.z + clearance_cells.max(1);
                        lvls.iter().any(|&(tz, nb_idx)| {
                            let nb_z_m =
                                metric_step.map_or(0.0_f32, |(zs, _)| zs[nb_idx as usize]);
                            occupied.surface_within_clearance(tz, band_hi, nb_z_m, cell_z_m)
                        })
                    }
                    None => true,
                };
                if blocks_shadow {
                    return Some(0.0);
                }
            }
            if distance <= wall_foot_scan {
                if let Some((occupied, clearance_cells)) = occupied_clearance {
                    let band_hi = cell.z + clearance_cells.max(1);
                    if occupied.occupied_above(sx, sy, cell.z, band_hi, cell_z_m) {
                        wall_foot_seed = Some(((distance - 1) as f32) * std::f32::consts::SQRT_2);
                        break;
                    }
                }
            }
        }
        if !resumes_same_layer {
            if let Some(sd) = wall_foot_seed {
                best_seed = Some(best_seed.map_or(sd, |b| b.min(sd)));
            } else {
                return Some(0.0);
            }
        }
    }
    best_seed
}

#[inline]
fn coarse_coord(v: i32, step: i32, shift: u8) -> i32 {
    if shift != 0 {
        v >> shift
    } else {
        v.div_euclid(step)
    }
}

enum CoarseBuckets {
    Dense {
        min_bx: i32,
        min_by: i32,
        width: usize,
        height: usize,
        shift: u8,
        heads: Vec<u32>,
        entries: Vec<(SurfaceCell, u32)>,
    },
    Sparse {
        shift: u8,
        map: FastHashMap<(i32, i32), Vec<SurfaceCell>>,
    },
}

impl CoarseBuckets {
    fn new(cells: &[SurfaceCell], step: i32) -> Self {
        let shift = if step > 1 && (step as u32).is_power_of_two() {
            step.trailing_zeros() as u8
        } else {
            0
        };
        if cells.is_empty() {
            return Self::Sparse {
                shift,
                map: fast_map_with_capacity(0),
            };
        }
        let min_bx = coarse_coord(cells[0].x, step, shift);
        let max_bx = coarse_coord(cells[cells.len() - 1].x, step, shift);
        let mut min_y = i32::MAX;
        let mut max_y = i32::MIN;
        for c in cells {
            min_y = min_y.min(c.y);
            max_y = max_y.max(c.y);
        }
        let min_by = coarse_coord(min_y, step, shift);
        let max_by = coarse_coord(max_y, step, shift);
        let span_x = i64::from(max_bx) - i64::from(min_bx) + 1;
        let span_y = i64::from(max_by) - i64::from(min_by) + 1;
        let area = span_x.saturating_mul(span_y);
        if area > 0 && area <= MAX_DENSE_COARSE_BUCKETS {
            let width = span_x as usize;
            let height = span_y as usize;
            Self::Dense {
                min_bx,
                min_by,
                width,
                height,
                shift,
                heads: vec![u32::MAX; width * height],
                entries: Vec::with_capacity((cells.len() / 8).clamp(16, 65_536)),
            }
        } else {
            Self::Sparse {
                shift,
                map: fast_map_with_capacity(cells.len() / 8 + 16),
            }
        }
    }

    #[inline]
    fn insert(&mut self, c: SurfaceCell, step: i32) {
        match self {
            Self::Dense {
                min_bx,
                min_by,
                width,
                shift,
                heads,
                entries,
                ..
            } => {
                let bx = coarse_coord(c.x, step, *shift);
                let by = coarse_coord(c.y, step, *shift);
                let slot = (by - *min_by) as usize * *width + (bx - *min_bx) as usize;
                let idx = entries.len() as u32;
                entries.push((c, heads[slot]));
                heads[slot] = idx;
            }
            Self::Sparse { shift, map } => {
                let bx = coarse_coord(c.x, step, *shift);
                let by = coarse_coord(c.y, step, *shift);
                map.entry((bx, by)).or_default().push(c);
            }
        }
    }

    #[inline]
    fn is_far(&self, c: SurfaceCell, step: i32, min_dist_sq: i64) -> bool {
        match self {
            Self::Dense {
                min_bx,
                min_by,
                width,
                height,
                shift,
                heads,
                entries,
            } => {
                let bx = coarse_coord(c.x, step, *shift);
                let by = coarse_coord(c.y, step, *shift);
                let rx = bx - *min_bx;
                let ry = by - *min_by;
                let y0 = (ry - 1).max(0) as usize;
                let y1 = ((ry + 1) as usize).min(height.saturating_sub(1));
                let x0 = (rx - 1).max(0) as usize;
                let x1 = ((rx + 1) as usize).min(width.saturating_sub(1));
                for gy in y0..=y1 {
                    let row = gy * *width;
                    for gx in x0..=x1 {
                        let mut cur = heads[row + gx];
                        while cur != u32::MAX {
                            let (o, next) = entries[cur as usize];
                            if !(o.x == c.x && o.y == c.y && o.z != c.z) {
                                let dx = i64::from(c.x - o.x);
                                let dy = i64::from(c.y - o.y);
                                let xy2 = dx * dx + dy * dy;
                                if xy2 < min_dist_sq {
                                    let dz = i64::from(c.z - o.z);
                                    if xy2 + dz * dz < min_dist_sq {
                                        return false;
                                    }
                                }
                            }
                            cur = next;
                        }
                    }
                }
                true
            }
            Self::Sparse { shift, map } => {
                let bx = coarse_coord(c.x, step, *shift);
                let by = coarse_coord(c.y, step, *shift);
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        let Some(list) = map.get(&(bx + dx, by + dy)) else {
                            continue;
                        };
                        for &o in list {
                            if o.x == c.x && o.y == c.y && o.z != c.z {
                                continue;
                            }
                            let ddx = i64::from(c.x - o.x);
                            let ddy = i64::from(c.y - o.y);
                            let xy2 = ddx * ddx + ddy * ddy;
                            if xy2 >= min_dist_sq {
                                continue;
                            }
                            let dz = i64::from(c.z - o.z);
                            if xy2 + dz * dz < min_dist_sq {
                                return false;
                            }
                        }
                    }
                }
                true
            }
        }
    }
}

// Stable 4-pass 8-bit LSD radix sort on ascending `u32` keys, preserving initial index order
// on ties. Used for descending non-negative `wall[i]` via `key = u32::MAX - wall[i].to_bits()`.
fn radix_sort_desc_wall(mut src: Vec<(u32, u32)>) -> Vec<(u32, u32)> {
    let n = src.len();
    let mut dst = vec![(0u32, 0u32); n];
    for shift in [0u32, 8, 16, 24] {
        let mut counts = [0usize; 256];
        for &(k, _) in &src {
            counts[((k >> shift) & 0xFF) as usize] += 1;
        }
        // Skip degenerate pass when every key shares the same byte.
        if counts.iter().any(|&c| c == n) {
            continue;
        }
        let mut offsets = [0usize; 256];
        let mut sum = 0usize;
        for b in 0..256 {
            offsets[b] = sum;
            sum += counts[b];
        }
        for &item in &src {
            let bucket = ((item.0 >> shift) & 0xFF) as usize;
            let pos = offsets[bucket];
            dst[pos] = item;
            offsets[bucket] = pos + 1;
        }
        std::mem::swap(&mut src, &mut dst);
    }
    src
}

/// Resolve effective continuous hard wall clearance in grid cells.
/// When `metric_wall_clearance_cells > 0.0` (PCD builds), uses the continuous center-to-center
/// clearance `(robot_radius / res - 1.0).max(0.0)`; otherwise falls back to `wall_clearance_cells`.
#[inline]
pub(crate) fn effective_wall_clearance(
    config: GraphConfig,
    metric_wall_clearance_cells: f32,
) -> f32 {
    if metric_wall_clearance_cells.is_finite() && metric_wall_clearance_cells > 0.0 {
        metric_wall_clearance_cells
    } else {
        config.wall_clearance_cells.max(0) as f32
    }
}

/// Returns true when surface cell `index` is walkable under hard wall clearance
/// or exempt as a stair/ramp transition cell (where soft quadratic wall repulsion applies).
#[inline]
pub(crate) fn cell_allowed(
    index: usize,
    wall: &[f32],
    clearance: f32,
    stair_exempt: &[u8],
) -> bool {
    wall[index] + 1e-6 >= clearance || (!stair_exempt.is_empty() && stair_exempt[index] != 0)
}

/// Mark genuine multi-step stair/steep-ramp surface cells (plus a bounded walkable
/// switchback-landing neighborhood) so narrow staircases are never sealed shut by hard
/// wall clearance, while flat rooms, single curbs, tree canopies, and narrow elevated
/// balustrades/handrails retain full clearance.
#[allow(clippy::too_many_arguments)]
pub(crate) fn compute_stair_exempt(
    cells: &[SurfaceCell],
    columns: &ColumnGrid<(i32, u32)>,
    wall: &[f32],
    config: GraphConfig,
    metric_wall_clearance_cells: f32,
    surface_z: Option<&[f32]>,
    metric_step_limit_m: f32,
    resolution: f64,
) -> Vec<u8> {
    let n = cells.len();
    let clearance = effective_wall_clearance(config, metric_wall_clearance_cells);
    if clearance <= 0.0 || n == 0 {
        return Vec::new();
    }
    let step_cells = if config.max_step_cells > 0 {
        config.max_link_cells.max(1).min(config.max_step_cells)
    } else {
        config.max_link_cells.max(1)
    };
    let res = if resolution.is_finite() && resolution > 1e-4 {
        resolution as f32
    } else {
        0.20
    };
    let sz_slice = surface_z.filter(|sz| sz.len() == n);
    let metric_limit = if sz_slice.is_some() && metric_step_limit_m > 0.0 {
        metric_step_limit_m
    } else {
        0.0
    };
    let max_slope = config.max_slope.max(0.0);
    // Smooth meter-based dilation: keep wall < 1.0 tight to immediate stair riser thresholds
    // (2 hops covers bottom/top tread + diagonal door-jamb corner without leaking onto flat
    // landings), and only dilate real centered cells (`wall >= 2` for wide robots) across
    // switchback mid-landings.
    let wall0_dilate_hops = 2usize;
    let dilate_hops = if clearance > 1.0 + 1e-3 {
        ((0.60 / f64::from(res)).round() as usize).clamp(2, 7)
    } else {
        wall0_dilate_hops
    };
    let landing_min_wall = if sz_slice.is_some() && res <= 0.12 {
        (clearance - 0.35).max(1.0)
    } else {
        (clearance - 0.85).max(1.0)
    };
    let reach_hops = ((0.42 / f64::from(res)).round() as u8).clamp(2, 5);
    let has_wall_slice = wall.len() == n;
    let xy_scale = if sz_slice.is_some() { res } else { 1.0 };

    // Smoothly interpolate stair/ramp span & slope thresholds in resolution (meters).
    let t_res = ((res - 0.10) / 0.10).clamp(0.0, 1.0);
    let min_step = if sz_slice.is_some() {
        (0.14 * res).clamp(0.020, 0.030)
    } else {
        1.0
    };
    let min_half = if sz_slice.is_some() { 0.065_f32 } else { 1.0_f32 };
    let min_stair_slope = 0.28_f32 - 0.11_f32 * t_res;
    let min_flight_span = if sz_slice.is_some() {
        0.34_f32 + 0.28_f32 * t_res
    } else {
        2.0_f32
    };
    let min_floor_wall = if sz_slice.is_some() && clearance < 1.5 {
        (clearance + 1.0).min(2.0)
    } else {
        clearance
    };

    const DIRS_8: [(i32, i32, f32); 8] = [
        (-1, 0, 1.0),
        (1, 0, 1.0),
        (0, -1, 1.0),
        (0, 1, 1.0),
        (-1, -1, std::f32::consts::SQRT_2),
        (-1, 1, std::f32::consts::SQRT_2),
        (1, -1, std::f32::consts::SQRT_2),
        (1, 1, std::f32::consts::SQRT_2),
    ];

    let dense_cols = columns.as_dense();
    let get_levels = |x: i32, y: i32| -> Option<&[(i32, u32)]> {
        if let Some(dc) = dense_cols {
            dc.get_levels(x, y)
        } else {
            columns.get(x, y)
        }
    };

    let has_corner = |x: i32, y: i32, z_lo: i32, z_hi: i32| -> bool {
        get_levels(x, y).is_some_and(|lvls| {
            lvls.iter()
                .any(|&(tz, _)| tz >= z_lo - step_cells && tz <= z_hi + step_cells)
        })
    };

    let walkable_local = |u: usize, cu: SurfaceCell, v: usize, cv: SurfaceCell, run: f32| -> bool {
        let dz = (cv.z - cu.z).abs();
        if dz > step_cells {
            return false;
        }
        if let Some(sz) = sz_slice {
            let dz_m = (sz[v] - sz[u]).abs();
            if metric_limit > 0.0 && dz_m > metric_limit + 1e-4 {
                return false;
            }
            if max_slope > 0.0 && dz_m > 0.01 {
                let eff_run_m = (run * res).max(0.28);
                if dz_m > max_slope * eff_run_m + 0.02 {
                    return false;
                }
            }
            true
        } else {
            true
        }
    };

    let z_of = |idx: usize| -> f32 {
        match sz_slice {
            Some(sz) => sz[idx],
            None => cells[idx].z as f32,
        }
    };

    // Reject isolated 1-2 cell narrow elevated crests / balustrade tops (`wall < 0.8` with
    // steep drops on opposing sides and no adjacent `wall >= 1.0` wide walkable tread).
    let is_narrow_elevated_crest = |u: usize| -> bool {
        if !has_wall_slice || wall[u] + 1e-4 >= 0.80 {
            return false;
        }
        let cu = cells[u];
        let zu = z_of(u);
        for &(dx, dy, run) in &DIRS_8 {
            if let Some(lvls) = get_levels(cu.x + dx, cu.y + dy) {
                if lvls.iter().any(|&(_, v_u32)| {
                    let v = v_u32 as usize;
                    wall[v] + 1e-4 >= 1.0 && walkable_local(u, cu, v, cells[v], run)
                }) {
                    return false;
                }
            }
        }
        let drop_thresh = if sz_slice.is_some() { 0.35_f32 } else { 2.0_f32 };
        let side_drop = |dx: i32, dy: i32| -> (bool, bool) {
            let run = if dx != 0 && dy != 0 {
                std::f32::consts::SQRT_2
            } else {
                1.0
            };
            let mut has_lower = false;
            let mut prev_idx = u;
            let mut prev_cell = cu;
            for step in 1..=2i32 {
                let nx = cu.x + dx * step;
                let ny = cu.y + dy * step;
                let Some(lvls) = get_levels(nx, ny) else {
                    return (true, has_lower);
                };
                if lvls
                    .iter()
                    .any(|&(_, v_u32)| zu - z_of(v_u32 as usize) >= drop_thresh)
                {
                    has_lower = true;
                }
                // Walkably chained continuation (including a real monotonic staircase) is NOT a drop.
                let walk_next = lvls.iter().find(|&&(_, v_u32)| {
                    let v = v_u32 as usize;
                    walkable_local(prev_idx, prev_cell, v, cells[v], run)
                });
                match walk_next {
                    None => return (true, has_lower),
                    Some(&(_, v_u32)) => {
                        let v = v_u32 as usize;
                        if wall[v] + 1e-4 >= 0.80 {
                            return (false, has_lower);
                        }
                        prev_idx = v;
                        prev_cell = cells[v];
                    }
                }
            }
            (false, has_lower)
        };
        for &(ax, ay) in &[(1, 0), (0, 1), (1, 1), (1, -1)] {
            let (d_pos, lo_pos) = side_drop(ax, ay);
            if !d_pos {
                continue;
            }
            let (d_neg, lo_neg) = side_drop(-ax, -ay);
            if d_neg && (lo_pos || lo_neg) {
                return true;
            }
        }
        false
    };

    let is_riser_seed = |u: usize| -> bool {
        if has_wall_slice && wall[u] + 1e-6 >= clearance {
            return false;
        }
        if is_narrow_elevated_crest(u) {
            return false;
        }
        let cu = cells[u];
        let zu = z_of(u);
        // Quick 1-hop pre-filter: skip flat cells before running the local reach scan.
        let mut has_1hop_step = false;
        for &(dx, dy, run) in &DIRS_8 {
            let Some(lvls) = get_levels(cu.x + dx, cu.y + dy) else {
                continue;
            };
            for &(tz, v_u32) in lvls {
                let v = v_u32 as usize;
                if (z_of(v) - zu).abs() < min_step || !walkable_local(u, cu, v, cells[v], run) {
                    continue;
                }
                if dx != 0 && dy != 0 {
                    let zlo = cu.z.min(tz);
                    let zhi = cu.z.max(tz);
                    if !has_corner(cu.x + dx, cu.y, zlo, zhi)
                        && !has_corner(cu.x, cu.y + dy, zlo, zhi)
                    {
                        continue;
                    }
                }
                has_1hop_step = true;
                break;
            }
            if has_1hop_step {
                break;
            }
        }
        if !has_1hop_step {
            return false;
        }

        // Stack-allocated bounded walkable BFS within `reach_hops` (~0.42 m) looking for
        // monotonic uphill (`>= +min_half`) and downhill (`<= -min_half`) cells on opposite
        // sides of `u` whose combined rise-to-run exceeds `min_stair_slope`.
        const MAX_LOCAL: usize = 64;
        const MAX_EXT: usize = 16;
        let mut queue = [(0u32, 0u8); MAX_LOCAL];
        let mut visited = [0u32; MAX_LOCAL];
        let mut ups = [(0i32, 0i32, 0.0_f32); MAX_EXT];
        let mut dns = [(0i32, 0i32, 0.0_f32); MAX_EXT];
        let mut q_head = 0usize;
        let mut q_tail = 1usize;
        let mut v_len = 1usize;
        let mut up_len = 0usize;
        let mut dn_len = 0usize;
        queue[0] = (u as u32, 0);
        visited[0] = u as u32;
        // For `reach_hops == 2`, single-level columns in the 5x5 window use an O(1) bitmask
        // instead of scanning `visited[..v_len]`.
        let use_5x5_mask = reach_hops == 2;
        let mut single_mask: u32 = 1u32 << 12;

        while q_head < q_tail {
            let (cur_u32, depth) = queue[q_head];
            q_head += 1;
            let cur = cur_u32 as usize;
            let ccur = cells[cur];
            let next_depth = depth + 1;
            for &(dx, dy, run) in &DIRS_8 {
                let nx = ccur.x + dx;
                let ny = ccur.y + dy;
                let Some(lvls) = get_levels(nx, ny) else {
                    continue;
                };
                let single_bit = if use_5x5_mask && lvls.len() == 1 {
                    let rx = nx - cu.x;
                    let ry = ny - cu.y;
                    if rx.abs() <= 2 && ry.abs() <= 2 {
                        let bit = 1u32 << ((rx + 2) * 5 + (ry + 2));
                        if (single_mask & bit) != 0 {
                            continue;
                        }
                        bit
                    } else {
                        0
                    }
                } else {
                    0
                };
                for &(tz, nb_u32) in lvls {
                    let nb = nb_u32 as usize;
                    if single_bit == 0 && visited[..v_len].contains(&nb_u32) {
                        continue;
                    }
                    let cnb = cells[nb];
                    if !walkable_local(cur, ccur, nb, cnb, run) {
                        continue;
                    }
                    if dx != 0 && dy != 0 {
                        let zlo = ccur.z.min(tz);
                        let zhi = ccur.z.max(tz);
                        if !has_corner(ccur.x + dx, ccur.y, zlo, zhi)
                            && !has_corner(ccur.x, ccur.y + dy, zlo, zhi)
                        {
                            continue;
                        }
                    }
                    if single_bit != 0 {
                        single_mask |= single_bit;
                    } else {
                        if v_len >= MAX_LOCAL {
                            break;
                        }
                        visited[v_len] = nb_u32;
                        v_len += 1;
                    }
                    let dz_u = z_of(nb) - zu;
                    let rx = cnb.x - cu.x;
                    let ry = cnb.y - cu.y;
                    if dz_u + 1e-4 >= min_half {
                        if up_len < MAX_EXT {
                            ups[up_len] = (rx, ry, dz_u);
                            up_len += 1;
                        }
                        let r2 = i64::from(rx * rx + ry * ry);
                        for &(dn_x, dn_y, dn_dz) in &dns[..dn_len] {
                            let dot = i64::from(rx) * i64::from(dn_x)
                                + i64::from(ry) * i64::from(dn_y);
                            if dot < 0
                                && 4 * dot * dot >= r2 * i64::from(dn_x * dn_x + dn_y * dn_y)
                            {
                                let dxy = (((rx - dn_x) as f32).hypot((ry - dn_y) as f32)) * xy_scale;
                                if dz_u - dn_dz + 1e-4 >= min_stair_slope * dxy {
                                    return true;
                                }
                            }
                        }
                    } else if -dz_u + 1e-4 >= min_half {
                        if dn_len < MAX_EXT {
                            dns[dn_len] = (rx, ry, dz_u);
                            dn_len += 1;
                        }
                        let r2 = i64::from(rx * rx + ry * ry);
                        for &(up_x, up_y, up_dz) in &ups[..up_len] {
                            let dot = i64::from(up_x) * i64::from(rx)
                                + i64::from(up_y) * i64::from(ry);
                            if dot < 0
                                && 4 * dot * dot >= i64::from(up_x * up_x + up_y * up_y) * r2
                            {
                                let dxy = (((up_x - rx) as f32).hypot((up_y - ry) as f32)) * xy_scale;
                                if up_dz - dz_u + 1e-4 >= min_stair_slope * dxy {
                                    return true;
                                }
                            }
                        }
                    }
                    if next_depth < reach_hops && q_tail < MAX_LOCAL {
                        queue[q_tail] = (nb_u32, next_depth);
                        q_tail += 1;
                    }
                }
            }
        }
        false
    };

    let threads = if n >= PARALLEL_STAIR_EXEMPT_CELLS {
        std::thread::available_parallelism()
            .map(|p| p.get())
            .unwrap_or(1)
            .clamp(1, MAX_WALL_THREADS)
    } else {
        1
    };

    let mut frontier: Vec<u32> = if threads <= 1 {
        let mut out = Vec::new();
        for u in 0..n {
            if is_riser_seed(u) {
                out.push(u as u32);
            }
        }
        out
    } else {
        let chunk_size = n.div_ceil(threads);
        let is_seed_ref = &is_riser_seed;
        let parts: Vec<Vec<u32>> = std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(threads);
            for t in 0..threads {
                let start = t * chunk_size;
                if start >= n {
                    break;
                }
                let end = (start + chunk_size).min(n);
                handles.push(scope.spawn(move || {
                    let mut local = Vec::new();
                    for u in start..end {
                        if is_seed_ref(u) {
                            local.push(u as u32);
                        }
                    }
                    local
                }));
            }
            handles
                .into_iter()
                .map(|h| h.join().expect("stair_exempt worker panicked"))
                .collect()
        });
        let total: usize = parts.iter().map(Vec::len).sum();
        let mut out = Vec::with_capacity(total);
        for part in parts {
            out.extend_from_slice(&part);
        }
        out
    };

    if frontier.is_empty() {
        return Vec::new();
    }

    // `mark[u]`: 0 = unmarked, 1 = dilated tread/throat, 2 = monotonic stair seed.
    let mut mark = vec![0u8; n];
    let mut marked_list = Vec::with_capacity(frontier.len().saturating_mul(2));
    for &u_u32 in &frontier {
        mark[u_u32 as usize] = 2;
        marked_list.push(u_u32);
    }

    let mut next_frontier = Vec::new();
    for hop in 0..dilate_hops {
        next_frontier.clear();
        for &u_u32 in &frontier {
            let u = u_u32 as usize;
            let cu = cells[u];
            for &(dx, dy, run) in &DIRS_8 {
                let Some(lvls) = get_levels(cu.x + dx, cu.y + dy) else {
                    continue;
                };
                for &(tz, v_u32) in lvls {
                    let v = v_u32 as usize;
                    let flat_landing_step = sz_slice.is_some()
                        && (z_of(v) - z_of(u)).abs() < min_step;
                    if mark[v] != 0
                        || is_narrow_elevated_crest(v)
                        || (has_wall_slice
                            && (wall[v] + 1e-6 >= clearance
                                || ((hop >= wall0_dilate_hops || flat_landing_step)
                                    && wall[v] + 1e-4 < landing_min_wall)))
                    {
                        continue;
                    }
                    let cv = cells[v];
                    if !walkable_local(u, cu, v, cv, run) {
                        continue;
                    }
                    if dx != 0 && dy != 0 {
                        let zlo = cu.z.min(tz);
                        let zhi = cu.z.max(tz);
                        if !has_corner(cu.x + dx, cu.y, zlo, zhi)
                            && !has_corner(cu.x, cu.y + dy, zlo, zhi)
                        {
                            continue;
                        }
                    }
                    mark[v] = 1;
                    marked_list.push(v_u32);
                    next_frontier.push(v_u32);
                }
            }
        }
        if next_frontier.is_empty() {
            break;
        }
        std::mem::swap(&mut frontier, &mut next_frontier);
    }

    // Greedy monotonic trace (<= 16 steps) along a connected ramp/stair continuation so
    // short `wall == 0` pinch throats inside a wider `wall >= 1` ramp inherit the full
    // flight's vertical span while flat curbs/bumps gain 0 m and stay rejected.
    let trace_slope = |start: u32, uphill: bool| -> f32 {
        let mut cur = start as usize;
        let mut cur_z = z_of(cur);
        for _ in 0..16 {
            let cc = cells[cur];
            let mut best: Option<(usize, f32)> = None;
            for &(dx, dy, run) in &DIRS_8 {
                let Some(lvls) = get_levels(cc.x + dx, cc.y + dy) else {
                    continue;
                };
                let req_dz = (min_stair_slope * run * xy_scale).max(min_step);
                for &(tz, w_u32) in lvls {
                    let w = w_u32 as usize;
                    // Only trace through walkable interior ramp/stair cells (`wall >= clearance`)
                    // or already-marked stair cells — never climb unwalkable `wall == 0` bushes.
                    if has_wall_slice && wall[w] + 1e-6 < clearance && mark[w] == 0 {
                        continue;
                    }
                    let dz = if uphill {
                        z_of(w) - cur_z
                    } else {
                        cur_z - z_of(w)
                    };
                    if dz < req_dz || !walkable_local(cur, cc, w, cells[w], run) {
                        continue;
                    }
                    if dx != 0 && dy != 0 {
                        let zlo = cc.z.min(tz);
                        let zhi = cc.z.max(tz);
                        if !has_corner(cc.x + dx, cc.y, zlo, zhi)
                            && !has_corner(cc.x, cc.y + dy, zlo, zhi)
                        {
                            continue;
                        }
                    }
                    if best.is_none_or(|(_, bd)| dz > bd) {
                        best = Some((w, dz));
                    }
                }
            }
            let Some((next, _)) = best else {
                break;
            };
            cur = next;
            cur_z = z_of(cur);
        }
        cur_z
    };

    // Fast connected-component filter over `marked_list`: require contact with at least one
    // walkable floor cell (`wall >= clearance`, O(1) array check — rejecting floating tree
    // canopies) and flight vertical span `>= min_flight_span`.
    let mut exempt = vec![0u8; n];
    let mut visited = vec![0u8; n];
    let mut stack = Vec::with_capacity(64);
    let mut comp = Vec::with_capacity(64);
    let mut any_kept = false;
    for &seed_u32 in &marked_list {
        let seed = seed_u32 as usize;
        if visited[seed] != 0 {
            continue;
        }
        visited[seed] = 1;
        stack.clear();
        comp.clear();
        stack.push(seed_u32);
        comp.push(seed_u32);
        let mut z_min = f32::INFINITY;
        let mut z_max = f32::NEG_INFINITY;
        let mut touches_floor = !has_wall_slice;
        let mut best_hi_floor: Option<(u32, f32)> = None;
        let mut best_lo_floor: Option<(u32, f32)> = None;
        while let Some(u_u32) = stack.pop() {
            let u = u_u32 as usize;
            let cu = cells[u];
            if mark[u] == 2 {
                let zu = z_of(u);
                if zu < z_min {
                    z_min = zu;
                }
                if zu > z_max {
                    z_max = zu;
                }
            }
            let need_floor_ext = z_max - z_min + 1e-4 < min_flight_span;
            for &(dx, dy, run) in &DIRS_8 {
                let Some(lvls) = get_levels(cu.x + dx, cu.y + dy) else {
                    continue;
                };
                for &(tz, v_u32) in lvls {
                    let v = v_u32 as usize;
                    let in_mark = mark[v] != 0;
                    let is_floor = !in_mark && has_wall_slice && wall[v] + 1e-6 >= clearance;
                    if !in_mark && (!is_floor || (touches_floor && !need_floor_ext)) {
                        continue;
                    }
                    if in_mark && visited[v] != 0 {
                        continue;
                    }
                    if !walkable_local(u, cu, v, cells[v], run) {
                        continue;
                    }
                    if dx != 0 && dy != 0 {
                        let zlo = cu.z.min(tz);
                        let zhi = cu.z.max(tz);
                        if !has_corner(cu.x + dx, cu.y, zlo, zhi)
                            && !has_corner(cu.x, cu.y + dy, zlo, zhi)
                        {
                            continue;
                        }
                    }
                    if in_mark {
                        visited[v] = 1;
                        stack.push(v_u32);
                        comp.push(v_u32);
                    } else {
                        if need_floor_ext {
                            let zv = z_of(v);
                            if best_hi_floor.is_none_or(|(_, z)| zv > z) {
                                best_hi_floor = Some((v_u32, zv));
                            }
                            if best_lo_floor.is_none_or(|(_, z)| zv < z) {
                                best_lo_floor = Some((v_u32, zv));
                            }
                        }
                        if !touches_floor {
                            if min_floor_wall <= clearance + 1e-3
                                || wall[v] + 1e-6 >= min_floor_wall
                            {
                                touches_floor = true;
                            } else {
                                // In strict `clearance == 1` metric mode, verify `v` borders an
                                // open interior floor (`wall >= 2`), rejecting isolated 3x3 tree
                                // canopy pockets (`wall == 1` surrounded by `wall == 0`).
                                let cv = cells[v];
                                for &(fx, fy, frun) in &DIRS_8 {
                                    if let Some(flvls) = get_levels(cv.x + fx, cv.y + fy) {
                                        if flvls.iter().any(|&(_, w_u32)| {
                                            let w = w_u32 as usize;
                                            wall[w] + 1e-6 >= min_floor_wall
                                                && walkable_local(v, cv, w, cells[w], frun)
                                        }) {
                                            touches_floor = true;
                                            break;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        let mut span = z_max - z_min;
        if touches_floor && span + 1e-4 < min_flight_span {
            let mut ext_max = z_max;
            let mut ext_min = z_min;
            if let Some((hi, _)) = best_hi_floor {
                ext_max = ext_max.max(trace_slope(hi, true));
            }
            if let Some((lo, _)) = best_lo_floor {
                ext_min = ext_min.min(trace_slope(lo, false));
            }
            span = ext_max - ext_min;
        }
        if touches_floor && span + 1e-4 >= min_flight_span {
            any_kept = true;
            for &idx_u32 in &comp {
                exempt[idx_u32 as usize] = 1;
            }
        }
    }

    if !any_kept {
        return Vec::new();
    }
    exempt
}

/// Mark allowed cells that belong to a connected allowed component of at least
/// `min_comp` cells (or containing a forced node), pruning isolated junk specks
/// before Voronoi node placement.
#[allow(clippy::too_many_arguments)]
fn compute_eligible_mask(
    cells: &[SurfaceCell],
    columns: &ColumnGrid<(i32, u32)>,
    adjacency: &CsrAdjacency,
    wall: &[f32],
    clearance: f32,
    stair_exempt: &[u8],
    is_forced: &[bool],
    min_comp: usize,
    check_hops: bool,
) -> Vec<u8> {
    let n = cells.len();
    let mut eligible = vec![0u8; n];
    let mut seen = vec![false; n];
    let mut stack = Vec::with_capacity(64);
    let mut comp = Vec::with_capacity(64);
    let mut eligible_count = 0usize;
    for seed in 0..n {
        if seen[seed] || !cell_allowed(seed, wall, clearance, stair_exempt) {
            continue;
        }
        stack.clear();
        comp.clear();
        seen[seed] = true;
        stack.push(seed);
        comp.push(seed);
        let mut has_forced = is_forced[seed];
        while let Some(u) = stack.pop() {
            let cu = cells[u];
            for &(v_u32, _) in adjacency.neighbors(u) {
                let v = v_u32 as usize;
                if seen[v] || !cell_allowed(v, wall, clearance, stair_exempt) {
                    continue;
                }
                if check_hops
                    && !crate::edges::hop_clears_wall(
                        cu,
                        cells[v],
                        columns,
                        wall,
                        stair_exempt,
                        clearance,
                    )
                {
                    continue;
                }
                seen[v] = true;
                stack.push(v);
                comp.push(v);
                has_forced |= is_forced[v];
            }
        }
        if comp.len() >= min_comp || has_forced {
            eligible_count += comp.len();
            for &idx in &comp {
                eligible[idx] = 1;
            }
        }
    }
    if eligible_count == 0 && min_comp > 1 {
        for i in 0..n {
            if cell_allowed(i, wall, clearance, stair_exempt) {
                eligible[i] = 1;
            }
        }
    }
    eligible
}

#[cfg(test)]
pub(crate) fn place_nodes_with_forced(
    cells: &[SurfaceCell],
    adjacency: &CsrAdjacency,
    columns: &ColumnGrid<(i32, u32)>,
    wall: &[f32],
    config: GraphConfig,
    forced_cells: &[SurfaceCell],
) -> Vec<usize> {
    place_nodes_with_forced_exempt(
        cells,
        adjacency,
        columns,
        wall,
        &[],
        config,
        0.0,
        forced_cells,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn place_nodes_with_forced_exempt(
    cells: &[SurfaceCell],
    adjacency: &CsrAdjacency,
    columns: &ColumnGrid<(i32, u32)>,
    wall: &[f32],
    stair_exempt: &[u8],
    config: GraphConfig,
    metric_wall_clearance_cells: f32,
    forced_cells: &[SurfaceCell],
) -> Vec<usize> {
    let spacing = config.node_spacing_cells.max(1) as i64;
    let clearance = effective_wall_clearance(config, metric_wall_clearance_cells);
    let mut nodes = forced_cells
        .iter()
        .filter_map(|cell| cells.binary_search(cell).ok())
        .collect::<Vec<_>>();
    nodes.sort_unstable();
    nodes.dedup();

    let mut is_selected = vec![false; cells.len()];
    for &idx in &nodes {
        is_selected[idx] = true;
    }

    let min_comp = if cells.len() >= MIN_COMPONENT_CELLS {
        MIN_COMPONENT_CELLS
    } else {
        1
    };
    let check_hops = clearance > 0.0;
    let eligible = compute_eligible_mask(
        cells,
        columns,
        adjacency,
        wall,
        clearance,
        stair_exempt,
        &is_selected,
        min_comp,
        check_hops,
    );

    if spacing == 1 {
        // Distinct integer XYZ cells already have squared distance at least one;
        // every eligible cell is selected so every eligible component is already covered.
        for index in 0..cells.len() {
            if !is_selected[index] && eligible[index] != 0 {
                nodes.push(index);
            }
        }
        nodes.sort_unstable();
        return nodes;
    } else if spacing == 2 {
        // At stride = 2 (min_dist_sq = 4), every suppressed cell lies at 1-cell Chebyshev
        // distance. Suppressing only graph-adjacent neighbors preserves exact 2-cell spacing
        // on open floors while preventing nodes from suppressing cells across thin walls,
        // curbs, or separate stair flights.
        let mut blocked = vec![0u64; (cells.len() + 63) >> 6];
        let mark_adj_blocked = |index: usize, blocked: &mut [u64]| {
            let c = cells[index];
            for &(nb_u32, _) in adjacency.neighbors(index) {
                let nb = nb_u32 as usize;
                let o = cells[nb];
                let dx = i64::from(c.x - o.x);
                let dy = i64::from(c.y - o.y);
                if dx == 0 && dy == 0 {
                    continue;
                }
                let dz = i64::from(c.z - o.z);
                if dx * dx + dy * dy + dz * dz < 4 {
                    if check_hops
                        && !crate::edges::hop_clears_wall(
                            c,
                            o,
                            columns,
                            wall,
                            stair_exempt,
                            clearance,
                        )
                    {
                        continue;
                    }
                    blocked[nb >> 6] |= 1u64 << (nb & 63);
                }
            }
        };
        for &idx in &nodes {
            blocked[idx >> 6] |= 1u64 << (idx & 63);
            mark_adj_blocked(idx, &mut blocked);
        }

        let sorted_order = cells.windows(2).all(|w| w[0] < w[1]);
        let mut all_non_neg = sorted_order && cells.len() >= RADIX_SORT_MIN_CELLS;
        if all_non_neg {
            let mut radix_cands: Vec<(u32, u32)> = Vec::with_capacity(cells.len());
            for index in 0..cells.len() {
                if eligible[index] == 0
                    || (blocked[index >> 6] & (1u64 << (index & 63))) != 0
                {
                    continue;
                }
                let bits = wall[index].to_bits();
                if bits > 0x7f80_0000 {
                    all_non_neg = false;
                    break;
                }
                radix_cands.push((u32::MAX - bits, index as u32));
            }
            if all_non_neg {
                let ordered = radix_sort_desc_wall(radix_cands);
                for (_, index_u32) in ordered {
                    let index = index_u32 as usize;
                    if (blocked[index >> 6] & (1u64 << (index & 63))) != 0 {
                        continue;
                    }
                    nodes.push(index);
                    is_selected[index] = true;
                    blocked[index >> 6] |= 1u64 << (index & 63);
                    mark_adj_blocked(index, &mut blocked);
                }
            }
        }
        if !all_non_neg {
            let mut candidates: Vec<(f32, u32)> = (0..cells.len())
                .filter(|&index| {
                    eligible[index] != 0
                        && (blocked[index >> 6] & (1u64 << (index & 63))) == 0
                })
                .map(|index| (wall[index], index as u32))
                .collect();
            if sorted_order {
                candidates.sort_unstable_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
            } else {
                candidates.sort_unstable_by(|a, b| {
                    b.0.total_cmp(&a.0)
                        .then(cells[a.1 as usize].cmp(&cells[b.1 as usize]))
                });
            }
            for (_, index_u32) in candidates {
                let index = index_u32 as usize;
                if (blocked[index >> 6] & (1u64 << (index & 63))) != 0 {
                    continue;
                }
                nodes.push(index);
                is_selected[index] = true;
                blocked[index >> 6] |= 1u64 << (index & 63);
                mark_adj_blocked(index, &mut blocked);
            }
        }
    } else if spacing <= 4 {
        // Hybrid suppression for spacing 3..=4:
        // - Open interior (`wall >= spacing` with dense columns): fast L2-resident Euclidean
        //   ball (guaranteed wall-safe because nearest wall is >= spacing cells away).
        // - Near walls/partitions (`wall < spacing` or sparse columns): bounded walkable
        //   `adjacency` BFS of hop depth `< spacing`, preventing cross-wall node suppression.
        let min_dist_sq = spacing * spacing;
        let step = spacing as i32;
        let max_depth = (spacing - 1) as u8;
        let spacing_f = spacing as f32;
        let dense_opt = columns.as_dense();
        let mut offsets: Vec<(i32, i32, i32)> = Vec::new();
        if dense_opt.is_some() {
            for dx in -(step - 1)..=(step - 1) {
                for dy in -(step - 1)..=(step - 1) {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    let r2 = i64::from(dx) * i64::from(dx) + i64::from(dy) * i64::from(dy);
                    if r2 < min_dist_sq {
                        let rem = (min_dist_sq - 1 - r2) as f64;
                        let mut max_dz = rem.sqrt().floor() as i32;
                        while r2 + i64::from(max_dz + 1) * i64::from(max_dz + 1) < min_dist_sq {
                            max_dz += 1;
                        }
                        while max_dz > 0
                            && r2 + i64::from(max_dz) * i64::from(max_dz) >= min_dist_sq
                        {
                            max_dz -= 1;
                        }
                        offsets.push((dx, dy, max_dz));
                    }
                }
            }
        }
        let mut blocked = vec![0u64; (cells.len() + 63) >> 6];
        let mut bfs_stamp = vec![0u32; cells.len()];
        let mut bfs_gen = 0u32;
        let mut bfs_queue: Vec<(usize, u8)> = Vec::with_capacity(64);

        let mut mark_blocked = |index: usize, blocked: &mut [u64]| {
            let c = cells[index];
            if let Some(dense) = dense_opt {
                if wall[index] + 1e-6 >= spacing_f {
                    for &(dx, dy, max_dz) in &offsets {
                        let gx = (c.x + dx).wrapping_sub(dense.min_x) as u32 as usize;
                        let gy = (c.y + dy).wrapping_sub(dense.min_y) as u32 as usize;
                        if gx >= dense.width || gy >= dense.height {
                            continue;
                        }
                        let slot = gy * dense.width + gx;
                        let len = dense.lens[slot] as usize;
                        if len == 0 {
                            continue;
                        }
                        let start = dense.starts[slot] as usize;
                        if len == 1 {
                            let (oz, oidx) = dense.values[start];
                            if (oz - c.z).abs() <= max_dz {
                                let oi = oidx as usize;
                                blocked[oi >> 6] |= 1u64 << (oi & 63);
                            }
                        } else {
                            for &(oz, oidx) in &dense.values[start..start + len] {
                                if (oz - c.z).abs() <= max_dz {
                                    let oi = oidx as usize;
                                    blocked[oi >> 6] |= 1u64 << (oi & 63);
                                }
                            }
                        }
                    }
                    return;
                }
            }
            // Wall-respecting bounded walkable BFS (hop depth <= spacing - 1).
            bfs_gen = bfs_gen.wrapping_add(1);
            if bfs_gen == 0 {
                bfs_stamp.fill(0);
                bfs_gen = 1;
            }
            bfs_queue.clear();
            bfs_stamp[index] = bfs_gen;
            bfs_queue.push((index, 0));
            let mut q_head = 0usize;
            while q_head < bfs_queue.len() {
                let (cur, depth) = bfs_queue[q_head];
                q_head += 1;
                let cur_cell = cells[cur];
                let next_depth = depth + 1;
                for &(nb_u32, _) in adjacency.neighbors(cur) {
                    let nb = nb_u32 as usize;
                    if bfs_stamp[nb] == bfs_gen
                        || !cell_allowed(nb, wall, clearance, stair_exempt)
                    {
                        continue;
                    }
                    let o = cells[nb];
                    let dx = i64::from(c.x - o.x);
                    let dy = i64::from(c.y - o.y);
                    let dz = i64::from(c.z - o.z);
                    if dx * dx + dy * dy + dz * dz >= min_dist_sq {
                        continue;
                    }
                    if check_hops
                        && !crate::edges::hop_clears_wall(
                            cur_cell,
                            o,
                            columns,
                            wall,
                            stair_exempt,
                            clearance,
                        )
                    {
                        continue;
                    }
                    bfs_stamp[nb] = bfs_gen;
                    if !(dx == 0 && dy == 0) {
                        blocked[nb >> 6] |= 1u64 << (nb & 63);
                    }
                    if next_depth < max_depth {
                        bfs_queue.push((nb, next_depth));
                    }
                }
            }
        };
        for &idx in &nodes {
            blocked[idx >> 6] |= 1u64 << (idx & 63);
            mark_blocked(idx, &mut blocked);
        }

        let sorted_order = cells.windows(2).all(|w| w[0] < w[1]);
        let mut all_non_neg = sorted_order && cells.len() >= RADIX_SORT_MIN_CELLS;
        if all_non_neg {
            let mut radix_cands: Vec<(u32, u32)> = Vec::with_capacity(cells.len());
            for index in 0..cells.len() {
                if eligible[index] == 0
                    || (blocked[index >> 6] & (1u64 << (index & 63))) != 0
                {
                    continue;
                }
                let bits = wall[index].to_bits();
                if bits > 0x7f80_0000 {
                    all_non_neg = false;
                    break;
                }
                radix_cands.push((u32::MAX - bits, index as u32));
            }
            if all_non_neg {
                let ordered = radix_sort_desc_wall(radix_cands);
                for (_, index_u32) in ordered {
                    let index = index_u32 as usize;
                    if (blocked[index >> 6] & (1u64 << (index & 63))) != 0 {
                        continue;
                    }
                    nodes.push(index);
                    is_selected[index] = true;
                    blocked[index >> 6] |= 1u64 << (index & 63);
                    mark_blocked(index, &mut blocked);
                }
            }
        }
        if !all_non_neg {
            let mut candidates: Vec<(f32, u32)> = (0..cells.len())
                .filter(|&index| {
                    eligible[index] != 0
                        && (blocked[index >> 6] & (1u64 << (index & 63))) == 0
                })
                .map(|index| (wall[index], index as u32))
                .collect();
            if sorted_order {
                candidates.sort_unstable_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
            } else {
                candidates.sort_unstable_by(|a, b| {
                    b.0.total_cmp(&a.0)
                        .then(cells[a.1 as usize].cmp(&cells[b.1 as usize]))
                });
            }
            for (_, index_u32) in candidates {
                let index = index_u32 as usize;
                if (blocked[index >> 6] & (1u64 << (index & 63))) != 0 {
                    continue;
                }
                nodes.push(index);
                is_selected[index] = true;
                blocked[index >> 6] |= 1u64 << (index & 63);
                mark_blocked(index, &mut blocked);
            }
        }
    } else {
        let min_dist_sq = spacing * spacing;
        let step = spacing as i32;
        // Bucket placed nodes on a coarse grid of side `spacing`; any node within
        // distance `< spacing` must lie in the 3x3 coarse neighborhood (9 checks).
        let mut buckets = CoarseBuckets::new(cells, step);
        for &idx in &nodes {
            buckets.insert(cells[idx], step);
        }
        let has_forced = !nodes.is_empty();
        let sorted_order = cells.windows(2).all(|w| w[0] < w[1]);
        let mut candidates: Vec<(f32, u32)> = (0..cells.len())
            .filter(|&index| {
                !is_selected[index]
                    && eligible[index] != 0
                    && (!has_forced || buckets.is_far(cells[index], step, min_dist_sq))
            })
            .map(|index| (wall[index], index as u32))
            .collect();
        if sorted_order {
            candidates.sort_unstable_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        } else {
            candidates.sort_unstable_by(|a, b| {
                b.0.total_cmp(&a.0)
                    .then(cells[a.1 as usize].cmp(&cells[b.1 as usize]))
            });
        }
        for (_, index_u32) in candidates {
            let index = index_u32 as usize;
            let c = cells[index];
            if buckets.is_far(c, step, min_dist_sq) {
                nodes.push(index);
                is_selected[index] = true;
                buckets.insert(c, step);
            }
        }
    }

    // Guarantee every eligible (`>= MIN_COMPONENT_CELLS` and allowed) connected component
    // has at least one allowed node so Voronoi owns 100% of walkable cells without leaving
    // choke-separated pockets unowned or spawning degree-0 junk nodes on specks.
    let mut covered = build_covered_mask(
        cells,
        columns,
        adjacency,
        wall,
        stair_exempt,
        clearance,
        check_hops,
        &is_selected,
        &eligible,
    );
    let mut seen = vec![false; cells.len()];
    let mut stack = Vec::with_capacity(64);
    let mut component = Vec::with_capacity(64);
    for seed in 0..cells.len() {
        if eligible[seed] == 0 || covered[seed] != 0 || seen[seed] {
            continue;
        }
        stack.clear();
        component.clear();
        stack.push(seed);
        component.push(seed);
        seen[seed] = true;
        let mut has_selected = false;
        let mut best = seed;
        'dfs: while let Some(current) = stack.pop() {
            if wall[current]
                .total_cmp(&wall[best])
                .then(cells[best].cmp(&cells[current]))
                .is_gt()
            {
                best = current;
            }
            let ccur = cells[current];
            for &(next_u32, _) in adjacency.neighbors(current) {
                let next = next_u32 as usize;
                if eligible[next] == 0 {
                    continue;
                }
                if check_hops
                    && !crate::edges::hop_clears_wall(
                        ccur,
                        cells[next],
                        columns,
                        wall,
                        stair_exempt,
                        clearance,
                    )
                {
                    continue;
                }
                if covered[next] != 0 {
                    has_selected = true;
                    break 'dfs;
                }
                if !seen[next] {
                    seen[next] = true;
                    stack.push(next);
                    component.push(next);
                }
            }
        }
        if has_selected {
            for &idx in &component {
                covered[idx] = 1;
            }
        } else {
            nodes.push(best);
        }
    }
    nodes.sort_unstable();
    nodes
}

#[allow(clippy::too_many_arguments)]
fn build_covered_mask(
    cells: &[SurfaceCell],
    columns: &ColumnGrid<(i32, u32)>,
    adjacency: &CsrAdjacency,
    wall: &[f32],
    stair_exempt: &[u8],
    clearance: f32,
    check_hops: bool,
    is_selected: &[bool],
    eligible: &[u8],
) -> Vec<u8> {
    let n = cells.len();
    let mut covered = vec![0u8; n];
    let mark_chunk = |base: usize, chunk: &mut [u8]| {
        for (off, slot) in chunk.iter_mut().enumerate() {
            let i = base + off;
            if eligible[i] == 0 {
                continue;
            }
            if is_selected[i]
                || adjacency.neighbors(i).iter().any(|&(nb, _)| {
                    let nb_i = nb as usize;
                    eligible[nb_i] != 0
                        && is_selected[nb_i]
                        && (!check_hops
                            || crate::edges::hop_clears_wall(
                                cells[i],
                                cells[nb_i],
                                columns,
                                wall,
                                stair_exempt,
                                clearance,
                            ))
                })
            {
                *slot = 1;
            }
        }
    };
    let threads = if n >= PARALLEL_COVER_CELLS {
        std::thread::available_parallelism()
            .map(|p| p.get())
            .unwrap_or(1)
            .clamp(1, MAX_WALL_THREADS)
    } else {
        1
    };
    if threads <= 1 {
        mark_chunk(0, &mut covered);
        return covered;
    }
    let chunk_size = n.div_ceil(threads);
    std::thread::scope(|scope| {
        let mut chunks = covered.chunks_mut(chunk_size).enumerate();
        let (_, first) = chunks.next().unwrap();
        let mark_ref = &mark_chunk;
        for (ci, chunk) in chunks {
            let base = ci * chunk_size;
            scope.spawn(move || mark_ref(base, chunk));
        }
        mark_ref(0, first);
    });
    covered
}

#[cfg(test)]
mod tests {
    use super::*;

    fn general_placement(
        cells: &[SurfaceCell],
        adjacency: &CsrAdjacency,
        wall: &[f32],
        config: GraphConfig,
        forced: &[SurfaceCell],
    ) -> Vec<usize> {
        let spacing = i64::from(config.node_spacing_cells.max(1));
        let clearance = config.wall_clearance_cells.max(0) as f32;
        let mut nodes = forced
            .iter()
            .filter_map(|cell| cells.binary_search(cell).ok())
            .collect::<Vec<_>>();
        nodes.sort_unstable();
        nodes.dedup();
        let mut is_forced = vec![false; cells.len()];
        for &idx in &nodes {
            is_forced[idx] = true;
        }
        let min_comp = if cells.len() >= MIN_COMPONENT_CELLS {
            MIN_COMPONENT_CELLS
        } else {
            1
        };
        let columns = ColumnGrid::from_sorted_indexed(cells);
        let check_hops = clearance > 0.0;
        let eligible = compute_eligible_mask(
            cells,
            &columns,
            adjacency,
            wall,
            clearance,
            &[],
            &is_forced,
            min_comp,
            check_hops,
        );
        let reachable_within = |src: usize, dst: usize| -> bool {
            let c = cells[src];
            let max_depth = (spacing - 1) as u8;
            let mut seen = std::collections::HashSet::new();
            let mut q = std::collections::VecDeque::new();
            seen.insert(src);
            q.push_back((src, 0u8));
            while let Some((cur, depth)) = q.pop_front() {
                if depth >= max_depth {
                    continue;
                }
                for &(nb_u32, _) in adjacency.neighbors(cur) {
                    let nb = nb_u32 as usize;
                    if !cell_allowed(nb, wall, clearance, &[])
                        || squared_distance(c, cells[nb]) >= spacing * spacing
                    {
                        continue;
                    }
                    if check_hops
                        && !crate::edges::hop_clears_wall(
                            cells[cur],
                            cells[nb],
                            &columns,
                            wall,
                            &[],
                            clearance,
                        )
                    {
                        continue;
                    }
                    if nb == dst {
                        return true;
                    }
                    if seen.insert(nb) {
                        q.push_back((nb, depth + 1));
                    }
                }
            }
            false
        };
        let far = |nodes: &[usize], index: usize| {
            nodes.iter().all(|&other| {
                if other == index {
                    return false;
                }
                let same_column = cells[index].x == cells[other].x
                    && cells[index].y == cells[other].y
                    && cells[index].z != cells[other].z;
                if same_column {
                    return true;
                }
                if spacing == 2 {
                    !adjacency.has_edge(other, index as u32)
                        || squared_distance(cells[index], cells[other]) >= 4
                        || (check_hops
                            && !crate::edges::hop_clears_wall(
                                cells[other],
                                cells[index],
                                &columns,
                                wall,
                                &[],
                                clearance,
                            ))
                } else if spacing <= 4
                    && (wall[other] + 1e-6 < spacing as f32 || columns.as_dense().is_none())
                {
                    squared_distance(cells[index], cells[other]) >= spacing * spacing
                        || !reachable_within(other, index)
                } else {
                    squared_distance(cells[index], cells[other]) >= spacing * spacing
                }
            })
        };
        let mut candidates = (0..cells.len())
            .filter(|&index| eligible[index] != 0 && far(&nodes, index))
            .collect::<Vec<_>>();
        candidates.sort_by(|&a, &b| wall[b].total_cmp(&wall[a]).then(cells[a].cmp(&cells[b])));
        for index in candidates {
            if far(&nodes, index) {
                nodes.push(index);
            }
        }
        let mut seen = vec![false; cells.len()];
        for seed in 0..cells.len() {
            if eligible[seed] == 0 || seen[seed] {
                continue;
            }
            let mut component = Vec::new();
            let mut stack = vec![seed];
            seen[seed] = true;
            while let Some(current) = stack.pop() {
                component.push(current);
                for &(next_u32, _) in adjacency.neighbors(current) {
                    let next = next_u32 as usize;
                    if eligible[next] == 0 || seen[next] {
                        continue;
                    }
                    if check_hops
                        && !crate::edges::hop_clears_wall(
                            cells[current],
                            cells[next],
                            &columns,
                            wall,
                            &[],
                            clearance,
                        )
                    {
                        continue;
                    }
                    seen[next] = true;
                    stack.push(next);
                }
            }
            if !component.iter().any(|index| nodes.contains(index)) {
                if let Some(&best) = component
                    .iter()
                    .max_by(|&&a, &&b| wall[a].total_cmp(&wall[b]).then(cells[b].cmp(&cells[a])))
                {
                    nodes.push(best);
                }
            }
        }
        nodes.sort_unstable();
        nodes
    }

    #[test]
    fn placement_matches_general_selection() {
        for levels in [&[0][..], &[0, 1, 5][..]] {
            let mut cells = Vec::new();
            for x in 0..8 {
                for y in 0..5 {
                    for &z in levels {
                        cells.push(SurfaceCell::new(x, y, z));
                    }
                }
            }
            cells.push(SurfaceCell::new(20, 0, 0));
            let wall = (0..cells.len())
                .map(|index| (index % 4) as f32)
                .collect::<Vec<_>>();
            let forced = [cells[0], cells[0], cells[5], SurfaceCell::new(100, 100, 0)];
            for spacing in [1, 2, 3] {
                for clearance in [0, 2, 9] {
                    let config = GraphConfig {
                        node_spacing_cells: spacing,
                        wall_clearance_cells: clearance,
                        max_link_cells: 1,
                        ..GraphConfig::default()
                    };
                    let columns = ColumnGrid::from_sorted_indexed(&cells);
                    let adjacency = crate::adjacency::build_adjacency_with_columns(&cells, &columns, config);
                    assert_eq!(
                        place_nodes_with_forced(&cells, &adjacency, &columns, &wall, config, &forced),
                        general_placement(&cells, &adjacency, &wall, config, &forced),
                        "spacing={spacing} clearance={clearance} layers={levels:?}",
                    );
                }
            }
        }
    }

    #[test]
    fn occupied_wall_distance_ignores_lidar_floor_shadows_and_marks_solid_walls() {
        // 7x7 floor at z=0 with:
        // - a 1-cell LiDAR floor shadow at (3, 3) directly under a 2F ceiling at z=10
        // - a thin 1-cell solid partition wall at (2, 3, 1..=3) (no floor surface at (2, 3))
        let mut cells = Vec::new();
        for x in 0..7 {
            for y in 0..7 {
                if (x == 3 && y == 3) || (x == 2 && y == 3) {
                    continue;
                }
                cells.push(SurfaceCell::new(x, y, 0));
            }
        }
        cells.push(SurfaceCell::new(3, 3, 10));
        cells.sort_unstable();

        let config = GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 1,
            wall_clearance_cells: 1,
            ..GraphConfig::default()
        };
        let columns = ColumnGrid::from_sorted_indexed(&cells);
        let adjacency = crate::adjacency::build_adjacency_with_columns(&cells, &columns, config);

        let mut occupied_cells = cells.clone();
        for z in 1..=3 {
            occupied_cells.push(SurfaceCell::new(2, 3, z));
        }
        occupied_cells.sort_unstable();
        occupied_cells.dedup();
        let occupied = ColumnGrid::from_sorted_z(&occupied_cells);

        let wall = wall_distances_grid_with_occupied(
            &cells,
            &adjacency,
            &columns,
            1,
            Some((&occupied, 3)),
            None,
        );
        let next_to_shadow = columns.find_index(SurfaceCell::new(4, 3, 0)).unwrap();
        let next_to_solid = columns.find_index(SurfaceCell::new(1, 3, 0)).unwrap();
        let outer_edge = columns.find_index(SurfaceCell::new(6, 3, 0)).unwrap();
        assert!(
            wall[next_to_shadow] >= 1.0,
            "LiDAR floor shadow under 2F ceiling must not erode neighbor: wall={}",
            wall[next_to_shadow]
        );
        assert_eq!(wall[next_to_solid], 0.0, "solid body-height wall must have wall=0");
        assert_eq!(wall[outer_edge], 0.0, "outer cliff edge must still have wall=0");
    }

    // 0.80 m sheer drop-off (z=4 upper ledge over z=0 lower floor, res=0.20 m) must mark
    // upper cliff edge wall=0 even with metric_step=0.28 m and step_cells=2.
    #[test]
    fn sheer_cliff_marks_wall_zero() {
        let mut cells = Vec::new();
        let mut surface_z = Vec::new();
        for x in 0..16 {
            for y in 0..9 {
                let (cz, zm) = if x <= 7 { (4, 0.80_f32) } else { (0, 0.00_f32) };
                cells.push(SurfaceCell::new(x, y, cz));
                surface_z.push(zm);
            }
        }
        let config = GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 2,
            max_step_cells: 2,
            wall_clearance_cells: 1,
            ..GraphConfig::default()
        };
        let columns = ColumnGrid::from_sorted_indexed(&cells);
        let metric = crate::adjacency::MetricStep::new(&surface_z, 0.28, 0.20);
        let adjacency =
            crate::adjacency::build_adjacency_with_columns_metric(&cells, &columns, config, metric);
        let occupied = ColumnGrid::from_sorted_z(&cells);
        let wall = wall_distances_grid_with_occupied(
            &cells,
            &adjacency,
            &columns,
            2,
            Some((&occupied, 4)),
            Some((&surface_z, 0.28)),
        );
        let upper_edge = columns.find_index(SurfaceCell::new(7, 4, 4)).unwrap();
        let upper_inner = columns.find_index(SurfaceCell::new(5, 4, 4)).unwrap();
        let lower_edge = columns.find_index(SurfaceCell::new(8, 4, 0)).unwrap();
        assert_eq!(wall[upper_edge], 0.0, "0.80 m upper cliff edge must have wall=0");
        assert!(wall[upper_inner] >= 2.0, "interior upper floor must keep clearance");
        assert_eq!(wall[lower_edge], 0.0, "0.80 m lower cliff foot must have wall=0");
    }

    #[test]
    fn delta_stepping_matches_dijkstra() {
        // 240x240 floor (z=0) with obstacle cutouts, a solid partition wall, a ramp
        // rising from z=0 to z=4 at x=116..120, and an overlapping upper deck across
        // strip boundaries (>= 65_536 cells).
        let mut cells = Vec::with_capacity(68_000);
        for x in 0..240 {
            for y in 0..240 {
                let in_hole = (60..75).contains(&x) && (60..75).contains(&y)
                    || (160..180).contains(&x) && (120..150).contains(&y)
                    || (x == 90 && (30..80).contains(&y));
                if !in_hole {
                    cells.push(SurfaceCell::new(x, y, 0));
                }
                if (116..120).contains(&x) && (20..40).contains(&y) {
                    cells.push(SurfaceCell::new(x, y, x - 115));
                }
                if (120..220).contains(&x) && (0..100).contains(&y) {
                    let upper_hole = (150..160).contains(&x) && (40..55).contains(&y);
                    if !upper_hole {
                        cells.push(SurfaceCell::new(x, y, 4));
                    }
                }
            }
        }
        cells.sort_unstable();
        cells.dedup();
        assert!(cells.len() >= DELTA_STEP_MIN_CELLS);

        let config = GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 1,
            max_step_cells: 1,
            horizontal_hop_cells: 1,
            wall_clearance_cells: 1,
            ..GraphConfig::default()
        };
        let columns = ColumnGrid::from_sorted_indexed(&cells);
        let adjacency = crate::adjacency::build_adjacency_with_columns(&cells, &columns, config);

        let mut occ_cells = cells.clone();
        for y in 30..80 {
            for z in 1..=3 {
                occ_cells.push(SurfaceCell::new(90, y, z));
            }
        }
        occ_cells.sort_unstable();
        occ_cells.dedup();
        let occupied = ColumnGrid::from_sorted_z(&occ_cells);
        let occ_arg = Some((&occupied, 3));

        let mut ref_dist = vec![f32::INFINITY; cells.len()];
        let mut ref_queue = MinQueue::new();
        let strip_len = cells.len().div_ceil(4);
        let mut seeds_per_strip = vec![Vec::new(); cells.len().div_ceil(strip_len)];
        for (idx, &cell) in cells.iter().enumerate() {
            if let Some(sd) = wall_seed_distance(idx, cell, &columns, 1, occ_arg, None, 0.20) {
                ref_dist[idx] = sd;
                ref_queue.push(Reverse((OrderedF32(sd), idx as u32)));
                seeds_per_strip[idx / strip_len].push((idx as u32, sd));
            }
        }
        let expected = finish_wall_dijkstra(ref_dist, ref_queue, &adjacency);
        let delta = delta_step_wall_distances(cells.len(), &adjacency, strip_len, seeds_per_strip);
        let full = wall_distances_grid_with_occupied(&cells, &adjacency, &columns, 1, occ_arg, None);

        assert_eq!(delta.len(), expected.len());
        assert_eq!(full.len(), expected.len());
        for i in 0..cells.len() {
            let e = expected[i];
            let d = delta[i];
            let f = full[i];
            assert!(
                (e.is_infinite() && d.is_infinite()) || (d - e).abs() <= 1e-5,
                "delta mismatch at idx={i} cell={:?}: delta={d} expected={e}",
                cells[i]
            );
            assert!(
                (e.is_infinite() && f.is_infinite()) || (f - e).abs() <= 1e-5,
                "wall_distances mismatch at idx={i} cell={:?}: full={f} expected={e}",
                cells[i]
            );
        }
    }

    #[test]
    fn fast_coverage_matches_full_dfs() {
        // Case 1: main room + isolated T-branch whose side arm sits on DFS stack when
        // the stem hits a covered cell + disconnected singletons and multi-cell/multi-floor islands.
        let mut cells = Vec::new();
        for x in 0..10 {
            for y in 0..10 {
                cells.push(SurfaceCell::new(x, y, 0));
            }
        }
        for x in 20..=23 {
            cells.push(SurfaceCell::new(x, 5, 0));
        }
        for y in 6..=8 {
            cells.push(SurfaceCell::new(20, y, 0));
        }
        cells.push(SurfaceCell::new(30, 0, 0));
        cells.push(SurfaceCell::new(35, 0, 0));
        cells.push(SurfaceCell::new(40, 0, 5));
        for x in 50..=51 {
            for y in 0..=1 {
                cells.push(SurfaceCell::new(x, y, 0));
            }
        }
        for x in 60..65 {
            cells.push(SurfaceCell::new(x, 0, 0));
        }
        for x in 70..74 {
            cells.push(SurfaceCell::new(x, 0, 0));
            cells.push(SurfaceCell::new(x, 0, 6));
        }
        cells.sort_unstable();
        cells.dedup();

        let wall: Vec<f32> = cells
            .iter()
            .map(|c| {
                if c.x == 63 && c.y == 0 && c.z == 0 {
                    1.5
                } else if c.x < 10 && c.y < 10 {
                    c.x.min(9 - c.x).min(c.y).min(9 - c.y) as f32
                } else {
                    0.0
                }
            })
            .collect();
        let columns = ColumnGrid::from_sorted_indexed(&cells);
        let forced = [SurfaceCell::new(23, 5, 0)];
        for spacing in [1, 2, 3, 5] {
            for clearance in [0, 2, 5] {
                let config = GraphConfig {
                    node_spacing_cells: spacing,
                    wall_clearance_cells: clearance,
                    max_link_cells: 1,
                    ..GraphConfig::default()
                };
                let adjacency =
                    crate::adjacency::build_adjacency_with_columns(&cells, &columns, config);
                assert_eq!(
                    place_nodes_with_forced(&cells, &adjacency, &columns, &wall, config, &forced),
                    general_placement(&cells, &adjacency, &wall, config, &forced),
                    "islands spacing={spacing} clearance={clearance}",
                );
                assert_eq!(
                    place_nodes_with_forced(&cells, &adjacency, &columns, &wall, config, &[]),
                    general_placement(&cells, &adjacency, &wall, config, &[]),
                    "islands no-forced spacing={spacing} clearance={clearance}",
                );
            }
        }

        // Case 2: >= PARALLEL_COVER_CELLS cells exercising parallel build_covered_mask,
        // wide uncovered wall border, and disconnected singletons/islands.
        let side = 364i32;
        let mut big = Vec::with_capacity((side * side) as usize + 16);
        for x in 0..side {
            for y in 0..side {
                big.push(SurfaceCell::new(x, y, 0));
            }
        }
        big.push(SurfaceCell::new(400, 0, 0));
        big.push(SurfaceCell::new(405, 0, 0));
        for x in 420..425 {
            big.push(SurfaceCell::new(x, 0, 0));
        }
        big.sort_unstable();
        assert!(big.len() >= PARALLEL_COVER_CELLS);

        let big_wall: Vec<f32> = big
            .iter()
            .map(|c| {
                if c.x < side && c.y < side {
                    c.x.min(side - 1 - c.x).min(c.y).min(side - 1 - c.y) as f32
                } else if c.x == 422 {
                    2.0
                } else {
                    0.0
                }
            })
            .collect();
        let big_config = GraphConfig {
            node_spacing_cells: 36,
            wall_clearance_cells: 10,
            max_link_cells: 1,
            ..GraphConfig::default()
        };
        let big_cols = ColumnGrid::from_sorted_indexed(&big);
        let big_adj =
            crate::adjacency::build_adjacency_with_columns(&big, &big_cols, big_config);
        assert_eq!(
            place_nodes_with_forced(&big, &big_adj, &big_cols, &big_wall, big_config, &[]),
            general_placement(&big, &big_adj, &big_wall, big_config, &[]),
        );
    }

    // Coarse `clearance == 1` stair exemption must reject floating tree canopies and single
    // curbs while exempting genuine multi-step walled staircases anchored to an open floor.
    #[test]
    fn stair_exempt_filters_noise() {
        let mut cells = Vec::new();
        let mut z_map = Vec::new();
        // 1. Open floor 7x7 at x=0..7, y=0..7 (interior has wall >= 2) at z=0.0 m.
        for x in 0..7 {
            for y in 0..7 {
                cells.push(SurfaceCell::new(x, y, 0));
                z_map.push(0.0_f32);
            }
        }
        // 2. Real 6-step narrow walled staircase extending from x=7..13 along y=3 (0.18 m/step).
        for step in 1..=6i32 {
            let z_m = (step as f32) * 0.18;
            let cz = (z_m / 0.20).floor() as i32;
            cells.push(SurfaceCell::new(6 + step, 3, cz));
            z_map.push(z_m);
        }
        // 3. Single 0.18 m curb along x=7, y=0 (1 step only, no consecutive flight).
        cells.push(SurfaceCell::new(7, 0, 0));
        z_map.push(0.18);
        // 4. Floating tree-canopy stair-like blob far away at x=30..35, y=0 (wall == 0 everywhere).
        for step in 0..=5i32 {
            let z_m = (step as f32) * 0.18;
            let cz = (z_m / 0.20).floor() as i32;
            cells.push(SurfaceCell::new(30 + step, 0, cz));
            z_map.push(z_m);
        }
        let mut paired: Vec<(SurfaceCell, f32)> = cells.into_iter().zip(z_map).collect();
        paired.sort_unstable_by_key(|&(c, _)| c);
        let cells: Vec<SurfaceCell> = paired.iter().map(|&(c, _)| c).collect();
        let sz: Vec<f32> = paired.iter().map(|&(_, z)| z).collect();
        let columns = ColumnGrid::from_sorted_indexed(&cells);
        let cfg = GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 2,
            wall_clearance_cells: 1,
            max_step_cells: 2,
            ..GraphConfig::default()
        };
        let adj = crate::adjacency::build_adjacency_with_columns(&cells, &columns, cfg);
        let wall = wall_distances_grid_with_occupied(&cells, &adj, &columns, 2, None, Some((&sz, 0.28)));
        let exempt =
            compute_stair_exempt(&cells, &columns, &wall, cfg, 0.0, Some(&sz), 0.28, 0.20);
        assert!(!exempt.is_empty());

        let idx_of = |x: i32, y: i32| {
            cells
                .iter()
                .position(|c| c.x == x && c.y == y)
                .expect("cell present")
        };
        assert_eq!(
            exempt[idx_of(9, 3)],
            1,
            "middle tread of anchored 5-step flight must be exempted"
        );
        assert_eq!(
            exempt[idx_of(7, 0)],
            0,
            "single 0.18 m curb must not be exempted"
        );
        assert_eq!(
            exempt[idx_of(32, 0)],
            0,
            "floating tree-canopy blob with no open floor must not be exempted"
        );
    }

    // Wall-foot LiDAR shadows (empty cell in front of a concrete wall) must seed true
    // distance (>= 1.0) instead of wall=0, while real adjacent walls and open cliffs stay 0.
    #[test]
    fn wall_foot_shadow_vs_real_wall_and_cliff() {
        // Corridor x=1..=3, y=0..=8 at z=0:
        // - Left side x=0 has a concrete wall right next to x=1 -> wall[x=1] must be 0.0.
        // - Right side has an unscanned 1-cell shadow at x=4 and a concrete wall at x=5 ->
        //   wall[x=3] must be 1.0 (not 0.0), keeping the corridor passable at clearance=1.
        // - South/north ends y=0 and y=8 face open void (cliff) -> wall=0.0.
        let mut cells = Vec::new();
        let mut occ = Vec::new();
        for y in 0..=8 {
            for z in 0..=3 {
                occ.push(SurfaceCell::new(0, y, z));
                occ.push(SurfaceCell::new(5, y, z));
            }
            for x in 1..=3 {
                cells.push(SurfaceCell::new(x, y, 0));
                occ.push(SurfaceCell::new(x, y, 0));
            }
        }
        cells.sort_unstable();
        occ.sort_unstable();
        occ.dedup();
        let cols = ColumnGrid::from_sorted_indexed(&cells);
        let occ_cols = ColumnGrid::from_sorted_z(&occ);
        let cfg = GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 1,
            wall_clearance_cells: 1,
            max_step_cells: 1,
            ..GraphConfig::default()
        };
        let adj = crate::adjacency::build_adjacency_with_columns(&cells, &cols, cfg);
        let wall = wall_distances_grid_with_occupied_metric(
            &cells,
            &adj,
            &cols,
            1,
            Some((&occ_cols, 3)),
            None,
            None,
            0.20,
        );
        let idx = |x: i32, y: i32| cells.iter().position(|c| c.x == x && c.y == y).unwrap();
        assert_eq!(wall[idx(1, 4)], 0.0, "adjacent concrete wall must stay 0.0");
        assert!(
            (wall[idx(3, 4)] - 1.0).abs() < 1e-4,
            "1-cell wall-foot shadow in front of wall must seed 1.0, got {}",
            wall[idx(3, 4)]
        );
        assert!(
            (wall[idx(2, 4)] - 1.0).abs() < 1e-4,
            "corridor center must have wall >= 1.0, got {}",
            wall[idx(2, 4)]
        );
        assert_eq!(wall[idx(2, 0)], 0.0, "open void cliff edge must stay 0.0");
        assert_eq!(wall[idx(2, 8)], 0.0, "open void cliff edge must stay 0.0");
    }

    // Diagonal occupied wall corners seed exact Euclidean offset (sqrt(2)/2 - 0.5 ≈ 0.2071)
    // and diagonal cliff drops seed 0.0.
    #[test]
    fn diag_wall_corner_seeds_exact_offset() {
        let mut cells = Vec::new();
        let mut occ = Vec::new();
        for x in 0..=10 {
            for y in 0..=10 {
                if x == 5 && y == 5 {
                    for z in 0..=4 {
                        occ.push(SurfaceCell::new(x, y, z));
                    }
                    continue;
                }
                cells.push(SurfaceCell::new(x, y, 0));
                occ.push(SurfaceCell::new(x, y, 0));
            }
        }
        cells.sort_unstable();
        occ.sort_unstable();
        occ.dedup();
        let cols = ColumnGrid::from_sorted_indexed(&cells);
        let occ_cols = ColumnGrid::from_sorted_z(&occ);
        let cfg = GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 1,
            wall_clearance_cells: 1,
            max_step_cells: 1,
            ..GraphConfig::default()
        };
        let adj = crate::adjacency::build_adjacency_with_columns(&cells, &cols, cfg);
        let wall = wall_distances_grid_with_occupied_metric(
            &cells,
            &adj,
            &cols,
            1,
            Some((&occ_cols, 3)),
            None,
            None,
            0.20,
        );
        let idx = |x: i32, y: i32| cells.iter().position(|c| c.x == x && c.y == y).unwrap();
        assert_eq!(wall[idx(4, 5)], 0.0);
        assert!(
            (wall[idx(4, 4)] - (std::f32::consts::FRAC_1_SQRT_2 - 0.5)).abs() < 1e-4,
            "diagonal corner should seed ~0.2071, got {}",
            wall[idx(4, 4)]
        );
    }

    // Narrow 2-cell balustrade crest (+0.8 m above 2F) must never enter stair_exempt,
    // while an adjacent 1.0 m-wide staircase remains exempted.
    #[test]
    fn balustrade_crest_rejected_from_stair_exempt() {
        let res = 0.10_f64;
        let mut paired: Vec<(SurfaceCell, f32)> = Vec::new();
        // 2F open floor: x in 0..16, y in 0..30 at z = 3.80 m.
        for x in 0..16 {
            for y in 0..30 {
                let cz = (3.80 / res - 0.5).floor() as i32;
                paired.push((SurfaceCell::new(x, y, cz), 3.80));
            }
        }
        // 2-cell balustrade top at x = 16..=17, y = 5..=24 rising 0.8 m above 2F (z = 4.60 m),
        // with a small noisy ramp up at y = 5..=8 and drop to void on x = 18.
        for y in 5..=24 {
            let z = if y <= 8 {
                3.80 + (y - 4) as f32 * 0.20
            } else {
                4.60
            };
            let cz = (f64::from(z) / res - 0.5).floor() as i32;
            for x in 16..=17 {
                paired.push((SurfaceCell::new(x, y, cz), z));
            }
        }
        paired.sort_unstable_by_key(|&(c, _)| c);
        let cells: Vec<SurfaceCell> = paired.iter().map(|&(c, _)| c).collect();
        let sz: Vec<f32> = paired.iter().map(|&(_, z)| z).collect();
        let cols = ColumnGrid::from_sorted_indexed(&cells);
        let cfg = GraphConfig {
            node_spacing_cells: 4,
            max_link_cells: 4,
            wall_clearance_cells: 3,
            max_step_cells: 3,
            ..GraphConfig::default()
        };
        let metric = crate::adjacency::MetricStep::new(&sz, 0.265, res);
        let adj = crate::adjacency::build_adjacency_with_columns_metric(&cells, &cols, cfg, metric);
        let wall =
            wall_distances_grid_with_occupied_metric(&cells, &adj, &cols, 3, None, None, Some((&sz, 0.265)), res);
        let exempt = compute_stair_exempt(&cells, &cols, &wall, cfg, 2.6, Some(&sz), 0.265, res);
        if !exempt.is_empty() {
            for (i, c) in cells.iter().enumerate() {
                if (16..=17).contains(&c.x) && (10..=22).contains(&c.y) {
                    assert_eq!(
                        exempt[i], 0,
                        "narrow balustrade top {c:?} (z={}) must not be stair_exempt",
                        sz[i]
                    );
                }
            }
        }
    }

    // With spacing = 4, placing a node on one side of a 1-cell thin partition wall must NOT
    // suppress candidate nodes on the opposite side of the partition.
    #[test]
    fn spacing4_near_wall_respects_partition() {
        let mut cells = Vec::new();
        for x in 0..20 {
            for y in 0..=10 {
                if y == 5 {
                    continue; // thin 1-cell partition separating two corridors
                }
                cells.push(SurfaceCell::new(x, y, 0));
            }
        }
        cells.sort_unstable();
        let cols = ColumnGrid::from_sorted_indexed(&cells);
        let cfg = GraphConfig {
            node_spacing_cells: 4,
            max_link_cells: 1,
            wall_clearance_cells: 1,
            max_step_cells: 1,
            ..GraphConfig::default()
        };
        let adj = crate::adjacency::build_adjacency_with_columns(&cells, &cols, cfg);
        let wall = wall_distances_grid_with_occupied(&cells, &adj, &cols, 1, None, None);
        let placed = place_nodes_with_forced(&cells, &adj, &cols, &wall, cfg, &[]);
        let south = placed.iter().filter(|&&i| cells[i].y < 5).count();
        let north = placed.iter().filter(|&&i| cells[i].y > 5).count();
        assert!(south >= 4, "south corridor should have >= 4 nodes, got {south}");
        assert!(north >= 4, "north corridor should have >= 4 nodes, got {north}");
    }
}
