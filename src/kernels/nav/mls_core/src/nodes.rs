use std::sync::atomic::{AtomicU32, AtomicU8, Ordering};

use crate::adjacency::CsrAdjacency;
use crate::fast_grid::{
    compute_workers, compute_workers_smt, f32_to_radix_key, parallel_map_workers, ColumnGrid,
    DenseSlot,
};
use crate::{GraphConfig, SurfaceCell};

pub(crate) const MIN_COMPONENT_CELLS: usize = 4;

const DIRS_8: [(i32, i32, f32); 8] = [
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, std::f32::consts::SQRT_2),
    (1, -1, std::f32::consts::SQRT_2),
    (-1, 1, std::f32::consts::SQRT_2),
    (-1, -1, std::f32::consts::SQRT_2),
];

/// Exact parallel Δ=0.5 bucketed Dijkstra for wall distances.
///
/// Every edge in `CsrAdjacency` has `cost >= 1.0`, so relaxing any vertex in bucket `b`
/// (`0.5*b <= d < 0.5*(b+1)`) strictly lands in bucket `>= b + 2`. Every vertex in bucket `b`
/// is therefore already finalized when `b` opens, allowing lock-free parallel relaxation via
/// `AtomicU32::fetch_min` on non-negative IEEE-754 `f32::to_bits()`.
fn finish_wall_dijkstra_buckets(
    n: usize,
    seeds: &[(u32, f32)],
    adjacency: &CsrAdjacency,
) -> Vec<f32> {
    if seeds.is_empty() {
        return vec![0.0; n];
    }
    let inf_bits = f32::INFINITY.to_bits();
    let dist: Vec<AtomicU32> = (0..n).map(|_| AtomicU32::new(inf_bits)).collect();
    let mut in_bucket = vec![u32::MAX; n];
    let mut buckets: Vec<Vec<u32>> = Vec::with_capacity(64);
    let mut remaining = 0usize;

    for &(idx_u32, sd) in seeds {
        let idx = idx_u32 as usize;
        let bits = if sd <= 0.0 { 0u32 } else { sd.to_bits() };
        let prev = dist[idx].fetch_min(bits, Ordering::Relaxed);
        if bits < prev {
            let b = ((f32::from_bits(bits) * 2.0) as usize).min(1_000_000);
            if b >= buckets.len() {
                buckets.resize_with(b + 1, Vec::new);
            }
            if in_bucket[idx] != b as u32 {
                in_bucket[idx] = b as u32;
                buckets[b].push(idx_u32);
                remaining += 1;
            }
        }
    }

    let workers = if n >= 8_192 { compute_workers() } else { 1 };
    let dist_ref = dist.as_slice();
    let mut b = 0usize;
    while remaining > 0 && b < buckets.len() {
        let cur = std::mem::take(&mut buckets[b]);
        if cur.is_empty() {
            b += 1;
            continue;
        }
        remaining -= cur.len();
        let b_u32 = b as u32;
        if workers <= 1 || cur.len() < 2_048 {
            for &u_u32 in &cur {
                let u = u_u32 as usize;
                let cost = f32::from_bits(dist_ref[u].load(Ordering::Relaxed));
                if ((cost * 2.0) as u32) != b_u32 {
                    continue;
                }
                let (tgs, cs) = adjacency.neighbors_slices(u);
                for i in 0..tgs.len() {
                    let v_u32 = tgs[i];
                    let v = v_u32 as usize;
                    let next_cost = cost + cs[i];
                    let next_bits = next_cost.to_bits();
                    let old_bits = dist_ref[v].load(Ordering::Relaxed);
                    if next_bits >= old_bits {
                        continue;
                    }
                    dist_ref[v].store(next_bits, Ordering::Relaxed);
                    let nb = ((next_cost * 2.0) as usize).min(1_000_000);
                    if in_bucket[v] != nb as u32 {
                        in_bucket[v] = nb as u32;
                        if nb >= buckets.len() {
                            buckets.resize_with(nb + 1, Vec::new);
                        }
                        buckets[nb].push(v_u32);
                        remaining += 1;
                    }
                }
            }
        } else {
            let cur_ref = cur.as_slice();
            let active_w = if cur_ref.len() < 8_192 {
                workers.min(4)
            } else {
                workers
            };
            let chunk = cur_ref.len().div_ceil(active_w);
            let updates: Vec<Vec<(u32, u32)>> = parallel_map_workers(active_w, |tid, _| {
                let start = tid * chunk;
                let end = (start + chunk).min(cur_ref.len());
                if start >= end {
                    return Vec::new();
                }
                let mut local = Vec::with_capacity((end - start).saturating_mul(2));
                for &u_u32 in &cur_ref[start..end] {
                    let u = u_u32 as usize;
                    let cost = f32::from_bits(dist_ref[u].load(Ordering::Relaxed));
                    if ((cost * 2.0) as u32) != b_u32 {
                        continue;
                    }
                    let (tgs, cs) = adjacency.neighbors_slices(u);
                    for i in 0..tgs.len() {
                        let v_u32 = tgs[i];
                        let v = v_u32 as usize;
                        let next_cost = cost + cs[i];
                        let next_bits = next_cost.to_bits();
                        if next_bits >= dist_ref[v].load(Ordering::Relaxed) {
                            continue;
                        }
                        let prev = dist_ref[v].fetch_min(next_bits, Ordering::Relaxed);
                        if next_bits < prev {
                            let nb = ((next_cost * 2.0) as u32).min(1_000_000);
                            local.push((nb, v_u32));
                        }
                    }
                }
                local
            });
            for part in updates {
                for (nb_u32, v_u32) in part {
                    let v = v_u32 as usize;
                    if in_bucket[v] != nb_u32 {
                        in_bucket[v] = nb_u32;
                        let nb = nb_u32 as usize;
                        if nb >= buckets.len() {
                            buckets.resize_with(nb + 1, Vec::new);
                        }
                        buckets[nb].push(v_u32);
                        remaining += 1;
                    }
                }
            }
        }
        b += 1;
    }

    dist.into_iter()
        .map(|a| f32::from_bits(a.into_inner()))
        .collect()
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
enum OccCheck<'a> {
    Grid(&'a ColumnGrid<i32>, i32),
    Metric(MetricOccClearance<'a>),
}

impl OccCheck<'_> {
    #[inline(always)]
    fn occupied_above(self, x: i32, y: i32, z_excl_lo: i32, base_z_m: f32) -> bool {
        match self {
            Self::Grid(grid, clearance_cells) => {
                let z_incl_hi = z_excl_lo + clearance_cells.max(1);
                grid.get(x, y)
                    .is_some_and(|zs| zs.iter().any(|&oz| oz > z_excl_lo && oz <= z_incl_hi))
            }
            Self::Metric(m) => {
                let lo = base_z_m + 0.05;
                let hi = base_z_m + m.clearance_m - 1e-4;
                m.grid.get(x, y).is_some_and(|lvls| {
                    lvls.iter().any(|&(_, idx)| {
                        let i = idx as usize;
                        m.max_z[i] > lo && m.min_z[i] < hi
                    })
                })
            }
        }
    }

    #[inline(always)]
    fn occupied_above_stair(
        self,
        x: i32,
        y: i32,
        z_excl_lo: i32,
        base_z: i32,
        top_z_m: f32,
    ) -> bool {
        match self {
            Self::Grid(grid, clearance_cells) => {
                let z_incl_hi = base_z + clearance_cells.max(1);
                grid.get(x, y)
                    .is_some_and(|zs| zs.iter().any(|&oz| oz > z_excl_lo && oz <= z_incl_hi))
            }
            Self::Metric(_) => self.occupied_above(x, y, z_excl_lo, top_z_m),
        }
    }

    #[inline(always)]
    fn surface_within_clearance(self, tz: i32, base_z: i32, nb_z_m: f32, base_z_m: f32) -> bool {
        match self {
            Self::Grid(_, clearance_cells) => tz <= base_z + clearance_cells.max(1),
            Self::Metric(m) => {
                // Ignore lower-story floors (> 1.20 m below) so a 1-cell LiDAR shadow on an upper
                // floor/mid-landing does not stamp a fake cliff; true open drop-offs still fail
                // `resumes_same_layer` in the shadow scan and return `Some(0.0)`.
                nb_z_m > base_z_m - 1.20 && nb_z_m < base_z_m + m.clearance_m - 1e-4
            }
        }
    }
}

/// Computes surface-graph distance to physical walls and drop-offs.
///
/// When `occupied_clearance` is supplied (`(occupied_columns, body_clearance_cells)`),
/// any neighbor column with an occupied voxel at body height
/// `(cell.z + 1)..=(cell.z + body_clearance_cells)` is immediately a physical wall
/// (even for thin 1-cell partitions). Otherwise, a missing same-layer neighbor is
/// treated as a wall/drop-off unless the same floor layer resumes within 4 cells
/// (ignoring unrelated upper/lower floor decks such as 2F ceilings above 1F shadows).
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
    if cells.is_empty() {
        return Vec::new();
    }
    let metric_step = metric_step.filter(|(zs, limit)| zs.len() == cells.len() && *limit > 0.0);
    let occ = metric_occ
        .filter(|m| m.clearance_m > 0.0 && metric_step.is_some())
        .map(OccCheck::Metric)
        .or_else(|| occupied_clearance.map(|(g, c)| OccCheck::Grid(g, c)));

    let n = cells.len();
    let workers = if n >= 32_768 {
        compute_workers_smt()
    } else if n >= 8_192 {
        compute_workers()
    } else {
        1
    };
    let seeds: Vec<(u32, f32)> = if workers <= 1 {
        let mut out = Vec::new();
        for (idx, &cell) in cells.iter().enumerate() {
            if let Some(sd) =
                wall_seed_distance(idx, cell, columns, step_cells, occ, metric_step, resolution)
            {
                out.push((idx as u32, sd));
            }
        }
        out
    } else {
        let num_chunks = (workers * 4).min(n.div_ceil(512)).max(workers);
        let chunk_size = n.div_ceil(num_chunks);
        let next_chunk = std::sync::atomic::AtomicUsize::new(0);
        let next_ref = &next_chunk;
        let parts = parallel_map_workers(workers, |_, _| {
            let mut local = Vec::new();
            loop {
                let cid = next_ref.fetch_add(1, Ordering::Relaxed);
                if cid >= num_chunks {
                    break;
                }
                let start = cid * chunk_size;
                if start >= n {
                    break;
                }
                let end = (start + chunk_size).min(n);
                for idx in start..end {
                    if let Some(sd) = wall_seed_distance(
                        idx,
                        cells[idx],
                        columns,
                        step_cells,
                        occ,
                        metric_step,
                        resolution,
                    ) {
                        local.push((idx as u32, sd));
                    }
                }
            }
            local
        });
        let total: usize = parts.iter().map(Vec::len).sum();
        let mut merged = Vec::with_capacity(total);
        for part in parts {
            merged.extend_from_slice(&part);
        }
        merged
    };
    finish_wall_dijkstra_buckets(n, &seeds, adjacency)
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
#[allow(clippy::too_many_arguments)]
fn levels_step_ok_span(
    levels: &[(i32, u32)],
    za: i32,
    idx_a: usize,
    step_cells: i32,
    distance: i32,
    ray_step: f32,
    resolution: f64,
    metric_step: Option<(&[f32], f32)>,
) -> bool {
    let max_dz = step_cells.saturating_mul(distance);
    let res = if resolution.is_finite() && resolution > 1e-4 {
        resolution as f32
    } else {
        0.20
    };
    let scaled_metric = metric_step.map(|(zs, limit)| {
        let run_m = (distance as f32) * ray_step * res;
        let max_m = (limit * (distance as f32)).min(limit.max(run_m * 0.90));
        (zs, max_m)
    });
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

/// Returns the seed wall distance in grid cells when `cell` borders a wall,
/// cliff, open void, or wall-foot LiDAR shadow.
#[inline]
fn wall_seed_distance(
    cell_idx: usize,
    cell: SurfaceCell,
    columns: &ColumnGrid<(i32, u32)>,
    step_cells: i32,
    occupied_clearance: Option<OccCheck<'_>>,
    metric_step: Option<(&[f32], f32)>,
    resolution: f64,
) -> Option<f32> {
    // Exact Euclidean corner offset (`sqrt(2)/2 - 0.5 ≈ 0.2071`) beyond a cardinal wall=0 cell.
    const DIAG_CORNER_SEED: f32 = std::f32::consts::FRAC_1_SQRT_2 - 0.5;

    let cell_z_m = metric_step.map_or(0.0_f32, |(zs, _)| zs[cell_idx]);
    let scan_cells = |span_m: f64, lo: i32, hi: i32| -> i32 {
        if resolution.is_finite() && resolution > 0.0 {
            ((span_m / resolution).round() as i32).clamp(lo, hi)
        } else {
            lo
        }
    };
    let shadow_scan = scan_cells(0.80, 4, 8);
    let wall_foot_scan = scan_cells(0.45, 2, 5);
    let blocks_surface = |lvls: &[(i32, u32)]| -> bool {
        match occupied_clearance {
            Some(occupied) => lvls.iter().any(|&(tz, nb_idx)| {
                let nb_z_m = metric_step.map_or(0.0_f32, |(zs, _)| zs[nb_idx as usize]);
                occupied.surface_within_clearance(tz, cell.z, nb_z_m, cell_z_m)
            }),
            None => true,
        }
    };
    let mut best_seed: Option<f32> = None;
    let mut update_min = |v: f32| best_seed = Some(best_seed.map_or(v, |b| b.min(v)));
    let col_step_ok = |x: i32, y: i32| {
        columns
            .get(x, y)
            .is_some_and(|lvls| levels_step_ok(lvls, cell.z, cell_idx, step_cells, metric_step))
    };

    for (dx, dy, ray_step) in DIRS_8 {
        let is_diag = dx != 0 && dy != 0;
        let (nx, ny) = (cell.x + dx, cell.y + dy);
        let nb_levels = columns.get(nx, ny);
        if nb_levels.is_some_and(|lvls| levels_step_ok(lvls, cell.z, cell_idx, step_cells, metric_step)) {
            continue;
        }
        // Check if a neighbor failing the 1-hop step limit is actually a 2-step stair
        // tread monotonically bridged via an adjacent orthogonal/side cell.
        if let Some(lvls) = nb_levels {
            let max_bridge_dz = step_cells.saturating_mul(2);
            let sides: [Option<&[(i32, u32)]>; 4] = if is_diag {
                [columns.get(cell.x + dx, cell.y), columns.get(cell.x, cell.y + dy), None, None]
            } else {
                [
                    columns.get(cell.x - dy, cell.y + dx),
                    columns.get(cell.x + dy, cell.y - dx),
                    columns.get(nx - dy, ny + dx),
                    columns.get(nx + dy, ny - dx),
                ]
            };
            let stair_bridged = lvls.iter().any(|&(tz, nb_idx)| {
                if (tz - cell.z).abs() > max_bridge_dz {
                    return false;
                }
                if let Some(occupied) = occupied_clearance {
                    let top_z_m =
                        metric_step.map_or(cell_z_m, |(zs, _)| cell_z_m.max(zs[nb_idx as usize]));
                    if occupied.occupied_above_stair(nx, ny, tz.max(cell.z), cell.z, top_z_m) {
                        return false;
                    }
                }
                sides.iter().any(|side| {
                    side.is_some_and(|sl| {
                        corner_bridges_stair(cell.z, cell_idx, tz, nb_idx, sl, step_cells, metric_step)
                    })
                })
            });
            if stair_bridged {
                continue;
            }
        }
        if occupied_clearance.is_some_and(|occ| occ.occupied_above(nx, ny, cell.z, cell_z_m)) {
            if is_diag {
                update_min(DIAG_CORNER_SEED);
                continue;
            }
            return Some(0.0);
        }
        // Observed surface at/below clearance height that failed step check -> real cliff/ledge.
        if nb_levels.is_some_and(blocks_surface) {
            return Some(0.0);
        }
        let (mut resumes_same_layer, mut wall_foot_seed) = (false, None);
        for distance in 2..=shadow_scan {
            let (sx, sy) = (cell.x + dx * distance, cell.y + dy * distance);
            if let Some(lvls) = columns.get(sx, sy) {
                if levels_step_ok_span(
                    lvls, cell.z, cell_idx, step_cells, distance, ray_step, resolution, metric_step,
                ) {
                    resumes_same_layer = true;
                    break;
                }
                if blocks_surface(lvls) {
                    return Some(0.0);
                }
            }
            if distance <= wall_foot_scan
                && occupied_clearance.is_some_and(|occ| occ.occupied_above(sx, sy, cell.z, cell_z_m))
            {
                wall_foot_seed = Some(((distance - 1) as f32) * ray_step);
                break;
            }
        }
        if !resumes_same_layer {
            if let Some(sd) = wall_foot_seed {
                update_min(sd);
            } else if is_diag && col_step_ok(cell.x + dx, cell.y) && col_step_ok(cell.x, cell.y + dy) {
                update_min(DIAG_CORNER_SEED);
            } else {
                return Some(0.0);
            }
        }
    }
    best_seed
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

#[derive(Clone, Copy)]
struct StairCtx<'a> {
    cells: &'a [SurfaceCell],
    columns: &'a ColumnGrid<(i32, u32)>,
    wall: &'a [f32],
    sz: Option<&'a [f32]>,
    step_cells: i32,
    metric_limit: f32,
    max_slope: f32,
    res: f32,
    drop_thresh: f32,
}

#[inline(always)]
fn dense_slot_has_band(s: DenseSlot, values: &[(i32, u32)], z_lo: i32, z_hi: i32) -> bool {
    if s.len == 0 {
        return false;
    }
    if s.inline_z != i16::MIN {
        let z = i32::from(s.inline_z);
        return z >= z_lo && z <= z_hi;
    }
    let levels = &values[s.start as usize..s.start as usize + s.len as usize];
    if levels.len() <= 8 {
        levels.iter().any(|&(z, _)| z >= z_lo && z <= z_hi)
    } else {
        let pos = levels.partition_point(|&(z, _)| z < z_lo);
        pos < levels.len() && levels[pos].0 <= z_hi
    }
}

impl StairCtx<'_> {
    #[inline(always)]
    fn z_of(self, idx: usize) -> f32 {
        self.sz.map_or_else(|| self.cells[idx].z as f32, |sz| sz[idx])
    }

    #[inline(always)]
    fn has_corner(self, x: i32, y: i32, z_lo: i32, z_hi: i32) -> bool {
        self.columns
            .has_level_in_band(x, y, z_lo - self.step_cells, z_hi + self.step_cells)
    }

    #[inline(always)]
    fn walkable_step_no_corner(self, u: usize, cu: SurfaceCell, run: f32, tz: i32, v: usize) -> bool {
        if (tz - cu.z).abs() > self.step_cells {
            return false;
        }
        if let Some(sz) = self.sz {
            let dz_m = (sz[v] - sz[u]).abs();
            if self.metric_limit > 0.0 && dz_m > self.metric_limit + 1e-4 {
                return false;
            }
            if self.max_slope > 0.0
                && dz_m > 0.01
                && dz_m > self.max_slope * (run * self.res).max(0.28) + 0.02
            {
                return false;
            }
        }
        true
    }

    #[inline(always)]
    fn walkable_step(self, u: usize, cu: SurfaceCell, dx: i32, dy: i32, run: f32, tz: i32, v: usize) -> bool {
        if !self.walkable_step_no_corner(u, cu, run, tz, v) {
            return false;
        }
        if dx != 0 && dy != 0 {
            let (zlo, zhi) = (cu.z.min(tz), cu.z.max(tz));
            if !self.has_corner(cu.x + dx, cu.y, zlo, zhi)
                && !self.has_corner(cu.x, cu.y + dy, zlo, zhi)
            {
                return false;
            }
        }
        true
    }

    /// Visit 8-connected walkable neighbors of `u` that satisfy cheap prefilter `keep(state, v)`
    /// BEFORE evaluating `walkable_step` or diagonal corners. Preloads the 4 cardinal
    /// `DenseSlot`s once so interior diagonal corner checks incur zero bounds checks or lookups.
    #[inline(always)]
    fn for_each_walkable_nb_with<S>(
        self,
        u: usize,
        state: &mut S,
        mut keep: impl FnMut(&S, usize) -> bool,
        mut f: impl FnMut(&mut S, i32, i32, f32, usize) -> bool,
    ) -> bool {
        let cu = self.cells[u];
        if let Some((min_x, min_y, width, height, slots, values)) = self.columns.dense_parts() {
            let lx = cu.x - min_x;
            let ly = cu.y - min_y;
            if lx >= 1 && lx + 1 < width as i32 && ly >= 1 && ly + 1 < height as i32 {
                let base = (ly as usize) * width + (lx as usize);
                let s_xp = slots[base + 1];
                let s_xm = slots[base - 1];
                let s_yp = slots[base + width];
                let s_ym = slots[base - width];
                let cardinals: [(i32, i32, DenseSlot); 4] = [
                    (1, 0, s_xp),
                    (-1, 0, s_xm),
                    (0, 1, s_yp),
                    (0, -1, s_ym),
                ];
                for (dx, dy, s) in cardinals {
                    if s.len == 0 {
                        continue;
                    }
                    if s.inline_z != i16::MIN {
                        let v = s.start as usize;
                        if keep(state, v)
                            && self.walkable_step_no_corner(u, cu, 1.0, i32::from(s.inline_z), v)
                            && !f(state, dx, dy, 1.0, v)
                        {
                            return false;
                        }
                    } else {
                        let start = s.start as usize;
                        for &(tz, v_u32) in &values[start..start + s.len as usize] {
                            let v = v_u32 as usize;
                            if keep(state, v)
                                && self.walkable_step_no_corner(u, cu, 1.0, tz, v)
                                && !f(state, dx, dy, 1.0, v)
                            {
                                return false;
                            }
                        }
                    }
                }
                let diags: [(i32, i32, usize, DenseSlot, DenseSlot); 4] = [
                    (1, 1, base + width + 1, s_xp, s_yp),
                    (1, -1, base - width + 1, s_xp, s_ym),
                    (-1, 1, base + width - 1, s_xm, s_yp),
                    (-1, -1, base - width - 1, s_xm, s_ym),
                ];
                let step = self.step_cells;
                for (dx, dy, d_idx, c1, c2) in diags {
                    let s = slots[d_idx];
                    if s.len == 0 || (c1.len == 0 && c2.len == 0) {
                        continue;
                    }
                    if s.inline_z != i16::MIN {
                        let v = s.start as usize;
                        if !keep(state, v) {
                            continue;
                        }
                        let tz = i32::from(s.inline_z);
                        if !self.walkable_step_no_corner(u, cu, std::f32::consts::SQRT_2, tz, v) {
                            continue;
                        }
                        let zlo = cu.z.min(tz) - step;
                        let zhi = cu.z.max(tz) + step;
                        if (dense_slot_has_band(c1, values, zlo, zhi)
                            || dense_slot_has_band(c2, values, zlo, zhi))
                            && !f(state, dx, dy, std::f32::consts::SQRT_2, v)
                        {
                            return false;
                        }
                    } else {
                        let start = s.start as usize;
                        for &(tz, v_u32) in &values[start..start + s.len as usize] {
                            let v = v_u32 as usize;
                            if !keep(state, v)
                                || !self.walkable_step_no_corner(
                                    u,
                                    cu,
                                    std::f32::consts::SQRT_2,
                                    tz,
                                    v,
                                )
                            {
                                continue;
                            }
                            let zlo = cu.z.min(tz) - step;
                            let zhi = cu.z.max(tz) + step;
                            if (dense_slot_has_band(c1, values, zlo, zhi)
                                || dense_slot_has_band(c2, values, zlo, zhi))
                                && !f(state, dx, dy, std::f32::consts::SQRT_2, v)
                            {
                                return false;
                            }
                        }
                    }
                }
                return true;
            }
        }
        for &(dx, dy, run) in &DIRS_8 {
            let stop = self.columns.any_entry(cu.x + dx, cu.y + dy, |tz, v_u32| {
                let v = v_u32 as usize;
                keep(state, v)
                    && self.walkable_step(u, cu, dx, dy, run, tz, v)
                    && !f(state, dx, dy, run, v)
            });
            if stop {
                return false;
            }
        }
        true
    }

    #[inline(always)]
    fn for_each_walkable_nb_filtered(
        self,
        u: usize,
        mut keep: impl FnMut(usize) -> bool,
        mut f: impl FnMut(i32, i32, f32, usize) -> bool,
    ) -> bool {
        let mut unit = ();
        self.for_each_walkable_nb_with(u, &mut unit, |_, v| keep(v), |_, dx, dy, run, v| {
            f(dx, dy, run, v)
        })
    }

    /// Visit every 8-connected walkable neighbor of `u`, stopping early when `f` returns `false`.
    #[inline(always)]
    fn for_each_walkable_nb(self, u: usize, mut f: impl FnMut(i32, i32, f32, usize) -> bool) -> bool {
        let mut unit = ();
        self.for_each_walkable_nb_with(u, &mut unit, |_, _| true, |_, dx, dy, run, v| {
            f(dx, dy, run, v)
        })
    }

    // Reject narrow elevated crests / balustrade tops (`wall < 0.8` with no adjacent
    // `wall >= 1.0` walkable tread and opposing steep drops with at least one observed lower floor).
    fn is_narrow_elevated_crest(self, u: usize) -> bool {
        if self.wall[u] + 1e-4 >= 0.80
            || !self.for_each_walkable_nb(u, |_, _, _, v| self.wall[v] + 1e-4 < 1.0)
        {
            return false;
        }
        let cu = self.cells[u];
        let zu = self.z_of(u);
        let side_drop = |dx: i32, dy: i32| -> (bool, bool) {
            let run = if dx != 0 && dy != 0 { std::f32::consts::SQRT_2 } else { 1.0 };
            let (mut has_lower, mut prev) = (false, u);
            for step in 1..=2i32 {
                let Some(lvls) = self.columns.get(cu.x + dx * step, cu.y + dy * step) else {
                    return (true, has_lower);
                };
                if lvls.iter().any(|&(_, v)| zu - self.z_of(v as usize) >= self.drop_thresh) {
                    has_lower = true;
                }
                let Some(&(_, v_u32)) = lvls.iter().find(|&&(tz, v)| {
                    self.walkable_step(prev, self.cells[prev], dx, dy, run, tz, v as usize)
                }) else {
                    return (true, has_lower);
                };
                let v = v_u32 as usize;
                if self.wall[v] + 1e-4 >= 0.80 {
                    return (false, has_lower);
                }
                prev = v;
            }
            (false, has_lower)
        };
        for &(ax, ay) in &[(1, 0), (0, 1), (1, 1), (1, -1)] {
            let (d_pos, lo_pos) = side_drop(ax, ay);
            if d_pos {
                let (d_neg, lo_neg) = side_drop(-ax, -ay);
                if d_neg && (lo_pos || lo_neg) {
                    return true;
                }
            }
        }
        false
    }
}

/// Mark genuine multi-step stair/steep-ramp surface cells (plus bounded landing
/// connectors and stair-mouth throats) via a physical connected-component flood so narrow
/// staircases are never sealed shut by hard wall clearance, while flat rooms, single curbs,
/// floating canopies, and narrow elevated balustrades retain full clearance.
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
    if clearance <= 0.0 || n == 0 || wall.len() != n {
        return Vec::new();
    }
    let res = if resolution.is_finite() && resolution > 1e-4 {
        resolution as f32
    } else {
        0.20
    };
    let sz_slice = surface_z.filter(|sz| sz.len() == n);
    let ctx = StairCtx {
        cells,
        columns,
        wall,
        sz: sz_slice,
        step_cells: config.effective_max_step(),
        metric_limit: if sz_slice.is_some() && metric_step_limit_m > 0.0 {
            metric_step_limit_m
        } else {
            0.0
        },
        max_slope: config.max_slope.max(0.0),
        res,
        drop_thresh: if sz_slice.is_some() { 0.35 } else { 2.0 },
    };
    let min_step = if sz_slice.is_some() {
        (0.14 * res).clamp(0.020, 0.030)
    } else {
        1.0
    };
    let step_thresh = |run: f32| if sz_slice.is_some() { min_step * run } else { min_step };
    // Physical multi-step flight floor independent of voxel resolution (0.45 m metric / 2 voxels grid)
    // and minimum wall standoff on fine <= 0.12 m grids so wall-hugging debris (`wall = 0`) is never
    // exempted as a staircase while narrow real staircases (`wall >= 1.0`) remain passable.
    let min_flight_span = if sz_slice.is_some() { 0.45_f32 } else { 2.0_f32 };
    let stair_min_wall = if clearance >= 1.5 { 0.35_f32 } else { 0.0_f32 };
    let dilate_hops = if clearance > 1.0 + 1e-3 {
        ((0.60 / f64::from(res)).round() as usize).clamp(2, 6)
    } else {
        2usize
    };
    let is_open = |i: usize| wall[i] + 1e-6 >= clearance;
    let landing_min_wall = (clearance - 0.85).max(1.0).max(stair_min_wall);

    // Pass 1: seed `wall < clearance` non-crest cells with a walkable stepped neighbor
    // exceeding `min_step * run` (uniform >= 8 deg slope across cardinal & diagonal hops).
    // Evaluate cheap neighbor slope BEFORE `is_narrow_elevated_crest` (skips 95%+ flat cells).
    let (mut mark, mut frontier, mut marked_list) = (vec![0u8; n], Vec::new(), Vec::new());
    let pass1_check = |u: usize| -> bool {
        if is_open(u) || wall[u] + 1e-4 < stair_min_wall {
            return false;
        }
        let zu = ctx.z_of(u);
        let (mut has_up, mut has_down, mut flat_on_open_floor) = (false, false, false);
        ctx.for_each_walkable_nb(u, |_, _, run, v| {
            let dz = ctx.z_of(v) - zu;
            let thresh = step_thresh(run);
            if dz >= thresh {
                has_up = true;
            } else if dz <= -thresh {
                has_down = true;
            } else if dz.abs() < min_step && is_open(v) {
                flat_on_open_floor = true;
            }
            true
        });
        (has_up || has_down)
            && !(flat_on_open_floor && !(has_up && has_down))
            && !ctx.is_narrow_elevated_crest(u)
    };
    let workers = if n >= 32_768 {
        compute_workers_smt()
    } else if n >= 8_192 {
        compute_workers()
    } else {
        1
    };
    if workers <= 1 {
        for u in 0..n {
            if pass1_check(u) {
                mark[u] = 2;
                frontier.push(u as u32);
                marked_list.push(u as u32);
            }
        }
    } else {
        let chunk = n.div_ceil(workers);
        let p1_ref = &pass1_check;
        let parts: Vec<Vec<u32>> = parallel_map_workers(workers, |tid, _| {
            let start = tid * chunk;
            let end = (start + chunk).min(n);
            let mut out = Vec::new();
            for u in start..end {
                if p1_ref(u) {
                    out.push(u as u32);
                }
            }
            out
        });
        for part in parts {
            for u_u32 in part {
                mark[u_u32 as usize] = 2;
                frontier.push(u_u32);
                marked_list.push(u_u32);
            }
        }
    }
    if frontier.is_empty() {
        return Vec::new();
    }

    // Pass 2: resolution-scaled landing connectors (`wall >= landing_min_wall`).
    // Parallel level-synchronous BFS when frontier is non-trivial.
    if landing_min_wall + 1e-4 < clearance {
        if workers <= 1 || n < 8_192 {
            let mut next_frontier = Vec::new();
            for _ in 0..dilate_hops {
                next_frontier.clear();
                for &u_u32 in &frontier {
                    let mut st = (&mut mark, &mut marked_list, &mut next_frontier);
                    ctx.for_each_walkable_nb_with(
                        u_u32 as usize,
                        &mut st,
                        |s, v| s.0[v] == 0 && !is_open(v) && wall[v] + 1e-4 >= landing_min_wall,
                        |s, _, _, _, v| {
                            if !ctx.is_narrow_elevated_crest(v) {
                                s.0[v] = 1;
                                s.1.push(v as u32);
                                s.2.push(v as u32);
                            }
                            true
                        },
                    );
                }
                if next_frontier.is_empty() {
                    break;
                }
                std::mem::swap(&mut frontier, &mut next_frontier);
            }
        } else {
            let mark_atomic: Vec<AtomicU8> = mark.iter().map(|&m| AtomicU8::new(m)).collect();
            let ma_ref = mark_atomic.as_slice();
            for _ in 0..dilate_hops {
                let f_ref = frontier.as_slice();
                let next_frontier: Vec<u32> = if f_ref.len() < 256 {
                    let mut out = Vec::new();
                    for &u_u32 in f_ref {
                        ctx.for_each_walkable_nb_filtered(
                            u_u32 as usize,
                            |v| {
                                ma_ref[v].load(Ordering::Relaxed) == 0
                                    && !is_open(v)
                                    && wall[v] + 1e-4 >= landing_min_wall
                            },
                            |_, _, _, v| {
                                if !ctx.is_narrow_elevated_crest(v)
                                    && ma_ref[v].swap(1, Ordering::Relaxed) == 0
                                {
                                    out.push(v as u32);
                                }
                                true
                            },
                        );
                    }
                    out
                } else {
                    let w_active = workers.min(f_ref.len().div_ceil(128)).max(1);
                    let chunk = f_ref.len().div_ceil(w_active);
                    let parts = parallel_map_workers(w_active, |tid, _| {
                        let start = tid * chunk;
                        let end = (start + chunk).min(f_ref.len());
                        let mut out = Vec::new();
                        for &u_u32 in &f_ref[start..end] {
                            ctx.for_each_walkable_nb_filtered(
                                u_u32 as usize,
                                |v| {
                                    ma_ref[v].load(Ordering::Relaxed) == 0
                                        && !is_open(v)
                                        && wall[v] + 1e-4 >= landing_min_wall
                                },
                                |_, _, _, v| {
                                    if !ctx.is_narrow_elevated_crest(v)
                                        && ma_ref[v].swap(1, Ordering::Relaxed) == 0
                                    {
                                        out.push(v as u32);
                                    }
                                    true
                                },
                            );
                        }
                        out
                    });
                    let total: usize = parts.iter().map(Vec::len).sum();
                    let mut merged = Vec::with_capacity(total);
                    for part in parts {
                        merged.extend_from_slice(&part);
                    }
                    merged
                };
                if next_frontier.is_empty() {
                    break;
                }
                marked_list.extend_from_slice(&next_frontier);
                frontier = next_frontier;
            }
            for (dst, src) in mark.iter_mut().zip(mark_atomic) {
                *dst = src.into_inner();
            }
        }
    }

    // Follow monotonic slope into adjacent `wall >= clearance` ramp cells (4 hops).
    let trace_ramp_z = |start: usize, sign: f32| -> f32 {
        let mut cur = start;
        for _ in 0..4 {
            let zc = ctx.z_of(cur);
            let mut best: Option<(usize, f32)> = None;
            ctx.for_each_walkable_nb_filtered(
                cur,
                |q| is_open(q),
                |_, _, run, q| {
                    let dz = (ctx.z_of(q) - zc) * sign;
                    if dz >= step_thresh(run) && best.is_none_or(|(_, bz)| dz > (bz - zc) * sign) {
                        best = Some((q, ctx.z_of(q)));
                    }
                    true
                },
            );
            let Some((nq, _)) = best else { break };
            cur = nq;
        }
        ctx.z_of(cur)
    };

    // Pass 3: connected-component validation requiring walkable floor contact (direct or
    // via a 1-cell non-crest throat bridge) and vertical span `>= min_flight_span`.
    const THROAT_UNKNOWN: u32 = u32::MAX;
    const THROAT_NONE: u32 = u32::MAX - 1;
    let mut exempt = vec![0u8; n];
    let mut any_kept = false;

    if workers > 1 && marked_list.len() >= 2_048 {
        // Parallel Pass 3: precompute per-marked-cell walkable marked neighbors, direct
        // floor contacts, and atomic-memoized throat resolutions across all workers, then
        // run L2-resident DFS over only the compact `0..m` marked graph and parallelize
        // `trace_ramp_z` for unique floor contacts of short components.
        let m = marked_list.len();
        let mut marked_pos = vec![u32::MAX; n];
        for (mi, &u_u32) in marked_list.iter().enumerate() {
            marked_pos[u_u32 as usize] = mi as u32;
        }
        let throat_cache: Vec<AtomicU32> = (0..n).map(|_| AtomicU32::new(THROAT_UNKNOWN)).collect();
        let ml_ref = marked_list.as_slice();
        let mark_ref = mark.as_slice();
        let mp_ref = marked_pos.as_slice();
        let tc_ref = throat_cache.as_slice();

        #[derive(Clone, Copy)]
        struct MarkedNodeInfo {
            z_min: f32,
            z_max: f32,
            nb_off: u32,
            contact_off: u32,
            throat_off: u32,
            nb_len: u16,
            contact_len: u16,
            throat_len: u16,
            touches_floor: bool,
        }

        let chunk = m.div_ceil(workers);
        let chunk_parts: Vec<(Vec<MarkedNodeInfo>, Vec<u32>, Vec<u32>, Vec<u32>)> =
            parallel_map_workers(workers, |tid, _| {
                let start = tid * chunk;
                let end = (start + chunk).min(m);
                if start >= end {
                    return (Vec::new(), Vec::new(), Vec::new(), Vec::new());
                }
                let len = end - start;
                let mut infos = Vec::with_capacity(len);
                let mut nbs_pool: Vec<u32> = Vec::with_capacity(len.saturating_mul(6));
                let mut contacts_pool: Vec<u32> = Vec::with_capacity(len);
                let mut throats_pool: Vec<u32> = Vec::with_capacity(len / 4);
                let mut local_throats: Vec<usize> = Vec::with_capacity(8);
                for &u_u32 in &ml_ref[start..end] {
                    let u = u_u32 as usize;
                    let is_step = mark_ref[u] == 2;
                    let (mut z_min, mut z_max) = if is_step {
                        let zu = ctx.z_of(u);
                        (zu, zu)
                    } else {
                        (f32::INFINITY, f32::NEG_INFINITY)
                    };
                    let nb_off = nbs_pool.len() as u32;
                    let mut u_direct_floor = false;
                    let c_off = contacts_pool.len() as u32;
                    let t_off = throats_pool.len() as u32;
                    local_throats.clear();
                    ctx.for_each_walkable_nb_filtered(
                        u,
                        |v| {
                            mark_ref[v] != 0
                                || is_open(v)
                                || (is_step && wall[v] + 1e-4 >= stair_min_wall)
                        },
                        |_, _, _, v| {
                            if mark_ref[v] != 0 {
                                nbs_pool.push(mp_ref[v]);
                            } else if is_open(v) {
                                u_direct_floor = true;
                                contacts_pool.push(v as u32);
                                if is_step {
                                    let zv = ctx.z_of(v);
                                    z_min = z_min.min(zv);
                                    z_max = z_max.max(zv);
                                }
                            } else {
                                local_throats.push(v);
                            }
                            true
                        },
                    );
                    let mut touches_floor = u_direct_floor;
                    if is_step && !u_direct_floor {
                        for &t in &local_throats {
                            let cached = tc_ref[t].load(Ordering::Relaxed);
                            let hit = if cached != THROAT_UNKNOWN {
                                cached
                            } else {
                                let mut floor_hit = THROAT_NONE;
                                ctx.for_each_walkable_nb_filtered(
                                    t,
                                    |w| is_open(w),
                                    |_, _, _, w| {
                                        floor_hit = w as u32;
                                        false
                                    },
                                );
                                if floor_hit != THROAT_NONE
                                    && clearance + 1e-4 < 1.0
                                    && ctx.is_narrow_elevated_crest(t)
                                {
                                    floor_hit = THROAT_NONE;
                                }
                                tc_ref[t].store(floor_hit, Ordering::Relaxed);
                                floor_hit
                            };
                            if hit != THROAT_NONE {
                                touches_floor = true;
                                contacts_pool.push(hit);
                                let zt = ctx.z_of(t);
                                z_min = z_min.min(zt);
                                z_max = z_max.max(zt);
                                throats_pool.push(t as u32);
                            }
                        }
                    }
                    infos.push(MarkedNodeInfo {
                        z_min,
                        z_max,
                        nb_off,
                        contact_off: c_off,
                        throat_off: t_off,
                        nb_len: (nbs_pool.len() as u32 - nb_off) as u16,
                        contact_len: (contacts_pool.len() as u32 - c_off) as u16,
                        throat_len: (throats_pool.len() as u32 - t_off) as u16,
                        touches_floor,
                    });
                }
                (infos, nbs_pool, contacts_pool, throats_pool)
            });

        let mut infos = Vec::with_capacity(m);
        let total_nb: usize = chunk_parts.iter().map(|p| p.1.len()).sum();
        let total_c: usize = chunk_parts.iter().map(|p| p.2.len()).sum();
        let total_t: usize = chunk_parts.iter().map(|p| p.3.len()).sum();
        let mut all_nbs = Vec::with_capacity(total_nb);
        let mut all_contacts = Vec::with_capacity(total_c);
        let mut all_throats = Vec::with_capacity(total_t);
        for (part_infos, part_nb, part_c, part_t) in chunk_parts {
            let nb_base = all_nbs.len() as u32;
            let c_base = all_contacts.len() as u32;
            let t_base = all_throats.len() as u32;
            all_nbs.extend_from_slice(&part_nb);
            all_contacts.extend_from_slice(&part_c);
            all_throats.extend_from_slice(&part_t);
            for mut info in part_infos {
                info.nb_off += nb_base;
                info.contact_off += c_base;
                info.throat_off += t_base;
                infos.push(info);
            }
        }

        // L2-resident DFS over `0..m` precomputed marked graph.
        let mut visited_m = vec![0u8; m];
        let mut contact_stamp = vec![0u32; n];
        let mut contact_gen = 0u32;
        let mut unique_ramp_contacts: Vec<u32> = Vec::new();
        let mut ramp_idx_map = crate::fast_grid::fast_map_with_capacity::<u32, u32>(1024);
        let mut pending_comps: Vec<(Vec<u32>, Vec<u32>, Vec<u32>, f32, f32)> = Vec::new();
        let mut stack_m = Vec::with_capacity(64);
        let mut comp_cells = Vec::with_capacity(64);
        let mut comp_throats = Vec::with_capacity(16);
        let mut comp_contacts = Vec::with_capacity(16);

        for seed_m in 0..m {
            if visited_m[seed_m] != 0 {
                continue;
            }
            visited_m[seed_m] = 1;
            contact_gen = contact_gen.wrapping_add(1);
            if contact_gen == 0 {
                contact_stamp.fill(0);
                contact_gen = 1;
            }
            stack_m.clear();
            comp_cells.clear();
            comp_throats.clear();
            comp_contacts.clear();
            stack_m.push(seed_m as u32);
            comp_cells.push(marked_list[seed_m]);
            let (mut z_min, mut z_max, mut touches_floor) =
                (f32::INFINITY, f32::NEG_INFINITY, false);
            while let Some(cur_m) = stack_m.pop() {
                let info = &infos[cur_m as usize];
                z_min = z_min.min(info.z_min);
                z_max = z_max.max(info.z_max);
                touches_floor |= info.touches_floor;
                let cs = info.contact_off as usize;
                for &c_u32 in &all_contacts[cs..cs + info.contact_len as usize] {
                    if contact_stamp[c_u32 as usize] != contact_gen {
                        contact_stamp[c_u32 as usize] = contact_gen;
                        comp_contacts.push(c_u32);
                    }
                }
                let ts = info.throat_off as usize;
                comp_throats.extend_from_slice(&all_throats[ts..ts + info.throat_len as usize]);
                let ns = info.nb_off as usize;
                for &nb_m in &all_nbs[ns..ns + info.nb_len as usize] {
                    if visited_m[nb_m as usize] == 0 {
                        visited_m[nb_m as usize] = 1;
                        stack_m.push(nb_m);
                        comp_cells.push(marked_list[nb_m as usize]);
                    }
                }
            }
            if !touches_floor {
                continue;
            }
            if z_max - z_min + 1e-4 >= min_flight_span {
                let valid_size = comp_cells.len() >= 2
                    || (comp_cells.len() == 1 && {
                        let z0 = ctx.z_of(comp_cells[0] as usize);
                        z_min < z0 - 1e-4 && z_max > z0 + 1e-4
                    });
                if valid_size {
                    any_kept = true;
                    for &idx_u32 in comp_cells.iter().chain(&comp_throats) {
                        exempt[idx_u32 as usize] = 1;
                    }
                }
            } else if !comp_contacts.is_empty() {
                let mut mapped_cts = Vec::with_capacity(comp_contacts.len());
                for &c_u32 in &comp_contacts {
                    let next_id = unique_ramp_contacts.len() as u32;
                    let id = *ramp_idx_map.entry(c_u32).or_insert_with(|| {
                        unique_ramp_contacts.push(c_u32);
                        next_id
                    });
                    mapped_cts.push(id);
                }
                pending_comps.push((
                    std::mem::take(&mut comp_cells),
                    std::mem::take(&mut comp_throats),
                    mapped_cts,
                    z_min,
                    z_max,
                ));
            }
        }

        if !pending_comps.is_empty() {
            let urc_ref = unique_ramp_contacts.as_slice();
            let tr_ref = &trace_ramp_z;
            let ramp_res: Vec<(f32, f32)> = if urc_ref.len() < 256 {
                urc_ref
                    .iter()
                    .map(|&c| (tr_ref(c as usize, 1.0), tr_ref(c as usize, -1.0)))
                    .collect()
            } else {
                let w_r = workers.min(urc_ref.len().div_ceil(128)).max(1);
                let r_chunk = urc_ref.len().div_ceil(w_r);
                let parts = parallel_map_workers(w_r, |tid, _| {
                    let start = tid * r_chunk;
                    let end = (start + r_chunk).min(urc_ref.len());
                    urc_ref[start..end]
                        .iter()
                        .map(|&c| (tr_ref(c as usize, 1.0), tr_ref(c as usize, -1.0)))
                        .collect::<Vec<_>>()
                });
                let mut flat = Vec::with_capacity(urc_ref.len());
                for p in parts {
                    flat.extend_from_slice(&p);
                }
                flat
            };
            for (comp_c, comp_t, comp_cts, mut z_min, mut z_max) in pending_comps {
                for id in comp_cts {
                    let (up, dn) = ramp_res[id as usize];
                    z_max = z_max.max(up);
                    z_min = z_min.min(dn);
                    if z_max - z_min + 1e-4 >= min_flight_span {
                        break;
                    }
                }
                let valid_size = comp_c.len() >= 2
                    || (comp_c.len() == 1 && {
                        let z0 = ctx.z_of(comp_c[0] as usize);
                        z_min < z0 - 1e-4 && z_max > z0 + 1e-4
                    });
                if valid_size && z_max - z_min + 1e-4 >= min_flight_span {
                    any_kept = true;
                    for &idx_u32 in comp_c.iter().chain(&comp_t) {
                        exempt[idx_u32 as usize] = 1;
                    }
                }
            }
        }
    } else {
        let mut visited = vec![0u8; n];
        let mut throat_floor_cache = vec![THROAT_UNKNOWN; n];
        let mut contact_stamp = vec![0u32; n];
        let mut contact_gen = 0u32;
        let mut ramp_up_cache: Vec<f32> = Vec::new();
        let mut ramp_dn_cache: Vec<f32> = Vec::new();
        let (mut stack, mut comp) = (Vec::with_capacity(64), Vec::with_capacity(64));
        let (mut throats, mut contacts) = (Vec::with_capacity(16), Vec::with_capacity(16));
        let mut throat_cands = Vec::with_capacity(16);
        for &seed_u32 in &marked_list {
            let seed = seed_u32 as usize;
            if visited[seed] != 0 {
                continue;
            }
            visited[seed] = 1;
            contact_gen = contact_gen.wrapping_add(1);
            if contact_gen == 0 {
                contact_stamp.fill(0);
                contact_gen = 1;
            }
            stack.clear();
            comp.clear();
            throats.clear();
            contacts.clear();
            stack.push(seed_u32);
            comp.push(seed_u32);
            let (mut z_min, mut z_max, mut touches_floor) =
                (f32::INFINITY, f32::NEG_INFINITY, false);

            while let Some(u_u32) = stack.pop() {
                let u = u_u32 as usize;
                let is_step = mark[u] == 2;
                if is_step {
                    let zu = ctx.z_of(u);
                    z_min = z_min.min(zu);
                    z_max = z_max.max(zu);
                }
                let mut u_direct_floor = false;
                throat_cands.clear();
                {
                    let mut dfs_st = (
                        &mut visited,
                        &mut stack,
                        &mut comp,
                        &mut touches_floor,
                        &mut u_direct_floor,
                        &mut contact_stamp,
                        &mut contacts,
                        &mut throat_cands,
                        &mut z_min,
                        &mut z_max,
                    );
                    ctx.for_each_walkable_nb_with(
                        u,
                        &mut dfs_st,
                        |s, v| {
                            if mark[v] != 0 {
                                s.0[v] == 0
                            } else if is_open(v) {
                                true
                            } else {
                                is_step && wall[v] + 1e-4 >= stair_min_wall
                            }
                        },
                        |s, _, _, _, v| {
                            if mark[v] != 0 {
                                s.0[v] = 1;
                                s.1.push(v as u32);
                                s.2.push(v as u32);
                            } else if is_open(v) {
                                *s.3 = true;
                                *s.4 = true;
                                if s.5[v] != contact_gen {
                                    s.5[v] = contact_gen;
                                    s.6.push(v as u32);
                                }
                                if is_step {
                                    let zv = ctx.z_of(v);
                                    *s.8 = s.8.min(zv);
                                    *s.9 = s.9.max(zv);
                                }
                            } else {
                                s.7.push(v);
                            }
                            true
                        },
                    );
                }
                if is_step && !u_direct_floor {
                    for &t in &throat_cands {
                        let cached = throat_floor_cache[t];
                        let hit = if cached != THROAT_UNKNOWN {
                            cached
                        } else {
                            let mut floor_hit = THROAT_NONE;
                            ctx.for_each_walkable_nb_filtered(
                                t,
                                |w| is_open(w),
                                |_, _, _, w| {
                                    floor_hit = w as u32;
                                    false
                                },
                            );
                            if floor_hit != THROAT_NONE
                                && clearance + 1e-4 < 1.0
                                && ctx.is_narrow_elevated_crest(t)
                            {
                                floor_hit = THROAT_NONE;
                            }
                            throat_floor_cache[t] = floor_hit;
                            floor_hit
                        };
                        if hit != THROAT_NONE {
                            touches_floor = true;
                            let hi = hit as usize;
                            if contact_stamp[hi] != contact_gen {
                                contact_stamp[hi] = contact_gen;
                                contacts.push(hit);
                            }
                            let zt = ctx.z_of(t);
                            z_min = z_min.min(zt);
                            z_max = z_max.max(zt);
                            throats.push(t as u32);
                        }
                    }
                }
            }

            if touches_floor && z_max - z_min + 1e-4 < min_flight_span {
                if ramp_up_cache.is_empty() {
                    ramp_up_cache.resize(n, f32::NAN);
                    ramp_dn_cache.resize(n, f32::NAN);
                }
                for &c_u32 in &contacts {
                    let ci = c_u32 as usize;
                    let up = if ramp_up_cache[ci].is_nan() {
                        let v = trace_ramp_z(ci, 1.0);
                        ramp_up_cache[ci] = v;
                        v
                    } else {
                        ramp_up_cache[ci]
                    };
                    let dn = if ramp_dn_cache[ci].is_nan() {
                        let v = trace_ramp_z(ci, -1.0);
                        ramp_dn_cache[ci] = v;
                        v
                    } else {
                        ramp_dn_cache[ci]
                    };
                    z_max = z_max.max(up);
                    z_min = z_min.min(dn);
                    if z_max - z_min + 1e-4 >= min_flight_span {
                        break;
                    }
                }
            }

            let valid_size = comp.len() >= 2
                || (comp.len() == 1 && {
                    let z0 = ctx.z_of(comp[0] as usize);
                    z_min < z0 - 1e-4 && z_max > z0 + 1e-4
                });
            if touches_floor && valid_size && z_max - z_min + 1e-4 >= min_flight_span {
                any_kept = true;
                for &idx_u32 in comp.iter().chain(&throats) {
                    exempt[idx_u32 as usize] = 1;
                }
            }
        }
    }

    if !any_kept {
        return Vec::new();
    }

    // Pass 4: when `stair_min_wall > 0.0`, bridge 1-cell non-crest `wall = 0` stair-tread
    // pinches sandwiched between verified wide (`wall >= 1.0`) stair treads and another
    // allowed stair/floor cell on the opposite side.
    if stair_min_wall > 0.0 {
        let exempt_ref = exempt.as_slice();
        let pass4_check = |u: usize| -> bool {
            if exempt_ref[u] != 0 || is_open(u) || wall[u] + 1e-4 >= stair_min_wall {
                return false;
            }
            let zu = ctx.z_of(u);
            let mut nbs: [(i32, i32, f32, bool); 8] = [(0, 0, 0.0, false); 8];
            let mut nb_len = 0usize;
            ctx.for_each_walkable_nb(u, |dx, dy, _, v| {
                if nb_len > 0 && nbs[nb_len - 1].0 == dx && nbs[nb_len - 1].1 == dy {
                    return true;
                }
                let is_wide_stair = exempt_ref[v] != 0 && wall[v] + 1e-4 >= 1.0;
                if (is_wide_stair || is_open(v)) && nb_len < nbs.len() {
                    nbs[nb_len] = (dx, dy, ctx.z_of(v) - zu, is_wide_stair);
                    nb_len += 1;
                }
                true
            });
            for i in 0..nb_len {
                for j in (i + 1)..nb_len {
                    let ((ax, ay, adz, a_stair), (bx, by, bdz, b_stair)) = (nbs[i], nbs[j]);
                    if (a_stair || b_stair)
                        && ax * bx + ay * by <= 0
                        && (adz.abs() >= min_step || bdz.abs() >= min_step)
                    {
                        return !ctx.is_narrow_elevated_crest(u);
                    }
                }
            }
            false
        };
        let bridges: Vec<usize> = if workers <= 1 {
            (0..n).filter(|&u| pass4_check(u)).collect()
        } else {
            let chunk = n.div_ceil(workers);
            let p4_ref = &pass4_check;
            parallel_map_workers(workers, |tid, _| {
                let start = tid * chunk;
                let end = (start + chunk).min(n);
                let mut out = Vec::new();
                for u in start..end {
                    if p4_ref(u) {
                        out.push(u);
                    }
                }
                out
            })
            .into_iter()
            .flatten()
            .collect()
        };
        for u in bridges {
            exempt[u] = 1;
        }
    }

    exempt
}

#[cfg(test)]
#[inline(always)]
fn hop_ok(
    check_hops: bool,
    a: SurfaceCell,
    b: SurfaceCell,
    columns: &ColumnGrid<(i32, u32)>,
    wall: &[f32],
    stair_exempt: &[u8],
    clearance: f32,
) -> bool {
    !check_hops || crate::edges::hop_clears_wall(a, b, columns, wall, stair_exempt, clearance)
}

/// Mark allowed cells that belong to a connected allowed component of at least
/// `min_comp` cells (or containing a forced node), pruning isolated junk specks
/// before Voronoi node placement.
#[cfg(test)]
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
            for &v_u32 in adjacency.targets(u) {
                let v = v_u32 as usize;
                if seen[v]
                    || !cell_allowed(v, wall, clearance, stair_exempt)
                    || !hop_ok(check_hops, cu, cells[v], columns, wall, stair_exempt, clearance)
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

#[inline(always)]
fn bit_is_set(bits: &[u64], i: usize) -> bool {
    (bits[i >> 6] & (1u64 << (i & 63))) != 0
}

#[inline(always)]
fn bit_set(bits: &mut [u64], i: usize) {
    bits[i >> 6] |= 1u64 << (i & 63);
}

fn sort_candidates_by_wall(
    cells: &[SurfaceCell],
    wall: &[f32],
    eligible: &[u8],
    blocked: &[u64],
) -> Vec<u32> {
    let sorted_order = cells.windows(2).all(|w| w[0] < w[1]);
    if sorted_order {
        // Pack inverted non-negative IEEE-754 f32 bits + ascending cell index into one u64
        // for branchless integer sorting (exact match to `wall.total_cmp` desc, `idx` asc).
        let mut keys: Vec<u64> = (0..cells.len())
            .filter(|&i| eligible[i] != 0 && !bit_is_set(blocked, i))
            .map(|i| {
                let w_inv = f32_to_radix_key(wall[i]) ^ u32::MAX;
                (u64::from(w_inv) << 32) | (i as u64)
            })
            .collect();
        keys.sort_unstable();
        return keys.into_iter().map(|k| k as u32).collect();
    }
    let mut candidates: Vec<(f32, u32)> = (0..cells.len())
        .filter(|&i| eligible[i] != 0 && !bit_is_set(blocked, i))
        .map(|i| (wall[i], i as u32))
        .collect();
    candidates.sort_unstable_by(|a, b| {
        b.0.total_cmp(&a.0)
            .then(cells[a.1 as usize].cmp(&cells[b.1 as usize]))
    });
    candidates.into_iter().map(|(_, idx)| idx).collect()
}

/// Fast node placement operating directly on a pre-filtered `allowed_adj` CSR whose edges
/// already satisfy `cell_allowed(v)` and `hop_clears_wall(u, v)`, eliminating redundant
/// multi-cell wall checks across eligible-mask, spacing BFS, and component coverage passes.
pub(crate) fn place_nodes_with_allowed_adj(
    cells: &[SurfaceCell],
    allowed_adj: &CsrAdjacency,
    allowed_mask: &[u8],
    wall: &[f32],
    config: GraphConfig,
    forced_cells: &[SurfaceCell],
) -> Vec<usize> {
    let n = cells.len();
    let spacing = config.node_spacing_cells.max(1) as i64;
    let mut nodes = forced_cells
        .iter()
        .filter_map(|cell| cells.binary_search(cell).ok())
        .collect::<Vec<_>>();
    nodes.sort_unstable();
    nodes.dedup();

    let mut is_selected = vec![false; n];
    for &idx in &nodes {
        is_selected[idx] = true;
    }

    let min_comp = if n >= MIN_COMPONENT_CELLS {
        MIN_COMPONENT_CELLS
    } else {
        1
    };

    // Eligible mask via pure flat CSR DFS over pre-filtered `allowed_adj`.
    let mut eligible = vec![0u8; n];
    let mut seen = vec![false; n];
    let mut stack = Vec::with_capacity(64);
    let mut comp = Vec::with_capacity(64);
    let mut eligible_count = 0usize;
    for seed in 0..n {
        if seen[seed] || allowed_mask[seed] == 0 {
            continue;
        }
        stack.clear();
        comp.clear();
        seen[seed] = true;
        stack.push(seed);
        comp.push(seed);
        let mut has_forced = is_selected[seed];
        while let Some(u) = stack.pop() {
            for &v_u32 in allowed_adj.targets(u) {
                let v = v_u32 as usize;
                if !seen[v] {
                    seen[v] = true;
                    stack.push(v);
                    comp.push(v);
                    has_forced |= is_selected[v];
                }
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
            if allowed_mask[i] != 0 {
                eligible[i] = 1;
            }
        }
    }

    if spacing == 1 {
        for index in 0..n {
            if !is_selected[index] && eligible[index] != 0 {
                nodes.push(index);
            }
        }
        nodes.sort_unstable();
        return nodes;
    }

    let min_dist_sq = spacing * spacing;
    let max_depth = (spacing - 1) as usize;
    let mut blocked = vec![0u64; (n + 63) >> 6];
    let mut bfs_stamp = vec![0u32; n];
    let mut bfs_gen = 0u32;
    let mut bfs_queue: Vec<(u32, u32)> = Vec::with_capacity(64);
    // Pack coordinates into 6-byte `[i16; 3]` (`~895 KB` for 149k cells -> L2-resident!) when
    // all coordinates fit comfortably in `i16` (every map < 1.6 km at 0.10 m resolution).
    let fits_i16 = min_dist_sq <= i64::from(i32::MAX / 4)
        && cells.iter().all(|c| {
            c.x >= -16_000
                && c.x <= 16_000
                && c.y >= -16_000
                && c.y <= 16_000
                && c.z >= -16_000
                && c.z <= 16_000
        });
    let coords16: Vec<[i16; 3]> = if fits_i16 {
        cells
            .iter()
            .map(|c| [c.x as i16, c.y as i16, c.z as i16])
            .collect()
    } else {
        Vec::new()
    };
    let min_dist_sq_i32 = min_dist_sq as i32;

    let mut mark_blocked = |index: usize, blocked: &mut [u64]| {
        bfs_gen = bfs_gen.wrapping_add(1);
        if bfs_gen == 0 {
            bfs_stamp.fill(0);
            bfs_gen = 1;
        }
        bfs_queue.clear();
        bfs_stamp[index] = bfs_gen;
        bfs_queue.push((index as u32, 0));
        let mut q_head = 0usize;
        if !coords16.is_empty() {
            let [cx, cy, cz] = coords16[index];
            let (cxi, cyi, czi) = (i32::from(cx), i32::from(cy), i32::from(cz));
            while q_head < bfs_queue.len() {
                let (cur_u32, depth) = bfs_queue[q_head];
                q_head += 1;
                let next_depth = depth as usize + 1;
                let at_leaf = next_depth >= max_depth;
                if at_leaf {
                    for &nb_u32 in allowed_adj.targets(cur_u32 as usize) {
                        let nb = nb_u32 as usize;
                        if bit_is_set(blocked, nb) {
                            continue;
                        }
                        let [ox, oy, oz] = coords16[nb];
                        let dx = i32::from(ox) - cxi;
                        let dy = i32::from(oy) - cyi;
                        let dz = i32::from(oz) - czi;
                        if dx * dx + dy * dy + dz * dz < min_dist_sq_i32 && (dx != 0 || dy != 0) {
                            bit_set(blocked, nb);
                        }
                    }
                } else {
                    for &nb_u32 in allowed_adj.targets(cur_u32 as usize) {
                        let nb = nb_u32 as usize;
                        if bfs_stamp[nb] == bfs_gen {
                            continue;
                        }
                        bfs_stamp[nb] = bfs_gen;
                        let [ox, oy, oz] = coords16[nb];
                        let dx = i32::from(ox) - cxi;
                        let dy = i32::from(oy) - cyi;
                        let dz = i32::from(oz) - czi;
                        if dx * dx + dy * dy + dz * dz >= min_dist_sq_i32 {
                            continue;
                        }
                        if dx != 0 || dy != 0 {
                            bit_set(blocked, nb);
                        }
                        bfs_queue.push((nb_u32, next_depth as u32));
                    }
                }
            }
        } else {
            let c = cells[index];
            while q_head < bfs_queue.len() {
                let (cur_u32, depth) = bfs_queue[q_head];
                q_head += 1;
                let next_depth = depth as usize + 1;
                let at_leaf = next_depth >= max_depth;
                if at_leaf {
                    for &nb_u32 in allowed_adj.targets(cur_u32 as usize) {
                        let nb = nb_u32 as usize;
                        if bit_is_set(blocked, nb) {
                            continue;
                        }
                        let o = cells[nb];
                        if c.dist_sq(o) < min_dist_sq && (c.x != o.x || c.y != o.y) {
                            bit_set(blocked, nb);
                        }
                    }
                } else {
                    for &nb_u32 in allowed_adj.targets(cur_u32 as usize) {
                        let nb = nb_u32 as usize;
                        if bfs_stamp[nb] == bfs_gen {
                            continue;
                        }
                        bfs_stamp[nb] = bfs_gen;
                        let o = cells[nb];
                        if c.dist_sq(o) >= min_dist_sq {
                            continue;
                        }
                        if c.x != o.x || c.y != o.y {
                            bit_set(blocked, nb);
                        }
                        bfs_queue.push((nb_u32, next_depth as u32));
                    }
                }
            }
        }
    };
    for &idx in &nodes {
        bit_set(&mut blocked, idx);
        mark_blocked(idx, &mut blocked);
    }

    let sorted_cands = sort_candidates_by_wall(cells, wall, &eligible, &blocked);
    for index_u32 in sorted_cands {
        let index = index_u32 as usize;
        if bit_is_set(&blocked, index) {
            continue;
        }
        nodes.push(index);
        is_selected[index] = true;
        bit_set(&mut blocked, index);
        mark_blocked(index, &mut blocked);
    }

    // Guarantee every eligible (`>= MIN_COMPONENT_CELLS`) connected component has at least
    // one allowed node (handles directed one-way edges and forced-node suppression).
    let mut covered: Vec<u8> = (0..n)
        .map(|i| u8::from(eligible[i] != 0 && is_selected[i]))
        .collect();
    seen.fill(false);
    for seed in 0..n {
        if eligible[seed] == 0 || covered[seed] != 0 || seen[seed] {
            continue;
        }
        stack.clear();
        comp.clear();
        stack.push(seed);
        comp.push(seed);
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
            for &next_u32 in allowed_adj.targets(current) {
                let next = next_u32 as usize;
                if eligible[next] == 0 {
                    continue;
                }
                if covered[next] != 0 {
                    has_selected = true;
                    break 'dfs;
                }
                if !seen[next] {
                    seen[next] = true;
                    stack.push(next);
                    comp.push(next);
                }
            }
        }
        if has_selected {
            for &idx in &comp {
                covered[idx] = 1;
            }
        } else {
            nodes.push(best);
        }
    }
    nodes.sort_unstable();
    nodes
}

#[cfg(test)]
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
    } else {
        // Wall-respecting bounded walkable BFS of hop depth `< spacing`, preventing
        // cross-wall node suppression across thin partitions at any spacing.
        let min_dist_sq = spacing * spacing;
        let max_depth = (spacing - 1) as usize;
        let mut blocked = vec![0u64; (cells.len() + 63) >> 6];
        let mut bfs_stamp = vec![0u32; cells.len()];
        let mut bfs_gen = 0u32;
        let mut bfs_queue: Vec<(usize, usize)> = Vec::with_capacity(64);

        let mut mark_blocked = |index: usize, blocked: &mut [u64]| {
            let c = cells[index];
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
                for &nb_u32 in adjacency.targets(cur) {
                    let nb = nb_u32 as usize;
                    if bfs_stamp[nb] == bfs_gen
                        || !cell_allowed(nb, wall, clearance, stair_exempt)
                    {
                        continue;
                    }
                    let o = cells[nb];
                    if c.dist_sq(o) >= min_dist_sq
                        || !hop_ok(check_hops, cur_cell, o, columns, wall, stair_exempt, clearance)
                    {
                        continue;
                    }
                    bfs_stamp[nb] = bfs_gen;
                    if c.x != o.x || c.y != o.y {
                        bit_set(blocked, nb);
                    }
                    if next_depth < max_depth {
                        bfs_queue.push((nb, next_depth));
                    }
                }
            }
        };
        for &idx in &nodes {
            bit_set(&mut blocked, idx);
            mark_blocked(idx, &mut blocked);
        }

        for index_u32 in sort_candidates_by_wall(cells, wall, &eligible, &blocked) {
            let index = index_u32 as usize;
            if bit_is_set(&blocked, index) {
                continue;
            }
            nodes.push(index);
            is_selected[index] = true;
            bit_set(&mut blocked, index);
            mark_blocked(index, &mut blocked);
        }
    }

    // Guarantee every eligible (`>= MIN_COMPONENT_CELLS` and allowed) connected component
    // has at least one allowed node so Voronoi owns 100% of walkable cells without leaving
    // choke-separated pockets unowned or spawning degree-0 junk nodes on specks.
    let mut covered: Vec<u8> = (0..cells.len())
        .map(|i| u8::from(eligible[i] != 0 && is_selected[i]))
        .collect();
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
            for &next_u32 in adjacency.targets(current) {
                let next = next_u32 as usize;
                if eligible[next] == 0
                    || !hop_ok(check_hops, ccur, cells[next], columns, wall, stair_exempt, clearance)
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

#[cfg(test)]
mod tests {
    use super::*;

    pub(crate) fn wall_distances_grid_with_occupied(
        cells: &[SurfaceCell],
        adjacency: &CsrAdjacency,
        columns: &ColumnGrid<(i32, u32)>,
        step_cells: i32,
        occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
        metric_step: Option<(&[f32], f32)>,
    ) -> Vec<f32> {
        wall_distances_grid_with_occupied_metric(
            cells, adjacency, columns, step_cells, occupied_clearance, None, metric_step, 0.20,
        )
    }

    fn place_nodes_with_forced(
        cells: &[SurfaceCell],
        adjacency: &CsrAdjacency,
        columns: &ColumnGrid<(i32, u32)>,
        wall: &[f32],
        config: GraphConfig,
        forced_cells: &[SurfaceCell],
    ) -> Vec<usize> {
        place_nodes_with_forced_exempt(
            cells, adjacency, columns, wall, &[], config, 0.0, forced_cells,
        )
    }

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
                for &nb_u32 in adjacency.targets(cur) {
                    let nb = nb_u32 as usize;
                    if !cell_allowed(nb, wall, clearance, &[])
                        || c.dist_sq(cells[nb]) >= spacing * spacing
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
                        || cells[index].dist_sq(cells[other]) >= 4
                        || (check_hops
                            && !crate::edges::hop_clears_wall(
                                cells[other],
                                cells[index],
                                &columns,
                                wall,
                                &[],
                                clearance,
                            ))
                } else if spacing <= 5 {
                    cells[index].dist_sq(cells[other]) >= spacing * spacing
                        || !reachable_within(other, index)
                } else {
                    cells[index].dist_sq(cells[other]) >= spacing * spacing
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
                for &next_u32 in adjacency.targets(current) {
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

    // Unscanned empty diagonal void whose two orthogonal cardinal neighbors are walkable floor
    // must seed DIAG_CORNER_SEED (~0.2071), never stricter (0.0) than a solid wall.
    #[test]
    fn diag_void_corner_matches_wall_corner() {
        let mut cells = Vec::new();
        for x in 0..=10 {
            for y in 0..=10 {
                // Cut out an entire quadrant x >= 6, y >= 6 (unscanned empty void > 0.80 m deep).
                if x >= 6 && y >= 6 {
                    continue;
                }
                cells.push(SurfaceCell::new(x, y, 0));
            }
        }
        cells.sort_unstable();
        let cols = ColumnGrid::from_sorted_indexed(&cells);
        let cfg = GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 1,
            wall_clearance_cells: 1,
            max_step_cells: 1,
            ..GraphConfig::default()
        };
        let adj = crate::adjacency::build_adjacency_with_columns(&cells, &cols, cfg);
        let wall = wall_distances_grid_with_occupied_metric(
            &cells, &adj, &cols, 1, None, None, None, 0.20,
        );
        let idx = |x: i32, y: i32| cells.iter().position(|c| c.x == x && c.y == y).unwrap();
        assert_eq!(wall[idx(5, 6)], 0.0, "cardinal void edge must stay 0.0");
        assert_eq!(wall[idx(6, 5)], 0.0, "cardinal void edge must stay 0.0");
        assert!(
            (wall[idx(5, 5)] - (std::f32::consts::FRAC_1_SQRT_2 - 0.5)).abs() < 1e-4,
            "inner diagonal void corner with both cardinals floor must seed ~0.2071, got {}",
            wall[idx(5, 5)]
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

    // Gentle 7 deg sidewalk borders must NOT strip wall clearance via stair_exempt.
    #[test]
    fn stair_exempt_rejects_gentle_slope() {
        let res = 0.10_f64;
        let mut paired: Vec<(SurfaceCell, f32)> = Vec::new();
        for x in 0..40 {
            let z = x as f32 * 0.012;
            let cz = (f64::from(z) / res - 0.5).floor() as i32;
            for y in 0..6 {
                paired.push((SurfaceCell::new(x, y, cz), z));
            }
        }
        paired.sort_unstable_by_key(|&(c, _)| c);
        let cells: Vec<SurfaceCell> = paired.iter().map(|&(c, _)| c).collect();
        let sz: Vec<f32> = paired.iter().map(|&(_, z)| z).collect();
        let cols = ColumnGrid::from_sorted_indexed(&cells);
        let cfg = GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 3,
            wall_clearance_cells: 1,
            max_step_cells: 3,
            ..GraphConfig::default()
        };
        let metric = crate::adjacency::MetricStep::new(&sz, 0.265, res);
        let adj = crate::adjacency::build_adjacency_with_columns_metric(&cells, &cols, cfg, metric);
        let wall = wall_distances_grid_with_occupied_metric(
            &cells,
            &adj,
            &cols,
            2,
            None,
            None,
            Some((&sz, 0.265)),
            res,
        );
        let exempt = compute_stair_exempt(&cells, &cols, &wall, cfg, 1.0, Some(&sz), 0.265, res);
        assert!(exempt.is_empty(), "7 deg sidewalk border must not be exempted");
    }

    // 0.10 m mezzanine at z=1.50 m overlooking 1F at z=0.00 m (zero shadows) must mark
    // the upper cliff edge wall=0 instead of treating distant 1F as a same-layer resume.
    #[test]
    fn mezzanine_cliff_marks_wall_zero() {
        let res = 0.10_f64;
        let cz_1f = (0.00_f64 / res - 0.5).floor() as i32;
        let cz_2f = (1.50_f64 / res - 0.5).floor() as i32;
        let mut paired: Vec<(SurfaceCell, f32)> = Vec::new();
        for x in 0..=25 {
            for y in 0..=10 {
                paired.push((SurfaceCell::new(x, y, cz_1f), 0.00_f32));
                if x <= 10 {
                    paired.push((SurfaceCell::new(x, y, cz_2f), 1.50_f32));
                }
            }
        }
        paired.sort_unstable_by_key(|&(c, _)| c);
        let cells: Vec<SurfaceCell> = paired.iter().map(|&(c, _)| c).collect();
        let sz: Vec<f32> = paired.iter().map(|&(_, z)| z).collect();
        let cols = ColumnGrid::from_sorted_indexed(&cells);
        let occ_cols = ColumnGrid::from_sorted_z(&cells);
        let metric_occ = MetricOccClearance {
            grid: &cols,
            min_z: &sz,
            max_z: &sz,
            clearance_m: 0.74,
        };
        let cfg = GraphConfig {
            node_spacing_cells: 4,
            max_link_cells: 4,
            wall_clearance_cells: 3,
            max_step_cells: 3,
            ..GraphConfig::default()
        };
        let metric = crate::adjacency::MetricStep::new(&sz, 0.265, res);
        let adj = crate::adjacency::build_adjacency_with_columns_metric(&cells, &cols, cfg, metric);
        let wall = wall_distances_grid_with_occupied_metric(
            &cells,
            &adj,
            &cols,
            3,
            Some((&occ_cols, 8)),
            Some(metric_occ),
            Some((&sz, 0.265)),
            res,
        );
        let edge_idx = cols.find_index(SurfaceCell::new(10, 5, cz_2f)).unwrap();
        let inner_idx = cols.find_index(SurfaceCell::new(5, 5, cz_2f)).unwrap();
        assert_eq!(
            wall[edge_idx], 0.0,
            "0.10 m mezzanine cliff edge over 1F must have wall=0"
        );
        assert!(
            wall[inner_idx] >= 4.0,
            "mezzanine interior must retain clearance, got {}",
            wall[inner_idx]
        );
    }

    // Pass 4 bridges a 1-cell `wall = 0` tread pinch inside a verified stair flight for wider
    // robots (`clearance = 1.85`) while keeping flat-room debris and balustrade crests excluded.
    #[test]
    fn stair_bridge_keeps_debris_out() {
        let res = 0.10_f64;
        let mut paired: Vec<(SurfaceCell, f32)> = Vec::new();
        // Lower floor x=0..=9 (y=0..=10, z=0.00), upper floor x=22..=32 (y=0..=10, z=0.90),
        // and stair flight x=10..=21 (y=3..=7) rising 0.075 m/cell, with a 2-cell handrail
        // shadow at (15, 3..=4) so (15, 5) is pinched to wall = 0 between wide treads.
        for x in 0..=32 {
            for y in 0..=10 {
                if x <= 9 {
                    paired.push((SurfaceCell::new(x, y, -1), 0.00_f32));
                } else if x >= 22 {
                    paired.push((SurfaceCell::new(x, y, 8), 0.90_f32));
                } else if (3..=7).contains(&y) {
                    if x == 15 && y <= 4 {
                        continue; // side tread shadow pinching (15, 5) to wall = 0
                    }
                    let z = (x - 9) as f32 * 0.075;
                    let cz = (f64::from(z) / res - 0.5).floor() as i32;
                    paired.push((SurfaceCell::new(x, y, cz), z));
                }
            }
        }
        // Flat-room wall-hugging debris bump along y = 10 at x = 4 (isolated from stair flight).
        paired.retain(|&(c, _)| !(c.x == 4 && c.y == 10));
        paired.push((SurfaceCell::new(4, 10, 0), 0.12_f32));
        // Narrow 1-cell elevated balustrade crest at y = 0, x = 13..=17, z = 0.80 overlooking void.
        for x in 13..=17 {
            paired.push((SurfaceCell::new(x, 0, 7), 0.80_f32));
        }

        paired.sort_unstable_by_key(|&(c, _)| c);
        let cells: Vec<SurfaceCell> = paired.iter().map(|&(c, _)| c).collect();
        let sz: Vec<f32> = paired.iter().map(|&(_, z)| z).collect();
        let cols = ColumnGrid::from_sorted_indexed(&cells);
        // Solid side walls along stair flight (y = 2, y = 8) + handrail protrusion at (15, 4)
        // so (15, 5) has real occupied wall distance = 0.0 while neighboring treads have wall >= 1.0.
        let mut occ: Vec<SurfaceCell> = cells.clone();
        for x in 10..=21 {
            let z = (x - 9) as f32 * 0.075;
            let cz = (f64::from(z) / res - 0.5).floor() as i32;
            for dz in 1..=10 {
                occ.push(SurfaceCell::new(x, 2, cz + dz));
                occ.push(SurfaceCell::new(x, 8, cz + dz));
            }
        }
        for dz in 1..=10 {
            occ.push(SurfaceCell::new(15, 4, 3 + dz));
            occ.push(SurfaceCell::new(4, 11, dz));
        }
        occ.sort_unstable();
        occ.dedup();
        let occ_cols = ColumnGrid::from_sorted_z(&occ);

        let cfg = GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 3,
            wall_clearance_cells: 2,
            max_step_cells: 3,
            ..GraphConfig::default()
        };
        let metric = crate::adjacency::MetricStep::new(&sz, 0.265, res);
        let adj = crate::adjacency::build_adjacency_with_columns_metric(&cells, &cols, cfg, metric);
        let wall = wall_distances_grid_with_occupied_metric(
            &cells,
            &adj,
            &cols,
            3,
            Some((&occ_cols, 8)),
            None,
            Some((&sz, 0.265)),
            res,
        );
        let pinch_idx = cells
            .iter()
            .position(|c| c.x == 15 && c.y == 5)
            .expect("pinched stair cell");
        let debris_idx = cols.find_index(SurfaceCell::new(4, 10, 0)).unwrap();
        let crest_idx = cols.find_index(SurfaceCell::new(15, 0, 7)).unwrap();
        assert_eq!(wall[pinch_idx], 0.0, "pinched stair cell must start at wall=0");

        let exempt = compute_stair_exempt(&cells, &cols, &wall, cfg, 1.85, Some(&sz), 0.265, res);
        assert_eq!(
            exempt.get(pinch_idx).copied().unwrap_or(0),
            1,
            "Pass 4 must bridge 1-cell wall=0 stair-tread pinch between wide treads"
        );
        assert_eq!(
            exempt.get(debris_idx).copied().unwrap_or(0),
            0,
            "flat-room wall-hugging debris must remain excluded"
        );
        assert_eq!(
            exempt.get(crest_idx).copied().unwrap_or(0),
            0,
            "narrow elevated balustrade crest must remain excluded"
        );
    }
}

#[cfg(test)]
pub(crate) use tests::wall_distances_grid_with_occupied;
