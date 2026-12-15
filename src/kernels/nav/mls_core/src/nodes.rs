use crate::adjacency::{self, CsrAdjacency, MetricStep};
use crate::corridor::RadixMinHeap;
use crate::edges::LocalWallSeed;
use crate::fast_grid::{fast_map_with_capacity, ColumnGrid, DenseCols, DenseZCols, FastHashMap};
use crate::surfaces::neighbors;
#[cfg(test)]
use crate::surfaces::squared_distance;
use crate::{GraphConfig, RegionBounds, SurfaceCell};

const PARALLEL_WALL_CELLS: usize = 8192;
const MAX_WALL_THREADS: usize = 8;
const MAX_DENSE_COARSE_BUCKETS: i64 = 1_000_000;
const RADIX_SORT_MIN_CELLS: usize = 4096;

/// Computes surface-graph distance to physical walls and drop-offs.
///
/// When `occupied_clearance` is supplied (`(occupied_columns, body_clearance_cells)`),
/// any neighbor column with an occupied voxel at body height
/// `(cell.z + 1)..=(cell.z + body_clearance_cells)` is immediately a physical wall
/// (even for thin 1-cell partitions). Otherwise, a missing same-layer neighbor is
/// treated as a wall/drop-off unless the same floor layer resumes within 4 cells
/// (ignoring unrelated upper/lower floor decks such as 2F ceilings above 1F shadows).
pub(crate) fn wall_distances_grid_with_occupied(
    cells: &[SurfaceCell],
    adjacency: &CsrAdjacency,
    columns: &ColumnGrid<(i32, u32)>,
    step_cells: i32,
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
    metric_step: Option<(&[f32], f32)>,
) -> Vec<f32> {
    let metric_step = metric_step.filter(|(zs, limit)| zs.len() == cells.len() && *limit > 0.0);
    let mut distance = vec![f32::INFINITY; cells.len()];
    let mut queue = RadixMinHeap::new();
    let threads = if cells.len() >= PARALLEL_WALL_CELLS {
        std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .clamp(1, MAX_WALL_THREADS)
    } else {
        1
    };
    let dense_cols = columns.as_dense();
    let dense_occ = occupied_clearance.and_then(|(g, clr)| g.as_dense_z().map(|d| (d, clr)));
    if threads <= 1 {
        if let Some(dc) = dense_cols {
            let has_occ = occupied_clearance.is_some();
            if !has_occ || dense_occ.is_some() {
                for (index, &cell) in cells.iter().enumerate() {
                    if real_wall_adjacent_dense(index, cell, dc, step_cells, dense_occ, metric_step)
                    {
                        distance[index] = 0.0;
                        queue.push(0.0, index as u32);
                    }
                }
            } else {
                for (index, &cell) in cells.iter().enumerate() {
                    if real_wall_adjacent_grid(
                        index,
                        cell,
                        columns,
                        step_cells,
                        occupied_clearance,
                        metric_step,
                    ) {
                        distance[index] = 0.0;
                        queue.push(0.0, index as u32);
                    }
                }
            }
        } else {
            for (index, &cell) in cells.iter().enumerate() {
                if real_wall_adjacent_grid(
                    index,
                    cell,
                    columns,
                    step_cells,
                    occupied_clearance,
                    metric_step,
                ) {
                    distance[index] = 0.0;
                    queue.push(0.0, index as u32);
                }
            }
        }
    } else {
        let chunk_size = cells.len().div_ceil(threads);
        let use_dense = dense_cols.is_some() && (occupied_clearance.is_none() || dense_occ.is_some());
        let seeds_per_chunk: Vec<Vec<u32>> = std::thread::scope(|scope| {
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
                            if real_wall_adjacent_dense(
                                start + offset,
                                cell,
                                dc,
                                step_cells,
                                dense_occ,
                                metric_step,
                            ) {
                                local.push((start + offset) as u32);
                            }
                        }
                    } else {
                        for (offset, &cell) in cells[start..end].iter().enumerate() {
                            if real_wall_adjacent_grid(
                                start + offset,
                                cell,
                                columns,
                                step_cells,
                                occupied_clearance,
                                metric_step,
                            ) {
                                local.push((start + offset) as u32);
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
        for chunk in seeds_per_chunk {
            for idx_u32 in chunk {
                distance[idx_u32 as usize] = 0.0;
                queue.push(0.0, idx_u32);
            }
        }
    }
    if queue.is_empty() {
        return vec![0.0; cells.len()];
    }
    while let Some((cost, current_u32)) = queue.pop() {
        let current = current_u32 as usize;
        if cost > distance[current] + 1e-6 {
            continue;
        }
        for &(next_u32, edge_cost) in adjacency.neighbors(current) {
            let next = next_u32 as usize;
            let next_cost = cost + edge_cost;
            if next_cost + 1e-6 < distance[next] {
                distance[next] = next_cost;
                queue.push(next_cost, next_u32);
            }
        }
    }
    distance
}

/// Local wall-distance Dijkstra over `cells` (`graph_window`) using `ctx_columns`
/// for border-safe physical wall tests and `seed` (`prev_wall` + overlay) to skip
/// redundant physical-wall tests outside `dirty_phys` and seed only the thin outer
/// shell around `dirty_expanded`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn wall_distances_local_seeded(
    cells: &[SurfaceCell],
    adjacency: &CsrAdjacency,
    ctx_columns: &ColumnGrid<(i32, u32)>,
    step_cells: i32,
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
    ctx_metric_step: Option<(&[f32], f32)>,
    seed: &LocalWallSeed<'_>,
) -> Vec<f32> {
    let ctx_metric_step = ctx_metric_step.filter(|(_, limit)| *limit > 0.0);
    let mut distance = vec![f32::INFINITY; cells.len()];
    let mut queue = RadixMinHeap::new();
    let has_overlay = !seed.prev_overlay.is_empty();
    let lookup_prev = |cell: SurfaceCell| -> Option<f32> {
        if let Some(prev_idx) = seed.prev_columns.find_index(cell) {
            return Some(seed.prev_wall[prev_idx]);
        }
        if has_overlay {
            return seed.prev_overlay.get(&cell).copied();
        }
        None
    };

    for (index, &cell) in cells.iter().enumerate() {
        let ctx_idx = || ctx_columns.find_index(cell).unwrap_or(index);
        let in_dirty = seed.dirty_expanded.iter().any(|r| r.contains(cell));
        if in_dirty {
            let is_wall = if !seed.has_any_wall || seed.dirty_phys.contains(cell) {
                real_wall_adjacent_grid(
                    ctx_idx(),
                    cell,
                    ctx_columns,
                    step_cells,
                    occupied_clearance,
                    ctx_metric_step,
                )
            } else {
                lookup_prev(cell).map_or_else(
                    || {
                        real_wall_adjacent_grid(
                            ctx_idx(),
                            cell,
                            ctx_columns,
                            step_cells,
                            occupied_clearance,
                            ctx_metric_step,
                        )
                    },
                    |d| d == 0.0,
                )
            };
            if is_wall {
                distance[index] = 0.0;
                queue.push(0.0, index as u32);
            }
        } else if let Some(d) = lookup_prev(cell) {
            if d.is_finite() {
                distance[index] = d;
                if seed.shell_bounds.iter().any(|r| r.contains(cell)) {
                    queue.push(d, index as u32);
                }
            }
        } else if real_wall_adjacent_grid(
            ctx_idx(),
            cell,
            ctx_columns,
            step_cells,
            occupied_clearance,
            ctx_metric_step,
        ) {
            distance[index] = 0.0;
            queue.push(0.0, index as u32);
        }
    }
    if queue.is_empty() {
        if distance.iter().all(|w| !w.is_finite()) {
            return vec![0.0; cells.len()];
        }
        return distance;
    }
    while let Some((cost, current_u32)) = queue.pop() {
        let current = current_u32 as usize;
        if cost > distance[current] + 1e-6 {
            continue;
        }
        for &(next_u32, edge_cost) in adjacency.neighbors(current) {
            let next = next_u32 as usize;
            let next_cost = cost + edge_cost;
            if next_cost + 1e-6 < distance[next] {
                distance[next] = next_cost;
                queue.push(next_cost, next_u32);
            }
        }
    }
    distance
}

/// Incrementally patches cached wall distances around `dirty_regions` without
/// materializing full-map CSR adjacency. Returns `None` if the dirty area is
/// too large and callers should fall back to a full wall rebuild.
#[allow(clippy::too_many_arguments)]
pub(crate) fn patch_wall_distances(
    cells: &[SurfaceCell],
    columns: &ColumnGrid<(i32, u32)>,
    prev_columns: &ColumnGrid<(i32, u32)>,
    prev_wall: &[f32],
    prev_overlay: &FastHashMap<SurfaceCell, f32>,
    dirty_regions: &[RegionBounds],
    config: GraphConfig,
    occupied_sorted: &[SurfaceCell],
    clearance_cells: i32,
    metric_step: Option<(&[f32], f32)>,
    resolution: f64,
) -> Option<Vec<f32>> {
    let metric_step = metric_step.filter(|(zs, limit)| zs.len() == cells.len() && *limit > 0.0);
    if cells.is_empty() || dirty_regions.is_empty() || dirty_regions.len() > 8 {
        return None;
    }
    let step_cells = config.max_link_cells.max(1);
    let max_band = (config.wall_clearance_cells.max(0) + config.wall_buffer_cells.max(0))
        .max(2)
        .saturating_add(2);
    let collar_pad = max_band.saturating_add(config.horizontal_hop_cells.max(2) + 1);
    let outer_xy_pad = max_band.saturating_add(collar_pad);
    // Expand Z by worst-case slope/step reach so stairs and ramps stay connected across updates.
    let inner_z_pad = max_band.saturating_mul(step_cells);
    let outer_z_pad = outer_xy_pad.saturating_mul(step_cells);
    let inners: Vec<RegionBounds> = dirty_regions
        .iter()
        .map(|r| r.expand(max_band, inner_z_pad))
        .collect();
    let outers: Vec<RegionBounds> = dirty_regions
        .iter()
        .map(|r| r.expand(outer_xy_pad, outer_z_pad))
        .collect();
    let occ_windows: Vec<RegionBounds> = outers
        .iter()
        .map(|r| r.expand(1, clearance_cells.max(0)))
        .collect();

    let mut x_spans: Vec<(i32, i32)> = outers.iter().map(|r| (r.min_x, r.max_x)).collect();
    x_spans.sort_unstable();
    let mut merged_x: Vec<(i32, i32)> = Vec::with_capacity(x_spans.len());
    for (lo, hi) in x_spans {
        if let Some(last) = merged_x.last_mut() {
            if lo <= last.1.saturating_add(1) {
                last.1 = last.1.max(hi);
                continue;
            }
        }
        merged_x.push((lo, hi));
    }

    let mut outer_indices = Vec::new();
    let mut outer_cells = Vec::new();
    for &(min_x, max_x) in &merged_x {
        let start = cells.partition_point(|c| c.x < min_x);
        let end = cells.partition_point(|c| c.x <= max_x);
        for (offset, &cell) in cells[start..end].iter().enumerate() {
            if outers.iter().any(|r| r.contains(cell)) {
                outer_indices.push(start + offset);
                outer_cells.push(cell);
            }
        }
    }
    if outer_cells.is_empty() || outer_cells.len().saturating_mul(2) >= cells.len() {
        return None;
    }

    let has_overlay = !prev_overlay.is_empty();
    let mut wall = vec![f32::INFINITY; cells.len()];
    for (i, &cell) in cells.iter().enumerate() {
        if !inners.iter().any(|r| r.contains(cell)) {
            if let Some(prev_idx) = prev_columns.find_index(cell) {
                wall[i] = prev_wall[prev_idx];
            } else if has_overlay {
                if let Some(&w) = prev_overlay.get(&cell) {
                    wall[i] = w;
                } else {
                    return None;
                }
            } else {
                return None;
            }
        }
    }

    let local_occ_grid = (!occupied_sorted.is_empty()).then(|| {
        let mut local_occ = Vec::new();
        let mut prev_end = 0usize;
        for &(min_x, max_x) in &merged_x {
            let start = occupied_sorted
                .partition_point(|c| c.x < min_x.saturating_sub(1))
                .max(prev_end);
            let end = occupied_sorted.partition_point(|c| c.x <= max_x.saturating_add(1));
            if start < end {
                for &cell in &occupied_sorted[start..end] {
                    if occ_windows.iter().any(|r| r.contains(cell)) {
                        local_occ.push(cell);
                    }
                }
                prev_end = end;
            }
        }
        ColumnGrid::from_sorted_z(&local_occ)
    });
    let occ_arg = local_occ_grid
        .as_ref()
        .map(|grid| (grid, clearance_cells));

    let outer_columns = ColumnGrid::from_sorted_indexed(&outer_cells);
    let outer_z: Option<Vec<f32>> =
        metric_step.map(|(zs, _)| outer_indices.iter().map(|&gi| zs[gi]).collect());
    let outer_metric = outer_z
        .as_deref()
        .zip(metric_step.map(|(_, limit)| limit))
        .and_then(|(sz, lim)| MetricStep::new(sz, lim, resolution));
    let outer_adj = adjacency::build_adjacency_with_columns_metric(
        &outer_cells,
        &outer_columns,
        config,
        outer_metric,
    );

    let mut local_dist = vec![f32::INFINITY; outer_cells.len()];
    let mut queue = RadixMinHeap::new();
    for (li, &cell) in outer_cells.iter().enumerate() {
        // Test physical walls against the FULL `columns` grid so cropped outer
        // borders never produce false drop-offs.
        if real_wall_adjacent_grid(
            outer_indices[li],
            cell,
            columns,
            step_cells,
            occ_arg,
            metric_step,
        ) {
            local_dist[li] = 0.0;
            queue.push(0.0, li as u32);
        } else if !inners.iter().any(|r| r.contains(cell)) {
            let seed = wall[outer_indices[li]];
            if seed.is_finite() {
                local_dist[li] = seed;
                queue.push(seed, li as u32);
            }
        }
    }
    while let Some((cost, current_u32)) = queue.pop() {
        let current = current_u32 as usize;
        if cost > local_dist[current] + 1e-6 {
            continue;
        }
        for &(next_u32, edge_cost) in outer_adj.neighbors(current) {
            let next = next_u32 as usize;
            let next_cost = cost + edge_cost;
            if next_cost + 1e-6 < local_dist[next] {
                local_dist[next] = next_cost;
                queue.push(next_cost, next_u32);
            }
        }
    }

    for (li, &gi) in outer_indices.iter().enumerate() {
        if inners.iter().any(|r| r.contains(outer_cells[li])) {
            wall[gi] = local_dist[li];
        }
    }
    if wall.iter().all(|w| !w.is_finite()) {
        wall.fill(0.0);
    }
    Some(wall)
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

#[inline]
fn real_wall_adjacent_dense(
    cell_idx: usize,
    cell: SurfaceCell,
    columns: DenseCols<'_>,
    step_cells: i32,
    occupied_clearance: Option<(DenseZCols<'_>, i32)>,
    metric_step: Option<(&[f32], f32)>,
) -> bool {
    for (neighbor_x, neighbor_y) in neighbors(cell.x, cell.y) {
        if columns
            .get_levels(neighbor_x, neighbor_y)
            .is_some_and(|lvls| levels_step_ok(lvls, cell.z, cell_idx, step_cells, metric_step))
        {
            continue;
        }
        if let Some((occupied, clearance_cells)) = occupied_clearance {
            let band_hi = cell.z + clearance_cells.max(1);
            if occupied.has_in_band(neighbor_x, neighbor_y, cell.z, band_hi) {
                return true;
            }
        }
        let direction = (neighbor_x - cell.x, neighbor_y - cell.y);
        let mut resumes_same_layer = false;
        for distance in 2..=4 {
            let Some(levels) = columns.get_levels(
                cell.x + direction.0 * distance,
                cell.y + direction.1 * distance,
            ) else {
                continue;
            };
            if levels_step_ok(levels, cell.z, cell_idx, step_cells, metric_step) {
                resumes_same_layer = true;
                break;
            }
            if occupied_clearance.is_none() {
                return true;
            }
        }
        if !resumes_same_layer {
            return true;
        }
    }
    for (dx, dy) in [(1, 1), (1, -1), (-1, 1), (-1, -1)] {
        if let Some(diag_levels) = columns.get_levels(cell.x + dx, cell.y + dy) {
            if levels_step_ok(diag_levels, cell.z, cell_idx, step_cells, metric_step) {
                continue;
            }
            let max_bridge_dz = step_cells.saturating_mul(2);
            let corner_x = columns.get_levels(cell.x + dx, cell.y);
            let corner_y = columns.get_levels(cell.x, cell.y + dy);
            let bridged = diag_levels.iter().any(|&(dz, d_idx)| {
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
        let mut resumes_same_layer = false;
        for distance in 2..=4 {
            if columns
                .get_levels(cell.x + dx * distance, cell.y + dy * distance)
                .is_some_and(|lvls| levels_step_ok(lvls, cell.z, cell_idx, step_cells, metric_step))
            {
                resumes_same_layer = true;
                break;
            }
        }
        if !resumes_same_layer {
            return true;
        }
    }
    false
}

fn real_wall_adjacent_grid(
    cell_idx: usize,
    cell: SurfaceCell,
    columns: &ColumnGrid<(i32, u32)>,
    step_cells: i32,
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
    metric_step: Option<(&[f32], f32)>,
) -> bool {
    for (neighbor_x, neighbor_y) in neighbors(cell.x, cell.y) {
        if columns
            .get(neighbor_x, neighbor_y)
            .is_some_and(|levels| levels_step_ok(levels, cell.z, cell_idx, step_cells, metric_step))
        {
            continue;
        }
        if let Some((occupied, clearance_cells)) = occupied_clearance {
            let band_hi = cell.z + clearance_cells.max(1);
            if occupied
                .get(neighbor_x, neighbor_y)
                .is_some_and(|zs| zs.iter().any(|&oz| oz > cell.z && oz <= band_hi))
            {
                return true;
            }
        }
        let direction = (neighbor_x - cell.x, neighbor_y - cell.y);
        let mut resumes_same_layer = false;
        for distance in 2..=4 {
            let Some(levels) = columns.get(
                cell.x + direction.0 * distance,
                cell.y + direction.1 * distance,
            ) else {
                continue;
            };
            if levels_step_ok(levels, cell.z, cell_idx, step_cells, metric_step) {
                resumes_same_layer = true;
                break;
            }
            // Without occupied geometry, another surface at an incompatible height
            // (e.g. wall cap or step-up cliff) stops the floor-shadow scan.
            if occupied_clearance.is_none() {
                return true;
            }
        }
        if !resumes_same_layer {
            return true;
        }
    }
    // Also mark concave pit/cliff corners whose diagonal neighbor is a real drop-off
    // (missing floor that does not resume within 4 cells along the diagonal).
    for (dx, dy) in [(1, 1), (1, -1), (-1, 1), (-1, -1)] {
        let nx = cell.x + dx;
        let ny = cell.y + dy;
        if let Some(diag_levels) = columns.get(nx, ny) {
            if levels_step_ok(diag_levels, cell.z, cell_idx, step_cells, metric_step) {
                continue;
            }
            let max_bridge_dz = step_cells.saturating_mul(2);
            let corner_x = columns.get(cell.x + dx, cell.y);
            let corner_y = columns.get(cell.x, cell.y + dy);
            let bridged = diag_levels.iter().any(|&(dz, d_idx)| {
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
        let mut resumes_same_layer = false;
        for distance in 2..=4 {
            let Some(levels) = columns.get(cell.x + dx * distance, cell.y + dy * distance) else {
                continue;
            };
            if levels_step_ok(levels, cell.z, cell_idx, step_cells, metric_step) {
                resumes_same_layer = true;
                break;
            }
        }
        if !resumes_same_layer {
            return true;
        }
    }
    false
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

pub(crate) fn place_nodes_with_forced(
    cells: &[SurfaceCell],
    adjacency: &CsrAdjacency,
    columns: &ColumnGrid<(i32, u32)>,
    wall: &[f32],
    config: GraphConfig,
    forced_cells: &[SurfaceCell],
) -> Vec<usize> {
    let spacing = config.node_spacing_cells.max(1) as i64;
    let clearance = config.wall_clearance_cells.max(0) as f32;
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

    if spacing == 1 {
        // Distinct integer XYZ cells already have squared distance at least one.
        for index in 0..cells.len() {
            if !is_selected[index] && wall[index] + 1e-6 >= clearance {
                is_selected[index] = true;
                nodes.push(index);
            }
        }
    } else if spacing <= 4 && columns.as_dense().is_some() {
        // Direct L2-resident 1-bit suppression mask: when a node is placed, mark all
        // surface cells in nearby dense columns within squared distance `< spacing^2`
        // (excluding same-column multi-floor levels). Eliminates ~9x random CoarseBuckets
        // probes per rejected candidate (~75% of cells) with bit-exact parity.
        let min_dist_sq = spacing * spacing;
        let step = spacing as i32;
        let dense = columns.as_dense().unwrap();
        let mut offsets: Vec<(i32, i32, i32)> = Vec::new();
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
                    while max_dz > 0 && r2 + i64::from(max_dz) * i64::from(max_dz) >= min_dist_sq {
                        max_dz -= 1;
                    }
                    offsets.push((dx, dy, max_dz));
                }
            }
        }
        let mut blocked = vec![0u64; (cells.len() + 63) >> 6];
        let mark_blocked = |c: SurfaceCell, blocked: &mut [u64]| {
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
        };
        for &idx in &nodes {
            blocked[idx >> 6] |= 1u64 << (idx & 63);
            mark_blocked(cells[idx], &mut blocked);
        }

        let sorted_order = cells.windows(2).all(|w| w[0] < w[1]);
        let mut all_non_neg = sorted_order && cells.len() >= RADIX_SORT_MIN_CELLS;
        if all_non_neg {
            let mut radix_cands: Vec<(u32, u32)> = Vec::with_capacity(cells.len());
            for index in 0..cells.len() {
                if (blocked[index >> 6] & (1u64 << (index & 63))) != 0 {
                    continue;
                }
                let w = wall[index];
                if w + 1e-6 < clearance {
                    continue;
                }
                let bits = w.to_bits();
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
                    mark_blocked(cells[index], &mut blocked);
                }
            }
        }
        if !all_non_neg {
            let mut candidates: Vec<(f32, u32)> = (0..cells.len())
                .filter(|&index| {
                    (blocked[index >> 6] & (1u64 << (index & 63))) == 0
                        && wall[index] + 1e-6 >= clearance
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
                mark_blocked(cells[index], &mut blocked);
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
        // Pre-pack `(wall[i], i)` and sort directly by index tie-break (`cells` is
        // already strictly sorted in lexicographic `(x, y, z)` order) to avoid
        // indirect random lookups into `wall[]` and `cells[]` during sorting.
        let sorted_order = cells.windows(2).all(|w| w[0] < w[1]);
        let mut candidates: Vec<(f32, u32)> = (0..cells.len())
            .filter(|&index| {
                !is_selected[index]
                    && wall[index] + 1e-6 >= clearance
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

    let mut seen = vec![false; cells.len()];
    let mut stack = Vec::with_capacity(64);
    for seed in 0..cells.len() {
        if seen[seed] {
            continue;
        }
        stack.clear();
        stack.push(seed);
        seen[seed] = true;
        let mut has_selected = false;
        let mut best = seed;
        while let Some(current) = stack.pop() {
            if is_selected[current] {
                has_selected = true;
            } else if !has_selected
                && wall[current]
                    .total_cmp(&wall[best])
                    .then(cells[best].cmp(&cells[current]))
                    .is_gt()
            {
                best = current;
            }
            for &(next_u32, _) in adjacency.neighbors(current) {
                let next = next_u32 as usize;
                if !seen[next] {
                    seen[next] = true;
                    stack.push(next);
                }
            }
        }
        if !has_selected {
            nodes.push(best);
            is_selected[best] = true;
        }
    }
    nodes.sort_unstable();
    nodes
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
        let mut nodes = forced
            .iter()
            .filter_map(|cell| cells.binary_search(cell).ok())
            .collect::<Vec<_>>();
        nodes.sort_unstable();
        nodes.dedup();
        let far = |nodes: &[usize], index: usize| {
            nodes.iter().all(|&other| {
                let same_column = cells[index].x == cells[other].x
                    && cells[index].y == cells[other].y
                    && cells[index].z != cells[other].z;
                same_column || squared_distance(cells[index], cells[other]) >= spacing * spacing
            })
        };
        let mut candidates = (0..cells.len())
            .filter(|&index| {
                wall[index] + 1e-6 >= config.wall_clearance_cells.max(0) as f32
                    && far(&nodes, index)
            })
            .collect::<Vec<_>>();
        candidates.sort_by(|&a, &b| wall[b].total_cmp(&wall[a]).then(cells[a].cmp(&cells[b])));
        for index in candidates {
            if far(&nodes, index) {
                nodes.push(index);
            }
        }
        let mut seen = vec![false; cells.len()];
        for seed in 0..cells.len() {
            if seen[seed] {
                continue;
            }
            let mut component = Vec::new();
            let mut stack = vec![seed];
            seen[seed] = true;
            while let Some(current) = stack.pop() {
                component.push(current);
                for &(next_u32, _) in adjacency.neighbors(current) {
                    let next = next_u32 as usize;
                    if !seen[next] {
                        seen[next] = true;
                        stack.push(next);
                    }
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
}
