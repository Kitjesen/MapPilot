use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;

use crate::adjacency::{self, CsrAdjacency, MetricStep};
use crate::fast_grid::{
    compute_workers, compute_workers_smt, fast_map_with_capacity, parallel_map_workers, ColumnGrid,
    DenseSlot,
};
use crate::nodes;
use crate::{Edge, GraphConfig, Node, SurfaceCell, SurfaceGraph};

pub(crate) struct BuiltGraphCache {
    pub(crate) cells: Vec<SurfaceCell>,
    pub(crate) columns: Arc<ColumnGrid<(i32, u32)>>,
    pub(crate) adjacency: Option<CsrAdjacency>,
    pub(crate) allowed_adjacency: Option<CsrAdjacency>,
    pub(crate) wall: Vec<f32>,
    pub(crate) stair_exempt: Option<Vec<u8>>,
    pub(crate) surface_z: Option<Vec<f32>>,
    pub(crate) metric_step_limit_m: f32,
    pub(crate) metric_wall_clearance_cells: f32,
    pub(crate) check_flat_metric: bool,
    pub(crate) resolution: f64,
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_graph_with_cache_occupied_metric_cols(
    mut sorted: Vec<SurfaceCell>,
    mut surface_z: Option<Vec<f32>>,
    metric_step_limit_m: f32,
    metric_wall_clearance_cells: f32,
    resolution: f64,
    config: GraphConfig,
    forced_nodes: &[SurfaceCell],
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
    metric_occ: Option<nodes::MetricOccClearance<'_>>,
    mut precomputed_columns: Option<Arc<ColumnGrid<(i32, u32)>>>,
    mut precomputed_adjacency: Option<CsrAdjacency>,
) -> (SurfaceGraph, BuiltGraphCache) {
    if !sorted.windows(2).all(|w| w[0] < w[1]) {
        sorted.sort_unstable();
        sorted.dedup();
        surface_z = None;
        precomputed_columns = None;
        precomputed_adjacency = None;
    }
    if surface_z.as_ref().is_some_and(|sz| sz.len() != sorted.len()) {
        surface_z = None;
    }
    let check_flat_metric =
        surface_z.is_some() && MetricStep::check_flat_for(metric_step_limit_m, resolution);
    let make_cache = |cells, columns, adjacency, allowed_adjacency, wall, stair_exempt, surface_z| BuiltGraphCache {
        cells,
        columns,
        adjacency: Some(adjacency),
        allowed_adjacency,
        wall,
        stair_exempt: Some(stair_exempt),
        surface_z,
        metric_step_limit_m,
        metric_wall_clearance_cells,
        check_flat_metric,
        resolution,
    };
    if sorted.is_empty() {
        return (
            SurfaceGraph::default(),
            make_cache(
                Vec::new(),
                Arc::new(ColumnGrid::Empty),
                CsrAdjacency::empty(0),
                None,
                Vec::new(),
                Vec::new(),
                None,
            ),
        );
    }

    let step = config.effective_max_step();
    let columns = precomputed_columns
        .unwrap_or_else(|| Arc::new(ColumnGrid::from_sorted_indexed(&sorted)));
    let local_metric = surface_z.as_deref().filter(|_| metric_step_limit_m > 0.0).map(|sz| (sz, metric_step_limit_m));
    let local_adj_metric = surface_z.as_deref().and_then(|sz| MetricStep::new(sz, metric_step_limit_m, resolution));
    let adjacency = precomputed_adjacency.unwrap_or_else(|| {
        adjacency::build_adjacency_with_columns_metric(&sorted, &columns, config, local_adj_metric)
    });
    let wall = nodes::wall_distances_grid_with_occupied_metric(
        &sorted, &adjacency, &columns, step, occupied_clearance, metric_occ, local_metric, resolution,
    );
    let clearance = nodes::effective_wall_clearance(config, metric_wall_clearance_cells);
    let stair_exempt = nodes::compute_stair_exempt(
        &sorted, &columns, &wall, config, metric_wall_clearance_cells, surface_z.as_deref(),
        metric_step_limit_m, resolution,
    );
    let pen = PenaltyParams::new(config, clearance, surface_z.as_deref(), resolution);
    let (allowed_mask, allowed_adj) = build_allowed_penalized_adj(
        &sorted,
        &columns,
        &adjacency,
        &wall,
        &stair_exempt,
        clearance,
        pen,
        forced_nodes,
    );
    let node_cells = nodes::place_nodes_with_allowed_adj(
        &sorted,
        &allowed_adj,
        &allowed_mask,
        &wall,
        config,
        forced_nodes,
    );
    let nodes: Vec<Node> = node_cells
        .iter()
        .enumerate()
        .map(|(id, &cell)| Node { id: id as u32, cell: sorted[cell] })
        .collect();
    if nodes.len() <= 1 {
        let keep_allowed = forced_nodes.is_empty().then_some(allowed_adj);
        return (
            SurfaceGraph { nodes, edges: Vec::new(), corridor_pool: Vec::new() },
            make_cache(sorted, columns, adjacency, keep_allowed, wall, stair_exempt, surface_z),
        );
    }

    let n = sorted.len();
    let vcells = compute_voronoi_allowed(n, &allowed_adj, &allowed_mask, &node_cells);

    let sorted_boundaries =
        extract_boundaries_parallel(n, nodes.len(), &allowed_adj, &allowed_mask, &vcells);

    let fill_chain = |start: u32, out: &mut Vec<u32>| {
        out.clear();
        let mut cursor = start;
        out.push(cursor);
        while vcells[cursor as usize].pred != cursor {
            let next = vcells[cursor as usize].pred;
            if next == u32::MAX {
                break;
            }
            cursor = next;
            out.push(cursor);
        }
    };
    let mut edges = Vec::with_capacity(sorted_boundaries.len());
    let mut corridor_pool = Vec::with_capacity(sorted_boundaries.len().saturating_mul(4));
    let mut left_chain: Vec<u32> = Vec::with_capacity(16);
    let mut right_chain: Vec<u32> = Vec::with_capacity(16);
    for (key, (cost, current, next)) in sorted_boundaries {
        let a = (key >> 32) as u32;
        let b = key as u32;
        let (left, right) = if vcells[current as usize].owner == a {
            (current, next)
        } else {
            (next, current)
        };
        fill_chain(left, &mut left_chain);
        fill_chain(right, &mut right_chain);
        let offset = corridor_pool.len() as u32;
        let mut last = u32::MAX;
        for &idx in left_chain.iter().rev().chain(right_chain.iter()) {
            if idx != last {
                corridor_pool.push(sorted[idx as usize]);
                last = idx;
            }
        }
        let len = (corridor_pool.len() as u32) - offset;
        edges.push(Edge {
            a,
            b,
            cost,
            corridor_offset: offset,
            corridor_len: len,
        });
    }
    let keep_allowed = forced_nodes.is_empty().then_some(allowed_adj);
    (
        SurfaceGraph { nodes, edges, corridor_pool },
        make_cache(sorted, columns, adjacency, keep_allowed, wall, stair_exempt, surface_z),
    )
}

#[derive(Clone, Copy)]
struct HopCheckStep {
    slot_off: isize,
    dlo: i32,
    dhi: i32,
    use_corner: bool,
}

/// Precompiled flat-offset stencil table for `hop_clears_wall` across bounded `(dx, dy, dz)`
/// deltas on dense grids (zero `.round()`, zero `f32` math, zero bounds checks in hot loop).
struct HopStencilTable {
    max_xy: i32,
    max_z: i32,
    span_y: usize,
    span_z: usize,
    entries: Vec<(u32, u16)>,
    steps: Vec<HopCheckStep>,
}

impl HopStencilTable {
    fn build(width: usize, max_xy: i32, max_z: i32) -> Self {
        let w = width as isize;
        let span_xy = (2 * max_xy + 1) as usize;
        let span_z = (2 * max_z + 1) as usize;
        let mut entries = vec![(0u32, 0u16); span_xy * span_xy * span_z];
        let mut steps = Vec::with_capacity(2048);

        for dx in -max_xy..=max_xy {
            for dy in -max_xy..=max_xy {
                let hop_steps = dx.abs().max(dy.abs());
                if hop_steps == 0 || (dx.abs() + dy.abs() <= 1) {
                    continue;
                }
                for dz in -max_z..=max_z {
                    let start = steps.len() as u32;
                    let (z_lo, z_hi) = (0.min(dz), 0.max(dz));
                    let push_diag = |steps: &mut Vec<HopCheckStep>,
                                     px: i32,
                                     py: i32,
                                     pz: i32,
                                     nx: i32,
                                     ny: i32,
                                     nz: i32| {
                        let (clo, chi) = (pz.min(nz) - 1, pz.max(nz) + 1);
                        steps.push(HopCheckStep {
                            slot_off: (py as isize) * w + (nx as isize),
                            dlo: clo,
                            dhi: chi,
                            use_corner: true,
                        });
                        steps.push(HopCheckStep {
                            slot_off: (ny as isize) * w + (px as isize),
                            dlo: clo,
                            dhi: chi,
                            use_corner: true,
                        });
                    };
                    if hop_steps <= 1 {
                        if dx != 0 && dy != 0 {
                            push_diag(&mut steps, 0, 0, 0, dx, dy, dz);
                        }
                    } else {
                        let samples = hop_steps * 2;
                        let mut last = (0i32, 0i32, 0i32);
                        for k in 1..samples {
                            let t = k as f32 / samples as f32;
                            let mx = (dx as f32 * t).round() as i32;
                            let my = (dy as f32 * t).round() as i32;
                            let z_mid = (dz as f32 * t).round() as i32;
                            if (mx, my, z_mid) == last {
                                continue;
                            }
                            if mx != last.0 && my != last.1 {
                                push_diag(&mut steps, last.0, last.1, last.2, mx, my, z_mid);
                            }
                            last = (mx, my, z_mid);
                            if (mx == 0 && my == 0) || (mx == dx && my == dy) {
                                continue;
                            }
                            steps.push(HopCheckStep {
                                slot_off: (my as isize) * w + (mx as isize),
                                dlo: z_lo.max(z_mid - 1),
                                dhi: z_hi.min(z_mid + 1),
                                use_corner: false,
                            });
                        }
                        if dx != last.0 && dy != last.1 {
                            push_diag(&mut steps, last.0, last.1, last.2, dx, dy, dz);
                        }
                    }
                    let idx = (((dx + max_xy) as usize) * span_xy + ((dy + max_xy) as usize))
                        * span_z
                        + ((dz + max_z) as usize);
                    entries[idx] = (start, (steps.len() as u32 - start) as u16);
                }
            }
        }
        Self {
            max_xy,
            max_z,
            span_y: span_xy,
            span_z,
            entries,
            steps,
        }
    }

    #[inline(always)]
    fn eval_interior(
        &self,
        base: usize,
        cell_z: i32,
        dx: i32,
        dy: i32,
        dz: i32,
        slots: &[DenseSlot],
        values: &[(i32, u32)],
        allowed_mask: &[u8],
        corner_mask: &[u8],
    ) -> bool {
        let idx = (((dx + self.max_xy) as usize) * self.span_y + ((dy + self.max_xy) as usize))
            * self.span_z
            + ((dz + self.max_z) as usize);
        let (start, len) = self.entries[idx];
        let base_i = base as isize;
        for &st in &self.steps[start as usize..start as usize + len as usize] {
            let s = slots[(base_i + st.slot_off) as usize];
            if s.len == 0 {
                return false;
            }
            let mask = if st.use_corner { corner_mask } else { allowed_mask };
            let lo = cell_z + st.dlo;
            let hi = cell_z + st.dhi;
            let ok = if s.inline_z != i16::MIN {
                let z = i32::from(s.inline_z);
                z >= lo && z <= hi && mask[s.start as usize] != 0
            } else {
                let st_i = s.start as usize;
                values[st_i..st_i + s.len as usize]
                    .iter()
                    .any(|&(z, i)| z >= lo && z <= hi && mask[i as usize] != 0)
            };
            if !ok {
                return false;
            }
        }
        true
    }
}

#[inline(always)]
fn dense_col_mask_clear(
    slots: &[DenseSlot],
    values: &[(i32, u32)],
    min_x: i32,
    min_y: i32,
    width: usize,
    height: usize,
    mx: i32,
    my: i32,
    lo: i32,
    hi: i32,
    mask: &[u8],
) -> bool {
    let dx = mx.wrapping_sub(min_x) as u32 as usize;
    let dy = my.wrapping_sub(min_y) as u32 as usize;
    if dx >= width || dy >= height {
        return false;
    }
    let s = slots[dy * width + dx];
    if s.len == 0 {
        return false;
    }
    if s.inline_z != i16::MIN {
        let z = i32::from(s.inline_z);
        return z >= lo && z <= hi && mask[s.start as usize] != 0;
    }
    let st = s.start as usize;
    values[st..st + s.len as usize]
        .iter()
        .any(|&(z, idx)| z >= lo && z <= hi && mask[idx as usize] != 0)
}

#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn hop_clears_wall_dense(
    a: SurfaceCell,
    b: SurfaceCell,
    min_x: i32,
    min_y: i32,
    width: usize,
    height: usize,
    slots: &[DenseSlot],
    values: &[(i32, u32)],
    allowed_mask: &[u8],
    corner_mask: &[u8],
) -> bool {
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let steps = dx.abs().max(dy.abs());
    let diag_ok = |px: i32, py: i32, pz: i32, nx: i32, ny: i32, nz: i32| {
        let (clo, chi) = (pz.min(nz) - 1, pz.max(nz) + 1);
        dense_col_mask_clear(slots, values, min_x, min_y, width, height, nx, py, clo, chi, corner_mask)
            && dense_col_mask_clear(slots, values, min_x, min_y, width, height, px, ny, clo, chi, corner_mask)
    };
    if steps <= 1 {
        return dx == 0 || dy == 0 || diag_ok(a.x, a.y, a.z, b.x, b.y, b.z);
    }
    let (z_lo, z_hi) = (a.z.min(b.z), a.z.max(b.z));
    let dz = b.z - a.z;
    let samples = steps * 2;
    let inv_samples = 1.0_f32 / (samples as f32);
    let mut last = (a.x, a.y, a.z);
    for k in 1..samples {
        let t = (k as f32) * inv_samples;
        let mx = a.x + (dx as f32 * t).round() as i32;
        let my = a.y + (dy as f32 * t).round() as i32;
        let z_mid = a.z + (dz as f32 * t).round() as i32;
        if (mx, my, z_mid) == last {
            continue;
        }
        if mx != last.0 && my != last.1 && !diag_ok(last.0, last.1, last.2, mx, my, z_mid) {
            return false;
        }
        last = (mx, my, z_mid);
        if (mx == a.x && my == a.y) || (mx == b.x && my == b.y) {
            continue;
        }
        if !dense_col_mask_clear(
            slots,
            values,
            min_x,
            min_y,
            width,
            height,
            mx,
            my,
            z_lo.max(z_mid - 1),
            z_hi.min(z_mid + 1),
            allowed_mask,
        ) {
            return false;
        }
    }
    b.x == last.0 || b.y == last.1 || diag_ok(last.0, last.1, last.2, b.x, b.y, b.z)
}

/// Build a compact SoA CSR containing only edges `(u -> v)` that satisfy wall clearance
/// and `hop_clears_wall(u, v)`, storing pre-evaluated penalized cost `base + penalty`.
/// Built once in parallel and shared by node placement, Voronoi partitioning, and boundary extraction.
#[allow(clippy::too_many_arguments)]
fn build_allowed_penalized_adj(
    sorted: &[SurfaceCell],
    columns: &ColumnGrid<(i32, u32)>,
    adjacency: &CsrAdjacency,
    wall: &[f32],
    stair_exempt: &[u8],
    clearance: f32,
    pen: PenaltyParams<'_>,
    forced_nodes: &[SurfaceCell],
) -> (Vec<u8>, CsrAdjacency) {
    let n = sorted.len();
    let allowed_mask: Vec<u8> = (0..n)
        .map(|i| u8::from(nodes::cell_allowed(i, wall, clearance, stair_exempt)))
        .collect();
    let check_hops = clearance > 0.0;
    let corner_min = (clearance - 0.85).max(0.15).min(clearance);
    let corner_mask: Vec<u8> = if check_hops {
        (0..n)
            .map(|i| u8::from(nodes::cell_allowed(i, wall, corner_min, stair_exempt)))
            .collect()
    } else {
        Vec::new()
    };
    let wall_pen: Vec<f32> = (0..n)
        .map(|i| wall_penalty_per_unit(wall[i], pen.clearance, pen.buffer, pen.wall_weight))
        .collect();

    let mut forced_mask = Vec::new();
    if !forced_nodes.is_empty() {
        forced_mask.resize(n, 0u8);
        for cell in forced_nodes {
            if let Ok(idx) = sorted.binary_search(cell) {
                forced_mask[idx] = 1;
            }
        }
    }
    let allowed_ref = allowed_mask.as_slice();
    let corner_ref = corner_mask.as_slice();
    let wall_pen_ref = wall_pen.as_slice();
    let forced_ref = forced_mask.as_slice();
    let dense = columns.dense_parts();
    const HOP_TAB_XY: i32 = 6;
    const HOP_TAB_Z: i32 = 4;
    let hop_table: Option<HopStencilTable> = if check_hops && n >= 2_048 {
        dense.map(|(_, _, width, _, _, _)| HopStencilTable::build(width, HOP_TAB_XY, HOP_TAB_Z))
    } else {
        None
    };
    let hop_table_ref = hop_table.as_ref();

    let filter_range = |start: usize,
                        end: usize,
                        degs: &mut Vec<u32>,
                        targets: &mut Vec<u32>,
                        costs: &mut Vec<f32>| {
        for u in start..end {
            let src_ok = allowed_ref[u] != 0 || (!forced_ref.is_empty() && forced_ref[u] != 0);
            if !src_ok {
                degs.push(0);
                continue;
            }
            let cur_cell = sorted[u];
            let cur_wall = wall[u];
            let cur_pen = wall_pen_ref[u];
            let interior_base = dense.and_then(|(min_x, min_y, width, height, _, _)| {
                let lx = cur_cell.x - min_x;
                let ly = cur_cell.y - min_y;
                (lx >= HOP_TAB_XY
                    && lx + HOP_TAB_XY < width as i32
                    && ly >= HOP_TAB_XY
                    && ly + HOP_TAB_XY < height as i32)
                    .then_some((ly as usize) * width + (lx as usize))
            });
            let (adj_tgs, adj_cs) = adjacency.neighbors_slices(u);
            let mut deg = 0u32;
            for ei in 0..adj_tgs.len() {
                let v_u32 = adj_tgs[ei];
                let v = v_u32 as usize;
                if allowed_ref[v] == 0 {
                    continue;
                }
                let nb_cell = sorted[v];
                if check_hops {
                    let dx = nb_cell.x - cur_cell.x;
                    let dy = nb_cell.y - cur_cell.y;
                    let adx = dx.abs();
                    let ady = dy.abs();
                    if adx + ady > 1 {
                        let dz = nb_cell.z - cur_cell.z;
                        let ok = if let (
                            Some(base),
                            Some(tbl),
                            Some((_, _, _, _, slots, values)),
                        ) = (interior_base, hop_table_ref, dense)
                        {
                            if adx <= HOP_TAB_XY && ady <= HOP_TAB_XY && dz.abs() <= HOP_TAB_Z {
                                tbl.eval_interior(
                                    base,
                                    cur_cell.z,
                                    dx,
                                    dy,
                                    dz,
                                    slots,
                                    values,
                                    allowed_ref,
                                    corner_ref,
                                )
                            } else {
                                let (min_x, min_y, width, height, slots, values) = dense.unwrap();
                                hop_clears_wall_dense(
                                    cur_cell, nb_cell, min_x, min_y, width, height, slots, values,
                                    allowed_ref, corner_ref,
                                )
                            }
                        } else if let Some((min_x, min_y, width, height, slots, values)) = dense {
                            hop_clears_wall_dense(
                                cur_cell, nb_cell, min_x, min_y, width, height, slots, values,
                                allowed_ref, corner_ref,
                            )
                        } else {
                            hop_clears_wall(cur_cell, nb_cell, columns, wall, stair_exempt, clearance)
                        };
                        if !ok {
                            continue;
                        }
                    }
                }
                let base = adj_cs[ei];
                let wp = if cur_wall <= wall[v] { cur_pen } else { wall_pen_ref[v] };
                let cost = base + pen.eval_with_wall_pen(u, cur_cell.z, v, nb_cell.z, wp, base);
                targets.push(v_u32);
                costs.push(cost);
                deg += 1;
            }
            degs.push(deg);
        }
    };

    let workers = if n >= 32_768 {
        compute_workers_smt()
    } else if n >= 4_096 {
        compute_workers()
    } else {
        1
    };
    if workers <= 1 {
        let mut degs = Vec::with_capacity(n);
        let mut targets = Vec::with_capacity(adjacency.edge_count());
        let mut costs = Vec::with_capacity(adjacency.edge_count());
        filter_range(0, n, &mut degs, &mut targets, &mut costs);
        let mut offsets = Vec::with_capacity(n + 1);
        offsets.push(0u32);
        let mut acc = 0u32;
        for d in degs {
            acc += d;
            offsets.push(acc);
        }
        return (allowed_mask, CsrAdjacency::from_parts_soa(offsets, targets, costs));
    }

    let num_chunks = (workers * 4).min(n.div_ceil(512)).max(workers);
    let chunk_size = n.div_ceil(num_chunks);
    let next_chunk = std::sync::atomic::AtomicUsize::new(0);
    let next_ref = &next_chunk;
    let filter_ref = &filter_range;
    let mut parts: Vec<(usize, Vec<u32>, Vec<u32>, Vec<f32>)> =
        parallel_map_workers(workers, |_, _| {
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
                let len = end - start;
                let mut degs = Vec::with_capacity(len);
                let mut targets = Vec::with_capacity(len.saturating_mul(8));
                let mut costs = Vec::with_capacity(len.saturating_mul(8));
                filter_ref(start, end, &mut degs, &mut targets, &mut costs);
                local.push((cid, degs, targets, costs));
            }
            local
        })
        .into_iter()
        .flatten()
        .collect();
    parts.sort_unstable_by_key(|p| p.0);
    let total_edges: usize = parts.iter().map(|p| p.2.len()).sum();
    let mut offsets = Vec::with_capacity(n + 1);
    let mut targets = Vec::with_capacity(total_edges);
    let mut costs = Vec::with_capacity(total_edges);
    offsets.push(0u32);
    let mut acc = 0u32;
    for (_, degs, part_targets, part_costs) in parts {
        for d in degs {
            acc += d;
            offsets.push(acc);
        }
        targets.extend_from_slice(&part_targets);
        costs.extend_from_slice(&part_costs);
    }
    (allowed_mask, CsrAdjacency::from_parts_soa(offsets, targets, costs))
}

/// Single-cache-line 12-byte AoS state per cell for Voronoi Dijkstra & boundary extraction
/// (3x fewer L2/L3 cache line misses vs separate `distance`/`owner`/`predecessor` arrays).
/// Source cells encode `pred == cell_idx`.
#[repr(C)]
#[derive(Clone, Copy)]
struct VoronoiCell {
    dist: f32,
    owner: u32,
    pred: u32,
}

fn extract_boundaries_parallel(
    n: usize,
    num_nodes: usize,
    allowed_adj: &CsrAdjacency,
    allowed_mask: &[u8],
    vcells: &[VoronoiCell],
) -> Vec<(u64, (f32, u32, u32))> {
    let scan_chunk = |start: usize, end: usize, cap: usize| {
        let mut local = fast_map_with_capacity::<u64, (f32, u32, u32)>(cap);
        for current in start..end {
            if allowed_mask[current] == 0 {
                continue;
            }
            let vc = vcells[current];
            let a = vc.owner;
            if a == u32::MAX {
                continue;
            }
            let cur_dist = vc.dist;
            let (tgs, cs) = allowed_adj.neighbors_slices(current);
            for ei in 0..tgs.len() {
                let next_u32 = tgs[ei];
                let vn = vcells[next_u32 as usize];
                let b = vn.owner;
                if b == u32::MAX || a == b {
                    continue;
                }
                let key = if a < b {
                    (u64::from(a) << 32) | u64::from(b)
                } else {
                    (u64::from(b) << 32) | u64::from(a)
                };
                let cost = cur_dist + cs[ei] + vn.dist;
                if local.get(&key).is_some_and(|e| cost >= e.0) {
                    continue;
                }
                local.insert(key, (cost, current as u32, next_u32));
            }
        }
        local
    };

    let workers = if n >= 8_192 { compute_workers() } else { 1 };
    let boundaries = if workers <= 1 {
        scan_chunk(0, n, num_nodes * 4 + 16)
    } else {
        let chunk = n.div_ceil(workers);
        let scan_ref = &scan_chunk;
        let parts = parallel_map_workers(workers, |tid, _| {
            let start = tid * chunk;
            let end = (start + chunk).min(n);
            if start < end {
                scan_ref(start, end, (num_nodes * 4 / workers).max(64))
            } else {
                fast_map_with_capacity(0)
            }
        });
        let mut merged = fast_map_with_capacity::<u64, (f32, u32, u32)>(num_nodes * 4 + 16);
        // Merge chunks in ascending `current` order so exact cost ties keep the earliest cell.
        for part in parts {
            for (key, cand) in part {
                match merged.get_mut(&key) {
                    Some(existing) => {
                        if cand.0 < existing.0 {
                            *existing = cand;
                        }
                    }
                    None => {
                        merged.insert(key, cand);
                    }
                }
            }
        }
        merged
    };
    let mut sorted_boundaries: Vec<(u64, (f32, u32, u32))> = boundaries.into_iter().collect();
    sorted_boundaries.sort_unstable_by_key(|&(key, _)| key);
    sorted_boundaries
}

/// Exact parallel Δ=0.5 bucketed Voronoi Dijkstra.
///
/// Packs `(dist_bits << 32) | owner` into one `AtomicU64`: `fetch_min` atomically enforces
/// exact lexicographic `(dist, owner)` tie-breaking across all workers. Since every edge in
/// `allowed_adj` has `cost >= 1.0`, every cell in bucket `b` (`0.5*b <= d < 0.5*(b+1)`) is
/// already finalized when `b` opens and expanded at most once, guaranteeing `owner[pred[c]] == owner[c]`.
fn compute_voronoi_allowed(
    n: usize,
    allowed_adj: &CsrAdjacency,
    allowed_mask: &[u8],
    node_cells: &[usize],
) -> Vec<VoronoiCell> {
    let unreached_key = (u64::from(f32::INFINITY.to_bits()) << 32) | u64::from(u32::MAX);
    let dist_owner: Vec<AtomicU64> = (0..n).map(|_| AtomicU64::new(unreached_key)).collect();
    let mut pred = vec![u32::MAX; n];
    let mut in_bucket = vec![u32::MAX; n];
    let mut buckets: Vec<Vec<u32>> = Vec::with_capacity(32);
    buckets.push(Vec::with_capacity(node_cells.len()));

    for (node_id, &cell) in node_cells.iter().enumerate() {
        if allowed_mask[cell] == 0 {
            continue;
        }
        let key = u64::from(node_id as u32);
        dist_owner[cell].store(key, Ordering::Relaxed);
        pred[cell] = cell as u32;
        in_bucket[cell] = 0;
        buckets[0].push(cell as u32);
    }

    let workers = if n >= 8_192 { compute_workers() } else { 1 };
    let do_ref = dist_owner.as_slice();
    let mut remaining = buckets[0].len();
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
                let k = do_ref[u].load(Ordering::Relaxed);
                let cost = f32::from_bits((k >> 32) as u32);
                if ((cost * 2.0) as u32) != b_u32 {
                    continue;
                }
                let cur_owner = k as u32;
                let (tgs, cs) = allowed_adj.neighbors_slices(u);
                for ei in 0..tgs.len() {
                    let v_u32 = tgs[ei];
                    let v = v_u32 as usize;
                    let next_cost = cost + cs[ei];
                    let new_key = (u64::from(next_cost.to_bits()) << 32) | u64::from(cur_owner);
                    let old_key = do_ref[v].load(Ordering::Relaxed);
                    if new_key >= old_key {
                        continue;
                    }
                    do_ref[v].store(new_key, Ordering::Relaxed);
                    pred[v] = u_u32;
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
            let updates: Vec<Vec<(u32, u64, u32)>> = parallel_map_workers(active_w, |tid, _| {
                let start = tid * chunk;
                let end = (start + chunk).min(cur_ref.len());
                if start >= end {
                    return Vec::new();
                }
                let mut local = Vec::with_capacity((end - start).saturating_mul(2));
                for &u_u32 in &cur_ref[start..end] {
                    let u = u_u32 as usize;
                    let k = do_ref[u].load(Ordering::Relaxed);
                    let cost = f32::from_bits((k >> 32) as u32);
                    if ((cost * 2.0) as u32) != b_u32 {
                        continue;
                    }
                    let cur_owner = k as u32;
                    let (tgs, cs) = allowed_adj.neighbors_slices(u);
                    for ei in 0..tgs.len() {
                        let v_u32 = tgs[ei];
                        let v = v_u32 as usize;
                        let next_cost = cost + cs[ei];
                        let new_key =
                            (u64::from(next_cost.to_bits()) << 32) | u64::from(cur_owner);
                        if new_key >= do_ref[v].load(Ordering::Relaxed) {
                            continue;
                        }
                        let prev = do_ref[v].fetch_min(new_key, Ordering::Relaxed);
                        if new_key < prev {
                            local.push((v_u32, new_key, u_u32));
                        }
                    }
                }
                local
            });
            for part in updates {
                for (v_u32, key, u_u32) in part {
                    let v = v_u32 as usize;
                    if do_ref[v].load(Ordering::Relaxed) != key {
                        continue;
                    }
                    pred[v] = u_u32;
                    let nb = ((f32::from_bits((key >> 32) as u32) * 2.0) as usize).min(1_000_000);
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
        }
        b += 1;
    }

    dist_owner
        .into_iter()
        .zip(pred)
        .map(|(a, p)| {
            let k = a.into_inner();
            VoronoiCell {
                dist: f32::from_bits((k >> 32) as u32),
                owner: k as u32,
                pred: p,
            }
        })
        .collect()
}

#[cfg(test)]
#[allow(clippy::too_many_arguments)]
fn compute_voronoi(
    sorted: &[SurfaceCell],
    columns: &ColumnGrid<(i32, u32)>,
    adjacency: &CsrAdjacency,
    wall: &[f32],
    stair_exempt: &[u8],
    node_cells: &[usize],
    clearance: f32,
    pen: PenaltyParams<'_>,
) -> (Vec<u32>, Vec<f32>, Vec<u32>, Vec<bool>) {
    let (allowed_mask, allowed_adj) = build_allowed_penalized_adj(
        sorted,
        columns,
        adjacency,
        wall,
        stair_exempt,
        clearance,
        pen,
        &[],
    );
    let vcells = compute_voronoi_allowed(sorted.len(), &allowed_adj, &allowed_mask, node_cells);
    let owner = vcells.iter().map(|v| v.owner).collect();
    let dist = vcells.iter().map(|v| v.dist).collect();
    let is_source = vcells
        .iter()
        .enumerate()
        .map(|(i, v)| v.owner != u32::MAX && v.pred == i as u32)
        .collect();
    let pred = vcells
        .iter()
        .enumerate()
        .map(|(i, v)| if v.pred == i as u32 { u32::MAX } else { v.pred })
        .collect();
    (owner, dist, pred, is_source)
}

// Prevent multi-cell adjacency hops (e.g. node_spacing_cells >= 2) from stepping
// over intermediate wall-adjacent cells inside a thin-wall crack.
#[inline]
pub(crate) fn hop_clears_wall(
    a: SurfaceCell,
    b: SurfaceCell,
    columns: &ColumnGrid<(i32, u32)>,
    wall: &[f32],
    stair_exempt: &[u8],
    clearance: f32,
) -> bool {
    if clearance <= 0.0 {
        return true;
    }
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let steps = dx.abs().max(dy.abs());
    let (z_lo, z_hi) = (a.z.min(b.z), a.z.max(b.z));
    // Diagonal corner guard: orthogonal corner cells lie up to 1/sqrt(2) (~0.71) cells
    // closer to a 45-degree wall than the diagonal chord, so allow
    // `(clearance - 0.85).max(0.15).min(clearance)` to pass 45-degree corridors
    // (`DIAG_CORNER_SEED ≈ 0.2071`) while still blocking `wall == 0.0` corners.
    let corner_min = (clearance - 0.85).max(0.15).min(clearance);
    let col_clear = |mx: i32, my: i32, lo: i32, hi: i32, min_w: f32| {
        columns.any_entry(mx, my, |z, idx| {
            z >= lo && z <= hi && nodes::cell_allowed(idx as usize, wall, min_w, stair_exempt)
        })
    };
    let diag_corners_ok = |px: i32, py: i32, pz: i32, nx: i32, ny: i32, nz: i32| {
        let (clo, chi) = (pz.min(nz) - 1, pz.max(nz) + 1);
        col_clear(nx, py, clo, chi, corner_min) && col_clear(px, ny, clo, chi, corner_min)
    };
    if steps <= 1 {
        return dx == 0 || dy == 0 || diag_corners_ok(a.x, a.y, a.z, b.x, b.y, b.z);
    }
    let dz = b.z - a.z;
    let samples = steps * 2;
    let mut last = (a.x, a.y, a.z);
    for k in 1..samples {
        let t = k as f32 / samples as f32;
        let mx = a.x + (dx as f32 * t).round() as i32;
        let my = a.y + (dy as f32 * t).round() as i32;
        let z_mid = a.z + (dz as f32 * t).round() as i32;
        if (mx, my, z_mid) == last {
            continue;
        }
        if mx != last.0 && my != last.1 && !diag_corners_ok(last.0, last.1, last.2, mx, my, z_mid) {
            return false;
        }
        last = (mx, my, z_mid);
        if (mx == a.x && my == a.y) || (mx == b.x && my == b.y) {
            continue;
        }
        if !col_clear(mx, my, z_lo.max(z_mid - 1), z_hi.min(z_mid + 1), clearance) {
            return false;
        }
    }
    b.x == last.0 || b.y == last.1 || diag_corners_ok(last.0, last.1, last.2, b.x, b.y, b.z)
}

/// Minimum vertical delta (meters) treated as a real step rather than LiDAR floor jitter.
pub(crate) const METRIC_STEP_NOISE_FLOOR_M: f32 = 0.05;

/// Additive per-unit-length quadratic wall penalty shared by graph edge costs and chord smoothing.
#[inline(always)]
pub(crate) fn wall_penalty_per_unit(
    wall: f32,
    clearance: f32,
    buffer: f32,
    wall_weight: f32,
) -> f32 {
    // Arc-length normalized convex quadratic wall buffer & strong stair centering
    // (`>= 2.0 * u^2`), eliminating diagonal arbitrage and railing hugging.
    let eff_weight = if wall_weight > 0.0 {
        wall_weight.max(2.0)
    } else {
        0.0
    };
    if clearance > 0.0 && wall < clearance {
        let u = (clearance - wall) / clearance.max(1.0);
        eff_weight + 3.0 * u * u
    } else if buffer > 0.0 && wall < clearance + buffer && eff_weight > 0.0 {
        let d = (1.0 - (wall - clearance).max(0.0) / buffer).clamp(0.0, 1.0);
        eff_weight * d * d
    } else {
        0.0
    }
}

#[derive(Clone, Copy)]
pub(crate) struct PenaltyParams<'a> {
    step_weight: f32,
    clearance: f32,
    buffer: f32,
    wall_weight: f32,
    surface_z: Option<&'a [f32]>,
    inv_res: f32,
}

impl<'a> PenaltyParams<'a> {
    #[inline(always)]
    pub(crate) fn new(
        config: GraphConfig,
        clearance: f32,
        surface_z: Option<&'a [f32]>,
        resolution: f64,
    ) -> Self {
        let clearance = clearance.max(0.0);
        let buffer = config.wall_buffer_cells.max(0) as f32;
        let inv_res = if resolution.is_finite() && resolution > 1e-6 {
            (1.0 / resolution) as f32
        } else {
            5.0
        };
        Self {
            step_weight: config.step_penalty_weight.max(0.0),
            clearance,
            buffer,
            wall_weight: config.wall_buffer_weight.max(0.0),
            surface_z,
            inv_res,
        }
    }

    #[inline(always)]
    pub(crate) fn eval_with_wall_pen(
        self,
        idx_a: usize,
        za: i32,
        idx_b: usize,
        zb: i32,
        wall_pen: f32,
        base: f32,
    ) -> f32 {
        let step = if self.step_weight > 0.0 {
            if let Some(zs) = self.surface_z {
                let dz_m = (zs[idx_b] - zs[idx_a]).abs();
                if dz_m >= METRIC_STEP_NOISE_FLOOR_M {
                    dz_m * self.inv_res * self.step_weight
                } else {
                    0.0
                }
            } else if za != zb {
                (za - zb).unsigned_abs() as f32 * self.step_weight
            } else {
                0.0
            }
        } else {
            0.0
        };
        step + wall_pen * base
    }

    #[inline(always)]
    pub(crate) fn eval(
        self,
        idx_a: usize,
        za: i32,
        idx_b: usize,
        zb: i32,
        wall: f32,
        base: f32,
    ) -> f32 {
        let wp = wall_penalty_per_unit(wall, self.clearance, self.buffer, self.wall_weight);
        self.eval_with_wall_pen(idx_a, za, idx_b, zb, wp, base)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    pub(crate) fn build_graph(cells: &[SurfaceCell], config: GraphConfig) -> SurfaceGraph {
        build_graph_with_cache(cells, config, &[]).0
    }

    pub(crate) fn build_graph_with_cache(
        cells: &[SurfaceCell],
        config: GraphConfig,
        forced_nodes: &[SurfaceCell],
    ) -> (SurfaceGraph, BuiltGraphCache) {
        build_graph_with_cache_occupied_metric_cols(
            cells.to_vec(), None, 0.0, 0.0, 0.20, config, forced_nodes, None, None, None, None,
        )
    }

    #[test]
    fn boundary_cost_keeps_step_and_wall_penalties() {
        let cells = [SurfaceCell::new(0, 0, 0), SurfaceCell::new(1, 0, 1)];
        for (step_weight, wall_weight) in [(0.0, 0.0), (5.0, 0.0), (0.0, 3.0), (5.0, 3.0)] {
            let config = GraphConfig {
                node_spacing_cells: 1,
                max_link_cells: 1,
                wall_buffer_cells: 1,
                wall_buffer_weight: wall_weight,
                step_penalty_weight: step_weight,
                ..GraphConfig::default()
            };
            let graph = build_graph(&cells, config);
            let expected = SurfaceGraph {
                nodes: vec![
                    Node {
                        id: 0,
                        cell: cells[0],
                    },
                    Node {
                        id: 1,
                        cell: cells[1],
                    },
                ],
                edges: vec![Edge {
                    a: 0,
                    b: 1,
                    cost: 2.0_f32.sqrt() + (step_weight + wall_weight * 2.0_f32.sqrt()),
                    corridor_offset: 0,
                    corridor_len: 2,
                }],
                corridor_pool: cells.to_vec(),
            };
            assert_eq!(graph, expected, "step={step_weight}, wall={wall_weight}");
        }
    }

    #[test]
    fn voronoi_corridors_respect_hard_wall_clearance_with_zero_buffer_weight() {
        // Two 7x9 rooms separated by a wall at x=7 with only a 2-cell crack (y=4..=5),
        // vs a 3-cell doorway (y=4..=6). With wall_clearance_cells=1 and
        // wall_buffer_weight=0.0, corridors must never cross the 2-cell crack and
        // must route through the center cell (7, 5) of the 3-cell doorway.
        let build_rooms = |opening_ys: std::ops::RangeInclusive<i32>| {
            let mut cells = Vec::new();
            for x in 0..=14 {
                for y in 0..=8 {
                    if x != 7 || opening_ys.contains(&y) {
                        cells.push(SurfaceCell::new(x, y, 0));
                    }
                }
            }
            cells
        };
        for spacing in [1, 2] {
            let config = GraphConfig {
                node_spacing_cells: spacing,
                max_link_cells: 1,
                wall_clearance_cells: 1,
                wall_buffer_cells: 0,
                wall_buffer_weight: 0.0,
                ..GraphConfig::default()
            };

            let crack_cells = build_rooms(4..=5);
            let (crack_graph, crack_cache) = build_graph_with_cache(&crack_cells, config, &[]);
            for edge in &crack_graph.edges {
                let a = crack_graph.nodes[edge.a as usize].cell;
                let b = crack_graph.nodes[edge.b as usize].cell;
                assert!(
                    (a.x < 7 && b.x < 7) || (a.x > 7 && b.x > 7),
                    "spacing={spacing}: edge bridged 2-cell crack: {a:?} -> {b:?}"
                );
                for &c in crack_graph.edge_corridor(edge) {
                    let idx = crack_cache.columns.find_index(c).unwrap();
                    assert!(
                        crack_cache.wall[idx] + 1e-6 >= 1.0,
                        "spacing={spacing}: corridor cell {c:?} violated clearance (wall={})",
                        crack_cache.wall[idx]
                    );
                }
            }

            let door_cells = build_rooms(4..=6);
            let (door_graph, door_cache) = build_graph_with_cache(&door_cells, config, &[]);
            let mut adj = vec![Vec::<usize>::new(); door_graph.nodes.len()];
            for edge in &door_graph.edges {
                adj[edge.a as usize].push(edge.b as usize);
                adj[edge.b as usize].push(edge.a as usize);
            }
            let left_seed = door_graph
                .nodes
                .iter()
                .position(|n| n.cell.x < 7)
                .expect("left room node");
            let mut seen = vec![false; door_graph.nodes.len()];
            let mut stack = vec![left_seed];
            seen[left_seed] = true;
            let mut reached_right = false;
            while let Some(u) = stack.pop() {
                if door_graph.nodes[u].cell.x > 7 {
                    reached_right = true;
                    break;
                }
                for &v in &adj[u] {
                    if !seen[v] {
                        seen[v] = true;
                        stack.push(v);
                    }
                }
            }
            assert!(
                reached_right,
                "spacing={spacing}: 3-cell doorway should connect rooms"
            );
            for edge in &door_graph.edges {
                for &c in door_graph.edge_corridor(edge) {
                    let idx = door_cache.columns.find_index(c).unwrap();
                    assert!(
                        door_cache.wall[idx] + 1e-6 >= 1.0,
                        "spacing={spacing}: doorway corridor cell {c:?} violated clearance"
                    );
                }
            }
        }
    }

    // Dijkstra Voronoi must preserve `owner[predecessor[c]] == owner[c]` for every non-source
    // cell and exact node-to-node corridor endpoints across all extracted edges.
    #[test]
    fn voronoi_tree_invariant() {
        let mut cells = Vec::with_capacity(260 * 260 + 40);
        for x in 0..260 {
            for y in 0..260 {
                let z = if (x / 12 + y / 12) % 2 == 0 { 0 } else { 1 };
                cells.push(SurfaceCell::new(x, y, z));
            }
        }
        for x in 260..295 {
            cells.push(SurfaceCell::new(x, 130, 0));
        }
        let config = GraphConfig {
            node_spacing_cells: 4,
            max_link_cells: 1,
            wall_clearance_cells: 0,
            wall_buffer_cells: 2,
            wall_buffer_weight: 0.5,
            step_penalty_weight: 0.75,
            ..GraphConfig::default()
        };
        let (graph, cache) = build_graph_with_cache(&cells, config, &[]);
        assert!(graph.nodes.len() >= 1024);
        assert!(!graph.edges.is_empty());

        for edge in &graph.edges {
            let corr = graph.edge_corridor(edge);
            let a_cell = graph.nodes[edge.a as usize].cell;
            let b_cell = graph.nodes[edge.b as usize].cell;
            assert_eq!(
                corr.first(),
                Some(&a_cell),
                "edge {}->{} corridor start mismatch",
                edge.a,
                edge.b
            );
            assert_eq!(
                corr.last(),
                Some(&b_cell),
                "edge {}->{} corridor end mismatch",
                edge.a,
                edge.b
            );
        }

        let adj = cache.adjacency.as_ref().unwrap();
        let node_cells: Vec<usize> = graph
            .nodes
            .iter()
            .filter(|n| n.cell.x < 258)
            .map(|n| cache.columns.find_index(n.cell).unwrap())
            .collect();
        let pen = PenaltyParams::new(config, 0.0, None, 0.20);
        let (owner, distance, predecessor, is_source) = compute_voronoi(
            &cache.cells,
            &cache.columns,
            adj,
            &cache.wall,
            cache.stair_exempt.as_deref().unwrap_or(&[]),
            &node_cells,
            0.0,
            pen,
        );
        let mut checked = 0usize;
        for c in 0..cache.cells.len() {
            if owner[c] == u32::MAX || is_source[c] {
                continue;
            }
            let p = predecessor[c] as usize;
            assert!(p < cache.cells.len(), "invalid predecessor for cell {c}");
            assert_eq!(
                owner[p], owner[c],
                "Voronoi tree invariant broken at cell {c} (pred={p}, owner[p]={}, owner[c]={})",
                owner[p], owner[c]
            );
            assert!(
                distance[p] < distance[c],
                "Voronoi distance must decrease along predecessor chain ({} >= {})",
                distance[p],
                distance[c]
            );
            checked += 1;
        }
        assert!(checked > 60_000);
    }

    // 45-degree corridors on 0.20 m maps (`DIAG_CORNER_SEED ≈ 0.2071`, `clearance = 0.30`)
    // and 2 mm Z-boundary corners (`z_lo - 1`) must pass while `wall == 0.0` remains blocked.
    #[test]
    fn hop_clears_diag_corridor_020m() {
        const DIAG_CORNER_SEED: f32 = std::f32::consts::FRAC_1_SQRT_2 - 0.5;
        let clearance = 0.30_f32;
        let a = SurfaceCell::new(0, 0, 0);
        let b = SurfaceCell::new(1, 1, 0);

        let flat_cells = [a, SurfaceCell::new(0, 1, 0), SurfaceCell::new(1, 0, 0), b];
        let flat_cols = ColumnGrid::from_sorted_indexed(&flat_cells);
        let diag_wall = [0.35_f32, DIAG_CORNER_SEED, DIAG_CORNER_SEED, 0.35];
        assert!(
            hop_clears_wall(a, b, &flat_cols, &diag_wall, &[], clearance),
            "45-deg corridor corner (DIAG_CORNER_SEED) must pass at clearance=0.30"
        );

        let z_cells = [a, SurfaceCell::new(0, 1, -1), SurfaceCell::new(1, 0, 0), b];
        let z_cols = ColumnGrid::from_sorted_indexed(&z_cells);
        assert!(
            hop_clears_wall(a, b, &z_cols, &diag_wall, &[], clearance),
            "2 mm Z-boundary corner (z_lo - 1) must pass diagonal corner guard"
        );

        let blocked_wall = [0.35_f32, DIAG_CORNER_SEED, 0.0, 0.35];
        assert!(
            !hop_clears_wall(a, b, &flat_cols, &blocked_wall, &[], clearance),
            "wall == 0.0 corner must remain blocked"
        );
    }
}

#[cfg(test)]
pub(crate) use tests::{build_graph, build_graph_with_cache};
