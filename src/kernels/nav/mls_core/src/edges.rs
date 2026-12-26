use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::sync::Arc;

use crate::adjacency::{self, AdjacencySpec, CsrAdjacency, MetricStep};
use crate::fast_grid::{fast_map_with_capacity, ColumnGrid, FastHashMap, OrderedF32};
use crate::nodes;
use crate::{Edge, GraphConfig, Node, RegionBounds, SurfaceCell, SurfaceGraph};

pub(crate) struct BuiltGraphCache {
    pub(crate) cells: Vec<SurfaceCell>,
    pub(crate) columns: Arc<ColumnGrid<(i32, u32)>>,
    pub(crate) adjacency: Option<CsrAdjacency>,
    pub(crate) wall: Vec<f32>,
    pub(crate) stair_exempt: Option<Vec<u8>>,
    pub(crate) surface_z: Option<Vec<f32>>,
    pub(crate) metric_step_limit_m: f32,
    pub(crate) check_flat_metric: bool,
    pub(crate) resolution: f64,
}

pub(crate) fn build_graph(cells: &[SurfaceCell], config: GraphConfig) -> SurfaceGraph {
    build_graph_with_cache(cells, config, &[]).0
}

pub(crate) struct LocalWallSeed<'a> {
    pub(crate) prev_columns: &'a ColumnGrid<(i32, u32)>,
    pub(crate) prev_wall: &'a [f32],
    pub(crate) prev_overlay: &'a FastHashMap<SurfaceCell, f32>,
    pub(crate) has_any_wall: bool,
    pub(crate) dirty_phys: RegionBounds,
    pub(crate) dirty_expanded: Vec<RegionBounds>,
    pub(crate) shell_bounds: Vec<RegionBounds>,
}

#[allow(dead_code)]
#[allow(clippy::too_many_arguments)]
pub(crate) fn build_graph_with_wall_context(
    cells: &[SurfaceCell],
    config: GraphConfig,
    forced_nodes: &[SurfaceCell],
    wall_context_cells: Option<&[SurfaceCell]>,
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
    adj_spec: Option<&AdjacencySpec>,
    wall_seed: Option<&LocalWallSeed<'_>>,
    surface_z: Option<&[f32]>,
    wall_context_z: Option<&[f32]>,
    metric_step_limit_m: f32,
    resolution: f64,
) -> (SurfaceGraph, Vec<f32>) {
    let (graph, cache) = build_graph_core(
        cells.to_vec(),
        surface_z.map(|z| z.to_vec()),
        wall_context_z,
        metric_step_limit_m,
        resolution,
        config,
        forced_nodes,
        wall_context_cells,
        occupied_clearance,
        None,
        adj_spec,
        wall_seed,
        None,
        None,
    );
    (graph, cache.wall)
}

pub(crate) fn build_graph_with_cache(
    cells: &[SurfaceCell],
    config: GraphConfig,
    forced_nodes: &[SurfaceCell],
) -> (SurfaceGraph, BuiltGraphCache) {
    build_graph_with_cache_occupied(cells.to_vec(), config, forced_nodes, None)
}

pub(crate) fn build_graph_with_cache_occupied(
    cells: Vec<SurfaceCell>,
    config: GraphConfig,
    forced_nodes: &[SurfaceCell],
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
) -> (SurfaceGraph, BuiltGraphCache) {
    build_graph_with_cache_occupied_metric(
        cells,
        None,
        0.0,
        0.20,
        config,
        forced_nodes,
        occupied_clearance,
    )
}

pub(crate) fn build_graph_with_cache_occupied_metric(
    cells: Vec<SurfaceCell>,
    surface_z: Option<Vec<f32>>,
    metric_step_limit_m: f32,
    resolution: f64,
    config: GraphConfig,
    forced_nodes: &[SurfaceCell],
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
) -> (SurfaceGraph, BuiltGraphCache) {
    build_graph_with_cache_occupied_metric_cols(
        cells,
        surface_z,
        metric_step_limit_m,
        resolution,
        config,
        forced_nodes,
        occupied_clearance,
        None,
        None,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_graph_with_cache_occupied_metric_cols(
    cells: Vec<SurfaceCell>,
    surface_z: Option<Vec<f32>>,
    metric_step_limit_m: f32,
    resolution: f64,
    config: GraphConfig,
    forced_nodes: &[SurfaceCell],
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
    metric_occ: Option<nodes::MetricOccClearance<'_>>,
    precomputed_columns: Option<Arc<ColumnGrid<(i32, u32)>>>,
    precomputed_adjacency: Option<CsrAdjacency>,
) -> (SurfaceGraph, BuiltGraphCache) {
    build_graph_core(
        cells,
        surface_z,
        None,
        metric_step_limit_m,
        resolution,
        config,
        forced_nodes,
        None,
        occupied_clearance,
        metric_occ,
        None,
        None,
        precomputed_columns,
        precomputed_adjacency,
    )
}

#[allow(clippy::too_many_arguments)]
fn build_graph_core(
    mut sorted: Vec<SurfaceCell>,
    mut surface_z: Option<Vec<f32>>,
    wall_context_z: Option<&[f32]>,
    metric_step_limit_m: f32,
    resolution: f64,
    config: GraphConfig,
    forced_nodes: &[SurfaceCell],
    wall_context_cells: Option<&[SurfaceCell]>,
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
    metric_occ: Option<nodes::MetricOccClearance<'_>>,
    adj_spec: Option<&AdjacencySpec>,
    wall_seed: Option<&LocalWallSeed<'_>>,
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
    let check_flat_metric = surface_z.is_some()
        && metric_step_limit_m > 0.0
        && resolution.is_finite()
        && resolution > f64::from(metric_step_limit_m) - 1e-6;
    if sorted.is_empty() {
        return (
            SurfaceGraph::default(),
            BuiltGraphCache {
                cells: Vec::new(),
                columns: Arc::new(ColumnGrid::Empty),
                adjacency: Some(CsrAdjacency::empty(0)),
                wall: Vec::new(),
                stair_exempt: Some(Vec::new()),
                surface_z: None,
                metric_step_limit_m,
                check_flat_metric,
                resolution,
            },
        );
    }

    let step = if config.max_step_cells > 0 {
        config.max_link_cells.max(1).min(config.max_step_cells)
    } else {
        config.max_link_cells.max(1)
    };
    let columns = precomputed_columns
        .unwrap_or_else(|| Arc::new(ColumnGrid::from_sorted_indexed(&sorted)));
    let local_metric = surface_z
        .as_deref()
        .filter(|_| metric_step_limit_m > 0.0)
        .map(|sz| (sz, metric_step_limit_m));
    let local_adj_metric = surface_z
        .as_deref()
        .and_then(|sz| MetricStep::new(sz, metric_step_limit_m, resolution));
    let build_adj = |c: &[SurfaceCell], cols: &ColumnGrid<(i32, u32)>, m: Option<MetricStep<'_>>| {
        match adj_spec {
            Some(spec) => adjacency::build_adjacency_with_spec_metric(c, cols, spec, m),
            None => adjacency::build_adjacency_with_columns_metric(c, cols, config, m),
        }
    };
    // When repairing a local window, compute adjacency + wall distances ONCE on
    // the clearance-padded context, then project the induced subgraph onto `sorted`
    // (valid because `graph_window` is a convex AABB, so every intermediate stencil
    // cell between two `sorted` cells lies inside `sorted`).
    let (adjacency, wall) = if let Some(ctx_cells) = wall_context_cells {
        let ctx_owned;
        let ctx_was_sorted = ctx_cells.windows(2).all(|w| w[0] < w[1]);
        let ctx_sorted: &[SurfaceCell] = if ctx_was_sorted {
            ctx_cells
        } else {
            ctx_owned = {
                let mut v = ctx_cells.to_vec();
                v.sort_unstable();
                v.dedup();
                v
            };
            &ctx_owned
        };
        let ctx_metric = if ctx_was_sorted && metric_step_limit_m > 0.0 {
            wall_context_z
                .filter(|sz| sz.len() == ctx_sorted.len())
                .map(|sz| (sz, metric_step_limit_m))
        } else {
            None
        };
        let ctx_adj_metric = ctx_metric
            .and_then(|(sz, lim)| MetricStep::new(sz, lim, resolution));
        let ctx_columns = ColumnGrid::from_sorted_indexed(ctx_sorted);
        if let Some(seed) = wall_seed {
            let local_adj = build_adj(&sorted, &columns, local_adj_metric);
            let local_wall = nodes::wall_distances_local_seeded(
                &sorted,
                &local_adj,
                &ctx_columns,
                step,
                occupied_clearance,
                ctx_metric,
                seed,
                resolution,
            );
            (local_adj, local_wall)
        } else {
            let ctx_adj = build_adj(ctx_sorted, &ctx_columns, ctx_adj_metric);
            let ctx_wall = nodes::wall_distances_grid_with_occupied_metric(
                ctx_sorted,
                &ctx_adj,
                &ctx_columns,
                step,
                occupied_clearance,
                None,
                ctx_metric,
                resolution,
            );
            let mut ctx_to_local = vec![u32::MAX; ctx_sorted.len()];
            let mut local_to_ctx = Vec::with_capacity(sorted.len());
            let mut wall = Vec::with_capacity(sorted.len());
            for (li, &c) in sorted.iter().enumerate() {
                if let Some(ci) = ctx_columns.find_index(c) {
                    ctx_to_local[ci] = li as u32;
                    local_to_ctx.push(ci as u32);
                    wall.push(ctx_wall[ci]);
                } else {
                    local_to_ctx.push(u32::MAX);
                    wall.push(0.0);
                }
            }
            let mut offsets = Vec::with_capacity(sorted.len() + 1);
            let mut edges_out = Vec::with_capacity(sorted.len().saturating_mul(16));
            offsets.push(0u32);
            for &ci_u32 in &local_to_ctx {
                if ci_u32 != u32::MAX {
                    for &(nb_ctx, cost) in ctx_adj.neighbors(ci_u32 as usize) {
                        let nb_local = ctx_to_local[nb_ctx as usize];
                        if nb_local != u32::MAX {
                            edges_out.push((nb_local, cost));
                        }
                    }
                }
                offsets.push(edges_out.len() as u32);
            }
            (CsrAdjacency::from_parts(offsets, edges_out), wall)
        }
    } else if let Some(seed) = wall_seed {
        let local_adj = build_adj(&sorted, &columns, local_adj_metric);
        let local_wall = nodes::wall_distances_local_seeded(
            &sorted,
            &local_adj,
            &columns,
            step,
            occupied_clearance,
            local_metric,
            seed,
            resolution,
        );
        (local_adj, local_wall)
    } else {
        let adjacency = precomputed_adjacency
            .unwrap_or_else(|| build_adj(&sorted, &columns, local_adj_metric));
        let wall = nodes::wall_distances_grid_with_occupied_metric(
            &sorted,
            &adjacency,
            &columns,
            step,
            occupied_clearance,
            metric_occ,
            local_metric,
            resolution,
        );
        (adjacency, wall)
    };
    let clearance = config.wall_clearance_cells.max(0) as f32;
    let stair_exempt = nodes::compute_stair_exempt(
        &sorted,
        &columns,
        &wall,
        config,
        surface_z.as_deref(),
        metric_step_limit_m,
        resolution,
    );
    let node_cells = nodes::place_nodes_with_forced_exempt(
        &sorted,
        &adjacency,
        &columns,
        &wall,
        &stair_exempt,
        config,
        forced_nodes,
    );
    let nodes: Vec<Node> = node_cells
        .iter()
        .enumerate()
        .map(|(id, &cell)| Node {
            id: id as u32,
            cell: sorted[cell],
        })
        .collect();
    if nodes.len() <= 1 {
        return (
            SurfaceGraph {
                nodes,
                edges: Vec::new(),
                corridor_pool: Vec::new(),
            },
            BuiltGraphCache {
                cells: sorted,
                columns,
                adjacency: Some(adjacency),
                wall,
                stair_exempt: Some(stair_exempt),
                surface_z,
                metric_step_limit_m,
                check_flat_metric,
                resolution,
            },
        );
    }

    let pen = PenaltyParams::new(config, surface_z.as_deref(), resolution);

    // Fast path when `node_spacing_cells <= 1`: every eligible allowed cell is itself
    // a node, so Voronoi ownership is identity (`distance == 0.0`). Because `node_cells`
    // and each `adjacency.neighbors(u)` slice are already ascending, emitting `b > a`
    // in parallel chunks produces strict `(a, b)` edge order with zero HashMap/sort.
    if config.node_spacing_cells <= 1 {
        let mut cell_to_node = vec![u32::MAX; sorted.len()];
        for (id, &cell) in node_cells.iter().enumerate() {
            if nodes::cell_allowed(cell, &wall, clearance, &stair_exempt) {
                cell_to_node[cell] = id as u32;
            }
        }
        let emit_range = |start: usize, end: usize| -> (Vec<(u32, u32, f32)>, Vec<(u32, u32, f32)>) {
            let mut local: Vec<(u32, u32, f32)> = Vec::with_capacity((end - start).saturating_mul(4));
            let mut extra: Vec<(u32, u32, f32)> = Vec::new();
            for a_idx in start..end {
                let current = node_cells[a_idx];
                if cell_to_node[current] == u32::MAX {
                    continue;
                }
                let a_u32 = a_idx as u32;
                let cur_u32 = current as u32;
                let ca = sorted[current];
                let wa = wall[current];
                let mut last_b = u32::MAX;
                for &(next_u32, base) in adjacency.neighbors(current) {
                    let next = next_u32 as usize;
                    let b_u32 = cell_to_node[next];
                    if b_u32 == u32::MAX || b_u32 == a_u32 {
                        continue;
                    }
                    if b_u32 > a_u32 {
                        if clearance > 0.0
                            && !hop_clears_wall(
                                ca,
                                sorted[next],
                                &columns,
                                &wall,
                                &stair_exempt,
                                clearance,
                            )
                        {
                            continue;
                        }
                        let cost =
                            base + pen.eval(current, ca.z, next, sorted[next].z, wa.min(wall[next]));
                        if b_u32 == last_b {
                            if let Some(prev) = local.last_mut() {
                                if cost < prev.2 {
                                    prev.2 = cost;
                                }
                            }
                        } else {
                            local.push((a_u32, b_u32, cost));
                            last_b = b_u32;
                        }
                    } else if !adjacency
                        .neighbors(next)
                        .iter()
                        .any(|&(nb, _)| nb == cur_u32)
                    {
                        if clearance > 0.0
                            && !hop_clears_wall(
                                ca,
                                sorted[next],
                                &columns,
                                &wall,
                                &stair_exempt,
                                clearance,
                            )
                        {
                            continue;
                        }
                        let cost =
                            base + pen.eval(current, ca.z, next, sorted[next].z, wa.min(wall[next]));
                        extra.push((b_u32, a_u32, cost));
                    }
                }
            }
            (local, extra)
        };

        let threads = if node_cells.len() >= 131_072 {
            std::thread::available_parallelism()
                .map(|t| t.get())
                .unwrap_or(1)
                .clamp(1, 4)
        } else {
            1
        };
        let (parts, mut all_extra): (Vec<Vec<(u32, u32, f32)>>, Vec<(u32, u32, f32)>) =
            if threads <= 1 {
                let (l, e) = emit_range(0, node_cells.len());
                (vec![l], e)
            } else {
                let chunk = node_cells.len().div_ceil(threads);
                let emit_ref = &emit_range;
                let res: Vec<_> = std::thread::scope(|scope| {
                    let mut handles = Vec::with_capacity(threads);
                    for t in 0..threads {
                        let s = t * chunk;
                        if s >= node_cells.len() {
                            break;
                        }
                        let e = (s + chunk).min(node_cells.len());
                        handles.push(scope.spawn(move || emit_ref(s, e)));
                    }
                    handles
                        .into_iter()
                        .map(|h| h.join().expect("spacing=1 edge worker panicked"))
                        .collect()
                });
                let mut ps = Vec::with_capacity(res.len());
                let mut ex = Vec::new();
                for (l, e) in res {
                    ps.push(l);
                    ex.extend_from_slice(&e);
                }
                (ps, ex)
            };

        let total_edges: usize = parts.iter().map(Vec::len).sum::<usize>() + all_extra.len();
        let mut edges = Vec::with_capacity(total_edges);
        let mut corridor_pool = Vec::with_capacity(total_edges.saturating_mul(2));
        if all_extra.is_empty() {
            for part in parts {
                for (a, b, cost) in part {
                    let offset = corridor_pool.len() as u32;
                    corridor_pool.push(nodes[a as usize].cell);
                    corridor_pool.push(nodes[b as usize].cell);
                    edges.push(Edge {
                        a,
                        b,
                        cost,
                        corridor_offset: offset,
                        corridor_len: 2,
                    });
                }
            }
        } else {
            let mut merged = Vec::with_capacity(total_edges);
            for part in parts {
                merged.extend_from_slice(&part);
            }
            merged.append(&mut all_extra);
            merged.sort_unstable_by(|x, y| (x.0, x.1).cmp(&(y.0, y.1)).then(x.2.total_cmp(&y.2)));
            merged.dedup_by(|b, a| a.0 == b.0 && a.1 == b.1);
            for (a, b, cost) in merged {
                let offset = corridor_pool.len() as u32;
                corridor_pool.push(nodes[a as usize].cell);
                corridor_pool.push(nodes[b as usize].cell);
                edges.push(Edge {
                    a,
                    b,
                    cost,
                    corridor_offset: offset,
                    corridor_len: 2,
                });
            }
        }
        return (
            SurfaceGraph {
                nodes,
                edges,
                corridor_pool,
            },
            BuiltGraphCache {
                cells: sorted,
                columns,
                adjacency: Some(adjacency),
                wall,
                stair_exempt: Some(stair_exempt),
                surface_z,
                metric_step_limit_m,
                check_flat_metric,
                resolution,
            },
        );
    }

    let n = sorted.len();
    let (owner, distance, predecessor, is_source) = compute_voronoi(
        &sorted,
        &columns,
        &adjacency,
        &wall,
        &stair_exempt,
        &node_cells,
        clearance,
        pen,
    );

    let scan_boundaries = |start: usize, end: usize| -> FastHashMap<u64, (f32, u32, u32)> {
        let mut local = fast_map_with_capacity::<u64, (f32, u32, u32)>(((end - start) / 2).max(16));
        for current in start..end {
            if !nodes::cell_allowed(current, &wall, clearance, &stair_exempt)
                || owner[current] == u32::MAX
            {
                continue;
            }
            let a = owner[current];
            let cur_cell = sorted[current];
            let cur_wall = wall[current];
            let cur_dist = distance[current];
            let current_u32 = current as u32;
            for &(next_u32, base) in adjacency.neighbors(current) {
                let next = next_u32 as usize;
                let b = owner[next];
                if b == u32::MAX
                    || a == b
                    || !nodes::cell_allowed(next, &wall, clearance, &stair_exempt)
                {
                    continue;
                }
                let key = if a < b {
                    (u64::from(a) << 32) | u64::from(b)
                } else {
                    (u64::from(b) << 32) | u64::from(a)
                };
                let crossing = base
                    + pen.eval(
                        current,
                        cur_cell.z,
                        next,
                        sorted[next].z,
                        cur_wall.min(wall[next]),
                    );
                let cost = cur_dist + crossing + distance[next];
                if let Some(existing) = local.get(&key) {
                    if cost >= existing.0 {
                        continue;
                    }
                }
                if clearance > 0.0
                    && !hop_clears_wall(
                        cur_cell,
                        sorted[next],
                        &columns,
                        &wall,
                        &stair_exempt,
                        clearance,
                    )
                {
                    continue;
                }
                local.insert(key, (cost, current_u32, next_u32));
            }
        }
        local
    };
    let b_threads = if n >= 131_072 {
        std::thread::available_parallelism()
            .map(|t| t.get())
            .unwrap_or(1)
            .clamp(1, 4)
    } else {
        1
    };
    let boundaries = if b_threads <= 1 {
        scan_boundaries(0, n)
    } else {
        let chunk = n.div_ceil(b_threads);
        let scan_ref = &scan_boundaries;
        let parts: Vec<FastHashMap<u64, (f32, u32, u32)>> = std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(b_threads);
            for t in 0..b_threads {
                let s = t * chunk;
                if s >= n {
                    break;
                }
                let e = (s + chunk).min(n);
                handles.push(scope.spawn(move || scan_ref(s, e)));
            }
            handles
                .into_iter()
                .map(|h| h.join().expect("boundary scan worker panicked"))
                .collect()
        });
        let mut merged = fast_map_with_capacity::<u64, (f32, u32, u32)>(nodes.len() * 4 + 16);
        for part in parts {
            for (k, v) in part {
                merged
                    .entry(k)
                    .and_modify(|e| {
                        if v.0 < e.0 {
                            *e = v;
                        }
                    })
                    .or_insert(v);
            }
        }
        merged
    };
    let mut sorted_boundaries: Vec<(u64, (f32, u32, u32))> = boundaries.into_iter().collect();
    sorted_boundaries.sort_unstable_by_key(|&(key, _)| key);

    let fill_chain = |start: u32, out: &mut Vec<u32>| {
        out.clear();
        let mut cursor = start;
        out.push(cursor);
        while !is_source[cursor as usize] {
            let next = predecessor[cursor as usize];
            if next == u32::MAX || next == cursor {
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
        let (left, right) = if owner[current as usize] == a {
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
    (
        SurfaceGraph {
            nodes,
            edges,
            corridor_pool,
        },
        BuiltGraphCache {
            cells: sorted,
            columns,
            adjacency: Some(adjacency),
            wall,
            stair_exempt: Some(stair_exempt),
            surface_z,
            metric_step_limit_m,
            check_flat_metric,
            resolution,
        },
    )
}

// Strictly monotonic relaxation order: distances never drift upward, exact ties prefer
// smaller owner ID, and if a cell's predecessor lowered its distance by 1 ULP while rounding
// `d + w` to the same f32 with a larger owner, propagate the predecessor's owner so
// `owner[predecessor[c]] == owner[c]` always holds when the frontier drains.
#[inline(always)]
fn voronoi_better(
    next_cost: f32,
    cur_owner: u32,
    current_u32: u32,
    old_d: f32,
    old_owner: u32,
    old_pred: u32,
) -> bool {
    next_cost < old_d
        || (next_cost == old_d
            && (cur_owner < old_owner
                || (cur_owner != old_owner && old_pred == current_u32)))
}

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
    let n = sorted.len();
    let mut owner = vec![u32::MAX; n];
    let mut distance = vec![f32::INFINITY; n];
    let mut predecessor = vec![u32::MAX; n];
    let mut is_source = vec![false; n];

    let mut queue = BinaryHeap::<Reverse<(OrderedF32, u32)>>::new();
    for (node_id, &cell) in node_cells.iter().enumerate() {
        if !nodes::cell_allowed(cell, wall, clearance, stair_exempt) {
            continue;
        }
        owner[cell] = node_id as u32;
        distance[cell] = 0.0;
        is_source[cell] = true;
        queue.push(Reverse((OrderedF32(0.0), cell as u32)));
    }
    while let Some(Reverse((OrderedF32(cost), current_u32))) = queue.pop() {
        let current = current_u32 as usize;
        if cost > distance[current] {
            continue;
        }
        let cur_cell = sorted[current];
        let cur_wall = wall[current];
        let cur_owner = owner[current];
        for &(next_u32, base) in adjacency.neighbors(current) {
            let next = next_u32 as usize;
            let old_d = distance[next];
            // Lower-bound gate: `edge_penalty >= 0`, so if `cost + base` cannot improve
            // `distance[next]`, skip both penalty computation and `hop_clears_wall`.
            if cost + base > old_d || !nodes::cell_allowed(next, wall, clearance, stair_exempt) {
                continue;
            }
            let penalty = pen.eval(
                current,
                cur_cell.z,
                next,
                sorted[next].z,
                cur_wall.min(wall[next]),
            );
            let next_cost = cost + base + penalty;
            if !voronoi_better(
                next_cost,
                cur_owner,
                current_u32,
                old_d,
                owner[next],
                predecessor[next],
            ) {
                continue;
            }
            if clearance > 0.0
                && !hop_clears_wall(
                    cur_cell,
                    sorted[next],
                    columns,
                    wall,
                    stair_exempt,
                    clearance,
                )
            {
                continue;
            }
            distance[next] = next_cost;
            owner[next] = cur_owner;
            predecessor[next] = current_u32;
            queue.push(Reverse((OrderedF32(next_cost), next_u32)));
        }
    }
    (owner, distance, predecessor, is_source)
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
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let steps = dx.abs().max(dy.abs());
    if steps <= 1 {
        return true;
    }
    let dz = b.z - a.z;
    let z_lo = a.z.min(b.z);
    let z_hi = a.z.max(b.z);
    if steps == 2 {
        // Integer fast path for 2-cell hops (exact match to k=1..=3 of samples=4).
        let check_pt = |mx: i32, my: i32, z_mid: i32| -> bool {
            let band_lo = z_lo.max(z_mid - 1);
            let band_hi = z_hi.min(z_mid + 1);
            columns.get(mx, my).is_some_and(|levels| {
                levels.iter().any(|&(z, idx)| {
                    z >= band_lo
                        && z <= band_hi
                        && nodes::cell_allowed(idx as usize, wall, clearance, stair_exempt)
                })
            })
        };
        let sx = dx.signum();
        let sy = dy.signum();
        let mx1 = a.x + if dx.abs() == 2 { sx } else { 0 };
        let my1 = a.y + if dy.abs() == 2 { sy } else { 0 };
        let z1 = a.z + (dz + dz.signum() * 2) / 4;
        if !check_pt(mx1, my1, z1) {
            return false;
        }
        let mx2 = a.x + sx;
        let my2 = a.y + sy;
        let z2 = a.z + (dz + dz.signum()) / 2;
        if (mx2, my2, z2) != (mx1, my1, z1) && !check_pt(mx2, my2, z2) {
            return false;
        }
        return true;
    }
    let samples = steps * 2;
    let mut last_sample = (i32::MIN, i32::MIN, i32::MIN);
    for k in 1..samples {
        let t = k as f32 / samples as f32;
        let mx = a.x + (dx as f32 * t).round() as i32;
        let my = a.y + (dy as f32 * t).round() as i32;
        if (mx == a.x && my == a.y) || (mx == b.x && my == b.y) {
            continue;
        }
        let z_mid = a.z + (dz as f32 * t).round() as i32;
        if (mx, my, z_mid) == last_sample {
            continue;
        }
        last_sample = (mx, my, z_mid);
        let band_lo = z_lo.max(z_mid - 1);
        let band_hi = z_hi.min(z_mid + 1);
        let clear = columns.get(mx, my).is_some_and(|levels| {
            levels.iter().any(|&(z, idx)| {
                z >= band_lo
                    && z <= band_hi
                    && nodes::cell_allowed(idx as usize, wall, clearance, stair_exempt)
            })
        });
        if !clear {
            return false;
        }
    }
    true
}

#[derive(Clone, Copy)]
pub(crate) struct PenaltyParams<'a> {
    step_weight: f32,
    clearance: f32,
    buffer: f32,
    band_hi: f32,
    wall_weight: f32,
    surface_z: Option<&'a [f32]>,
    inv_res: f32,
}

impl<'a> PenaltyParams<'a> {
    #[inline(always)]
    pub(crate) fn new(config: GraphConfig, surface_z: Option<&'a [f32]>, resolution: f64) -> Self {
        let clearance = config.wall_clearance_cells.max(0) as f32;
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
            band_hi: clearance + buffer,
            wall_weight: config.wall_buffer_weight.max(0.0),
            surface_z,
            inv_res,
        }
    }

    #[inline(always)]
    pub(crate) fn eval(self, idx_a: usize, za: i32, idx_b: usize, zb: i32, wall: f32) -> f32 {
        let step = if self.step_weight > 0.0 {
            if let Some(zs) = self.surface_z {
                let dz_m = (zs[idx_b] - zs[idx_a]).abs();
                // Ignore sub-4 cm LiDAR noise across 0.20 m Z voxel boundaries.
                if dz_m >= 0.04 {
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
        let wall_cost = if self.clearance > 0.0 && wall < self.clearance {
            // Soft quadratic boundary repulsion on narrow stair/ramp cells (TGS lambda_b=3.0).
            let u = (self.clearance - wall) / self.clearance.max(1.0);
            self.wall_weight + 3.0 * u * u
        } else if self.buffer > 0.0 && wall < self.band_hi && self.wall_weight > 0.0 {
            (1.0 - (wall - self.clearance).max(0.0) / self.buffer).max(0.0) * self.wall_weight
        } else {
            0.0
        };
        step + wall_cost
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
                    cost: 2.0_f32.sqrt() + step_weight + wall_weight,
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
        let pen = PenaltyParams::new(config, None, 0.20);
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
}
