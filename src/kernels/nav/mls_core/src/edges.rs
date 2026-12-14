use std::sync::Arc;

use crate::adjacency::{self, AdjacencySpec, CsrAdjacency, MetricStep};
use crate::corridor::RadixMinHeap;
use crate::fast_grid::{fast_map_with_capacity, ColumnGrid, FastHashMap};
use crate::nodes;
use crate::{Edge, GraphConfig, Node, RegionBounds, SurfaceCell, SurfaceGraph};

pub(crate) struct BuiltGraphCache {
    pub(crate) cells: Vec<SurfaceCell>,
    pub(crate) columns: Arc<ColumnGrid<(i32, u32)>>,
    pub(crate) adjacency: Option<CsrAdjacency>,
    pub(crate) wall: Vec<f32>,
    pub(crate) surface_z: Option<Vec<f32>>,
    pub(crate) metric_step_limit_m: f32,
    pub(crate) check_flat_metric: bool,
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
        adj_spec,
        wall_seed,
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
        None,
        None,
    )
}

const PARALLEL_BOUNDARY_CELLS: usize = 131_072;
const MAX_BOUNDARY_THREADS: usize = 8;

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
    adj_spec: Option<&AdjacencySpec>,
    wall_seed: Option<&LocalWallSeed<'_>>,
) -> (SurfaceGraph, BuiltGraphCache) {
    if !sorted.windows(2).all(|w| w[0] < w[1]) {
        sorted.sort_unstable();
        sorted.dedup();
        surface_z = None;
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
                surface_z: None,
                metric_step_limit_m,
                check_flat_metric,
            },
        );
    }

    let step = config.max_link_cells.max(1);
    let columns = Arc::new(ColumnGrid::from_sorted_indexed(&sorted));
    let local_metric = surface_z
        .as_deref()
        .filter(|_| metric_step_limit_m > 0.0)
        .map(|sz| (sz, metric_step_limit_m));
    let local_adj_metric = surface_z
        .as_deref()
        .and_then(|sz| MetricStep::new(sz, metric_step_limit_m, resolution));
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
            let local_adj = match adj_spec {
                Some(spec) => adjacency::build_adjacency_with_spec_metric(
                    &sorted,
                    &columns,
                    spec,
                    local_adj_metric,
                ),
                None => adjacency::build_adjacency_with_columns_metric(
                    &sorted,
                    &columns,
                    config,
                    local_adj_metric,
                ),
            };
            let local_wall = nodes::wall_distances_local_seeded(
                &sorted,
                &local_adj,
                &ctx_columns,
                step,
                occupied_clearance,
                ctx_metric,
                seed,
            );
            (local_adj, local_wall)
        } else {
            let ctx_adj = match adj_spec {
                Some(spec) => adjacency::build_adjacency_with_spec_metric(
                    ctx_sorted,
                    &ctx_columns,
                    spec,
                    ctx_adj_metric,
                ),
                None => adjacency::build_adjacency_with_columns_metric(
                    ctx_sorted,
                    &ctx_columns,
                    config,
                    ctx_adj_metric,
                ),
            };
            let ctx_wall = nodes::wall_distances_grid_with_occupied(
                ctx_sorted,
                &ctx_adj,
                &ctx_columns,
                step,
                occupied_clearance,
                ctx_metric,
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
        let local_adj = match adj_spec {
            Some(spec) => adjacency::build_adjacency_with_spec_metric(
                &sorted,
                &columns,
                spec,
                local_adj_metric,
            ),
            None => adjacency::build_adjacency_with_columns_metric(
                &sorted,
                &columns,
                config,
                local_adj_metric,
            ),
        };
        let local_wall = nodes::wall_distances_local_seeded(
            &sorted,
            &local_adj,
            &columns,
            step,
            occupied_clearance,
            local_metric,
            seed,
        );
        (local_adj, local_wall)
    } else {
        let adjacency = match adj_spec {
            Some(spec) => adjacency::build_adjacency_with_spec_metric(
                &sorted,
                &columns,
                spec,
                local_adj_metric,
            ),
            None => adjacency::build_adjacency_with_columns_metric(
                &sorted,
                &columns,
                config,
                local_adj_metric,
            ),
        };
        let wall = nodes::wall_distances_grid_with_occupied(
            &sorted,
            &adjacency,
            &columns,
            step,
            occupied_clearance,
            local_metric,
        );
        (adjacency, wall)
    };
    let clearance = config.wall_clearance_cells.max(0) as f32;
    let node_cells =
        nodes::place_nodes_with_forced(&sorted, &adjacency, &columns, &wall, config, forced_nodes);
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
                surface_z,
                metric_step_limit_m,
                check_flat_metric,
            },
        );
    }

    // Fast path when every surface cell is itself a node (spacing == 1, wall_clearance == 0):
    // Voronoi ownership is identity (`owner[i] == i`, `distance[i] == 0.0`), so no
    // multi-source Dijkstra or corridor tracing is needed.
    if clearance <= 0.0 && node_cells.len() == sorted.len() {
        let approx_edges = adjacency.edge_count() / 2;
        let mut best_cost = fast_map_with_capacity::<(u32, u32), f32>(approx_edges + 16);
        for current in 0..sorted.len() {
            let ca = sorted[current];
            let wa = wall[current];
            let cur_u32 = current as u32;
            for &(next_u32, base) in adjacency.neighbors(current) {
                if cur_u32 == next_u32 {
                    continue;
                }
                let next = next_u32 as usize;
                let key = if cur_u32 < next_u32 {
                    (cur_u32, next_u32)
                } else {
                    (next_u32, cur_u32)
                };
                let cost = base + edge_penalty(ca, sorted[next], wa.min(wall[next]), config);
                best_cost
                    .entry(key)
                    .and_modify(|e| {
                        if cost < *e {
                            *e = cost;
                        }
                    })
                    .or_insert(cost);
            }
        }
        let mut pairs: Vec<((u32, u32), f32)> = best_cost.into_iter().collect();
        pairs.sort_unstable_by_key(|&(key, _)| key);
        let mut edges = Vec::with_capacity(pairs.len());
        let mut corridor_pool = Vec::with_capacity(pairs.len() * 2);
        for ((a, b), cost) in pairs {
            let offset = corridor_pool.len() as u32;
            corridor_pool.push(sorted[a as usize]);
            corridor_pool.push(sorted[b as usize]);
            edges.push(Edge {
                a,
                b,
                cost,
                corridor_offset: offset,
                corridor_len: 2,
            });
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
                surface_z,
                metric_step_limit_m,
                check_flat_metric,
            },
        );
    }

    let pen = PenaltyParams::new(config);
    let n = sorted.len();
    let mut owner = vec![u32::MAX; n];
    let mut distance = vec![f32::INFINITY; n];
    let mut predecessor = vec![u32::MAX; n];
    let mut is_source = vec![false; n];
    let mut queue = RadixMinHeap::new();
    for (node_id, &cell) in node_cells.iter().enumerate() {
        if wall[cell] + 1e-6 < clearance {
            continue;
        }
        owner[cell] = node_id as u32;
        distance[cell] = 0.0;
        is_source[cell] = true;
        queue.push(0.0, cell as u32);
    }
    while let Some((cost, current_u32)) = queue.pop() {
        let current = current_u32 as usize;
        if cost > distance[current] + 1e-6 {
            continue;
        }
        let cur_cell = sorted[current];
        let cur_wall = wall[current];
        let cur_owner = owner[current];
        for &(next_u32, base) in adjacency.neighbors(current) {
            let next = next_u32 as usize;
            // Lower-bound gate: `edge_penalty >= 0`, so if `cost + base` cannot improve
            // `distance[next]`, skip both penalty computation and `hop_clears_wall`.
            if cost + base + 1e-6 >= distance[next] || wall[next] + 1e-6 < clearance {
                continue;
            }
            let penalty = pen.eval(cur_cell.z, sorted[next].z, cur_wall.min(wall[next]));
            let next_cost = cost + base + penalty;
            if next_cost + 1e-6 >= distance[next] {
                continue;
            }
            if clearance > 0.0 && !hop_clears_wall(cur_cell, sorted[next], &columns, &wall, clearance) {
                continue;
            }
            distance[next] = next_cost;
            owner[next] = cur_owner;
            predecessor[next] = current_u32;
            queue.push(next_cost, next_u32);
        }
    }

    let boundary_threads = if n >= PARALLEL_BOUNDARY_CELLS {
        std::thread::available_parallelism()
            .map(|t| t.get())
            .unwrap_or(1)
            .clamp(1, MAX_BOUNDARY_THREADS)
    } else {
        1
    };
    let (edges, corridor_pool) = if boundary_threads <= 1 {
        let mut boundaries =
            fast_map_with_capacity::<u64, (f32, u32, u32)>(nodes.len() * 4 + 16);
        for current in 0..n {
            if wall[current] + 1e-6 < clearance || owner[current] == u32::MAX {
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
                if b == u32::MAX || a == b || wall[next] + 1e-6 < clearance {
                    continue;
                }
                let key = if a < b {
                    (u64::from(a) << 32) | u64::from(b)
                } else {
                    (u64::from(b) << 32) | u64::from(a)
                };
                let crossing =
                    base + pen.eval(cur_cell.z, sorted[next].z, cur_wall.min(wall[next]));
                let cost = cur_dist + crossing + distance[next];
                if let Some(existing) = boundaries.get(&key) {
                    if cost >= existing.0 {
                        continue;
                    }
                }
                if clearance > 0.0
                    && !hop_clears_wall(cur_cell, sorted[next], &columns, &wall, clearance)
                {
                    continue;
                }
                boundaries.insert(key, (cost, current_u32, next_u32));
            }
        }
        let mut sorted_boundaries: Vec<(u64, (f32, u32, u32))> =
            boundaries.into_iter().collect();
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
        (edges, corridor_pool)
    } else {
        // Two-phase contiguous-range sharded boundary extraction:
        // Phase A streams boundary candidates into `P` shards by contiguous `min(a, b)` ranges
        // (eliminating single-threaded HashMap merges). Phase B deduplicates, sorts, and traces
        // corridors per shard in parallel; concatenating shards preserves global key order.
        let num_nodes = nodes.len().max(1);
        let shards = boundary_threads;
        let chunk_size = n.div_ceil(shards);
        let sorted_ref = &sorted;
        let wall_ref = &wall;
        let owner_ref = &owner;
        let dist_ref = &distance;
        let pred_ref = &predecessor;
        let src_ref = &is_source;
        let adj_ref = &adjacency;
        let cols_ref = &columns;

        let worker_shards: Vec<Vec<Vec<(u64, f32, u32, u32)>>> = std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(shards);
            for t in 0..shards {
                let start = t * chunk_size;
                if start >= n {
                    break;
                }
                let end = (start + chunk_size).min(n);
                handles.push(scope.spawn(move || {
                    let mut out: Vec<Vec<(u64, f32, u32, u32)>> =
                        (0..shards).map(|_| Vec::new()).collect();
                    for current in start..end {
                        if wall_ref[current] + 1e-6 < clearance || owner_ref[current] == u32::MAX {
                            continue;
                        }
                        let a = owner_ref[current];
                        let cur_cell = sorted_ref[current];
                        let cur_wall = wall_ref[current];
                        let cur_dist = dist_ref[current];
                        let current_u32 = current as u32;
                        for &(next_u32, base) in adj_ref.neighbors(current) {
                            let next = next_u32 as usize;
                            let b = owner_ref[next];
                            if b == u32::MAX || a == b || wall_ref[next] + 1e-6 < clearance {
                                continue;
                            }
                            let (lo, hi) = if a < b { (a, b) } else { (b, a) };
                            let key = (u64::from(lo) << 32) | u64::from(hi);
                            let crossing = base
                                + pen.eval(
                                    cur_cell.z,
                                    sorted_ref[next].z,
                                    cur_wall.min(wall_ref[next]),
                                );
                            let cost = cur_dist + crossing + dist_ref[next];
                            let sid = ((lo as usize) * shards) / num_nodes;
                            out[sid].push((key, cost, current_u32, next_u32));
                        }
                    }
                    out
                }));
            }
            handles
                .into_iter()
                .map(|h| h.join().expect("boundary scatter worker panicked"))
                .collect()
        });

        let mut per_shard_inputs: Vec<Vec<Vec<(u64, f32, u32, u32)>>> =
            (0..shards).map(|_| Vec::with_capacity(worker_shards.len())).collect();
        for mut w in worker_shards {
            for sid in (0..shards).rev() {
                let v = w.pop().unwrap();
                if !v.is_empty() {
                    per_shard_inputs[sid].push(v);
                }
            }
        }

        let shard_outputs: Vec<(Vec<Edge>, Vec<SurfaceCell>)> = std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(shards);
            for inputs in per_shard_inputs {
                handles.push(scope.spawn(move || {
                    let est: usize = inputs.iter().map(Vec::len).sum::<usize>() / 3 + 16;
                    let mut best = fast_map_with_capacity::<u64, (f32, u32, u32)>(est);
                    for vec in inputs {
                        for (key, cost, u, v) in vec {
                            if let Some(cur) = best.get(&key) {
                                if cost > cur.0 || (cost == cur.0 && (u, v) >= (cur.1, cur.2)) {
                                    continue;
                                }
                            }
                            if clearance > 0.0
                                && !hop_clears_wall(
                                    sorted_ref[u as usize],
                                    sorted_ref[v as usize],
                                    cols_ref,
                                    wall_ref,
                                    clearance,
                                )
                            {
                                continue;
                            }
                            best.insert(key, (cost, u, v));
                        }
                    }
                    let mut pairs: Vec<(u64, (f32, u32, u32))> = best.into_iter().collect();
                    pairs.sort_unstable_by_key(|&(key, _)| key);

                    let mut local_edges = Vec::with_capacity(pairs.len());
                    let mut local_pool = Vec::with_capacity(pairs.len().saturating_mul(4));
                    let mut left_chain: Vec<u32> = Vec::with_capacity(16);
                    let mut right_chain: Vec<u32> = Vec::with_capacity(16);
                    let fill_chain = |start: u32, out: &mut Vec<u32>| {
                        out.clear();
                        let mut cursor = start;
                        out.push(cursor);
                        while !src_ref[cursor as usize] {
                            let next = pred_ref[cursor as usize];
                            if next == u32::MAX || next == cursor {
                                break;
                            }
                            cursor = next;
                            out.push(cursor);
                        }
                    };
                    for (key, (cost, current, next)) in pairs {
                        let a = (key >> 32) as u32;
                        let b = key as u32;
                        let (left, right) = if owner_ref[current as usize] == a {
                            (current, next)
                        } else {
                            (next, current)
                        };
                        fill_chain(left, &mut left_chain);
                        fill_chain(right, &mut right_chain);
                        let offset = local_pool.len() as u32;
                        let mut last = u32::MAX;
                        for &idx in left_chain.iter().rev().chain(right_chain.iter()) {
                            if idx != last {
                                local_pool.push(sorted_ref[idx as usize]);
                                last = idx;
                            }
                        }
                        let len = (local_pool.len() as u32) - offset;
                        local_edges.push(Edge {
                            a,
                            b,
                            cost,
                            corridor_offset: offset,
                            corridor_len: len,
                        });
                    }
                    (local_edges, local_pool)
                }));
            }
            handles
                .into_iter()
                .map(|h| h.join().expect("boundary reduce worker panicked"))
                .collect()
        });

        let total_edges: usize = shard_outputs.iter().map(|(e, _)| e.len()).sum();
        let total_pool: usize = shard_outputs.iter().map(|(_, p)| p.len()).sum();
        let mut edges = Vec::with_capacity(total_edges);
        let mut corridor_pool = Vec::with_capacity(total_pool);
        for (mut local_edges, local_pool) in shard_outputs {
            let base_off = corridor_pool.len() as u32;
            corridor_pool.extend_from_slice(&local_pool);
            for e in &mut local_edges {
                e.corridor_offset += base_off;
            }
            edges.extend_from_slice(&local_edges);
        }
        (edges, corridor_pool)
    };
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
            surface_z,
            metric_step_limit_m,
            check_flat_metric,
        },
    )
}

// Prevent multi-cell adjacency hops (e.g. node_spacing_cells >= 2) from stepping
// over intermediate wall-adjacent cells inside a thin-wall crack.
fn hop_clears_wall(
    a: SurfaceCell,
    b: SurfaceCell,
    columns: &ColumnGrid<(i32, u32)>,
    wall: &[f32],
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
                z >= band_lo && z <= band_hi && wall[idx as usize] + 1e-6 >= clearance
            })
        });
        if !clear {
            return false;
        }
    }
    true
}

#[derive(Clone, Copy)]
struct PenaltyParams {
    step_weight: f32,
    clearance: f32,
    buffer: f32,
    band_hi: f32,
    wall_weight: f32,
}

impl PenaltyParams {
    #[inline(always)]
    fn new(config: GraphConfig) -> Self {
        let clearance = config.wall_clearance_cells.max(0) as f32;
        let buffer = config.wall_buffer_cells.max(0) as f32;
        Self {
            step_weight: config.step_penalty_weight.max(0.0),
            clearance,
            buffer,
            band_hi: clearance + buffer,
            wall_weight: config.wall_buffer_weight.max(0.0),
        }
    }

    #[inline(always)]
    fn eval(self, za: i32, zb: i32, wall: f32) -> f32 {
        let step = if self.step_weight > 0.0 && za != zb {
            (za - zb).unsigned_abs() as f32 * self.step_weight
        } else {
            0.0
        };
        let wall_cost = if self.buffer > 0.0 && wall < self.band_hi && self.wall_weight > 0.0 {
            (1.0 - (wall - self.clearance).max(0.0) / self.buffer).max(0.0) * self.wall_weight
        } else {
            0.0
        };
        step + wall_cost
    }
}

#[inline(always)]
pub(crate) fn edge_penalty(a: SurfaceCell, b: SurfaceCell, wall: f32, config: GraphConfig) -> f32 {
    PenaltyParams::new(config).eval(a.z, b.z, wall)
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
}
