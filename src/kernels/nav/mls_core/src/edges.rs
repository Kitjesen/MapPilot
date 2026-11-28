use std::sync::Arc;

use crate::adjacency::{self, CsrAdjacency};
use crate::corridor::OrderedF32;
use crate::fast_grid::{fast_map_with_capacity, ColumnGrid};
use crate::nodes;
use crate::{Edge, GraphConfig, Node, SurfaceCell, SurfaceGraph};

pub(crate) struct BuiltGraphCache {
    pub(crate) cells: Vec<SurfaceCell>,
    pub(crate) columns: Arc<ColumnGrid<(i32, u32)>>,
    pub(crate) adjacency: Option<CsrAdjacency>,
    pub(crate) wall: Vec<f32>,
}

pub(crate) fn build_graph(cells: &[SurfaceCell], config: GraphConfig) -> SurfaceGraph {
    build_graph_with_cache(cells, config, &[]).0
}

pub(crate) fn build_graph_with_wall_context(
    cells: &[SurfaceCell],
    config: GraphConfig,
    forced_nodes: &[SurfaceCell],
    wall_context_cells: Option<&[SurfaceCell]>,
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
) -> SurfaceGraph {
    build_graph_core(cells, config, forced_nodes, wall_context_cells, occupied_clearance).0
}

pub(crate) fn build_graph_with_cache(
    cells: &[SurfaceCell],
    config: GraphConfig,
    forced_nodes: &[SurfaceCell],
) -> (SurfaceGraph, BuiltGraphCache) {
    build_graph_with_cache_occupied(cells, config, forced_nodes, None)
}

pub(crate) fn build_graph_with_cache_occupied(
    cells: &[SurfaceCell],
    config: GraphConfig,
    forced_nodes: &[SurfaceCell],
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
) -> (SurfaceGraph, BuiltGraphCache) {
    build_graph_core(cells, config, forced_nodes, None, occupied_clearance)
}

fn build_graph_core(
    cells: &[SurfaceCell],
    config: GraphConfig,
    forced_nodes: &[SurfaceCell],
    wall_context_cells: Option<&[SurfaceCell]>,
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
) -> (SurfaceGraph, BuiltGraphCache) {
    let mut sorted = cells.to_vec();
    sorted.sort_unstable();
    sorted.dedup();
    if sorted.is_empty() {
        return (
            SurfaceGraph::default(),
            BuiltGraphCache {
                cells: Vec::new(),
                columns: Arc::new(ColumnGrid::Empty),
                adjacency: Some(CsrAdjacency::empty(0)),
                wall: Vec::new(),
            },
        );
    }

    let step = config.max_link_cells.max(1);
    let columns = Arc::new(ColumnGrid::from_sorted_indexed(&sorted));
    let adjacency = adjacency::build_adjacency_with_columns(&sorted, &columns, config);
    // When repairing a local window, compute wall distances on a clearance-padded
    // context so artificial crop borders are not misclassified as physical walls.
    let wall = if let Some(ctx_cells) = wall_context_cells {
        let mut ctx_sorted = ctx_cells.to_vec();
        ctx_sorted.sort_unstable();
        ctx_sorted.dedup();
        let ctx_columns = ColumnGrid::from_sorted_indexed(&ctx_sorted);
        let ctx_adj = adjacency::build_adjacency_with_columns(&ctx_sorted, &ctx_columns, config);
        let ctx_wall = nodes::wall_distances_grid_with_occupied(
            &ctx_sorted,
            &ctx_adj,
            &ctx_columns,
            step,
            occupied_clearance,
        );
        sorted
            .iter()
            .map(|c| {
                ctx_sorted
                    .binary_search(c)
                    .map(|idx| ctx_wall[idx])
                    .unwrap_or(0.0)
            })
            .collect()
    } else {
        nodes::wall_distances_grid_with_occupied(
            &sorted,
            &adjacency,
            &columns,
            step,
            occupied_clearance,
        )
    };
    let clearance = config.wall_clearance_cells.max(0) as f32;
    let node_cells =
        nodes::place_nodes_with_forced(&sorted, &adjacency, &wall, config, forced_nodes);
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
            },
        );
    }

    let n = sorted.len();
    let mut owner = vec![u32::MAX; n];
    let mut distance = vec![f32::INFINITY; n];
    let mut predecessor = vec![u32::MAX; n];
    let mut is_source = vec![false; n];
    let mut queue = std::collections::BinaryHeap::<std::cmp::Reverse<(OrderedF32, u32)>>::new();
    for (node_id, &cell) in node_cells.iter().enumerate() {
        if wall[cell] + 1e-6 < clearance {
            continue;
        }
        owner[cell] = node_id as u32;
        distance[cell] = 0.0;
        is_source[cell] = true;
        queue.push(std::cmp::Reverse((OrderedF32(0.0), cell as u32)));
    }
    while let Some(std::cmp::Reverse((OrderedF32(cost), current_u32))) = queue.pop() {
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
            let penalty = edge_penalty(cur_cell, sorted[next], cur_wall.min(wall[next]), config);
            let next_cost = cost + base + penalty;
            if next_cost + 1e-6 >= distance[next] {
                continue;
            }
            if !hop_clears_wall(cur_cell, sorted[next], &columns, &wall, clearance) {
                continue;
            }
            distance[next] = next_cost;
            owner[next] = cur_owner;
            predecessor[next] = current_u32;
            queue.push(std::cmp::Reverse((OrderedF32(next_cost), next_u32)));
        }
    }

    let mut boundaries =
        fast_map_with_capacity::<(u32, u32), (f32, u32, u32)>(nodes.len() * 4 + 16);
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
            let key = if a < b { (a, b) } else { (b, a) };
            let crossing =
                base + edge_penalty(cur_cell, sorted[next], cur_wall.min(wall[next]), config);
            let cost = cur_dist + crossing + distance[next];
            // Gate `hop_clears_wall` behind the incumbent cost: skips redundant reverse-direction
            // hops and strictly worse boundary crossings with zero behavior change.
            if let Some(existing) = boundaries.get(&key) {
                if cost >= existing.0 {
                    continue;
                }
            }
            if !hop_clears_wall(cur_cell, sorted[next], &columns, &wall, clearance) {
                continue;
            }
            boundaries.insert(key, (cost, current_u32, next_u32));
        }
    }

    let mut sorted_boundaries: Vec<((u32, u32), (f32, u32, u32))> =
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
    for ((a, b), (cost, current, next)) in sorted_boundaries {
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
    for k in 1..samples {
        let t = k as f32 / samples as f32;
        let mx = a.x + (dx as f32 * t).round() as i32;
        let my = a.y + (dy as f32 * t).round() as i32;
        if (mx == a.x && my == a.y) || (mx == b.x && my == b.y) {
            continue;
        }
        let z_mid = a.z + (dz as f32 * t).round() as i32;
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

pub(crate) fn edge_penalty(a: SurfaceCell, b: SurfaceCell, wall: f32, config: GraphConfig) -> f32 {
    let rise = (a.z - b.z).unsigned_abs() as f32;
    let step = rise * config.step_penalty_weight.max(0.0);
    let clearance = config.wall_clearance_cells.max(0) as f32;
    let buffer = config.wall_buffer_cells.max(0) as f32;
    let wall_cost = if buffer > 0.0 && wall < clearance + buffer {
        (1.0 - (wall - clearance).max(0.0) / buffer).max(0.0) * config.wall_buffer_weight.max(0.0)
    } else {
        0.0
    };
    step + wall_cost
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
