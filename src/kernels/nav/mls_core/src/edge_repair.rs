use crate::edges::LocalWallSeed;
use crate::fast_grid::{fast_map_with_capacity, fast_set_with_capacity, ColumnGrid, FastHashSet};
use crate::stable_graph::{edge_id, GraphPatchDelta, IncrementalGraph};
use crate::voronoi_repair::rebuild_window;
use crate::{GraphConfig, RegionBounds, SurfaceCell};

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub(crate) struct EdgeRepairReport {
    pub invalidated: usize,
    pub rebuilt: usize,
    pub reused: usize,
    pub added_nodes: usize,
    pub local: bool,
    pub global_fallback: bool,
}

pub(crate) fn repair_windows(
    window: RegionBounds,
    config: GraphConfig,
) -> (RegionBounds, RegionBounds) {
    // Rebuild one link band beyond the invalidation window so a repaired edge
    // can connect to a node that remains outside the changed region.
    let graph_window = window.expand(config.max_link_cells.max(1), config.max_link_cells.max(1));
    let wall_pad = config
        .wall_clearance_cells
        .max(config.wall_buffer_cells)
        .max(4)
        .saturating_add(4);
    let wall_window = graph_window.expand(
        wall_pad,
        wall_pad.saturating_mul(config.max_link_cells.max(1)),
    );
    (graph_window, wall_window)
}

pub(crate) fn repair_edges(
    graph: &mut IncrementalGraph,
    cells: &[SurfaceCell],
    window: RegionBounds,
    config: GraphConfig,
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
) -> EdgeRepairReport {
    let (graph_window, wall_window) = repair_windows(window, config);
    let mut local_cells: Vec<_> = cells
        .iter()
        .copied()
        .filter(|cell| graph_window.contains(*cell))
        .collect();
    local_cells.sort_unstable();
    local_cells.dedup();
    let mut wall_context_cells: Vec<_> = cells
        .iter()
        .copied()
        .filter(|cell| wall_window.contains(*cell))
        .collect();
    wall_context_cells.sort_unstable();
    wall_context_cells.dedup();
    repair_edges_local(
        graph,
        &local_cells,
        Some(&wall_context_cells),
        window,
        graph_window,
        config,
        occupied_clearance,
        None,
        None,
        true,
        None,
        None,
        0.0,
        0.20,
    )
    .0
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn repair_edges_local(
    graph: &mut IncrementalGraph,
    local_cells: &[SurfaceCell],
    wall_context_cells: Option<&[SurfaceCell]>,
    window: RegionBounds,
    graph_window: RegionBounds,
    config: GraphConfig,
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
    wall_seed: Option<&LocalWallSeed<'_>>,
    mut delta: Option<&mut GraphPatchDelta>,
    allow_outside_removed_nodes: bool,
    local_surface_z: Option<&[f32]>,
    wall_context_z: Option<&[f32]>,
    metric_step_limit_m: f32,
    resolution: f64,
) -> (EdgeRepairReport, Vec<f32>) {
    let mut forced_ids = graph.node_ids_in_bounds(graph_window);
    forced_ids.sort_unstable();
    let forced_nodes: Vec<_> = forced_ids
        .into_iter()
        .filter_map(|id| {
            let cell = graph.node_cell(id)?;
            (local_cells.binary_search(&cell).is_ok()).then_some(cell)
        })
        .collect();
    let adj_spec = graph.adjacency_spec_for(config);
    let (local_graph, local_wall) = rebuild_window(
        local_cells,
        graph_window,
        &forced_nodes,
        wall_context_cells,
        occupied_clearance,
        config,
        Some(&adj_spec),
        wall_seed,
        local_surface_z,
        wall_context_z,
        metric_step_limit_m,
        resolution,
    );
    let mut report = EdgeRepairReport {
        local: !local_cells.is_empty()
            && (!local_graph.nodes.is_empty() || graph.nodes_empty()),
        global_fallback: !local_cells.is_empty()
            && local_graph.nodes.is_empty()
            && !graph.nodes_empty(),
        ..EdgeRepairReport::default()
    };
    // Defer removal so edges inside `window` that survive with identical cost
    // and corridor skip bucket/pool churn.
    let mut stale_edges: FastHashSet<u64> = if !allow_outside_removed_nodes {
        graph.collect_stale_edges_in_window(window)
    } else {
        let mut set = fast_set_with_capacity(64);
        for edge in graph.edges_slice() {
            if !graph.has_node(edge.a)
                || !graph.has_node(edge.b)
                || graph
                    .edge_corridor_slice(edge)
                    .iter()
                    .any(|cell| window.contains(*cell))
                || graph
                    .node_cell(edge.a)
                    .is_some_and(|cell| window.contains(cell))
                || graph
                    .node_cell(edge.b)
                    .is_some_and(|cell| window.contains(cell))
            {
                set.insert(edge_id(edge.a, edge.b));
            }
        }
        set
    };
    if local_cells.is_empty() && !stale_edges.is_empty() {
        report.local = false;
        report.global_fallback = true;
    }
    let mut local_ids = fast_map_with_capacity::<u32, u32>(local_graph.nodes.len() + 4);
    for node in local_graph.nodes {
        let id = if let Some(&id) = graph.node_by_cell.get(&node.cell) {
            id
        } else {
            let id = graph.alloc_node_id();
            graph.insert_node_indexed(id, node.cell);
            if let Some(d) = delta.as_deref_mut() {
                d.upserted_nodes.push(id);
            }
            report.added_nodes += 1;
            id
        };
        local_ids.insert(node.id, id);
    }
    let local_pool = local_graph.corridor_pool;
    for edge in local_graph.edges {
        let (Some(&from), Some(&to)) = (local_ids.get(&edge.a), local_ids.get(&edge.b)) else {
            continue;
        };
        let id = edge_id(from, to);
        let was_stale = stale_edges.remove(&id);
        let start = edge.corridor_offset as usize;
        let end = start + edge.corridor_len as usize;
        let corridor_slice = &local_pool[start..end];
        if let Some((existing, existing_corridor)) = graph.edge_raw(id) {
            if (existing.cost - edge.cost).abs() <= 1e-6 && existing_corridor == corridor_slice {
                report.reused += 1;
                continue;
            }
        }
        if graph.insert_edge_slice_indexed(id, from, to, edge.cost, corridor_slice) {
            if was_stale {
                report.invalidated += 1;
                report.rebuilt += 1;
            } else {
                report.reused += 1;
            }
        } else {
            report.rebuilt += 1;
        }
        if let Some(d) = delta.as_deref_mut() {
            d.upserted_edges.push(id);
        }
    }
    for id in stale_edges {
        if graph.remove_edge_indexed(id) {
            report.invalidated += 1;
            if let Some(d) = delta.as_deref_mut() {
                d.removed_edges.push(id);
            }
        }
    }
    (report, local_wall)
}
