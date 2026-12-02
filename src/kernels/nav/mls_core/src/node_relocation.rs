use std::collections::BTreeSet;

use crate::fast_grid::{fast_set_with_capacity, FastHashSet};
use crate::stable_graph::{GraphPatchDelta, IncrementalGraph};
use crate::{GraphConfig, RegionBounds, SurfaceCell};

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub(crate) struct RelocationReport {
    pub relocated: usize,
    pub added: usize,
    pub removed: usize,
}

pub(crate) fn relocate_nodes(
    graph: &mut IncrementalGraph,
    next_cells: &BTreeSet<SurfaceCell>,
    window: RegionBounds,
    config: GraphConfig,
) -> RelocationReport {
    let lo = SurfaceCell::new(window.min_x, i32::MIN, i32::MIN);
    let hi = SurfaceCell::new(window.max_x, i32::MAX, i32::MAX);
    let window_cells: Vec<SurfaceCell> = next_cells
        .range(lo..=hi)
        .copied()
        .filter(|cell| window.contains(*cell))
        .collect();
    let mut old_nodes: Vec<_> = graph
        .nodes_slice()
        .iter()
        .filter(|node| !next_cells.contains(&node.cell))
        .map(|node| (node.id, node.cell))
        .collect();
    old_nodes.sort_unstable_by_key(|&(id, _)| id);
    relocate_removed_nodes(graph, &old_nodes, &window_cells, window, config, None)
}

/// Fast local relocation when only surface cells inside `window` changed.
pub(crate) fn relocate_nodes_local(
    graph: &mut IncrementalGraph,
    window_cells: &[SurfaceCell],
    window: RegionBounds,
    config: GraphConfig,
    delta: Option<&mut GraphPatchDelta>,
) -> RelocationReport {
    let mut old_nodes: Vec<_> = graph
        .node_ids_in_bounds(window)
        .into_iter()
        .filter_map(|id| {
            let cell = graph.node_cell(id)?;
            (window_cells.binary_search(&cell).is_err()).then_some((id, cell))
        })
        .collect();
    // Preserve deterministic ascending node-ID order.
    old_nodes.sort_unstable_by_key(|&(id, _)| id);
    relocate_removed_nodes(graph, &old_nodes, window_cells, window, config, delta)
}

fn relocate_removed_nodes(
    graph: &mut IncrementalGraph,
    removed_nodes: &[(u32, SurfaceCell)],
    window_cells: &[SurfaceCell],
    window: RegionBounds,
    config: GraphConfig,
    mut delta: Option<&mut GraphPatchDelta>,
) -> RelocationReport {
    if removed_nodes.is_empty() {
        return RelocationReport::default();
    }
    let mut report = RelocationReport::default();
    // Candidate cells are strictly inside `window`, so only surviving nodes
    // inside `window` can collide with a relocated target.
    let mut used: FastHashSet<SurfaceCell> = fast_set_with_capacity(removed_nodes.len() * 2 + 16);
    for id in graph.node_ids_in_bounds(window) {
        if let Some(cell) = graph.node_cell(id) {
            if window_cells.binary_search(&cell).is_ok() {
                used.insert(cell);
            }
        }
    }
    let max_link = config.max_link_cells.max(1);
    for &(id, old_cell) in removed_nodes {
        let candidate = window_cells
            .iter()
            .filter(|cell| !used.contains(cell))
            .min_by_key(|cell| {
                let dx = i64::from(cell.x - old_cell.x);
                let dy = i64::from(cell.y - old_cell.y);
                let dz = i64::from(cell.z - old_cell.z);
                dx * dx + dy * dy + dz * dz
            })
            .copied();
        if let Some(cell) = candidate {
            let within = (cell.x - old_cell.x).abs() <= max_link
                && (cell.y - old_cell.y).abs() <= max_link
                && (cell.z - old_cell.z).abs() <= max_link;
            if within {
                graph.move_node_indexed(id, old_cell, cell);
                if let Some(d) = delta.as_deref_mut() {
                    d.upserted_nodes.push(id);
                }
                used.insert(cell);
                report.relocated += 1;
                continue;
            }
        }
        graph.remove_node_indexed(id, old_cell);
        if let Some(d) = delta.as_deref_mut() {
            d.removed_nodes.push(id);
        }
        report.removed += 1;
    }
    report
}
