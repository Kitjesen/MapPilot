use crate::edges::build_graph_with_wall_context;
use crate::fast_grid::ColumnGrid;
use crate::{GraphConfig, RegionBounds, SurfaceCell, SurfaceGraph};

/// Build the ownership and predecessor graph for a repair window.
///
/// Existing boundary nodes are forced into the local graph so multi-source
/// Dijkstra keeps the ownership that enters the repair window. The graph
/// builder then recomputes predecessor corridors and boundary edges from the
/// updated surface cells using a clearance-padded wall-distance context.
pub(crate) fn rebuild_window(
    cells: &[SurfaceCell],
    _window: RegionBounds,
    forced_nodes: &[SurfaceCell],
    wall_context_cells: &[SurfaceCell],
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
    config: GraphConfig,
) -> SurfaceGraph {
    build_graph_with_wall_context(
        cells,
        config,
        forced_nodes,
        Some(wall_context_cells),
        occupied_clearance,
    )
}
