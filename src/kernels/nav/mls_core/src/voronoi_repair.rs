use crate::adjacency::AdjacencySpec;
use crate::edges::{build_graph_with_wall_context, LocalWallSeed};
use crate::fast_grid::ColumnGrid;
use crate::{GraphConfig, RegionBounds, SurfaceCell, SurfaceGraph};

/// Build the ownership and predecessor graph for a repair window.
///
/// Existing boundary nodes are forced into the local graph so multi-source
/// Dijkstra keeps the ownership that enters the repair window. The graph
/// builder then recomputes predecessor corridors and boundary edges from the
/// updated surface cells using a clearance-padded wall-distance context.
#[allow(clippy::too_many_arguments)]
pub(crate) fn rebuild_window(
    cells: &[SurfaceCell],
    _window: RegionBounds,
    forced_nodes: &[SurfaceCell],
    wall_context_cells: Option<&[SurfaceCell]>,
    occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
    config: GraphConfig,
    adj_spec: Option<&AdjacencySpec>,
    wall_seed: Option<&LocalWallSeed<'_>>,
    surface_z: Option<&[f32]>,
    wall_context_z: Option<&[f32]>,
    metric_step_limit_m: f32,
    resolution: f64,
) -> (SurfaceGraph, Vec<f32>) {
    build_graph_with_wall_context(
        cells,
        config,
        forced_nodes,
        wall_context_cells,
        occupied_clearance,
        adj_spec,
        wall_seed,
        surface_z,
        wall_context_z,
        metric_step_limit_m,
        resolution,
    )
}
