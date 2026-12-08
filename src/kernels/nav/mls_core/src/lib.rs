//! Dependency-free multi-level surface and sparse graph core.
//!
//! The data model follows the useful ownership split from the DimOS MLS
//! planner. LingTu keeps map I/O and process ownership outside this crate.
//! Metric route checks consume explicit robot geometry and raw map evidence.

mod adjacency;
mod alt;
mod cache;
mod corridor;
mod edge_repair;
mod edges;
mod fast_grid;
mod ground_query;
mod node_relocation;
mod nodes;
mod pcd;
pub mod planner;
mod query;
mod route_check;
pub mod session;
pub mod smoothing;
mod stable_graph;
mod state;
mod surfaces;
pub mod verify;
mod voronoi_repair;

#[cfg(test)]
mod tests;

pub use cache::CacheMeta;
#[cfg(test)]
pub(crate) use edges::build_graph;
pub use ground_query::{GroundQueryFailure, LtMlsGroundConfig};
pub use pcd::{
    load_pcd_voxels_from_bytes, load_pcd_voxels_from_path, MetricBounds, PcdError, PcdVoxelMap,
};
pub use query::{QueryError, QueryStage};
pub use route_check::{LtMlsMetricConfig, LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
pub use stable_graph::{
    GraphRepairReport, IncrementalGraph, StableEdge, StableEdgeId, StableNode, StableNodeId,
};
#[cfg(test)]
pub(crate) use state::graph_cells;
pub use state::{build_artifact, update_region, PlannerState};
pub use surfaces::{extract_surfaces, extract_surfaces_with_free};

pub const LT_MLS_ABI_VERSION: u32 = 14;

pub const LT_MLS_QUERY_NONE: u32 = 0;
pub const LT_MLS_QUERY_GOAL_ATTACH: u32 = 1;
pub const LT_MLS_QUERY_START_ATTACH: u32 = 2;
pub const LT_MLS_QUERY_ENDPOINT_ATTACH: u32 = 3;
pub const LT_MLS_QUERY_EDGE_SEARCH: u32 = 4;
pub const LT_MLS_QUERY_ROUTE_GEOMETRY: u32 = 5;
pub const LT_MLS_QUERY_BUDGET: u32 = 6;
pub const LT_MLS_QUERY_CANCELLED: u32 = 7;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsCell {
    pub x: i32,
    pub y: i32,
    pub z: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsConfig {
    pub clearance_cells: i32,
    pub closing_passes: u32,
    pub closing_radius_cells: f32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsGraphConfig {
    pub node_spacing_cells: i32,
    pub max_link_cells: i32,
    pub wall_clearance_cells: i32,
    pub wall_buffer_cells: i32,
    pub wall_buffer_weight: f32,
    pub step_penalty_weight: f32,
    pub max_slope: f32,
    pub max_step_cells: i32,
    pub horizontal_hop_cells: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsSliceConfig {
    pub min_x: i32,
    pub min_y: i32,
    pub ref_z_cell: i32,
    pub low_z: i32,
    pub high_z: i32,
    pub rows: i32,
    pub cols: i32,
    pub resolution: f64,
    pub robot_radius: f64,
    pub expected_ground: f64,
    pub support_tolerance: f64,
    pub ground_support: u8,
    pub body_collision: u8,
}

/// An occupied or standable voxel expressed in integer map coordinates.
#[derive(Clone, Copy, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct SurfaceCell {
    pub x: i32,
    pub y: i32,
    pub z: i32,
}

impl SurfaceCell {
    pub const fn new(x: i32, y: i32, z: i32) -> Self {
        Self { x, y, z }
    }
}

/// Surface extraction and bounded hole-closing parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SurfaceConfig {
    /// Empty vertical cells required above a cell before it is standable.
    pub clearance_cells: i32,
    /// Horizontal radius used by bounded closing.
    pub closing_passes: u32,
    /// Exact closing radius in map cells. Zero uses `closing_passes`.
    pub closing_radius_cells: f32,
}

impl Default for SurfaceConfig {
    fn default() -> Self {
        Self {
            clearance_cells: 1,
            closing_passes: 0,
            closing_radius_cells: 0.0,
        }
    }
}

/// Output of multi-level surface extraction.
#[derive(Clone, Debug, Default, Eq, PartialEq)]
pub struct SurfaceMap {
    /// Cells supported directly by occupied voxel columns.
    pub observed: Vec<SurfaceCell>,
    /// Cells inferred by bounded per-height closing.
    pub inferred: Vec<SurfaceCell>,
}

/// Sparse node placement parameters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GraphConfig {
    /// Minimum 3-D distance between sparse nodes, in voxel cells.
    pub node_spacing_cells: i32,
    /// Maximum vertical difference accepted by a surface edge.
    pub max_link_cells: i32,
    /// Hard distance from a surface boundary before a node may be placed.
    pub wall_clearance_cells: i32,
    /// Width of the soft wall-cost band.
    pub wall_buffer_cells: i32,
    /// Cost multiplier at the hard-clearance boundary.
    pub wall_buffer_weight: f32,
    /// Additional cost per vertical cell on an edge.
    pub step_penalty_weight: f32,
    /// Maximum rise/run ratio for a surface edge. Zero leaves it unbounded.
    pub max_slope: f32,
    /// Maximum vertical difference in cells for a surface edge. Zero leaves it unbounded.
    pub max_step_cells: i32,
    /// Maximum horizontal hop used to represent a slope-limited connection.
    pub horizontal_hop_cells: i32,
}

impl Default for GraphConfig {
    fn default() -> Self {
        Self {
            node_spacing_cells: 1,
            max_link_cells: 4,
            wall_clearance_cells: 0,
            wall_buffer_cells: 0,
            wall_buffer_weight: 0.0,
            step_penalty_weight: 0.0,
            max_slope: 0.0,
            max_step_cells: 0,
            horizontal_hop_cells: 1,
        }
    }
}

/// A sparse graph node located on a surface cell.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Node {
    pub id: u32,
    pub cell: SurfaceCell,
}

/// A graph edge referencing a contiguous slice in [`SurfaceGraph::corridor_pool`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Edge {
    pub a: u32,
    pub b: u32,
    pub cost: f32,
    pub corridor_offset: u32,
    pub corridor_len: u32,
}

/// Prepared graph data. Collision and support admission remain external.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SurfaceGraph {
    pub nodes: Vec<Node>,
    pub edges: Vec<Edge>,
    pub corridor_pool: Vec<SurfaceCell>,
}

impl SurfaceGraph {
    #[inline]
    pub fn edge_corridor(&self, edge: &Edge) -> &[SurfaceCell] {
        let start = edge.corridor_offset as usize;
        let end = start + edge.corridor_len as usize;
        &self.corridor_pool[start..end]
    }
}

/// Surface and graph data that can be persisted or handed to an adapter.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PlannerArtifact {
    pub surface: SurfaceMap,
    pub graph: SurfaceGraph,
}

/// Inclusive integer-cell bounds for an offline or mapd region update.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct RegionBounds {
    pub min_x: i32,
    pub max_x: i32,
    pub min_y: i32,
    pub max_y: i32,
    pub min_z: i32,
    pub max_z: i32,
}

impl RegionBounds {
    pub const fn new(
        min_x: i32,
        max_x: i32,
        min_y: i32,
        max_y: i32,
        min_z: i32,
        max_z: i32,
    ) -> Self {
        Self {
            min_x,
            max_x,
            min_y,
            max_y,
            min_z,
            max_z,
        }
    }

    pub(crate) fn contains(self, cell: SurfaceCell) -> bool {
        cell.x >= self.min_x
            && cell.x <= self.max_x
            && cell.y >= self.min_y
            && cell.y <= self.max_y
            && cell.z >= self.min_z
            && cell.z <= self.max_z
    }

    pub(crate) fn expand(self, xy: i32, z: i32) -> Self {
        Self {
            min_x: self.min_x.saturating_sub(xy),
            max_x: self.max_x.saturating_add(xy),
            min_y: self.min_y.saturating_sub(xy),
            max_y: self.max_y.saturating_add(xy),
            min_z: self.min_z.saturating_sub(z),
            max_z: self.max_z.saturating_add(z),
        }
    }
}

/// Evidence returned by a region update.
///
/// Surface extraction and graph repair are bounded to the changed region plus
/// the configured halo. `graph_rebuilt_globally` is true only when the local
/// graph cannot be repaired while preserving a valid route graph.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct RegionUpdateReport {
    pub expanded_region: RegionBounds,
    pub replaced_occupied: usize,
    pub replaced_known_free: usize,
    pub surface_cells_rebuilt: usize,
    pub affected_nodes: usize,
    pub affected_edges: usize,
    pub preserved_nodes: usize,
    pub preserved_edges: usize,
    pub reused_nodes: usize,
    pub new_nodes: usize,
    pub removed_nodes: usize,
    pub reused_edges: usize,
    pub rebuilt_edges: usize,
    pub route_replan_required: bool,
    pub graph_rebuilt_globally: bool,
}
