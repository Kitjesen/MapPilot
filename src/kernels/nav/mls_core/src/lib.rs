//! Dependency-free multi-level surface and sparse graph core.
//!
//! The data model follows the useful ownership split from the DimOS MLS
//! planner. LingTu keeps map I/O and process ownership outside this crate.
//! Metric route checks consume explicit robot geometry and raw map evidence.

mod adjacency;
mod cache;
mod edges;
mod fast_grid;
mod ground_query;
mod nodes;
pub mod offline;
mod pcd;
pub mod planner;
mod query;
mod route_check;
pub mod session;
mod state;
mod surfaces;

#[cfg(test)]
mod tests;

pub use cache::CacheMeta;
pub use ground_query::{GroundQueryFailure, LtMlsGroundConfig};
pub use pcd::{MetricBounds, PcdError, PcdVoxelMap};
pub use query::{QueryError, QueryStage};
pub use route_check::{LtMlsMetricRegion, LtMlsPoint, LtMlsPose};
pub use state::PlannerState;
pub use surfaces::{extract_surfaces, extract_surfaces_with_free};

pub const LT_MLS_ABI_VERSION: u32 = 15;

pub const LT_MLS_QUERY_NONE: u32 = 0;
pub const LT_MLS_QUERY_GOAL_ATTACH: u32 = 1;
pub const LT_MLS_QUERY_START_ATTACH: u32 = 2;
pub const LT_MLS_QUERY_ENDPOINT_ATTACH: u32 = 3;
pub const LT_MLS_QUERY_EDGE_SEARCH: u32 = 4;
pub const LT_MLS_QUERY_BUDGET: u32 = 6;
pub const LT_MLS_QUERY_CANCELLED: u32 = 7;

/// An occupied or standable voxel expressed in integer map coordinates.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, Eq, Hash, Ord, PartialEq, PartialOrd)]
pub struct SurfaceCell {
    pub x: i32,
    pub y: i32,
    pub z: i32,
}

impl SurfaceCell {
    pub const fn new(x: i32, y: i32, z: i32) -> Self {
        Self { x, y, z }
    }

    #[inline(always)]
    pub(crate) fn dist_sq(self, other: Self) -> i64 {
        let dx = i64::from(self.x) - i64::from(other.x);
        let dy = i64::from(self.y) - i64::from(other.y);
        let dz = i64::from(self.z) - i64::from(other.z);
        dx * dx + dy * dy + dz * dz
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

impl SurfaceConfig {
    #[inline]
    pub(crate) fn effective_closing_passes(self) -> usize {
        if self.closing_radius_cells > 0.0 {
            self.closing_radius_cells.ceil() as usize
        } else {
            self.closing_passes as usize
        }
    }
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

impl GraphConfig {
    #[inline]
    pub(crate) fn effective_max_step(self) -> i32 {
        let link = self.max_link_cells.max(1);
        if self.max_step_cells > 0 {
            link.min(self.max_step_cells)
        } else {
            link
        }
    }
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
