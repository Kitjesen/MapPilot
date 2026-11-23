//! Dependency-free multi-level surface and sparse graph core.
//!
//! The data model follows the useful ownership split from the DimOS MLS
//! planner. LingTu keeps map I/O and process ownership outside this crate.
//! Metric route checks consume explicit robot geometry and raw map evidence.

use std::collections::{HashMap, HashSet, VecDeque};

mod adjacency;
mod cache;
mod corridor;
mod edge_repair;
mod edges;
mod fast_grid;
mod ground_query;
mod node_relocation;
mod nodes;
mod pcd;
mod query;
mod route_check;
mod stable_graph;
mod surfaces;
mod voronoi_repair;

pub use cache::CacheMeta;
pub(crate) use edges::build_graph;
pub use ground_query::{GroundQueryFailure, LtMlsGroundConfig};
pub use pcd::{
    load_pcd_voxels_from_bytes, load_pcd_voxels_from_path, MetricBounds, PcdError, PcdVoxelMap,
};
pub use query::{QueryError, QueryStage};
pub use route_check::{
    LtMlsCancelCheck, LtMlsMetricConfig, LtMlsMetricRegion, LtMlsPoint, LtMlsPose,
};
pub use stable_graph::{
    GraphRepairReport, IncrementalGraph, StableEdge, StableEdgeId, StableNode, StableNodeId,
};
pub use surfaces::{extract_surfaces, extract_surfaces_with_free};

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

    fn contains(self, cell: SurfaceCell) -> bool {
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

/// Persistent Rust-side planner state for map updates.
///
/// Product and mapd adapters can own this value across queries. It keeps the
/// source evidence beside the prepared artifact so an update cannot silently
/// rebuild from a different occupied/free snapshot.
pub struct PlannerState {
    occupied: Vec<SurfaceCell>,
    known_free: Vec<SurfaceCell>,
    surface_config: SurfaceConfig,
    graph_config: GraphConfig,
    artifact: PlannerArtifact,
    incremental_graph: Option<IncrementalGraph>,
    surface_source: bool,
    bounds: Option<MetricBounds>,
    resolution: Option<f64>,
    query_surface: std::sync::OnceLock<query::Surface>,
    geometry_index: std::sync::OnceLock<route_check::Index>,
}

impl PlannerState {
    fn from_sorted_evidence(
        occupied: Vec<SurfaceCell>,
        known_free: Vec<SurfaceCell>,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
        resolution: Option<f64>,
        bounds: Option<MetricBounds>,
    ) -> Self {
        let (surface, occupied_grid) =
            surfaces::extract_surfaces_from_sorted(&occupied, &[], surface_config);
        let all_cells = graph_cells(&surface);
        let (graph, cache) = edges::build_graph_with_cache_occupied(
            &all_cells,
            graph_config,
            &[],
            Some((&occupied_grid, surface_config.clearance_cells)),
        );
        let surface_grid = std::sync::Arc::clone(&cache.columns);
        let built_query = query::Surface::from_built(cache, &graph, graph_config, true);
        let built_index = route_check::Index::from_grids(occupied_grid, surface_grid);
        let query_surface = std::sync::OnceLock::new();
        let _ = query_surface.set(built_query);
        let geometry_index = std::sync::OnceLock::new();
        let _ = geometry_index.set(built_index);
        Self {
            occupied,
            known_free,
            surface_config,
            graph_config,
            artifact: PlannerArtifact { surface, graph },
            incremental_graph: None,
            surface_source: false,
            bounds,
            resolution,
            query_surface,
            geometry_index,
        }
    }

    pub fn new(
        mut occupied: Vec<SurfaceCell>,
        mut known_free: Vec<SurfaceCell>,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
    ) -> Self {
        occupied.sort_unstable();
        occupied.dedup();
        known_free.sort_unstable();
        known_free.dedup();
        Self::from_sorted_evidence(occupied, known_free, surface_config, graph_config, None, None)
    }

    /// Build a complete planner state directly from PCD bytes without OctoMap.
    pub fn from_pcd_bytes(
        bytes: &[u8],
        resolution: f64,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
    ) -> Result<Self, PcdError> {
        let voxel_map = pcd::load_pcd_voxels_from_bytes(bytes, resolution)?;
        let bounds = (voxel_map.point_count > 0).then_some(voxel_map.bounds);
        // `load_pcd_voxels_from_bytes` returns strictly sorted unique cells.
        Ok(Self::from_sorted_evidence(
            voxel_map.occupied,
            Vec::new(),
            surface_config,
            graph_config,
            Some(resolution),
            bounds,
        ))
    }

    /// Build a complete planner state directly from a `map.pcd` file on disk.
    pub fn from_pcd_path(
        path: impl AsRef<std::path::Path>,
        resolution: f64,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
    ) -> Result<Self, PcdError> {
        let bytes = std::fs::read(path.as_ref())
            .map_err(|e| PcdError(format!("failed to read PCD {:?}: {e}", path.as_ref())))?;
        Self::from_pcd_bytes(&bytes, resolution, surface_config, graph_config)
    }

    /// Metric bounds of the finite points when constructed from a PCD source.
    pub fn bounds(&self) -> Option<MetricBounds> {
        self.bounds
    }

    /// Voxel resolution in meters when constructed from a PCD source.
    pub fn resolution(&self) -> Option<f64> {
        self.resolution
    }

    /// Plan a ground-hugging route outputting exact floor-top `ground_z` poses.
    ///
    /// Both `no_go` regions and `NavFsm` temporary blockage boxes are supplied
    /// together via `blocked_regions` without rebuilding the map or graph.
    pub fn query_ground(
        &self,
        start: LtMlsPose,
        goal: LtMlsPose,
        config: LtMlsGroundConfig,
        blocked_regions: &[LtMlsMetricRegion],
        cancel: impl FnMut() -> bool,
    ) -> Result<Vec<LtMlsPose>, GroundQueryFailure> {
        ground_query::query_ground(self, start, goal, config, blocked_regions, cancel)
    }

    /// Prepare a graph from an already extracted surface map.
    ///
    /// The native adapter owns OctoMap extraction. This constructor keeps the
    /// Rust graph authoritative without re-interpreting the same voxels with a
    /// second surface extractor.
    pub fn from_surface(
        observed: Vec<SurfaceCell>,
        inferred: Vec<SurfaceCell>,
        graph_config: GraphConfig,
    ) -> Self {
        let mut surface = SurfaceMap { observed, inferred };
        surface.observed.sort_unstable();
        surface.observed.dedup();
        surface.inferred.sort_unstable();
        surface.inferred.dedup();
        let cells = graph_cells(&surface);
        let (graph, cache) = edges::build_graph_with_cache(&cells, graph_config, &[]);
        let built_query = query::Surface::from_built(cache, &graph, graph_config, true);
        let query_surface = std::sync::OnceLock::new();
        let _ = query_surface.set(built_query);
        Self {
            occupied: Vec::new(),
            known_free: Vec::new(),
            surface_config: SurfaceConfig::default(),
            graph_config,
            artifact: PlannerArtifact { surface, graph },
            incremental_graph: None,
            surface_source: true,
            bounds: None,
            resolution: None,
            query_surface,
            geometry_index: std::sync::OnceLock::new(),
        }
    }

    fn from_graph(
        observed: Vec<SurfaceCell>,
        inferred: Vec<SurfaceCell>,
        graph: SurfaceGraph,
        graph_config: GraphConfig,
    ) -> Self {
        let mut surface = SurfaceMap { observed, inferred };
        surface.observed.sort_unstable();
        surface.observed.dedup();
        surface.inferred.sort_unstable();
        surface.inferred.dedup();
        Self {
            occupied: Vec::new(),
            known_free: Vec::new(),
            surface_config: SurfaceConfig::default(),
            graph_config,
            artifact: PlannerArtifact { surface, graph },
            incremental_graph: None,
            surface_source: true,
            bounds: None,
            resolution: None,
            query_surface: std::sync::OnceLock::new(),
            geometry_index: std::sync::OnceLock::new(),
        }
    }

    pub fn artifact(&self) -> &PlannerArtifact {
        &self.artifact
    }

    pub fn occupied(&self) -> &[SurfaceCell] {
        &self.occupied
    }

    pub fn known_free(&self) -> &[SurfaceCell] {
        &self.known_free
    }

    pub fn set_geometry(
        &mut self,
        mut occupied: Vec<SurfaceCell>,
        mut known_free: Vec<SurfaceCell>,
        surface_config: SurfaceConfig,
    ) {
        occupied.sort_unstable();
        occupied.dedup();
        known_free.sort_unstable();
        known_free.dedup();
        self.occupied = occupied;
        self.known_free = known_free;
        self.surface_config = surface_config;
        self.surface_source = false;
        self.query_surface.take();
        self.geometry_index.take();
    }

    /// Replace occupied/free source evidence. Extracted-surface artifacts reject source updates.
    pub fn update_region(
        &mut self,
        region: RegionBounds,
        replacement_occupied: &[SurfaceCell],
        replacement_known_free: &[SurfaceCell],
    ) -> Result<RegionUpdateReport, &'static str> {
        if self.surface_source {
            return Err("source updates require an occupied/free artifact");
        }
        self.query_surface.take();
        self.geometry_index.take();
        let incremental_graph = self.incremental_graph.get_or_insert_with(|| {
            IncrementalGraph::from_graph(&graph_cells(&self.artifact.surface), &self.artifact.graph)
        });
        Ok(update_region(
            &mut self.artifact,
            &mut self.occupied,
            &mut self.known_free,
            region,
            replacement_occupied,
            replacement_known_free,
            self.surface_config,
            self.graph_config,
            incremental_graph,
        ))
    }
}

/// Build the complete static artifact from occupied voxels.
///
/// Grazing rays mark sampled floor free; as in DimOS, free evidence does not
/// veto surface closing. It stays in the planner state for map updates.
pub fn build_artifact(
    occupied: &[SurfaceCell],
    surface_config: SurfaceConfig,
    graph_config: GraphConfig,
) -> PlannerArtifact {
    let surface = surfaces::extract_surfaces(occupied, surface_config);
    let mut graph_cells = surface.observed.clone();
    graph_cells.extend_from_slice(&surface.inferred);
    let graph = edges::build_graph(&graph_cells, graph_config);
    PlannerArtifact { surface, graph }
}

fn graph_cells(surface: &SurfaceMap) -> Vec<SurfaceCell> {
    let mut cells = surface.observed.clone();
    cells.extend_from_slice(&surface.inferred);
    cells
}

/// Apply one bounded source-map update and preserve stable node IDs where the
/// rebuilt graph still contains the same surface cell.
///
/// Surface extraction and graph repair are bounded to the changed region plus
/// the configured closing/clearance halo. The stable graph owns node and edge
/// identity across the update.
pub fn update_region(
    artifact: &mut PlannerArtifact,
    occupied: &mut Vec<SurfaceCell>,
    known_free: &mut Vec<SurfaceCell>,
    region: RegionBounds,
    replacement_occupied: &[SurfaceCell],
    replacement_known_free: &[SurfaceCell],
    surface_config: SurfaceConfig,
    graph_config: GraphConfig,
    incremental_graph: &mut IncrementalGraph,
) -> RegionUpdateReport {
    debug_assert!(replacement_occupied
        .iter()
        .all(|cell| region.contains(*cell)));
    debug_assert!(replacement_known_free
        .iter()
        .all(|cell| region.contains(*cell)));

    occupied.retain(|cell| !region.contains(*cell));
    occupied.extend_from_slice(replacement_occupied);
    occupied.sort_unstable();
    occupied.dedup();
    known_free.retain(|cell| !region.contains(*cell));
    known_free.extend_from_slice(replacement_known_free);
    known_free.sort_unstable();
    known_free.dedup();

    let closing = if surface_config.closing_radius_cells > 0.0 {
        surface_config.closing_radius_cells.ceil() as i32
    } else {
        surface_config.closing_passes as i32
    };
    // Closing reads through dilation and erosion; support reads a three-cell neighbourhood.
    let halo = if closing > 0 {
        closing.saturating_mul(2).max(3)
    } else {
        0
    };
    let mut expanded = region.expand(halo.saturating_add(1), 0);
    // Keep complete columns so a cropped wall cannot acquire an artificial top surface.
    for cell in occupied
        .iter()
        .chain(known_free.iter())
        .chain(&artifact.surface.observed)
        .chain(&artifact.surface.inferred)
    {
        expanded.min_z = expanded.min_z.min(cell.z);
        expanded.max_z = expanded.max_z.max(cell.z);
    }
    let context = expanded.expand(halo, 0);
    let local_occupied: Vec<_> = occupied
        .iter()
        .copied()
        .filter(|cell| context.contains(*cell))
        .collect();
    let local_surface = surfaces::extract_surfaces(&local_occupied, surface_config);
    let local_surface_cells = local_surface.observed.len() + local_surface.inferred.len();
    let old_node_cells: HashMap<u32, SurfaceCell> = artifact
        .graph
        .nodes
        .iter()
        .map(|node| (node.id, node.cell))
        .collect();
    let affected_nodes = old_node_cells
        .values()
        .filter(|cell| expanded.contains(**cell))
        .count();
    let affected_edges = artifact
        .graph
        .edges
        .iter()
        .filter(|edge| {
            old_node_cells
                .get(&edge.a)
                .is_some_and(|cell| expanded.contains(*cell))
                || old_node_cells
                    .get(&edge.b)
                    .is_some_and(|cell| expanded.contains(*cell))
                || artifact
                    .graph
                    .edge_corridor(edge)
                    .iter()
                    .any(|cell| expanded.contains(*cell))
        })
        .count();
    let preserved_nodes = artifact.graph.nodes.len().saturating_sub(affected_nodes);
    let preserved_edges = artifact.graph.edges.len().saturating_sub(affected_edges);
    let mut observed: Vec<_> = artifact
        .surface
        .observed
        .iter()
        .copied()
        .filter(|cell| !expanded.contains(*cell))
        .collect();
    observed.extend(
        local_surface
            .observed
            .into_iter()
            .filter(|cell| expanded.contains(*cell)),
    );
    observed.sort_unstable();
    observed.dedup();
    let mut inferred: Vec<_> = artifact
        .surface
        .inferred
        .iter()
        .copied()
        .filter(|cell| !expanded.contains(*cell))
        .collect();
    inferred.extend(
        local_surface
            .inferred
            .into_iter()
            .filter(|cell| expanded.contains(*cell)),
    );
    inferred.sort_unstable();
    inferred.dedup();
    artifact.surface = SurfaceMap { observed, inferred };

    let old_node_count = artifact.graph.nodes.len();
    let graph_cells = graph_cells(&artifact.surface);
    let graph_report = incremental_graph.update(&graph_cells, expanded, graph_config);
    artifact.graph = incremental_graph.to_surface_graph();
    RegionUpdateReport {
        expanded_region: expanded,
        replaced_occupied: replacement_occupied.len(),
        replaced_known_free: replacement_known_free.len(),
        surface_cells_rebuilt: local_surface_cells,
        affected_nodes,
        affected_edges,
        preserved_nodes,
        preserved_edges,
        reused_nodes: old_node_count.saturating_sub(graph_report.removed_nodes),
        new_nodes: graph_report.added_nodes,
        removed_nodes: graph_report.removed_nodes,
        reused_edges: graph_report.reused_edges,
        rebuilt_edges: graph_report.rebuilt_edges,
        route_replan_required: affected_nodes > 0 || affected_edges > 0,
        graph_rebuilt_globally: graph_report.global_fallback,
    }
}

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
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsGraphNode {
    pub id: u32,
    pub x: i32,
    pub y: i32,
    pub z: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsGraphEdge {
    /// Stable identity derived from the unordered endpoint pair.
    pub id: u64,
    pub from: u32,
    pub to: u32,
    pub cost: f32,
    pub corridor_offset: u64,
    pub corridor_len: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsGraphOutput {
    pub nodes_ptr: *mut LtMlsGraphNode,
    pub nodes_len: u64,
    pub nodes_cap: u64,
    pub edges_ptr: *mut LtMlsGraphEdge,
    pub edges_len: u64,
    pub edges_cap: u64,
    pub corridor_ptr: *mut LtMlsCell,
    pub corridor_len: u64,
    pub corridor_cap: u64,
}

impl Default for LtMlsGraphOutput {
    fn default() -> Self {
        Self {
            nodes_ptr: std::ptr::null_mut(),
            nodes_len: 0,
            nodes_cap: 0,
            edges_ptr: std::ptr::null_mut(),
            edges_len: 0,
            edges_cap: 0,
            corridor_ptr: std::ptr::null_mut(),
            corridor_len: 0,
            corridor_cap: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsGraphSummary {
    pub node_count: u64,
    pub edge_count: u64,
    pub component_count: u64,
    pub corridor_cells: u64,
    pub max_corridor_cells: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsArtifactSummary {
    pub revision: u64,
    pub observed_surface_count: u64,
    pub inferred_surface_count: u64,
    pub node_count: u64,
    pub edge_count: u64,
    pub component_count: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsRegion {
    pub min_x: i32,
    pub max_x: i32,
    pub min_y: i32,
    pub max_y: i32,
    pub min_z: i32,
    pub max_z: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtMlsUpdateReport {
    pub revision: u64,
    pub surface_cells_rebuilt: u64,
    pub affected_nodes: u64,
    pub affected_edges: u64,
    pub preserved_nodes: u64,
    pub preserved_edges: u64,
    pub reused_nodes: u64,
    pub new_nodes: u64,
    pub removed_nodes: u64,
    pub reused_edges: u64,
    pub rebuilt_edges: u64,
    pub route_replan_required: u8,
    pub graph_rebuilt_globally: u8,
}

#[repr(C)]
#[allow(dead_code)]
pub struct LtMlsArtifactHandle {
    state: PlannerState,
    revision: u64,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsBuffer {
    pub ptr: *mut LtMlsCell,
    pub len: u64,
    pub cap: u64,
}

impl Default for LtMlsBuffer {
    fn default() -> Self {
        Self {
            ptr: std::ptr::null_mut(),
            len: 0,
            cap: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsPoseBuffer {
    pub ptr: *mut LtMlsPose,
    pub len: u64,
    pub cap: u64,
    pub failure_stage: u32,
    pub failure_segment: i32,
    pub failure_cell: LtMlsCell,
}

impl Default for LtMlsPoseBuffer {
    fn default() -> Self {
        Self {
            ptr: std::ptr::null_mut(),
            len: 0,
            cap: 0,
            failure_stage: 0,
            failure_segment: 0,
            failure_cell: LtMlsCell::default(),
        }
    }
}

pub const LT_MLS_QUERY_NONE: u32 = 0;
pub const LT_MLS_QUERY_GOAL_ATTACH: u32 = 1;
pub const LT_MLS_QUERY_START_ATTACH: u32 = 2;
pub const LT_MLS_QUERY_ENDPOINT_ATTACH: u32 = 3;
pub const LT_MLS_QUERY_EDGE_SEARCH: u32 = 4;
pub const LT_MLS_QUERY_ROUTE_GEOMETRY: u32 = 5;
pub const LT_MLS_QUERY_BUDGET: u32 = 6;
pub const LT_MLS_QUERY_CANCELLED: u32 = 7;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtMlsCacheMeta {
    pub map_id: *const std::ffi::c_char,
    pub content_epoch: i64,
    pub frame_id: *const std::ffi::c_char,
    pub source_file_size: u64,
    pub source_mtime_ns: i64,
    pub profile: *const f64,
    pub profile_len: u64,
}

pub const LT_MLS_ABI_VERSION: u32 = 13;

#[no_mangle]
pub extern "C" fn lt_mls_abi_version() -> u32 {
    LT_MLS_ABI_VERSION
}

fn put_buffer(cells: Vec<SurfaceCell>, output: &mut LtMlsBuffer) -> Result<(), ()> {
    let converted: Vec<LtMlsCell> = cells
        .into_iter()
        .map(|cell| LtMlsCell {
            x: cell.x,
            y: cell.y,
            z: cell.z,
        })
        .collect();
    let len = u64::try_from(converted.len()).map_err(|_| ())?;
    let cap = u64::try_from(converted.capacity()).map_err(|_| ())?;
    output.ptr = converted.as_ptr() as *mut LtMlsCell;
    output.len = len;
    output.cap = cap;
    std::mem::forget(converted);
    Ok(())
}

fn put_raw<T>(values: Vec<T>, ptr: &mut *mut T, len: &mut u64, cap: &mut u64) -> Result<(), ()> {
    *len = u64::try_from(values.len()).map_err(|_| ())?;
    *cap = u64::try_from(values.capacity()).map_err(|_| ())?;
    *ptr = values.as_ptr() as *mut T;
    std::mem::forget(values);
    Ok(())
}

fn graph_output(graph: SurfaceGraph, output: &mut LtMlsGraphOutput) -> Result<(), ()> {
    let SurfaceGraph {
        nodes: graph_nodes,
        edges: graph_edges,
        corridor_pool,
    } = graph;
    let nodes: Vec<LtMlsGraphNode> = graph_nodes
        .into_iter()
        .map(|node| LtMlsGraphNode {
            id: node.id,
            x: node.cell.x,
            y: node.cell.y,
            z: node.cell.z,
        })
        .collect();
    let mut corridor = Vec::with_capacity(corridor_pool.len());
    let mut edges = Vec::with_capacity(graph_edges.len());
    for edge in graph_edges {
        let offset = u64::try_from(corridor.len()).map_err(|_| ())?;
        let start = edge.corridor_offset as usize;
        let end = start + edge.corridor_len as usize;
        corridor.extend(corridor_pool[start..end].iter().map(|cell| LtMlsCell {
            x: cell.x,
            y: cell.y,
            z: cell.z,
        }));
        let length = u64::try_from(corridor.len()).map_err(|_| ())? - offset;
        edges.push(LtMlsGraphEdge {
            id: crate::stable_graph::edge_id(edge.a, edge.b),
            from: edge.a,
            to: edge.b,
            cost: edge.cost,
            corridor_offset: offset,
            corridor_len: length,
        });
    }
    put_raw(
        nodes,
        &mut output.nodes_ptr,
        &mut output.nodes_len,
        &mut output.nodes_cap,
    )?;
    if put_raw(
        edges,
        &mut output.edges_ptr,
        &mut output.edges_len,
        &mut output.edges_cap,
    )
    .is_err()
    {
        unsafe { lt_mls_free_graph(output) };
        return Err(());
    }
    if put_raw(
        corridor,
        &mut output.corridor_ptr,
        &mut output.corridor_len,
        &mut output.corridor_cap,
    )
    .is_err()
    {
        unsafe { lt_mls_free_graph(output) };
        return Err(());
    }
    Ok(())
}

#[allow(dead_code)]
fn graph_component_count(graph: &SurfaceGraph) -> usize {
    let mut adjacency = vec![Vec::<usize>::new(); graph.nodes.len()];
    let indices: HashMap<u32, usize> = graph
        .nodes
        .iter()
        .enumerate()
        .map(|(index, node)| (node.id, index))
        .collect();
    for edge in &graph.edges {
        let Some(&a) = indices.get(&edge.a) else {
            continue;
        };
        let Some(&b) = indices.get(&edge.b) else {
            continue;
        };
        adjacency[a].push(b);
        adjacency[b].push(a);
    }
    let mut visited = vec![false; graph.nodes.len()];
    let mut components = 0;
    for seed in 0..graph.nodes.len() {
        if visited[seed] {
            continue;
        }
        components += 1;
        let mut queue = VecDeque::from([seed]);
        visited[seed] = true;
        while let Some(node) = queue.pop_front() {
            for &next in &adjacency[node] {
                if !visited[next] {
                    visited[next] = true;
                    queue.push_back(next);
                }
            }
        }
    }
    components
}

#[cfg(test)]
fn graph_route(
    graph: &SurfaceGraph,
    start: SurfaceCell,
    goal: SurfaceCell,
) -> Option<Vec<SurfaceCell>> {
    graph_route_limited(graph, start, goal, None, None)
}

#[cfg(test)]
fn graph_route_limited(
    graph: &SurfaceGraph,
    start: SurfaceCell,
    goal: SurfaceCell,
    max_snap_cells: Option<i32>,
    max_iterations: Option<usize>,
) -> Option<Vec<SurfaceCell>> {
    graph_route_limited_avoiding(graph, start, goal, max_snap_cells, max_iterations, &[])
}

#[cfg(test)]
fn graph_route_limited_avoiding(
    graph: &SurfaceGraph,
    start: SurfaceCell,
    goal: SurfaceCell,
    max_snap_cells: Option<i32>,
    max_iterations: Option<usize>,
    blocked_cells: &[SurfaceCell],
) -> Option<Vec<SurfaceCell>> {
    graph_route_limited_avoiding_with_config(
        graph,
        start,
        goal,
        max_snap_cells,
        max_iterations,
        blocked_cells,
        GraphConfig::default(),
    )
}

#[cfg(test)]
fn graph_route_limited_avoiding_with_config(
    graph: &SurfaceGraph,
    start: SurfaceCell,
    goal: SurfaceCell,
    max_snap_cells: Option<i32>,
    max_iterations: Option<usize>,
    blocked_cells: &[SurfaceCell],
    config: GraphConfig,
) -> Option<Vec<SurfaceCell>> {
    let mut cells = graph.nodes.iter().map(|node| node.cell).collect::<Vec<_>>();
    cells.extend(
        graph
            .edges
            .iter()
            .flat_map(|edge| graph.edge_corridor(edge).iter())
            .copied(),
    );
    let state = PlannerState::from_graph(cells, Vec::new(), graph.clone(), config);
    let blocked = blocked_cells.iter().copied().collect::<HashSet<_>>();
    let mut path = query::plan(
        &state,
        start,
        goal,
        max_snap_cells.unwrap_or(i32::MAX),
        max_iterations.unwrap_or(usize::MAX),
        false,
        |from, to, kind| {
            if kind == 3 {
                return 1;
            }
            if blocked.contains(&from) || blocked.contains(&to) {
                return 0;
            }
            if kind != 0 && from.x == to.x && from.y == to.y && from.z != to.z {
                return 0;
            }
            if kind != 0 {
                let rise = (to.z - from.z).unsigned_abs() as f32;
                let run = ((to.x - from.x) as f32).hypot((to.y - from.y) as f32);
                if config.max_step_cells > 0 && rise > config.max_step_cells as f32 {
                    return 0;
                }
                if config.max_slope > 0.0 && rise > config.max_slope * run {
                    return 0;
                }
            }
            1
        },
    )
    .ok()?;
    if path.first() != Some(&start) {
        path.insert(0, start);
    }
    if path.last() != Some(&goal) {
        path.push(goal);
    }
    Some(path)
}

unsafe fn read_cells(ptr: *const LtMlsCell, len: u64) -> Result<Vec<SurfaceCell>, i32> {
    if len > 0 && ptr.is_null() {
        return Err(-1);
    }
    let len = usize::try_from(len).map_err(|_| -3)?;
    if len == 0 {
        return Ok(Vec::new());
    }
    Ok(std::slice::from_raw_parts(ptr, len)
        .iter()
        .map(|cell| SurfaceCell::new(cell.x, cell.y, cell.z))
        .collect())
}

unsafe fn read_graph(
    nodes: *const LtMlsGraphNode,
    nodes_len: u64,
    edges: *const LtMlsGraphEdge,
    edges_len: u64,
    corridor: *const LtMlsCell,
    corridor_len: u64,
) -> Result<SurfaceGraph, i32> {
    if (nodes_len > 0 && nodes.is_null())
        || (edges_len > 0 && edges.is_null())
        || (corridor_len > 0 && corridor.is_null())
    {
        return Err(-1);
    }
    let nodes_len = usize::try_from(nodes_len).map_err(|_| -3)?;
    let edges_len = usize::try_from(edges_len).map_err(|_| -3)?;
    let corridor_len = usize::try_from(corridor_len).map_err(|_| -3)?;
    let mut node_ids = std::collections::HashSet::with_capacity(nodes_len);
    let mut graph_nodes = Vec::with_capacity(nodes_len);
    let node_values = if nodes_len == 0 {
        &[][..]
    } else {
        std::slice::from_raw_parts(nodes, nodes_len)
    };
    for node in node_values {
        if !node_ids.insert(node.id) {
            return Err(-2);
        }
        graph_nodes.push(Node {
            id: node.id,
            cell: SurfaceCell::new(node.x, node.y, node.z),
        });
    }
    let node_ids = node_ids;
    let corridor_values = if corridor_len == 0 {
        &[][..]
    } else {
        std::slice::from_raw_parts(corridor, corridor_len)
    };
    let mut graph_edges = Vec::with_capacity(edges_len);
    let mut corridor_pool = Vec::with_capacity(corridor_values.len());
    let edge_values = if edges_len == 0 {
        &[][..]
    } else {
        std::slice::from_raw_parts(edges, edges_len)
    };
    for edge in edge_values {
        let end = edge
            .corridor_offset
            .checked_add(edge.corridor_len)
            .ok_or(-2)?;
        let end = usize::try_from(end).map_err(|_| -3)?;
        let start = usize::try_from(edge.corridor_offset).map_err(|_| -3)?;
        if end > corridor_values.len()
            || start >= end
            || edge.from == edge.to
            || !node_ids.contains(&edge.from)
            || !node_ids.contains(&edge.to)
            || !edge.cost.is_finite()
            || edge.cost <= 0.0
        {
            return Err(-2);
        }
        let expected_id = crate::stable_graph::edge_id(edge.from, edge.to);
        if edge.id != 0 && edge.id != expected_id {
            return Err(-2);
        }
        let pool_offset = u32::try_from(corridor_pool.len()).map_err(|_| -3)?;
        let pool_len = u32::try_from(end - start).map_err(|_| -3)?;
        corridor_pool.extend(
            corridor_values[start..end]
                .iter()
                .map(|cell| SurfaceCell::new(cell.x, cell.y, cell.z)),
        );
        graph_edges.push(Edge {
            a: edge.from,
            b: edge.to,
            cost: edge.cost,
            corridor_offset: pool_offset,
            corridor_len: pool_len,
        });
    }
    Ok(SurfaceGraph {
        nodes: graph_nodes,
        edges: graph_edges,
        corridor_pool,
    })
}

fn region_from_ffi(region: LtMlsRegion) -> RegionBounds {
    RegionBounds::new(
        region.min_x,
        region.max_x,
        region.min_y,
        region.max_y,
        region.min_z,
        region.max_z,
    )
}

#[no_mangle]
/// # Safety
///
/// All input buffers must point to readable cells for the duration of the call.
/// `out` must be a valid writable handle pointer and is initialized on success.
pub unsafe extern "C" fn lt_mls_artifact_create(
    occupied: *const LtMlsCell,
    occupied_len: u64,
    known_free: *const LtMlsCell,
    known_free_len: u64,
    surface_config: *const LtMlsConfig,
    graph_config: *const LtMlsGraphConfig,
    revision: u64,
    out: *mut *mut LtMlsArtifactHandle,
) -> i32 {
    if surface_config.is_null() || graph_config.is_null() || out.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let occupied = read_cells(occupied, occupied_len)?;
        let known_free = read_cells(known_free, known_free_len)?;
        let surface_config = *surface_config;
        let graph_config = *graph_config;
        if surface_config.clearance_cells < 0
            || !surface_config.closing_radius_cells.is_finite()
            || surface_config.closing_radius_cells < 0.0
            || graph_config.node_spacing_cells < 1
            || graph_config.max_link_cells < 1
        {
            return Err(-2);
        }
        let state = PlannerState::new(
            occupied,
            known_free,
            SurfaceConfig {
                clearance_cells: surface_config.clearance_cells,
                closing_passes: surface_config.closing_passes,
                closing_radius_cells: surface_config.closing_radius_cells,
            },
            GraphConfig {
                node_spacing_cells: graph_config.node_spacing_cells,
                max_link_cells: graph_config.max_link_cells,
                wall_clearance_cells: graph_config.wall_clearance_cells,
                wall_buffer_cells: graph_config.wall_buffer_cells,
                wall_buffer_weight: graph_config.wall_buffer_weight,
                step_penalty_weight: graph_config.step_penalty_weight,
                max_slope: graph_config.max_slope,
                max_step_cells: graph_config.max_step_cells,
                horizontal_hop_cells: graph_config.horizontal_hop_cells,
            },
        );
        *out = Box::into_raw(Box::new(LtMlsArtifactHandle { state, revision }));
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `observed` and `inferred` must point to readable cells for the duration of
/// the call. `graph_config` and `out` must be valid writable/readable pointers.
pub unsafe extern "C" fn lt_mls_artifact_create_from_surface(
    observed: *const LtMlsCell,
    observed_len: u64,
    inferred: *const LtMlsCell,
    inferred_len: u64,
    graph_config: *const LtMlsGraphConfig,
    revision: u64,
    out: *mut *mut LtMlsArtifactHandle,
) -> i32 {
    if graph_config.is_null() || out.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let observed = read_cells(observed, observed_len)?;
        let inferred = read_cells(inferred, inferred_len)?;
        let graph_config = *graph_config;
        if graph_config.node_spacing_cells < 1 || graph_config.max_link_cells < 1 {
            return Err(-2);
        }
        let state = PlannerState::from_surface(
            observed,
            inferred,
            GraphConfig {
                node_spacing_cells: graph_config.node_spacing_cells,
                max_link_cells: graph_config.max_link_cells,
                wall_clearance_cells: graph_config.wall_clearance_cells,
                wall_buffer_cells: graph_config.wall_buffer_cells,
                wall_buffer_weight: graph_config.wall_buffer_weight,
                step_penalty_weight: graph_config.step_penalty_weight,
                max_slope: graph_config.max_slope,
                max_step_cells: graph_config.max_step_cells,
                horizontal_hop_cells: graph_config.horizontal_hop_cells,
            },
        );
        *out = Box::into_raw(Box::new(LtMlsArtifactHandle { state, revision }));
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// All input buffers must remain readable for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_create_from_graph(
    observed: *const LtMlsCell,
    observed_len: u64,
    inferred: *const LtMlsCell,
    inferred_len: u64,
    nodes: *const LtMlsGraphNode,
    nodes_len: u64,
    edges: *const LtMlsGraphEdge,
    edges_len: u64,
    corridor: *const LtMlsCell,
    corridor_len: u64,
    graph_config: *const LtMlsGraphConfig,
    revision: u64,
    out: *mut *mut LtMlsArtifactHandle,
) -> i32 {
    if graph_config.is_null() || out.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let observed = read_cells(observed, observed_len)?;
        let inferred = read_cells(inferred, inferred_len)?;
        let graph = read_graph(nodes, nodes_len, edges, edges_len, corridor, corridor_len)?;
        let graph_config = *graph_config;
        if graph_config.node_spacing_cells < 1 || graph_config.max_link_cells < 1 {
            return Err(-2);
        }
        let graph_config = GraphConfig {
            node_spacing_cells: graph_config.node_spacing_cells,
            max_link_cells: graph_config.max_link_cells,
            wall_clearance_cells: graph_config.wall_clearance_cells,
            wall_buffer_cells: graph_config.wall_buffer_cells,
            wall_buffer_weight: graph_config.wall_buffer_weight,
            step_penalty_weight: graph_config.step_penalty_weight,
            max_slope: graph_config.max_slope,
            max_step_cells: graph_config.max_step_cells,
            horizontal_hop_cells: graph_config.horizontal_hop_cells,
        };
        let state = PlannerState::from_graph(observed, inferred, graph, graph_config);
        *out = Box::into_raw(Box::new(LtMlsArtifactHandle { state, revision }));
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` must be null or a handle returned by `lt_mls_artifact_create` that
/// has not already been freed.
pub unsafe extern "C" fn lt_mls_artifact_free(handle: *mut LtMlsArtifactHandle) {
    if !handle.is_null() {
        drop(Box::from_raw(handle));
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` and `summary` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_summary(
    handle: *const LtMlsArtifactHandle,
    summary: *mut LtMlsArtifactSummary,
) -> i32 {
    if handle.is_null() || summary.is_null() {
        return -1;
    }
    let handle = &*handle;
    let artifact = handle.state.artifact();
    *summary = LtMlsArtifactSummary {
        revision: handle.revision,
        observed_surface_count: artifact.surface.observed.len() as u64,
        inferred_surface_count: artifact.surface.inferred.len() as u64,
        node_count: artifact.graph.nodes.len() as u64,
        edge_count: artifact.graph.edges.len() as u64,
        component_count: graph_component_count(&artifact.graph) as u64,
    };
    0
}

#[no_mangle]
/// # Safety
///
/// `handle` and output buffers must be valid. Existing output buffers are freed
/// before replacement.
pub unsafe extern "C" fn lt_mls_artifact_surfaces(
    handle: *const LtMlsArtifactHandle,
    observed: *mut LtMlsBuffer,
    inferred: *mut LtMlsBuffer,
) -> i32 {
    if handle.is_null() || observed.is_null() || inferred.is_null() {
        return -1;
    }
    let handle = &*handle;
    let observed = &mut *observed;
    let inferred = &mut *inferred;
    lt_mls_free_buffer(observed);
    lt_mls_free_buffer(inferred);
    if put_buffer(handle.state.artifact().surface.observed.clone(), observed).is_err() {
        return -3;
    }
    if put_buffer(handle.state.artifact().surface.inferred.clone(), inferred).is_err() {
        lt_mls_free_buffer(observed);
        return -3;
    }
    0
}

fn surface_column(cells: &[SurfaceCell], x: i32, y: i32) -> &[SurfaceCell] {
    let first = cells.partition_point(|cell| (cell.x, cell.y) < (x, y));
    let end = first + cells[first..].partition_point(|cell| (cell.x, cell.y) == (x, y));
    &cells[first..end]
}

#[no_mangle]
/// # Safety
///
/// `handle` and `result` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_below(
    handle: *const LtMlsArtifactHandle,
    x: i32,
    y: i32,
    z: i32,
    result: *mut i32,
) -> i32 {
    if handle.is_null() || result.is_null() {
        return -1;
    }
    let artifact = &*handle;
    let index = artifact
        .state
        .geometry_index
        .get_or_init(|| route_check::Index::new(&artifact.state));
    let Some(entries) = index.surface_entries(x, y) else {
        return 0;
    };
    let end = entries.partition_point(|&(sz, _)| sz <= z);
    match end.checked_sub(1) {
        Some(pos) => {
            *result = entries[pos].0;
            1
        }
        None => 0,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` must be a valid artifact pointer for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_inferred(
    handle: *const LtMlsArtifactHandle,
    x: i32,
    y: i32,
    min_z: i32,
    max_z: i32,
) -> i32 {
    if handle.is_null() {
        return -1;
    }
    let artifact = &*handle;
    if surface_column(&artifact.state.artifact.surface.inferred, x, y)
        .iter()
        .any(|cell| cell.z >= min_z && cell.z <= max_z)
    {
        1
    } else {
        0
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` must be a valid artifact pointer for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_occupied(
    handle: *const LtMlsArtifactHandle,
    x: i32,
    y: i32,
    min_z: i32,
    max_z: i32,
) -> i32 {
    if handle.is_null() {
        return -1;
    }
    let artifact = &*handle;
    if artifact.state.surface_source {
        return -2;
    }
    if min_z > max_z {
        return 0;
    }
    let index = artifact
        .state
        .geometry_index
        .get_or_init(|| route_check::Index::new(&artifact.state));
    let Some(levels) = index.occupied_levels(x, y) else {
        return 0;
    };
    let hit = if min_z == max_z {
        index.is_occupied(SurfaceCell::new(x, y, min_z))
    } else {
        let start = levels.partition_point(|&z| z < min_z);
        start < levels.len() && levels[start] <= max_z
    };
    i32::from(hit)
}

#[no_mangle]
/// # Safety
///
/// `handle` and `result` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_occupied_below(
    handle: *const LtMlsArtifactHandle,
    x: i32,
    y: i32,
    z: i32,
    result: *mut i32,
) -> i32 {
    if handle.is_null() || result.is_null() {
        return -1;
    }
    let artifact = &*handle;
    if artifact.state.surface_source {
        return -2;
    }
    let index = artifact
        .state
        .geometry_index
        .get_or_init(|| route_check::Index::new(&artifact.state));
    let Some(levels) = index.occupied_levels(x, y) else {
        return 0;
    };
    let end = levels.partition_point(|&oz| oz < z);
    match end.checked_sub(1) {
        Some(pos) => {
            *result = levels[pos];
            1
        }
        None => 0,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` must be a valid artifact pointer for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_region_occupied(
    handle: *const LtMlsArtifactHandle,
    region: LtMlsRegion,
) -> i32 {
    if handle.is_null() {
        return -1;
    }
    let artifact = &*handle;
    if artifact.state.surface_source {
        return -2;
    }
    if region.min_x > region.max_x || region.min_y > region.max_y || region.min_z > region.max_z {
        return 0;
    }
    let index = artifact
        .state
        .geometry_index
        .get_or_init(|| route_check::Index::new(&artifact.state));
    let occupied = index.occupied_grid();
    if let Some((gx0, gx1, gy0, gy1)) = occupied.dense_bounds() {
        let x0 = region.min_x.max(gx0);
        let x1 = region.max_x.min(gx1);
        let y0 = region.min_y.max(gy0);
        let y1 = region.max_y.min(gy1);
        if x0 > x1 || y0 > y1 {
            return 0;
        }
        let area = (i64::from(x1) - i64::from(x0) + 1) * (i64::from(y1) - i64::from(y0) + 1);
        if area <= artifact.state.occupied().len() as i64 * 2 {
            for y in y0..=y1 {
                for x in x0..=x1 {
                    if let Some(levels) = occupied.get(x, y) {
                        let pos = levels.partition_point(|&oz| oz < region.min_z);
                        if pos < levels.len() && levels[pos] <= region.max_z {
                            return 1;
                        }
                    }
                }
            }
            return 0;
        }
    }
    if artifact.state.occupied().iter().any(|cell| {
        cell.x >= region.min_x
            && cell.x <= region.max_x
            && cell.y >= region.min_y
            && cell.y <= region.max_y
            && cell.z >= region.min_z
            && cell.z <= region.max_z
    }) {
        1
    } else {
        0
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` and `result` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_height(
    handle: *const LtMlsArtifactHandle,
    x: i32,
    y: i32,
    expected_z: f64,
    tolerance: f64,
    resolution: f64,
    result: *mut f64,
) -> i32 {
    if handle.is_null() || result.is_null() {
        return -1;
    }
    if !expected_z.is_finite()
        || !tolerance.is_finite()
        || tolerance < 0.0
        || !resolution.is_finite()
        || resolution <= 0.0
    {
        return -2;
    }
    let artifact = &*handle;
    let index = artifact
        .state
        .geometry_index
        .get_or_init(|| route_check::Index::new(&artifact.state));
    let Some(entries) = index.surface_entries(x, y) else {
        return 0;
    };
    let mut best = None;
    for &(cz, _) in entries {
        // Select the observed voxel interval with the existing standing-height tolerance.
        // Its exposed top remains the physical height returned to the caller.
        let bottom = f64::from(cz) * resolution;
        let value = f64::from(cz + 1) * resolution;
        let distance = (bottom - expected_z).max(0.0).max(expected_z - value);
        if distance > tolerance + 1e-7 {
            continue;
        }
        if distance <= 1e-7 {
            *result = value;
            return 1;
        }
        if best.map_or(true, |(current, _)| distance < current) {
            best = Some((distance, value));
        }
    }
    match best {
        Some((_, value)) => {
            *result = value;
            1
        }
        None => 0,
    }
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

#[inline]
fn occupied_in_z_range(levels: &[i32], low_z: i32, high_z: i32) -> bool {
    if levels.len() <= 8 {
        levels.iter().any(|&z| z >= low_z && z <= high_z)
    } else {
        let pos = levels.partition_point(|&z| z < low_z);
        pos < levels.len() && levels[pos] <= high_z
    }
}

#[inline]
fn column_has_surface_height(
    index: &route_check::Index,
    x: i32,
    y: i32,
    expected_z: f64,
    tolerance: f64,
    resolution: f64,
) -> bool {
    let Some(entries) = index.surface_entries(x, y) else {
        return false;
    };
    for &(cz, _) in entries {
        let bottom = f64::from(cz) * resolution;
        let value = f64::from(cz + 1) * resolution;
        let distance = (bottom - expected_z).max(0.0).max(expected_z - value);
        if distance <= tolerance + 1e-7 {
            return true;
        }
    }
    false
}

#[no_mangle]
/// # Safety
///
/// `handle`, `config`, and `out_cells` (`out_cells_len >= rows * cols`) must be
/// valid for the duration of the call. Returns 0 on success, 3 on cancelled, or
/// negative on ABI/state error.
pub unsafe extern "C" fn lt_mls_artifact_project_slice(
    handle: *const LtMlsArtifactHandle,
    config: *const LtMlsSliceConfig,
    cancel: Option<LtMlsCancelCheck>,
    context: *mut std::ffi::c_void,
    out_cells: *mut u8,
    out_cells_len: u64,
) -> i32 {
    if handle.is_null() || config.is_null() || out_cells.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let cfg = *config;
        let artifact = &*handle;
        if artifact.state.surface_source
            || cfg.rows <= 0
            || cfg.cols <= 0
            || !cfg.resolution.is_finite()
            || cfg.resolution <= 0.0
            || !cfg.robot_radius.is_finite()
            || cfg.robot_radius < 0.0
            || !cfg.expected_ground.is_finite()
            || !cfg.support_tolerance.is_finite()
            || cfg.support_tolerance < 0.0
        {
            return Err(-2);
        }
        let rows = cfg.rows as usize;
        let cols = cfg.cols as usize;
        let total = rows.checked_mul(cols).ok_or(-3)?;
        if out_cells_len < total as u64 {
            return Err(-2);
        }
        let out = std::slice::from_raw_parts_mut(out_cells, total);
        out.fill(0);
        if cancel.is_some_and(|f| f(context) != 0) {
            return Ok(3);
        }

        let index = artifact
            .state
            .geometry_index
            .get_or_init(|| route_check::Index::new(&artifact.state));
        let occupied = index.occupied_grid();
        let r = cfg.resolution;

        // Pass 1: scatter-dilate occupied slab `[low_z, high_z]` by exact disk offsets.
        if cfg.body_collision != 0 && cfg.low_z <= cfg.high_z {
            let radius_cells = ((cfg.robot_radius / r - 1e-9).ceil() as i32).max(0);
            let radius_sq = cfg.robot_radius * cfg.robot_radius;
            let mut disk_offsets = Vec::new();
            for dx in -radius_cells..=radius_cells {
                let fx = dx as f64 * r;
                for dy in -radius_cells..=radius_cells {
                    let fy = dy as f64 * r;
                    if fx * fx + fy * fy <= radius_sq + 1e-9 {
                        disk_offsets.push((dx, dy));
                    }
                }
            }
            let mut gx_lo = cfg.min_x.saturating_sub(radius_cells);
            let mut gx_hi = cfg
                .min_x
                .saturating_add(cfg.cols - 1)
                .saturating_add(radius_cells);
            let mut gy_lo = cfg.min_y.saturating_sub(radius_cells);
            let mut gy_hi = cfg
                .min_y
                .saturating_add(cfg.rows - 1)
                .saturating_add(radius_cells);
            if let Some((bx0, bx1, by0, by1)) = occupied.dense_bounds() {
                gx_lo = gx_lo.max(bx0);
                gx_hi = gx_hi.min(bx1);
                gy_lo = gy_lo.max(by0);
                gy_hi = gy_hi.min(by1);
            }
            for gy in gy_lo..=gy_hi {
                if cancel.is_some_and(|f| f(context) != 0) {
                    return Ok(3);
                }
                for gx in gx_lo..=gx_hi {
                    let Some(levels) = occupied.get(gx, gy) else {
                        continue;
                    };
                    if !occupied_in_z_range(levels, cfg.low_z, cfg.high_z) {
                        continue;
                    }
                    for &(dx, dy) in &disk_offsets {
                        let col = gx - dx - cfg.min_x;
                        let row = gy - dy - cfg.min_y;
                        if col >= 0 && col < cfg.cols && row >= 0 && row < cfg.rows {
                            out[row as usize * cols + col as usize] = 2;
                        }
                    }
                }
            }
        }

        // Pass 2: check `ref_z_cell` occupancy (when not already covered by slab)
        // and O(1) ground support from `geometry_index.surface`.
        let check_ref_z =
            cfg.body_collision == 0 || cfg.ref_z_cell < cfg.low_z || cfg.ref_z_cell > cfg.high_z;
        for row in 0..rows {
            if cancel.is_some_and(|f| f(context) != 0) {
                return Ok(3);
            }
            let y = cfg.min_y + row as i32;
            let row_off = row * cols;
            for col in 0..cols {
                let idx = row_off + col;
                if out[idx] == 2 {
                    continue;
                }
                let x = cfg.min_x + col as i32;
                if check_ref_z && index.is_occupied(SurfaceCell::new(x, y, cfg.ref_z_cell)) {
                    out[idx] = 2;
                    continue;
                }
                if cfg.ground_support == 0
                    || column_has_surface_height(
                        index,
                        x,
                        y,
                        cfg.expected_ground,
                        cfg.support_tolerance,
                        r,
                    )
                {
                    out[idx] = 1;
                }
            }
        }
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` and `output` must be valid pointers. The returned graph is owned by
/// the caller and must be released with `lt_mls_free_graph`.
pub unsafe extern "C" fn lt_mls_artifact_graph(
    handle: *const LtMlsArtifactHandle,
    output: *mut LtMlsGraphOutput,
) -> i32 {
    if handle.is_null() || output.is_null() {
        return -1;
    }
    *output = LtMlsGraphOutput::default();
    let graph = &*handle;
    match graph_output(graph.state.artifact().graph.clone(), &mut *output) {
        Ok(()) => 0,
        Err(()) => -3,
    }
}

pub type LtMlsSegmentCheck =
    unsafe extern "C" fn(LtMlsCell, LtMlsCell, u32, *mut std::ffi::c_void) -> i32;

fn cell_from_abi(cell: LtMlsCell) -> SurfaceCell {
    SurfaceCell::new(cell.x, cell.y, cell.z)
}

fn cell_to_abi(cell: SurfaceCell) -> LtMlsCell {
    LtMlsCell {
        x: cell.x,
        y: cell.y,
        z: cell.z,
    }
}

unsafe fn legacy_query(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsCell,
    goal: LtMlsCell,
    max_snap_cells: i32,
    max_iterations: usize,
    blocked: &[SurfaceCell],
    route: *mut LtMlsBuffer,
) -> i32 {
    let route = &mut *route;
    lt_mls_free_buffer(route);
    let blocked = blocked.iter().copied().collect::<HashSet<_>>();
    let cells = graph_cells(&(*handle).state.artifact.surface);
    let nearest_distance = |target: LtMlsCell| {
        cells
            .iter()
            .map(|cell| {
                let dx = i64::from(cell.x) - i64::from(target.x);
                let dy = i64::from(cell.y) - i64::from(target.y);
                let dz = i64::from(cell.z) - i64::from(target.z);
                dx * dx + dy * dy + dz * dz
            })
            .min()
    };
    let start_distance = nearest_distance(start);
    let goal_distance = nearest_distance(goal);
    match query::plan(
        &(*handle).state,
        cell_from_abi(start),
        cell_from_abi(goal),
        max_snap_cells,
        max_iterations,
        false,
        |from, to, kind| {
            if kind == 3 {
                return 1;
            }
            if blocked.contains(&from) || blocked.contains(&to) {
                return 0;
            }
            let dx = i64::from(to.x) - i64::from(from.x);
            let dy = i64::from(to.y) - i64::from(from.y);
            let dz = i64::from(to.z) - i64::from(from.z);
            let distance = dx * dx + dy * dy + dz * dz;
            match kind {
                1 => i32::from(start_distance == Some(distance)),
                2 => i32::from(goal_distance == Some(distance)),
                _ => 1,
            }
        },
    ) {
        Ok(mut path) => {
            let start = cell_from_abi(start);
            let goal = cell_from_abi(goal);
            if path.first() != Some(&start) {
                path.insert(0, start);
            }
            if path.last() != Some(&goal) {
                path.push(goal);
            }
            put_buffer(path, route).map_or(-3, |_| 0)
        }
        Err(_) => -2,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` and `route` must be valid. The returned buffer belongs to the caller.
pub unsafe extern "C" fn lt_mls_artifact_query(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsCell,
    goal: LtMlsCell,
    route: *mut LtMlsBuffer,
) -> i32 {
    if handle.is_null() || route.is_null() {
        return -1;
    }
    legacy_query(handle, start, goal, i32::MAX, usize::MAX, &[], route)
}

#[no_mangle]
/// # Safety
///
/// `handle` and `route` must be valid. The returned buffer belongs to the caller.
pub unsafe extern "C" fn lt_mls_artifact_query_limited(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsCell,
    goal: LtMlsCell,
    max_snap_cells: i32,
    route: *mut LtMlsBuffer,
) -> i32 {
    if handle.is_null() || route.is_null() || max_snap_cells < 0 {
        return -1;
    }
    legacy_query(handle, start, goal, max_snap_cells, usize::MAX, &[], route)
}

#[no_mangle]
/// # Safety
///
/// `handle` and `route` must be valid. The returned buffer belongs to the caller.
pub unsafe extern "C" fn lt_mls_artifact_query_budgeted(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsCell,
    goal: LtMlsCell,
    max_snap_cells: i32,
    max_iterations: i32,
    route: *mut LtMlsBuffer,
) -> i32 {
    if handle.is_null() || route.is_null() || max_snap_cells < 0 || max_iterations < 1 {
        return -1;
    }
    legacy_query(
        handle,
        start,
        goal,
        max_snap_cells,
        max_iterations as usize,
        &[],
        route,
    )
}

#[no_mangle]
/// # Safety
///
/// Input cells, `handle`, and `route` must be valid for the call.
pub unsafe extern "C" fn lt_mls_artifact_query_avoiding(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsCell,
    goal: LtMlsCell,
    max_snap_cells: i32,
    max_iterations: i32,
    blocked_cells: *const LtMlsCell,
    blocked_cells_len: u64,
    route: *mut LtMlsBuffer,
) -> i32 {
    if handle.is_null() || route.is_null() || max_snap_cells < 0 || max_iterations < 1 {
        return -1;
    }
    let blocked = match read_cells(blocked_cells, blocked_cells_len) {
        Ok(value) => value,
        Err(code) => return code,
    };
    legacy_query(
        handle,
        start,
        goal,
        max_snap_cells,
        max_iterations as usize,
        &blocked,
        route,
    )
}

#[no_mangle]
/// # Safety
///
/// The handle, config and nonempty cell buffers must remain valid for the call.
pub unsafe extern "C" fn lt_mls_artifact_set_geometry(
    handle: *mut LtMlsArtifactHandle,
    occupied: *const LtMlsCell,
    occupied_len: u64,
    known_free: *const LtMlsCell,
    known_free_len: u64,
    config: *const LtMlsConfig,
) -> i32 {
    if handle.is_null() || config.is_null() {
        return -1;
    }
    let config = *config;
    if config.clearance_cells < 0
        || !config.closing_radius_cells.is_finite()
        || config.closing_radius_cells < 0.0
    {
        return -2;
    }
    let occupied = match read_cells(occupied, occupied_len) {
        Ok(c) => c,
        Err(e) => return e,
    };
    let known_free = match read_cells(known_free, known_free_len) {
        Ok(c) => c,
        Err(e) => return e,
    };
    (*handle).state.set_geometry(
        occupied,
        known_free,
        SurfaceConfig {
            clearance_cells: config.clearance_cells,
            closing_passes: config.closing_passes,
            closing_radius_cells: config.closing_radius_cells,
        },
    );
    0
}

#[no_mangle]
/// # Safety
///
/// `handle`, callback context, and `route` must remain valid throughout the call.
/// Callback kinds are segment=0, start connector=1, goal connector=2, cancel poll=3.
/// Callback results are pass=1, blocked=0, cancel=-1. Query status is found=0,
/// exhausted=1, budget=2, cancelled=3. Negative status denotes invalid ABI input.
pub unsafe extern "C" fn lt_mls_artifact_query_checked(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsCell,
    goal: LtMlsCell,
    max_snap_cells: i32,
    max_iterations: i32,
    check: Option<LtMlsSegmentCheck>,
    context: *mut std::ffi::c_void,
    route: *mut LtMlsBuffer,
) -> i32 {
    if handle.is_null() || route.is_null() || max_snap_cells < 0 || max_iterations < 1 {
        return -1;
    }
    let Some(check) = check else {
        return -1;
    };
    let route = &mut *route;
    lt_mls_free_buffer(route);
    match query::plan(
        &(*handle).state,
        cell_from_abi(start),
        cell_from_abi(goal),
        max_snap_cells,
        max_iterations as usize,
        true,
        |from, to, kind| check(cell_to_abi(from), cell_to_abi(to), kind, context),
    ) {
        Ok(path) => put_buffer(path, route).map_or(-3, |_| 0),
        Err(
            query::QueryError::Exhausted
            | query::QueryError::StartUnreachable
            | query::QueryError::GoalUnreachable,
        ) => 1,
        Err(query::QueryError::Budget) => 2,
        Err(query::QueryError::Cancelled) => 3,
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct LtMlsGeometry {
    pub config: LtMlsMetricConfig,
    pub regions: *const LtMlsMetricRegion,
    pub regions_len: u64,
    pub preblocked: *const LtMlsCell,
    pub preblocked_len: u64,
    pub cancel: Option<LtMlsCancelCheck>,
    pub context: *mut std::ffi::c_void,
}

unsafe fn metric_checker<'a>(
    state: &'a PlannerState,
    geometry: &'a LtMlsGeometry,
) -> Result<route_check::Checker<'a>, ()> {
    if geometry.regions_len > 0 && geometry.regions.is_null() {
        return Err(());
    }
    let regions_len = usize::try_from(geometry.regions_len).map_err(|_| ())?;
    let regions = if regions_len == 0 {
        &[]
    } else {
        std::slice::from_raw_parts(geometry.regions, regions_len)
    };
    let preblocked = read_cells(geometry.preblocked, geometry.preblocked_len).map_err(|_| ())?;
    route_check::prepare(
        state,
        geometry.config,
        regions,
        &preblocked,
        geometry.cancel,
        geometry.context,
    )
}

#[no_mangle]
/// # Safety
/// The handle, geometry buffers, output and callback context must be valid throughout this call.
pub unsafe extern "C" fn lt_mls_artifact_query_metric(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsPose,
    goal: LtMlsPose,
    max_snap_cells: i32,
    max_iterations: i32,
    geometry: *const LtMlsGeometry,
    route: *mut LtMlsPoseBuffer,
) -> i32 {
    if handle.is_null()
        || geometry.is_null()
        || route.is_null()
        || max_snap_cells < 0
        || max_iterations < 1
    {
        return -1;
    }
    if [start, goal]
        .iter()
        .any(|pose| !pose.point.finite() || (pose.has_yaw != 0 && !pose.yaw.is_finite()))
    {
        return -1;
    }
    let geometry = &*geometry;
    let checker = match metric_checker(&(*handle).state, geometry) {
        Ok(c) => c,
        Err(_) => return -2,
    };
    let config = geometry.config;
    let output = &mut *route;
    lt_mls_free_pose_buffer(output);
    let mut set_failure = |stage: u32, segment: i32, cell: SurfaceCell| {
        output.failure_stage = stage;
        output.failure_segment = segment;
        output.failure_cell = LtMlsCell {
            x: cell.x,
            y: cell.y,
            z: cell.z,
        };
    };
    let mut budget = query::Budget {
        remaining: max_iterations as usize,
    };
    let nominal_height = if config.support_height > 0.0 {
        config.support_height
    } else {
        0.5 * config.resolution
    };
    let cell = |pose: LtMlsPose| {
        SurfaceCell::new(
            (pose.point.x / config.resolution).floor() as i32,
            (pose.point.y / config.resolution).floor() as i32,
            ((pose.point.z - nominal_height) / config.resolution).round() as i32 - 1,
        )
    };
    let start_attachment = checker.column_surface(start.point);
    let goal_attachment = checker.column_surface(goal.point);
    let start_cell = start_attachment.unwrap_or_else(|| cell(start));
    let goal_cell = goal_attachment.unwrap_or_else(|| cell(goal));
    if !checker.stance_allowed(start.point) {
        set_failure(LT_MLS_QUERY_START_ATTACH, -1, start_cell);
        return 4;
    }
    // Keep a measured standing height instead of lowering the route to nominal.
    let height = start_attachment
        .map(|z| start.point.z - (z.z as f64 + 1.0) * config.resolution)
        .filter(|h| *h >= 0.0 && *h < 2.0 * nominal_height.max(config.resolution))
        .unwrap_or(nominal_height);
    let pose = |cell: SurfaceCell| LtMlsPose {
        point: LtMlsPoint {
            x: (cell.x as f64 + 0.5) * config.resolution,
            y: (cell.y as f64 + 0.5) * config.resolution,
            z: (cell.z as f64 + 1.0) * config.resolution + height,
        },
        ..LtMlsPose::default()
    };
    let same_xy = |a: LtMlsPoint, b: LtMlsPoint| {
        (a.x - b.x).abs() <= 1e-6 && (a.y - b.y).abs() <= 1e-6
    };
    let virtual_start = |cell: SurfaceCell| {
        start_attachment == Some(cell) && same_xy(start.point, pose(cell).point)
    };
    let virtual_goal =
        |cell: SurfaceCell| goal_attachment == Some(cell) && same_xy(goal.point, pose(cell).point);
    // When start or goal already sits on an admissible surface, stay on its
    // component rather than letting a wide snap radius jump across walls or gaps.
    let start_on_surface = start_attachment.filter(|&s| checker.stance_allowed(pose(s).point));
    let goal_on_surface = goal_attachment.filter(|&g| checker.stance_allowed(pose(g).point));
    // One arrival-consistent bound: the snapped terminal stays within the
    // task's XY acceptance and on the same vertical level as the request so an
    // off-surface snap cannot climb onto an obstacle top or another floor.
    let z_window = config.support_tolerance.max(0.5 * nominal_height) + config.resolution;
    let same_level = |stance: LtMlsPoint, target: LtMlsPoint| {
        (stance.z - target.z).abs() <= z_window + 1e-6
    };
    let goal_reachable = |point: LtMlsPoint| {
        same_level(point, goal.point)
            && (config.goal_xy_tolerance <= 0.0
                || (point.x - goal.point.x).hypot(point.y - goal.point.y)
                    <= config.goal_xy_tolerance + 1e-6)
    };
    let mut query_stage = query::QueryStage::None;
    // The prepared graph already encodes support, step and slope. Searching it
    // applies only policy (bounds, no-go, temporary blocks), as DimOS does.
    let path = match query::plan_budgeted_with_stage(
        &(*handle).state,
        start_cell,
        goal_cell,
        max_snap_cells,
        &mut budget,
        false,
        &mut query_stage,
        |a, b, kind| {
            if geometry
                .cancel
                .is_some_and(|cancel| cancel(geometry.context) != 0)
            {
                return -1;
            }
            i32::from(match kind {
                3 => true,
                1 => match start_on_surface {
                    Some(s) => b == s,
                    None => {
                        let stance = pose(b).point;
                        same_level(stance, start.point)
                            && checker.step_and_slope_allowed(start.point, stance)
                            && checker.segment_allowed(start.point, stance)
                            && checker.endpoint_line_clear(start.point, stance)
                    }
                },
                2 => match goal_on_surface {
                    Some(g) => a == g,
                    None => {
                        let stance = pose(a).point;
                        goal_reachable(stance)
                            && checker.segment_allowed(stance, goal.point)
                            && checker.endpoint_line_clear(stance, goal.point)
                    }
                },
                _ => {
                    checker.stance_allowed(pose(a).point)
                        && checker.segment_allowed(pose(a).point, pose(b).point)
                        && checker.step_and_slope_allowed(pose(a).point, pose(b).point)
                }
            })
        },
    ) {
        Ok(path) => path,
        Err(query::QueryError::Exhausted) => {
            let stage = match query_stage {
                query::QueryStage::StartAttach => LT_MLS_QUERY_START_ATTACH,
                query::QueryStage::GoalAttach => LT_MLS_QUERY_GOAL_ATTACH,
                query::QueryStage::EndpointAttach => LT_MLS_QUERY_ENDPOINT_ATTACH,
                _ => LT_MLS_QUERY_EDGE_SEARCH,
            };
            set_failure(stage, -1, start_cell);
            return 1;
        }
        Err(query::QueryError::StartUnreachable) => {
            set_failure(LT_MLS_QUERY_START_ATTACH, -1, start_cell);
            return 4;
        }
        Err(query::QueryError::GoalUnreachable) => {
            set_failure(LT_MLS_QUERY_GOAL_ATTACH, -1, goal_cell);
            return 5;
        }
        Err(query::QueryError::Budget) => {
            set_failure(LT_MLS_QUERY_BUDGET, -1, start_cell);
            return 2;
        }
        Err(query::QueryError::Cancelled) => {
            set_failure(LT_MLS_QUERY_CANCELLED, -1, start_cell);
            return 3;
        }
    };
    let mut poses = Vec::with_capacity(path.len() + 2);
    poses.push(start);
    poses.extend(path.iter().copied().map(pose));
    let last = *path.last().unwrap();
    // A goal on the reached column keeps its requested XY/yaw while aligning Z
    // to the reached surface's standing height so downstream 3D local planners
    // do not descend into the ground-inflation layer.
    if goal_attachment == Some(last) {
        if virtual_goal(last) {
            poses.pop();
        }
        let surface_z = (last.z as f64 + 1.0) * config.resolution + height;
        let mut terminal = goal;
        if (terminal.point.z - surface_z).abs() > config.support_tolerance + 1e-6 {
            terminal.point.z = surface_z;
        }
        poses.push(terminal);
    }
    if virtual_start(path[0]) && poses.len() > 2 {
        poses.remove(1);
    }
    put_raw(poses, &mut output.ptr, &mut output.len, &mut output.cap).map_or(-3, |_| 0)
}

#[no_mangle]
/// # Safety
///
/// `pcd_path` must be a valid NUL-terminated UTF-8 file path. `surface_config`,
/// `graph_config`, and `out` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_create_from_pcd(
    pcd_path: *const std::ffi::c_char,
    resolution: f64,
    surface_config: *const LtMlsConfig,
    graph_config: *const LtMlsGraphConfig,
    revision: u64,
    out: *mut *mut LtMlsArtifactHandle,
) -> i32 {
    if pcd_path.is_null() || surface_config.is_null() || graph_config.is_null() || out.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let path_str = std::ffi::CStr::from_ptr(pcd_path)
            .to_str()
            .map_err(|_| -2)?;
        let surface_config = *surface_config;
        let graph_config = *graph_config;
        if !resolution.is_finite()
            || resolution <= 0.0
            || surface_config.clearance_cells < 0
            || !surface_config.closing_radius_cells.is_finite()
            || surface_config.closing_radius_cells < 0.0
            || graph_config.node_spacing_cells < 1
            || graph_config.max_link_cells < 1
        {
            return Err(-2);
        }
        let state = PlannerState::from_pcd_path(
            path_str,
            resolution,
            SurfaceConfig {
                clearance_cells: surface_config.clearance_cells,
                closing_passes: surface_config.closing_passes,
                closing_radius_cells: surface_config.closing_radius_cells,
            },
            GraphConfig {
                node_spacing_cells: graph_config.node_spacing_cells,
                max_link_cells: graph_config.max_link_cells,
                wall_clearance_cells: graph_config.wall_clearance_cells,
                wall_buffer_cells: graph_config.wall_buffer_cells,
                wall_buffer_weight: graph_config.wall_buffer_weight,
                step_penalty_weight: graph_config.step_penalty_weight,
                max_slope: graph_config.max_slope,
                max_step_cells: graph_config.max_step_cells,
                horizontal_hop_cells: graph_config.horizontal_hop_cells,
            },
        )
        .map_err(|_| -5)?;
        *out = Box::into_raw(Box::new(LtMlsArtifactHandle { state, revision }));
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

unsafe fn read_cache_meta<'a>(meta: *const LtMlsCacheMeta) -> Result<CacheMeta<'a>, i32> {
    if meta.is_null() {
        return Err(-1);
    }
    let meta = &*meta;
    if meta.map_id.is_null()
        || meta.frame_id.is_null()
        || (meta.profile_len > 0 && meta.profile.is_null())
    {
        return Err(-1);
    }
    let map_id = std::ffi::CStr::from_ptr(meta.map_id)
        .to_str()
        .map_err(|_| -2)?;
    let frame_id = std::ffi::CStr::from_ptr(meta.frame_id)
        .to_str()
        .map_err(|_| -2)?;
    let profile_len = usize::try_from(meta.profile_len).map_err(|_| -3)?;
    let profile = if profile_len == 0 {
        &[]
    } else {
        std::slice::from_raw_parts(meta.profile, profile_len)
    };
    if profile.iter().any(|v| v.is_nan()) {
        return Err(-2);
    }
    Ok(CacheMeta {
        map_id,
        content_epoch: meta.content_epoch,
        frame_id,
        source_file_size: meta.source_file_size,
        source_mtime_ns: meta.source_mtime_ns,
        profile,
    })
}

#[no_mangle]
/// # Safety
///
/// `handle`, `path`, and `meta` (including its string and profile pointers) must
/// remain valid for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_save_file(
    handle: *const LtMlsArtifactHandle,
    path: *const std::ffi::c_char,
    meta: *const LtMlsCacheMeta,
) -> i32 {
    if handle.is_null() || path.is_null() || meta.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let path_str = std::ffi::CStr::from_ptr(path).to_str().map_err(|_| -2)?;
        let cache_meta = read_cache_meta(meta)?;
        let handle = &*handle;
        cache::save_to_file(
            &handle.state,
            handle.revision,
            std::path::Path::new(path_str),
            &cache_meta,
        )
        .map_err(|err| match err {
            cache::CacheError::Corrupt => -2,
            _ => -5,
        })?;
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `path`, `expected_meta`, and `out` must remain valid for the duration of the call.
/// Returns 0 on cache hit (`*out` populated), 1 on cache miss/mismatch/corrupt, < 0 on ABI error.
pub unsafe extern "C" fn lt_mls_artifact_load_file(
    path: *const std::ffi::c_char,
    expected_meta: *const LtMlsCacheMeta,
    out: *mut *mut LtMlsArtifactHandle,
) -> i32 {
    if path.is_null() || expected_meta.is_null() || out.is_null() {
        return -1;
    }
    *out = std::ptr::null_mut();
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let path_str = std::ffi::CStr::from_ptr(path).to_str().map_err(|_| -2)?;
        let meta = read_cache_meta(expected_meta)?;
        match cache::load_from_file(std::path::Path::new(path_str), &meta) {
            Ok((state, revision)) => {
                *out = Box::into_raw(Box::new(LtMlsArtifactHandle { state, revision }));
                Ok(0)
            }
            Err(_) => Ok(1),
        }
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle` and `out_bounds` must be valid pointers for the duration of the call.
/// Returns `1` when metric bounds are populated, `0` when unavailable, or `-1` on null pointers.
pub unsafe extern "C" fn lt_mls_artifact_bounds(
    handle: *const LtMlsArtifactHandle,
    out_bounds: *mut LtMlsMetricRegion,
) -> i32 {
    if handle.is_null() || out_bounds.is_null() {
        return -1;
    }
    match (*handle).state.bounds() {
        Some(bounds) => {
            *out_bounds = LtMlsMetricRegion {
                min: bounds.min,
                max: bounds.max,
            };
            1
        }
        None => 0,
    }
}

#[no_mangle]
/// # Safety
///
/// `handle`, `config`, `route`, `blocked_regions` (when len > 0), and `context`
/// must remain valid for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_query_ground(
    handle: *const LtMlsArtifactHandle,
    start: LtMlsPose,
    goal: LtMlsPose,
    config: *const LtMlsGroundConfig,
    blocked_regions: *const LtMlsMetricRegion,
    blocked_regions_len: u64,
    cancel: Option<LtMlsCancelCheck>,
    context: *mut std::ffi::c_void,
    route: *mut LtMlsPoseBuffer,
) -> i32 {
    if handle.is_null()
        || config.is_null()
        || route.is_null()
        || (blocked_regions_len > 0 && blocked_regions.is_null())
    {
        return -1;
    }
    if [start, goal]
        .iter()
        .any(|pose| !pose.point.finite() || (pose.has_yaw != 0 && !pose.yaw.is_finite()))
    {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let regions_len = usize::try_from(blocked_regions_len).map_err(|_| -3)?;
        let regions = if regions_len == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(blocked_regions, regions_len)
        };
        let cfg = *config;
        if !ground_query::validate_config(&cfg, regions) {
            return Err(-2);
        }
        let output = &mut *route;
        lt_mls_free_pose_buffer(output);
        let query_result = (*handle)
            .state
            .query_ground(start, goal, cfg, regions, || {
                cancel.is_some_and(|f| f(context) != 0)
            });
        match query_result {
            Ok(poses) => put_raw(poses, &mut output.ptr, &mut output.len, &mut output.cap)
                .map_or(Err(-3), |_| Ok(0)),
            Err(fail) => {
                output.failure_stage = match fail.stage {
                    query::QueryStage::StartAttach => LT_MLS_QUERY_START_ATTACH,
                    query::QueryStage::GoalAttach => LT_MLS_QUERY_GOAL_ATTACH,
                    query::QueryStage::EndpointAttach => LT_MLS_QUERY_ENDPOINT_ATTACH,
                    query::QueryStage::EdgeSearch => LT_MLS_QUERY_EDGE_SEARCH,
                    query::QueryStage::None => LT_MLS_QUERY_NONE,
                };
                output.failure_segment = -1;
                output.failure_cell = LtMlsCell {
                    x: fail.cell.x,
                    y: fail.cell.y,
                    z: fail.cell.z,
                };
                Ok(match fail.error {
                    query::QueryError::Exhausted => 1,
                    query::QueryError::Budget => {
                        output.failure_stage = LT_MLS_QUERY_BUDGET;
                        2
                    }
                    query::QueryError::Cancelled => {
                        output.failure_stage = LT_MLS_QUERY_CANCELLED;
                        3
                    }
                    query::QueryError::StartUnreachable => {
                        output.failure_stage = LT_MLS_QUERY_START_ATTACH;
                        4
                    }
                    query::QueryError::GoalUnreachable => {
                        output.failure_stage = LT_MLS_QUERY_GOAL_ATTACH;
                        5
                    }
                })
            }
        }
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// All buffers and the handle must be valid for the duration of the call.
pub unsafe extern "C" fn lt_mls_artifact_update(
    handle: *mut LtMlsArtifactHandle,
    region: LtMlsRegion,
    replacement_occupied: *const LtMlsCell,
    replacement_occupied_len: u64,
    replacement_known_free: *const LtMlsCell,
    replacement_known_free_len: u64,
    report: *mut LtMlsUpdateReport,
) -> i32 {
    if handle.is_null() || report.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let handle = &mut *handle;
        let occupied = read_cells(replacement_occupied, replacement_occupied_len)?;
        let known_free = read_cells(replacement_known_free, replacement_known_free_len)?;
        let raw = handle
            .state
            .update_region(region_from_ffi(region), &occupied, &known_free)
            .map_err(|_| -2)?;
        handle.revision = handle.revision.saturating_add(1);
        *report = LtMlsUpdateReport {
            revision: handle.revision,
            surface_cells_rebuilt: raw.surface_cells_rebuilt as u64,
            affected_nodes: raw.affected_nodes as u64,
            affected_edges: raw.affected_edges as u64,
            preserved_nodes: raw.preserved_nodes as u64,
            preserved_edges: raw.preserved_edges as u64,
            reused_nodes: raw.reused_nodes as u64,
            new_nodes: raw.new_nodes as u64,
            removed_nodes: raw.removed_nodes as u64,
            reused_edges: raw.reused_edges as u64,
            rebuilt_edges: raw.rebuilt_edges as u64,
            route_replan_required: raw.route_replan_required as u8,
            graph_rebuilt_globally: raw.graph_rebuilt_globally as u8,
        };
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `occupied` must point to `occupied_len` readable cells. `config`, `observed`
/// and `inferred` must be valid writable pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_extract_surfaces(
    occupied: *const LtMlsCell,
    occupied_len: u64,
    known_free: *const LtMlsCell,
    known_free_len: u64,
    config: *const LtMlsConfig,
    observed: *mut LtMlsBuffer,
    inferred: *mut LtMlsBuffer,
) -> i32 {
    if occupied.is_null()
        || (known_free_len > 0 && known_free.is_null())
        || config.is_null()
        || observed.is_null()
        || inferred.is_null()
    {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let config = *config;
        if config.clearance_cells < 0
            || !config.closing_radius_cells.is_finite()
            || config.closing_radius_cells < 0.0
        {
            return Err(-2);
        }
        let len = usize::try_from(occupied_len).map_err(|_| -3)?;
        let input = std::slice::from_raw_parts(occupied, len);
        let cells: Vec<SurfaceCell> = input
            .iter()
            .map(|cell| SurfaceCell::new(cell.x, cell.y, cell.z))
            .collect();
        let free_len = usize::try_from(known_free_len).map_err(|_| -3)?;
        let free = if free_len == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(known_free, free_len)
        };
        let free_cells: Vec<SurfaceCell> = free
            .iter()
            .map(|cell| SurfaceCell::new(cell.x, cell.y, cell.z))
            .collect();
        let map = extract_surfaces_with_free(
            &cells,
            &free_cells,
            SurfaceConfig {
                clearance_cells: config.clearance_cells,
                closing_passes: config.closing_passes,
                closing_radius_cells: config.closing_radius_cells,
            },
        );
        let observed_output = &mut *observed;
        let inferred_output = &mut *inferred;
        *observed_output = LtMlsBuffer::default();
        *inferred_output = LtMlsBuffer::default();
        put_buffer(map.observed, observed_output).map_err(|_| -3)?;
        if put_buffer(map.inferred, inferred_output).is_err() {
            lt_mls_free_buffer(observed_output);
            return Err(-3);
        }
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `surfaces` must point to `surface_len` readable cells. `config` and
/// `summary` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_build_graph_summary(
    surfaces: *const LtMlsCell,
    surface_len: u64,
    config: *const LtMlsGraphConfig,
    summary: *mut LtMlsGraphSummary,
) -> i32 {
    if surfaces.is_null() || config.is_null() || summary.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let config = *config;
        if config.node_spacing_cells < 1 || config.max_link_cells < 1 {
            return Err(-2);
        }
        let len = usize::try_from(surface_len).map_err(|_| -3)?;
        let input = std::slice::from_raw_parts(surfaces, len);
        let cells: Vec<SurfaceCell> = input
            .iter()
            .map(|cell| SurfaceCell::new(cell.x, cell.y, cell.z))
            .collect();
        let graph = build_graph(
            &cells,
            GraphConfig {
                node_spacing_cells: config.node_spacing_cells,
                max_link_cells: config.max_link_cells,
                wall_clearance_cells: config.wall_clearance_cells,
                wall_buffer_cells: config.wall_buffer_cells,
                wall_buffer_weight: config.wall_buffer_weight,
                step_penalty_weight: config.step_penalty_weight,
                max_slope: config.max_slope,
                max_step_cells: config.max_step_cells,
                horizontal_hop_cells: config.horizontal_hop_cells,
                ..GraphConfig::default()
            },
        );
        let mut adjacency = vec![Vec::<u32>::new(); graph.nodes.len()];
        let mut corridor_cells = 0_u64;
        let mut max_corridor_cells = 0_u64;
        for edge in &graph.edges {
            adjacency[edge.a as usize].push(edge.b);
            adjacency[edge.b as usize].push(edge.a);
            let length = u64::from(edge.corridor_len);
            corridor_cells = corridor_cells.checked_add(length).ok_or(-3)?;
            max_corridor_cells = max_corridor_cells.max(length);
        }
        let mut visited = vec![false; graph.nodes.len()];
        let mut component_count = 0_u64;
        for seed in 0..graph.nodes.len() {
            if visited[seed] {
                continue;
            }
            component_count += 1;
            let mut queue = VecDeque::from([seed]);
            visited[seed] = true;
            while let Some(node) = queue.pop_front() {
                for &next in &adjacency[node] {
                    let next = next as usize;
                    if !visited[next] {
                        visited[next] = true;
                        queue.push_back(next);
                    }
                }
            }
        }
        *summary = LtMlsGraphSummary {
            node_count: u64::try_from(graph.nodes.len()).map_err(|_| -3)?,
            edge_count: u64::try_from(graph.edges.len()).map_err(|_| -3)?,
            component_count,
            corridor_cells,
            max_corridor_cells,
        };
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `surfaces` must point to `surface_len` readable cells. `config` and
/// `output` must be valid pointers for the duration of the call.
pub unsafe extern "C" fn lt_mls_build_graph(
    surfaces: *const LtMlsCell,
    surface_len: u64,
    config: *const LtMlsGraphConfig,
    output: *mut LtMlsGraphOutput,
) -> i32 {
    if (surface_len > 0 && surfaces.is_null()) || config.is_null() || output.is_null() {
        return -1;
    }
    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let config = *config;
        if config.node_spacing_cells < 1 || config.max_link_cells < 1 {
            return Err(-2);
        }
        let len = usize::try_from(surface_len).map_err(|_| -3)?;
        let input = if len == 0 {
            &[]
        } else {
            std::slice::from_raw_parts(surfaces, len)
        };
        let cells: Vec<SurfaceCell> = input
            .iter()
            .map(|cell| SurfaceCell::new(cell.x, cell.y, cell.z))
            .collect();
        let graph = build_graph(
            &cells,
            GraphConfig {
                node_spacing_cells: config.node_spacing_cells,
                max_link_cells: config.max_link_cells,
                wall_clearance_cells: config.wall_clearance_cells,
                wall_buffer_cells: config.wall_buffer_cells,
                wall_buffer_weight: config.wall_buffer_weight,
                step_penalty_weight: config.step_penalty_weight,
                max_slope: config.max_slope,
                max_step_cells: config.max_step_cells,
                horizontal_hop_cells: config.horizontal_hop_cells,
            },
        );
        let output = &mut *output;
        *output = LtMlsGraphOutput::default();
        graph_output(graph, output).map_err(|_| -3)?;
        Ok(0)
    }));
    match result {
        Ok(Ok(code)) => code,
        Ok(Err(code)) => code,
        Err(_) => -4,
    }
}

#[no_mangle]
/// # Safety
///
/// `output` must be a graph returned by `lt_mls_build_graph` and must not be
/// freed more than once.
pub unsafe extern "C" fn lt_mls_free_graph(output: *mut LtMlsGraphOutput) {
    if output.is_null() {
        return;
    }
    let output = &mut *output;
    if !output.nodes_ptr.is_null() {
        let _ = Vec::from_raw_parts(
            output.nodes_ptr,
            output.nodes_len as usize,
            output.nodes_cap as usize,
        );
    }
    if !output.edges_ptr.is_null() {
        let _ = Vec::from_raw_parts(
            output.edges_ptr,
            output.edges_len as usize,
            output.edges_cap as usize,
        );
    }
    if !output.corridor_ptr.is_null() {
        let _ = Vec::from_raw_parts(
            output.corridor_ptr,
            output.corridor_len as usize,
            output.corridor_cap as usize,
        );
    }
    *output = LtMlsGraphOutput::default();
}

#[no_mangle]
/// # Safety
///
/// `buffer` must be a buffer returned by `lt_mls_extract_surfaces` and must
/// not be freed more than once.
pub unsafe extern "C" fn lt_mls_free_buffer(buffer: *mut LtMlsBuffer) {
    if buffer.is_null() {
        return;
    }
    let buffer = &mut *buffer;
    if !buffer.ptr.is_null() {
        let _ = Vec::from_raw_parts(buffer.ptr, buffer.len as usize, buffer.cap as usize);
    }
    *buffer = LtMlsBuffer::default();
}

#[no_mangle]
/// # Safety
/// The buffer must be returned by query_metric and must not be freed twice.
pub unsafe extern "C" fn lt_mls_free_pose_buffer(buffer: *mut LtMlsPoseBuffer) {
    if buffer.is_null() {
        return;
    }
    let buffer = &mut *buffer;
    if !buffer.ptr.is_null() {
        let _ = Vec::from_raw_parts(buffer.ptr, buffer.len as usize, buffer.cap as usize);
    }
    *buffer = LtMlsPoseBuffer::default();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn start_boundary() {
        let occupied = (0..26)
            .flat_map(|x| (-8..=8).map(move |y| SurfaceCell::new(x, y, -1)))
            .collect();
        let handle = LtMlsArtifactHandle {
            state: PlannerState::new(
                occupied,
                Vec::new(),
                SurfaceConfig {
                    clearance_cells: 11,
                    closing_passes: 4,
                    closing_radius_cells: 4.0,
                    ..SurfaceConfig::default()
                },
                GraphConfig {
                    node_spacing_cells: 2,
                    max_link_cells: 9,
                    max_step_cells: 9,
                    horizontal_hop_cells: 2,
                    wall_buffer_cells: 8,
                    wall_buffer_weight: 2.0,
                    ..GraphConfig::default()
                },
            ),
            revision: 1,
        };
        let start = LtMlsPose {
            point: LtMlsPoint {
                x: -0.02,
                y: 0.025,
                z: 0.35,
            },
            ..LtMlsPose::default()
        };
        let goal = LtMlsPose {
            point: LtMlsPoint {
                x: 0.975,
                ..start.point
            },
            ..LtMlsPose::default()
        };
        let geometry = LtMlsGeometry {
            config: LtMlsMetricConfig {
                resolution: 0.05,
                robot_radius: 0.1,
                below: 0.1,
                above: 0.2,
                support_height: 0.35,
                support_tolerance: 0.05,
                max_step: 0.45,
                ground_support: 1,
                actual_start: 1,
                start,
                min: LtMlsPoint {
                    x: -0.5,
                    y: -0.5,
                    z: -0.1,
                },
                max: LtMlsPoint {
                    x: 1.55,
                    y: 0.55,
                    z: 0.85,
                },
                ..LtMlsMetricConfig::default()
            },
            regions: std::ptr::null(),
            regions_len: 0,
            preblocked: std::ptr::null(),
            preblocked_len: 0,
            cancel: None,
            context: std::ptr::null_mut(),
        };
        let checker = unsafe { metric_checker(&handle.state, &geometry) }.unwrap();
        let next_point = LtMlsPoint {
            x: 0.025,
            ..start.point
        };
        assert!(checker.segment_allowed(start.point, next_point));
        assert!(checker.step_and_slope_allowed(start.point, next_point));
        let mut route = LtMlsPoseBuffer::default();
        assert_eq!(
            unsafe {
                lt_mls_artifact_query_metric(&handle, start, goal, 24, 10000, &geometry, &mut route)
            },
            0
        );
        unsafe { lt_mls_free_pose_buffer(&mut route) };
    }

    #[test]
    fn standing_band_endpoints() {
        let occupied = (-16..=16)
            .flat_map(|x| {
                (-8..=8).map(move |y| SurfaceCell::new(x, y, if x < 0 { -7 } else { -3 }))
            })
            .collect();
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 9,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                max_link_cells: 5,
                max_step_cells: 5,
                horizontal_hop_cells: 2,
                ..GraphConfig::default()
            },
        );
        let handle = LtMlsArtifactHandle { state, revision: 1 };
        let lower = LtMlsPose {
            point: LtMlsPoint {
                x: -0.225_f64 as f32 as f64,
                y: 0.025_f64 as f32 as f64,
                z: 0.025_f64 as f32 as f64,
            },
            ..LtMlsPose::default()
        };
        let upper = LtMlsPose {
            point: LtMlsPoint {
                x: 0.225_f64 as f32 as f64,
                y: 0.025_f64 as f32 as f64,
                z: 0.225_f64 as f32 as f64,
            },
            ..LtMlsPose::default()
        };
        for (start, goal) in [(lower, upper), (upper, lower)] {
            let geometry = LtMlsGeometry {
                config: LtMlsMetricConfig {
                    resolution: 0.05,
                    robot_radius: 0.155,
                    below: 0.1,
                    above: 0.1,
                    support_height: 0.35,
                    support_tolerance: 0.05,
                    max_step: 0.25,
                    ground_support: 1,
                    actual_start: 1,
                    start,
                    min: LtMlsPoint {
                        x: -1.0,
                        y: -1.0,
                        z: -1.0,
                    },
                    max: LtMlsPoint {
                        x: 1.0,
                        y: 1.0,
                        z: 1.0,
                    },
                    ..LtMlsMetricConfig::default()
                },
                regions: std::ptr::null(),
                regions_len: 0,
                preblocked: std::ptr::null(),
                preblocked_len: 0,
                cancel: None,
                context: std::ptr::null_mut(),
            };
            let mut route = LtMlsPoseBuffer::default();
            assert_eq!(
                unsafe {
                    lt_mls_artifact_query_metric(
                        &handle, start, goal, 0, 5000, &geometry, &mut route,
                    )
                },
                0
            );
            let poses = unsafe { std::slice::from_raw_parts(route.ptr, route.len as usize) };
            assert_eq!(poses.first().unwrap().point, start.point);
            assert_eq!(poses.last().unwrap().point, goal.point);
            assert!(poses.windows(2).all(|p| p[0].point.x != p[1].point.x
                || p[0].point.y != p[1].point.y
                || p[0].point.z == p[1].point.z));
            let checker = unsafe { metric_checker(&handle.state, &geometry) }.unwrap();
            assert!(poses.iter().all(|p| checker.stance_allowed(p.point)));
            assert!(poses.windows(2).all(|w| {
                checker.segment_allowed(w[0].point, w[1].point)
                    && checker.step_and_slope_allowed(w[0].point, w[1].point)
            }));
            unsafe { lt_mls_free_pose_buffer(&mut route) };
        }
    }

    #[test]
    fn goal_z_aligns_to_reached_surface_standing_height() {
        let occupied = (0..=20)
            .flat_map(|x| (-4..=4).map(move |y| SurfaceCell::new(x, y, -1)))
            .collect();
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 4,
                ..SurfaceConfig::default()
            },
            GraphConfig::default(),
        );
        let handle = LtMlsArtifactHandle { state, revision: 1 };
        let start = LtMlsPose {
            point: LtMlsPoint {
                x: 0.25,
                y: 0.0,
                z: 0.44,
            },
            ..LtMlsPose::default()
        };
        let goal = LtMlsPose {
            point: LtMlsPoint {
                x: 3.6,
                y: 0.0,
                z: 0.30,
            },
            ..LtMlsPose::default()
        };
        let geometry = LtMlsGeometry {
            config: LtMlsMetricConfig {
                resolution: 0.2,
                robot_radius: 0.4,
                body_offset: 0.25,
                below: 0.25,
                above: 0.35,
                support_height: 0.45,
                support_tolerance: 0.11,
                max_step: 0.45,
                ground_support: 1,
                actual_start: 1,
                start,
                min: LtMlsPoint {
                    x: -1.0,
                    y: -2.0,
                    z: -1.0,
                },
                max: LtMlsPoint {
                    x: 5.0,
                    y: 2.0,
                    z: 2.0,
                },
                ..LtMlsMetricConfig::default()
            },
            regions: std::ptr::null(),
            regions_len: 0,
            preblocked: std::ptr::null(),
            preblocked_len: 0,
            cancel: None,
            context: std::ptr::null_mut(),
        };
        let mut route = LtMlsPoseBuffer::default();
        assert_eq!(
            unsafe {
                lt_mls_artifact_query_metric(&handle, start, goal, 4, 5000, &geometry, &mut route)
            },
            0
        );
        let poses = unsafe { std::slice::from_raw_parts(route.ptr, route.len as usize) };
        let last = poses.last().unwrap().point;
        assert!((last.x - goal.point.x).abs() < 1e-6);
        assert!((last.y - goal.point.y).abs() < 1e-6);
        assert!(
            (last.z - start.point.z).abs() < 1e-6,
            "expected terminal z to align to standing height {}, got {}",
            start.point.z,
            last.z
        );
        unsafe { lt_mls_free_pose_buffer(&mut route) };
    }

    #[test]
    fn standing_height() {
        let mut occupied = Vec::new();
        for x in 0..24 {
            for y in -12..12 {
                let top = ((y as f64 + 0.5) * 55_f64.to_radians().tan()).round() as i32;
                for z in -20..top {
                    occupied.push(SurfaceCell::new(x, y, z));
                }
            }
        }
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 16,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                max_link_cells: 9,
                max_step_cells: 9,
                horizontal_hop_cells: 2,
                max_slope: 0.57735026,
                ..GraphConfig::default()
            },
        );
        let handle = LtMlsArtifactHandle { state, revision: 1 };
        for height in [0.535, 0.585] {
            let start = LtMlsPose {
                point: LtMlsPoint {
                    x: 0.225,
                    y: 0.025,
                    z: height,
                },
                yaw: 0.0,
                has_yaw: 1,
            };
            let goal = LtMlsPose {
                point: LtMlsPoint {
                    x: 0.975,
                    ..start.point
                },
                ..start
            };
            let geometry = LtMlsGeometry {
                config: LtMlsMetricConfig {
                    resolution: 0.05,
                    robot_radius: 0.32,
                    body_offset: 0.23,
                    below: 0.05,
                    above: 0.35,
                    support_height: 0.435,
                    support_tolerance: 0.1,
                    ground_support: 1,
                    actual_start: 1,
                    start,
                    max_step: 0.45,
                    max_slope: 0.577350269,
                    min: LtMlsPoint {
                        x: -1.0,
                        y: -1.0,
                        z: -2.0,
                    },
                    max: LtMlsPoint {
                        x: 3.0,
                        y: 1.0,
                        z: 2.0,
                    },
                    ..LtMlsMetricConfig::default()
                },
                regions: std::ptr::null(),
                regions_len: 0,
                preblocked: std::ptr::null(),
                preblocked_len: 0,
                cancel: None,
                context: std::ptr::null_mut(),
            };
            let checker = unsafe { metric_checker(&handle.state, &geometry) }.unwrap();
            assert!(checker.stance_allowed(start.point));
            assert!(checker.stance_allowed(goal.point));
            let mut route = LtMlsPoseBuffer::default();
            assert_eq!(
                unsafe {
                    lt_mls_artifact_query_metric(
                        &handle, start, goal, 24, 10000, &geometry, &mut route,
                    )
                },
                0
            );
            let poses = unsafe { std::slice::from_raw_parts(route.ptr, route.len as usize) };
            assert!(poses.iter().all(|p| checker.stance_allowed(p.point)));
            assert!(poses.windows(2).all(|w| {
                checker.segment_allowed(w[0].point, w[1].point)
                    && checker.step_and_slope_allowed(w[0].point, w[1].point)
            }));
            assert!(poses
                .iter()
                .all(|pose| (pose.point.z - height).abs() < 1e-6));
            unsafe { lt_mls_free_pose_buffer(&mut route) };
        }
    }

    #[test]
    fn surface_top_height() {
        for resolution in [0.1, 0.2] {
            for level in [-2, -1, 0, 7] {
                let cells = vec![SurfaceCell::new(0, 0, level), SurfaceCell::new(1, 0, level)];
                let mut state = PlannerState::from_graph(
                    cells.clone(),
                    Vec::new(),
                    SurfaceGraph::default(),
                    GraphConfig::default(),
                );
                state.set_geometry(cells, Vec::new(), SurfaceConfig::default());
                let handle = LtMlsArtifactHandle { state, revision: 1 };
                let top = (level + 1) as f64 * resolution;
                let start = LtMlsPose {
                    point: LtMlsPoint {
                        x: 0.5 * resolution,
                        y: 0.5 * resolution,
                        z: top + 0.435,
                    },
                    ..LtMlsPose::default()
                };
                let goal = LtMlsPose {
                    point: LtMlsPoint {
                        x: 1.5 * resolution,
                        ..start.point
                    },
                    ..LtMlsPose::default()
                };
                let geometry = LtMlsGeometry {
                    config: LtMlsMetricConfig {
                        resolution,
                        robot_radius: 0.32,
                        body_offset: 0.23,
                        below: 0.05,
                        above: 0.35,
                        support_height: 0.435,
                        support_tolerance: 0.1,
                        ground_support: 1,
                        min: LtMlsPoint {
                            x: -1.0,
                            y: -1.0,
                            z: top - 1.0,
                        },
                        max: LtMlsPoint {
                            x: 2.0,
                            y: 2.0,
                            z: top + 2.0,
                        },
                        ..LtMlsMetricConfig::default()
                    },
                    regions: std::ptr::null(),
                    regions_len: 0,
                    preblocked: std::ptr::null(),
                    preblocked_len: 0,
                    cancel: None,
                    context: std::ptr::null_mut(),
                };
                let mut route = LtMlsPoseBuffer::default();
                assert_eq!(
                    unsafe {
                        lt_mls_artifact_query_metric(
                            &handle, start, goal, 0, 100, &geometry, &mut route,
                        )
                    },
                    0
                );
                let route_poses =
                    unsafe { std::slice::from_raw_parts(route.ptr, route.len as usize) };
                assert!(route_poses
                    .iter()
                    .all(|pose| (pose.point.z - top - 0.435).abs() < 1e-12));
                unsafe { lt_mls_free_pose_buffer(&mut route) };
                let mut height = f64::NAN;
                assert_eq!(
                    unsafe {
                        lt_mls_artifact_height(
                            &handle,
                            0,
                            0,
                            top - 0.25 * resolution,
                            0.3 * resolution,
                            resolution,
                            &mut height,
                        )
                    },
                    1
                );
                assert!((height - top).abs() < 1e-12);
                assert_eq!(
                    unsafe {
                        lt_mls_artifact_height(
                            &handle,
                            0,
                            0,
                            top - 0.5 * resolution,
                            0.0,
                            resolution,
                            &mut height,
                        )
                    },
                    1
                );
                assert!((height - top).abs() < 1e-12);
                for (expected, tolerance, accepted) in [
                    (top - 1.25 * resolution, 0.3 * resolution, 1),
                    (top - 1.5 * resolution, 0.3 * resolution, 0),
                    (top + 0.25 * resolution, 0.3 * resolution, 1),
                    (top + 0.5 * resolution, 0.3 * resolution, 0),
                ] {
                    assert_eq!(
                        unsafe {
                            lt_mls_artifact_height(
                                &handle,
                                0,
                                0,
                                expected,
                                tolerance,
                                resolution,
                                &mut height,
                            )
                        },
                        accepted
                    );
                    if accepted == 1 {
                        assert!((height - top).abs() < 1e-12);
                    }
                }
            }
        }
    }

    #[test]
    fn metric_route_turns_at_vertex_without_pivot() {
        let corners = [
            SurfaceCell::new(-10, 0, 4),
            SurfaceCell::new(0, 0, 4),
            SurfaceCell::new(0, 10, 4),
            SurfaceCell::new(-10, 10, 4),
        ];
        let mut cells = Vec::new();
        let mut edges = Vec::new();
        let mut corridor_pool = Vec::new();
        for (a, b) in [(0, 1), (1, 2), (0, 3), (3, 2)] {
            let from = corners[a];
            let to = corners[b];
            let corridor = (0..=10)
                .map(|i| {
                    SurfaceCell::new(
                        from.x + (to.x - from.x) * i / 10,
                        from.y + (to.y - from.y) * i / 10,
                        4,
                    )
                })
                .collect::<Vec<_>>();
            cells.extend_from_slice(&corridor);
            let corridor_offset = corridor_pool.len() as u32;
            let corridor_len = corridor.len() as u32;
            corridor_pool.extend_from_slice(&corridor);
            edges.push(Edge {
                a: a as u32,
                b: b as u32,
                cost: 10.0,
                corridor_offset,
                corridor_len,
            });
        }
        let graph = SurfaceGraph {
            nodes: corners
                .iter()
                .enumerate()
                .map(|(i, &cell)| Node { id: i as u32, cell })
                .collect(),
            edges,
            corridor_pool,
        };
        let mut state = PlannerState::from_graph(cells, Vec::new(), graph, GraphConfig::default());
        let original_graph = state.artifact.graph.clone();
        state.set_geometry(
            vec![SurfaceCell::new(3, 3, 4)],
            Vec::new(),
            SurfaceConfig::default(),
        );
        assert_eq!(state.artifact.graph, original_graph);
        let handle = LtMlsArtifactHandle { state, revision: 1 };
        let start = LtMlsPose {
            point: LtMlsPoint {
                x: -0.95,
                y: 0.05,
                z: 0.5,
            },
            ..LtMlsPose::default()
        };
        let goal = LtMlsPose {
            point: LtMlsPoint {
                x: 0.05,
                y: 1.05,
                z: 0.5,
            },
            ..LtMlsPose::default()
        };
        let geometry = LtMlsGeometry {
            config: LtMlsMetricConfig {
                resolution: 0.1,
                robot_radius: 0.05,
                body_offset: 0.4,
                below: 0.05,
                above: 0.35,
                min: LtMlsPoint {
                    x: -2.0,
                    y: -2.0,
                    z: -2.0,
                },
                max: LtMlsPoint {
                    x: 4.0,
                    y: 4.0,
                    z: 4.0,
                },
                ..LtMlsMetricConfig::default()
            },
            regions: std::ptr::null(),
            regions_len: 0,
            preblocked: std::ptr::null(),
            preblocked_len: 0,
            cancel: None,
            context: std::ptr::null_mut(),
        };
        let checker = unsafe { metric_checker(&handle.state, &geometry) }.unwrap();
        let world = |c: SurfaceCell| LtMlsPose {
            point: LtMlsPoint {
                x: (c.x as f64 + 0.5) * 0.1,
                y: (c.y as f64 + 0.5) * 0.1,
                z: 0.5,
            },
            ..LtMlsPose::default()
        };
        let first = query::plan(
            &handle.state,
            corners[0],
            corners[2],
            0,
            2000,
            true,
            |a, b, kind| {
                if kind == 3 {
                    1
                } else {
                    i32::from(
                        checker.segment_allowed(world(a).point, world(b).point)
                            && checker.step_and_slope_allowed(world(a).point, world(b).point),
                    )
                }
            },
        )
        .unwrap();
        let first_poses = first.iter().copied().map(world).collect::<Vec<_>>();
        // A pivot at corner 1 would hit the wall cell; the shorter corner
        // route is kept because vertices are not in-place turns.
        assert!(first_poses.iter().all(|p| checker.stance_allowed(p.point)));
        let mut route = LtMlsPoseBuffer::default();
        let status = unsafe {
            lt_mls_artifact_query_metric(&handle, start, goal, 0, 2000, &geometry, &mut route)
        };
        assert_eq!(status, 0);
        let poses = unsafe { std::slice::from_raw_parts(route.ptr, route.len as usize) };
        assert!(poses
            .iter()
            .any(|p| (p.point.x - 0.05).abs() < 1e-12 && (p.point.y - 0.05).abs() < 1e-12));
        let checker = unsafe { metric_checker(&handle.state, &geometry) }.unwrap();
        assert!(poses.iter().all(|p| checker.stance_allowed(p.point)));
        assert!(poses.windows(2).all(|w| {
            checker.segment_allowed(w[0].point, w[1].point)
                && checker.step_and_slope_allowed(w[0].point, w[1].point)
        }));
        unsafe { lt_mls_free_pose_buffer(&mut route) };
        assert_eq!(
            unsafe {
                lt_mls_artifact_query_metric(&handle, start, goal, 0, 2, &geometry, &mut route)
            },
            2
        );
        assert_eq!(route.len, 0);
    }
    use std::collections::HashSet;

    #[test]
    fn preserves_multiple_heights_in_one_column() {
        let occupied = [
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(0, 0, 3),
            SurfaceCell::new(1, 0, 0),
            SurfaceCell::new(1, 0, 3),
        ];
        let map = extract_surfaces(
            &occupied,
            SurfaceConfig {
                clearance_cells: 1,
                ..SurfaceConfig::default()
            },
        );
        assert!(map.observed.contains(&SurfaceCell::new(0, 0, 0)));
        assert!(map.observed.contains(&SurfaceCell::new(0, 0, 3)));
        assert!(map.observed.contains(&SurfaceCell::new(1, 0, 0)));
        assert!(map.observed.contains(&SurfaceCell::new(1, 0, 3)));
    }

    #[test]
    fn sparse_nodes_preserve_same_column_surfaces() {
        let lower = SurfaceCell::new(0, 0, 0);
        let upper = SurfaceCell::new(0, 0, 2);
        let cells = [lower, upper, SurfaceCell::new(2, 0, 1)];
        let graph = edges::build_graph(
            &cells,
            GraphConfig {
                node_spacing_cells: 3,
                max_link_cells: 2,
                max_slope: 0.7,
                horizontal_hop_cells: 2,
                ..GraphConfig::default()
            },
        );
        assert!(graph.nodes.iter().any(|node| node.cell == lower));
        assert!(graph.nodes.iter().any(|node| node.cell == upper));
        let route = graph_route(&graph, lower, upper).unwrap();
        assert_eq!(route.first(), Some(&lower));
        assert_eq!(route.last(), Some(&upper));
    }

    #[test]
    fn graph_route_returns_endpoint_cells() {
        let cells: Vec<_> = (0..12).map(|x| SurfaceCell::new(x, 0, 0)).collect();
        let graph = edges::build_graph(
            &cells,
            GraphConfig {
                node_spacing_cells: 3,
                max_link_cells: 1,
                ..GraphConfig::default()
            },
        );
        let route = graph_route(
            &graph,
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(11, 0, 0),
        )
        .expect("graph route");
        assert_eq!(route.first(), Some(&SurfaceCell::new(0, 0, 0)));
        assert_eq!(route.last(), Some(&SurfaceCell::new(11, 0, 0)));
    }

    #[test]
    fn column_queries_preserve_layers_after_update() {
        let observed = vec![
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(0, 0, 10),
            SurfaceCell::new(0, 0, 30),
            SurfaceCell::new(1, 0, 50),
        ];
        let inferred = vec![SurfaceCell::new(0, 0, 5)];
        let mut handle = LtMlsArtifactHandle {
            state: PlannerState::from_surface(observed.clone(), inferred, GraphConfig::default()),
            revision: 1,
        };
        handle
            .state
            .set_geometry(observed, Vec::new(), SurfaceConfig::default());
        for pass in 0..2 {
            for x in -1..=2 {
                for z in -1..=52 {
                    let surface = &handle.state.artifact.surface;
                    let expected = surface
                        .observed
                        .iter()
                        .chain(&surface.inferred)
                        .filter(|cell| cell.x == x && cell.y == 0 && cell.z <= z)
                        .map(|cell| cell.z)
                        .max();
                    let mut found = -999;
                    let status = unsafe { lt_mls_artifact_below(&handle, x, 0, z, &mut found) };
                    assert_eq!(status, i32::from(expected.is_some()));
                    if let Some(expected) = expected {
                        assert_eq!(found, expected);
                    }
                }
            }
            if pass == 0 {
                handle.state.update_region(
                    RegionBounds::new(0, 0, 0, 0, 8, 14),
                    &[SurfaceCell::new(0, 0, 12)],
                    &[],
                ).unwrap();
            }
        }
    }

    #[test]
    fn endpoint_attachment_adds_a_surface_lead_in() {
        let graph = SurfaceGraph {
            nodes: vec![
                Node {
                    id: 0,
                    cell: SurfaceCell::new(0, 0, 0),
                },
                Node {
                    id: 1,
                    cell: SurfaceCell::new(2, 0, 0),
                },
            ],
            edges: vec![Edge {
                a: 0,
                b: 1,
                cost: 1.0,
                corridor_offset: 0,
                corridor_len: 1,
            }],
            corridor_pool: vec![SurfaceCell::new(1, 0, 0)],
        };
        let route = graph_route_limited(
            &graph,
            SurfaceCell::new(0, 1, 0),
            SurfaceCell::new(2, 1, 0),
            Some(2),
            Some(100),
        )
        .expect("endpoint connectors");
        assert_eq!(route.first(), Some(&SurfaceCell::new(0, 1, 0)));
        assert_eq!(route.last(), Some(&SurfaceCell::new(2, 1, 0)));
        assert!(route.contains(&SurfaceCell::new(0, 0, 0)));
        assert!(route.contains(&SurfaceCell::new(2, 0, 0)));
    }

    #[test]
    fn endpoint_attachment_rejects_a_vertical_jump() {
        let graph = SurfaceGraph {
            nodes: vec![
                Node {
                    id: 0,
                    cell: SurfaceCell::new(0, 0, 2),
                },
                Node {
                    id: 1,
                    cell: SurfaceCell::new(2, 0, 2),
                },
            ],
            edges: vec![Edge {
                a: 0,
                b: 1,
                cost: 1.0,
                corridor_offset: 0,
                corridor_len: 1,
            }],
            corridor_pool: vec![SurfaceCell::new(1, 0, 2)],
        };
        assert!(graph_route_limited_avoiding_with_config(
            &graph,
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(2, 0, 2),
            Some(3),
            Some(100),
            &[],
            GraphConfig {
                max_step_cells: 1,
                ..GraphConfig::default()
            },
        )
        .is_none());
    }

    #[test]
    fn endpoint_attachment_uses_graph_step_limits() {
        let graph = SurfaceGraph {
            nodes: vec![
                Node {
                    id: 0,
                    cell: SurfaceCell::new(0, 0, 2),
                },
                Node {
                    id: 1,
                    cell: SurfaceCell::new(2, 0, 2),
                },
            ],
            edges: vec![Edge {
                a: 0,
                b: 1,
                cost: 1.0,
                corridor_offset: 0,
                corridor_len: 1,
            }],
            corridor_pool: vec![SurfaceCell::new(1, 0, 2)],
        };
        let config = GraphConfig {
            max_step_cells: 2,
            max_slope: 2.0,
            ..GraphConfig::default()
        };
        assert!(graph_route_limited_avoiding_with_config(
            &graph,
            SurfaceCell::new(0, 1, 0),
            SurfaceCell::new(2, 1, 2),
            Some(3),
            Some(100),
            &[],
            config,
        )
        .is_some());
        assert!(graph_route_limited_avoiding_with_config(
            &graph,
            SurfaceCell::new(0, 1, 0),
            SurfaceCell::new(2, 1, 2),
            Some(3),
            Some(100),
            &[],
            GraphConfig {
                max_step_cells: 1,
                max_slope: 2.0,
                ..GraphConfig::default()
            },
        )
        .is_none());
    }

    #[test]
    fn geometry_blocked_corridor_uses_rust_detour() {
        let graph = SurfaceGraph {
            nodes: vec![
                Node {
                    id: 0,
                    cell: SurfaceCell::new(0, 0, 0),
                },
                Node {
                    id: 1,
                    cell: SurfaceCell::new(2, 0, 0),
                },
                Node {
                    id: 2,
                    cell: SurfaceCell::new(1, 1, 0),
                },
            ],
            edges: vec![
                Edge {
                    a: 0,
                    b: 1,
                    cost: 1.0,
                    corridor_offset: 0,
                    corridor_len: 1,
                },
                Edge {
                    a: 0,
                    b: 2,
                    cost: 2.0,
                    corridor_offset: 1,
                    corridor_len: 2,
                },
                Edge {
                    a: 2,
                    b: 1,
                    cost: 2.0,
                    corridor_offset: 3,
                    corridor_len: 1,
                },
            ],
            corridor_pool: vec![
                SurfaceCell::new(1, 0, 0),
                SurfaceCell::new(0, 1, 0),
                SurfaceCell::new(1, 1, 0),
                SurfaceCell::new(2, 1, 0),
            ],
        };
        let route = graph_route_limited_avoiding_with_config(
            &graph,
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(2, 0, 0),
            Some(0),
            Some(20),
            &[SurfaceCell::new(1, 0, 0)],
            GraphConfig::default(),
        )
        .expect("detour route");
        assert!(route.contains(&SurfaceCell::new(1, 1, 0)));
        assert_eq!(route.first(), Some(&SurfaceCell::new(0, 0, 0)));
        assert_eq!(route.last(), Some(&SurfaceCell::new(2, 0, 0)));
    }

    #[test]
    fn zero_support_height_and_start_nogo_rejection() {
        let cells: Vec<_> = (0..6).map(|x| SurfaceCell::new(x, 0, 0)).collect();
        let state = PlannerState::from_graph(
            cells.clone(),
            Vec::new(),
            build_graph(&cells, GraphConfig::default()),
            GraphConfig::default(),
        );
        let handle = LtMlsArtifactHandle { state, revision: 1 };
        let start = LtMlsPose {
            point: LtMlsPoint {
                x: 0.1,
                y: 0.1,
                z: 0.2,
            },
            ..LtMlsPose::default()
        };
        let goal = LtMlsPose {
            point: LtMlsPoint {
                x: 0.9,
                y: 0.1,
                z: 0.2,
            },
            ..LtMlsPose::default()
        };
        let mut geometry = LtMlsGeometry {
            config: LtMlsMetricConfig {
                resolution: 0.2,
                robot_radius: 0.15,
                below: 0.1,
                above: 0.2,
                support_height: 0.0,
                ground_support: 1,
                min: LtMlsPoint {
                    x: -1.0,
                    y: -1.0,
                    z: -1.0,
                },
                max: LtMlsPoint {
                    x: 2.0,
                    y: 2.0,
                    z: 2.0,
                },
                ..LtMlsMetricConfig::default()
            },
            regions: std::ptr::null(),
            regions_len: 0,
            preblocked: std::ptr::null(),
            preblocked_len: 0,
            cancel: None,
            context: std::ptr::null_mut(),
        };
        let mut route = LtMlsPoseBuffer::default();
        assert_eq!(
            unsafe {
                lt_mls_artifact_query_metric(&handle, start, goal, 2, 200, &geometry, &mut route)
            },
            0
        );
        unsafe { lt_mls_free_pose_buffer(&mut route) };

        let nogo = [LtMlsMetricRegion {
            min: LtMlsPoint {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            max: LtMlsPoint {
                x: 0.2,
                y: 0.2,
                z: 0.5,
            },
        }];
        geometry.regions = nogo.as_ptr();
        geometry.regions_len = nogo.len() as u64;
        assert_eq!(
            unsafe {
                lt_mls_artifact_query_metric(&handle, start, goal, 4, 200, &geometry, &mut route)
            },
            4
        );
        assert_eq!(route.failure_stage, LT_MLS_QUERY_START_ATTACH);
        unsafe { lt_mls_free_pose_buffer(&mut route) };
    }

    #[test]
    fn graph_respects_slope_with_a_longer_hop() {
        let cells = [
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(1, 0, 1),
            SurfaceCell::new(2, 0, 1),
        ];
        let graph_config = GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 1,
            max_slope: 0.5,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        };
        let links = adjacency::build_adjacency(&cells, graph_config);
        assert!(links.neighbors(0).iter().all(|(index, _)| *index != 1));
        assert!(links.neighbors(0).iter().any(|(index, _)| *index == 2));
    }

    #[test]
    fn graph_longer_hop_does_not_jump_a_wall_or_gap() {
        let cells = [SurfaceCell::new(0, 0, 0), SurfaceCell::new(2, 0, 0)];
        let graph_config = GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 1,
            horizontal_hop_cells: 2,
            ..GraphConfig::default()
        };
        let links = adjacency::build_adjacency(&cells, graph_config);
        assert!(links.neighbors(0).is_empty());
        assert!(links.neighbors(1).is_empty());
    }

    #[test]
    fn fills_a_small_bounded_hole_per_height() {
        let mut occupied = Vec::new();
        for y in 0..3 {
            for x in 0..3 {
                if x != 1 || y != 1 {
                    occupied.push(SurfaceCell::new(x, y, 0));
                }
            }
        }
        let map = extract_surfaces(
            &occupied,
            SurfaceConfig {
                clearance_cells: 1,
                closing_passes: 1,
                ..SurfaceConfig::default()
            },
        );
        assert_eq!(map.inferred, vec![SurfaceCell::new(1, 1, 0)]);
    }

    #[test]
    fn leaves_open_holes_unknown() {
        let occupied = [SurfaceCell::new(0, 0, 0), SurfaceCell::new(1, 0, 0)];
        let map = extract_surfaces(
            &occupied,
            SurfaceConfig {
                clearance_cells: 1,
                closing_passes: 1,
                ..SurfaceConfig::default()
            },
        );
        assert!(map.inferred.is_empty());
    }

    #[test]
    fn closing_respects_known_free_and_headroom() {
        let mut occupied = Vec::new();
        for y in 0..3 {
            for x in 0..3 {
                if x != 1 || y != 1 {
                    occupied.push(SurfaceCell::new(x, y, 0));
                }
            }
        }
        let known_free = [SurfaceCell::new(1, 1, 0)];
        let map = extract_surfaces_with_free(
            &occupied,
            &known_free,
            SurfaceConfig {
                clearance_cells: 1,
                closing_passes: 1,
                ..SurfaceConfig::default()
            },
        );
        assert!(map.inferred.is_empty());
        assert_eq!(map.observed.len(), occupied.len());

        occupied.push(SurfaceCell::new(1, 1, 1));
        let map = extract_surfaces(
            &occupied,
            SurfaceConfig {
                clearance_cells: 1,
                closing_passes: 1,
                ..SurfaceConfig::default()
            },
        );
        assert!(map.inferred.is_empty());
    }

    #[test]
    fn respects_fractional_closing_radius() {
        let mut occupied = Vec::new();
        for y in 0..6 {
            for x in 0..6 {
                if x == 0 || x == 5 || y == 0 || y == 5 {
                    occupied.push(SurfaceCell::new(x, y, 0));
                }
            }
        }
        let map = extract_surfaces(
            &occupied,
            SurfaceConfig {
                clearance_cells: 1,
                closing_radius_cells: 1.5,
                ..SurfaceConfig::default()
            },
        );
        assert!(map.inferred.contains(&SurfaceCell::new(1, 1, 0)));
    }

    #[test]
    fn builds_sparse_nodes_and_deduplicated_edges() {
        let cells = [
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(1, 0, 0),
            SurfaceCell::new(2, 0, 0),
            SurfaceCell::new(3, 0, 0),
        ];
        let graph = edges::build_graph(
            &cells,
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 4,
                ..GraphConfig::default()
            },
        );
        assert_eq!(graph.nodes.len(), 2);
        assert_eq!(graph.edges.len(), 1);
        assert!(graph.edges[0].corridor_len >= 2);
    }

    #[test]
    fn corridors_follow_surface_predecessors() {
        let cells: Vec<_> = (0..12).map(|x| SurfaceCell::new(x, 0, 0)).collect();
        let graph = edges::build_graph(
            &cells,
            GraphConfig {
                node_spacing_cells: 3,
                max_link_cells: 1,
                ..GraphConfig::default()
            },
        );
        assert!(graph.nodes.len() >= 3);
        assert!(!graph.edges.is_empty());
        assert!(graph.edges.iter().any(|edge| edge.corridor_len > 2));
    }

    #[test]
    fn graph_does_not_bridge_separate_surface_components() {
        let mut cells = Vec::new();
        for x in 0..3 {
            for y in 0..3 {
                cells.push(SurfaceCell::new(x, y, 0));
                cells.push(SurfaceCell::new(x + 10, y, 0));
            }
        }
        let graph = edges::build_graph(
            &cells,
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 1,
                ..GraphConfig::default()
            },
        );
        assert!(graph.edges.iter().all(|edge| {
            let a = graph.nodes[edge.a as usize].cell;
            let b = graph.nodes[edge.b as usize].cell;
            (a.x - b.x).abs() < 5
        }));
    }

    #[test]
    fn incremental_graph_repairs_edges_inside_window() {
        let cells = (0..12)
            .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
            .collect::<Vec<_>>();
        let config = GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 1,
            ..GraphConfig::default()
        };
        let mut graph = IncrementalGraph::from_cells(&cells, config);
        let original_edge_ids = graph.edges.keys().copied().collect::<HashSet<_>>();
        let mut updated = cells.clone();
        updated.retain(|cell| cell.x != 5 || cell.y != 1);
        let report = graph.update(&updated, RegionBounds::new(5, 5, 1, 1, 0, 0), config);
        assert!(report.local_repair);
        assert!(report.changed_cells > 0);
        assert!(report.invalidated_edges > 0);
        assert!(graph.cells.contains(&SurfaceCell::new(4, 1, 0)));
        assert!(!graph.cells.contains(&SurfaceCell::new(5, 1, 0)));
        assert!(graph.edges.keys().any(|id| original_edge_ids.contains(id)));
        assert!(graph.edges.values().all(|edge| edge.id
            == crate::stable_graph::edge_id(edge.from, edge.to)
            && !edge.corridor.is_empty()));
    }

    #[test]
    fn incremental_graph_preserves_unchanged_node_cells() {
        let cells = (0..24)
            .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
            .collect::<Vec<_>>();
        let config = GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 1,
            ..GraphConfig::default()
        };
        let mut graph = IncrementalGraph::from_cells(&cells, config);
        let original_ids = graph
            .nodes
            .values()
            .map(|node| (node.cell, node.id))
            .collect::<HashMap<_, _>>();
        let original_nodes = graph
            .nodes
            .iter()
            .map(|(&id, node)| (id, node.cell))
            .collect::<HashMap<_, _>>();
        let outside_edges = graph
            .edges
            .iter()
            .filter(|(_, edge)| {
                let Some(&from) = original_nodes.get(&edge.from) else {
                    return false;
                };
                let Some(&to) = original_nodes.get(&edge.to) else {
                    return false;
                };
                from.x.max(to.x) <= 5 || from.x.min(to.x) >= 17
            })
            .map(|(&id, edge)| (id, edge.clone()))
            .collect::<Vec<_>>();
        let mut updated = cells.clone();
        updated.retain(|cell| !(cell.x == 11 && cell.y == 1));
        graph.update(&updated, RegionBounds::new(11, 11, 1, 1, 0, 0), config);
        for node in graph.nodes.values() {
            if let Some(&id) = original_ids.get(&node.cell) {
                assert_eq!(node.id, id, "regional repair changed a stable node id");
            }
        }
        for (id, edge) in outside_edges {
            assert_eq!(
                graph.edges.get(&id),
                Some(&edge),
                "regional repair changed an outside edge"
            );
        }
        assert!(
            graph_route_limited(
                &graph.to_surface_graph(),
                SurfaceCell::new(0, 1, 0),
                SurfaceCell::new(23, 1, 0),
                None,
                None,
            )
            .is_some(),
            "regional Voronoi repair dropped a valid boundary route"
        );
    }

    #[test]
    fn incremental_graph_falls_back_when_update_removes_the_local_graph() {
        let cells = (0..4)
            .map(|x| SurfaceCell::new(x, 0, 0))
            .collect::<Vec<_>>();
        let config = GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 1,
            ..GraphConfig::default()
        };
        let mut graph = IncrementalGraph::from_cells(&cells, config);
        let report = graph.update(&[], RegionBounds::new(0, 3, 0, 0, 0, 0), config);
        assert!(report.global_fallback);
        assert!(!report.local_repair);
        assert!(graph.nodes.is_empty());
        assert!(graph.edges.is_empty());
    }

    #[test]
    fn update_region_matches_full_surface_rebuild_and_reuses_nodes() {
        let mut occupied = Vec::new();
        for x in 0..10 {
            for y in 0..3 {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
        }
        let surface_config = SurfaceConfig::default();
        let graph_config = GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 1,
            ..GraphConfig::default()
        };
        let mut artifact = build_artifact(&occupied, surface_config, graph_config);
        let mut known_free = Vec::new();
        let old_ids: HashMap<SurfaceCell, u32> = artifact
            .graph
            .nodes
            .iter()
            .map(|node| (node.cell, node.id))
            .collect();
        let mut incremental_graph = IncrementalGraph::from_cells(
            &artifact
                .surface
                .observed
                .iter()
                .chain(artifact.surface.inferred.iter())
                .copied()
                .collect::<Vec<_>>(),
            graph_config,
        );

        let report = update_region(
            &mut artifact,
            &mut occupied,
            &mut known_free,
            RegionBounds::new(2, 2, 1, 1, 0, 0),
            &[],
            &[],
            surface_config,
            graph_config,
            &mut incremental_graph,
        );
        let expected = build_artifact(&occupied, surface_config, graph_config);
        assert_eq!(artifact.surface, expected.surface);
        assert!(!report.graph_rebuilt_globally);
        assert!(report.affected_nodes > 0);
        assert!(report.route_replan_required);
        assert!(report.preserved_nodes > 0);
        assert!(report.reused_nodes > 0);
        for node in &artifact.graph.nodes {
            if let Some(&old_id) = old_ids.get(&node.cell) {
                assert_eq!(node.id, old_id);
            }
        }
    }

    #[test]
    fn planner_state_owns_source_and_artifact_together() {
        let occupied = (0..4)
            .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
            .collect::<Vec<_>>();
        let mut state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig::default(),
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 1,
                ..GraphConfig::default()
            },
        );
        assert!(state.incremental_graph.is_none());
        let mut eager = PlannerState::new(
            state.occupied.clone(),
            state.known_free.clone(),
            state.surface_config,
            state.graph_config,
        );
        eager.incremental_graph = Some(IncrementalGraph::from_cells(
            &graph_cells(&eager.artifact.surface),
            eager.graph_config,
        ));
        let expected_report = eager
            .update_region(RegionBounds::new(1, 1, 1, 1, 0, 0), &[], &[])
            .unwrap();
        let report = state
            .update_region(RegionBounds::new(1, 1, 1, 1, 0, 0), &[], &[])
            .unwrap();
        assert!(state.incremental_graph.is_some());
        assert_eq!(report, expected_report);
        assert_eq!(state.artifact, eager.artifact);
        let start = SurfaceCell::new(0, 0, 0);
        let goal = SurfaceCell::new(3, 2, 0);
        let route = graph_route(&state.artifact.graph, start, goal).unwrap();
        assert_eq!(
            route,
            graph_route(&eager.artifact.graph, start, goal).unwrap()
        );
        assert!(!report.graph_rebuilt_globally);
        assert!(state
            .occupied()
            .iter()
            .all(|cell| *cell != SurfaceCell::new(1, 1, 0)));
        assert!(state
            .artifact()
            .surface
            .observed
            .contains(&SurfaceCell::new(0, 0, 0)));
    }

    #[test]
    fn surface_and_cached_graph_artifacts_reject_source_updates() {
        let observed = vec![SurfaceCell::new(0, 0, 0), SurfaceCell::new(2, 0, 0)];
        let inferred = vec![SurfaceCell::new(1, 0, 0)];
        let config = GraphConfig::default();
        let surface = PlannerState::from_surface(observed.clone(), inferred.clone(), config);
        let restored =
            PlannerState::from_graph(observed, inferred, surface.artifact.graph.clone(), config);
        for state in [surface, restored] {
            let before = state.artifact.clone();
            let mut handle = LtMlsArtifactHandle { state, revision: 7 };
            assert!(handle
                .state
                .update_region(RegionBounds::new(0, 0, 0, 0, 0, 0), &[], &[])
                .is_err());
            let free = LtMlsCell { x: 0, y: 0, z: 0 };
            let mut report = LtMlsUpdateReport {
                revision: 99,
                ..LtMlsUpdateReport::default()
            };
            let status = unsafe {
                lt_mls_artifact_update(
                    &mut handle,
                    LtMlsRegion::default(),
                    std::ptr::null(),
                    0,
                    &free,
                    1,
                    &mut report,
                )
            };
            assert_eq!(status, -2);
            assert_eq!(handle.state.artifact, before);
            assert!(handle.state.incremental_graph.is_none());
            assert_eq!(handle.revision, 7);
            assert_eq!(report.revision, 99);
        }
    }

    #[test]
    fn planner_state_builds_graph_from_surface_config() {
        let occupied = (0..12)
            .map(|x| SurfaceCell::new(x, 0, 0))
            .collect::<Vec<_>>();
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 1,
                closing_passes: 1,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 3,
                max_link_cells: 1,
                ..GraphConfig::default()
            },
        );
        assert!(state.artifact().graph.nodes.len() >= 3);
        assert!(!state.artifact().graph.edges.is_empty());
    }

    #[test]
    fn update_tall_columns() {
        let mut occupied = (0..24)
            .flat_map(|x| (0..5).map(move |y| SurfaceCell::new(x, y, 0)))
            .collect::<Vec<_>>();
        occupied.extend((1..=100).map(|z| SurfaceCell::new(12, 2, z)));
        let surface_config = SurfaceConfig {
            clearance_cells: 8,
            ..SurfaceConfig::default()
        };
        for z in [1, 40, 99] {
            let mut state = PlannerState::new(
                occupied.clone(),
                Vec::new(),
                surface_config,
                GraphConfig::default(),
            );
            state.update_region(RegionBounds::new(12, 12, 2, 2, z, z), &[], &[]).unwrap();
            let full =
                extract_surfaces(state.occupied(), surface_config);
            assert_eq!(
                state.artifact().surface,
                full,
                "truncated wall at edit height {z}"
            );
        }
    }

    #[test]
    fn update_closing_context() {
        let surface_config = SurfaceConfig {
            clearance_cells: 3,
            closing_passes: 2,
            ..SurfaceConfig::default()
        };
        let occupied = (0..24)
            .flat_map(|x| {
                (0..12).flat_map(move |y| {
                    [0, 12].into_iter().filter_map(move |z| {
                        let hole = (10..=11).contains(&x) && (5..=6).contains(&y);
                        (!hole).then_some(SurfaceCell::new(x, y, z))
                    })
                })
            })
            .collect::<Vec<_>>();
        let mut state =
            PlannerState::new(occupied, Vec::new(), surface_config, GraphConfig::default());
        for cell in [SurfaceCell::new(8, 4, 0), SurfaceCell::new(14, 7, 12)] {
            state.update_region(
                RegionBounds::new(cell.x, cell.x, cell.y, cell.y, cell.z, cell.z),
                &[],
                &[],
            ).unwrap();
            let full =
                extract_surfaces(state.occupied(), surface_config);
            assert_eq!(state.artifact().surface, full);
        }
    }

    #[test]
    fn update_source_states() {
        let hole = SurfaceCell::new(4, 4, 0);
        let occupied = (0..9)
            .flat_map(|x| (0..9).map(move |y| SurfaceCell::new(x, y, 0)))
            .filter(|cell| *cell != hole)
            .collect::<Vec<_>>();
        let surface_config = SurfaceConfig {
            closing_passes: 1,
            ..SurfaceConfig::default()
        };
        let mut state =
            PlannerState::new(occupied, Vec::new(), surface_config, GraphConfig::default());
        let region = RegionBounds::new(4, 4, 4, 4, 0, 0);
        for (occupied, free) in [
            (vec![], vec![hole]),
            (vec![], vec![]),
            (vec![hole], vec![]),
            (vec![], vec![]),
        ] {
            state.update_region(region, &occupied, &free).unwrap();
            assert_eq!(state.known_free(), free.as_slice());
            assert_eq!(state.occupied().contains(&hole), occupied.contains(&hole));
            let full =
                extract_surfaces(state.occupied(), surface_config);
            assert_eq!(state.artifact().surface, full);
        }
    }

    #[test]
    fn restored_ids() {
        let cells = (0..24)
            .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
            .collect::<Vec<_>>();
        let config = GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 1,
            ..GraphConfig::default()
        };
        let mut graph = build_graph(&cells, config);
        for node in &mut graph.nodes {
            node.id += 100;
        }
        for edge in &mut graph.edges {
            edge.a += 100;
            edge.b += 100;
        }
        let original_ids = graph
            .nodes
            .iter()
            .map(|node| (node.cell, node.id))
            .collect::<HashMap<_, _>>();
        let mut state = PlannerState::from_graph(cells.clone(), Vec::new(), graph, config);
        assert!(state.incremental_graph.is_none());
        state.set_geometry(cells, Vec::new(), SurfaceConfig::default());
        state.update_region(RegionBounds::new(11, 11, 1, 1, 0, 0), &[], &[]).unwrap();
        assert!(state.incremental_graph.is_some());
        for node in &state.artifact.graph.nodes {
            if let Some(&id) = original_ids.get(&node.cell) {
                assert_eq!(node.id, id);
            }
        }
    }

    #[test]
    fn ffi_create_from_pcd_bounds_and_ground_query() {
        let mut pcd = String::from(
            "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n",
        );
        for ix in 0..10 {
            for iy in 0..6 {
                pcd.push_str(&format!(
                    "{:.2} {:.2} 0.05\n",
                    ix as f64 * 0.2 + 0.1,
                    iy as f64 * 0.2 + 0.1
                ));
            }
        }
        let path = std::env::temp_dir().join(format!(
            "lingtu_mls_ffi_test_{}.pcd",
            std::process::id()
        ));
        std::fs::write(&path, pcd.as_bytes()).unwrap();
        let c_path = std::ffi::CString::new(path.to_str().unwrap()).unwrap();
        let surface_cfg = LtMlsConfig {
            clearance_cells: 3,
            closing_passes: 0,
            closing_radius_cells: 0.0,
        };
        let graph_cfg = LtMlsGraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 2,
            wall_clearance_cells: 0,
            wall_buffer_cells: 0,
            wall_buffer_weight: 0.0,
            step_penalty_weight: 0.0,
            max_slope: 0.57735,
            max_step_cells: 2,
            horizontal_hop_cells: 2,
        };
        let mut handle: *mut LtMlsArtifactHandle = std::ptr::null_mut();
        let status = unsafe {
            lt_mls_artifact_create_from_pcd(
                c_path.as_ptr(),
                0.20,
                &surface_cfg,
                &graph_cfg,
                7,
                &mut handle,
            )
        };
        let _ = std::fs::remove_file(&path);
        assert_eq!(status, 0);
        assert!(!handle.is_null());

        let mut bounds = LtMlsMetricRegion::default();
        assert_eq!(unsafe { lt_mls_artifact_bounds(handle, &mut bounds) }, 1);
        assert!((bounds.min.x - 0.1).abs() < 1e-6);
        assert!((bounds.max.x - 1.9).abs() < 1e-6);

        let gcfg = LtMlsGroundConfig {
            robot_radius: 0.15,
            ..LtMlsGroundConfig::default()
        };
        let start = LtMlsPose {
            point: LtMlsPoint {
                x: 0.1,
                y: 0.5,
                z: 0.00,
            },
            yaw: 0.0,
            has_yaw: 0,
        };
        let goal = LtMlsPose {
            point: LtMlsPoint {
                x: 1.9,
                y: 0.5,
                z: 0.00,
            },
            yaw: 1.5,
            has_yaw: 1,
        };
        let mut out = LtMlsPoseBuffer::default();
        let qstatus = unsafe {
            lt_mls_artifact_query_ground(
                handle,
                start,
                goal,
                &gcfg,
                std::ptr::null(),
                0,
                None,
                std::ptr::null_mut(),
                &mut out,
            )
        };
        assert_eq!(qstatus, 0);
        assert_eq!(out.len, 2);
        let poses = unsafe { std::slice::from_raw_parts(out.ptr, out.len as usize) };
        assert!((poses[0].point.z - 0.00).abs() < 1e-6);
        assert!((poses[1].point.z - 0.00).abs() < 1e-6);
        assert_eq!(poses[1].has_yaw, 1);

        // Dynamic blocked region forces a detour via the exact same FFI call.
        let blocked = [LtMlsMetricRegion {
            min: LtMlsPoint {
                x: 0.8,
                y: 0.3,
                z: 0.0,
            },
            max: LtMlsPoint {
                x: 1.2,
                y: 0.7,
                z: 1.0,
            },
        }];
        let qstatus2 = unsafe {
            lt_mls_artifact_query_ground(
                handle,
                start,
                goal,
                &gcfg,
                blocked.as_ptr(),
                blocked.len() as u64,
                None,
                std::ptr::null_mut(),
                &mut out,
            )
        };
        assert_eq!(qstatus2, 0);
        assert!(out.len > 2);

        unsafe {
            lt_mls_free_pose_buffer(&mut out);
            lt_mls_artifact_free(handle);
        }
    }

    #[test]
    fn ffi_cache_save_load_and_column_grid_occupied_lookup() {
        assert_eq!(lt_mls_abi_version(), 13);
        let occupied = (0..8)
            .flat_map(|x| (0..6).map(move |y| SurfaceCell::new(x, y, 0)))
            .chain([SurfaceCell::new(3, 3, 5), SurfaceCell::new(3, 3, 10)])
            .collect();
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 3,
                ..SurfaceConfig::default()
            },
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 2,
                wall_clearance_cells: 1,
                ..GraphConfig::default()
            },
        );
        let handle = LtMlsArtifactHandle { state, revision: 9 };

        // ColumnGrid lookup in lt_mls_artifact_occupied.
        unsafe {
            assert_eq!(lt_mls_artifact_occupied(&handle, 3, 3, 5, 5), 1);
            assert_eq!(lt_mls_artifact_occupied(&handle, 3, 3, 4, 6), 1);
            assert_eq!(lt_mls_artifact_occupied(&handle, 3, 3, 6, 9), 0);
            assert_eq!(lt_mls_artifact_occupied(&handle, 3, 3, 9, 10), 1);
            assert_eq!(lt_mls_artifact_occupied(&handle, 3, 3, 6, 4), 0);
            assert_eq!(lt_mls_artifact_occupied(&handle, 99, 99, -10, 10), 0);
        }

        let cache_path = std::env::temp_dir().join(format!(
            "lingtu_mls_ffi_cache_{}.bin",
            std::process::id()
        ));
        let c_path = std::ffi::CString::new(cache_path.to_str().unwrap()).unwrap();
        let map_id = std::ffi::CString::new("campus_f1").unwrap();
        let frame_id = std::ffi::CString::new("map").unwrap();
        let profile = [0.20_f64, 0.25, 0.45];
        let meta = LtMlsCacheMeta {
            map_id: map_id.as_ptr(),
            content_epoch: 11,
            frame_id: frame_id.as_ptr(),
            source_file_size: 4096,
            source_mtime_ns: 123456789,
            profile: profile.as_ptr(),
            profile_len: profile.len() as u64,
        };
        assert_eq!(
            unsafe { lt_mls_artifact_save_file(&handle, c_path.as_ptr(), &meta) },
            0
        );

        let mut loaded: *mut LtMlsArtifactHandle = std::ptr::null_mut();
        assert_eq!(
            unsafe { lt_mls_artifact_load_file(c_path.as_ptr(), &meta, &mut loaded) },
            0
        );
        assert!(!loaded.is_null());
        unsafe {
            assert_eq!(lt_mls_artifact_occupied(loaded, 3, 3, 5, 5), 1);
            assert_eq!(lt_mls_artifact_occupied(loaded, 3, 3, 6, 9), 0);
            lt_mls_artifact_free(loaded);
        }

        // Mismatch returns 1 and leaves out null.
        let mut wrong_meta = meta;
        wrong_meta.content_epoch = 12;
        loaded = std::ptr::null_mut();
        assert_eq!(
            unsafe { lt_mls_artifact_load_file(c_path.as_ptr(), &wrong_meta, &mut loaded) },
            1
        );
        assert!(loaded.is_null());

        let _ = std::fs::remove_file(&cache_path);
    }

    #[test]
    fn metric_query_accepts_exact_f64_min_bound_at_point_nine() {
        let occupied: Vec<_> = (9..=20)
            .flat_map(|x| (-2..=2).map(move |y| SurfaceCell::new(x, y, 0)))
            .collect();
        let state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 5,
                ..SurfaceConfig::default()
            },
            GraphConfig::default(),
        );
        let handle = LtMlsArtifactHandle { state, revision: 1 };
        let start = LtMlsPose {
            point: LtMlsPoint {
                x: 0.90,
                y: 0.05,
                z: 0.45,
            },
            ..LtMlsPose::default()
        };
        let goal = LtMlsPose {
            point: LtMlsPoint {
                x: 1.90,
                y: 0.05,
                z: 0.45,
            },
            ..LtMlsPose::default()
        };
        let geometry = LtMlsGeometry {
            config: LtMlsMetricConfig {
                resolution: 0.10,
                robot_radius: 0.05,
                below: 0.05,
                above: 0.30,
                support_height: 0.35,
                support_tolerance: 0.05,
                max_step: 0.30,
                ground_support: 1,
                actual_start: 1,
                start,
                min: LtMlsPoint {
                    x: 0.90,
                    y: -0.20,
                    z: 0.0,
                },
                max: LtMlsPoint {
                    x: 2.10,
                    y: 0.30,
                    z: 2.0,
                },
                ..LtMlsMetricConfig::default()
            },
            regions: std::ptr::null(),
            regions_len: 0,
            preblocked: std::ptr::null(),
            preblocked_len: 0,
            cancel: None,
            context: std::ptr::null_mut(),
        };
        let mut route = LtMlsPoseBuffer::default();
        let status = unsafe {
            lt_mls_artifact_query_metric(&handle, start, goal, 0, 5000, &geometry, &mut route)
        };
        assert_eq!(status, 0);
        let poses = unsafe { std::slice::from_raw_parts(route.ptr, route.len as usize) };
        assert_eq!(poses.first().unwrap().point.x, 0.90);
        assert_eq!(poses.last().unwrap().point.x, 1.90);
        unsafe { lt_mls_free_pose_buffer(&mut route) };
    }

    #[test]
    fn ffi_project_slice_matches_cell_by_cell_and_o1_geometry_queries() {
        let mut occupied = Vec::new();
        for x in -8..=8 {
            for y in -6..=6 {
                // Leave a 1-cell hole at (0, 0) on lower floor (repaired by closing)
                // and a large unsupported hole in (-6..=-4, -4..=-2).
                let big_hole = (-6..=-4).contains(&x) && (-4..=-2).contains(&y);
                let small_hole = x == 0 && y == 0;
                if !big_hole && !small_hole {
                    occupied.push(SurfaceCell::new(x, y, -1));
                }
                occupied.push(SurfaceCell::new(x, y, 10));
            }
        }
        // Wall at x = 4, y = -2..=2, z = 0..=2 and overhead block at (-2, 2, 1).
        for y in -2..=2 {
            for z in 0..=2 {
                occupied.push(SurfaceCell::new(4, y, z));
            }
        }
        occupied.push(SurfaceCell::new(-2, 2, 1));

        let state = PlannerState::new(
            occupied.clone(),
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 3,
                closing_passes: 1,
                closing_radius_cells: 1.0,
            },
            GraphConfig::default(),
        );
        let handle = LtMlsArtifactHandle { state, revision: 1 };

        // Verify O(1) below, occupied_below, region_occupied, and height against brute force.
        for x in -8..=8 {
            for y in -6..=6 {
                let mut got_occ_below = 0i32;
                let st = unsafe { lt_mls_artifact_occupied_below(&handle, x, y, 5, &mut got_occ_below) };
                let exp_occ_below = occupied
                    .iter()
                    .filter(|c| c.x == x && c.y == y && c.z < 5)
                    .map(|c| c.z)
                    .max();
                assert_eq!(st, i32::from(exp_occ_below.is_some()));
                if let Some(v) = exp_occ_below {
                    assert_eq!(got_occ_below, v);
                }
            }
        }
        unsafe {
            assert_eq!(
                lt_mls_artifact_region_occupied(
                    &handle,
                    LtMlsRegion {
                        min_x: 4,
                        max_x: 4,
                        min_y: 0,
                        max_y: 0,
                        min_z: 1,
                        max_z: 2
                    }
                ),
                1
            );
            assert_eq!(
                lt_mls_artifact_region_occupied(
                    &handle,
                    LtMlsRegion {
                        min_x: -6,
                        max_x: -5,
                        min_y: -4,
                        max_y: -3,
                        min_z: -1,
                        max_z: 5
                    }
                ),
                0
            );
        }

        let res = 0.20_f64;
        let rows = 13i32;
        let cols = 17i32;
        for &(ground_support, body_collision, ref_z_cell, low_z, high_z) in &[
            (1u8, 1u8, 0i32, 0i32, 2i32),
            (1u8, 0u8, 0i32, 0i32, 2i32),
            (0u8, 1u8, 0i32, 1i32, 2i32), // ref_z_cell outside [low_z, high_z]
            (0u8, 0u8, 1i32, 0i32, 2i32),
        ] {
            let cfg = LtMlsSliceConfig {
                min_x: -8,
                min_y: -6,
                ref_z_cell,
                low_z,
                high_z,
                rows,
                cols,
                resolution: res,
                robot_radius: 0.25,
                expected_ground: 0.0,
                support_tolerance: 0.20,
                ground_support,
                body_collision,
            };
            let mut batched = vec![99u8; (rows * cols) as usize];
            let status = unsafe {
                lt_mls_artifact_project_slice(
                    &handle,
                    &cfg,
                    None,
                    std::ptr::null_mut(),
                    batched.as_mut_ptr(),
                    batched.len() as u64,
                )
            };
            assert_eq!(status, 0);

            // Reference cell-by-cell projection via lt_mls_artifact_occupied + lt_mls_artifact_height.
            let radius_cells = ((cfg.robot_radius / res - 1e-9).ceil() as i32).max(0);
            let radius_sq = cfg.robot_radius * cfg.robot_radius;
            let mut expected = vec![0u8; (rows * cols) as usize];
            for row in 0..rows {
                for col in 0..cols {
                    let x = cfg.min_x + col;
                    let y = cfg.min_y + row;
                    let mut h = 0.0;
                    let supported = ground_support == 0
                        || unsafe {
                            lt_mls_artifact_height(
                                &handle,
                                x,
                                y,
                                cfg.expected_ground,
                                cfg.support_tolerance,
                                res,
                                &mut h,
                            )
                        } == 1;
                    let mut blocked =
                        unsafe { lt_mls_artifact_occupied(&handle, x, y, ref_z_cell, ref_z_cell) }
                            != 0;
                    if !blocked && body_collision != 0 {
                        'outer: for dx in -radius_cells..=radius_cells {
                            for dy in -radius_cells..=radius_cells {
                                if (dx as f64 * res).powi(2) + (dy as f64 * res).powi(2)
                                    > radius_sq + 1e-9
                                {
                                    continue;
                                }
                                for gz in low_z..=high_z {
                                    if unsafe {
                                        lt_mls_artifact_occupied(&handle, x + dx, y + dy, gz, gz)
                                    } != 0
                                    {
                                        blocked = true;
                                        break 'outer;
                                    }
                                }
                            }
                        }
                    }
                    expected[(row * cols + col) as usize] = if !blocked && supported {
                        1
                    } else if blocked {
                        2
                    } else {
                        0
                    };
                }
            }
            assert_eq!(
                batched, expected,
                "slice parity mismatch gs={ground_support} bc={body_collision} ref={ref_z_cell}"
            );
        }

        // Cancellation returns 3 cleanly.
        unsafe extern "C" fn always_cancel(_: *mut std::ffi::c_void) -> i32 {
            1
        }
        let cfg = LtMlsSliceConfig {
            min_x: -8,
            min_y: -6,
            ref_z_cell: 0,
            low_z: 0,
            high_z: 2,
            rows,
            cols,
            resolution: res,
            robot_radius: 0.25,
            expected_ground: 0.0,
            support_tolerance: 0.20,
            ground_support: 1,
            body_collision: 1,
        };
        let mut buf = vec![0u8; (rows * cols) as usize];
        let cancelled = unsafe {
            lt_mls_artifact_project_slice(
                &handle,
                &cfg,
                Some(always_cancel),
                std::ptr::null_mut(),
                buf.as_mut_ptr(),
                buf.len() as u64,
            )
        };
        assert_eq!(cancelled, 3);
    }
}
