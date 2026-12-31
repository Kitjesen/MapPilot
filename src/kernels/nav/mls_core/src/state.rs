use std::sync::Arc;

use crate::adjacency::{self, CsrAdjacency, MetricStep};
use crate::fast_grid::ColumnGrid;
use crate::ground_query::{self, GroundQueryFailure};
use crate::nodes::{MetricOccClearance, MIN_COMPONENT_CELLS};
use crate::pcd::{self, MetricBounds, PcdError};
use crate::surfaces::MetricOccupied;
#[cfg(test)]
use crate::SurfaceGraph;
use crate::{
    edges, query, route_check, surfaces, GraphConfig, LtMlsGroundConfig, LtMlsMetricRegion,
    LtMlsPose, PlannerArtifact, RegionBounds, RegionUpdateReport, SurfaceCell, SurfaceConfig,
    SurfaceMap,
};

/// Persistent Rust-side planner state for map updates.
///
/// Product and mapd adapters can own this value across queries. It keeps the
/// source evidence beside the prepared artifact so an update cannot silently
/// rebuild from a different occupied/free snapshot.
pub struct PlannerState {
    pub(crate) occupied: Vec<SurfaceCell>,
    /// Per-voxel mean elevation (`mean_z`, meters) aligned 1:1 with `occupied` for PCD maps.
    pub(crate) occupied_z: Vec<f32>,
    /// Per-voxel bottom elevation (`min_z`, meters) aligned 1:1 with `occupied` for PCD maps.
    pub(crate) occupied_min_z: Vec<f32>,
    /// Per-voxel top elevation (`max_z`, meters) aligned 1:1 with `occupied` for conservative headroom.
    pub(crate) occupied_max_z: Vec<f32>,
    /// Metric step limit (meters) used when building the prepared graph (`0.0` = integer-cell mode).
    pub(crate) metric_step_limit_m: f32,
    /// Metric headroom clearance (meters) used for surface extraction & wall tests (`0.0` = integer-cell mode).
    pub(crate) metric_clearance_m: f32,
    /// Continuous metric wall clearance in cells (`0.0` = fall back to `graph_config.wall_clearance_cells`).
    pub(crate) metric_wall_clearance_cells: f32,
    /// Optional walked mapping trajectory persisted across live `ClearObserved` rebuilds.
    pub(crate) trajectory: Vec<[f64; 3]>,
    /// Support height hint paired with `trajectory` for sensor height fallback.
    pub(crate) support_height_hint_m: f64,
    pub(crate) surface_config: SurfaceConfig,
    pub(crate) graph_config: GraphConfig,
    pub(crate) artifact: PlannerArtifact,
    pub(crate) surface_source: bool,
    pub(crate) bounds: Option<MetricBounds>,
    pub(crate) resolution: Option<f64>,
    pub(crate) query_surface: std::sync::OnceLock<query::Surface>,
    pub(crate) geometry_index: std::sync::OnceLock<route_check::Index>,
}

/// Linear sorted-slice intersection retaining only cells present in `keep_sorted`.
fn retain_in_sorted(cells: &mut Vec<SurfaceCell>, keep_sorted: &[SurfaceCell]) {
    let mut j = 0usize;
    cells.retain(|&c| {
        while j < keep_sorted.len() && keep_sorted[j] < c {
            j += 1;
        }
        j < keep_sorted.len() && keep_sorted[j] == c
    });
}

/// Prune tiny isolated surface components with `< MIN_COMPONENT_CELLS` connected
/// cells (matching DimOS `MIN_COMPONENT_CELLS = 4`) before Voronoi node placement
/// and `.nav/` cache serialization, remapping CSR adjacency in O(V + E).
fn prune_small_surface_components(
    surface: &mut SurfaceMap,
    all_cells: &mut Vec<SurfaceCell>,
    surface_z: &mut Option<Vec<f32>>,
    columns: &mut Arc<ColumnGrid<(i32, u32)>>,
    adjacency: &mut CsrAdjacency,
) {
    let n = all_cells.len();
    if n < MIN_COMPONENT_CELLS {
        return;
    }
    let mut seen = vec![false; n];
    let mut keep = vec![false; n];
    let mut stack = Vec::with_capacity(64);
    let mut comp = Vec::with_capacity(64);
    let mut kept_count = 0usize;
    for seed in 0..n {
        if seen[seed] {
            continue;
        }
        seen[seed] = true;
        stack.clear();
        comp.clear();
        stack.push(seed);
        comp.push(seed);
        while let Some(u) = stack.pop() {
            for &(v_u32, _) in adjacency.neighbors(u) {
                let v = v_u32 as usize;
                if !seen[v] {
                    seen[v] = true;
                    stack.push(v);
                    comp.push(v);
                }
            }
        }
        if comp.len() >= MIN_COMPONENT_CELLS {
            kept_count += comp.len();
            for &idx in &comp {
                keep[idx] = true;
            }
        }
    }
    if kept_count == 0 || kept_count == n {
        return;
    }

    let mut old_to_new = vec![u32::MAX; n];
    let mut new_cells = Vec::with_capacity(kept_count);
    let mut new_z = surface_z.as_ref().map(|_| Vec::with_capacity(kept_count));
    for i in 0..n {
        if keep[i] {
            old_to_new[i] = new_cells.len() as u32;
            new_cells.push(all_cells[i]);
            if let (Some(dst), Some(src)) = (new_z.as_mut(), surface_z.as_ref()) {
                dst.push(src[i]);
            }
        }
    }
    let mut offsets = Vec::with_capacity(kept_count + 1);
    let mut edges_out = Vec::with_capacity(adjacency.edge_count().min(kept_count.saturating_mul(16)));
    offsets.push(0u32);
    for old_i in 0..n {
        if !keep[old_i] {
            continue;
        }
        for &(nb_u32, cost) in adjacency.neighbors(old_i) {
            let new_nb = old_to_new[nb_u32 as usize];
            if new_nb != u32::MAX {
                edges_out.push((new_nb, cost));
            }
        }
        offsets.push(edges_out.len() as u32);
    }

    retain_in_sorted(&mut surface.observed, &new_cells);
    retain_in_sorted(&mut surface.inferred, &new_cells);
    *all_cells = new_cells;
    *surface_z = new_z;
    *columns = Arc::new(ColumnGrid::from_sorted_indexed(all_cells));
    *adjacency = CsrAdjacency::from_parts(offsets, edges_out);
}

#[allow(clippy::too_many_arguments)]
fn build_prepared(
    occupied: &[SurfaceCell],
    occupied_z: &[f32],
    occupied_min_z: &[f32],
    occupied_max_z: &[f32],
    metric_step_limit_m: f32,
    metric_clearance_m: f32,
    metric_wall_clearance_cells: f32,
    surface_config: SurfaceConfig,
    graph_config: GraphConfig,
    resolution: Option<f64>,
    trajectory: &[[f64; 3]],
    support_height_hint_m: f64,
) -> (PlannerArtifact, query::Surface, route_check::Index) {
    let step_cells = if graph_config.max_step_cells > 0 {
        graph_config
            .max_link_cells
            .max(1)
            .min(graph_config.max_step_cells)
    } else {
        graph_config.max_link_cells.max(1)
    };
    let res = resolution.unwrap_or(0.20);
    let max_z_slice = if occupied_max_z.len() == occupied.len() {
        occupied_max_z
    } else {
        occupied_z
    };
    let use_metric_occ = metric_clearance_m > 0.0
        && !occupied_z.is_empty()
        && occupied_z.len() == occupied.len()
        && occupied_min_z.len() == occupied.len();
    let occ_idx_grid = use_metric_occ.then(|| ColumnGrid::from_sorted_indexed(occupied));
    let metric_occ = occ_idx_grid.as_ref().map(|grid| MetricOccupied {
        grid,
        min_z: occupied_min_z,
        max_z: max_z_slice,
        floor_z: occupied_z,
        clearance_m: metric_clearance_m,
        step_limit_m: metric_step_limit_m,
        resolution: res as f32,
    });
    let (mut surface, occupied_grid, inferred_z) =
        surfaces::extract_surfaces_from_sorted_metric_with_traj(
            occupied,
            &[],
            surface_config,
            resolution,
            step_cells,
            metric_occ,
            trajectory,
            support_height_hint_m,
        );
    let mut all_cells = sorted_graph_cells(&surface);
    let mut precomputed_cols = Arc::new(ColumnGrid::from_sorted_indexed(&all_cells));
    let mut surface_z = compute_surface_z_with_inferred(
        &all_cells,
        occupied,
        occupied_z,
        &surface.inferred,
        inferred_z.as_deref(),
        &precomputed_cols,
        res,
    );
    let adj_metric = surface_z
        .as_deref()
        .and_then(|sz| MetricStep::new(sz, metric_step_limit_m, res));
    let mut adjacency = adjacency::build_adjacency_with_columns_metric(
        &all_cells,
        &precomputed_cols,
        graph_config,
        adj_metric,
    );
    prune_small_surface_components(
        &mut surface,
        &mut all_cells,
        &mut surface_z,
        &mut precomputed_cols,
        &mut adjacency,
    );
    let wall_metric_occ = occ_idx_grid.as_ref().map(|grid| MetricOccClearance {
        grid,
        min_z: occupied_min_z,
        max_z: max_z_slice,
        clearance_m: metric_clearance_m,
    });
    let (graph, cache) = edges::build_graph_with_cache_occupied_metric_cols(
        all_cells,
        surface_z,
        metric_step_limit_m,
        metric_wall_clearance_cells,
        res,
        graph_config,
        &[],
        Some((&occupied_grid, surface_config.clearance_cells)),
        wall_metric_occ,
        Some(precomputed_cols),
        Some(adjacency),
    );
    let surface_grid = Arc::clone(&cache.columns);
    let built_index = route_check::Index::from_grids(occupied_grid, surface_grid);
    let built_query = query::Surface::from_built(cache, &graph, graph_config, true);
    (PlannerArtifact { surface, graph }, built_query, built_index)
}

impl PlannerState {
    #[allow(clippy::too_many_arguments)]
    fn from_sorted_evidence_with_traj(
        occupied: Vec<SurfaceCell>,
        occupied_z: Vec<f32>,
        occupied_min_z: Vec<f32>,
        occupied_max_z: Vec<f32>,
        metric_step_limit_m: f32,
        metric_clearance_m: f32,
        metric_wall_clearance_cells: f32,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
        resolution: Option<f64>,
        bounds: Option<MetricBounds>,
        trajectory: &[[f64; 3]],
        support_height_hint_m: f64,
    ) -> Self {
        let (artifact, built_query, built_index) = build_prepared(
            &occupied,
            &occupied_z,
            &occupied_min_z,
            &occupied_max_z,
            metric_step_limit_m,
            metric_clearance_m,
            metric_wall_clearance_cells,
            surface_config,
            graph_config,
            resolution,
            trajectory,
            support_height_hint_m,
        );
        let query_surface = std::sync::OnceLock::new();
        let _ = query_surface.set(built_query);
        let geometry_index = std::sync::OnceLock::new();
        let _ = geometry_index.set(built_index);
        Self {
            occupied,
            occupied_z,
            occupied_min_z,
            occupied_max_z,
            metric_step_limit_m,
            metric_clearance_m,
            metric_wall_clearance_cells,
            trajectory: trajectory.to_vec(),
            support_height_hint_m,
            surface_config,
            graph_config,
            artifact,
            surface_source: false,
            bounds,
            resolution,
            query_surface,
            geometry_index,
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn from_sorted_evidence(
        occupied: Vec<SurfaceCell>,
        occupied_z: Vec<f32>,
        occupied_min_z: Vec<f32>,
        occupied_max_z: Vec<f32>,
        metric_step_limit_m: f32,
        metric_clearance_m: f32,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
        resolution: Option<f64>,
        bounds: Option<MetricBounds>,
    ) -> Self {
        Self::from_sorted_evidence_with_traj(
            occupied,
            occupied_z,
            occupied_min_z,
            occupied_max_z,
            metric_step_limit_m,
            metric_clearance_m,
            0.0,
            surface_config,
            graph_config,
            resolution,
            bounds,
            &[],
            0.0,
        )
    }

    pub fn new(
        mut occupied: Vec<SurfaceCell>,
        _known_free: Vec<SurfaceCell>,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
    ) -> Self {
        occupied.sort_unstable();
        occupied.dedup();
        Self::from_sorted_evidence(
            occupied,
            Vec::new(),
            Vec::new(),
            Vec::new(),
            0.0,
            0.0,
            surface_config,
            graph_config,
            None,
            None,
        )
    }

    /// Build a complete planner state directly from PCD bytes without OctoMap.
    pub fn from_pcd_bytes(
        bytes: &[u8],
        resolution: f64,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
    ) -> Result<Self, PcdError> {
        Self::from_pcd_bytes_with_metric(bytes, resolution, surface_config, graph_config, 0.0, 0.0)
    }

    #[cfg(test)]
    pub(crate) fn from_pcd_bytes_with_step_limit(
        bytes: &[u8],
        resolution: f64,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
        metric_step_limit_m: f32,
    ) -> Result<Self, PcdError> {
        Self::from_pcd_bytes_with_metric(
            bytes,
            resolution,
            surface_config,
            graph_config,
            metric_step_limit_m,
            0.0,
        )
    }

    pub(crate) fn from_pcd_bytes_with_metric(
        bytes: &[u8],
        resolution: f64,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
        metric_step_limit_m: f32,
        metric_clearance_m: f32,
    ) -> Result<Self, PcdError> {
        let voxel_map = pcd::load_pcd_voxels_from_bytes(bytes, resolution)?;
        let bounds = (voxel_map.point_count > 0).then_some(voxel_map.bounds);
        // `load_pcd_voxels_from_bytes` returns strictly sorted unique cells.
        Ok(Self::from_sorted_evidence(
            voxel_map.occupied,
            voxel_map.occupied_z,
            voxel_map.occupied_min_z,
            voxel_map.occupied_max_z,
            metric_step_limit_m,
            metric_clearance_m,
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
        Self::from_pcd_path_with_metric(path, resolution, surface_config, graph_config, 0.0, 0.0)
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn from_voxel_map_with_metric_and_traj(
        voxel_map: pcd::PcdVoxelMap,
        resolution: f64,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
        metric_step_limit_m: f32,
        metric_clearance_m: f32,
        metric_wall_clearance_cells: f32,
        trajectory: &[[f64; 3]],
        support_height_hint_m: f64,
    ) -> Self {
        let bounds = (voxel_map.point_count > 0).then_some(voxel_map.bounds);
        Self::from_sorted_evidence_with_traj(
            voxel_map.occupied,
            voxel_map.occupied_z,
            voxel_map.occupied_min_z,
            voxel_map.occupied_max_z,
            metric_step_limit_m,
            metric_clearance_m,
            metric_wall_clearance_cells,
            surface_config,
            graph_config,
            Some(resolution),
            bounds,
            trajectory,
            support_height_hint_m,
        )
    }

    pub(crate) fn from_pcd_path_with_metric(
        path: impl AsRef<std::path::Path>,
        resolution: f64,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
        metric_step_limit_m: f32,
        metric_clearance_m: f32,
    ) -> Result<Self, PcdError> {
        let voxel_map = pcd::load_pcd_voxels_from_path(path.as_ref(), resolution)?;
        Ok(Self::from_voxel_map_with_metric_and_traj(
            voxel_map,
            resolution,
            surface_config,
            graph_config,
            metric_step_limit_m,
            metric_clearance_m,
            0.0,
            &[],
            0.0,
        ))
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

    pub fn query_ground_with_cost(
        &self,
        start: LtMlsPose,
        goal: LtMlsPose,
        config: LtMlsGroundConfig,
        blocked_regions: &[LtMlsMetricRegion],
        cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
        cancel: impl FnMut() -> bool,
    ) -> Result<Vec<LtMlsPose>, GroundQueryFailure> {
        ground_query::query_ground_with_cost(
            self,
            start,
            goal,
            config,
            blocked_regions,
            cost_scale,
            cancel,
        )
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
        let cells = sorted_graph_cells(&surface);
        let (graph, cache) = edges::build_graph_with_cache(&cells, graph_config, &[]);
        let built_query = query::Surface::from_built(cache, &graph, graph_config, true);
        let query_surface = std::sync::OnceLock::new();
        let _ = query_surface.set(built_query);
        Self {
            occupied: Vec::new(),
            occupied_z: Vec::new(),
            occupied_min_z: Vec::new(),
            occupied_max_z: Vec::new(),
            metric_step_limit_m: 0.0,
            metric_clearance_m: 0.0,
            metric_wall_clearance_cells: 0.0,
            trajectory: Vec::new(),
            support_height_hint_m: 0.0,
            surface_config: SurfaceConfig::default(),
            graph_config,
            artifact: PlannerArtifact { surface, graph },
            surface_source: true,
            bounds: None,
            resolution: None,
            query_surface,
            geometry_index: std::sync::OnceLock::new(),
        }
    }

    #[cfg(test)]
    pub(crate) fn from_graph(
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
        let built_query = query::Surface::from_test_graph(&surface, &graph, graph_config);
        let query_surface = std::sync::OnceLock::new();
        let _ = query_surface.set(built_query);
        Self {
            occupied: Vec::new(),
            occupied_z: Vec::new(),
            occupied_min_z: Vec::new(),
            occupied_max_z: Vec::new(),
            metric_step_limit_m: 0.0,
            metric_clearance_m: 0.0,
            metric_wall_clearance_cells: 0.0,
            trajectory: Vec::new(),
            support_height_hint_m: 0.0,
            surface_config: SurfaceConfig::default(),
            graph_config,
            artifact: PlannerArtifact { surface, graph },
            surface_source: true,
            bounds: None,
            resolution: None,
            query_surface,
            geometry_index: std::sync::OnceLock::new(),
        }
    }

    #[inline]
    pub(crate) fn query_surface(&self) -> &query::Surface {
        self.query_surface
            .get()
            .expect("PlannerState query_surface initialized")
    }

    pub fn artifact(&self) -> &PlannerArtifact {
        &self.artifact
    }

    pub fn occupied(&self) -> &[SurfaceCell] {
        &self.occupied
    }

    /// Replace occupied/free source evidence. Extracted-surface artifacts reject source updates.
    pub fn update_region(
        &mut self,
        region: RegionBounds,
        replacement_occupied: &[SurfaceCell],
        replacement_known_free: &[SurfaceCell],
    ) -> Result<RegionUpdateReport, &'static str> {
        self.update_region_with_z(region, replacement_occupied, None, replacement_known_free)
    }

    fn column_range(&self, x: i32, y: i32) -> (usize, usize) {
        let start = self.occupied.partition_point(|o| (o.x, o.y) < (x, y));
        let mut end = start;
        while end < self.occupied.len() && self.occupied[end].x == x && self.occupied[end].y == y {
            end += 1;
        }
        (start, end)
    }

    // Returns false when a pure voxel removal leaves observed surfaces, hole-closing
    // standability, and neighbor wall-clearance bands completely unchanged.
    fn pure_removal_affects_prepared(&self, removed: &[SurfaceCell]) -> bool {
        let qs = self.query_surface();
        let clr = self.surface_config.clearance_cells.max(1);
        let close_r = if self.surface_config.closing_radius_cells > 0.0 {
            self.surface_config.closing_radius_cells.ceil() as i32
        } else {
            self.surface_config.closing_passes as i32
        };
        let scan_r = close_r.max(1);
        if scan_r > 8 {
            return true;
        }
        let use_metric = self.metric_clearance_m > 0.0
            && !self.occupied_z.is_empty()
            && self.occupied_z.len() == self.occupied.len()
            && self.occupied_min_z.len() == self.occupied.len();
        let max_z_slice = if self.occupied_max_z.len() == self.occupied.len() {
            &self.occupied_max_z
        } else {
            &self.occupied_z
        };
        let surface_z = qs.surface_z();
        let cols = qs.columns_arc();
        for &c in removed {
            if qs.wall_dist(c).is_some() {
                return true;
            }
            let (col_start, col_end) = self.column_range(c.x, c.y);
            let surviving = &self.occupied[col_start..col_end];
            let pos = surviving.partition_point(|o| o.z < c.z);
            if pos > 0 {
                let lo_i = col_start + pos - 1;
                let oz = surviving[pos - 1].z;
                if use_metric {
                    if c.z - oz <= clr + 1
                        && (pos == surviving.len()
                            || self.occupied_min_z[col_start + pos] - max_z_slice[lo_i]
                                >= self.metric_clearance_m - 1e-4)
                    {
                        return true;
                    }
                } else if c.z - oz <= clr && surviving.get(pos).is_none_or(|hi| hi.z - oz > clr) {
                    return true;
                }
            }
            for dx in -scan_r..=scan_r {
                for dy in -scan_r..=scan_r {
                    let Some(levels) = cols.get(c.x + dx, c.y + dy) else {
                        continue;
                    };
                    for &(sz, sidx) in levels {
                        if use_metric {
                            let Some(sz_slice) = surface_z else {
                                return true;
                            };
                            if c.z >= sz && c.z <= sz + clr + 1 {
                                let cand_z = sz_slice[sidx as usize];
                                let hi_band = cand_z + self.metric_clearance_m - 1e-4;
                                let p = surviving.partition_point(|o| o.z <= sz);
                                let still_blocked = (col_start + p..col_end)
                                    .any(|k| self.occupied_min_z[k] < hi_band);
                                if !still_blocked {
                                    return true;
                                }
                            }
                        } else if c.z > sz && c.z <= sz + clr {
                            let p = surviving.partition_point(|o| o.z <= sz);
                            if p >= surviving.len() || surviving[p].z > sz + clr {
                                return true;
                            }
                        }
                    }
                }
            }
        }
        false
    }

    fn no_rebuild_report(
        &self,
        expanded_region: RegionBounds,
        replaced_occupied: usize,
        replaced_known_free: usize,
    ) -> RegionUpdateReport {
        RegionUpdateReport {
            expanded_region,
            replaced_occupied,
            replaced_known_free,
            surface_cells_rebuilt: 0,
            affected_nodes: 0,
            affected_edges: 0,
            preserved_nodes: self.artifact.graph.nodes.len(),
            preserved_edges: self.artifact.graph.edges.len(),
            reused_nodes: self.artifact.graph.nodes.len(),
            new_nodes: 0,
            removed_nodes: 0,
            reused_edges: self.artifact.graph.edges.len(),
            rebuilt_edges: 0,
            route_replan_required: false,
            graph_rebuilt_globally: false,
        }
    }

    fn rebuild_prepared(
        &mut self,
        expanded_region: RegionBounds,
        replaced_occupied: usize,
        replaced_known_free: usize,
    ) -> RegionUpdateReport {
        let old_nodes = self.artifact.graph.nodes.len();
        let old_edges = self.artifact.graph.edges.len();
        // Drop stale prepared structures before rebuilding to avoid 2x peak RAM on large maps.
        self.artifact = PlannerArtifact::default();
        self.query_surface = std::sync::OnceLock::new();
        self.geometry_index = std::sync::OnceLock::new();
        let (artifact, built_query, built_index) = build_prepared(
            &self.occupied,
            &self.occupied_z,
            &self.occupied_min_z,
            &self.occupied_max_z,
            self.metric_step_limit_m,
            self.metric_clearance_m,
            self.metric_wall_clearance_cells,
            self.surface_config,
            self.graph_config,
            self.resolution,
            &self.trajectory,
            self.support_height_hint_m,
        );
        let surface_cells_rebuilt =
            artifact.surface.observed.len() + artifact.surface.inferred.len();
        let new_nodes = artifact.graph.nodes.len();
        let new_edges = artifact.graph.edges.len();
        self.artifact = artifact;
        let _ = self.query_surface.set(built_query);
        let _ = self.geometry_index.set(built_index);
        RegionUpdateReport {
            expanded_region,
            replaced_occupied,
            replaced_known_free,
            surface_cells_rebuilt,
            affected_nodes: old_nodes,
            affected_edges: old_edges,
            preserved_nodes: 0,
            preserved_edges: 0,
            reused_nodes: 0,
            new_nodes,
            removed_nodes: old_nodes,
            reused_edges: 0,
            rebuilt_edges: new_edges,
            route_replan_required: true,
            graph_rebuilt_globally: true,
        }
    }

    pub(crate) fn update_region_with_z(
        &mut self,
        region: RegionBounds,
        replacement_occupied: &[SurfaceCell],
        replacement_z: Option<&[f32]>,
        replacement_known_free: &[SurfaceCell],
    ) -> Result<RegionUpdateReport, &'static str> {
        if self.surface_source {
            return Err("source updates require an occupied/free artifact");
        }
        debug_assert!(replacement_occupied
            .iter()
            .all(|cell| region.contains(*cell)));
        debug_assert!(replacement_known_free
            .iter()
            .all(|cell| region.contains(*cell)));

        let res = self.resolution.unwrap_or(0.20);
        let occ_dirty = replace_region_cells(
            &mut self.occupied,
            Some(&mut self.occupied_z),
            Some(&mut self.occupied_min_z),
            Some(&mut self.occupied_max_z),
            region,
            replacement_occupied,
            replacement_z,
            res,
        );

        let Some(occ_dirty) = occ_dirty else {
            return Ok(self.no_rebuild_report(
                region,
                replacement_occupied.len(),
                replacement_known_free.len(),
            ));
        };

        if !occ_dirty.has_add_or_z_change
            && !occ_dirty.removed.is_empty()
            && !self.pure_removal_affects_prepared(&occ_dirty.removed)
        {
            let surface_cols = Arc::clone(self.query_surface().columns_arc());
            self.geometry_index = std::sync::OnceLock::new();
            let _ = self.geometry_index.set(route_check::Index::from_grids(
                ColumnGrid::from_sorted_z(&self.occupied),
                surface_cols,
            ));
            return Ok(self.no_rebuild_report(
                occ_dirty.bounds,
                replacement_occupied.len(),
                replacement_known_free.len(),
            ));
        }

        Ok(self.rebuild_prepared(
            occ_dirty.bounds,
            replacement_occupied.len(),
            replacement_known_free.len(),
        ))
    }

    /// Remove confirmed-cleared obstacle voxels above `floor_z` and ensure live
    /// observed floor support at `floor_z`, repairing only the touched region.
    pub fn clear_observed_columns(
        &mut self,
        columns: &[(i32, i32, i32, i32, i32)],
    ) -> Result<(usize, Option<RegionUpdateReport>), &'static str> {
        let with_z: Vec<(i32, i32, i32, f32, i32, i32)> = columns
            .iter()
            .map(|&(x, y, fz, cmin, cmax)| (x, y, fz, f32::NAN, cmin, cmax))
            .collect();
        self.clear_observed_columns_with_z(&with_z)
    }

    pub(crate) fn clear_observed_columns_with_z(
        &mut self,
        columns: &[(i32, i32, i32, f32, i32, i32)],
    ) -> Result<(usize, Option<RegionUpdateReport>), &'static str> {
        if self.surface_source {
            return Err("source updates require an occupied/free artifact");
        }
        if columns.is_empty() || self.occupied.is_empty() {
            return Ok((0, None));
        }

        let mut reqs: Vec<(i32, i32, i32, f32, i32, i32)> = columns
            .iter()
            .copied()
            .filter(|&(_, _, _, _, cmin, cmax)| cmin <= cmax)
            .collect();
        if reqs.is_empty() {
            return Ok((0, None));
        }
        reqs.sort_unstable_by_key(|&(x, y, _, _, _, _)| (x, y));
        let mut merged: Vec<(i32, i32, i32, f32, i32, i32)> = Vec::with_capacity(reqs.len());
        for (x, y, floor_z, floor_z_m, clear_min_z, clear_max_z) in reqs {
            if let Some(last) = merged.last_mut().filter(|e| e.0 == x && e.1 == y) {
                if floor_z != i32::MIN {
                    last.2 = floor_z;
                    if floor_z_m.is_finite() {
                        last.3 = floor_z_m;
                    }
                }
                last.4 = last.4.min(clear_min_z);
                last.5 = last.5.max(clear_max_z);
            } else {
                merged.push((x, y, floor_z, floor_z_m, clear_min_z, clear_max_z));
            }
        }

        let res = self.resolution.unwrap_or(0.20);
        let max_floor_gap = ((0.35 / res).ceil() as i32).max(2);
        let (map_min_x, map_max_x) = (self.occupied[0].x, self.occupied[self.occupied.len() - 1].x);
        let xy_bounds = self.bounds.zip(self.resolution).filter(|(_, r)| *r > 0.0);

        let mut rm_indices: Vec<usize> = Vec::new();
        let mut removed_cells: Vec<SurfaceCell> = Vec::new();
        let mut inserted_floors: Vec<(SurfaceCell, f32)> = Vec::new();
        let mut dirty_bounds: Option<RegionBounds> = None;
        let mut occ_cursor = 0usize;

        for (x, y, floor_z, floor_z_m, clear_min_z, clear_max_z) in merged {
            if x < map_min_x || x > map_max_x {
                continue;
            }
            if let Some((b, r)) = xy_bounds {
                let wx = (x as f64 + 0.5) * r;
                let wy = (y as f64 + 0.5) * r;
                if wx < b.min.x || wx > b.max.x || wy < b.min.y || wy > b.max.y {
                    continue;
                }
            }
            occ_cursor += self.occupied[occ_cursor..].partition_point(|c| (c.x, c.y) < (x, y));
            let start = occ_cursor;
            while occ_cursor < self.occupied.len()
                && self.occupied[occ_cursor].x == x
                && self.occupied[occ_cursor].y == y
            {
                occ_cursor += 1;
            }
            let end = occ_cursor;
            if start == end {
                continue;
            }
            let eff_clear_min_z = if floor_z != i32::MIN {
                clear_min_z.max(floor_z.saturating_add(1))
            } else {
                clear_min_z
            };
            if eff_clear_min_z > clear_max_z {
                continue;
            }
            // Pick the static floor closest to `floor_z` (preferring `<= floor_z` so an
            // obstacle bottom voxel at `floor_z + 1` never masquerades as the floor), or
            // the highest voxel within `max_floor_gap` below `eff_clear_min_z` when live
            // floor Z is unavailable.
            let mut base_floor_z: Option<i32> = None;
            if floor_z != i32::MIN {
                for c in &self.occupied[start..end] {
                    if c.z >= eff_clear_min_z {
                        break;
                    }
                    if (c.z - floor_z).abs() <= 1 {
                        let better = match base_floor_z {
                            None => true,
                            Some(prev) => {
                                let d_new = (c.z - floor_z).abs();
                                let d_old = (prev - floor_z).abs();
                                d_new < d_old || (d_new == d_old && c.z < prev)
                            }
                        };
                        if better {
                            base_floor_z = Some(c.z);
                        }
                    }
                }
            } else {
                let min_floor_z = eff_clear_min_z.saturating_sub(max_floor_gap);
                for c in &self.occupied[start..end] {
                    if c.z >= eff_clear_min_z {
                        break;
                    }
                    if c.z >= min_floor_z {
                        base_floor_z = Some(c.z);
                    }
                }
            }
            let has_surviving_floor = base_floor_z.is_some();
            if !has_surviving_floor && floor_z == i32::MIN {
                continue;
            }
            let stack_base_z = base_floor_z.unwrap_or(floor_z);
            // Walk the contiguous vertical stack from `stack_base_z` so solid obstacle bases
            // below `eff_clear_min_z` (e.g. `local_map` starting at `ground_z + 0.22 m` on
            // `0.10 m` maps) stay anchored, while still stopping at empty air gaps above
            // the floor so overhanging upper-floor slabs and open-riser stair treads survive.
            let mut stack_top_z = stack_base_z;
            let rm_mark = rm_indices.len();
            for (idx, c) in self.occupied[start..end].iter().enumerate() {
                if c.z <= stack_base_z {
                    continue;
                }
                if c.z > clear_max_z {
                    break;
                }
                if c.z > stack_top_z.saturating_add(1) {
                    let at_body_entry = rm_indices.len() == rm_mark
                        && c.z >= eff_clear_min_z
                        && (c.z == eff_clear_min_z || !has_surviving_floor)
                        && c.z.saturating_sub(stack_base_z) <= max_floor_gap;
                    if !at_body_entry {
                        break;
                    }
                }
                stack_top_z = c.z;
                if c.z >= eff_clear_min_z {
                    rm_indices.push(start + idx);
                }
            }
            // Never fabricate floor in empty columns (pits/cliffs/voids) where no
            // static obstacle voxel was removed.
            if rm_indices.len() == rm_mark {
                continue;
            }
            // Preserve static walkable steps and connected stair/ramp treads even when
            // grazing rays miss thin risers near the lower floor.
            let top_cell = SurfaceCell::new(x, y, stack_top_z);
            if self.artifact.surface.observed.binary_search(&top_cell).is_ok() {
                let step_lim = self.graph_config.max_step_cells.max(1);
                if stack_top_z.saturating_sub(stack_base_z) <= step_lim {
                    rm_indices.truncate(rm_mark);
                    continue;
                }
                // Require an 8-connected lower tread/floor step so a flat-topped movable box
                // beside noisy clutter or a taller wall still clears cleanly.
                let mut part_of_stair = false;
                'stair_nb: for dx in -1..=1 {
                    for dy in -1..=1 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        for step in 1..=step_lim {
                            let nb =
                                SurfaceCell::new(x + dx, y + dy, stack_top_z.saturating_sub(step));
                            if self.artifact.surface.observed.binary_search(&nb).is_ok() {
                                part_of_stair = true;
                                break 'stair_nb;
                            }
                        }
                    }
                }
                if part_of_stair {
                    rm_indices.truncate(rm_mark);
                    continue;
                }
            }
            for &idx in &rm_indices[rm_mark..] {
                let c = self.occupied[idx];
                removed_cells.push(c);
                extend_bounds(&mut dirty_bounds, c);
            }
            if !has_surviving_floor {
                let fcell = SurfaceCell::new(x, y, floor_z);
                extend_bounds(&mut dirty_bounds, fcell);
                inserted_floors.push((fcell, floor_z_m));
            }
        }

        let Some(bounds) = dirty_bounds else {
            return Ok((0, None));
        };
        let cleared_count = removed_cells.len();

        compact_without_indices(
            &mut self.occupied,
            &mut self.occupied_z,
            &mut self.occupied_min_z,
            &mut self.occupied_max_z,
            &rm_indices,
        );
        if !inserted_floors.is_empty() {
            insert_sorted_floors(
                &mut self.occupied,
                &mut self.occupied_z,
                &mut self.occupied_min_z,
                &mut self.occupied_max_z,
                &inserted_floors,
                res,
            );
        }

        if inserted_floors.is_empty() && !self.pure_removal_affects_prepared(&removed_cells) {
            let surface_cols = Arc::clone(self.query_surface().columns_arc());
            self.geometry_index = std::sync::OnceLock::new();
            let _ = self.geometry_index.set(route_check::Index::from_grids(
                ColumnGrid::from_sorted_z(&self.occupied),
                surface_cols,
            ));
            return Ok((cleared_count, Some(self.no_rebuild_report(bounds, 0, 0))));
        }

        let report = self.rebuild_prepared(bounds, inserted_floors.len(), 0);
        Ok((cleared_count, Some(report)))
    }
}

/// Remove strictly increasing `rm_indices` from `occupied` and aligned Z vectors in-place.
fn compact_without_indices(
    occupied: &mut Vec<SurfaceCell>,
    occ_z: &mut Vec<f32>,
    occ_min_z: &mut Vec<f32>,
    occ_max_z: &mut Vec<f32>,
    rm_indices: &[usize],
) {
    if rm_indices.is_empty() {
        return;
    }
    let n = occupied.len();
    let has_z = occ_z.len() == n;
    let has_min = occ_min_z.len() == n;
    let has_max = occ_max_z.len() == n;
    let mut write = rm_indices[0];
    let mut rm_pos = 0usize;
    for read in write..n {
        if rm_pos < rm_indices.len() && rm_indices[rm_pos] == read {
            rm_pos += 1;
            continue;
        }
        occupied[write] = occupied[read];
        if has_z {
            occ_z[write] = occ_z[read];
        }
        if has_min {
            occ_min_z[write] = occ_min_z[read];
        }
        if has_max {
            occ_max_z[write] = occ_max_z[read];
        }
        write += 1;
    }
    occupied.truncate(write);
    if has_z {
        occ_z.truncate(write);
    }
    if has_min {
        occ_min_z.truncate(write);
    }
    if has_max {
        occ_max_z.truncate(write);
    }
}

/// Merge a small sorted list of newly observed floor cells into `occupied` and aligned Z vectors.
fn insert_sorted_floors(
    occupied: &mut Vec<SurfaceCell>,
    occ_z: &mut Vec<f32>,
    occ_min_z: &mut Vec<f32>,
    occ_max_z: &mut Vec<f32>,
    floors: &[(SurfaceCell, f32)],
    res: f64,
) {
    let n = occupied.len();
    let has_z = occ_z.len() == n && !occ_z.is_empty();
    let has_min = occ_min_z.len() == n && !occ_min_z.is_empty();
    let has_max = occ_max_z.len() == n && !occ_max_z.is_empty();
    let cap = n + floors.len();
    let mut out = Vec::with_capacity(cap);
    let mut out_z = has_z.then(|| Vec::with_capacity(cap));
    let mut out_min = has_min.then(|| Vec::with_capacity(cap));
    let mut out_max = has_max.then(|| Vec::with_capacity(cap));
    let (mut i, mut j) = (0usize, 0usize);
    while i < n || j < floors.len() {
        let take_old = j >= floors.len() || (i < n && occupied[i] <= floors[j].0);
        if take_old {
            let c = occupied[i];
            if j < floors.len() && floors[j].0 == c {
                j += 1;
            }
            out.push(c);
            if let Some(v) = out_z.as_mut() {
                v.push(occ_z[i]);
            }
            if let Some(v) = out_min.as_mut() {
                v.push(occ_min_z[i]);
            }
            if let Some(v) = out_max.as_mut() {
                v.push(occ_max_z[i]);
            }
            i += 1;
        } else {
            let (c, fz_m) = floors[j];
            let z = if fz_m.is_finite() {
                fz_m
            } else {
                ((c.z as f64 + 1.0) * res) as f32
            };
            if out.last() != Some(&c) {
                out.push(c);
                if let Some(v) = out_z.as_mut() {
                    v.push(z);
                }
                if let Some(v) = out_min.as_mut() {
                    v.push(z);
                }
                if let Some(v) = out_max.as_mut() {
                    v.push(z);
                }
            }
            j += 1;
        }
    }
    *occupied = out;
    if let Some(v) = out_z {
        *occ_z = v;
    }
    if let Some(v) = out_min {
        *occ_min_z = v;
    }
    if let Some(v) = out_max {
        *occ_max_z = v;
    }
}

/// Linear-time sorted, deduplicated merge of `observed` and `inferred`.
pub(crate) fn sorted_graph_cells(surface: &SurfaceMap) -> Vec<SurfaceCell> {
    merge_sorted_dedup(&surface.observed, &surface.inferred)
}

/// Align per-voxel mean elevation (`occupied_z`) from `occupied` (and optional exact
/// `inferred_z`) onto sorted surface cells, falling back to neighbor interpolation when
/// exact inferred heights are absent.
fn compute_surface_z_with_inferred(
    all_cells: &[SurfaceCell],
    occupied: &[SurfaceCell],
    occupied_z: &[f32],
    inferred: &[SurfaceCell],
    inferred_z: Option<&[f32]>,
    columns: &ColumnGrid<(i32, u32)>,
    res: f64,
) -> Option<Vec<f32>> {
    if occupied_z.is_empty() || occupied_z.len() != occupied.len() {
        return None;
    }
    let inf_z = inferred_z.filter(|iz| iz.len() == inferred.len());
    let mut sz = vec![f32::NAN; all_cells.len()];
    let mut j = 0usize;
    let mut k = 0usize;
    let mut has_unresolved = false;
    for (i, &c) in all_cells.iter().enumerate() {
        if j < occupied.len() && occupied[j] < c {
            let skip = occupied[j..].partition_point(|o| *o < c);
            j += skip;
        }
        if j < occupied.len() && occupied[j] == c {
            sz[i] = occupied_z[j];
            j += 1;
            continue;
        }
        if let Some(iz) = inf_z {
            if k < inferred.len() && inferred[k] < c {
                let skip = inferred[k..].partition_point(|o| *o < c);
                k += skip;
            }
            if k < inferred.len() && inferred[k] == c {
                sz[i] = iz[k];
                k += 1;
                continue;
            }
        }
        has_unresolved = true;
    }
    if has_unresolved {
        let res_f = res as f32;
        for (i, &c) in all_cells.iter().enumerate() {
            if !sz[i].is_nan() {
                continue;
            }
            let (z_lo, z_hi) = ((c.z as f32 + 0.5) * res_f, (c.z as f32 + 1.5) * res_f);
            let (mut same_sum, mut same_cnt, mut cross_sum, mut cross_cnt) =
                (0.0_f32, 0u32, 0.0_f32, 0u32);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    if dx == 0 && dy == 0 {
                        continue;
                    }
                    for &(tz, nb_idx) in columns.get(c.x + dx, c.y + dy).unwrap_or(&[]) {
                        let v = sz[nb_idx as usize];
                        if v.is_nan() {
                            continue;
                        }
                        if tz == c.z {
                            same_sum += v;
                            same_cnt += 1;
                        } else if (tz - c.z).abs() == 1 {
                            cross_sum += (v + (c.z - tz) as f32 * res_f).clamp(z_lo, z_hi);
                            cross_cnt += 1;
                        }
                    }
                }
            }
            sz[i] = if same_cnt > 0 {
                same_sum / same_cnt as f32
            } else if cross_cnt > 0 {
                cross_sum / cross_cnt as f32
            } else {
                ((c.z as f64 + 1.0) * res) as f32
            };
        }
    }
    // Two passes of bounded step-preserving Laplacian smoothing (|nb_z - z| <= 0.06 m,
    // total shift clamped to +-0.04 m) suppress single-point LiDAR spikes on flat floors
    // and ramps without blurring >= 0.065 m recessed surfaces or stair risers.
    let orig_z = sz.clone();
    let mut next_z = vec![0.0_f32; sz.len()];
    for _ in 0..2 {
        for (i, &c) in all_cells.iter().enumerate() {
            let z = sz[i];
            let mut sum = 0.0_f32;
            let mut cnt = 0u32;
            for (nx, ny) in [
                (c.x - 1, c.y),
                (c.x + 1, c.y),
                (c.x, c.y - 1),
                (c.x, c.y + 1),
            ] {
                if let Some(levels) = columns.get(nx, ny) {
                    let mut best_diff = 0.06_f32 + 1e-5;
                    let mut best_z = f32::NAN;
                    for &(_, nb_idx) in levels {
                        let nz = sz[nb_idx as usize];
                        let diff = (nz - z).abs();
                        if diff <= best_diff {
                            best_diff = diff;
                            best_z = nz;
                        }
                    }
                    if !best_z.is_nan() {
                        sum += best_z;
                        cnt += 1;
                    }
                }
            }
            if cnt > 0 {
                let smoothed = 0.5 * z + 0.5 * (sum / cnt as f32);
                next_z[i] = smoothed.clamp(orig_z[i] - 0.04, orig_z[i] + 0.04);
            } else {
                next_z[i] = z;
            }
        }
        std::mem::swap(&mut sz, &mut next_z);
    }
    Some(sz)
}

pub(crate) fn merge_sorted_dedup(a: &[SurfaceCell], b: &[SurfaceCell]) -> Vec<SurfaceCell> {
    let mut out = Vec::with_capacity(a.len() + b.len());
    let (mut i, mut j) = (0usize, 0usize);
    while i < a.len() && j < b.len() {
        let next = if a[i] <= b[j] {
            let v = a[i];
            if a[i] == b[j] {
                j += 1;
            }
            i += 1;
            v
        } else {
            let v = b[j];
            j += 1;
            v
        };
        if out.last() != Some(&next) {
            out.push(next);
        }
    }
    for &v in &a[i..] {
        if out.last() != Some(&v) {
            out.push(v);
        }
    }
    for &v in &b[j..] {
        if out.last() != Some(&v) {
            out.push(v);
        }
    }
    out
}

#[inline]
fn extend_bounds(acc: &mut Option<RegionBounds>, cell: SurfaceCell) {
    match acc {
        Some(b) => {
            b.min_x = b.min_x.min(cell.x);
            b.max_x = b.max_x.max(cell.x);
            b.min_y = b.min_y.min(cell.y);
            b.max_y = b.max_y.max(cell.y);
            b.min_z = b.min_z.min(cell.z);
            b.max_z = b.max_z.max(cell.z);
        }
        None => {
            *acc = Some(RegionBounds::new(
                cell.x, cell.x, cell.y, cell.y, cell.z, cell.z,
            ));
        }
    }
}

struct RegionDiff {
    bounds: RegionBounds,
    has_add_or_z_change: bool,
    removed: Vec<SurfaceCell>,
}

/// Replaces all cells inside `region` in a strictly sorted `Vec<SurfaceCell>`
/// (and optional 1:1 `cell_z` / `cell_min_z` / `cell_max_z` slices). Returns the tight diff
/// of cells actually added, removed, or whose elevation changed, or `None` if unchanged.
#[allow(clippy::too_many_arguments)]
fn replace_region_cells(
    cells: &mut Vec<SurfaceCell>,
    cell_z: Option<&mut Vec<f32>>,
    cell_min_z: Option<&mut Vec<f32>>,
    cell_max_z: Option<&mut Vec<f32>>,
    region: RegionBounds,
    replacement: &[SurfaceCell],
    replacement_z: Option<&[f32]>,
    res: f64,
) -> Option<RegionDiff> {
    let mut z_vecs = [cell_z, cell_min_z, cell_max_z];
    for slot in &mut z_vecs {
        if !slot
            .as_deref()
            .is_some_and(|cz| !cz.is_empty() && cz.len() == cells.len())
        {
            *slot = None;
        }
    }
    let lo = cells.partition_point(|c| (c.x, c.y) < (region.min_x, region.min_y));
    let hi = cells.partition_point(|c| (c.x, c.y) <= (region.max_x, region.max_y));
    if lo == hi && replacement.is_empty() {
        return None;
    }
    let replacement_z = if z_vecs.iter().any(Option::is_some) {
        replacement_z.filter(|rz| rz.len() == replacement.len())
    } else {
        None
    };
    let mut rep_owned: Vec<SurfaceCell>;
    let mut rep_z_owned: Vec<f32>;
    let (rep, rep_z): (&[SurfaceCell], Option<&[f32]>) =
        if replacement.windows(2).all(|w| w[0] < w[1]) {
            (replacement, replacement_z)
        } else if let Some(rz) = replacement_z {
            let mut pairs: Vec<(SurfaceCell, f32)> = replacement
                .iter()
                .enumerate()
                .map(|(k, &c)| (c, rz[k]))
                .collect();
            pairs.sort_unstable_by(|a, b| a.0.cmp(&b.0));
            rep_owned = Vec::with_capacity(pairs.len());
            rep_z_owned = Vec::with_capacity(pairs.len());
            for (c, z_m) in pairs {
                if rep_owned.last() == Some(&c) {
                    if z_m.is_finite() {
                        let prev = rep_z_owned.last_mut().unwrap();
                        if !prev.is_finite() || z_m > *prev {
                            *prev = z_m;
                        }
                    }
                } else {
                    rep_owned.push(c);
                    rep_z_owned.push(z_m);
                }
            }
            (&rep_owned, Some(rep_z_owned.as_slice()))
        } else {
            rep_owned = replacement.to_vec();
            rep_owned.sort_unstable();
            rep_owned.dedup();
            (&rep_owned, None)
        };
    if rep.is_empty() && !cells[lo..hi].iter().any(|c| region.contains(*c)) {
        return None;
    }

    let (band, band_zs, dirty, has_add_or_z_change, removed) = {
        let old_slice = &cells[lo..hi];
        let old_zs: [Option<&[f32]>; 3] = [
            z_vecs[0].as_deref().map(|cz| &cz[lo..hi]),
            z_vecs[1].as_deref().map(|cz| &cz[lo..hi]),
            z_vecs[2].as_deref().map(|cz| &cz[lo..hi]),
        ];
        let cap = old_slice.len() + rep.len();
        let mut band = Vec::with_capacity(cap);
        let mut band_zs: [Vec<f32>; 3] = std::array::from_fn(|k| {
            if old_zs[k].is_some() {
                Vec::with_capacity(cap)
            } else {
                Vec::new()
            }
        });
        let mut dirty: Option<RegionBounds> = None;
        let mut has_add_or_z_change = false;
        let mut removed = Vec::new();
        let mut push_cell = |c: SurfaceCell, old_idx: Option<usize>, z_override: Option<f32>| {
            if band.last() == Some(&c) {
                return;
            }
            band.push(c);
            for (old_k, band_k) in old_zs.iter().zip(&mut band_zs) {
                if let Some(old_k) = *old_k {
                    let v = z_override
                        .or_else(|| old_idx.map(|idx| old_k[idx]))
                        .unwrap_or(((c.z as f64 + 1.0) * res) as f32);
                    band_k.push(v);
                }
            }
        };
        let (mut i, mut j) = (0usize, 0usize);
        while i < old_slice.len() || j < rep.len() {
            let take_old = j >= rep.len() || (i < old_slice.len() && old_slice[i] < rep[j]);
            let take_new = i >= old_slice.len() || (j < rep.len() && rep[j] < old_slice[i]);
            if take_old {
                let a = old_slice[i];
                if region.contains(a) {
                    extend_bounds(&mut dirty, a);
                    removed.push(a);
                } else {
                    push_cell(a, Some(i), None);
                }
                i += 1;
            } else if take_new {
                let b = rep[j];
                extend_bounds(&mut dirty, b);
                has_add_or_z_change = true;
                let z_ov = rep_z.and_then(|rz| rz[j].is_finite().then_some(rz[j]));
                push_cell(b, None, z_ov);
                j += 1;
            } else {
                let a = old_slice[i];
                let z_ov = rep_z.and_then(|rz| rz[j].is_finite().then_some(rz[j]));
                if let (Some(oz), Some(nz)) = (old_zs[0], z_ov) {
                    if (nz - oz[i]).abs() > 1e-6 {
                        extend_bounds(&mut dirty, a);
                        has_add_or_z_change = true;
                    }
                }
                push_cell(a, Some(i), z_ov);
                i += 1;
                j += 1;
            }
        }
        (band, band_zs, dirty, has_add_or_z_change, removed)
    };

    let bounds = dirty?;
    cells.splice(lo..hi, band);
    for (slot, band_k) in z_vecs.into_iter().zip(band_zs) {
        if let Some(cz) = slot {
            cz.splice(lo..hi, band_k);
        }
    }
    Some(RegionDiff {
        bounds,
        has_add_or_z_change,
        removed,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    // Clearing grazing lower wall voxels that leave clearance blocked skips full graph rebuild.
    #[test]
    fn clear_skips_inert_rebuild() {
        let mut occupied = Vec::new();
        for x in 0..=10 {
            for y in 0..=6 {
                occupied.push(SurfaceCell::new(x, y, 0));
                if x == 5 {
                    for z in 1..=8 {
                        occupied.push(SurfaceCell::new(x, y, z));
                    }
                }
            }
        }
        let mut state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 4,
                closing_passes: 0,
                closing_radius_cells: 0.0,
            },
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 2,
                wall_clearance_cells: 1,
                max_step_cells: 1,
                horizontal_hop_cells: 1,
                ..GraphConfig::default()
            },
        );

        // Grazing bottom 2 voxels (z=1..=2) of an 8-cell wall leaves z=3..=8 blocking clearance.
        let (cleared, rep) = state
            .clear_observed_columns(&[(5, 3, 0, 1, 2)])
            .expect("grazing clear");
        assert_eq!(cleared, 2);
        let rep = rep.expect("report returned");
        assert!(!rep.graph_rebuilt_globally, "inert clear must skip global rebuild");
        assert!(!rep.route_replan_required);

        // Removing an irrelevant interior wall voxel (z=4) via update_region also skips rebuild.
        let rep2 = state
            .update_region(RegionBounds::new(5, 5, 3, 3, 4, 4), &[], &[])
            .expect("interior wall clear");
        assert!(!rep2.graph_rebuilt_globally);
        assert!(!rep2.route_replan_required);

        // Removing the whole wall column (z=1..=8) uncovers floor & clears wall -> rebuilds.
        let rep3 = state
            .update_region(RegionBounds::new(5, 5, 3, 3, 1, 8), &[], &[])
            .expect("full column clear");
        assert!(rep3.graph_rebuilt_globally);
        assert!(rep3.route_replan_required);
    }

    // Live ClearObserved rebuilds must preserve persisted trajectory-prior blind landings,
    // and Laplacian smoothing must attenuate small floor spikes while preserving 0.16 m stairs.
    #[test]
    fn live_clear_retains_traj_prior_and_smooths_spikes() {
        let res = 0.10_f64;
        let mut occupied = Vec::new();
        let mut occ_z = Vec::new();
        // Anchor floors A (x=0..=15) and B (x=40..=55) at z=1.0 m, plus a 0.05 m spike at (5,5)
        // and a removable pillar at (8,5) up to z=1.8 m.
        for cx in (0..=15).chain(40..=55) {
            for cy in 0..=12 {
                let z = if cx == 5 && cy == 5 { 1.05_f32 } else { 1.0_f32 };
                let cz = (f64::from(z) / res - 0.5).floor() as i32;
                occupied.push(SurfaceCell::new(cx, cy, cz));
                occ_z.push(z);
                if cx == 8 && cy == 5 {
                    for iz in 1..=8 {
                        let pz = 1.0_f32 + iz as f32 * 0.10;
                        let pcz = (f64::from(pz) / res - 0.5).floor() as i32;
                        occupied.push(SurfaceCell::new(cx, cy, pcz));
                        occ_z.push(pz);
                    }
                }
            }
        }
        let mut pairs: Vec<(SurfaceCell, f32)> = occupied.into_iter().zip(occ_z).collect();
        pairs.sort_unstable_by_key(|&(c, _)| c);
        let occupied: Vec<SurfaceCell> = pairs.iter().map(|&(c, _)| c).collect();
        let occ_z: Vec<f32> = pairs.iter().map(|&(_, z)| z).collect();
        let vmap = pcd::PcdVoxelMap {
            occupied,
            occupied_z: occ_z.clone(),
            occupied_min_z: occ_z.clone(),
            occupied_max_z: occ_z,
            bounds: MetricBounds {
                min: crate::LtMlsPoint { x: 0.0, y: 0.0, z: 0.0 },
                max: crate::LtMlsPoint { x: 5.6, y: 1.3, z: 2.0 },
            },
            point_count: 100,
        };
        let traj: Vec<[f64; 3]> = (0..=11)
            .map(|k| [0.5 + k as f64 * 0.45, 0.65, 1.35])
            .collect();
        let mut state = PlannerState::from_voxel_map_with_metric_and_traj(
            vmap,
            res,
            SurfaceConfig {
                clearance_cells: 8,
                closing_passes: 2,
                closing_radius_cells: 2.0,
            },
            GraphConfig {
                node_spacing_cells: 4,
                max_link_cells: 3,
                wall_clearance_cells: 2,
                max_step_cells: 3,
                ..GraphConfig::default()
            },
            0.265,
            0.74,
            2.0,
            &traj,
            0.35,
        );
        assert!(
            state.artifact.surface.inferred.iter().any(|c| c.x == 27 && c.y == 6),
            "initial build must bridge blind landing from trajectory"
        );
        let qs = state.query_surface.get().unwrap();
        let spike_cz = (f64::from(1.05_f32) / res - 0.5).floor() as i32;
        let spike_z = qs
            .surface_z_for_cell(SurfaceCell::new(5, 5, spike_cz))
            .unwrap();
        assert!(
            spike_z < 1.03,
            "Laplacian smoothing should attenuate +0.05 m spike, got {spike_z}"
        );
        // Clear the pillar at (8, 5): triggers full rebuild via update_region_with_z.
        let (cleared, rep) = state
            .clear_observed_columns(&[(8, 5, 9, 10, 18)])
            .expect("clear pillar");
        assert!(cleared >= 5);
        assert!(rep.expect("rebuilt").graph_rebuilt_globally);
        assert!(
            state.artifact.surface.inferred.iter().any(|c| c.x == 27 && c.y == 6),
            "live ClearObserved rebuild must retain trajectory-prior blind landing"
        );
    }

    // Flat-topped movable box beside 40 cm clutter and a taller adjacent wall must clear.
    #[test]
    fn clear_box_near_clutter() {
        let mut occupied = Vec::new();
        for x in 0..=8 {
            for y in 0..=8 {
                occupied.push(SurfaceCell::new(x, y, 0));
            }
        }
        // Movable box at (4, 4), z = 1..=2.
        for z in 1..=2 {
            occupied.push(SurfaceCell::new(4, 4, z));
        }
        // Noisy clutter 2 cells (40 cm) away at dz = -1 and dz = +1.
        occupied.push(SurfaceCell::new(2, 4, 1));
        for z in 1..=3 {
            occupied.push(SurfaceCell::new(6, 4, z));
        }
        // Taller adjacent wall/cabinet at dy = +1, dz = +1 (no lower step down).
        for z in 1..=3 {
            occupied.push(SurfaceCell::new(4, 5, z));
        }
        let mut state = PlannerState::new(
            occupied,
            Vec::new(),
            SurfaceConfig {
                clearance_cells: 4,
                closing_passes: 0,
                closing_radius_cells: 0.0,
            },
            GraphConfig {
                node_spacing_cells: 1,
                max_link_cells: 2,
                wall_clearance_cells: 1,
                max_step_cells: 1,
                horizontal_hop_cells: 1,
                ..GraphConfig::default()
            },
        );
        let (cleared, rep) = state
            .clear_observed_columns(&[(4, 4, 0, 1, 5)])
            .expect("clear movable box");
        assert_eq!(cleared, 2, "movable box must clear despite 40 cm clutter and adjacent wall");
        assert!(rep.is_some());
    }

    // 0.10 m map with real `local_map` clear band (`clear_min_z = ground_z + 0.22..0.30 m`)
    // and a metric-passable 0.78 m lintel (`hi.z - oz == clearance_cells = 8`) must clear
    // the obstacle and trigger a graph rebuild instead of breaking on the first voxel or
    // skipping the rebuild via integer clearance.
    #[test]
    fn clear_010m_local_band_and_lintel() {
        let res = 0.10_f64;
        let mut occupied = Vec::new();
        let mut occ_z = Vec::new();
        let mut occ_min_z = Vec::new();
        let mut occ_max_z = Vec::new();
        let mut push_vox = |cx: i32, cy: i32, cz: i32, z: f32, z_lo: f32, z_hi: f32| {
            occupied.push(SurfaceCell::new(cx, cy, cz));
            occ_z.push(z);
            occ_min_z.push(z_lo);
            occ_max_z.push(z_hi);
        };
        for cx in 0..=10 {
            for cy in 0..=6 {
                // Floor at z = 0.00 m -> cz = -1.
                push_vox(cx, cy, -1, 0.0, 0.0, 0.0);
                // Doorway obstacle at x = 5: solid cz = 0..=6 under a 0.90 m lintel at cz = 8
                // (`min_z = 0.88 m`, so above surviving `cz = 0` (`max_z = 0.12 m`), metric
                // headroom is `0.76 m >= 0.74 m` while integer `8 - 0 == 8 == clearance_cells`).
                if cx == 5 {
                    for cz in 0..=6 {
                        let z = (cz as f32 + 1.0) * 0.10;
                        push_vox(cx, cy, cz, z, z - 0.02, z + 0.02);
                    }
                    push_vox(cx, cy, 8, 0.90, 0.88, 0.92);
                }
            }
        }
        let mut idx: Vec<usize> = (0..occupied.len()).collect();
        idx.sort_unstable_by_key(|&k| occupied[k]);
        let vmap = pcd::PcdVoxelMap {
            occupied: idx.iter().map(|&k| occupied[k]).collect(),
            occupied_z: idx.iter().map(|&k| occ_z[k]).collect(),
            occupied_min_z: idx.iter().map(|&k| occ_min_z[k]).collect(),
            occupied_max_z: idx.iter().map(|&k| occ_max_z[k]).collect(),
            bounds: MetricBounds {
                min: crate::LtMlsPoint { x: 0.0, y: 0.0, z: -0.1 },
                max: crate::LtMlsPoint { x: 1.1, y: 0.7, z: 0.9 },
            },
            point_count: occupied.len(),
        };
        let mut state = PlannerState::from_voxel_map_with_metric_and_traj(
            vmap,
            res,
            SurfaceConfig {
                clearance_cells: 8,
                closing_passes: 0,
                closing_radius_cells: 0.0,
            },
            GraphConfig {
                node_spacing_cells: 2,
                max_link_cells: 3,
                wall_clearance_cells: 1,
                max_step_cells: 3,
                ..GraphConfig::default()
            },
            0.265,
            0.74,
            1.0,
            &[],
            0.39,
        );
        // Simulate `local_map.rs` band starting at `clear_min_z = +0.22 m` (cz = +1) for y=1..=5,
        // and `floor_z = i32::MIN` (NaN floor) with horizontal rays starting at +0.30 m (cz = +2)
        // on y=3.
        let cols = vec![
            (5, 1, -1, 0.0_f32, 1, 6),
            (5, 2, -1, 0.0_f32, 1, 6),
            (5, 3, i32::MIN, f32::NAN, 2, 6),
            (5, 4, -1, 0.0_f32, 1, 6),
            (5, 5, -1, 0.0_f32, 1, 6),
        ];
        let (cleared, rep) = state
            .clear_observed_columns_with_z(&cols)
            .expect("clear 0.10m door under lintel");
        assert_eq!(cleared, 29, "4*6 + 5 voxels must clear across 0.10 m local_map band");
        let rep = rep.expect("report returned");
        assert!(
            rep.graph_rebuilt_globally,
            "metric-passable 0.76 m lintel must trigger rebuild after door clears"
        );
    }
}
