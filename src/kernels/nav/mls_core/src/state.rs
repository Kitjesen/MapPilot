use std::collections::HashMap;

use crate::pcd::{self, MetricBounds, PcdError};
use crate::{
    edges, query, route_check, surfaces, GraphConfig, IncrementalGraph, LtMlsGroundConfig,
    LtMlsMetricRegion, LtMlsPose, PlannerArtifact, RegionBounds, RegionUpdateReport, SurfaceCell,
    SurfaceConfig, SurfaceGraph, SurfaceMap,
};
use crate::ground_query::{self, GroundQueryFailure};

/// Persistent Rust-side planner state for map updates.
///
/// Product and mapd adapters can own this value across queries. It keeps the
/// source evidence beside the prepared artifact so an update cannot silently
/// rebuild from a different occupied/free snapshot.
pub struct PlannerState {
    pub(crate) occupied: Vec<SurfaceCell>,
    pub(crate) known_free: Vec<SurfaceCell>,
    pub(crate) surface_config: SurfaceConfig,
    pub(crate) graph_config: GraphConfig,
    pub(crate) artifact: PlannerArtifact,
    pub(crate) incremental_graph: Option<IncrementalGraph>,
    pub(crate) surface_source: bool,
    pub(crate) bounds: Option<MetricBounds>,
    pub(crate) resolution: Option<f64>,
    pub(crate) query_surface: std::sync::OnceLock<query::Surface>,
    pub(crate) geometry_index: std::sync::OnceLock<route_check::Index>,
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

    /// Remove confirmed-cleared obstacle voxels above `floor_z` and ensure live
    /// observed floor support at `floor_z`, repairing only the touched region.
    pub fn clear_observed_columns(
        &mut self,
        columns: &[(i32, i32, i32, i32, i32)],
    ) -> Result<(usize, Option<RegionUpdateReport>), &'static str> {
        if self.surface_source {
            return Err("source updates require an occupied/free artifact");
        }
        if columns.is_empty() || self.occupied.is_empty() {
            return Ok((0, None));
        }

        let mut by_xy: HashMap<(i32, i32), (i32, i32, i32)> = HashMap::with_capacity(columns.len());
        for &(x, y, floor_z, clear_min_z, clear_max_z) in columns {
            if clear_min_z > clear_max_z {
                continue;
            }
            by_xy
                .entry((x, y))
                .and_modify(|e| {
                    if floor_z != i32::MIN {
                        e.0 = floor_z;
                    }
                    e.1 = e.1.min(clear_min_z);
                    e.2 = e.2.max(clear_max_z);
                })
                .or_insert((floor_z, clear_min_z, clear_max_z));
        }
        if by_xy.is_empty() {
            return Ok((0, None));
        }

        let (map_min_x, map_max_x) = (self.occupied[0].x, self.occupied[self.occupied.len() - 1].x);
        let xy_bounds = self.bounds.zip(self.resolution).filter(|(_, r)| *r > 0.0);

        let mut removed_cells = 0usize;
        // (x, y, optional floor_z to insert only when static floor is absent under a removed obstacle)
        let mut modified_xy: Vec<(i32, i32, Option<i32>)> = Vec::new();
        for (&(x, y), &(floor_z, clear_min_z, clear_max_z)) in &by_xy {
            if x < map_min_x || x > map_max_x {
                continue;
            }
            if let Some((b, res)) = xy_bounds {
                let wx = (x as f64 + 0.5) * res;
                let wy = (y as f64 + 0.5) * res;
                if wx < b.min.x || wx > b.max.x || wy < b.min.y || wy > b.max.y {
                    continue;
                }
            }
            let start = self.occupied.partition_point(|c| (c.x, c.y) < (x, y));
            let mut end = start;
            while end < self.occupied.len() && self.occupied[end].x == x && self.occupied[end].y == y
            {
                end += 1;
            }
            let expected_floor_z = if floor_z == i32::MIN {
                clear_min_z.saturating_sub(1)
            } else {
                floor_z
            };
            let mut col_removed = 0usize;
            let mut has_floor = false;
            for c in &self.occupied[start..end] {
                if c.z >= clear_min_z && c.z <= clear_max_z {
                    col_removed += 1;
                }
                if (c.z - expected_floor_z).abs() <= 1 {
                    has_floor = true;
                }
            }
            // Never fabricate floor in empty columns (pits/cliffs/voids) where no
            // static obstacle voxel was removed. When live floor was not directly
            // observed (floor_z == i32::MIN), require existing static floor support.
            if col_removed == 0 {
                continue;
            }
            if !has_floor && floor_z == i32::MIN {
                continue;
            }
            removed_cells += col_removed;
            let insert_floor = if !has_floor { Some(floor_z) } else { None };
            modified_xy.push((x, y, insert_floor));
        }

        if modified_xy.is_empty() {
            return Ok((0, None));
        }

        let mut min_x = i32::MAX;
        let mut max_x = i32::MIN;
        let mut min_y = i32::MAX;
        let mut max_y = i32::MIN;
        let mut min_z = i32::MAX;
        let mut max_z = i32::MIN;
        for &(x, y, insert_floor) in &modified_xy {
            min_x = min_x.min(x);
            max_x = max_x.max(x);
            min_y = min_y.min(y);
            max_y = max_y.max(y);
            let (_, cmin, cmax) = by_xy[&(x, y)];
            min_z = min_z.min(cmin);
            max_z = max_z.max(cmax);
            if let Some(fz) = insert_floor {
                min_z = min_z.min(fz);
                max_z = max_z.max(fz);
            }
        }

        let x_start = self.occupied.partition_point(|c| c.x < min_x);
        let x_end = self.occupied.partition_point(|c| c.x <= max_x);
        for c in &self.occupied[x_start..x_end] {
            if c.y >= min_y && c.y <= max_y {
                min_z = min_z.min(c.z);
                max_z = max_z.max(c.z);
            }
        }

        let region = RegionBounds::new(min_x, max_x, min_y, max_y, min_z, max_z);
        let mut replacement = Vec::with_capacity((x_end - x_start).min(4096) + modified_xy.len());
        let mut cleared_set: HashMap<(i32, i32), (i32, i32)> = HashMap::with_capacity(modified_xy.len());
        for &(x, y, _) in &modified_xy {
            let (_, cmin, cmax) = by_xy[&(x, y)];
            cleared_set.insert((x, y), (cmin, cmax));
        }
        for &c in &self.occupied[x_start..x_end] {
            if !region.contains(c) {
                continue;
            }
            if let Some(&(cmin, cmax)) = cleared_set.get(&(c.x, c.y)) {
                if c.z >= cmin && c.z <= cmax {
                    continue;
                }
            }
            replacement.push(c);
        }
        for &(x, y, insert_floor) in &modified_xy {
            if let Some(fz) = insert_floor {
                replacement.push(SurfaceCell::new(x, y, fz));
            }
        }
        replacement.sort_unstable();
        replacement.dedup();

        let report = self.update_region(region, &replacement, &[])?;
        Ok((removed_cells, Some(report)))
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

pub(crate) fn graph_cells(surface: &SurfaceMap) -> Vec<SurfaceCell> {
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
#[allow(clippy::too_many_arguments)]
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
    let occupied_grid = crate::fast_grid::ColumnGrid::from_sorted_cells_mapped(occupied, |_, c| c.z);
    let graph_report = incremental_graph.update_with_occupied(
        &graph_cells,
        expanded,
        graph_config,
        Some((&occupied_grid, surface_config.clearance_cells)),
    );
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
