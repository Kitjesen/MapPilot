use std::collections::HashMap;
use std::sync::Arc;

use crate::adjacency::{self, CsrAdjacency, MetricStep};
use crate::fast_grid::{fast_set_with_capacity, ColumnGrid, FastHashSet};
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

const DEDUP_HASH_THRESHOLD: usize = 4096;
const DEDUP_PARALLEL_THRESHOLD: usize = 100_000;
const DEDUP_MAX_THREADS: usize = 8;
const PACK_BIAS: i64 = 1 << 20;
const PACK_LIMIT: i64 = 1 << 21;
const PACK_MASK: u64 = (1 << 21) - 1;

#[inline]
fn try_pack_cell(c: SurfaceCell) -> Option<u64> {
    let bx = i64::from(c.x).wrapping_add(PACK_BIAS);
    let by = i64::from(c.y).wrapping_add(PACK_BIAS);
    let bz = i64::from(c.z).wrapping_add(PACK_BIAS);
    if (bx | by | bz) >= 0 && bx < PACK_LIMIT && by < PACK_LIMIT && bz < PACK_LIMIT {
        Some(((bx as u64) << 42) | ((by as u64) << 21) | (bz as u64))
    } else {
        None
    }
}

#[inline]
fn unpack_cell(key: u64) -> SurfaceCell {
    let cx = (((key >> 42) & PACK_MASK) as i64 - PACK_BIAS) as i32;
    let cy = (((key >> 21) & PACK_MASK) as i64 - PACK_BIAS) as i32;
    let cz = ((key & PACK_MASK) as i64 - PACK_BIAS) as i32;
    SurfaceCell::new(cx, cy, cz)
}

fn dedup_chunk(chunk: &[SurfaceCell]) -> (FastHashSet<u64>, Vec<SurfaceCell>) {
    let mut set = fast_set_with_capacity::<u64>((chunk.len() / 8).clamp(64, 524_288));
    let mut overflow = Vec::new();
    let mut last_key = u64::MAX;
    for &cell in chunk {
        if let Some(key) = try_pack_cell(cell) {
            if key != last_key {
                last_key = key;
                set.insert(key);
            }
        } else {
            overflow.push(cell);
        }
    }
    (set, overflow)
}

/// Deduplicate and lexicographically sort `(x, y, z)` cells via quantile-sharded
/// parallel packed-`u64` partitioning (eliminating single-threaded HashSet merges
/// and single-threaded full-map sorting on multi-million-point clouds).
fn sort_dedup_cells(mut cells: Vec<SurfaceCell>) -> Vec<SurfaceCell> {
    if cells.len() < DEDUP_HASH_THRESHOLD {
        cells.sort_unstable();
        cells.dedup();
        return cells;
    }
    if cells.windows(2).all(|w| w[0] < w[1]) {
        return cells;
    }
    let threads = if cells.len() >= DEDUP_PARALLEL_THRESHOLD {
        std::thread::available_parallelism()
            .map_or(1, |n| n.get())
            .clamp(1, DEDUP_MAX_THREADS)
    } else {
        1
    };
    if threads <= 1 {
        let (merged_set, mut overflow) = dedup_chunk(&cells);
        drop(cells);
        let mut keys: Vec<u64> = merged_set.into_iter().collect();
        keys.sort_unstable();
        let out: Vec<SurfaceCell> = keys.into_iter().map(unpack_cell).collect();
        if overflow.is_empty() {
            return out;
        }
        overflow.sort_unstable();
        overflow.dedup();
        return merge_sorted_dedup(&out, &overflow);
    }

    // Sample up to 2048 packed keys to pick `threads - 1` strictly-ordered quantile pivots
    // so every shard owns a disjoint, balanced range of packed `(x, y, z)` keys.
    let sample_n = 2048usize.min(cells.len());
    let sample_step = (cells.len() / sample_n).max(1);
    let mut samples: Vec<u64> = Vec::with_capacity(sample_n);
    let mut idx = 0usize;
    while idx < cells.len() && samples.len() < sample_n {
        if let Some(k) = try_pack_cell(cells[idx]) {
            samples.push(k);
        }
        idx += sample_step;
    }
    samples.sort_unstable();
    let mut pivots: Vec<u64> = Vec::with_capacity(threads - 1);
    if !samples.is_empty() {
        for p in 1..threads {
            let k = samples[p * samples.len() / threads];
            if pivots.last() != Some(&k) {
                pivots.push(k);
            }
        }
    }
    let shards = pivots.len() + 1;
    let pivots_ref = pivots.as_slice();
    let chunk_size = cells.len().div_ceil(threads);

    // Phase 1: parallel per-chunk hash dedup (collapses 10x-40x point duplication in L2 cache),
    // then scatter only the unique keys into disjoint quantile shards.
    let scattered: Vec<(Vec<Vec<u64>>, Vec<SurfaceCell>)> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(threads);
        for chunk in cells.chunks(chunk_size) {
            handles.push(scope.spawn(move || {
                let (set, overflow) = dedup_chunk(chunk);
                let mut buckets: Vec<Vec<u64>> = (0..shards)
                    .map(|_| Vec::with_capacity((set.len() / shards).max(16)))
                    .collect();
                for key in set {
                    let sid = match pivots_ref.binary_search(&key) {
                        Ok(pos) => pos + 1,
                        Err(pos) => pos,
                    };
                    buckets[sid].push(key);
                }
                (buckets, overflow)
            }));
        }
        handles
            .into_iter()
            .map(|h| h.join().expect("cell scatter worker panicked"))
            .collect()
    });
    drop(cells);

    let mut per_shard: Vec<Vec<Vec<u64>>> = (0..shards)
        .map(|_| Vec::with_capacity(scattered.len()))
        .collect();
    let mut overflow = Vec::new();
    for (mut buckets, mut ov) in scattered {
        overflow.append(&mut ov);
        for sid in (0..shards).rev() {
            let v = buckets.pop().unwrap();
            if !v.is_empty() {
                per_shard[sid].push(v);
            }
        }
    }

    // Phase 2: parallel L2-hot sort + dedup + unpack per disjoint shard.
    let sorted_shards: Vec<Vec<SurfaceCell>> = std::thread::scope(|scope| {
        let mut handles = Vec::with_capacity(shards);
        for inputs in per_shard {
            handles.push(scope.spawn(move || {
                let raw_n: usize = inputs.iter().map(Vec::len).sum();
                if raw_n == 0 {
                    return Vec::new();
                }
                let mut keys = Vec::with_capacity(raw_n);
                for v in inputs {
                    keys.extend_from_slice(&v);
                }
                keys.sort_unstable();
                keys.dedup();
                keys.into_iter().map(unpack_cell).collect()
            }));
        }
        handles
            .into_iter()
            .map(|h| h.join().expect("cell sort worker panicked"))
            .collect()
    });

    let total_out: usize = sorted_shards.iter().map(Vec::len).sum();
    let mut out = Vec::with_capacity(total_out);
    for shard in sorted_shards {
        out.extend_from_slice(&shard);
    }
    if overflow.is_empty() {
        return out;
    }
    overflow.sort_unstable();
    overflow.dedup();
    merge_sorted_dedup(&out, &overflow)
}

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
        occupied: Vec<SurfaceCell>,
        _known_free: Vec<SurfaceCell>,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
    ) -> Self {
        let occupied = sort_dedup_cells(occupied);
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
        let cells = graph_cells(&surface);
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

    pub fn set_geometry(
        &mut self,
        occupied: Vec<SurfaceCell>,
        _known_free: Vec<SurfaceCell>,
        surface_config: SurfaceConfig,
    ) {
        let occupied = sort_dedup_cells(occupied);
        self.occupied = occupied;
        self.occupied_z.clear();
        self.occupied_min_z.clear();
        self.occupied_max_z.clear();
        self.metric_step_limit_m = 0.0;
        self.metric_clearance_m = 0.0;
        self.metric_wall_clearance_cells = 0.0;
        self.trajectory.clear();
        self.support_height_hint_m = 0.0;
        self.surface_config = surface_config;
        self.surface_source = false;
        self.geometry_index.take();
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

    fn column_surviving_occupied(&self, x: i32, y: i32) -> &[SurfaceCell] {
        let start = self.occupied.partition_point(|o| (o.x, o.y) < (x, y));
        let mut end = start;
        while end < self.occupied.len() && self.occupied[end].x == x && self.occupied[end].y == y {
            end += 1;
        }
        &self.occupied[start..end]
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
        let cols = qs.columns_arc();
        for &c in removed {
            if qs.wall_dist(c).is_some() {
                return true;
            }
            let surviving = self.column_surviving_occupied(c.x, c.y);
            let pos = surviving.partition_point(|o| o.z < c.z);
            if pos > 0 {
                let oz = surviving[pos - 1].z;
                if c.z - oz <= clr && surviving.get(pos).is_none_or(|hi| hi.z - oz > clr) {
                    return true;
                }
            }
            for dx in -scan_r..=scan_r {
                for dy in -scan_r..=scan_r {
                    let Some(levels) = cols.get(c.x + dx, c.y + dy) else {
                        continue;
                    };
                    for &(sz, _) in levels {
                        if c.z > sz && c.z <= sz + clr {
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
            return Ok(RegionUpdateReport {
                expanded_region: region,
                replaced_occupied: replacement_occupied.len(),
                replaced_known_free: replacement_known_free.len(),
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
            });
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
            return Ok(RegionUpdateReport {
                expanded_region: occ_dirty.bounds,
                replaced_occupied: replacement_occupied.len(),
                replaced_known_free: replacement_known_free.len(),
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
            });
        }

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

        Ok(RegionUpdateReport {
            expanded_region: occ_dirty.bounds,
            replaced_occupied: replacement_occupied.len(),
            replaced_known_free: replacement_known_free.len(),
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
        })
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

        let mut by_xy: HashMap<(i32, i32), (i32, f32, i32, i32)> =
            HashMap::with_capacity(columns.len());
        for &(x, y, floor_z, floor_z_m, clear_min_z, clear_max_z) in columns {
            if clear_min_z > clear_max_z {
                continue;
            }
            by_xy
                .entry((x, y))
                .and_modify(|e| {
                    if floor_z != i32::MIN {
                        e.0 = floor_z;
                        if floor_z_m.is_finite() {
                            e.1 = floor_z_m;
                        }
                    }
                    e.2 = e.2.min(clear_min_z);
                    e.3 = e.3.max(clear_max_z);
                })
                .or_insert((floor_z, floor_z_m, clear_min_z, clear_max_z));
        }
        if by_xy.is_empty() {
            return Ok((0, None));
        }

        let (map_min_x, map_max_x) = (self.occupied[0].x, self.occupied[self.occupied.len() - 1].x);
        let xy_bounds = self.bounds.zip(self.resolution).filter(|(_, r)| *r > 0.0);

        let mut removed_cells = 0usize;
        // (x, y, eff_clear_min_z, clear_max_z, optional (floor_gz, floor_z_m) when static floor is absent)
        let mut modified_xy: Vec<(i32, i32, i32, i32, Option<(i32, f32)>)> = Vec::new();
        for (&(x, y), &(floor_z, floor_z_m, clear_min_z, clear_max_z)) in &by_xy {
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
            let eff_clear_min_z = if floor_z != i32::MIN {
                clear_min_z.max(floor_z.saturating_add(1))
            } else {
                clear_min_z
            };
            if eff_clear_min_z > clear_max_z {
                continue;
            }
            let expected_floor_z = if floor_z == i32::MIN {
                eff_clear_min_z.saturating_sub(1)
            } else {
                floor_z
            };
            let mut base_floor_z: Option<i32> = None;
            for c in &self.occupied[start..end] {
                if c.z < eff_clear_min_z && (c.z - expected_floor_z).abs() <= 1 {
                    base_floor_z = Some(base_floor_z.map_or(c.z, |prev| prev.max(c.z)));
                }
            }
            let has_surviving_floor = base_floor_z.is_some();
            if !has_surviving_floor && floor_z == i32::MIN {
                continue;
            }
            let stack_base_z = base_floor_z.unwrap_or(floor_z);
            // Clear only the contiguous vertical obstacle stack anchored to the observed floor;
            // stop at the first empty gap so overhanging upper-floor slabs and open-riser stair
            // treads above the robot's current floor are never erased.
            let mut stack_top_z = stack_base_z;
            let mut col_removed = 0usize;
            for c in &self.occupied[start..end] {
                if c.z < eff_clear_min_z || c.z > clear_max_z {
                    continue;
                }
                if c.z > stack_top_z.saturating_add(1) {
                    break;
                }
                stack_top_z = c.z;
                col_removed += 1;
            }
            // Never fabricate floor in empty columns (pits/cliffs/voids) where no
            // static obstacle voxel was removed.
            if col_removed == 0 {
                continue;
            }
            // Preserve static walkable steps and connected stair/ramp treads even when
            // grazing rays miss thin risers near the lower floor.
            let top_cell = SurfaceCell::new(x, y, stack_top_z);
            if self.artifact.surface.observed.binary_search(&top_cell).is_ok() {
                let step_lim = self.graph_config.max_step_cells.max(1);
                if stack_top_z.saturating_sub(stack_base_z) <= step_lim {
                    continue;
                }
                let mut part_of_stair = false;
                'stair_nb: for dx in -2..=2 {
                    for dy in -2..=2 {
                        if dx == 0 && dy == 0 {
                            continue;
                        }
                        for dz in [-1, 1] {
                            let nb = SurfaceCell::new(x + dx, y + dy, stack_top_z + dz);
                            if self.artifact.surface.observed.binary_search(&nb).is_ok() {
                                part_of_stair = true;
                                break 'stair_nb;
                            }
                        }
                    }
                }
                if part_of_stair {
                    continue;
                }
            }
            removed_cells += col_removed;
            let insert_floor = if !has_surviving_floor {
                Some((floor_z, floor_z_m))
            } else {
                None
            };
            modified_xy.push((x, y, eff_clear_min_z, stack_top_z, insert_floor));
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
        for &(x, y, cmin, cmax, insert_floor) in &modified_xy {
            min_x = min_x.min(x);
            max_x = max_x.max(x);
            min_y = min_y.min(y);
            max_y = max_y.max(y);
            min_z = min_z.min(cmin);
            max_z = max_z.max(cmax);
            if let Some((fz, _)) = insert_floor {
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
        let cap = (x_end - x_start).min(4096) + modified_xy.len();
        let mut pairs: Vec<(SurfaceCell, f32)> = Vec::with_capacity(cap);
        let mut cleared_set: HashMap<(i32, i32), (i32, i32)> =
            HashMap::with_capacity(modified_xy.len());
        for &(x, y, cmin, cmax, _) in &modified_xy {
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
            pairs.push((c, f32::NAN));
        }
        for &(x, y, _, _, insert_floor) in &modified_xy {
            if let Some((fz, fz_m)) = insert_floor {
                pairs.push((SurfaceCell::new(x, y, fz), fz_m));
            }
        }
        pairs.sort_unstable_by(|a, b| a.0.cmp(&b.0));
        let mut replacement = Vec::with_capacity(pairs.len());
        let mut replacement_z: Vec<f32> = Vec::with_capacity(pairs.len());
        for (cell, z_m) in pairs {
            if replacement.last() == Some(&cell) {
                if z_m.is_finite() {
                    let prev = replacement_z.last_mut().unwrap();
                    if !prev.is_finite() || z_m > *prev {
                        *prev = z_m;
                    }
                }
            } else {
                replacement.push(cell);
                replacement_z.push(z_m);
            }
        }

        let report =
            self.update_region_with_z(region, &replacement, Some(&replacement_z), &[])?;
        Ok((removed_cells, Some(report)))
    }
}

pub(crate) fn graph_cells(surface: &SurfaceMap) -> Vec<SurfaceCell> {
    let mut cells = surface.observed.clone();
    cells.extend_from_slice(&surface.inferred);
    cells
}

/// Linear-time sorted, deduplicated merge of `observed` and `inferred`.
pub(crate) fn sorted_graph_cells(surface: &SurfaceMap) -> Vec<SurfaceCell> {
    merge_sorted_dedup(&surface.observed, &surface.inferred)
}

/// Align per-voxel top elevation (`max_z`) from `occupied`/`occupied_z` (and optional
/// exact `inferred_z`) onto sorted surface cells, falling back to neighbor interpolation
/// when exact inferred heights are absent.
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
        let mut unresolved = Vec::new();
        for (i, &c) in all_cells.iter().enumerate() {
            if !sz[i].is_nan() {
                continue;
            }
            let mut sum = 0.0_f32;
            let mut cnt = 0u32;
            for (nx, ny) in [
                (c.x - 1, c.y),
                (c.x + 1, c.y),
                (c.x, c.y - 1),
                (c.x, c.y + 1),
            ] {
                if let Some(levels) = columns.get(nx, ny) {
                    for &(tz, nb_idx) in levels {
                        if tz == c.z {
                            let v = sz[nb_idx as usize];
                            if !v.is_nan() {
                                sum += v;
                                cnt += 1;
                            }
                        }
                    }
                }
            }
            if cnt == 0 {
                for (nx, ny) in [
                    (c.x - 1, c.y - 1),
                    (c.x + 1, c.y - 1),
                    (c.x - 1, c.y + 1),
                    (c.x + 1, c.y + 1),
                ] {
                    if let Some(levels) = columns.get(nx, ny) {
                        for &(tz, nb_idx) in levels {
                            if tz == c.z {
                                let v = sz[nb_idx as usize];
                                if !v.is_nan() {
                                    sum += v;
                                    cnt += 1;
                                }
                            }
                        }
                    }
                }
            }
            if cnt > 0 {
                sz[i] = sum / cnt as f32;
            } else {
                unresolved.push(i);
            }
        }
        // Cross-Z bridged stair treads have no same-Z neighbor; linearly interpolate from
        // cardinal neighbors within |dz| <= 1 across up to 2 passes before falling back.
        let res_f = res as f32;
        for _ in 0..2 {
            if unresolved.is_empty() {
                break;
            }
            let mut updates: Vec<(usize, f32)> = Vec::new();
            let mut next_unresolved = Vec::new();
            for &i in &unresolved {
                let c = all_cells[i];
                // PCD voxels use half-cell shifted Z: cz = floor(z / res - 0.5),
                // so cell `c.z` spans [(c.z + 0.5) * res, (c.z + 1.5) * res].
                let z_lo = (c.z as f32 + 0.5) * res_f;
                let z_hi = (c.z as f32 + 1.5) * res_f;
                let mut sum = 0.0_f32;
                let mut cnt = 0u32;
                for (nx, ny) in [
                    (c.x - 1, c.y),
                    (c.x + 1, c.y),
                    (c.x, c.y - 1),
                    (c.x, c.y + 1),
                ] {
                    if let Some(levels) = columns.get(nx, ny) {
                        for &(tz, nb_idx) in levels {
                            if (tz - c.z).abs() <= 1 {
                                let v = sz[nb_idx as usize];
                                if !v.is_nan() {
                                    // Shift cross-Z neighbor height by voxel delta so 2-cell
                                    // stair bridges form a smooth ramp instead of a cliff split.
                                    let est = if tz != c.z {
                                        (v + (c.z - tz) as f32 * res_f).clamp(z_lo, z_hi)
                                    } else {
                                        v
                                    };
                                    sum += est;
                                    cnt += 1;
                                }
                            }
                        }
                    }
                }
                if cnt > 0 {
                    updates.push((i, sum / cnt as f32));
                } else {
                    next_unresolved.push(i);
                }
            }
            for (i, v) in updates {
                sz[i] = v;
            }
            unresolved = next_unresolved;
        }
        for i in unresolved {
            sz[i] = ((all_cells[i].z as f64 + 1.0) * res) as f32;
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
    mut cell_z: Option<&mut Vec<f32>>,
    mut cell_min_z: Option<&mut Vec<f32>>,
    mut cell_max_z: Option<&mut Vec<f32>>,
    region: RegionBounds,
    replacement: &[SurfaceCell],
    replacement_z: Option<&[f32]>,
    res: f64,
) -> Option<RegionDiff> {
    let use_z = cell_z
        .as_deref()
        .is_some_and(|cz| !cz.is_empty() && cz.len() == cells.len());
    if !use_z {
        cell_z = None;
    }
    let use_min_z = cell_min_z
        .as_deref()
        .is_some_and(|cz| !cz.is_empty() && cz.len() == cells.len());
    if !use_min_z {
        cell_min_z = None;
    }
    let use_max_z = cell_max_z
        .as_deref()
        .is_some_and(|cz| !cz.is_empty() && cz.len() == cells.len());
    if !use_max_z {
        cell_max_z = None;
    }
    let lo = cells.partition_point(|c| (c.x, c.y) < (region.min_x, region.min_y));
    let hi = cells.partition_point(|c| (c.x, c.y) <= (region.max_x, region.max_y));
    if lo == hi && replacement.is_empty() {
        return None;
    }
    let replacement_z = if use_z || use_min_z || use_max_z {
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
    let old_slice = &cells[lo..hi];
    let old_z = cell_z.as_deref().map(|cz| &cz[lo..hi]);
    let old_min_z = cell_min_z.as_deref().map(|cz| &cz[lo..hi]);
    let old_max_z = cell_max_z.as_deref().map(|cz| &cz[lo..hi]);
    let mut band = Vec::with_capacity(old_slice.len() + rep.len());
    let mut band_z = if use_z {
        Vec::with_capacity(old_slice.len() + rep.len())
    } else {
        Vec::new()
    };
    let mut band_min_z = if use_min_z {
        Vec::with_capacity(old_slice.len() + rep.len())
    } else {
        Vec::new()
    };
    let mut band_max_z = if use_max_z {
        Vec::with_capacity(old_slice.len() + rep.len())
    } else {
        Vec::new()
    };
    let mut dirty: Option<RegionBounds> = None;
    let mut has_add_or_z_change = false;
    let mut removed = Vec::new();
    let rep_z_at = |j: usize, c: SurfaceCell| -> f32 {
        rep_z
            .and_then(|rz| rz[j].is_finite().then_some(rz[j]))
            .unwrap_or(((c.z as f64 + 1.0) * res) as f32)
    };
    let (mut i, mut j) = (0usize, 0usize);
    while i < old_slice.len() || j < rep.len() {
        match (i < old_slice.len(), j < rep.len()) {
            (true, true) => {
                let a = old_slice[i];
                let b = rep[j];
                if a < b {
                    if region.contains(a) {
                        extend_bounds(&mut dirty, a);
                        removed.push(a);
                    } else if band.last() != Some(&a) {
                        band.push(a);
                        if let Some(oz) = old_z {
                            band_z.push(oz[i]);
                        }
                        if let Some(omz) = old_min_z {
                            band_min_z.push(omz[i]);
                        }
                        if let Some(oxz) = old_max_z {
                            band_max_z.push(oxz[i]);
                        }
                    }
                    i += 1;
                } else if b < a {
                    extend_bounds(&mut dirty, b);
                    has_add_or_z_change = true;
                    if band.last() != Some(&b) {
                        band.push(b);
                        let zv = rep_z_at(j, b);
                        if use_z {
                            band_z.push(zv);
                        }
                        if use_min_z {
                            band_min_z.push(zv);
                        }
                        if use_max_z {
                            band_max_z.push(zv);
                        }
                    }
                    j += 1;
                } else {
                    if let Some(oz) = old_z {
                        let new_z = rep_z
                            .and_then(|rz| rz[j].is_finite().then_some(rz[j]))
                            .unwrap_or(oz[i]);
                        if (new_z - oz[i]).abs() > 1e-6 {
                            extend_bounds(&mut dirty, a);
                            has_add_or_z_change = true;
                        }
                        if band.last() != Some(&a) {
                            band.push(a);
                            band_z.push(new_z);
                            if let Some(omz) = old_min_z {
                                let new_min = rep_z
                                    .and_then(|rz| rz[j].is_finite().then_some(rz[j]))
                                    .unwrap_or(omz[i]);
                                band_min_z.push(new_min);
                            }
                            if let Some(oxz) = old_max_z {
                                let new_max = rep_z
                                    .and_then(|rz| rz[j].is_finite().then_some(rz[j]))
                                    .unwrap_or(oxz[i]);
                                band_max_z.push(new_max);
                            }
                        }
                    } else if band.last() != Some(&a) {
                        band.push(a);
                        if let Some(omz) = old_min_z {
                            let new_min = rep_z
                                .and_then(|rz| rz[j].is_finite().then_some(rz[j]))
                                .unwrap_or(omz[i]);
                            band_min_z.push(new_min);
                        }
                        if let Some(oxz) = old_max_z {
                            let new_max = rep_z
                                .and_then(|rz| rz[j].is_finite().then_some(rz[j]))
                                .unwrap_or(oxz[i]);
                            band_max_z.push(new_max);
                        }
                    }
                    i += 1;
                    j += 1;
                }
            }
            (true, false) => {
                let a = old_slice[i];
                if region.contains(a) {
                    extend_bounds(&mut dirty, a);
                    removed.push(a);
                } else if band.last() != Some(&a) {
                    band.push(a);
                    if let Some(oz) = old_z {
                        band_z.push(oz[i]);
                    }
                    if let Some(omz) = old_min_z {
                        band_min_z.push(omz[i]);
                    }
                    if let Some(oxz) = old_max_z {
                        band_max_z.push(oxz[i]);
                    }
                }
                i += 1;
            }
            (false, true) => {
                let b = rep[j];
                extend_bounds(&mut dirty, b);
                has_add_or_z_change = true;
                if band.last() != Some(&b) {
                    band.push(b);
                    let zv = rep_z_at(j, b);
                    if use_z {
                        band_z.push(zv);
                    }
                    if use_min_z {
                        band_min_z.push(zv);
                    }
                    if use_max_z {
                        band_max_z.push(zv);
                    }
                }
                j += 1;
            }
            (false, false) => break,
        }
    }
    let bounds = dirty?;
    let common_min = old_slice.len().min(band.len());
    let mut prefix = 0usize;
    while prefix < common_min
        && old_slice[prefix] == band[prefix]
        && old_z.map_or(true, |oz| oz[prefix].to_bits() == band_z[prefix].to_bits())
        && old_min_z.map_or(true, |omz| omz[prefix].to_bits() == band_min_z[prefix].to_bits())
        && old_max_z.map_or(true, |oxz| oxz[prefix].to_bits() == band_max_z[prefix].to_bits())
    {
        prefix += 1;
    }
    let mut suffix = 0usize;
    while prefix + suffix < common_min
        && old_slice[old_slice.len() - 1 - suffix] == band[band.len() - 1 - suffix]
        && old_z.map_or(true, |oz| {
            oz[oz.len() - 1 - suffix].to_bits() == band_z[band_z.len() - 1 - suffix].to_bits()
        })
        && old_min_z.map_or(true, |omz| {
            omz[omz.len() - 1 - suffix].to_bits()
                == band_min_z[band_min_z.len() - 1 - suffix].to_bits()
        })
        && old_max_z.map_or(true, |oxz| {
            oxz[oxz.len() - 1 - suffix].to_bits()
                == band_max_z[band_max_z.len() - 1 - suffix].to_bits()
        })
    {
        suffix += 1;
    }
    let dst_lo = lo + prefix;
    let dst_hi = hi - suffix;
    let src_lo = prefix;
    let src_hi = band.len() - suffix;
    let diff = RegionDiff {
        bounds,
        has_add_or_z_change,
        removed,
    };
    if dst_lo == dst_hi && src_lo == src_hi {
        return Some(diff);
    }
    if dst_hi - dst_lo == src_hi - src_lo {
        cells[dst_lo..dst_hi].copy_from_slice(&band[src_lo..src_hi]);
        if let Some(cz) = cell_z {
            cz[dst_lo..dst_hi].copy_from_slice(&band_z[src_lo..src_hi]);
        }
        if let Some(cmz) = cell_min_z {
            cmz[dst_lo..dst_hi].copy_from_slice(&band_min_z[src_lo..src_hi]);
        }
        if let Some(cxz) = cell_max_z {
            cxz[dst_lo..dst_hi].copy_from_slice(&band_max_z[src_lo..src_hi]);
        }
    } else {
        cells.splice(dst_lo..dst_hi, band[src_lo..src_hi].iter().copied());
        if let Some(cz) = cell_z {
            cz.splice(dst_lo..dst_hi, band_z[src_lo..src_hi].iter().copied());
        }
        if let Some(cmz) = cell_min_z {
            cmz.splice(dst_lo..dst_hi, band_min_z[src_lo..src_hi].iter().copied());
        }
        if let Some(cxz) = cell_max_z {
            cxz.splice(dst_lo..dst_hi, band_max_z[src_lo..src_hi].iter().copied());
        }
    }
    Some(diff)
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
}
