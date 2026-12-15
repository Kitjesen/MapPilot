use std::collections::HashMap;
use std::sync::Arc;

use crate::fast_grid::{fast_map_with_capacity, fast_set_with_capacity, ColumnGrid, FastHashMap, FastHashSet};
use crate::ground_query::{self, GroundQueryFailure};
use crate::pcd::{self, MetricBounds, PcdError};
#[cfg(test)]
use crate::SurfaceGraph;
use crate::stable_graph::{LocalWallUpdate, SurfaceGraphSlotOps, WallSeedSource};
use crate::{
    edges, query, route_check, surfaces, GraphConfig, IncrementalGraph, LtMlsGroundConfig,
    LtMlsMetricRegion, LtMlsPose, PlannerArtifact, RegionBounds, RegionUpdateReport, SurfaceCell,
    SurfaceConfig, SurfaceMap,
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

pub(crate) struct WallPatchBase {
    pub(crate) columns: Arc<ColumnGrid<(i32, u32)>>,
    pub(crate) wall: Vec<f32>,
    pub(crate) overlay: FastHashMap<SurfaceCell, f32>,
    pub(crate) has_any_wall: bool,
    pub(crate) dirty: Vec<RegionBounds>,
}

/// Persistent Rust-side planner state for map updates.
///
/// Product and mapd adapters can own this value across queries. It keeps the
/// source evidence beside the prepared artifact so an update cannot silently
/// rebuild from a different occupied/free snapshot.
pub struct PlannerState {
    pub(crate) occupied: Vec<SurfaceCell>,
    /// Per-voxel top elevation (`max_z`, meters) aligned 1:1 with `occupied` for PCD maps.
    pub(crate) occupied_z: Vec<f32>,
    /// Metric step limit (meters) used when building the prepared graph (`0.0` = integer-cell mode).
    pub(crate) metric_step_limit_m: f32,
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
    pub(crate) wall_patch_base: Option<WallPatchBase>,
}

impl PlannerState {
    #[allow(clippy::too_many_arguments)]
    fn from_sorted_evidence(
        occupied: Vec<SurfaceCell>,
        occupied_z: Vec<f32>,
        metric_step_limit_m: f32,
        known_free: Vec<SurfaceCell>,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
        resolution: Option<f64>,
        bounds: Option<MetricBounds>,
    ) -> Self {
        let (surface, occupied_grid) =
            surfaces::extract_surfaces_from_sorted(&occupied, &[], surface_config);
        let all_cells = sorted_graph_cells(&surface);
        let res = resolution.unwrap_or(0.20);
        let surface_z = if !occupied_z.is_empty() && occupied_z.len() == occupied.len() {
            compute_surface_z_for_slice(&all_cells, &occupied, &occupied_z, res)
        } else {
            None
        };
        let (graph, cache) = edges::build_graph_with_cache_occupied_metric(
            all_cells,
            surface_z,
            metric_step_limit_m,
            res,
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
            occupied_z,
            metric_step_limit_m,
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
            wall_patch_base: None,
        }
    }

    pub fn new(
        occupied: Vec<SurfaceCell>,
        known_free: Vec<SurfaceCell>,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
    ) -> Self {
        let occupied = sort_dedup_cells(occupied);
        let known_free = sort_dedup_cells(known_free);
        Self::from_sorted_evidence(
            occupied,
            Vec::new(),
            0.0,
            known_free,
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
        Self::from_pcd_bytes_with_step_limit(bytes, resolution, surface_config, graph_config, 0.0)
    }

    pub(crate) fn from_pcd_bytes_with_step_limit(
        bytes: &[u8],
        resolution: f64,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
        metric_step_limit_m: f32,
    ) -> Result<Self, PcdError> {
        let voxel_map = pcd::load_pcd_voxels_from_bytes(bytes, resolution)?;
        let bounds = (voxel_map.point_count > 0).then_some(voxel_map.bounds);
        // `load_pcd_voxels_from_bytes` returns strictly sorted unique cells.
        Ok(Self::from_sorted_evidence(
            voxel_map.occupied,
            voxel_map.occupied_z,
            metric_step_limit_m,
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
        Self::from_pcd_path_with_step_limit(path, resolution, surface_config, graph_config, 0.0)
    }

    pub(crate) fn from_pcd_path_with_step_limit(
        path: impl AsRef<std::path::Path>,
        resolution: f64,
        surface_config: SurfaceConfig,
        graph_config: GraphConfig,
        metric_step_limit_m: f32,
    ) -> Result<Self, PcdError> {
        let bytes = std::fs::read(path.as_ref())
            .map_err(|e| PcdError(format!("failed to read PCD {:?}: {e}", path.as_ref())))?;
        Self::from_pcd_bytes_with_step_limit(
            &bytes,
            resolution,
            surface_config,
            graph_config,
            metric_step_limit_m,
        )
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
            metric_step_limit_m: 0.0,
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
            wall_patch_base: None,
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
        Self {
            occupied: Vec::new(),
            occupied_z: Vec::new(),
            metric_step_limit_m: 0.0,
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
            wall_patch_base: None,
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
        occupied: Vec<SurfaceCell>,
        known_free: Vec<SurfaceCell>,
        surface_config: SurfaceConfig,
    ) {
        let occupied = sort_dedup_cells(occupied);
        let known_free = sort_dedup_cells(known_free);
        self.occupied = occupied;
        self.occupied_z.clear();
        self.metric_step_limit_m = 0.0;
        self.known_free = known_free;
        self.surface_config = surface_config;
        self.surface_source = false;
        self.query_surface.take();
        self.geometry_index.take();
        self.wall_patch_base = None;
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
        // Take `geometry_index` first to drop its `Arc<ColumnGrid>` clone so `prev_surface`
        // holds unique ownership (`Arc::strong_count == 1`) for zero-copy in-place patching.
        let mut prev_geom = self
            .geometry_index
            .take()
            .map(route_check::Index::into_parts);
        let mut prev_surface = self.query_surface.take();

        let precomputed_aabbs = prev_surface.as_ref().map(|qs| qs.edge_aabbs());
        let incremental_graph = self.incremental_graph.get_or_insert_with(|| {
            IncrementalGraph::from_graph_for_state(&self.artifact.graph, precomputed_aabbs)
        });

        let wall_source = if let Some(ref qs) = prev_surface {
            let (columns, wall, has_any_wall) = qs.wall_base_parts();
            Some(WallSeedSource::LiveSurface {
                columns,
                wall,
                has_any_wall,
            })
        } else {
            self.wall_patch_base.as_mut().map(WallSeedSource::PatchBase)
        };

        let res = self.resolution.unwrap_or(0.20);
        let (report, patch_info) = update_region_sorted(
            &mut self.artifact,
            &mut self.occupied,
            &mut self.occupied_z,
            self.metric_step_limit_m,
            res,
            &mut self.known_free,
            region,
            replacement_occupied,
            replacement_z,
            replacement_known_free,
            self.surface_config,
            self.graph_config,
            incremental_graph,
            wall_source,
        );

        if report.graph_rebuilt_globally {
            self.wall_patch_base = None;
            return Ok(report);
        }

        // Fast no-op or in-place cache maintenance: keeps `query_surface` and `geometry_index`
        // hot across consecutive region updates without full-map rebuilds.
        if let Some(mut qs) = prev_surface.take() {
            let nothing_changed = patch_info.occ_dirty.is_none()
                && patch_info.surface_dirty.is_none()
                && patch_info.slot_ops.is_none();
            let surface_ok = if nothing_changed {
                true
            } else if patch_info.repair_region.is_none() {
                // Only `known_free` or interior `occupied` changed without affecting surfaces or graph.
                true
            } else if let (Some(ref wall_upd), Some(ref slot_ops)) =
                (&patch_info.wall_update, &patch_info.slot_ops)
            {
                let z_dirty = union_bounds(patch_info.surface_dirty, patch_info.occ_dirty);
                qs.apply_incremental_patch(
                    &self.artifact.surface,
                    &self.artifact.graph,
                    &self.occupied,
                    &self.occupied_z,
                    res,
                    z_dirty,
                    wall_upd,
                    slot_ops,
                )
            } else {
                false
            };

            if surface_ok {
                let surface_arc = Arc::clone(qs.columns_arc());
                let _ = self.query_surface.set(qs);
                self.wall_patch_base = None;
                if let Some((mut occ_grid, prev_mask)) = prev_geom.take() {
                    let occ_ok = match patch_info.occ_dirty {
                        Some(dirty) => occ_grid.patch_xy_range_from_sorted(
                            &self.occupied,
                            dirty.min_x,
                            dirty.max_x,
                            dirty.min_y,
                            dirty.max_y,
                        ),
                        None => true,
                    };
                    if occ_ok {
                        let next_mask = match (patch_info.occ_dirty, prev_mask) {
                            (None, mask) => mask,
                            (Some(dirty), Some(mut mask)) => {
                                if mask.update_region(
                                    &occ_grid,
                                    dirty.min_x,
                                    dirty.max_x,
                                    dirty.min_y,
                                    dirty.max_y,
                                ) {
                                    Some(mask)
                                } else {
                                    route_check::OccZMask::from_occupied(&occ_grid)
                                }
                            }
                            _ => route_check::OccZMask::from_occupied(&occ_grid),
                        };
                        let _ = self.geometry_index.set(route_check::Index::from_parts(
                            occ_grid,
                            surface_arc,
                            next_mask,
                        ));
                    }
                }
            } else {
                // Fallback: preserve `WallPatchBase` for lazy rebuild on next query.
                let (_, _, has_any_wall) = qs.wall_base_parts();
                let (columns, mut wall) = qs.into_wall_base();
                let mut overlay = fast_map_with_capacity(0);
                let mut has_wall = has_any_wall;
                let mut dirty = Vec::new();
                if let Some(wall_upd) = patch_info.wall_update {
                    for (&cell, &w) in wall_upd.local_cells.iter().zip(wall_upd.local_wall.iter()) {
                        if w > 0.0 && w.is_finite() {
                            has_wall = true;
                        }
                        if let Some(pi) = columns.find_index(cell) {
                            wall[pi] = w;
                        } else {
                            overlay.insert(cell, w);
                        }
                    }
                    if !wall_upd.own_resolved_in_window {
                        if let Some(rr) = patch_info.repair_region {
                            dirty.push(rr);
                        }
                    }
                } else if let Some(rr) = patch_info.repair_region {
                    dirty.push(rr);
                }
                self.wall_patch_base = Some(WallPatchBase {
                    columns,
                    wall,
                    overlay,
                    has_any_wall: has_wall,
                    dirty,
                });
            }
        }

        Ok(report)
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

/// Linear-time sorted, deduplicated merge of `observed` and `inferred`.
pub(crate) fn sorted_graph_cells(surface: &SurfaceMap) -> Vec<SurfaceCell> {
    merge_sorted_dedup(&surface.observed, &surface.inferred)
}

/// Align per-voxel top elevation (`max_z`) from `occupied`/`occupied_z` onto sorted
/// surface cells, interpolating inferred hole-closed cells from same-layer neighbors.
pub(crate) fn compute_surface_z(
    all_cells: &[SurfaceCell],
    occupied: &[SurfaceCell],
    occupied_z: &[f32],
    columns: &ColumnGrid<(i32, u32)>,
    res: f64,
) -> Option<Vec<f32>> {
    if occupied_z.is_empty() || occupied_z.len() != occupied.len() {
        return None;
    }
    let mut sz = vec![f32::NAN; all_cells.len()];
    let mut j = 0usize;
    let mut has_inferred = false;
    for (i, &c) in all_cells.iter().enumerate() {
        if j < occupied.len() && occupied[j] < c {
            let skip = occupied[j..].partition_point(|o| *o < c);
            j += skip;
        }
        if j < occupied.len() && occupied[j] == c {
            sz[i] = occupied_z[j];
            j += 1;
        } else {
            has_inferred = true;
        }
    }
    if has_inferred {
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
            sz[i] = if cnt > 0 {
                sum / cnt as f32
            } else {
                ((c.z as f64 + 1.0) * res) as f32
            };
        }
    }
    Some(sz)
}

pub(crate) fn compute_surface_z_for_slice(
    cells: &[SurfaceCell],
    occupied: &[SurfaceCell],
    occupied_z: &[f32],
    res: f64,
) -> Option<Vec<f32>> {
    if occupied_z.is_empty() || occupied_z.len() != occupied.len() {
        return None;
    }
    let columns = ColumnGrid::from_sorted_indexed(cells);
    compute_surface_z(cells, occupied, occupied_z, &columns, res)
}

/// Extract cells in `[min_x..=max_x] x [min_y..=max_y]` from a `(x, y, z)`-sorted
/// slice, using per-X binary search when the X span is narrow to skip unrelated Y rows.
pub(crate) fn collect_xy_range(
    sorted: &[SurfaceCell],
    min_x: i32,
    max_x: i32,
    min_y: i32,
    max_y: i32,
) -> Vec<SurfaceCell> {
    let band = xy_slice(sorted, min_x, min_y, max_x, max_y);
    if band.is_empty() {
        return Vec::new();
    }
    let span_x = i64::from(max_x) - i64::from(min_x) + 1;
    if span_x <= 1 || band.len() <= 256 || span_x * 64 >= band.len() as i64 {
        return band
            .iter()
            .copied()
            .filter(|c| c.y >= min_y && c.y <= max_y)
            .collect();
    }
    let mut out = Vec::with_capacity(band.len().min(4096));
    let mut cursor = 0usize;
    for x in min_x..=max_x {
        let rest = &band[cursor..];
        let lo = rest.partition_point(|c| (c.x, c.y) < (x, min_y));
        cursor += lo;
        let rest = &band[cursor..];
        let hi = rest.partition_point(|c| (c.x, c.y) <= (x, max_y));
        out.extend_from_slice(&rest[..hi]);
        cursor += hi;
        if cursor >= band.len() {
            break;
        }
    }
    out
}

fn collect_region_sorted_vec(sorted: &[SurfaceCell], bounds: RegionBounds) -> Vec<SurfaceCell> {
    let band = xy_slice(sorted, bounds.min_x, bounds.min_y, bounds.max_x, bounds.max_y);
    if band.is_empty() {
        return Vec::new();
    }
    let span_x = i64::from(bounds.max_x) - i64::from(bounds.min_x) + 1;
    if span_x <= 1 || band.len() <= 256 || span_x * 64 >= band.len() as i64 {
        return band
            .iter()
            .copied()
            .filter(|c| bounds.contains(*c))
            .collect();
    }
    let mut out = Vec::with_capacity(band.len().min(4096));
    let mut cursor = 0usize;
    for x in bounds.min_x..=bounds.max_x {
        let rest = &band[cursor..];
        let lo = rest.partition_point(|c| (c.x, c.y) < (x, bounds.min_y));
        cursor += lo;
        let rest = &band[cursor..];
        let hi = rest.partition_point(|c| (c.x, c.y) <= (x, bounds.max_y));
        for &c in &rest[..hi] {
            if c.z >= bounds.min_z && c.z <= bounds.max_z {
                out.push(c);
            }
        }
        cursor += hi;
        if cursor >= band.len() {
            break;
        }
    }
    out
}

fn extend_z_bounds_xy(
    sorted: &[SurfaceCell],
    min_x: i32,
    max_x: i32,
    min_y: i32,
    max_y: i32,
    expanded: &mut RegionBounds,
) {
    let band = xy_slice(sorted, min_x, min_y, max_x, max_y);
    if band.is_empty() {
        return;
    }
    let span_x = i64::from(max_x) - i64::from(min_x) + 1;
    if span_x <= 1 || band.len() <= 256 || span_x * 64 >= band.len() as i64 {
        for &c in band {
            if c.y >= min_y && c.y <= max_y {
                expanded.min_z = expanded.min_z.min(c.z);
                expanded.max_z = expanded.max_z.max(c.z);
            }
        }
        return;
    }
    let mut cursor = 0usize;
    for x in min_x..=max_x {
        let rest = &band[cursor..];
        let lo = rest.partition_point(|c| (c.x, c.y) < (x, min_y));
        cursor += lo;
        let rest = &band[cursor..];
        let hi = rest.partition_point(|c| (c.x, c.y) <= (x, max_y));
        for &c in &rest[..hi] {
            expanded.min_z = expanded.min_z.min(c.z);
            expanded.max_z = expanded.max_z.max(c.z);
        }
        cursor += hi;
        if cursor >= band.len() {
            break;
        }
    }
}

/// Extract sorted, deduplicated surface cells inside `bounds` via per-X binary search.
pub(crate) fn collect_sorted_region(surface: &SurfaceMap, bounds: RegionBounds) -> Vec<SurfaceCell> {
    let obs = collect_region_sorted_vec(&surface.observed, bounds);
    let inf = collect_region_sorted_vec(&surface.inferred, bounds);
    if inf.is_empty() {
        return obs;
    }
    if obs.is_empty() {
        return inf;
    }
    merge_sorted_dedup(&obs, &inf)
}

fn merge_sorted_dedup(a: &[SurfaceCell], b: &[SurfaceCell]) -> Vec<SurfaceCell> {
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
fn xy_slice(
    sorted: &[SurfaceCell],
    min_x: i32,
    min_y: i32,
    max_x: i32,
    max_y: i32,
) -> &[SurfaceCell] {
    let lo = sorted.partition_point(|c| (c.x, c.y) < (min_x, min_y));
    let hi = sorted.partition_point(|c| (c.x, c.y) <= (max_x, max_y));
    &sorted[lo..hi]
}

fn ensure_strictly_sorted(cells: &mut Vec<SurfaceCell>) {
    if !cells.windows(2).all(|w| w[0] < w[1]) {
        cells.sort_unstable();
        cells.dedup();
    }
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

#[inline]
fn union_bounds(a: Option<RegionBounds>, b: Option<RegionBounds>) -> Option<RegionBounds> {
    match (a, b) {
        (Some(x), Some(y)) => Some(RegionBounds::new(
            x.min_x.min(y.min_x),
            x.max_x.max(y.max_x),
            x.min_y.min(y.min_y),
            x.max_y.max(y.max_y),
            x.min_z.min(y.min_z),
            x.max_z.max(y.max_z),
        )),
        (Some(x), None) => Some(x),
        (None, Some(y)) => Some(y),
        (None, None) => None,
    }
}

/// Replaces all cells inside `region` in a strictly sorted `Vec<SurfaceCell>`
/// using a linear O(band) merge and in-place overwrite when slice length is unchanged.
/// Returns the tight bounding box of cells actually added or removed, or `None` if unchanged.
fn splice_region(
    cells: &mut Vec<SurfaceCell>,
    region: RegionBounds,
    replacement: &[SurfaceCell],
) -> Option<RegionBounds> {
    let lo = cells.partition_point(|c| (c.x, c.y) < (region.min_x, region.min_y));
    let hi = cells.partition_point(|c| (c.x, c.y) <= (region.max_x, region.max_y));
    if lo == hi && replacement.is_empty() {
        return None;
    }
    let mut rep_owned: Vec<SurfaceCell>;
    let rep: &[SurfaceCell] = if replacement.windows(2).all(|w| w[0] < w[1]) {
        replacement
    } else {
        rep_owned = replacement.to_vec();
        rep_owned.sort_unstable();
        rep_owned.dedup();
        &rep_owned
    };

    // Fast path: when `(lo..hi)` spans many unrelated Y rows across narrow X,
    // locate exact differing indices per X column without copying untouched rows.
    let span_x = i64::from(region.max_x) - i64::from(region.min_x) + 1;
    if span_x > 1 && (hi - lo) > 256 && span_x * 64 < (hi - lo) as i64 {
        let mut dirty: Option<RegionBounds> = None;
        let mut diff_lo = usize::MAX;
        let mut diff_hi = 0usize;
        let mut rep_first = usize::MAX;
        let mut rep_last = 0usize;
        let mut c_cur = lo;
        let mut r_cur = 0usize;
        for x in region.min_x..=region.max_x {
            let x_lo =
                c_cur + cells[c_cur..hi].partition_point(|c| (c.x, c.y) < (x, region.min_y));
            let x_hi =
                x_lo + cells[x_lo..hi].partition_point(|c| (c.x, c.y) <= (x, region.max_y));
            c_cur = x_hi;
            let r_lo = r_cur + rep[r_cur..].partition_point(|c| c.x < x);
            let r_hi = r_lo + rep[r_lo..].partition_point(|c| c.x <= x);
            r_cur = r_hi;
            let (mut i, mut j) = (x_lo, r_lo);
            while i < x_hi || j < r_hi {
                match (i < x_hi, j < r_hi) {
                    (true, true) => {
                        let a = cells[i];
                        let b = rep[j];
                        if a < b {
                            if region.contains(a) {
                                extend_bounds(&mut dirty, a);
                                diff_lo = diff_lo.min(i);
                                diff_hi = diff_hi.max(i + 1);
                            }
                            i += 1;
                        } else if b < a {
                            extend_bounds(&mut dirty, b);
                            diff_lo = diff_lo.min(i);
                            diff_hi = diff_hi.max(i);
                            rep_first = rep_first.min(j);
                            rep_last = rep_last.max(j + 1);
                            j += 1;
                        } else {
                            i += 1;
                            j += 1;
                        }
                    }
                    (true, false) => {
                        let a = cells[i];
                        if region.contains(a) {
                            extend_bounds(&mut dirty, a);
                            diff_lo = diff_lo.min(i);
                            diff_hi = diff_hi.max(i + 1);
                        }
                        i += 1;
                    }
                    (false, true) => {
                        let b = rep[j];
                        extend_bounds(&mut dirty, b);
                        diff_lo = diff_lo.min(x_hi);
                        diff_hi = diff_hi.max(x_hi);
                        rep_first = rep_first.min(j);
                        rep_last = rep_last.max(j + 1);
                        j += 1;
                    }
                    (false, false) => break,
                }
            }
        }
        let dirty = dirty?;
        let r_start = if diff_lo < hi {
            rep.partition_point(|c| *c < cells[diff_lo]).min(rep_first)
        } else {
            rep_first
        };
        let r_end = if diff_hi < hi {
            rep.partition_point(|c| *c < cells[diff_hi]).max(rep_last)
        } else {
            rep.len()
        };
        let mut band = Vec::with_capacity((diff_hi - diff_lo) + r_end.saturating_sub(r_start));
        let (mut i, mut j) = (diff_lo, r_start);
        while i < diff_hi || j < r_end {
            match (i < diff_hi, j < r_end) {
                (true, true) => {
                    let a = cells[i];
                    let b = rep[j];
                    if a < b {
                        if !region.contains(a) && band.last() != Some(&a) {
                            band.push(a);
                        }
                        i += 1;
                    } else if b < a {
                        if band.last() != Some(&b) {
                            band.push(b);
                        }
                        j += 1;
                    } else {
                        if band.last() != Some(&a) {
                            band.push(a);
                        }
                        i += 1;
                        j += 1;
                    }
                }
                (true, false) => {
                    let a = cells[i];
                    if !region.contains(a) && band.last() != Some(&a) {
                        band.push(a);
                    }
                    i += 1;
                }
                (false, true) => {
                    let b = rep[j];
                    if band.last() != Some(&b) {
                        band.push(b);
                    }
                    j += 1;
                }
                (false, false) => break,
            }
        }
        if diff_hi - diff_lo == band.len() {
            cells[diff_lo..diff_hi].copy_from_slice(&band);
        } else {
            cells.splice(diff_lo..diff_hi, band);
        }
        return Some(dirty);
    }

    if replacement.is_empty() && !cells[lo..hi].iter().any(|c| region.contains(*c)) {
        return None;
    }

    let old_slice = &cells[lo..hi];
    let mut band = Vec::with_capacity(old_slice.len() + rep.len());
    let mut dirty: Option<RegionBounds> = None;
    let (mut i, mut j) = (0usize, 0usize);
    while i < old_slice.len() || j < rep.len() {
        match (i < old_slice.len(), j < rep.len()) {
            (true, true) => {
                let a = old_slice[i];
                let b = rep[j];
                if a < b {
                    if region.contains(a) {
                        extend_bounds(&mut dirty, a);
                    } else if band.last() != Some(&a) {
                        band.push(a);
                    }
                    i += 1;
                } else if b < a {
                    extend_bounds(&mut dirty, b);
                    if band.last() != Some(&b) {
                        band.push(b);
                    }
                    j += 1;
                } else {
                    if band.last() != Some(&a) {
                        band.push(a);
                    }
                    i += 1;
                    j += 1;
                }
            }
            (true, false) => {
                let a = old_slice[i];
                if region.contains(a) {
                    extend_bounds(&mut dirty, a);
                } else if band.last() != Some(&a) {
                    band.push(a);
                }
                i += 1;
            }
            (false, true) => {
                let b = rep[j];
                extend_bounds(&mut dirty, b);
                if band.last() != Some(&b) {
                    band.push(b);
                }
                j += 1;
            }
            (false, false) => break,
        }
    }
    let dirty = dirty?;

    // Trim unchanged prefix/suffix so only the minimal differing range shifts.
    let mut prefix = 0usize;
    let common_min = old_slice.len().min(band.len());
    while prefix < common_min && old_slice[prefix] == band[prefix] {
        prefix += 1;
    }
    let mut suffix = 0usize;
    while prefix + suffix < common_min
        && old_slice[old_slice.len() - 1 - suffix] == band[band.len() - 1 - suffix]
    {
        suffix += 1;
    }
    let dst_lo = lo + prefix;
    let dst_hi = hi - suffix;
    let src_lo = prefix;
    let src_hi = band.len() - suffix;
    if dst_lo == dst_hi && src_lo == src_hi {
        return Some(dirty);
    }
    if dst_hi - dst_lo == src_hi - src_lo {
        cells[dst_lo..dst_hi].copy_from_slice(&band[src_lo..src_hi]);
    } else {
        cells.splice(dst_lo..dst_hi, band[src_lo..src_hi].iter().copied());
    }
    Some(dirty)
}

/// Apply one bounded source-map update and preserve stable node IDs where the
/// rebuilt graph still contains the same surface cell.
///
/// Surface extraction and graph repair are bounded to the changed region plus
/// the configured closing/clearance halo. The stable graph owns node and edge
/// identity across the update.
#[allow(clippy::too_many_arguments)]
struct RegionPatchInfo {
    occ_dirty: Option<RegionBounds>,
    surface_dirty: Option<RegionBounds>,
    repair_region: Option<RegionBounds>,
    wall_update: Option<LocalWallUpdate>,
    slot_ops: Option<SurfaceGraphSlotOps>,
}

fn splice_region_with_z(
    cells: &mut Vec<SurfaceCell>,
    cell_z: &mut Vec<f32>,
    region: RegionBounds,
    replacement: &[SurfaceCell],
    replacement_z: Option<&[f32]>,
    res: f64,
) -> Option<RegionBounds> {
    if cell_z.len() != cells.len() || cell_z.is_empty() {
        return splice_region(cells, region, replacement);
    }
    let lo = cells.partition_point(|c| (c.x, c.y) < (region.min_x, region.min_y));
    let hi = cells.partition_point(|c| (c.x, c.y) <= (region.max_x, region.max_y));
    if lo == hi && replacement.is_empty() {
        return None;
    }
    let replacement_z = replacement_z.filter(|rz| rz.len() == replacement.len());
    let mut rep_owned: Vec<SurfaceCell>;
    let mut rep_z_owned: Vec<f32>;
    let (rep, rep_z): (&[SurfaceCell], Option<&[f32]>) =
        if replacement.windows(2).all(|w| w[0] < w[1]) {
            (replacement, replacement_z)
        } else {
            let mut pairs: Vec<(SurfaceCell, f32)> = replacement
                .iter()
                .enumerate()
                .map(|(k, &c)| (c, replacement_z.map_or(f32::NAN, |rz| rz[k])))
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
            (
                &rep_owned,
                replacement_z.map(|_| rep_z_owned.as_slice()),
            )
        };
    if rep.is_empty() && !cells[lo..hi].iter().any(|c| region.contains(*c)) {
        return None;
    }
    let old_slice = &cells[lo..hi];
    let old_z = &cell_z[lo..hi];
    let mut band = Vec::with_capacity(old_slice.len() + rep.len());
    let mut band_z = Vec::with_capacity(old_slice.len() + rep.len());
    let mut dirty: Option<RegionBounds> = None;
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
                    } else if band.last() != Some(&a) {
                        band.push(a);
                        band_z.push(old_z[i]);
                    }
                    i += 1;
                } else if b < a {
                    extend_bounds(&mut dirty, b);
                    if band.last() != Some(&b) {
                        band.push(b);
                        band_z.push(rep_z_at(j, b));
                    }
                    j += 1;
                } else {
                    let new_z = rep_z
                        .and_then(|rz| rz[j].is_finite().then_some(rz[j]))
                        .unwrap_or(old_z[i]);
                    if (new_z - old_z[i]).abs() > 1e-6 {
                        extend_bounds(&mut dirty, a);
                    }
                    if band.last() != Some(&a) {
                        band.push(a);
                        band_z.push(new_z);
                    }
                    i += 1;
                    j += 1;
                }
            }
            (true, false) => {
                let a = old_slice[i];
                if region.contains(a) {
                    extend_bounds(&mut dirty, a);
                } else if band.last() != Some(&a) {
                    band.push(a);
                    band_z.push(old_z[i]);
                }
                i += 1;
            }
            (false, true) => {
                let b = rep[j];
                extend_bounds(&mut dirty, b);
                if band.last() != Some(&b) {
                    band.push(b);
                    band_z.push(rep_z_at(j, b));
                }
                j += 1;
            }
            (false, false) => break,
        }
    }
    let dirty = dirty?;
    let mut prefix = 0usize;
    let common_min = old_slice.len().min(band.len());
    while prefix < common_min
        && old_slice[prefix] == band[prefix]
        && old_z[prefix].to_bits() == band_z[prefix].to_bits()
    {
        prefix += 1;
    }
    let mut suffix = 0usize;
    while prefix + suffix < common_min
        && old_slice[old_slice.len() - 1 - suffix] == band[band.len() - 1 - suffix]
        && old_z[old_z.len() - 1 - suffix].to_bits() == band_z[band_z.len() - 1 - suffix].to_bits()
    {
        suffix += 1;
    }
    let dst_lo = lo + prefix;
    let dst_hi = hi - suffix;
    let src_lo = prefix;
    let src_hi = band.len() - suffix;
    if dst_lo == dst_hi && src_lo == src_hi {
        return Some(dirty);
    }
    if dst_hi - dst_lo == src_hi - src_lo {
        cells[dst_lo..dst_hi].copy_from_slice(&band[src_lo..src_hi]);
        cell_z[dst_lo..dst_hi].copy_from_slice(&band_z[src_lo..src_hi]);
    } else {
        cells.splice(dst_lo..dst_hi, band[src_lo..src_hi].iter().copied());
        cell_z.splice(dst_lo..dst_hi, band_z[src_lo..src_hi].iter().copied());
    }
    Some(dirty)
}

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
    ensure_strictly_sorted(occupied);
    ensure_strictly_sorted(known_free);
    ensure_strictly_sorted(&mut artifact.surface.observed);
    ensure_strictly_sorted(&mut artifact.surface.inferred);
    let mut empty_z = Vec::new();
    update_region_sorted(
        artifact,
        occupied,
        &mut empty_z,
        0.0,
        0.20,
        known_free,
        region,
        replacement_occupied,
        None,
        replacement_known_free,
        surface_config,
        graph_config,
        incremental_graph,
        None,
    )
    .0
}

#[allow(clippy::too_many_arguments)]
fn update_region_sorted(
    artifact: &mut PlannerArtifact,
    occupied: &mut Vec<SurfaceCell>,
    occupied_z: &mut Vec<f32>,
    metric_step_limit_m: f32,
    resolution: f64,
    known_free: &mut Vec<SurfaceCell>,
    region: RegionBounds,
    replacement_occupied: &[SurfaceCell],
    replacement_z: Option<&[f32]>,
    replacement_known_free: &[SurfaceCell],
    surface_config: SurfaceConfig,
    graph_config: GraphConfig,
    incremental_graph: &mut IncrementalGraph,
    wall_source: Option<WallSeedSource<'_>>,
) -> (RegionUpdateReport, RegionPatchInfo) {
    debug_assert!(replacement_occupied
        .iter()
        .all(|cell| region.contains(*cell)));
    debug_assert!(replacement_known_free
        .iter()
        .all(|cell| region.contains(*cell)));

    let occ_dirty = splice_region_with_z(
        occupied,
        occupied_z,
        region,
        replacement_occupied,
        replacement_z,
        resolution,
    );
    let free_dirty = splice_region(known_free, region, replacement_known_free);

    let Some(src_dirty) = union_bounds(occ_dirty, free_dirty) else {
        return (
            RegionUpdateReport {
                expanded_region: region,
                replaced_occupied: replacement_occupied.len(),
                replaced_known_free: replacement_known_free.len(),
                surface_cells_rebuilt: 0,
                affected_nodes: 0,
                affected_edges: 0,
                preserved_nodes: artifact.graph.nodes.len(),
                preserved_edges: artifact.graph.edges.len(),
                reused_nodes: artifact.graph.nodes.len(),
                new_nodes: 0,
                removed_nodes: 0,
                reused_edges: artifact.graph.edges.len(),
                rebuilt_edges: 0,
                route_replan_required: false,
                graph_rebuilt_globally: false,
            },
            RegionPatchInfo {
                occ_dirty,
                surface_dirty: None,
                repair_region: None,
                wall_update: None,
                slot_ops: None,
            },
        );
    };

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
    let mut expanded = src_dirty.expand(halo.saturating_add(1), 0);
    let context_xy = expanded.expand(halo, 0);
    // Keep complete columns inside the extraction context so a cropped wall
    // cannot acquire an artificial top surface.
    for slice in [
        occupied.as_slice(),
        known_free.as_slice(),
        artifact.surface.observed.as_slice(),
        artifact.surface.inferred.as_slice(),
    ] {
        extend_z_bounds_xy(
            slice,
            context_xy.min_x,
            context_xy.max_x,
            context_xy.min_y,
            context_xy.max_y,
            &mut expanded,
        );
    }
    let context = expanded.expand(halo, 0);
    let local_occupied = collect_region_sorted_vec(occupied, context);
    let local_surface =
        surfaces::extract_surfaces_from_sorted(&local_occupied, &[], surface_config).0;
    let local_surface_cells = local_surface.observed.len() + local_surface.inferred.len();

    let local_observed: Vec<_> = local_surface
        .observed
        .into_iter()
        .filter(|cell| expanded.contains(*cell))
        .collect();
    let local_inferred: Vec<_> = local_surface
        .inferred
        .into_iter()
        .filter(|cell| expanded.contains(*cell))
        .collect();
    let obs_dirty = splice_region(&mut artifact.surface.observed, expanded, &local_observed);
    let inf_dirty = splice_region(&mut artifact.surface.inferred, expanded, &local_inferred);

    let surface_dirty = union_bounds(obs_dirty, inf_dirty);

    // Tighten graph repair to the exact cells whose surface or wall-adjacent
    // occupied evidence changed, avoiding rebuilding unchanged outer halo bands.
    let graph_dirty = union_bounds(surface_dirty, occ_dirty.map(|b| b.expand(1, 0)));
    let Some(repair_region) = graph_dirty else {
        return (
            RegionUpdateReport {
                expanded_region: expanded,
                replaced_occupied: replacement_occupied.len(),
                replaced_known_free: replacement_known_free.len(),
                surface_cells_rebuilt: local_surface_cells,
                affected_nodes: 0,
                affected_edges: 0,
                preserved_nodes: artifact.graph.nodes.len(),
                preserved_edges: artifact.graph.edges.len(),
                reused_nodes: artifact.graph.nodes.len(),
                new_nodes: 0,
                removed_nodes: 0,
                reused_edges: artifact.graph.edges.len(),
                rebuilt_edges: 0,
                route_replan_required: false,
                graph_rebuilt_globally: false,
            },
            RegionPatchInfo {
                occ_dirty,
                surface_dirty,
                repair_region: None,
                wall_update: None,
                slot_ops: None,
            },
        );
    };

    let (affected_nodes, affected_edges) = incremental_graph.count_affected(repair_region);
    let preserved_nodes = artifact.graph.nodes.len().saturating_sub(affected_nodes);
    let preserved_edges = artifact.graph.edges.len().saturating_sub(affected_edges);

    let old_node_count = artifact.graph.nodes.len();
    let (graph_report, patch_delta, wall_update) = incremental_graph.update_local_surface(
        &artifact.surface,
        repair_region,
        graph_config,
        occupied,
        occupied_z,
        metric_step_limit_m,
        resolution,
        surface_config.clearance_cells,
        wall_source,
    );
    let slot_ops =
        incremental_graph.apply_patch_to_surface_graph(&mut artifact.graph, &patch_delta);
    (
        RegionUpdateReport {
            expanded_region: repair_region,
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
        },
        RegionPatchInfo {
            occ_dirty,
            surface_dirty,
            repair_region: Some(repair_region),
            wall_update,
            slot_ops: Some(slot_ops),
        },
    )
}
