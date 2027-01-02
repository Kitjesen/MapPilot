use std::sync::{Arc, OnceLock};

use crate::adjacency::{self, CsrAdjacency, MetricStep};
use crate::fast_grid::ColumnGrid;
use crate::ground_query::{self, GroundQueryFailure};
use crate::nodes::{MetricOccClearance, MIN_COMPONENT_CELLS};
use crate::pcd::{self, MetricBounds};
use crate::surfaces::MetricOccupied;
use crate::{
    edges, query, route_check, surfaces, GraphConfig, LtTopoGroundConfig, LtTopoMetricRegion,
    LtTopoPose, PlannerArtifact, SurfaceCell, SurfaceConfig, SurfaceMap,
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
/// cells (`MIN_COMPONENT_CELLS = 4`) before Voronoi node placement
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
    let mut state_flag = vec![0u8; n]; // 0 = unseen, 1 = seen, 2 = keep
    let mut stack = Vec::with_capacity(256);
    let mut small_comp = [0usize; MIN_COMPONENT_CELLS];
    let mut kept_count = 0usize;
    for seed in 0..n {
        if state_flag[seed] != 0 {
            continue;
        }
        state_flag[seed] = 1;
        stack.clear();
        stack.push(seed);
        small_comp[0] = seed;
        let mut comp_len = 1usize;
        let mut promoted = false;
        while let Some(u) = stack.pop() {
            for &v_u32 in adjacency.targets(u) {
                let v = v_u32 as usize;
                if state_flag[v] == 0 {
                    stack.push(v);
                    if promoted {
                        state_flag[v] = 2;
                        comp_len += 1;
                    } else {
                        state_flag[v] = 1;
                        if comp_len < MIN_COMPONENT_CELLS {
                            small_comp[comp_len] = v;
                        }
                        comp_len += 1;
                        if comp_len == MIN_COMPONENT_CELLS {
                            promoted = true;
                            for &idx in &small_comp {
                                state_flag[idx] = 2;
                            }
                        }
                    }
                }
            }
        }
        if promoted {
            kept_count += comp_len;
        }
    }
    if kept_count == 0 || kept_count == n {
        return;
    }

    let mut old_to_new = vec![u32::MAX; n];
    let mut new_to_old = Vec::with_capacity(kept_count);
    let mut new_cells = Vec::with_capacity(kept_count);
    let mut new_z = surface_z.as_ref().map(|_| Vec::with_capacity(kept_count));
    for i in 0..n {
        if state_flag[i] == 2 {
            old_to_new[i] = new_cells.len() as u32;
            new_to_old.push(i as u32);
            new_cells.push(all_cells[i]);
            if let (Some(dst), Some(src)) = (new_z.as_mut(), surface_z.as_ref()) {
                dst.push(src[i]);
            }
        }
    }
    adjacency.compact_remap_in_place(&new_to_old, &old_to_new);
    retain_in_sorted(&mut surface.observed, &new_cells);
    retain_in_sorted(&mut surface.inferred, &new_cells);
    *all_cells = new_cells;
    *surface_z = new_z;
    *columns = Arc::new(ColumnGrid::from_sorted_indexed(all_cells));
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
    let step_cells = graph_config.effective_max_step();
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
    fn from_sorted_evidence(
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
        let mut state = Self {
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
            artifact: PlannerArtifact::default(),
            bounds,
            resolution,
            query_surface: OnceLock::new(),
            geometry_index: OnceLock::new(),
        };
        state.rebuild_prepared();
        state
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
        Self::from_sorted_evidence(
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
        start: LtTopoPose,
        goal: LtTopoPose,
        config: LtTopoGroundConfig,
        blocked_regions: &[LtTopoMetricRegion],
        cancel: impl FnMut() -> bool,
    ) -> Result<Vec<LtTopoPose>, GroundQueryFailure> {
        ground_query::query_ground(self, start, goal, config, blocked_regions, cancel)
    }

    pub fn query_ground_with_cost(
        &self,
        start: LtTopoPose,
        goal: LtTopoPose,
        config: LtTopoGroundConfig,
        blocked_regions: &[LtTopoMetricRegion],
        cost_scale: Option<&dyn Fn([f64; 3]) -> f32>,
        cancel: impl FnMut() -> bool,
    ) -> Result<Vec<LtTopoPose>, GroundQueryFailure> {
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

    pub(crate) fn column_range(&self, x: i32, y: i32) -> (usize, usize) {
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
        let scan_r = (self.surface_config.effective_closing_passes() as i32).max(1);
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

    fn rebuild_prepared(&mut self) {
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
        self.artifact = artifact;
        self.query_surface = OnceLock::from(built_query);
        self.geometry_index = OnceLock::from(built_index);
    }

    /// Remove confirmed-cleared obstacle voxels above `floor_z` and ensure live
    /// observed floor support at `floor_z`, returning `(cleared_count, rebuilt)`.
    pub(crate) fn clear_observed_columns_with_z(
        &mut self,
        columns: &[(i32, i32, i32, f32, i32, i32)],
    ) -> (usize, bool) {
        if columns.is_empty() || self.occupied.is_empty() {
            return (0, false);
        }

        let mut reqs: Vec<(i32, i32, i32, f32, i32, i32)> = columns
            .iter()
            .copied()
            .filter(|&(_, _, _, _, cmin, cmax)| cmin <= cmax)
            .collect();
        if reqs.is_empty() {
            return (0, false);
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
            // the highest voxel within `max_floor_gap` below `eff_clear_min_z`.
            let col_below = self.occupied[start..end].iter().take_while(|c| c.z < eff_clear_min_z);
            let base_floor_z: Option<i32> = if floor_z != i32::MIN {
                col_below
                    .filter(|c| (c.z - floor_z).abs() <= 1)
                    .min_by_key(|c| ((c.z - floor_z).abs(), c.z))
                    .map(|c| c.z)
            } else {
                let min_floor_z = eff_clear_min_z.saturating_sub(max_floor_gap);
                col_below.filter(|c| c.z >= min_floor_z).last().map(|c| c.z)
            };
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
            // grazing rays miss thin risers near the lower floor (O(1) via query columns).
            let cols = self.query_surface().columns_arc();
            let top_cell = SurfaceCell::new(x, y, stack_top_z);
            if cols.find_index(top_cell).is_some() {
                let step_lim = self.graph_config.max_step_cells.max(1);
                if stack_top_z.saturating_sub(stack_base_z) <= step_lim {
                    rm_indices.truncate(rm_mark);
                    continue;
                }
                let lo_z = stack_top_z.saturating_sub(step_lim);
                let hi_z = stack_top_z.saturating_sub(1);
                let part_of_stair = (-1..=1).any(|dx| {
                    (-1..=1).any(|dy| {
                        (dx != 0 || dy != 0)
                            && cols
                                .get(x + dx, y + dy)
                                .is_some_and(|lvls| lvls.iter().any(|&(z, _)| z >= lo_z && z <= hi_z))
                    })
                });
                if part_of_stair {
                    rm_indices.truncate(rm_mark);
                    continue;
                }
            }
            for &idx in &rm_indices[rm_mark..] {
                removed_cells.push(self.occupied[idx]);
            }
            if !has_surviving_floor {
                inserted_floors.push((SurfaceCell::new(x, y, floor_z), floor_z_m));
            }
        }

        if removed_cells.is_empty() {
            return (0, false);
        }
        let cleared_count = removed_cells.len();

        compact_without_indices(
            &mut self.occupied,
            [&mut self.occupied_z, &mut self.occupied_min_z, &mut self.occupied_max_z],
            &rm_indices,
        );
        if !inserted_floors.is_empty() {
            insert_sorted_floors(
                &mut self.occupied,
                [&mut self.occupied_z, &mut self.occupied_min_z, &mut self.occupied_max_z],
                &inserted_floors,
                res,
            );
        }

        if inserted_floors.is_empty() && !self.pure_removal_affects_prepared(&removed_cells) {
            let surface_cols = Arc::clone(self.query_surface().columns_arc());
            self.geometry_index = OnceLock::from(route_check::Index::from_grids(
                ColumnGrid::from_sorted_z(&self.occupied),
                surface_cols,
            ));
            return (cleared_count, false);
        }

        self.rebuild_prepared();
        (cleared_count, true)
    }
}

fn compact_vec_indices<T: Copy>(v: &mut Vec<T>, rm_indices: &[usize]) {
    let mut write = rm_indices[0];
    let mut rm_pos = 0usize;
    for read in write..v.len() {
        if rm_pos < rm_indices.len() && rm_indices[rm_pos] == read {
            rm_pos += 1;
            continue;
        }
        v[write] = v[read];
        write += 1;
    }
    v.truncate(write);
}

/// Remove strictly increasing `rm_indices` from `occupied` and aligned Z vectors in-place.
pub(crate) fn compact_without_indices(
    occupied: &mut Vec<SurfaceCell>,
    z_vecs: [&mut Vec<f32>; 3],
    rm_indices: &[usize],
) {
    if rm_indices.is_empty() {
        return;
    }
    let n = occupied.len();
    compact_vec_indices(occupied, rm_indices);
    for zv in z_vecs {
        if zv.len() == n {
            compact_vec_indices(zv, rm_indices);
        }
    }
}

/// Merge a small sorted list of newly observed floor cells into `occupied` and aligned Z vectors.
fn insert_sorted_floors(
    occupied: &mut Vec<SurfaceCell>,
    z_vecs: [&mut Vec<f32>; 3],
    floors: &[(SurfaceCell, f32)],
    res: f64,
) {
    let n = occupied.len();
    let cap = n + floors.len();
    let mut out = Vec::with_capacity(cap);
    let mut out_z: [Option<Vec<f32>>; 3] =
        std::array::from_fn(|k| (z_vecs[k].len() == n && !z_vecs[k].is_empty()).then(|| Vec::with_capacity(cap)));
    let (mut i, mut j) = (0usize, 0usize);
    while i < n || j < floors.len() {
        let take_old = j >= floors.len() || (i < n && occupied[i] <= floors[j].0);
        if take_old {
            let c = occupied[i];
            if j < floors.len() && floors[j].0 == c {
                j += 1;
            }
            out.push(c);
            for k in 0..3 {
                if let Some(v) = out_z[k].as_mut() {
                    v.push(z_vecs[k][i]);
                }
            }
            i += 1;
        } else {
            let (c, fz_m) = floors[j];
            let z = if fz_m.is_finite() { fz_m } else { ((c.z as f64 + 1.0) * res) as f32 };
            if out.last() != Some(&c) {
                out.push(c);
                for slot in &mut out_z {
                    if let Some(v) = slot.as_mut() {
                        v.push(z);
                    }
                }
            }
            j += 1;
        }
    }
    *occupied = out;
    for (dst, src) in z_vecs.into_iter().zip(out_z) {
        if let Some(v) = src {
            *dst = v;
        }
    }
}

/// Linear-time sorted, deduplicated merge of `observed` and `inferred`.
pub(crate) fn sorted_graph_cells(surface: &SurfaceMap) -> Vec<SurfaceCell> {
    merge_sorted_dedup(&surface.observed, &surface.inferred)
}

#[inline]
fn advance_lookup(
    cells: &[SurfaceCell],
    vals: &[f32],
    cursor: &mut usize,
    target: SurfaceCell,
) -> Option<f32> {
    if *cursor < cells.len() && cells[*cursor] < target {
        *cursor += cells[*cursor..].partition_point(|o| *o < target);
    }
    if *cursor < cells.len() && cells[*cursor] == target {
        let v = vals[*cursor];
        *cursor += 1;
        Some(v)
    } else {
        None
    }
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
    let (mut j, mut k, mut has_unresolved) = (0usize, 0usize, false);
    for (i, &c) in all_cells.iter().enumerate() {
        if let Some(v) = advance_lookup(occupied, occupied_z, &mut j, c)
            .or_else(|| inf_z.and_then(|iz| advance_lookup(inferred, iz, &mut k, c)))
        {
            sz[i] = v;
        } else {
            has_unresolved = true;
        }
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
    let workers = if all_cells.len() >= 24_576 {
        crate::fast_grid::compute_workers()
    } else {
        1
    };
    let dense = columns.dense_parts();
    for _ in 0..2 {
        let sz_ref = sz.as_slice();
        let orig_ref = orig_z.as_slice();
        let smooth_chunk = |start: usize, dst: &mut [f32]| {
            for (off, out_slot) in dst.iter_mut().enumerate() {
                let i = start + off;
                let c = all_cells[i];
                let z = sz_ref[i];
                let (mut sum, mut cnt) = (0.0_f32, 0u32);
                if let Some((min_x, min_y, width, height, slots, values)) = dense {
                    let lx = c.x - min_x;
                    let ly = c.y - min_y;
                    if lx > 0 && lx + 1 < width as i32 && ly > 0 && ly + 1 < height as i32 {
                        let base = (ly as usize) * width + (lx as usize);
                        for nb_slot in [base - 1, base + 1, base - width, base + width] {
                            let s = slots[nb_slot];
                            if s.len == 0 {
                                continue;
                            }
                            if s.inline_z != i16::MIN {
                                let nz = sz_ref[s.start as usize];
                                if (nz - z).abs() <= 0.06_f32 + 1e-5 {
                                    sum += nz;
                                    cnt += 1;
                                }
                            } else {
                                let mut best_d = f32::INFINITY;
                                let mut best_nz = 0.0_f32;
                                let st = s.start as usize;
                                for &(_, nb_idx) in &values[st..st + s.len as usize] {
                                    let nz = sz_ref[nb_idx as usize];
                                    let d = (nz - z).abs();
                                    if d <= 0.06_f32 + 1e-5 && d < best_d {
                                        best_d = d;
                                        best_nz = nz;
                                    }
                                }
                                if best_d.is_finite() {
                                    sum += best_nz;
                                    cnt += 1;
                                }
                            }
                        }
                        *out_slot = if cnt > 0 {
                            (0.5 * z + 0.5 * (sum / cnt as f32))
                                .clamp(orig_ref[i] - 0.04, orig_ref[i] + 0.04)
                        } else {
                            z
                        };
                        continue;
                    }
                }
                for (nx, ny) in [(c.x - 1, c.y), (c.x + 1, c.y), (c.x, c.y - 1), (c.x, c.y + 1)] {
                    if let Some((_, nz)) = columns
                        .get(nx, ny)
                        .unwrap_or(&[])
                        .iter()
                        .map(|&(_, nb_idx)| {
                            let nz = sz_ref[nb_idx as usize];
                            ((nz - z).abs(), nz)
                        })
                        .filter(|&(d, _)| d <= 0.06_f32 + 1e-5)
                        .min_by(|a, b| a.0.total_cmp(&b.0))
                    {
                        sum += nz;
                        cnt += 1;
                    }
                }
                *out_slot = if cnt > 0 {
                    (0.5 * z + 0.5 * (sum / cnt as f32))
                        .clamp(orig_ref[i] - 0.04, orig_ref[i] + 0.04)
                } else {
                    z
                };
            }
        };
        if workers <= 1 {
            smooth_chunk(0, &mut next_z);
        } else {
            let len = next_z.len();
            let chunk = len.div_ceil(workers);
            let parts: Vec<Vec<f32>> =
                crate::fast_grid::parallel_map_workers(workers, |tid, _| {
                    let start = tid * chunk;
                    let end = (start + chunk).min(len);
                    if start >= end {
                        return Vec::new();
                    }
                    let mut local = vec![0.0_f32; end - start];
                    smooth_chunk(start, &mut local);
                    local
                });
            let mut off = 0usize;
            for part in parts {
                next_z[off..off + part.len()].copy_from_slice(&part);
                off += part.len();
            }
        }
        std::mem::swap(&mut sz, &mut next_z);
    }
    Some(sz)
}

pub(crate) fn merge_sorted_dedup(a: &[SurfaceCell], b: &[SurfaceCell]) -> Vec<SurfaceCell> {
    let mut out = Vec::with_capacity(a.len() + b.len());
    let (mut i, mut j) = (0usize, 0usize);
    while i < a.len() || j < b.len() {
        let next = if j >= b.len() || (i < a.len() && a[i] <= b[j]) {
            let v = a[i];
            if j < b.len() && b[j] == v {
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
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pcd::PcdError;
    use crate::SurfaceGraph;

    impl PlannerState {
        pub(crate) fn from_occupied_test(
            mut occupied: Vec<SurfaceCell>,
            surface_config: SurfaceConfig,
            graph_config: GraphConfig,
        ) -> Self {
            occupied.sort_unstable();
            occupied.dedup();
            Self::from_sorted_evidence(
                occupied, Vec::new(), Vec::new(), Vec::new(), 0.0, 0.0, 0.0,
                surface_config, graph_config, None, None, &[], 0.0,
            )
        }

        pub(crate) fn from_pcd_bytes_test(
            bytes: &[u8],
            resolution: f64,
            surface_config: SurfaceConfig,
            graph_config: GraphConfig,
        ) -> Result<Self, PcdError> {
            Self::from_pcd_bytes_with_metric_test(bytes, resolution, surface_config, graph_config, 0.0, 0.0)
        }

        pub(crate) fn from_pcd_bytes_with_metric_test(
            bytes: &[u8],
            resolution: f64,
            surface_config: SurfaceConfig,
            graph_config: GraphConfig,
            metric_step_limit_m: f32,
            metric_clearance_m: f32,
        ) -> Result<Self, PcdError> {
            let voxel_map = pcd::load_pcd_voxels_from_bytes(bytes, resolution)?;
            Ok(Self::from_voxel_map_with_metric_and_traj(
                voxel_map, resolution, surface_config, graph_config,
                metric_step_limit_m, metric_clearance_m, 0.0, &[], 0.0,
            ))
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
            let built_query = query::Surface::from_test_graph(&surface, &graph, graph_config);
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
                bounds: None,
                resolution: None,
                query_surface: OnceLock::from(built_query),
                geometry_index: OnceLock::new(),
            }
        }

        pub(crate) fn clear_observed_columns_test(
            &mut self,
            columns: &[(i32, i32, i32, i32, i32)],
        ) -> (usize, bool) {
            let with_z: Vec<(i32, i32, i32, f32, i32, i32)> = columns
                .iter()
                .map(|&(x, y, fz, cmin, cmax)| (x, y, fz, f32::NAN, cmin, cmax))
                .collect();
            self.clear_observed_columns_with_z(&with_z)
        }
    }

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
        let mut state = PlannerState::from_occupied_test(
            occupied,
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
        let (cleared, rebuilt) = state.clear_observed_columns_test(&[(5, 3, 0, 1, 2)]);
        assert_eq!(cleared, 2);
        assert!(!rebuilt, "inert clear must skip global rebuild");

        // Removing a full wall column (z=1..=8) uncovers floor & clears wall -> rebuilds.
        let (cleared2, rebuilt2) = state.clear_observed_columns_test(&[(5, 4, 0, 1, 8)]);
        assert_eq!(cleared2, 8);
        assert!(rebuilt2, "full column clear must trigger rebuild");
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
                min: crate::LtTopoPoint { x: 0.0, y: 0.0, z: 0.0 },
                max: crate::LtTopoPoint { x: 5.6, y: 1.3, z: 2.0 },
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
        // Clear the pillar at (8, 5): triggers full rebuild.
        let (cleared, rebuilt) = state.clear_observed_columns_test(&[(8, 5, 9, 10, 18)]);
        assert!(cleared >= 5);
        assert!(rebuilt);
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
        let mut state = PlannerState::from_occupied_test(
            occupied,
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
        let (cleared, rebuilt) = state.clear_observed_columns_test(&[(4, 4, 0, 1, 5)]);
        assert_eq!(cleared, 2, "movable box must clear despite 40 cm clutter and adjacent wall");
        assert!(rebuilt);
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
                min: crate::LtTopoPoint { x: 0.0, y: 0.0, z: -0.1 },
                max: crate::LtTopoPoint { x: 1.1, y: 0.7, z: 0.9 },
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
        let (cleared, rebuilt) = state.clear_observed_columns_with_z(&cols);
        assert_eq!(cleared, 29, "4*6 + 5 voxels must clear across 0.10 m local_map band");
        assert!(
            rebuilt,
            "metric-passable 0.76 m lintel must trigger rebuild after door clears"
        );
    }
}
