//! Prepared multi-level query surface, lazy CSR/ALT caches, and 8x8 flat-tile summary.

use std::sync::{Arc, OnceLock};

use crate::adjacency::{self, AdjacencySpec, CsrAdjacency};
use crate::fast_grid::{fast_map_with_capacity, ColumnGrid};
use crate::{edges, nodes, GraphConfig, PlannerState, SurfaceCell, SurfaceGraph};

use super::alt::AltLandmarks;
use super::{squared_distance, CsrNodeLinks, EDGE_MASK, REVERSE_BIT};

/// World-aligned 8x8 tile summary for O(1) uniform flat-floor verification in `chord_metrics`.
#[derive(Clone, Copy, Default)]
struct FlatTileEntry {
    count: u8,
    z: [i32; 2],
    min_wall: [f32; 2],
}

pub(crate) struct FlatSurfaceTiles {
    tile_x0: i32,
    tile_y0: i32,
    tile_w: usize,
    tile_h: usize,
    entries: Vec<FlatTileEntry>,
}

impl FlatSurfaceTiles {
    fn build(columns: &ColumnGrid<(i32, u32)>, wall: &[f32]) -> Option<Self> {
        let ColumnGrid::Dense {
            min_x,
            min_y,
            width,
            height,
            ..
        } = columns
        else {
            return None;
        };
        if *width < 8 || *height < 8 {
            return None;
        }
        let min_x = *min_x;
        let min_y = *min_y;
        let max_x = min_x + *width as i32 - 1;
        let max_y = min_y + *height as i32 - 1;
        let tile_x0 = min_x.div_euclid(8);
        let tile_y0 = min_y.div_euclid(8);
        let tile_x1 = max_x.div_euclid(8);
        let tile_y1 = max_y.div_euclid(8);
        let tile_w = (tile_x1 - tile_x0 + 1) as usize;
        let tile_h = (tile_y1 - tile_y0 + 1) as usize;
        let mut entries = vec![FlatTileEntry::default(); tile_w * tile_h];

        for ty in tile_y0..=tile_y1 {
            let wy0 = ty << 3;
            if wy0 < min_y || wy0 + 7 > max_y {
                continue;
            }
            for tx in tile_x0..=tile_x1 {
                let wx0 = tx << 3;
                if wx0 < min_x || wx0 + 7 > max_x {
                    continue;
                }
                let Some(seed_levels) = columns.get(wx0, wy0) else {
                    continue;
                };
                if seed_levels.is_empty() {
                    continue;
                }
                let mut entry = FlatTileEntry::default();
                for &(cand_z, _) in seed_levels.iter().take(2) {
                    let mut ok = true;
                    let mut min_w = f32::INFINITY;
                    'tile: for dy in 0..8 {
                        for dx in 0..8 {
                            let Some(lvls) = columns.get(wx0 + dx, wy0 + dy) else {
                                ok = false;
                                break 'tile;
                            };
                            let mut found_idx = None;
                            for &(z, idx) in lvls {
                                if z == cand_z {
                                    found_idx = Some(idx as usize);
                                } else if (z - cand_z).abs() <= 8 {
                                    // Nearby secondary floor/ramp level: leave exact per-cell check.
                                    ok = false;
                                    break 'tile;
                                }
                            }
                            let Some(idx) = found_idx else {
                                ok = false;
                                break 'tile;
                            };
                            let w = wall[idx];
                            if w < min_w {
                                min_w = w;
                            }
                        }
                    }
                    if ok && (entry.count as usize) < 2 {
                        let slot = entry.count as usize;
                        entry.z[slot] = cand_z;
                        entry.min_wall[slot] = min_w;
                        entry.count += 1;
                    }
                }
                entries[((ty - tile_y0) as usize) * tile_w + ((tx - tile_x0) as usize)] = entry;
            }
        }
        Some(Self {
            tile_x0,
            tile_y0,
            tile_w,
            tile_h,
            entries,
        })
    }

    #[inline]
    pub(crate) fn uniform_level_at(
        &self,
        tx: i32,
        ty: i32,
        pz: f64,
        res: f64,
        dev_tol: f64,
    ) -> Option<(i32, f32)> {
        let itx = tx - self.tile_x0;
        let ity = ty - self.tile_y0;
        if itx < 0 || ity < 0 || (itx as usize) >= self.tile_w || (ity as usize) >= self.tile_h {
            return None;
        }
        let e = self.entries[(ity as usize) * self.tile_w + (itx as usize)];
        for i in 0..(e.count as usize) {
            let z = e.z[i];
            let top = (z as f64 + 1.0) * res;
            if (top - pz).abs() <= dev_tol + 1e-6 {
                return Some((z, e.min_wall[i]));
            }
        }
        None
    }
}

pub(crate) struct Surface {
    pub(super) cells: Vec<SurfaceCell>,
    pub(super) columns: Arc<ColumnGrid<(i32, u32)>>,
    pub(super) adj_spec: AdjacencySpec,
    pub(super) adjacency: OnceLock<CsrAdjacency>,
    pub(super) alt: OnceLock<AltLandmarks>,
    pub(super) sparse_alt: OnceLock<AltLandmarks>,
    pub(super) flat_tiles: OnceLock<Option<FlatSurfaceTiles>>,
    pub(super) wall: Vec<f32>,
    pub(super) config: GraphConfig,
    pub(super) detour_offsets: Vec<(SurfaceCell, f32)>,
    pub(super) node_cells: Vec<u32>,
    pub(super) cell_to_node: Vec<u32>,
    pub(super) node_links: CsrNodeLinks,
    pub(super) component_id: Vec<u32>,
    pub(super) edge_aabbs: Vec<[i32; 6]>,
    pub(super) graph_max_step_cells: i32,
    pub(super) graph_max_slope_ratio: f64,
    pub(super) trusted_graph: bool,
    pub(super) metric_costs: bool,
    pub(super) full_surface_graph: bool,
}

impl Surface {
    pub(crate) fn from_built(
        cache: edges::BuiltGraphCache,
        graph: &SurfaceGraph,
        config: GraphConfig,
        trusted_source: bool,
    ) -> Self {
        let edges::BuiltGraphCache {
            cells,
            columns,
            adjacency: built_adjacency,
            wall,
        } = cache;
        let adj_spec = AdjacencySpec::new(config);
        let adjacency = OnceLock::new();
        if let Some(csr) = built_adjacency {
            let _ = adjacency.set(csr);
        }

        let num_nodes = graph.nodes.len();
        let mut node_indices = fast_map_with_capacity::<u32, u32>(num_nodes);
        for (i, node) in graph.nodes.iter().enumerate() {
            node_indices.insert(node.id, i as u32);
        }
        let mut cell_to_node = vec![u32::MAX; cells.len()];
        let node_cells: Vec<u32> = graph
            .nodes
            .iter()
            .enumerate()
            .map(|(node_idx, node)| {
                if let Some(ci) = columns.find_index(node.cell) {
                    cell_to_node[ci] = node_idx as u32;
                    ci as u32
                } else {
                    u32::MAX
                }
            })
            .collect();

        let mut degrees = vec![0u32; num_nodes];
        let mut resolved_edges = Vec::with_capacity(graph.edges.len());
        let mut edge_aabbs = Vec::with_capacity(graph.edges.len());
        let mut metric_costs = true;
        let mut all_unit_edges = true;
        let mut corridors_match_endpoints = true;
        let mut graph_max_step_cells = 0i32;
        let mut graph_max_slope_ratio = 0.0f64;

        for (i, edge) in graph.edges.iter().enumerate() {
            let (Some(&a_u32), Some(&b_u32)) =
                (node_indices.get(&edge.a), node_indices.get(&edge.b))
            else {
                edge_aabbs.push([i32::MAX, i32::MIN, i32::MAX, i32::MIN, i32::MAX, i32::MIN]);
                corridors_match_endpoints = false;
                continue;
            };
            let a = a_u32 as usize;
            let b = b_u32 as usize;
            let a_cell = graph.nodes[a].cell;
            let b_cell = graph.nodes[b].cell;
            let corridor = graph.edge_corridor(edge);
            if corridor.len() != 2 {
                all_unit_edges = false;
            }
            if corridor.len() < 2 || corridor[0] != a_cell || corridor[corridor.len() - 1] != b_cell
            {
                corridors_match_endpoints = false;
            }
            if metric_costs {
                let d = (squared_distance(a_cell, b_cell) as f32).sqrt();
                if !edge.cost.is_finite() || edge.cost < d {
                    metric_costs = false;
                }
            }
            let mut min_x = a_cell.x.min(b_cell.x);
            let mut max_x = a_cell.x.max(b_cell.x);
            let mut min_y = a_cell.y.min(b_cell.y);
            let mut max_y = a_cell.y.max(b_cell.y);
            let mut min_z = a_cell.z.min(b_cell.z);
            let mut max_z = a_cell.z.max(b_cell.z);
            for &c in corridor {
                min_x = min_x.min(c.x);
                max_x = max_x.max(c.x);
                min_y = min_y.min(c.y);
                max_y = max_y.max(c.y);
                min_z = min_z.min(c.z);
                max_z = max_z.max(c.z);
            }
            edge_aabbs.push([min_x, max_x, min_y, max_y, min_z, max_z]);

            for pair in corridor.windows(2) {
                let dz = (pair[1].z - pair[0].z).abs();
                if dz > 0 {
                    graph_max_step_cells = graph_max_step_cells.max(dz);
                    let run = ((pair[1].x - pair[0].x) as f64).hypot((pair[1].y - pair[0].y) as f64);
                    let ratio = if run > 0.0 {
                        dz as f64 / run
                    } else {
                        f64::INFINITY
                    };
                    if ratio > graph_max_slope_ratio {
                        graph_max_slope_ratio = ratio;
                    }
                }
            }

            degrees[a] += 1;
            degrees[b] += 1;
            resolved_edges.push((a_u32, b_u32, i as u32));
        }

        let mut offsets = Vec::with_capacity(num_nodes + 1);
        let mut total_links = 0u32;
        offsets.push(0u32);
        for &d in &degrees {
            total_links += d;
            offsets.push(total_links);
        }
        let mut cursor = offsets[..num_nodes].to_vec();
        let mut entries = vec![(0u32, 0u32); total_links as usize];
        for (a, b, edge_idx) in resolved_edges {
            debug_assert!(edge_idx <= EDGE_MASK);
            let pos_a = cursor[a as usize] as usize;
            entries[pos_a] = (b, edge_idx);
            cursor[a as usize] += 1;
            let pos_b = cursor[b as usize] as usize;
            entries[pos_b] = (a, edge_idx | REVERSE_BIT);
            cursor[b as usize] += 1;
        }
        let node_links = CsrNodeLinks { offsets, entries };

        let mut component_id = vec![u32::MAX; num_nodes];
        let mut comp_stack = Vec::new();
        let mut next_comp = 0u32;
        for seed in 0..num_nodes {
            if component_id[seed] != u32::MAX {
                continue;
            }
            component_id[seed] = next_comp;
            comp_stack.push(seed as u32);
            while let Some(u) = comp_stack.pop() {
                for &(v, _) in node_links.neighbors(u as usize) {
                    if component_id[v as usize] == u32::MAX {
                        component_id[v as usize] = next_comp;
                        comp_stack.push(v);
                    }
                }
            }
            next_comp += 1;
        }

        let full_surface_graph = metric_costs
            && all_unit_edges
            && !cells.is_empty()
            && num_nodes == cells.len()
            && adjacency.get().is_some_and(|adj| {
                cell_to_node.iter().enumerate().all(|(ci, &ni)| {
                    ni != u32::MAX
                        && node_links.neighbors(ni as usize).len() >= adj.neighbors(ci).len()
                })
            });

        // For wall_clearance > 0 and vertical hops >= 3 cells, `hop_clears_wall`
        // rounding can be direction-sensitive; fall back to full corridor checks there.
        let trusted_graph = trusted_source
            && corridors_match_endpoints
            && (config.wall_clearance_cells <= 0 || graph_max_step_cells <= 2);

        let mut surface = Self {
            cells,
            columns,
            adj_spec,
            adjacency,
            alt: OnceLock::new(),
            sparse_alt: OnceLock::new(),
            flat_tiles: OnceLock::new(),
            wall,
            config,
            detour_offsets: Vec::new(),
            node_cells,
            cell_to_node,
            node_links,
            component_id,
            edge_aabbs,
            graph_max_step_cells,
            graph_max_slope_ratio,
            trusted_graph,
            metric_costs,
            full_surface_graph,
        };
        surface.detour_offsets = surface.build_detour_offsets();
        surface
    }

    pub(crate) fn new(state: &PlannerState) -> Self {
        let cells = crate::state::sorted_graph_cells(&state.artifact.surface);
        let columns = Arc::new(ColumnGrid::from_sorted_indexed(&cells));
        if let Some(base) = &state.wall_patch_base {
            let patched_wall = if base.dirty.is_empty() {
                let has_overlay = !base.overlay.is_empty();
                let mut wall = Vec::with_capacity(cells.len());
                let mut all_found = true;
                for &cell in &cells {
                    if let Some(pi) = base.columns.find_index(cell) {
                        wall.push(base.wall[pi]);
                    } else if has_overlay {
                        if let Some(&w) = base.overlay.get(&cell) {
                            wall.push(w);
                        } else {
                            all_found = false;
                            break;
                        }
                    } else {
                        all_found = false;
                        break;
                    }
                }
                all_found.then_some(wall)
            } else {
                nodes::patch_wall_distances(
                    &cells,
                    &columns,
                    &base.columns,
                    &base.wall,
                    &base.overlay,
                    &base.dirty,
                    state.graph_config,
                    &state.occupied,
                    state.surface_config.clearance_cells,
                )
            };
            if let Some(wall) = patched_wall {
                return Self::from_built(
                    edges::BuiltGraphCache {
                        cells,
                        columns,
                        adjacency: None,
                        wall,
                    },
                    &state.artifact.graph,
                    state.graph_config,
                    !state.surface_source,
                );
            }
        }
        let adjacency =
            adjacency::build_adjacency_with_columns(&cells, &columns, state.graph_config);
        let occupied_grid =
            (!state.occupied.is_empty()).then(|| ColumnGrid::from_sorted_z(&state.occupied));
        let wall = nodes::wall_distances_grid_with_occupied(
            &cells,
            &adjacency,
            &columns,
            state.graph_config.max_link_cells.max(1),
            occupied_grid
                .as_ref()
                .map(|grid| (grid, state.surface_config.clearance_cells)),
        );
        Self::from_built(
            edges::BuiltGraphCache {
                cells,
                columns,
                adjacency: Some(adjacency),
                wall,
            },
            &state.artifact.graph,
            state.graph_config,
            !state.surface_source,
        )
    }

    pub(crate) fn into_wall_base(self) -> (Arc<ColumnGrid<(i32, u32)>>, Vec<f32>) {
        (self.columns, self.wall)
    }

    #[inline]
    pub(crate) fn adjacency(&self) -> &CsrAdjacency {
        self.adjacency
            .get_or_init(|| adjacency::build_adjacency_with_spec(&self.cells, &self.columns, &self.adj_spec))
    }

    #[inline]
    pub(super) fn alt_landmarks(&self) -> &AltLandmarks {
        self.alt.get_or_init(|| AltLandmarks::build_dense(self))
    }

    #[inline]
    pub(super) fn sparse_alt_landmarks(&self, graph: &SurfaceGraph) -> &AltLandmarks {
        self.sparse_alt
            .get_or_init(|| AltLandmarks::build_sparse(self, graph))
    }

    #[inline]
    pub(crate) fn flat_tiles(&self) -> Option<&FlatSurfaceTiles> {
        self.flat_tiles
            .get_or_init(|| FlatSurfaceTiles::build(&self.columns, &self.wall))
            .as_ref()
    }

    #[cfg(test)]
    pub(crate) fn has_materialized_adjacency(&self) -> bool {
        self.adjacency.get().is_some()
    }

    #[inline]
    pub(super) fn has_adjacent(&self, a: usize, b: usize) -> bool {
        if let Some(csr) = self.adjacency.get() {
            csr.has_edge(a, b as u32)
        } else {
            self.adj_spec
                .are_adjacent(self.cells[a], self.cells[b], &self.columns)
        }
    }

    #[inline]
    pub(crate) fn columns_arc(&self) -> &Arc<ColumnGrid<(i32, u32)>> {
        &self.columns
    }

    #[inline]
    pub(super) fn allowed(&self, index: usize) -> bool {
        self.wall[index] + 1e-6 >= self.config.wall_clearance_cells.max(0) as f32
    }

    #[inline]
    pub(crate) fn wall_at(&self, index: usize) -> f32 {
        self.wall[index]
    }

    #[inline]
    pub(crate) fn wall_dist(&self, cell: SurfaceCell) -> Option<f32> {
        self.columns.find_index(cell).map(|idx| self.wall[idx])
    }

    #[inline]
    pub(crate) fn graph_config(&self) -> GraphConfig {
        self.config
    }

    #[inline]
    pub(crate) fn trusted_graph(&self) -> bool {
        self.trusted_graph
    }

    #[inline]
    pub(crate) fn graph_max_step_cells(&self) -> i32 {
        self.graph_max_step_cells
    }

    #[inline]
    pub(crate) fn graph_max_slope_ratio(&self) -> f64 {
        self.graph_max_slope_ratio
    }

    #[inline]
    pub(super) fn cost(&self, from: usize, to: usize, base: f32) -> f32 {
        base + edges::edge_penalty(
            self.cells[from],
            self.cells[to],
            self.wall[from].min(self.wall[to]),
            self.config,
        )
    }

    pub(super) fn connector_within_limits(&self, from: SurfaceCell, to: SurfaceCell) -> bool {
        let rise = (i64::from(to.z) - i64::from(from.z)).unsigned_abs() as f32;
        let run = ((i64::from(to.x) - i64::from(from.x)) as f32)
            .hypot((i64::from(to.y) - i64::from(from.y)) as f32);
        (self.config.max_step_cells <= 0 || rise <= self.config.max_step_cells as f32)
            && (run == 0.0
                || self.config.max_slope <= 0.0
                || rise <= self.config.max_slope * run + 1e-6)
    }

    fn build_detour_offsets(&self) -> Vec<(SurfaceCell, f32)> {
        let horizontal = self.config.horizontal_hop_cells.max(1);
        let mut vertical = self.config.max_link_cells.max(1);
        if self.config.max_step_cells > 0 {
            vertical = vertical.min(self.config.max_step_cells);
        }
        let mut offsets = Vec::new();
        for dz in -vertical..=vertical {
            // The slope determines the minimum run. Body clearance can require
            // a longer or angled connection, so keep the per-rise hop square.
            let required_run = if self.config.max_slope > 0.0 {
                (dz.unsigned_abs() as f32 / self.config.max_slope).ceil() as i32
            } else {
                horizontal
            };
            let reach = horizontal
                .max(horizontal.saturating_mul(dz.abs()))
                .max(required_run);
            for dx in -reach..=reach {
                for dy in -reach..=reach {
                    let run = (dx as f32).hypot(dy as f32);
                    if run == 0.0 {
                        continue;
                    }
                    let offset = SurfaceCell::new(dx, dy, dz);
                    if self.connector_within_limits(SurfaceCell::new(0, 0, 0), offset) {
                        offsets.push((offset, run.hypot(dz as f32)));
                    }
                }
            }
        }
        offsets
    }

    pub(super) fn detour_links(&self, index: usize, links: &mut Vec<(u32, f32)>) {
        links.clear();
        let from = self.cells[index];
        links.extend(self.detour_offsets.iter().filter_map(|&(offset, cost)| {
            let cell = SurfaceCell::new(from.x + offset.x, from.y + offset.y, from.z + offset.z);
            self.columns
                .find_index(cell)
                .map(|next| (next as u32, cost))
        }));
    }
}
