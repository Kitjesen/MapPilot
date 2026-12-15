use std::collections::{BTreeSet, HashMap};
use std::sync::Arc;

use crate::{Edge, GraphConfig, Node, RegionBounds, SurfaceCell, SurfaceGraph, SurfaceMap};

use crate::adjacency::AdjacencySpec;
use crate::edges::{
    build_graph, build_graph_with_cache_occupied, build_graph_with_cache_occupied_metric,
    LocalWallSeed,
};
use crate::fast_grid::{
    fast_map_with_capacity, fast_set_with_capacity, ColumnGrid, FastHashMap, FastHashSet,
};
use crate::state::WallPatchBase;

pub type StableNodeId = u32;
pub type StableEdgeId = u64;

const BUCKET_SHIFT: i32 = 3;

#[inline]
fn bucket_coord(c: i32) -> i32 {
    c >> BUCKET_SHIFT
}

#[inline]
fn pack_bucket(bx: i32, by: i32) -> u64 {
    (u64::from(bx as u32) << 32) | u64::from(by as u32)
}

#[derive(Clone, Debug, PartialEq)]
pub struct StableNode {
    pub id: StableNodeId,
    pub cell: SurfaceCell,
}

#[derive(Clone, Debug, PartialEq)]
pub struct StableEdge {
    pub id: StableEdgeId,
    pub from: StableNodeId,
    pub to: StableNodeId,
    pub cost: f32,
    pub corridor: Vec<SurfaceCell>,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct GraphPatchDelta {
    pub removed_nodes: Vec<StableNodeId>,
    pub upserted_nodes: Vec<StableNodeId>,
    pub removed_edges: Vec<StableEdgeId>,
    pub upserted_edges: Vec<StableEdgeId>,
    pub global_rebuild: bool,
}

/// Exact slot mutations applied to `SurfaceGraph::nodes` / `edges` during an
/// incremental patch so `query::Surface` can mirror them in O(changed_edges).
#[derive(Clone, Copy, Debug)]
pub(crate) enum NodeSlotOp {
    Remove {
        slot: usize,
        removed_id: StableNodeId,
        moved_id: Option<StableNodeId>,
    },
    Upsert {
        slot: usize,
        id: StableNodeId,
        cell: SurfaceCell,
    },
}

#[derive(Clone, Copy, Debug)]
pub(crate) enum EdgeSlotOp {
    Remove {
        slot: usize,
        old_a: StableNodeId,
        old_b: StableNodeId,
        moved_from: Option<(usize, StableNodeId, StableNodeId)>,
    },
    Upsert {
        slot: usize,
        old_endpoints: Option<(StableNodeId, StableNodeId)>,
    },
}

#[derive(Clone, Debug, Default)]
pub(crate) struct SurfaceGraphSlotOps {
    pub full_replace: bool,
    pub node_ops: Vec<NodeSlotOp>,
    pub removed_edge_slots: Vec<usize>,
    pub upserted_edge_slots: Vec<usize>,
    pub edge_ops: Vec<EdgeSlotOp>,
}

/// Read-only or mutable source of previous wall distances for `update_local_surface`.
pub(crate) enum WallSeedSource<'a> {
    PatchBase(&'a mut WallPatchBase),
    LiveSurface {
        columns: &'a ColumnGrid<(i32, u32)>,
        wall: &'a [f32],
        has_any_wall: bool,
    },
}

/// Local wall distances produced inside `update_local_surface`, reused directly
/// to patch `query::Surface` in-place without re-running Dijkstra or copying `wall`.
#[derive(Clone, Debug)]
pub(crate) struct LocalWallUpdate {
    pub local_cells: Vec<SurfaceCell>,
    pub local_wall: Vec<f32>,
    pub own_resolved_in_window: bool,
}

#[derive(Clone, Debug, Default)]
pub struct IncrementalGraph {
    pub cells: BTreeSet<SurfaceCell>,
    nodes_vec: Vec<Node>,
    node_slots: FastHashMap<StableNodeId, usize>,
    next_node_id: StableNodeId,
    edges_vec: Vec<Edge>,
    edge_aabb: Vec<(i32, i32, i32, i32)>,
    edge_slots: FastHashMap<StableEdgeId, usize>,
    corridor_pool: Vec<SurfaceCell>,
    live_corridor_cells: usize,
    pub(crate) node_by_cell: FastHashMap<SurfaceCell, StableNodeId>,
    node_buckets: FastHashMap<u64, Vec<StableNodeId>>,
    edge_buckets: FastHashMap<u64, Vec<StableEdgeId>>,
    sg_node_slots: FastHashMap<StableNodeId, usize>,
    sg_edge_slots: FastHashMap<StableEdgeId, usize>,
    sg_live_corridor_cells: usize,
    sg_synced: bool,
    track_cells: bool,
    cached_adj_spec: Option<(GraphConfig, Arc<AdjacencySpec>)>,
}

impl PartialEq for IncrementalGraph {
    fn eq(&self, other: &Self) -> bool {
        if self.cells != other.cells
            || self.nodes_vec.len() != other.nodes_vec.len()
            || self.edges_vec.len() != other.edges_vec.len()
            || self.node_by_cell != other.node_by_cell
        {
            return false;
        }
        for node in &self.nodes_vec {
            if other.node_cell(node.id) != Some(node.cell) {
                return false;
            }
        }
        for edge in &self.edges_vec {
            let id = edge_id(edge.a, edge.b);
            let Some((oe, oc)) = other.edge_raw(id) else {
                return false;
            };
            let s = edge.corridor_offset as usize;
            let sc = &self.corridor_pool[s..s + edge.corridor_len as usize];
            if oe.a != edge.a || oe.b != edge.b || oe.cost != edge.cost || oc != sc {
                return false;
            }
        }
        true
    }
}

impl IncrementalGraph {
    pub fn from_cells(cells: &[SurfaceCell], config: GraphConfig) -> Self {
        Self::from_graph(cells, &build_graph(cells, config))
    }

    pub fn from_graph(cells: &[SurfaceCell], graph: &SurfaceGraph) -> Self {
        Self::from_graph_inner(Some(cells), graph, None)
    }

    /// Build a `PlannerState`-owned incremental graph without duplicating the
    /// full-map surface into a `BTreeSet` (the owning `PlannerState` maintains
    /// sorted `SurfaceMap` vectors directly).
    pub(crate) fn from_graph_for_state(
        graph: &SurfaceGraph,
        precomputed_aabbs: Option<&[[i32; 6]]>,
    ) -> Self {
        Self::from_graph_inner(None, graph, precomputed_aabbs)
    }

    fn from_graph_inner(
        cells_opt: Option<&[SurfaceCell]>,
        graph: &SurfaceGraph,
        precomputed_aabbs: Option<&[[i32; 6]]>,
    ) -> Self {
        let track_cells = cells_opt.is_some();
        let cells: BTreeSet<SurfaceCell> = cells_opt
            .map(|c| c.iter().copied().collect())
            .unwrap_or_default();
        let nodes_vec = graph.nodes.clone();
        let edges_vec = graph.edges.clone();
        let mut corridor_pool = Vec::with_capacity(graph.corridor_pool.len().saturating_add(4096));
        corridor_pool.extend_from_slice(&graph.corridor_pool);

        let mut node_by_cell = fast_map_with_capacity::<SurfaceCell, StableNodeId>(nodes_vec.len());
        let mut node_slots = fast_map_with_capacity::<StableNodeId, usize>(nodes_vec.len());
        let mut node_buckets = fast_map_with_capacity::<u64, Vec<StableNodeId>>(
            (nodes_vec.len() / 8).max(16),
        );
        let mut max_node_id = 0u32;
        let mut identity_nodes = true;
        for (slot, node) in nodes_vec.iter().enumerate() {
            if node.id as usize != slot {
                identity_nodes = false;
            }
            if node.id >= max_node_id {
                max_node_id = node.id.saturating_add(1);
            }
            node_by_cell.insert(node.cell, node.id);
            node_slots.insert(node.id, slot);
            node_buckets
                .entry(pack_bucket(bucket_coord(node.cell.x), bucket_coord(node.cell.y)))
                .or_insert_with(|| Vec::with_capacity(8))
                .push(node.id);
        }
        let next_node_id = if nodes_vec.is_empty() { 0 } else { max_node_id };

        let use_precomputed = precomputed_aabbs.filter(|a| a.len() == edges_vec.len());
        let mut edge_slots = fast_map_with_capacity::<StableEdgeId, usize>(edges_vec.len());
        let mut edge_buckets = fast_map_with_capacity::<u64, Vec<StableEdgeId>>(
            (edges_vec.len() / 8).max(16),
        );
        let mut edge_aabb = Vec::with_capacity(edges_vec.len());
        let mut live_corridor_cells = 0usize;
        for (slot, edge) in edges_vec.iter().enumerate() {
            let id = edge_id(edge.a, edge.b);
            let len = edge.corridor_len as usize;
            live_corridor_cells += len;
            let aabb = if let Some(aabbs) = use_precomputed {
                let b = aabbs[slot];
                (b[0], b[1], b[2], b[3])
            } else {
                let start = edge.corridor_offset as usize;
                let corridor = &corridor_pool[start..start + len];
                let cell_a = if identity_nodes {
                    nodes_vec.get(edge.a as usize).map(|n| n.cell)
                } else {
                    node_slots.get(&edge.a).map(|&s| nodes_vec[s].cell)
                };
                let cell_b = if identity_nodes {
                    nodes_vec.get(edge.b as usize).map(|n| n.cell)
                } else {
                    node_slots.get(&edge.b).map(|&s| nodes_vec[s].cell)
                };
                compute_edge_cell_bounds(cell_a, cell_b, corridor)
            };
            edge_aabb.push(aabb);
            if aabb.0 <= aabb.1 {
                for bx in bucket_coord(aabb.0)..=bucket_coord(aabb.1) {
                    for by in bucket_coord(aabb.2)..=bucket_coord(aabb.3) {
                        edge_buckets
                            .entry(pack_bucket(bx, by))
                            .or_insert_with(|| Vec::with_capacity(16))
                            .push(id);
                    }
                }
            }
            edge_slots.insert(id, slot);
        }
        let sg_node_slots = node_slots.clone();
        let sg_edge_slots = edge_slots.clone();
        Self {
            cells,
            nodes_vec,
            node_slots,
            next_node_id,
            edges_vec,
            edge_aabb,
            edge_slots,
            corridor_pool,
            live_corridor_cells,
            node_by_cell,
            node_buckets,
            edge_buckets,
            sg_node_slots,
            sg_edge_slots,
            sg_live_corridor_cells: live_corridor_cells,
            sg_synced: true,
            track_cells,
            cached_adj_spec: None,
        }
    }

    pub fn node_count(&self) -> usize {
        self.nodes_vec.len()
    }

    pub fn edge_count(&self) -> usize {
        self.edges_vec.len()
    }

    pub fn nodes_empty(&self) -> bool {
        self.nodes_vec.is_empty()
    }

    pub fn edges_empty(&self) -> bool {
        self.edges_vec.is_empty()
    }

    pub fn node(&self, id: StableNodeId) -> Option<StableNode> {
        self.node_cell(id).map(|cell| StableNode { id, cell })
    }

    pub fn edge(&self, id: StableEdgeId) -> Option<StableEdge> {
        let (e, corridor) = self.edge_raw(id)?;
        Some(StableEdge {
            id,
            from: e.a,
            to: e.b,
            cost: e.cost,
            corridor: corridor.to_vec(),
        })
    }

    pub fn nodes_iter(&self) -> impl Iterator<Item = StableNode> + '_ {
        self.nodes_vec.iter().map(|n| StableNode {
            id: n.id,
            cell: n.cell,
        })
    }

    pub fn edges_iter(&self) -> impl Iterator<Item = StableEdge> + '_ {
        self.edges_vec.iter().map(|e| {
            let s = e.corridor_offset as usize;
            StableEdge {
                id: edge_id(e.a, e.b),
                from: e.a,
                to: e.b,
                cost: e.cost,
                corridor: self.corridor_pool[s..s + e.corridor_len as usize].to_vec(),
            }
        })
    }

    pub fn edge_ids(&self) -> impl Iterator<Item = StableEdgeId> + '_ {
        self.edges_vec.iter().map(|e| edge_id(e.a, e.b))
    }

    #[inline]
    pub(crate) fn node_cell(&self, id: StableNodeId) -> Option<SurfaceCell> {
        self.node_slots.get(&id).map(|&s| self.nodes_vec[s].cell)
    }

    #[inline]
    pub(crate) fn has_node(&self, id: StableNodeId) -> bool {
        self.node_slots.contains_key(&id)
    }

    #[inline]
    pub(crate) fn nodes_slice(&self) -> &[Node] {
        &self.nodes_vec
    }

    #[inline]
    pub(crate) fn edges_slice(&self) -> &[Edge] {
        &self.edges_vec
    }

    #[inline]
    pub(crate) fn edge_corridor_slice(&self, edge: &Edge) -> &[SurfaceCell] {
        let s = edge.corridor_offset as usize;
        &self.corridor_pool[s..s + edge.corridor_len as usize]
    }

    #[inline]
    pub(crate) fn edge_raw(&self, id: StableEdgeId) -> Option<(&Edge, &[SurfaceCell])> {
        let &slot = self.edge_slots.get(&id)?;
        let edge = &self.edges_vec[slot];
        Some((edge, self.edge_corridor_slice(edge)))
    }

    #[inline]
    pub(crate) fn alloc_node_id(&mut self) -> StableNodeId {
        let id = self.next_node_id;
        self.next_node_id = self.next_node_id.saturating_add(1);
        id
    }

    pub(crate) fn adjacency_spec_for(&mut self, config: GraphConfig) -> Arc<AdjacencySpec> {
        if let Some((cached_cfg, spec)) = &self.cached_adj_spec {
            if *cached_cfg == config {
                return Arc::clone(spec);
            }
        }
        let spec = Arc::new(AdjacencySpec::new(config));
        self.cached_adj_spec = Some((config, Arc::clone(&spec)));
        spec
    }

    pub(crate) fn insert_node_indexed(&mut self, id: StableNodeId, cell: SurfaceCell) {
        if id >= self.next_node_id {
            self.next_node_id = id.saturating_add(1);
        }
        self.node_by_cell.insert(cell, id);
        if let Some(&slot) = self.node_slots.get(&id) {
            self.nodes_vec[slot].cell = cell;
        } else {
            let slot = self.nodes_vec.len();
            self.nodes_vec.push(Node { id, cell });
            self.node_slots.insert(id, slot);
        }
        self.node_buckets
            .entry(pack_bucket(bucket_coord(cell.x), bucket_coord(cell.y)))
            .or_default()
            .push(id);
    }

    pub(crate) fn move_node_indexed(
        &mut self,
        id: StableNodeId,
        old_cell: SurfaceCell,
        new_cell: SurfaceCell,
    ) {
        self.node_by_cell.remove(&old_cell);
        self.node_by_cell.insert(new_cell, id);
        if let Some(&slot) = self.node_slots.get(&id) {
            self.nodes_vec[slot].cell = new_cell;
        }
        let old_b = pack_bucket(bucket_coord(old_cell.x), bucket_coord(old_cell.y));
        let new_b = pack_bucket(bucket_coord(new_cell.x), bucket_coord(new_cell.y));
        if old_b != new_b {
            if let Some(vec) = self.node_buckets.get_mut(&old_b) {
                if let Some(pos) = vec.iter().position(|&x| x == id) {
                    vec.swap_remove(pos);
                }
            }
            self.node_buckets.entry(new_b).or_default().push(id);
        }
    }

    pub(crate) fn remove_node_indexed(&mut self, id: StableNodeId, old_cell: SurfaceCell) {
        self.node_by_cell.remove(&old_cell);
        if let Some(slot) = self.node_slots.remove(&id) {
            self.nodes_vec.swap_remove(slot);
            if slot < self.nodes_vec.len() {
                let moved_id = self.nodes_vec[slot].id;
                self.node_slots.insert(moved_id, slot);
            }
        }
        let old_b = pack_bucket(bucket_coord(old_cell.x), bucket_coord(old_cell.y));
        if let Some(vec) = self.node_buckets.get_mut(&old_b) {
            if let Some(pos) = vec.iter().position(|&x| x == id) {
                vec.swap_remove(pos);
            }
        }
    }

    pub(crate) fn insert_edge_slice_indexed(
        &mut self,
        id: StableEdgeId,
        from: StableNodeId,
        to: StableNodeId,
        cost: f32,
        corridor: &[SurfaceCell],
    ) -> bool {
        let existing_slot = self.edge_slots.get(&id).copied();
        let aabb = compute_edge_cell_bounds(self.node_cell(from), self.node_cell(to), corridor);
        let new_tiles = aabb_to_tiles(aabb);
        if let Some(slot) = existing_slot {
            let old_tiles = aabb_to_tiles(self.edge_aabb[slot]);
            if old_tiles != new_tiles {
                self.remove_edge_from_tile_range(id, old_tiles);
                self.add_edge_to_tile_range(id, new_tiles);
            }
        } else {
            self.add_edge_to_tile_range(id, new_tiles);
        }

        let offset = self.corridor_pool.len() as u32;
        self.corridor_pool.extend_from_slice(corridor);
        let new_len = corridor.len();
        let new_edge = Edge {
            a: from,
            b: to,
            cost,
            corridor_offset: offset,
            corridor_len: new_len as u32,
        };
        if let Some(slot) = existing_slot {
            self.live_corridor_cells = self
                .live_corridor_cells
                .saturating_sub(self.edges_vec[slot].corridor_len as usize)
                + new_len;
            self.edges_vec[slot] = new_edge;
            self.edge_aabb[slot] = aabb;
        } else {
            let slot = self.edges_vec.len();
            self.live_corridor_cells += new_len;
            self.edges_vec.push(new_edge);
            self.edge_aabb.push(aabb);
            self.edge_slots.insert(id, slot);
        }
        self.maybe_compact_corridor_pool();
        existing_slot.is_some()
    }

    pub(crate) fn remove_edge_indexed(&mut self, id: StableEdgeId) -> bool {
        let Some(slot) = self.edge_slots.remove(&id) else {
            return false;
        };
        let removed = self.edges_vec.swap_remove(slot);
        let removed_aabb = self.edge_aabb.swap_remove(slot);
        self.live_corridor_cells = self
            .live_corridor_cells
            .saturating_sub(removed.corridor_len as usize);
        if slot < self.edges_vec.len() {
            let moved = &self.edges_vec[slot];
            let moved_id = edge_id(moved.a, moved.b);
            self.edge_slots.insert(moved_id, slot);
        }
        self.remove_edge_from_tile_range(id, aabb_to_tiles(removed_aabb));
        true
    }

    fn maybe_compact_corridor_pool(&mut self) {
        let live = self.live_corridor_cells;
        if self.corridor_pool.len() > live.saturating_mul(2).saturating_add(65_536) {
            let mut new_pool = Vec::with_capacity(live.saturating_add(4096));
            for edge in &mut self.edges_vec {
                let start = edge.corridor_offset as usize;
                let end = start + edge.corridor_len as usize;
                let new_offset = new_pool.len() as u32;
                new_pool.extend_from_slice(&self.corridor_pool[start..end]);
                edge.corridor_offset = new_offset;
            }
            self.corridor_pool = new_pool;
        }
    }

    fn add_edge_to_tile_range(&mut self, id: StableEdgeId, tiles: (i32, i32, i32, i32)) {
        for bx in tiles.0..=tiles.1 {
            for by in tiles.2..=tiles.3 {
                self.edge_buckets
                    .entry(pack_bucket(bx, by))
                    .or_default()
                    .push(id);
            }
        }
    }

    fn remove_edge_from_tile_range(&mut self, id: StableEdgeId, tiles: (i32, i32, i32, i32)) {
        for bx in tiles.0..=tiles.1 {
            for by in tiles.2..=tiles.3 {
                if let Some(vec) = self.edge_buckets.get_mut(&pack_bucket(bx, by)) {
                    if let Some(pos) = vec.iter().position(|&x| x == id) {
                        vec.swap_remove(pos);
                    }
                }
            }
        }
    }

    pub(crate) fn node_ids_in_bounds(&self, bounds: RegionBounds) -> Vec<StableNodeId> {
        let min_bx = bucket_coord(bounds.min_x);
        let max_bx = bucket_coord(bounds.max_x);
        let min_by = bucket_coord(bounds.min_y);
        let max_by = bucket_coord(bounds.max_y);
        let mut out = Vec::new();
        for bx in min_bx..=max_bx {
            for by in min_by..=max_by {
                if let Some(ids) = self.node_buckets.get(&pack_bucket(bx, by)) {
                    for &id in ids {
                        if let Some(cell) = self.node_cell(id) {
                            if bounds.contains(cell) {
                                out.push(id);
                            }
                        }
                    }
                }
            }
        }
        out
    }

    /// Single-pass collection of edges whose endpoints or corridor intersect `window`,
    /// rejecting out-of-window bucket neighbors in 4 integer AABB checks before
    /// inspecting node coordinates or corridor cells.
    pub(crate) fn collect_stale_edges_in_window(
        &self,
        window: RegionBounds,
    ) -> FastHashSet<StableEdgeId> {
        let min_bx = bucket_coord(window.min_x);
        let max_bx = bucket_coord(window.max_x);
        let min_by = bucket_coord(window.min_y);
        let max_by = bucket_coord(window.max_y);
        let mut seen: FastHashSet<StableEdgeId> = fast_set_with_capacity(256);
        let mut stale: FastHashSet<StableEdgeId> = fast_set_with_capacity(128);
        for bx in min_bx..=max_bx {
            for by in min_by..=max_by {
                let Some(ids) = self.edge_buckets.get(&pack_bucket(bx, by)) else {
                    continue;
                };
                for &id in ids {
                    if !seen.insert(id) {
                        continue;
                    }
                    let Some(&slot) = self.edge_slots.get(&id) else {
                        continue;
                    };
                    let (ex0, ex1, ey0, ey1) = self.edge_aabb[slot];
                    if ex1 < window.min_x
                        || ex0 > window.max_x
                        || ey1 < window.min_y
                        || ey0 > window.max_y
                    {
                        continue;
                    }
                    let edge = &self.edges_vec[slot];
                    let from_cell = self.node_cell(edge.a);
                    let to_cell = self.node_cell(edge.b);
                    if from_cell.is_none_or(|c| window.contains(c))
                        || to_cell.is_none_or(|c| window.contains(c))
                        || self
                            .edge_corridor_slice(edge)
                            .iter()
                            .any(|cell| window.contains(*cell))
                    {
                        stale.insert(id);
                    }
                }
            }
        }
        stale
    }

    pub(crate) fn count_affected(&self, bounds: RegionBounds) -> (usize, usize) {
        let affected_node_ids = self.node_ids_in_bounds(bounds);
        let affected_nodes = affected_node_ids.len();
        let node_set: Option<FastHashSet<StableNodeId>> =
            (affected_nodes > 8).then(|| affected_node_ids.iter().copied().collect());
        let min_bx = bucket_coord(bounds.min_x);
        let max_bx = bucket_coord(bounds.max_x);
        let min_by = bucket_coord(bounds.min_y);
        let max_by = bucket_coord(bounds.max_y);
        let mut seen: FastHashSet<StableEdgeId> = fast_set_with_capacity(64);
        let mut affected_edges = 0usize;
        for bx in min_bx..=max_bx {
            for by in min_by..=max_by {
                let Some(ids) = self.edge_buckets.get(&pack_bucket(bx, by)) else {
                    continue;
                };
                for &id in ids {
                    if !seen.insert(id) {
                        continue;
                    }
                    let Some(&slot) = self.edge_slots.get(&id) else {
                        continue;
                    };
                    let (ex0, ex1, ey0, ey1) = self.edge_aabb[slot];
                    if ex1 < bounds.min_x
                        || ex0 > bounds.max_x
                        || ey1 < bounds.min_y
                        || ey0 > bounds.max_y
                    {
                        continue;
                    }
                    let edge = &self.edges_vec[slot];
                    let endpoint_hit = if let Some(ref set) = node_set {
                        set.contains(&edge.a) || set.contains(&edge.b)
                    } else {
                        !affected_node_ids.is_empty()
                            && (affected_node_ids.contains(&edge.a)
                                || affected_node_ids.contains(&edge.b))
                    };
                    if endpoint_hit
                        || self
                            .edge_corridor_slice(edge)
                            .iter()
                            .any(|cell| bounds.contains(*cell))
                    {
                        affected_edges += 1;
                    }
                }
            }
        }
        (affected_nodes, affected_edges)
    }

    pub(crate) fn apply_patch_to_surface_graph(
        &mut self,
        graph: &mut SurfaceGraph,
        delta: &GraphPatchDelta,
    ) -> SurfaceGraphSlotOps {
        let mut ops = SurfaceGraphSlotOps::default();
        if delta.global_rebuild || !self.sg_synced {
            *graph = self.to_surface_graph();
            self.rebuild_surface_graph_slots(graph);
            ops.full_replace = true;
            return ops;
        }
        ops.node_ops
            .reserve(delta.removed_nodes.len() + delta.upserted_nodes.len());
        for &id in &delta.removed_nodes {
            if let Some(slot) = self.sg_node_slots.remove(&id) {
                graph.nodes.swap_remove(slot);
                let moved_id = if slot < graph.nodes.len() {
                    let moved = graph.nodes[slot].id;
                    self.sg_node_slots.insert(moved, slot);
                    Some(moved)
                } else {
                    None
                };
                ops.node_ops.push(NodeSlotOp::Remove {
                    slot,
                    removed_id: id,
                    moved_id,
                });
            }
        }
        for &id in &delta.upserted_nodes {
            let Some(cell) = self.node_cell(id) else {
                continue;
            };
            if let Some(&slot) = self.sg_node_slots.get(&id) {
                graph.nodes[slot].cell = cell;
                ops.node_ops.push(NodeSlotOp::Upsert { slot, id, cell });
            } else {
                let slot = graph.nodes.len();
                graph.nodes.push(Node { id, cell });
                self.sg_node_slots.insert(id, slot);
                ops.node_ops.push(NodeSlotOp::Upsert { slot, id, cell });
            }
        }
        ops.removed_edge_slots.reserve(delta.removed_edges.len());
        ops.edge_ops
            .reserve(delta.removed_edges.len() + delta.upserted_edges.len());
        for &id in &delta.removed_edges {
            if let Some(slot) = self.sg_edge_slots.remove(&id) {
                let last_slot = graph.edges.len() - 1;
                let removed = graph.edges.swap_remove(slot);
                ops.removed_edge_slots.push(slot);
                self.sg_live_corridor_cells = self
                    .sg_live_corridor_cells
                    .saturating_sub(removed.corridor_len as usize);
                let moved_from = if slot < graph.edges.len() {
                    let moved = &graph.edges[slot];
                    let moved_id = edge_id(moved.a, moved.b);
                    self.sg_edge_slots.insert(moved_id, slot);
                    Some((last_slot, moved.a, moved.b))
                } else {
                    None
                };
                ops.edge_ops.push(EdgeSlotOp::Remove {
                    slot,
                    old_a: removed.a,
                    old_b: removed.b,
                    moved_from,
                });
            }
        }
        ops.upserted_edge_slots.reserve(delta.upserted_edges.len());
        for &id in &delta.upserted_edges {
            let Some((edge, corridor)) = self.edge_raw(id) else {
                continue;
            };
            let offset = graph.corridor_pool.len() as u32;
            graph.corridor_pool.extend_from_slice(corridor);
            let new_len = corridor.len();
            let new_edge = Edge {
                a: edge.a,
                b: edge.b,
                cost: edge.cost,
                corridor_offset: offset,
                corridor_len: new_len as u32,
            };
            if let Some(&slot) = self.sg_edge_slots.get(&id) {
                let old_e = graph.edges[slot];
                self.sg_live_corridor_cells = self
                    .sg_live_corridor_cells
                    .saturating_sub(old_e.corridor_len as usize)
                    + new_len;
                graph.edges[slot] = new_edge;
                ops.upserted_edge_slots.push(slot);
                ops.edge_ops.push(EdgeSlotOp::Upsert {
                    slot,
                    old_endpoints: Some((old_e.a, old_e.b)),
                });
            } else {
                let slot = graph.edges.len();
                self.sg_live_corridor_cells += new_len;
                graph.edges.push(new_edge);
                self.sg_edge_slots.insert(id, slot);
                ops.upserted_edge_slots.push(slot);
                ops.edge_ops.push(EdgeSlotOp::Upsert {
                    slot,
                    old_endpoints: None,
                });
            }
        }
        // Compact dead corridor slices only when pool overhead exceeds 2x live data + 64K cells.
        let live_cells = self.sg_live_corridor_cells;
        if graph.corridor_pool.len() > live_cells.saturating_mul(2).saturating_add(65_536) {
            let mut new_pool = Vec::with_capacity(live_cells);
            for edge in &mut graph.edges {
                let start = edge.corridor_offset as usize;
                let end = start + edge.corridor_len as usize;
                let new_offset = new_pool.len() as u32;
                new_pool.extend_from_slice(&graph.corridor_pool[start..end]);
                edge.corridor_offset = new_offset;
            }
            graph.corridor_pool = new_pool;
        }
        ops
    }

    fn rebuild_surface_graph_slots(&mut self, graph: &SurfaceGraph) {
        self.sg_node_slots.clear();
        self.sg_node_slots.reserve(graph.nodes.len());
        for (slot, node) in graph.nodes.iter().enumerate() {
            self.sg_node_slots.insert(node.id, slot);
        }
        self.sg_edge_slots.clear();
        self.sg_edge_slots.reserve(graph.edges.len());
        let mut live_cells = 0usize;
        for (slot, edge) in graph.edges.iter().enumerate() {
            self.sg_edge_slots.insert(edge_id(edge.a, edge.b), slot);
            live_cells += edge.corridor_len as usize;
        }
        self.sg_live_corridor_cells = live_cells;
        self.sg_synced = true;
    }

    fn rebuild_spatial_indices(&mut self) {
        self.node_buckets.clear();
        for node in &self.nodes_vec {
            self.node_buckets
                .entry(pack_bucket(
                    bucket_coord(node.cell.x),
                    bucket_coord(node.cell.y),
                ))
                .or_default()
                .push(node.id);
        }
        self.edge_buckets.clear();
        self.edge_aabb.clear();
        self.edge_aabb.reserve(self.edges_vec.len());
        for edge in &self.edges_vec {
            let id = edge_id(edge.a, edge.b);
            let s = edge.corridor_offset as usize;
            let corridor = &self.corridor_pool[s..s + edge.corridor_len as usize];
            let aabb = compute_edge_cell_bounds(
                self.node_cell(edge.a),
                self.node_cell(edge.b),
                corridor,
            );
            self.edge_aabb.push(aabb);
            let tiles = aabb_to_tiles(aabb);
            for bx in tiles.0..=tiles.1 {
                for by in tiles.2..=tiles.3 {
                    self.edge_buckets
                        .entry(pack_bucket(bx, by))
                        .or_default()
                        .push(id);
                }
            }
        }
        self.sg_synced = false;
    }

    pub fn to_surface_graph(&self) -> SurfaceGraph {
        let mut nodes = self.nodes_vec.clone();
        nodes.sort_unstable_by_key(|n| n.id);
        let mut edge_order: Vec<(StableEdgeId, usize)> = self
            .edges_vec
            .iter()
            .enumerate()
            .map(|(idx, e)| (edge_id(e.a, e.b), idx))
            .collect();
        edge_order.sort_unstable_by_key(|&(id, _)| id);

        let mut edges = Vec::with_capacity(edge_order.len());
        let mut corridor_pool = Vec::with_capacity(self.live_corridor_cells);
        for (_, idx) in edge_order {
            let e = &self.edges_vec[idx];
            let corridor = self.edge_corridor_slice(e);
            let offset = corridor_pool.len() as u32;
            corridor_pool.extend_from_slice(corridor);
            edges.push(Edge {
                a: e.a,
                b: e.b,
                cost: e.cost,
                corridor_offset: offset,
                corridor_len: corridor.len() as u32,
            });
        }
        SurfaceGraph {
            nodes,
            edges,
            corridor_pool,
        }
    }

    pub fn update(
        &mut self,
        cells: &[SurfaceCell],
        region: RegionBounds,
        config: GraphConfig,
    ) -> GraphRepairReport {
        self.update_with_occupied(cells, region, config, None)
    }

    pub(crate) fn update_with_occupied(
        &mut self,
        cells: &[SurfaceCell],
        region: RegionBounds,
        config: GraphConfig,
        occupied_clearance: Option<(&ColumnGrid<i32>, i32)>,
    ) -> GraphRepairReport {
        let next_cells: BTreeSet<_> = cells.iter().copied().collect();
        let changed_cells = self.cells.symmetric_difference(&next_cells).count();
        let window = region.expand(
            config.max_link_cells.max(1) + config.node_spacing_cells.max(1),
            config.max_link_cells.max(1),
        );
        let relocation = crate::node_relocation::relocate_nodes(self, &next_cells, window, config);
        let repair =
            crate::edge_repair::repair_edges(self, cells, window, config, occupied_clearance);
        self.cells = next_cells;
        self.sg_synced = false;
        if repair.global_fallback {
            let rebuilt =
                build_graph_with_cache_occupied(cells.to_vec(), config, &[], occupied_clearance).0;
            let (removed_nodes, added_nodes, reused_edges, rebuilt_edges) =
                self.replace_from_graph(rebuilt);
            return GraphRepairReport {
                changed_cells,
                window,
                relocated_nodes: relocation.relocated,
                added_nodes,
                removed_nodes,
                invalidated_edges: repair.invalidated,
                rebuilt_edges,
                reused_edges,
                local_repair: false,
                global_fallback: true,
            };
        }
        GraphRepairReport {
            changed_cells,
            window,
            relocated_nodes: relocation.relocated,
            added_nodes: relocation.added + repair.added_nodes,
            removed_nodes: relocation.removed,
            invalidated_edges: repair.invalidated,
            rebuilt_edges: repair.rebuilt,
            reused_edges: repair.reused,
            local_repair: repair.local,
            global_fallback: false,
        }
    }

    /// Bounded local update driven by `state::update_region`, where only surface
    /// cells inside `region` changed. Avoids full-map `BTreeSet` rebuilds.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn update_local_surface(
        &mut self,
        surface: &SurfaceMap,
        region: RegionBounds,
        config: GraphConfig,
        occupied_sorted: &[SurfaceCell],
        occupied_z: &[f32],
        metric_step_limit_m: f32,
        resolution: f64,
        clearance_cells: i32,
        wall_source: Option<WallSeedSource<'_>>,
    ) -> (GraphRepairReport, GraphPatchDelta, Option<LocalWallUpdate>) {
        let window = region.expand(
            config.max_link_cells.max(1) + config.node_spacing_cells.max(1),
            config.max_link_cells.max(1),
        );
        let (graph_window, wall_window) = crate::edge_repair::repair_windows(window, config);
        let step_cells = config.max_link_cells.max(1);
        let wall_pad = (config.wall_clearance_cells.max(0) + config.wall_buffer_cells.max(0))
            .max(2)
            .saturating_add(2);
        let wall_z_pad = wall_pad.saturating_mul(step_cells);
        let adj_spec = self.adjacency_spec_for(config);
        let shell_pad = adj_spec.max_rise_reach();
        let shell_z_pad = shell_pad.saturating_mul(step_cells);
        let own_dirty_expanded = region.expand(wall_pad, wall_z_pad);
        let has_z_outside_window = |cells: &[SurfaceCell]| -> bool {
            let start = cells.partition_point(|c| c.x < own_dirty_expanded.min_x);
            for c in &cells[start..] {
                if c.x > own_dirty_expanded.max_x {
                    break;
                }
                if c.y >= own_dirty_expanded.min_y
                    && c.y <= own_dirty_expanded.max_y
                    && c.z >= own_dirty_expanded.min_z
                    && c.z <= own_dirty_expanded.max_z
                    && (c.z < graph_window.min_z || c.z > graph_window.max_z)
                {
                    return true;
                }
            }
            false
        };
        let own_resolved_in_window = own_dirty_expanded.min_x > graph_window.min_x
            && own_dirty_expanded.max_x < graph_window.max_x
            && own_dirty_expanded.min_y > graph_window.min_y
            && own_dirty_expanded.max_y < graph_window.max_y
            && ((own_dirty_expanded.min_z >= graph_window.min_z
                && own_dirty_expanded.max_z <= graph_window.max_z)
                || (!has_z_outside_window(&surface.observed)
                    && !has_z_outside_window(&surface.inferred)));

        let dirty_phys = region.expand(4, 4_i32.saturating_mul(step_cells));
        let wall_seed_owned = wall_source.as_ref().and_then(|src| {
            if !own_resolved_in_window {
                return None;
            }
            let prev_dirty: &[RegionBounds] = match src {
                WallSeedSource::PatchBase(base) => &base.dirty,
                WallSeedSource::LiveSurface { .. } => &[],
            };
            let mut dirty_expanded: Vec<RegionBounds> = Vec::with_capacity(prev_dirty.len() + 1);
            dirty_expanded.push(own_dirty_expanded);
            for &d in prev_dirty {
                dirty_expanded.push(d.expand(wall_pad, wall_z_pad));
            }
            let border_clean = dirty_expanded.iter().all(|d| {
                d.min_x > graph_window.min_x
                    && d.max_x < graph_window.max_x
                    && d.min_y > graph_window.min_y
                    && d.max_y < graph_window.max_y
                    && d.min_z >= graph_window.min_z
                    && d.max_z <= graph_window.max_z
            });
            if !border_clean {
                return None;
            }
            let shell_bounds: Vec<RegionBounds> = dirty_expanded
                .iter()
                .map(|d| d.expand(shell_pad, shell_z_pad))
                .collect();
            Some((dirty_phys, dirty_expanded, shell_bounds))
        });
        let seeded = wall_seed_owned.is_some();
        let phys_halo = dirty_phys.expand(4, 4_i32.saturating_mul(step_cells));
        let source_has_any_wall = match &wall_source {
            Some(WallSeedSource::PatchBase(b)) => b.has_any_wall,
            Some(WallSeedSource::LiveSurface { has_any_wall, .. }) => *has_any_wall,
            None => false,
        };
        // When seeded on a map with existing walls, physical-wall tests only run
        // inside `dirty_phys` and inspect at most 4 cells out (`phys_halo`). If
        // `phys_halo` already fits inside `graph_window`, `local_cells` itself is
        // the complete wall context (no separate `ctx_columns` or outer band).
        let reuse_local_as_ctx = seeded
            && source_has_any_wall
            && phys_halo.min_x >= graph_window.min_x
            && phys_halo.max_x <= graph_window.max_x
            && phys_halo.min_y >= graph_window.min_y
            && phys_halo.max_y <= graph_window.max_y
            && phys_halo.min_z >= graph_window.min_z
            && phys_halo.max_z <= graph_window.max_z;

        let (wall_context_cells, local_cells): (Option<Vec<SurfaceCell>>, Vec<SurfaceCell>) =
            if reuse_local_as_ctx {
                (
                    None,
                    crate::state::collect_sorted_region(surface, graph_window),
                )
            } else {
                let ctx_bounds = if seeded {
                    graph_window.expand(4, 0)
                } else {
                    wall_window
                };
                let ctx = crate::state::collect_sorted_region(surface, ctx_bounds);
                let local: Vec<SurfaceCell> = ctx
                    .iter()
                    .copied()
                    .filter(|c| graph_window.contains(*c))
                    .collect();
                (Some(ctx), local)
            };
        let window_cells: Vec<SurfaceCell> = local_cells
            .iter()
            .copied()
            .filter(|c| window.contains(*c))
            .collect();
        let mut changed_cells = 0usize;
        if self.track_cells {
            let region_cells: Vec<SurfaceCell> = window_cells
                .iter()
                .copied()
                .filter(|c| region.contains(*c))
                .collect();
            let lo = SurfaceCell::new(region.min_x, region.min_y, i32::MIN);
            let hi = SurfaceCell::new(region.max_x, region.max_y, i32::MAX);
            let old_in_region: Vec<SurfaceCell> = self
                .cells
                .range(lo..=hi)
                .copied()
                .filter(|c| region.contains(*c))
                .collect();
            let (mut oi, mut ni) = (0usize, 0usize);
            while oi < old_in_region.len() && ni < region_cells.len() {
                match old_in_region[oi].cmp(&region_cells[ni]) {
                    std::cmp::Ordering::Equal => {
                        oi += 1;
                        ni += 1;
                    }
                    std::cmp::Ordering::Less => {
                        self.cells.remove(&old_in_region[oi]);
                        changed_cells += 1;
                        oi += 1;
                    }
                    std::cmp::Ordering::Greater => {
                        self.cells.insert(region_cells[ni]);
                        changed_cells += 1;
                        ni += 1;
                    }
                }
            }
            while oi < old_in_region.len() {
                self.cells.remove(&old_in_region[oi]);
                changed_cells += 1;
                oi += 1;
            }
            while ni < region_cells.len() {
                self.cells.insert(region_cells[ni]);
                changed_cells += 1;
                ni += 1;
            }
        }

        let occ_win = if reuse_local_as_ctx {
            dirty_phys.expand(1, 0)
        } else if seeded {
            graph_window.expand(1, 0)
        } else {
            wall_window.expand(1, 0)
        };
        let local_occ_grid = (!occupied_sorted.is_empty()).then(|| {
            let local_occ = crate::state::collect_xy_range(
                occupied_sorted,
                occ_win.min_x,
                occ_win.max_x,
                occ_win.min_y,
                occ_win.max_y,
            );
            ColumnGrid::from_sorted_z(&local_occ)
        });
        let occ_arg = local_occ_grid
            .as_ref()
            .map(|grid| (grid, clearance_cells));

        let mut delta = GraphPatchDelta::default();
        let relocation = crate::node_relocation::relocate_nodes_local(
            self,
            &window_cells,
            window,
            config,
            Some(&mut delta),
        );
        let has_metric = !occupied_z.is_empty() && metric_step_limit_m > 0.0;
        let local_surface_z = has_metric.then(|| {
            crate::state::compute_surface_z_for_slice(
                &local_cells,
                occupied_sorted,
                occupied_z,
                resolution,
            )
        }).flatten();
        let wall_context_z = if has_metric {
            wall_context_cells.as_deref().and_then(|ctx| {
                crate::state::compute_surface_z_for_slice(ctx, occupied_sorted, occupied_z, resolution)
            })
        } else {
            None
        };
        let empty_overlay = fast_map_with_capacity::<SurfaceCell, f32>(0);
        let (repair, local_wall) = {
            let wall_seed_ref =
                wall_source
                    .as_ref()
                    .zip(wall_seed_owned.as_ref())
                    .map(|(src, (dirty_phys, dirty_expanded, shell_bounds))| match src {
                        WallSeedSource::PatchBase(base) => LocalWallSeed {
                            prev_columns: base.columns.as_ref(),
                            prev_wall: base.wall.as_slice(),
                            prev_overlay: &base.overlay,
                            has_any_wall: base.has_any_wall,
                            dirty_phys: *dirty_phys,
                            dirty_expanded: dirty_expanded.clone(),
                            shell_bounds: shell_bounds.clone(),
                        },
                        WallSeedSource::LiveSurface {
                            columns,
                            wall,
                            has_any_wall,
                        } => LocalWallSeed {
                            prev_columns: columns,
                            prev_wall: wall,
                            prev_overlay: &empty_overlay,
                            has_any_wall: *has_any_wall,
                            dirty_phys: *dirty_phys,
                            dirty_expanded: dirty_expanded.clone(),
                            shell_bounds: shell_bounds.clone(),
                        },
                    });
            crate::edge_repair::repair_edges_local(
                self,
                &local_cells,
                wall_context_cells.as_deref(),
                window,
                graph_window,
                config,
                occ_arg,
                wall_seed_ref.as_ref(),
                Some(&mut delta),
                false,
                local_surface_z.as_deref(),
                wall_context_z.as_deref(),
                metric_step_limit_m,
                resolution,
            )
        };
        if repair.global_fallback {
            let all_cells = crate::state::sorted_graph_cells(surface);
            let all_sz = has_metric
                .then(|| {
                    crate::state::compute_surface_z_for_slice(
                        &all_cells,
                        occupied_sorted,
                        occupied_z,
                        resolution,
                    )
                })
                .flatten();
            let full_occ =
                (!occupied_sorted.is_empty()).then(|| ColumnGrid::from_sorted_z(occupied_sorted));
            let rebuilt = build_graph_with_cache_occupied_metric(
                all_cells,
                all_sz,
                metric_step_limit_m,
                resolution,
                config,
                &[],
                full_occ.as_ref().map(|grid| (grid, clearance_cells)),
            )
            .0;
            let (removed_nodes, added_nodes, reused_edges, rebuilt_edges) =
                self.replace_from_graph(rebuilt);
            delta.global_rebuild = true;
            return (
                GraphRepairReport {
                    changed_cells,
                    window,
                    relocated_nodes: relocation.relocated,
                    added_nodes,
                    removed_nodes,
                    invalidated_edges: repair.invalidated,
                    rebuilt_edges,
                    reused_edges,
                    local_repair: false,
                    global_fallback: true,
                },
                delta,
                None,
            );
        }
        // Patch `WallPatchBase` in-place with the exact `local_wall` we just computed
        // for `graph_window` so subsequent updates remain seeded even over overlapping areas.
        let mut live_wall_update = None;
        match wall_source {
            Some(WallSeedSource::PatchBase(base)) => {
                if local_wall.len() == local_cells.len() {
                    for (&cell, &w) in local_cells.iter().zip(local_wall.iter()) {
                        if w > 0.0 && w.is_finite() {
                            base.has_any_wall = true;
                        }
                        if let Some(pi) = base.columns.find_index(cell) {
                            base.wall[pi] = w;
                        } else {
                            base.overlay.insert(cell, w);
                        }
                    }
                    base.dirty.retain(|d| {
                        let de = d.expand(wall_pad, wall_z_pad);
                        !(de.min_x > graph_window.min_x
                            && de.max_x < graph_window.max_x
                            && de.min_y > graph_window.min_y
                            && de.max_y < graph_window.max_y
                            && de.min_z >= graph_window.min_z
                            && de.max_z <= graph_window.max_z)
                    });
                    if !own_resolved_in_window && !base.dirty.contains(&region) {
                        base.dirty.push(region);
                    }
                } else if !base.dirty.contains(&region) {
                    base.dirty.push(region);
                }
            }
            Some(WallSeedSource::LiveSurface { .. }) => {
                if local_wall.len() == local_cells.len() {
                    live_wall_update = Some(LocalWallUpdate {
                        local_cells,
                        local_wall,
                        own_resolved_in_window,
                    });
                }
            }
            None => {}
        }
        (
            GraphRepairReport {
                changed_cells,
                window,
                relocated_nodes: relocation.relocated,
                added_nodes: relocation.added + repair.added_nodes,
                removed_nodes: relocation.removed,
                invalidated_edges: repair.invalidated,
                rebuilt_edges: repair.rebuilt,
                reused_edges: repair.reused,
                local_repair: repair.local,
                global_fallback: false,
            },
            delta,
            live_wall_update,
        )
    }

    fn replace_from_graph(&mut self, graph: SurfaceGraph) -> (usize, usize, usize, usize) {
        let old_node_ids: FastHashSet<StableNodeId> =
            self.nodes_vec.iter().map(|n| n.id).collect();
        let old_edge_ids: FastHashSet<StableEdgeId> = self
            .edges_vec
            .iter()
            .map(|e| edge_id(e.a, e.b))
            .collect();
        let mut id_by_cell: HashMap<SurfaceCell, StableNodeId> = self
            .nodes_vec
            .iter()
            .map(|node| (node.cell, node.id))
            .collect();
        let mut next_id = self.next_node_id;
        let SurfaceGraph {
            nodes: rebuilt_nodes,
            edges: rebuilt_edge_list,
            corridor_pool,
        } = graph;
        let mut remap = fast_map_with_capacity::<u32, StableNodeId>(rebuilt_nodes.len());
        let mut nodes_vec = Vec::with_capacity(rebuilt_nodes.len());
        let mut node_slots = fast_map_with_capacity::<StableNodeId, usize>(rebuilt_nodes.len());
        let mut node_by_cell =
            fast_map_with_capacity::<SurfaceCell, StableNodeId>(rebuilt_nodes.len());
        let mut surviving_old = 0usize;
        for node in rebuilt_nodes {
            let id = *id_by_cell.entry(node.cell).or_insert_with(|| {
                let id = next_id;
                next_id = next_id.saturating_add(1);
                id
            });
            if old_node_ids.contains(&id) {
                surviving_old += 1;
            }
            remap.insert(node.id, id);
            let slot = nodes_vec.len();
            nodes_vec.push(Node {
                id,
                cell: node.cell,
            });
            node_slots.insert(id, slot);
            node_by_cell.insert(node.cell, id);
        }
        let mut edges_vec = Vec::with_capacity(rebuilt_edge_list.len());
        let mut edge_slots = fast_map_with_capacity::<StableEdgeId, usize>(rebuilt_edge_list.len());
        let mut reused_edges = 0;
        let mut rebuilt_edges = 0;
        let mut live_corridor_cells = 0usize;
        for edge in rebuilt_edge_list {
            let (Some(&from), Some(&to)) = (remap.get(&edge.a), remap.get(&edge.b)) else {
                continue;
            };
            let id = edge_id(from, to);
            if old_edge_ids.contains(&id) {
                reused_edges += 1;
            } else {
                rebuilt_edges += 1;
            }
            let slot = edges_vec.len();
            live_corridor_cells += edge.corridor_len as usize;
            edges_vec.push(Edge {
                a: from,
                b: to,
                cost: edge.cost,
                corridor_offset: edge.corridor_offset,
                corridor_len: edge.corridor_len,
            });
            edge_slots.insert(id, slot);
        }
        let removed_nodes = old_node_ids.len().saturating_sub(surviving_old);
        let added_nodes = nodes_vec.len().saturating_sub(surviving_old);
        self.nodes_vec = nodes_vec;
        self.node_slots = node_slots;
        self.next_node_id = next_id;
        self.edges_vec = edges_vec;
        self.edge_slots = edge_slots;
        self.corridor_pool = corridor_pool;
        self.live_corridor_cells = live_corridor_cells;
        self.node_by_cell = node_by_cell;
        self.rebuild_spatial_indices();
        (removed_nodes, added_nodes, reused_edges, rebuilt_edges)
    }
}

fn compute_edge_cell_bounds(
    from: Option<SurfaceCell>,
    to: Option<SurfaceCell>,
    corridor: &[SurfaceCell],
) -> (i32, i32, i32, i32) {
    let mut min_x = i32::MAX;
    let mut max_x = i32::MIN;
    let mut min_y = i32::MAX;
    let mut max_y = i32::MIN;
    for cell in [from, to].into_iter().flatten() {
        min_x = min_x.min(cell.x);
        max_x = max_x.max(cell.x);
        min_y = min_y.min(cell.y);
        max_y = max_y.max(cell.y);
    }
    for &c in corridor {
        min_x = min_x.min(c.x);
        max_x = max_x.max(c.x);
        min_y = min_y.min(c.y);
        max_y = max_y.max(c.y);
    }
    if min_x > max_x {
        return (0, -1, 0, -1);
    }
    (min_x, max_x, min_y, max_y)
}

#[inline]
fn aabb_to_tiles(aabb: (i32, i32, i32, i32)) -> (i32, i32, i32, i32) {
    if aabb.0 > aabb.1 {
        return (0, -1, 0, -1);
    }
    (
        bucket_coord(aabb.0),
        bucket_coord(aabb.1),
        bucket_coord(aabb.2),
        bucket_coord(aabb.3),
    )
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
pub struct GraphRepairReport {
    pub changed_cells: usize,
    pub window: RegionBounds,
    pub relocated_nodes: usize,
    pub added_nodes: usize,
    pub removed_nodes: usize,
    pub invalidated_edges: usize,
    pub rebuilt_edges: usize,
    pub reused_edges: usize,
    pub local_repair: bool,
    pub global_fallback: bool,
}

pub(crate) fn edge_id(from: StableNodeId, to: StableNodeId) -> StableEdgeId {
    let (a, b) = if from <= to { (from, to) } else { (to, from) };
    (u64::from(a) << 32) | u64::from(b)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn restored_updates_match() {
        let cells = (0..24)
            .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
            .collect::<Vec<_>>();
        let config = GraphConfig {
            node_spacing_cells: 2,
            max_link_cells: 1,
            wall_buffer_cells: 2,
            wall_buffer_weight: 0.5,
            ..GraphConfig::default()
        };
        let prepared = build_graph(&cells, config);
        let mut rebuilt = IncrementalGraph::from_cells(&cells, config);
        let mut restored = IncrementalGraph::from_graph(&cells, &prepared);
        assert_eq!(restored, rebuilt);

        let updated = cells
            .into_iter()
            .filter(|cell| *cell != SurfaceCell::new(11, 1, 0))
            .collect::<Vec<_>>();
        let region = RegionBounds::new(11, 11, 1, 1, 0, 0);
        assert_eq!(
            restored.update(&updated, region, config),
            rebuilt.update(&updated, region, config)
        );
        assert_eq!(restored, rebuilt);
    }
}
