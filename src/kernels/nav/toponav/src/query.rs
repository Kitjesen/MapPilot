use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::sync::{Arc, OnceLock};

use crate::adjacency::{self, AdjacencySpec, CsrAdjacency, MetricStep};
use crate::fast_grid::{
    fast_map_with_capacity, fast_set_with_capacity, parallel_collect, ColumnGrid, FastHashMap,
    FastHashSet, OrderedF32, RadixHeap,
};
use crate::{edges, nodes, GraphConfig, PlannerState, SurfaceCell, SurfaceGraph};

type AStarQueue = BinaryHeap<Reverse<(OrderedF32, OrderedF32, u32)>>;

const REVERSE_BIT: u32 = 1u32 << 31;
pub(crate) const EDGE_MASK: u32 = !REVERSE_BIT;
const MAX_LAZY_CSR_CELLS: usize = 200_000;

pub(crate) type EdgeCostScale<'a> = Option<(f64, &'a dyn Fn([f64; 3]) -> f32)>;

#[inline]
fn cell_surface_world(cell: SurfaceCell, res: f64) -> [f64; 3] {
    [
        (cell.x as f64 + 0.5) * res,
        (cell.y as f64 + 0.5) * res,
        (cell.z as f64 + 1.0) * res,
    ]
}

fn sample_edge_cost_scale(
    graph: &crate::SurfaceGraph,
    edge: usize,
    res: f64,
    scale_fn: &dyn Fn([f64; 3]) -> f32,
) -> f32 {
    let raw_corridor = graph.edge_corridor(&graph.edges[edge]);
    if raw_corridor.is_empty() {
        return 1.0;
    }
    let n = raw_corridor.len();
    let stride = (n / 6).max(1);
    let mut sum = 0.0_f32;
    let mut count = 0u32;
    let mut max_s = 1.0_f32;
    for (i, &c) in raw_corridor.iter().enumerate() {
        if i == 0 || i + 1 == n || i == n / 2 || i % stride == 0 {
            let s = scale_fn(cell_surface_world(c, res)).max(1.0);
            sum += s;
            if s > max_s {
                max_s = s;
            }
            count += 1;
        }
    }
    let avg = sum / (count.max(1) as f32);
    (0.5 * avg + 0.5 * max_s).max(1.0)
}

fn inspect_edge(
    a_cell: SurfaceCell,
    b_cell: SurfaceCell,
    corridor: &[SurfaceCell],
) -> ([i32; 6], bool) {
    let corridor_matches =
        corridor.len() >= 2 && corridor[0] == a_cell && corridor[corridor.len() - 1] == b_cell;
    let mut b = [
        a_cell.x.min(b_cell.x), a_cell.x.max(b_cell.x),
        a_cell.y.min(b_cell.y), a_cell.y.max(b_cell.y),
        a_cell.z.min(b_cell.z), a_cell.z.max(b_cell.z),
    ];
    for &c in corridor {
        b[0] = b[0].min(c.x);
        b[1] = b[1].max(c.x);
        b[2] = b[2].min(c.y);
        b[3] = b[3].max(c.y);
        b[4] = b[4].min(c.z);
        b[5] = b[5].max(c.z);
    }
    (b, corridor_matches)
}

fn build_csr_and_components(
    num_nodes: usize,
    degrees: &[u32],
    resolved_edges: &[(u32, u32, u32)],
) -> (CsrNodeLinks, Vec<u32>) {
    let mut offsets = Vec::with_capacity(num_nodes + 1);
    let mut total_links = 0u32;
    offsets.push(0u32);
    for &d in degrees {
        total_links += d;
        offsets.push(total_links);
    }
    let mut cursor = offsets[..num_nodes].to_vec();
    let mut entries = vec![(0u32, 0u32); total_links as usize];
    for &(a, b, edge_idx) in resolved_edges {
        debug_assert!(edge_idx <= EDGE_MASK);
        let pos_a = cursor[a as usize] as usize;
        entries[pos_a] = (b, edge_idx);
        cursor[a as usize] += 1;
        let pos_b = cursor[b as usize] as usize;
        entries[pos_b] = (a, edge_idx | REVERSE_BIT);
        cursor[b as usize] += 1;
    }
    let node_links = CsrNodeLinks { offsets, entries };
    let component_id = compute_components(num_nodes, &node_links);
    (node_links, component_id)
}

fn compute_components(num_nodes: usize, node_links: &CsrNodeLinks) -> Vec<u32> {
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
    component_id
}

#[derive(Clone, Debug, Default)]
pub(crate) struct CsrNodeLinks {
    offsets: Vec<u32>,
    /// `(next_node_idx, edge_idx | (REVERSE_BIT if traversed b -> a))`.
    entries: Vec<(u32, u32)>,
}

impl CsrNodeLinks {
    #[inline]
    pub(crate) fn neighbors(&self, node: usize) -> &[(u32, u32)] {
        if node + 1 < self.offsets.len() {
            let start = self.offsets[node] as usize;
            let end = self.offsets[node + 1] as usize;
            &self.entries[start..end]
        } else {
            &[]
        }
    }
}

#[derive(Debug)]
enum SparseOutcome {
    Found(Vec<SurfaceCell>),
    Disjoint,
    Exhausted,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum QueryError {
    Exhausted,
    // No admissible surface within the snap radius of that endpoint.
    StartUnreachable,
    GoalUnreachable,
    Budget,
    Cancelled,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum QueryStage {
    #[default]
    None,
    StartAttach,
    GoalAttach,
    EndpointAttach,
    EdgeSearch,
}

pub(crate) struct Budget {
    pub(crate) remaining: usize,
}

impl Budget {
    pub(crate) fn spend(&mut self) -> Result<(), QueryError> {
        if self.remaining == 0 {
            return Err(QueryError::Budget);
        }
        self.remaining -= 1;
        Ok(())
    }
}

const NUM_LANDMARKS: usize = 16;
const ALT_MIN_COMP_NODES: usize = 4_096;
const ALT_Q_SCALE: f32 = 4096.0;
const ALT_INV_Q_SCALE: f32 = 1.0 / ALT_Q_SCALE;
const ALT_MAX_SAFE_W: f32 = 250_000.0;

#[inline(always)]
fn quantize_w_floor(w: f32) -> u32 {
    if !w.is_finite() || w <= 0.0 {
        0
    } else if w >= ALT_MAX_SAFE_W {
        (ALT_MAX_SAFE_W * ALT_Q_SCALE) as u32
    } else {
        (w * ALT_Q_SCALE).floor() as u32
    }
}

/// Lightweight in-memory 16-landmark 2-wave ALT table compacted to the largest connected
/// component (`best_size` rows instead of `n` rows). Pre-warmed during `Surface::from_built`
/// (`prepare()` / `load_from_file()` / `PlannerState` construction) so query #1 has zero
/// landmark-build stall; AoS `[f32; 16]` fits in one 64-byte CPU cache line per node.
struct LandmarkTable {
    comp_id: u32,
    node_to_local: Vec<u32>,
    dists: Vec<[f32; NUM_LANDMARKS]>,
}

const ALT_PARALLEL_COMP_NODES: usize = 49_152;
const ALT_MAX_WORKERS: usize = 4;

impl LandmarkTable {
    fn run_dijkstra(
        src: usize,
        offsets: &[u32],
        edges: &[(u32, u32)],
        dist: &mut [u32],
        heap: &mut RadixHeap,
    ) {
        dist.fill(u32::MAX);
        heap.clear();
        dist[src] = 0;
        heap.push(0, src as u32);
        while let Some((d, u_u32)) = heap.pop() {
            let u = u_u32 as usize;
            if d > dist[u] {
                continue;
            }
            let start = offsets[u] as usize;
            let end = offsets[u + 1] as usize;
            for &(v_u32, wq) in &edges[start..end] {
                let v = v_u32 as usize;
                let nd = d.saturating_add(wq);
                if nd < dist[v] {
                    dist[v] = nd;
                    heap.push(nd, v_u32);
                }
            }
        }
    }

    fn store_wave_col(
        col: usize,
        dist: &[u32],
        dists: &mut [[f32; NUM_LANDMARKS]],
        min_d: &mut Option<&mut [u32]>,
    ) {
        if let Some(md) = min_d.as_deref_mut() {
            for (slot, &q) in md.iter_mut().zip(dist) {
                if q < *slot {
                    *slot = q;
                }
            }
        }
        for (row, &q) in dists.iter_mut().zip(dist) {
            row[col] = if q == u32::MAX {
                f32::INFINITY
            } else {
                (q as f32) * ALT_INV_Q_SCALE
            };
        }
    }

    fn run_wave_into(
        seeds: &[usize],
        offsets: &[u32],
        edges: &[(u32, u32)],
        col_offset: usize,
        dists: &mut [[f32; NUM_LANDMARKS]],
        mut min_d: Option<&mut [u32]>,
    ) {
        let m = offsets.len().saturating_sub(1);
        let count = seeds.len().min(NUM_LANDMARKS.saturating_sub(col_offset));
        if count == 0 || m == 0 {
            return;
        }
        let workers = if m >= ALT_PARALLEL_COMP_NODES && count > 1 {
            std::thread::available_parallelism()
                .map(|p| p.get())
                .unwrap_or(1)
                .clamp(1, ALT_MAX_WORKERS)
                .min(count)
        } else {
            1
        };
        if workers <= 1 {
            let mut dist = vec![u32::MAX; m];
            let mut heap = RadixHeap::new();
            for (k, &src) in seeds[..count].iter().enumerate() {
                Self::run_dijkstra(src, offsets, edges, &mut dist, &mut heap);
                Self::store_wave_col(col_offset + k, &dist, dists, &mut min_d);
            }
            return;
        }

        let chunk = count.div_ceil(workers);
        for (k, dist) in parallel_collect(workers, |wi, _| {
            let base_k = wi * chunk;
            if base_k >= count {
                return Vec::new();
            }
            let seed_chunk = &seeds[base_k..(base_k + chunk).min(count)];
            let mut heap = RadixHeap::new();
            let mut out = Vec::with_capacity(seed_chunk.len());
            for (off, &src) in seed_chunk.iter().enumerate() {
                let mut dist = vec![u32::MAX; m];
                Self::run_dijkstra(src, offsets, edges, &mut dist, &mut heap);
                out.push((base_k + off, dist));
            }
            out
        }) {
            Self::store_wave_col(col_offset + k, &dist, dists, &mut min_d);
        }
    }

    fn build(graph: &SurfaceGraph, links: &CsrNodeLinks, component_id: &[u32]) -> Option<Self> {
        let n = graph.nodes.len();
        if n < ALT_MIN_COMP_NODES || component_id.len() != n {
            return None;
        }
        let max_comp = component_id.iter().copied().max().unwrap_or(0) as usize;
        let mut counts = vec![0usize; max_comp + 1];
        for &c in component_id {
            counts[c as usize] += 1;
        }
        let (best_comp_idx, &best_size) = counts.iter().enumerate().max_by_key(|&(_, &sz)| sz)?;
        if best_size < ALT_MIN_COMP_NODES {
            return None;
        }
        let best_comp = best_comp_idx as u32;

        // Compact `best_comp` into `0..best_size` so Dijkstras and `[f32; 16]` storage stay
        // L2-hot and skip unrelated disconnected components.
        let mut node_to_local = vec![u32::MAX; n];
        let mut local_to_node = Vec::with_capacity(best_size);
        let (mut best_val, mut best_idx) = ([i64::MIN; 10], [usize::MAX; 10]);
        let (mut min_x, mut max_x, mut min_y, mut max_y) = (i32::MAX, i32::MIN, i32::MAX, i32::MIN);
        for (i, node) in graph.nodes.iter().enumerate() {
            if component_id[i] != best_comp {
                continue;
            }
            let li = local_to_node.len();
            node_to_local[i] = li as u32;
            local_to_node.push(i as u32);
            let (x, y, z) = (i64::from(node.cell.x), i64::from(node.cell.y), i64::from(node.cell.z));
            min_x = min_x.min(node.cell.x);
            max_x = max_x.max(node.cell.x);
            min_y = min_y.min(node.cell.y);
            max_y = max_y.max(node.cell.y);
            let projs = [x, -x, y, -y, x + y, -(x + y), x - y, y - x, z * 4 + x, -z * 4 - x];
            for d in 0..10 {
                if projs[d] > best_val[d] {
                    best_val[d] = projs[d];
                    best_idx[d] = li;
                }
            }
        }

        let mut q_offsets = Vec::with_capacity(best_size + 1);
        let mut q_edges = Vec::with_capacity(graph.edges.len().min(best_size.saturating_mul(8)));
        q_offsets.push(0u32);
        for &u_u32 in &local_to_node {
            for &(v_u32, edge_and_rev) in links.neighbors(u_u32 as usize) {
                let lv = node_to_local[v_u32 as usize];
                if lv != u32::MAX {
                    let e = (edge_and_rev & EDGE_MASK) as usize;
                    q_edges.push((lv, quantize_w_floor(graph.edges[e].cost)));
                }
            }
            q_offsets.push(q_edges.len() as u32);
        }

        // Wave 1: 8 perimeter Z + compass extrema.
        let mut chosen = vec![false; best_size];
        let mut wave1 = Vec::with_capacity(8);
        for d in [8usize, 9, 0, 1, 2, 3, 4, 5, 6, 7] {
            let li = best_idx[d];
            if li != usize::MAX && !chosen[li] && wave1.len() < 8 {
                chosen[li] = true;
                wave1.push(li);
            }
        }
        let n1 = wave1.len().min(NUM_LANDMARKS);
        let mut dists = vec![[f32::INFINITY; NUM_LANDMARKS]; best_size];
        let mut min_d = vec![u32::MAX; best_size];
        Self::run_wave_into(&wave1, &q_offsets, &q_edges, 0, &mut dists, Some(&mut min_d));

        // Wave 2: up to 8 spatially separated farthest-point landmarks from Wave 1.
        let thresh = min_d.iter().copied().filter(|&d| d != u32::MAX).max().unwrap_or(0) / 4;
        let span = ((i64::from(max_x) - i64::from(min_x))
            .max(i64::from(max_y) - i64::from(min_y)))
        .max(1) as f64;
        let min_sep_sq = (span * 0.12).max(4.0).powi(2);
        let mut cands: Vec<(u32, usize)> = min_d
            .iter()
            .enumerate()
            .filter_map(|(li, &d)| (!chosen[li] && d != u32::MAX && d >= thresh).then_some((d, li)))
            .collect();
        drop(min_d);
        cands.sort_unstable_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
        let want2 = NUM_LANDMARKS.saturating_sub(n1);
        let mut wave2: Vec<usize> = Vec::with_capacity(want2);
        let mut picked_cells: Vec<SurfaceCell> = wave1
            .iter()
            .map(|&li| graph.nodes[local_to_node[li] as usize].cell)
            .collect();
        for &(_, li) in &cands {
            if wave2.len() == want2 {
                break;
            }
            let c = graph.nodes[local_to_node[li] as usize].cell;
            if picked_cells.iter().all(|&p| c.dist_sq(p) as f64 >= min_sep_sq) {
                chosen[li] = true;
                wave2.push(li);
                picked_cells.push(c);
            }
        }
        for &(_, li) in &cands {
            if wave2.len() == want2 {
                break;
            }
            if !chosen[li] {
                chosen[li] = true;
                wave2.push(li);
            }
        }
        if !wave2.is_empty() {
            Self::run_wave_into(&wave2, &q_offsets, &q_edges, n1, &mut dists, None);
        }
        let filled = (n1 + wave2.len()).min(NUM_LANDMARKS);
        if filled < NUM_LANDMARKS {
            for row in &mut dists {
                row[filled..].fill(0.0);
            }
        }
        Some(Self { comp_id: best_comp, node_to_local, dists })
    }
}

#[inline(always)]
fn alt_bounds_for_targets(
    node_to_local: &[u32],
    dists: &[[f32; NUM_LANDMARKS]],
    targets: impl Iterator<Item = (usize, f32)>,
) -> ([f32; NUM_LANDMARKS], [f32; NUM_LANDMARKS]) {
    let mut hi = [f32::NEG_INFINITY; NUM_LANDMARKS];
    let mut lo = [f32::INFINITY; NUM_LANDMARKS];
    for (node, extra) in targets {
        let local = node_to_local[node];
        if local == u32::MAX {
            continue;
        }
        let row = dists[local as usize];
        for k in 0..NUM_LANDMARKS {
            let d = row[k];
            let h_val = d - extra;
            let l_val = d + extra;
            if h_val > hi[k] {
                hi[k] = h_val;
            }
            if l_val < lo[k] {
                lo[k] = l_val;
            }
        }
    }
    (hi, lo)
}

#[inline(always)]
fn eval_alt_single(du: &[f32; NUM_LANDMARKS], dg: &[f32; NUM_LANDMARKS], extra: f32) -> f32 {
    let mut best = 0.0_f32;
    for k in 0..NUM_LANDMARKS {
        let m = (du[k] - dg[k]).abs();
        if m > best {
            best = m;
        }
    }
    (best + extra - 1e-4).max(0.0)
}

#[inline(always)]
fn eval_alt_h(
    du: &[f32; NUM_LANDMARKS],
    hi: &[f32; NUM_LANDMARKS],
    lo: &[f32; NUM_LANDMARKS],
) -> f32 {
    let mut best = 0.0_f32;
    for k in 0..NUM_LANDMARKS {
        let d = du[k];
        let a = d - hi[k];
        let b = lo[k] - d;
        let m = if a > b { a } else { b };
        if m > best {
            best = m;
        }
    }
    (best - 1e-4).max(0.0)
}

pub(crate) struct Surface {
    cells: Vec<SurfaceCell>,
    columns: Arc<ColumnGrid<(i32, u32)>>,
    adj_spec: AdjacencySpec,
    adjacency: OnceLock<CsrAdjacency>,
    allowed_adjacency: Option<CsrAdjacency>,
    landmarks: Option<LandmarkTable>,
    wall: Vec<f32>,
    stair_exempt: OnceLock<Vec<u8>>,
    surface_z: Option<Vec<f32>>,
    metric_step_limit_m: f32,
    metric_wall_clearance_cells: f32,
    check_flat_metric: bool,
    resolution: f64,
    config: GraphConfig,
    node_cells: Vec<u32>,
    cell_to_node: Vec<u32>,
    node_links: CsrNodeLinks,
    component_id: Vec<u32>,
    edge_aabbs: Vec<[i32; 6]>,
    trusted_graph: bool,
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
            allowed_adjacency,
            wall,
            stair_exempt: built_stair_exempt,
            surface_z,
            metric_step_limit_m,
            metric_wall_clearance_cells,
            check_flat_metric,
            resolution,
        } = cache;
        let adj_spec = AdjacencySpec::new(config);
        let adjacency = built_adjacency.map_or_else(OnceLock::new, OnceLock::from);
        let stair_exempt = built_stair_exempt.map_or_else(OnceLock::new, OnceLock::from);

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
            .map(|(node_idx, node)| match columns.find_index(node.cell) {
                Some(ci) => {
                    cell_to_node[ci] = node_idx as u32;
                    ci as u32
                }
                None => u32::MAX,
            })
            .collect();

        let mut degrees = vec![0u32; num_nodes];
        let mut edge_aabbs = Vec::with_capacity(graph.edges.len());
        let mut resolved_edges = Vec::with_capacity(graph.edges.len());
        let mut corridors_match_endpoints = true;
        for (edge_idx, edge) in graph.edges.iter().enumerate() {
            let (Some(&a_u32), Some(&b_u32)) =
                (node_indices.get(&edge.a), node_indices.get(&edge.b))
            else {
                edge_aabbs.push([i32::MAX, i32::MIN, i32::MAX, i32::MIN, i32::MAX, i32::MIN]);
                corridors_match_endpoints = false;
                continue;
            };
            let (aabb, matches) = inspect_edge(
                graph.nodes[a_u32 as usize].cell,
                graph.nodes[b_u32 as usize].cell,
                graph.edge_corridor(edge),
            );
            corridors_match_endpoints &= matches;
            edge_aabbs.push(aabb);
            resolved_edges.push((a_u32, b_u32, edge_idx as u32));
            degrees[a_u32 as usize] += 1;
            degrees[b_u32 as usize] += 1;
        }

        let (node_links, component_id) =
            build_csr_and_components(num_nodes, &degrees, &resolved_edges);
        let landmarks = (num_nodes >= ALT_MIN_COMP_NODES)
            .then(|| LandmarkTable::build(graph, &node_links, &component_id))
            .flatten();

        let out = Self {
            cells,
            columns,
            adj_spec,
            adjacency,
            allowed_adjacency,
            landmarks,
            wall,
            stair_exempt,
            surface_z,
            metric_step_limit_m,
            metric_wall_clearance_cells,
            check_flat_metric,
            resolution,
            config,
            node_cells,
            cell_to_node,
            node_links,
            component_id,
            edge_aabbs,
            trusted_graph: trusted_source && corridors_match_endpoints,
        };
        if out.wall_clearance() > 0.0 && !out.cells.is_empty() {
            let _ = out.stair_exempt_slice();
        }
        out
    }

    #[inline]
    fn landmarks(&self) -> Option<&LandmarkTable> { self.landmarks.as_ref() }
    #[inline]
    pub(crate) fn has_metric_z(&self) -> bool { self.surface_z.is_some() && self.metric_step_limit_m > 0.0 }
    #[inline]
    pub(crate) fn cells_slice(&self) -> &[SurfaceCell] { &self.cells }
    #[inline]
    pub(crate) fn wall_slice(&self) -> &[f32] { &self.wall }
    #[inline]
    pub(crate) fn surface_z(&self) -> Option<&[f32]> { self.surface_z.as_deref() }
    #[inline]
    pub(crate) fn columns_arc(&self) -> &Arc<ColumnGrid<(i32, u32)>> { &self.columns }
    #[inline]
    pub(crate) fn wall_at(&self, index: usize) -> f32 { self.wall[index] }
    #[inline]
    pub(crate) fn wall_dist(&self, cell: SurfaceCell) -> Option<f32> {
        self.columns.find_index(cell).map(|idx| self.wall[idx])
    }
    #[inline]
    pub(crate) fn graph_config(&self) -> GraphConfig { self.config }
    #[inline]
    pub(crate) fn is_cell_allowed(&self, cell: SurfaceCell) -> bool {
        self.columns.find_index(cell).is_some_and(|idx| self.allowed(idx))
    }
    #[inline]
    pub(crate) fn wall_clearance(&self) -> f32 {
        nodes::effective_wall_clearance(self.config, self.metric_wall_clearance_cells)
    }

    #[inline]
    pub(crate) fn adjacency(&self) -> &CsrAdjacency {
        self.adjacency.get_or_init(|| {
            adjacency::build_adjacency_with_spec_metric(
                &self.cells, &self.columns, &self.adj_spec, self.metric_step(),
            )
        })
    }

    #[inline]
    pub(crate) fn metric_step(&self) -> Option<MetricStep<'_>> {
        self.surface_z.as_deref().and_then(|sz| {
            MetricStep::from_flag(sz, self.metric_step_limit_m, self.check_flat_metric, self.resolution)
        })
    }

    #[inline]
    pub(crate) fn cell_z_m(&self, index: usize, res: f64) -> f64 {
        self.surface_z
            .as_deref()
            .and_then(|sz| sz.get(index).copied())
            .filter(|v| v.is_finite())
            .map_or_else(|| (self.cells[index].z as f64 + 1.0) * res, f64::from)
    }

    #[inline]
    pub(crate) fn cell_z_m_by_cell(&self, cell: SurfaceCell, res: f64) -> f64 {
        self.columns
            .find_index(cell)
            .map_or_else(|| (cell.z as f64 + 1.0) * res, |idx| self.cell_z_m(idx, res))
    }

    #[inline]
    pub(crate) fn stair_exempt_slice_pub(&self) -> &[u8] {
        if self.wall_clearance() > 0.0 {
            self.stair_exempt_slice()
        } else {
            &[]
        }
    }

    #[inline]
    fn stair_exempt_slice(&self) -> &[u8] {
        self.stair_exempt
            .get_or_init(|| {
                nodes::compute_stair_exempt(
                    &self.cells, &self.columns, &self.wall, self.config,
                    self.metric_wall_clearance_cells, self.surface_z.as_deref(),
                    self.metric_step_limit_m, self.resolution,
                )
            })
            .as_slice()
    }

    #[inline]
    pub(crate) fn allowed(&self, index: usize) -> bool {
        let clearance = self.wall_clearance();
        if self.wall[index] + 1e-6 >= clearance {
            return true;
        }
        clearance > 0.0 && self.stair_exempt_slice().get(index).is_some_and(|&v| v != 0)
    }

    #[inline]
    fn cost(&self, from: usize, to: usize, base: f32) -> f32 {
        base + edges::PenaltyParams::new(
            self.config, self.wall_clearance(), self.surface_z.as_deref(), self.resolution,
        )
        .eval(from, self.cells[from].z, to, self.cells[to].z, self.wall[from].min(self.wall[to]), base)
    }
}

/// Append `cell` while cancelling duplicate consecutive cells and arbitrary-length
/// 180-degree out-and-back corridor spurs (`A -> B -> C -> B -> A` collapses to `A`).
#[inline]
fn push_cell_no_spur(route: &mut Vec<SurfaceCell>, cell: SurfaceCell) {
    if route.last() == Some(&cell) {
        return;
    }
    if route.len() >= 2 && route[route.len() - 2] == cell {
        route.pop();
        return;
    }
    route.push(cell);
}

fn checked(
    check: &mut impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
    from: SurfaceCell,
    to: SurfaceCell,
    kind: u32,
) -> Result<bool, QueryError> {
    match check(from, to, kind) {
        value if value < 0 => Err(QueryError::Cancelled),
        0 => Ok(false),
        _ => Ok(true),
    }
}

#[inline(always)]
fn pack_edge_pair(a: usize, b: usize) -> u64 {
    ((a as u64) << 32) | (b as u32 as u64)
}

#[derive(Clone, Copy)]
struct NodeState {
    stamp: u32,
    dist: f32,
    prev_node: u32,
    prev_edge: u32,
}

struct SparseScratch {
    gen: u32,
    states: Vec<NodeState>,
    queue: AStarQueue,
    goal_nodes: Vec<(usize, SurfaceCell, f32)>,
    goal_comps: Vec<u32>,
    start_entries: Vec<(usize, f32)>,
    start_comps: Vec<u32>,
    goal_seeds: Vec<(SurfaceCell, f32)>,
    edge_admission: FastHashMap<u32, bool>,
}

impl SparseScratch {
    fn new() -> Self {
        Self {
            gen: 0,
            states: Vec::new(),
            queue: AStarQueue::new(),
            goal_nodes: Vec::new(),
            goal_comps: Vec::new(),
            start_entries: Vec::new(),
            start_comps: Vec::new(),
            goal_seeds: Vec::new(),
            edge_admission: FastHashMap::default(),
        }
    }

    fn begin(&mut self, n_nodes: usize) {
        let blank = NodeState {
            stamp: 0,
            dist: f32::INFINITY,
            prev_node: u32::MAX,
            prev_edge: 0,
        };
        if self.states.len() < n_nodes {
            self.states.resize(n_nodes, blank);
        }
        self.gen = self.gen.wrapping_add(1);
        if self.gen == 0 {
            for s in &mut self.states {
                s.stamp = 0;
            }
            self.gen = 1;
        }
        self.queue.clear();
        self.goal_nodes.clear();
        self.goal_comps.clear();
        self.start_entries.clear();
        self.start_comps.clear();
        self.goal_seeds.clear();
        self.edge_admission.clear();
    }

    #[inline(always)]
    fn dist(&self, node: usize) -> f32 {
        let s = self.states[node];
        if s.stamp == self.gen {
            s.dist
        } else {
            f32::INFINITY
        }
    }

    #[inline(always)]
    fn set(&mut self, node: usize, dist: f32, prev: (u32, u32)) {
        self.states[node] = NodeState {
            stamp: self.gen,
            dist,
            prev_node: prev.0,
            prev_edge: prev.1,
        };
    }

    #[inline(always)]
    fn is_seen(&self, node: usize) -> bool {
        self.states[node].stamp == self.gen
    }
}

#[allow(clippy::too_many_arguments)]
fn check_sparse_edge(
    graph: &SurfaceGraph,
    surface: &Surface,
    from_node: usize,
    to_node: usize,
    fwd_edge_and_rev: u32,
    blocked_union: Option<[i32; 6]>,
    blocked_aabbs: &[[i32; 6]],
    edge_admission: &mut FastHashMap<u32, bool>,
    budget: &mut Budget,
    check: &mut impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
) -> Result<bool, QueryError> {
    let edge = (fwd_edge_and_rev & EDGE_MASK) as usize;
    let edge_aabb = surface.edge_aabbs[edge];
    let skip_policy = match blocked_union {
        None => true,
        Some(u) => {
            !aabb_overlaps(edge_aabb, u)
                || (blocked_aabbs.len() > 1 && !aabb_overlaps_any(edge_aabb, blocked_aabbs))
        }
    };
    if skip_policy {
        return Ok(true);
    }
    if let Some(&ok) = edge_admission.get(&fwd_edge_and_rev) {
        return Ok(ok);
    }
    let reverse = (fwd_edge_and_rev & REVERSE_BIT) != 0;
    let raw_corridor = graph.edge_corridor(&graph.edges[edge]);
    let mut check_step = |u: SurfaceCell, v: SurfaceCell| -> Result<bool, QueryError> {
        budget.spend()?;
        checked(check, u, v, 0)
    };
    let mut ok = true;
    if raw_corridor.len() >= 2 {
        let len = raw_corridor.len();
        for k in 0..len - 1 {
            let (u, v) = if reverse {
                (raw_corridor[len - 1 - k], raw_corridor[len - 2 - k])
            } else {
                (raw_corridor[k], raw_corridor[k + 1])
            };
            if !check_step(u, v)? {
                ok = false;
                break;
            }
        }
    } else {
        let (a_cell, b_cell) = (graph.nodes[from_node].cell, graph.nodes[to_node].cell);
        ok = match raw_corridor.first() {
            Some(&mid) => check_step(a_cell, mid)? && check_step(mid, b_cell)?,
            None => check_step(a_cell, b_cell)?,
        };
    }
    edge_admission.insert(fwd_edge_and_rev, ok);
    Ok(ok)
}

#[inline]
fn eval_euclidean_h(
    cell: SurfaceCell,
    single_seed: Option<(SurfaceCell, f32)>,
    seeds: &[(SurfaceCell, f32)],
) -> f32 {
    if let Some((scell, extra)) = single_seed {
        return (cell.dist_sq(scell) as f32).sqrt() + extra;
    }
    let mut best_h = f32::INFINITY;
    for &(scell, extra) in seeds {
        let h = (cell.dist_sq(scell) as f32).sqrt() + extra;
        if h < best_h {
            best_h = h;
        }
    }
    best_h
}

struct SurfaceQueueScratch {
    queue: AStarQueue,
    links: Vec<(u32, f32)>,
    goal_cells: Vec<(SurfaceCell, f32)>,
    goal_map: FastHashMap<usize, f32>,
}

impl SurfaceQueueScratch {
    fn new() -> Self {
        Self {
            queue: AStarQueue::new(),
            links: Vec::new(),
            goal_cells: Vec::new(),
            goal_map: FastHashMap::default(),
        }
    }
}

std::thread_local! {
    static TLS_SPARSE_SCRATCH: std::cell::RefCell<SparseScratch> =
        std::cell::RefCell::new(SparseScratch::new());
    static TLS_SURFACE_SCRATCH: std::cell::RefCell<SurfaceQueueScratch> =
        std::cell::RefCell::new(SurfaceQueueScratch::new());
}

fn with_tls_scratch<T, R>(
    key: &'static std::thread::LocalKey<std::cell::RefCell<T>>,
    fallback: impl FnOnce() -> T,
    f: impl FnOnce(&mut T) -> R,
) -> R {
    key.with(|cell| {
        if let Ok(mut guard) = cell.try_borrow_mut() {
            f(&mut guard)
        } else {
            let mut tmp = fallback();
            f(&mut tmp)
        }
    })
}

struct Tree {
    entries: FastHashMap<usize, (f32, usize)>,
    seeds: FastHashSet<usize>,
}

impl Tree {
    fn seed_costs(&self, surface: &Surface) -> Vec<(SurfaceCell, f32)> {
        self.seeds
            .iter()
            .filter_map(|&s| {
                let &(d, _) = self.entries.get(&s)?;
                d.is_finite().then_some((surface.cells[s], d))
            })
            .collect()
    }

    #[inline]
    fn distance(&self, cell: usize) -> f32 {
        self.entries.get(&cell).map_or(f32::INFINITY, |&(d, _)| d)
    }

    #[inline]
    fn previous(&self, cell: usize) -> usize {
        self.entries.get(&cell).map_or(usize::MAX, |&(_, p)| p)
    }

    #[inline]
    fn is_seed(&self, cell: usize) -> bool {
        self.seeds.contains(&cell)
    }

    fn for_each_reached(&self, mut f: impl FnMut(usize, f32)) {
        for (&cell, &(d, _)) in &self.entries {
            if d.is_finite() {
                f(cell, d);
            }
        }
    }

    fn path(&self, mut cell: usize) -> Vec<usize> {
        let mut result = vec![cell];
        while !self.is_seed(cell) {
            cell = self.previous(cell);
            result.push(cell);
        }
        result.reverse();
        result
    }

    fn route(&self, surface: &Surface, goals: &[(usize, f32)]) -> Option<Vec<SurfaceCell>> {
        let finish = goals
            .iter()
            .copied()
            .filter(|&(i, _)| self.distance(i).is_finite())
            .min_by(|&(a, ac), &(b, bc)| {
                (self.distance(a) + ac).total_cmp(&(self.distance(b) + bc))
            })
            .map(|(index, _)| index)?;
        Some(
            self.path(finish)
                .into_iter()
                .map(|i| surface.cells[i])
                .collect(),
        )
    }
}

struct SnapCandidates {
    target: SurfaceCell,
    max_snap_cells: i32,
    goal: bool,
    exact_index: Option<usize>,
    exact_checked: bool,
    expanded: bool,
    remaining: std::vec::IntoIter<(i64, usize)>,
    seeds: Vec<(usize, f32)>,
}

impl SnapCandidates {
    fn new(surface: &Surface, target: SurfaceCell, max_snap_cells: i32, goal: bool) -> Self {
        let exact_index = if max_snap_cells >= 0 {
            surface
                .columns
                .find_index(target)
                .filter(|&idx| surface.allowed(idx))
        } else {
            None
        };
        Self {
            target,
            max_snap_cells,
            goal,
            exact_index,
            exact_checked: false,
            expanded: false,
            remaining: Vec::new().into_iter(),
            seeds: Vec::new(),
        }
    }

    fn populate_remaining(&mut self, surface: &Surface) {
        self.expanded = true;
        if self.max_snap_cells <= 0 {
            return;
        }
        let max_snap_cells = self.max_snap_cells;
        let limit = i64::from(max_snap_cells) * i64::from(max_snap_cells);
        let skip = self.exact_index;
        let mut candidates = Vec::new();
        if max_snap_cells <= 32 {
            for dx in -max_snap_cells..=max_snap_cells {
                let dx2 = i64::from(dx) * i64::from(dx);
                let x = self.target.x + dx;
                for dy in -max_snap_cells..=max_snap_cells {
                    let xy2 = dx2 + i64::from(dy) * i64::from(dy);
                    if xy2 > limit {
                        continue;
                    }
                    let y = self.target.y + dy;
                    let Some(levels) = surface.columns.get(x, y) else {
                        continue;
                    };
                    for &(z, index_u32) in levels {
                        let index = index_u32 as usize;
                        if skip == Some(index) || !surface.allowed(index) {
                            continue;
                        }
                        let dz = i64::from(self.target.z) - i64::from(z);
                        let dist2 = xy2 + dz * dz;
                        if dist2 <= limit {
                            candidates.push((dist2, index));
                        }
                    }
                }
            }
        } else {
            candidates.extend(
                surface
                    .cells
                    .iter()
                    .enumerate()
                    .filter(|&(index, _)| skip != Some(index) && surface.allowed(index))
                    // No cell-slope prefilter: target.z is quantized from the request
                    // height and can sit one cell off its own floor. The endpoint check
                    // applies step and slope from the real request point.
                    .map(|(index, &cell)| (self.target.dist_sq(cell), index))
                    .filter(|&(distance, _)| distance <= limit),
            );
        }
        candidates.sort_unstable();
        self.remaining = candidates.into_iter();
    }

    fn extend(
        &mut self,
        surface: &Surface,
        all: bool,
        budget: &mut Budget,
        check: &mut impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
    ) -> Result<bool, QueryError> {
        let previous = self.seeds.len();
        let (target, is_goal) = (self.target, self.goal);
        let mut try_accept = |seeds: &mut Vec<(usize, f32)>, index: usize, dist: f32| -> Result<bool, QueryError> {
            budget.spend()?;
            let cell = surface.cells[index];
            let ok = if is_goal {
                checked(check, cell, target, 2)?
            } else {
                checked(check, target, cell, 1)?
            };
            if ok {
                seeds.push((index, dist));
            }
            Ok(ok)
        };
        if !self.exact_checked {
            self.exact_checked = true;
            if let Some(index) = self.exact_index {
                if try_accept(&mut self.seeds, index, 0.0)? && !all {
                    return Ok(true);
                }
            }
        }
        if !self.expanded {
            self.populate_remaining(surface);
        }
        for (distance, index) in self.remaining.by_ref() {
            if try_accept(&mut self.seeds, index, (distance as f32).sqrt())? && !all {
                break;
            }
        }
        Ok(self.seeds.len() != previous)
    }
}

#[allow(clippy::too_many_arguments)]
fn surface_search_with_scratch(
    surface: &Surface,
    seeds: &[(usize, f32)],
    centers: &[(SurfaceCell, i32)],
    goals: Option<&[(usize, f32)]>,
    reverse: bool,
    budget: &mut Budget,
    edge_cost_scale: EdgeCostScale<'_>,
    check: &mut impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
    admitted: &mut FastHashMap<u64, bool>,
    scratch: &mut SurfaceQueueScratch,
) -> Result<Tree, QueryError> {
    let mut entries: FastHashMap<usize, (f32, usize)> = fast_map_with_capacity(64);
    let mut seeds_set: FastHashSet<usize> = fast_set_with_capacity(seeds.len().max(4));

    scratch.queue.clear();
    scratch.links.clear();
    scratch.goal_cells.clear();
    scratch.goal_map.clear();

    let single_goal: Option<(usize, SurfaceCell, f32)> = match goals {
        Some(&[(g_idx, g_extra)]) => Some((g_idx, surface.cells[g_idx], g_extra)),
        Some(slice) if !slice.is_empty() => {
            scratch.goal_cells.reserve(slice.len());
            for &(g_idx, g_extra) in slice {
                scratch.goal_cells.push((surface.cells[g_idx], g_extra));
                scratch
                    .goal_map
                    .entry(g_idx)
                    .and_modify(|v| *v = v.min(g_extra))
                    .or_insert(g_extra);
            }
            None
        }
        _ => None,
    };
    let has_multi_goals = !scratch.goal_cells.is_empty();

    let allowed_csr = surface.allowed_adjacency.as_ref();
    let csr_adj = if allowed_csr.is_some() {
        None
    } else if let Some(existing) = surface.adjacency.get() {
        Some(existing)
    } else if centers.is_empty() && surface.cells.len() <= MAX_LAZY_CSR_CELLS {
        Some(surface.adjacency())
    } else {
        None
    };

    let edge_scale = |a: SurfaceCell, b: SurfaceCell| -> f32 {
        match edge_cost_scale {
            Some((res, scale_fn)) => {
                let p0 = cell_surface_world(a, res);
                let p1 = cell_surface_world(b, res);
                scale_fn([0.5 * (p0[0] + p1[0]), 0.5 * (p0[1] + p1[1]), 0.5 * (p0[2] + p1[2])])
                    .max(1.0)
            }
            None => 1.0,
        }
    };

    let goal_cells = &scratch.goal_cells;
    let goal_map = &scratch.goal_map;
    let queue = &mut scratch.queue;
    let scratch_links = &mut scratch.links;
    let single_seed = single_goal.map(|(_, c, e)| (c, e));
    let has_goals = single_seed.is_some() || has_multi_goals;
    let estimate = |index: usize| -> f32 {
        if has_goals {
            eval_euclidean_h(surface.cells[index], single_seed, goal_cells)
        } else {
            0.0
        }
    };
    let goal_extra = |idx: usize| -> Option<f32> {
        if let Some((g_idx, _, g_extra)) = single_goal {
            (idx == g_idx).then_some(g_extra)
        } else if has_multi_goals {
            goal_map.get(&idx).copied()
        } else {
            None
        }
    };

    for &(seed, cost) in seeds {
        entries.insert(seed, (cost, usize::MAX));
        seeds_set.insert(seed);
        queue.push(Reverse((
            OrderedF32(cost + estimate(seed)),
            OrderedF32(-cost),
            seed as u32,
        )));
    }

    let mut best_goal = f32::INFINITY;
    let has_centers = !centers.is_empty();
    let read_admitted = !admitted.is_empty();
    let clearance = surface.wall_clearance();
    let stair_exempt: &[u8] = if clearance > 0.0 { surface.stair_exempt_slice() } else { &[] };
    while let Some(Reverse((OrderedF32(bound), OrderedF32(neg_cost), current_u32))) = queue.pop() {
        let cost = -neg_cost;
        let current = current_u32 as usize;
        let cur_known = entries.get(&current).map_or(f32::INFINITY, |&(d, _)| d);
        if cost > cur_known + 1e-6 {
            continue;
        }
        if bound >= best_goal - 1e-6 {
            break;
        }
        budget.spend()?;
        checked(check, surface.cells[current], surface.cells[current], 3)?;
        if let Some(extra) = goal_extra(current) {
            best_goal = best_goal.min(cost + extra);
        }
        let prefiltered = allowed_csr.is_some();
        let (csr_targets, csr_costs): (&[u32], &[f32]) = if let Some(a_csr) = allowed_csr {
            a_csr.neighbors_slices(current)
        } else if let Some(csr) = csr_adj {
            csr.neighbors_slices(current)
        } else {
            surface.adj_spec.neighbors_for_cell_metric(
                current,
                surface.cells[current],
                &surface.columns,
                surface.metric_step(),
                scratch_links,
            );
            (&[], &[])
        };
        let n_links = if !csr_targets.is_empty() || allowed_csr.is_some() || csr_adj.is_some() {
            csr_targets.len()
        } else {
            scratch_links.len()
        };
        let use_csr = allowed_csr.is_some() || csr_adj.is_some();
        for li in 0..n_links {
            let (next_u32, edge_w) = if use_csr {
                (csr_targets[li], csr_costs[li])
            } else {
                scratch_links[li]
            };
            let next = next_u32 as usize;
            if has_centers
                && !centers.iter().any(|&(point, radius)| {
                    point.dist_sq(surface.cells[next])
                        <= i64::from(radius) * i64::from(radius)
                })
            {
                continue;
            }
            let step_cost = if prefiltered {
                edge_w
            } else {
                if !surface.allowed(next)
                    || (clearance > 0.0
                        && !edges::hop_clears_wall(
                            surface.cells[current],
                            surface.cells[next],
                            &surface.columns,
                            &surface.wall,
                            stair_exempt,
                            clearance,
                        ))
                {
                    continue;
                }
                surface.cost(current, next, edge_w)
            };
            let next_cost = cost
                + step_cost * edge_scale(surface.cells[current], surface.cells[next]);
            let cur_dist = entries.get(&next).map_or(f32::INFINITY, |&(d, _)| d);
            if next_cost + 1e-6 >= cur_dist {
                continue;
            }
            let next_bound = next_cost + estimate(next);
            if next_bound >= best_goal - 1e-6 {
                continue;
            }
            let (p0, p1) = if reverse { (next, current) } else { (current, next) };
            let key = pack_edge_pair(p0, p1);
            let allowed = match (has_centers || read_admitted).then(|| admitted.get(&key)).flatten() {
                Some(&ok) => ok,
                None => {
                    let ok = checked(check, surface.cells[p0], surface.cells[p1], 0)?;
                    if has_centers {
                        admitted.insert(key, ok);
                    }
                    ok
                }
            };
            if allowed {
                let prev_entry = entries.insert(next, (next_cost, current));
                if prev_entry.is_some_and(|(d, p)| p == usize::MAX && d.is_finite()) {
                    seeds_set.remove(&next);
                }
                if let Some(extra) = goal_extra(next) {
                    if next_cost + extra < best_goal {
                        checked(check, surface.cells[next], surface.cells[next], 3)?;
                        best_goal = next_cost + extra;
                    }
                }
                queue.push(Reverse((
                    OrderedF32(next_bound),
                    OrderedF32(-next_cost),
                    next_u32,
                )));
            }
        }
    }

    Ok(Tree { entries, seeds: seeds_set })
}

#[allow(clippy::too_many_arguments)]
fn surface_search(
    surface: &Surface,
    seeds: &[(usize, f32)],
    centers: &[(SurfaceCell, i32)],
    goals: Option<&[(usize, f32)]>,
    reverse: bool,
    budget: &mut Budget,
    edge_cost_scale: EdgeCostScale<'_>,
    check: &mut impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
    admitted: &mut FastHashMap<u64, bool>,
) -> Result<Tree, QueryError> {
    with_tls_scratch(&TLS_SURFACE_SCRATCH, SurfaceQueueScratch::new, |scratch| {
        surface_search_with_scratch(
            surface, seeds, centers, goals, reverse, budget, edge_cost_scale, check, admitted,
            scratch,
        )
    })
}

#[inline(always)]
fn aabb_overlaps(a: [i32; 6], b: [i32; 6]) -> bool {
    a[1] >= b[0]
        && a[0] <= b[1]
        && a[3] >= b[2]
        && a[2] <= b[3]
        && a[5] >= b[4]
        && a[4] <= b[5]
}

fn aabb_union(boxes: &[[i32; 6]]) -> Option<[i32; 6]> {
    let mut u = *boxes.first()?;
    for b in &boxes[1..] {
        for k in 0..3 {
            u[2 * k] = u[2 * k].min(b[2 * k]);
            u[2 * k + 1] = u[2 * k + 1].max(b[2 * k + 1]);
        }
    }
    Some(u)
}

#[inline]
fn aabb_overlaps_any(edge: [i32; 6], boxes: &[[i32; 6]]) -> bool {
    boxes.iter().any(|&b| aabb_overlaps(edge, b))
}

fn push_unique_u32(list: &mut Vec<u32>, value: u32) {
    if !list.contains(&value) {
        list.push(value);
    }
}

fn all_seeds_reached_node(tree: &Tree, seeds: &[(usize, f32)], surface: &Surface) -> bool {
    if seeds.is_empty() {
        return false;
    }
    if seeds.len() == 1 {
        return any_reached_node(tree, surface);
    }
    let mut attached = fast_set_with_capacity(seeds.len());
    tree.for_each_reached(|cell, _| {
        if surface.cell_to_node[cell] != u32::MAX {
            let mut cur = cell;
            while !tree.is_seed(cur) {
                let prev = tree.previous(cur);
                if prev == usize::MAX || prev == cur {
                    break;
                }
                cur = prev;
            }
            if tree.is_seed(cur) {
                attached.insert(cur);
            }
        }
    });
    seeds.iter().all(|&(s, _)| attached.contains(&s))
}

fn any_reached_node(tree: &Tree, surface: &Surface) -> bool {
    let mut found = false;
    tree.for_each_reached(|cell, _| {
        if surface.cell_to_node[cell] != u32::MAX {
            found = true;
        }
    });
    found
}

#[inline]
fn endpoint_failure_stage(start_node: bool, goal_node: bool) -> QueryStage {
    match (start_node, goal_node) {
        (false, false) => QueryStage::EndpointAttach,
        (false, true) => QueryStage::StartAttach,
        (true, false) => QueryStage::GoalAttach,
        (true, true) => QueryStage::EdgeSearch,
    }
}

#[allow(clippy::too_many_arguments)]
fn sparse_search_with_scratch(
    state: &PlannerState,
    surface: &Surface,
    starts: &Tree,
    goals: &Tree,
    budget: &mut Budget,
    blocked_aabbs: &[[i32; 6]],
    edge_cost_scale: EdgeCostScale<'_>,
    check: &mut impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
    scratch: &mut SparseScratch,
) -> Result<SparseOutcome, QueryError> {
    let graph = &state.artifact.graph;
    let node_cells = &surface.node_cells;
    let links = &surface.node_links;

    scratch.begin(graph.nodes.len());

    goals.for_each_reached(|cell, dist| {
        let node_id = surface.cell_to_node[cell];
        if node_id != u32::MAX {
            let node = node_id as usize;
            scratch.goal_nodes.push((node, surface.cells[cell], dist));
            push_unique_u32(&mut scratch.goal_comps, surface.component_id[node]);
        }
    });
    if scratch.goal_nodes.is_empty() {
        return Ok(SparseOutcome::Exhausted);
    }

    starts.for_each_reached(|cell, start_dist| {
        let node_id = surface.cell_to_node[cell];
        if node_id != u32::MAX {
            let node = node_id as usize;
            scratch.start_entries.push((node, start_dist));
            push_unique_u32(&mut scratch.start_comps, surface.component_id[node]);
        }
    });
    if scratch.start_entries.is_empty() {
        return Ok(SparseOutcome::Exhausted);
    }
    if !scratch
        .start_comps
        .iter()
        .any(|c| scratch.goal_comps.contains(c))
    {
        return Ok(SparseOutcome::Disjoint);
    }

    let mut edge_scale_cache = if edge_cost_scale.is_some() {
        fast_map_with_capacity::<usize, f32>(256)
    } else {
        FastHashMap::default()
    };
    let prune_tol = 1e-6_f32;
    let blocked_union = aabb_union(blocked_aabbs);

    // Forward A* with 16-landmark ALT bounds on large connected components (>= 4096 nodes)
    // and 3-D Euclidean bounds otherwise.
    let g_seeds = goals.seed_costs(surface);
    if g_seeds.is_empty() {
        scratch
            .goal_seeds
            .extend(scratch.goal_nodes.iter().map(|&(_, c, d)| (c, d)));
    } else {
        scratch.goal_seeds.extend(g_seeds);
    }
    let single_goal = (scratch.goal_seeds.len() == 1).then(|| scratch.goal_seeds[0]);

    let mut shared_iter = scratch
        .start_comps
        .iter()
        .copied()
        .filter(|c| scratch.goal_comps.contains(c));
    let single_shared_comp = shared_iter.next().filter(|_| shared_iter.next().is_none());
    let alt_table = if graph.nodes.len() >= ALT_MIN_COMP_NODES {
        single_shared_comp.and_then(|c| surface.landmarks().filter(|t| t.comp_id == c))
    } else {
        None
    };

    let alt_ctx = alt_table.map(|table| {
        let comp_id = table.comp_id;
        let node_to_local = table.node_to_local.as_slice();
        let dists = table.dists.as_slice();
        let mut comp_goal_count = 0usize;
        let mut first_comp_goal = (0usize, 0.0_f32);
        for &(n, _, d) in &scratch.goal_nodes {
            if surface.component_id[n] == comp_id {
                if comp_goal_count == 0 {
                    first_comp_goal = (n, d);
                }
                comp_goal_count += 1;
            }
        }
        let single_alt_goal = if comp_goal_count == 1 {
            let local = node_to_local[first_comp_goal.0];
            (local != u32::MAX).then(|| (dists[local as usize], first_comp_goal.1))
        } else {
            None
        };
        let (hi_g, lo_g) = if single_alt_goal.is_some() {
            ([0.0; NUM_LANDMARKS], [0.0; NUM_LANDMARKS])
        } else {
            alt_bounds_for_targets(
                node_to_local,
                dists,
                scratch
                    .goal_nodes
                    .iter()
                    .filter(|&&(n, _, _)| surface.component_id[n] == comp_id)
                    .map(|&(n, _, d)| (n, d)),
            )
        };
        (comp_id, node_to_local, dists, single_alt_goal, hi_g, lo_g)
    });

    let eval_uni_h = |node: usize, goal_seeds: &[(SurfaceCell, f32)]| -> f32 {
        if let Some((
            comp_id,
            node_to_local,
            dists,
            ref single_alt_goal,
            ref hi_g,
            ref lo_g,
        )) = alt_ctx
        {
            if surface.component_id[node] != comp_id {
                return f32::INFINITY;
            }
            let local = node_to_local[node];
            if local == u32::MAX {
                return f32::INFINITY;
            }
            let eu = eval_euclidean_h(graph.nodes[node].cell, single_goal, goal_seeds);
            let du = &dists[local as usize];
            let ah = if let Some((ref dg, extra)) = *single_alt_goal {
                eval_alt_single(du, dg, extra)
            } else {
                eval_alt_h(du, hi_g, lo_g)
            };
            eu.max(ah)
        } else {
            eval_euclidean_h(graph.nodes[node].cell, single_goal, goal_seeds)
        }
    };

    let mut best = None::<(f32, usize)>;
    let consider_goal = |best: &mut Option<(f32, usize)>,
                         node: usize,
                         cost: f32,
                         verify: bool,
                         check: &mut dyn FnMut(SurfaceCell, SurfaceCell, u32) -> i32|
     -> Result<(), QueryError> {
        let cell_u32 = node_cells[node];
        if cell_u32 == u32::MAX {
            return Ok(());
        }
        let goal_dist = goals.distance(cell_u32 as usize);
        if goal_dist.is_finite() {
            let total = cost + goal_dist;
            if best.is_none_or(|(v, _)| total < v) {
                if verify {
                    let c = surface.cells[cell_u32 as usize];
                    checked(&mut |a, b, k| check(a, b, k), c, c, 3)?;
                }
                *best = Some((total, node));
            }
        }
        Ok(())
    };

    for i in 0..scratch.start_entries.len() {
        let (node, start_dist) = scratch.start_entries[i];
        if !scratch.goal_comps.contains(&surface.component_id[node]) {
            continue;
        }
        let h = eval_uni_h(node, &scratch.goal_seeds);
        if h.is_finite() && start_dist < scratch.dist(node) {
            scratch.set(node, start_dist, (u32::MAX, 0));
            consider_goal(&mut best, node, start_dist, false, check)?;
            scratch.queue.push(Reverse((
                OrderedF32(start_dist + h),
                OrderedF32(-start_dist),
                node as u32,
            )));
        }
    }
    if scratch.queue.is_empty() {
        return Ok(SparseOutcome::Exhausted);
    }

    let mut expanded_any = false;
    while let Some(Reverse((OrderedF32(bound), OrderedF32(neg_cost), current_u32))) =
        scratch.queue.pop()
    {
        let cost = -neg_cost;
        let current = current_u32 as usize;
        if cost > scratch.dist(current) + 1e-6 {
            continue;
        }
        if best.is_some_and(|(best, _)| bound >= best - prune_tol) {
            break;
        }
        budget.spend()?;
        expanded_any = true;
        let cell_u32 = node_cells[current];
        if cell_u32 == u32::MAX {
            continue;
        }
        let c = surface.cells[cell_u32 as usize];
        checked(check, c, c, 3)?;
        consider_goal(&mut best, current, cost, false, check)?;
        for &(next_u32, edge_and_rev) in links.neighbors(current) {
            let next = next_u32 as usize;
            let edge = (edge_and_rev & EDGE_MASK) as usize;
            let scale = if let Some((res, scale_fn)) = edge_cost_scale {
                *edge_scale_cache
                    .entry(edge)
                    .or_insert_with(|| sample_edge_cost_scale(graph, edge, res, scale_fn))
            } else {
                1.0
            };
            let next_cost = cost + graph.edges[edge].cost * scale;
            if next_cost + 1e-6 >= scratch.dist(next) {
                continue;
            }
            let next_bound = next_cost + eval_uni_h(next, &scratch.goal_seeds);
            if !next_bound.is_finite()
                || best.is_some_and(|(best, _)| next_bound >= best - prune_tol)
            {
                continue;
            }
            if check_sparse_edge(
                graph,
                surface,
                current,
                next,
                edge_and_rev,
                blocked_union,
                blocked_aabbs,
                &mut scratch.edge_admission,
                budget,
                check,
            )? {
                scratch.set(next, next_cost, (current_u32, edge_and_rev));
                consider_goal(&mut best, next, next_cost, true, check)?;
                scratch.queue.push(Reverse((
                    OrderedF32(next_bound),
                    OrderedF32(-next_cost),
                    next_u32,
                )));
            }
        }
    }
    let Some((_, finish)) = best else {
        return Ok(SparseOutcome::Exhausted);
    };
    if !expanded_any {
        budget.spend()?;
        let cell_u32 = node_cells[finish];
        if cell_u32 != u32::MAX {
            checked(
                check,
                surface.cells[cell_u32 as usize],
                surface.cells[cell_u32 as usize],
                3,
            )?;
        }
    }
    let mut node = finish;
    let mut segments = Vec::new();
    while scratch.is_seen(node) && scratch.states[node].prev_node != u32::MAX {
        let s = scratch.states[node];
        segments.push((s.prev_edge, node));
        node = s.prev_node as usize;
    }
    let mut route = Vec::new();
    for i in starts.path(node_cells[node] as usize) {
        push_cell_no_spur(&mut route, surface.cells[i]);
    }
    for (edge_and_rev, end_node) in segments.into_iter().rev() {
        let raw_corridor = graph.edge_corridor(&graph.edges[(edge_and_rev & EDGE_MASK) as usize]);
        let reverse = (edge_and_rev & REVERSE_BIT) != 0;
        let len = raw_corridor.len();
        for k in 0..len {
            push_cell_no_spur(&mut route, raw_corridor[if reverse { len - 1 - k } else { k }]);
        }
        push_cell_no_spur(&mut route, graph.nodes[end_node].cell);
    }
    for i in goals.path(node_cells[finish] as usize).into_iter().rev() {
        push_cell_no_spur(&mut route, surface.cells[i]);
    }
    Ok(SparseOutcome::Found(route))
}

#[allow(clippy::too_many_arguments)]
fn sparse_search(
    state: &PlannerState,
    surface: &Surface,
    starts: &Tree,
    goals: &Tree,
    budget: &mut Budget,
    blocked_aabbs: &[[i32; 6]],
    edge_cost_scale: EdgeCostScale<'_>,
    check: &mut impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
) -> Result<SparseOutcome, QueryError> {
    with_tls_scratch(&TLS_SPARSE_SCRATCH, SparseScratch::new, |scratch| {
        sparse_search_with_scratch(
            state, surface, starts, goals, budget, blocked_aabbs, edge_cost_scale, check, scratch,
        )
    })
}

#[allow(clippy::too_many_arguments)]
fn attach_tree(
    surface: &Surface,
    seeds: &[(usize, f32)],
    endpoint: SurfaceCell,
    narrow: bool,
    spacing: i32,
    full_radius: i32,
    reverse: bool,
    reuse: Option<Tree>,
    budget: &mut Budget,
    edge_cost_scale: EdgeCostScale<'_>,
    check: &mut impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
    admitted: &mut FastHashMap<u64, bool>,
) -> Result<Tree, QueryError> {
    if let Some(t) = reuse {
        return Ok(t);
    }
    let center = if narrow {
        (surface.cells[seeds[0].0], spacing.saturating_mul(2).saturating_add(1))
    } else {
        (endpoint, full_radius)
    };
    surface_search(
        surface, seeds, &[center], None, reverse, budget, edge_cost_scale, check, admitted,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn plan_budgeted_with_cost(
    state: &PlannerState,
    start: SurfaceCell,
    goal: SurfaceCell,
    max_snap_cells: i32,
    budget: &mut Budget,
    blocked_aabbs: &[[i32; 6]],
    edge_cost_scale: EdgeCostScale<'_>,
    stage: &mut QueryStage,
    mut check: impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
) -> Result<Vec<SurfaceCell>, QueryError> {
    checked(&mut check, start, goal, 3)?;
    let surface = state.query_surface();
    let mut starts = SnapCandidates::new(surface, start, max_snap_cells, false);
    let mut goals = SnapCandidates::new(surface, goal, max_snap_cells, true);
    let mut admitted: FastHashMap<u64, bool> = FastHashMap::default();
    // Anchor the lead at the nearest executable surface. Other entries are
    // needed only when that surface cannot reach the goal.
    let mut last_stage = QueryStage::EndpointAttach;
    let mut prev_start_tree: Option<Tree> = None;
    let mut prev_goal_tree: Option<Tree> = None;
    let mut retry_wide_attach = false;
    for all in [false, true] {
        if all && max_snap_cells <= 0 {
            *stage = last_stage;
            return Err(QueryError::Exhausted);
        }
        *stage = QueryStage::EndpointAttach;
        let start_added = starts.extend(surface, all, budget, &mut check)?;
        let goal_added = goals.extend(surface, all, budget, &mut check)?;
        if starts.seeds.is_empty() {
            *stage = QueryStage::StartAttach;
            return Err(QueryError::StartUnreachable);
        }
        if goals.seeds.is_empty() {
            *stage = QueryStage::GoalAttach;
            return Err(QueryError::GoalUnreachable);
        }
        if all && !start_added && !goal_added && !retry_wide_attach {
            *stage = last_stage;
            return Err(QueryError::Exhausted);
        }
        *stage = QueryStage::EdgeSearch;
        let radius = f64::from(max_snap_cells);
        if !all && start.dist_sq(goal) as f64 <= 4.0 * radius * radius {
            let tree = surface_search(
                surface,
                &starts.seeds,
                &[(start, max_snap_cells), (goal, max_snap_cells)],
                Some(&goals.seeds),
                false,
                budget,
                edge_cost_scale,
                &mut check,
                &mut admitted,
            )?;
            if let Some(route) = tree.route(surface, &goals.seeds) {
                return Ok(route);
            }
        }
        let spacing = surface.config.node_spacing_cells.max(1);
        let s_narrow = !all && starts.seeds.len() == 1 && spacing > 1;
        let g_narrow = !all && goals.seeds.len() == 1 && spacing > 1;
        let full_attach_radius = if state.artifact.graph.nodes.is_empty() || spacing <= 1 {
            max_snap_cells
        } else {
            max_snap_cells.saturating_add(spacing.saturating_mul(2))
        };
        let start_tree = attach_tree(
            surface,
            &starts.seeds,
            start,
            s_narrow,
            spacing,
            full_attach_radius,
            false,
            if all && !start_added { prev_start_tree.take() } else { None },
            budget,
            edge_cost_scale,
            &mut check,
            &mut admitted,
        )?;
        let goal_tree = attach_tree(
            surface,
            &goals.seeds,
            goal,
            g_narrow,
            spacing,
            full_attach_radius,
            true,
            if all && !goal_added { prev_goal_tree.take() } else { None },
            budget,
            edge_cost_scale,
            &mut check,
            &mut admitted,
        )?;
        let sparse_outcome = sparse_search(
            state,
            surface,
            &start_tree,
            &goal_tree,
            budget,
            blocked_aabbs,
            edge_cost_scale,
            &mut check,
        )?;
        if let SparseOutcome::Found(route) = sparse_outcome {
            return Ok(route);
        }
        let start_node = any_reached_node(&start_tree, surface);
        let goal_node = any_reached_node(&goal_tree, surface);
        last_stage = endpoint_failure_stage(start_node, goal_node);
        *stage = last_stage;
        let both_all_attached = surface.trusted_graph
            && all_seeds_reached_node(&start_tree, &starts.seeds, surface)
            && all_seeds_reached_node(&goal_tree, &goals.seeds, surface);
        if !all {
            if !s_narrow {
                prev_start_tree = Some(start_tree);
            }
            if !g_narrow {
                prev_goal_tree = Some(goal_tree);
            }
            retry_wide_attach =
                (s_narrow || g_narrow) && (!both_all_attached || !blocked_aabbs.is_empty());
        }
        // On a trusted prepared graph with all seeds attached, disjoint sparse components
        // (or an exhausted unblocked search) cannot be bridged by full-map surface_search.
        if both_all_attached
            && (matches!(sparse_outcome, SparseOutcome::Disjoint) || blocked_aabbs.is_empty())
        {
            continue;
        }
        // On large maps (> 200k surface cells), never flood the entire map or materialize
        // full-map lazy CSR; bound surface detour search around endpoints and blocked AABBs.
        let local_centers: Vec<(SurfaceCell, i32)>;
        let detour_centers: &[(SurfaceCell, i32)] = if surface.cells.len() > MAX_LAZY_CSR_CELLS {
            let pad = (surface.config.node_spacing_cells.max(1) * 4).max(max_snap_cells).max(16);
            local_centers = [(start, pad), (goal, pad)]
                .into_iter()
                .chain(blocked_aabbs.iter().map(|b| {
                    let half = |i: usize| (i64::from(b[i + 1]) - i64::from(b[i]) + 1) / 2;
                    let (hx, hy, hz) = (half(0), half(2), half(4));
                    let r = ((hx * hx + hy * hy + hz * hz) as f64).sqrt().ceil() as i32;
                    (SurfaceCell::new(b[0] / 2 + b[1] / 2, b[2] / 2 + b[3] / 2, b[4] / 2 + b[5] / 2), r.saturating_add(pad))
                }))
                .collect();
            &local_centers
        } else {
            &[]
        };
        let tree = surface_search(
            surface,
            &starts.seeds,
            detour_centers,
            Some(&goals.seeds),
            false,
            budget,
            edge_cost_scale,
            &mut check,
            &mut admitted,
        )?;
        if let Some(route) = tree.route(surface, &goals.seeds) {
            return Ok(route);
        }
    }
    Err(QueryError::Exhausted)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Edge, Node, SurfaceGraph};

    impl Surface {
        pub(crate) fn has_warm_landmarks(&self) -> bool {
            self.landmarks.is_some()
        }

        pub(crate) fn has_warm_stair_exempt(&self) -> bool {
            self.stair_exempt.get().is_some()
        }

        pub(crate) fn from_test_graph(
            surface: &crate::SurfaceMap,
            graph: &SurfaceGraph,
            config: GraphConfig,
        ) -> Self {
            let cells = crate::state::sorted_graph_cells(surface);
            let columns = Arc::new(ColumnGrid::from_sorted_indexed(&cells));
            let adjacency =
                adjacency::build_adjacency_with_columns_metric(&cells, &columns, config, None);
            let wall = nodes::wall_distances_grid_with_occupied(
                &cells,
                &adjacency,
                &columns,
                config.effective_max_step(),
                None,
                None,
            );
            let stair_exempt = nodes::compute_stair_exempt(
                &cells, &columns, &wall, config, 0.0, None, 0.0, 0.20,
            );
            Self::from_built(
                edges::BuiltGraphCache {
                    cells,
                    columns,
                    adjacency: Some(adjacency),
                    allowed_adjacency: None,
                    wall,
                    stair_exempt: Some(stair_exempt),
                    surface_z: None,
                    metric_step_limit_m: 0.0,
                    metric_wall_clearance_cells: 0.0,
                    check_flat_metric: false,
                    resolution: 0.20,
                },
                graph,
                config,
                false,
            )
        }

        pub(crate) fn has_materialized_adjacency(&self) -> bool {
            self.adjacency.get().is_some()
        }

        #[inline]
        pub(crate) fn checked_flat_metric_edges(&self) -> bool {
            self.check_flat_metric
        }

        #[inline]
        pub(crate) fn surface_z_for_cell(&self, cell: SurfaceCell) -> Option<f32> {
            let idx = self.columns.find_index(cell)?;
            self.surface_z.as_deref()?.get(idx).copied().filter(|v| v.is_finite())
        }
    }

    impl Tree {
        fn from_seeds(seeds_in: &[(usize, f32)]) -> Self {
            let mut entries = fast_map_with_capacity(seeds_in.len().max(4));
            let mut seeds = fast_set_with_capacity(seeds_in.len().max(4));
            for &(seed, cost) in seeds_in {
                entries.insert(seed, (cost, usize::MAX));
                seeds.insert(seed);
            }
            Self { entries, seeds }
        }
    }

    pub(crate) fn plan(
        state: &PlannerState,
        start: SurfaceCell,
        goal: SurfaceCell,
        max_snap_cells: i32,
        max_iterations: usize,
        check: impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
    ) -> Result<Vec<SurfaceCell>, QueryError> {
        plan_with_blocked(state, start, goal, max_snap_cells, max_iterations, &[], check)
    }

    pub(crate) fn plan_with_blocked(
        state: &PlannerState,
        start: SurfaceCell,
        goal: SurfaceCell,
        max_snap_cells: i32,
        max_iterations: usize,
        blocked_aabbs: &[[i32; 6]],
        check: impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
    ) -> Result<Vec<SurfaceCell>, QueryError> {
        let mut stage = QueryStage::None;
        plan_budgeted_with_cost(
            state,
            start,
            goal,
            max_snap_cells,
            &mut Budget { remaining: max_iterations },
            blocked_aabbs,
            None,
            &mut stage,
            check,
        )
    }

    fn state(cells: Vec<SurfaceCell>, graph: SurfaceGraph, config: GraphConfig) -> PlannerState {
        PlannerState::from_graph(cells, Vec::new(), graph, config)
    }

    #[test]
    fn farther_snap_can_reach_the_goal() {
        let cells = vec![
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(0, 2, 0),
            SurfaceCell::new(1, 2, 0),
            SurfaceCell::new(2, 2, 0),
            SurfaceCell::new(3, 2, 0),
        ];
        let state = state(cells, SurfaceGraph::default(), GraphConfig::default());
        let goal = SurfaceCell::new(3, 2, 0);
        let route = plan(
            &state,
            SurfaceCell::new(0, 0, 0),
            goal,
            2,
            100,
            |from, _, kind| i32::from(kind != 2 || from == goal),
        )
        .expect("reachable alternate snap");
        assert_eq!(route.first(), Some(&SurfaceCell::new(0, 2, 0)));
        assert_eq!(route.last(), Some(&SurfaceCell::new(3, 2, 0)));
    }

    #[test]
    fn nearest_entries_avoid_unneeded_connector_checks() {
        let cells = (0..20)
            .flat_map(|x| (0..20).map(move |y| SurfaceCell::new(x, y, 0)))
            .collect::<Vec<_>>();
        let state = state(cells, SurfaceGraph::default(), GraphConfig::default());
        let mut connectors = [0; 2];
        let mut segments = 0;
        let start = SurfaceCell::new(8, 10, 0);
        let goal = SurfaceCell::new(12, 10, 0);
        let route = plan(&state, start, goal, 24, 10000, |_, _, kind| {
            if kind == 1 || kind == 2 {
                connectors[(kind - 1) as usize] += 1;
            }
            if kind == 0 {
                segments += 1;
            }
            1
        })
        .expect("nearest entries reach the goal");
        assert_eq!(connectors, [1, 1]);
        assert!(segments < 40, "goal search expanded the surrounding plane");
        assert_eq!(route.first(), Some(&start));
        assert_eq!(route.last(), Some(&goal));
    }

    #[test]
    fn nearest_entry_keeps_the_selected_floor() {
        let cells = [0, 4]
            .into_iter()
            .flat_map(|z| (0..5).map(move |x| SurfaceCell::new(x, 0, z)))
            .collect::<Vec<_>>();
        let state = state(cells, SurfaceGraph::default(), GraphConfig::default());
        let route = plan(
            &state,
            SurfaceCell::new(0, 0, 4),
            SurfaceCell::new(4, 0, 4),
            4,
            100,
            |_, _, _| 1,
        )
        .expect("upper floor route");
        assert!(route.iter().all(|cell| cell.z == 4));
    }

    #[test]
    fn alternate_entry_can_cancel_the_query() {
        let start = SurfaceCell::new(0, 0, 0);
        let alternate = SurfaceCell::new(0, 2, 0);
        let goal = SurfaceCell::new(1, 2, 0);
        let state = state(
            vec![start, alternate, goal],
            SurfaceGraph::default(),
            GraphConfig::default(),
        );
        let result = plan(&state, start, goal, 2, 100, |from, to, kind| {
            if kind == 1 && to == alternate {
                -1
            } else {
                i32::from(kind != 2 || from == goal)
            }
        });
        assert_eq!(result, Err(QueryError::Cancelled));
    }

    #[test]
    fn surface_detour_can_leave_the_endpoint_windows() {
        let cells = vec![
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(-1, 0, 0),
            SurfaceCell::new(-2, 0, 0),
            SurfaceCell::new(-2, 1, 0),
            SurfaceCell::new(-2, 2, 0),
            SurfaceCell::new(-1, 2, 0),
            SurfaceCell::new(0, 2, 0),
            SurfaceCell::new(1, 2, 0),
            SurfaceCell::new(2, 2, 0),
            SurfaceCell::new(2, 1, 0),
            SurfaceCell::new(2, 0, 0),
        ];
        let state = state(
            cells.clone(),
            SurfaceGraph::default(),
            GraphConfig::default(),
        );
        let route = plan(
            &state,
            cells[0],
            *cells.last().unwrap(),
            1,
            100,
            |_, _, _| 1,
        )
        .expect("route around the closed end of the corridor");
        assert_eq!(route, cells);
    }

    fn make_graph(nodes: Vec<Node>, raw_edges: Vec<(u32, u32, f32, Vec<SurfaceCell>)>) -> SurfaceGraph {
        let mut edges = Vec::with_capacity(raw_edges.len());
        let mut corridor_pool = Vec::new();
        for (a, b, cost, corridor) in raw_edges {
            let offset = corridor_pool.len() as u32;
            let len = corridor.len() as u32;
            corridor_pool.extend(corridor);
            edges.push(Edge {
                a,
                b,
                cost,
                corridor_offset: offset,
                corridor_len: len,
            });
        }
        SurfaceGraph {
            nodes,
            edges,
            corridor_pool,
        }
    }

    fn sparse_search_opt(
        state: &PlannerState,
        surface: &Surface,
        starts: &Tree,
        goals: &Tree,
        budget: &mut Budget,
        blocked_aabbs: &[[i32; 6]],
        check: &mut impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
    ) -> Result<Option<Vec<SurfaceCell>>, QueryError> {
        match sparse_search(
            state,
            surface,
            starts,
            goals,
            budget,
            blocked_aabbs,
            None,
            check,
        )? {
            SparseOutcome::Found(route) => Ok(Some(route)),
            SparseOutcome::Disjoint | SparseOutcome::Exhausted => Ok(None),
        }
    }

    #[test]
    fn rejected_sparse_edge_uses_surface_detour() {
        let cells = (0..5)
            .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
            .collect::<Vec<_>>();
        let start = SurfaceCell::new(0, 1, 0);
        let goal = SurfaceCell::new(4, 1, 0);
        let graph = make_graph(
            vec![Node { id: 0, cell: start }, Node { id: 1, cell: goal }],
            vec![(
                0,
                1,
                4.0,
                (0..5).map(|x| SurfaceCell::new(x, 1, 0)).collect(),
            )],
        );
        let state = state(cells, graph, GraphConfig::default());
        let blocked = SurfaceCell::new(2, 1, 0);
        let blocked_aabbs = [[blocked.x, blocked.x, blocked.y, blocked.y, blocked.z, blocked.z]];
        let route = plan_with_blocked(&state, start, goal, 0, 200, &blocked_aabbs, |a, b, kind| {
            if kind == 3 {
                1
            } else {
                i32::from(a != blocked && b != blocked)
            }
        })
        .expect("surface detour");
        assert!(!route.contains(&blocked));
        assert_eq!(route.first(), Some(&start));
        assert_eq!(route.last(), Some(&goal));
        let next = plan(&state, start, goal, 0, 200, |_, _, _| 1).expect("fresh query");
        assert!(next.contains(&blocked));
    }

    fn sparse_fixture(direct_cost: f32) -> (PlannerState, Surface, Tree, Tree) {
        let start = SurfaceCell::new(0, 0, 0);
        let goal = SurfaceCell::new(2, 0, 0);
        let detour = SurfaceCell::new(0, 2, 0);
        let cells = (0..3)
            .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
            .collect();
        let graph = make_graph(
            vec![
                Node { id: 0, cell: start },
                Node { id: 1, cell: goal },
                Node {
                    id: 2,
                    cell: detour,
                },
            ],
            vec![
                (
                    0,
                    1,
                    direct_cost,
                    (0..3).map(|x| SurfaceCell::new(x, 0, 0)).collect(),
                ),
                (
                    0,
                    2,
                    2.0,
                    (0..3).map(|y| SurfaceCell::new(0, y, 0)).collect(),
                ),
                (
                    2,
                    1,
                    3.0,
                    vec![
                        detour,
                        SurfaceCell::new(1, 2, 0),
                        SurfaceCell::new(2, 2, 0),
                        SurfaceCell::new(2, 1, 0),
                        goal,
                    ],
                ),
            ],
        );
        let state = state(cells, graph, GraphConfig::default());
        let surface = Surface::from_test_graph(
            &state.artifact.surface,
            &state.artifact.graph,
            state.graph_config,
        );
        let endpoint = |cell| {
            let index = surface.columns.find_index(cell).unwrap();
            Tree::from_seeds(&[(index, 0.0)])
        };
        let starts = endpoint(start);
        let goals = endpoint(goal);
        (state, surface, starts, goals)
    }

    #[test]
    fn sparse_search_uses_declared_edge_costs() {
        let (state, surface, starts, goals) = sparse_fixture(10.0);
        let route = sparse_search_opt(
            &state,
            &surface,
            &starts,
            &goals,
            &mut Budget { remaining: 100 },
            &[],
            &mut |_, _, _| 1,
        )
        .unwrap()
        .expect("low-cost sparse detour");
        // The longer route costs 5.0. The direct corridor costs 10.0.
        assert!(route.contains(&SurfaceCell::new(0, 2, 0)));
    }

    #[test]
    fn sparse_route_reconstructs_imported_node_ids_in_both_directions() {
        let (mut state, _, starts, goals) = sparse_fixture(10.0);
        let graph = &mut state.artifact.graph;
        let ids = [91, 7, 305];
        for node in &mut graph.nodes {
            node.id = ids[node.id as usize];
        }
        for edge in &mut graph.edges {
            edge.a = ids[edge.a as usize];
            edge.b = ids[edge.b as usize];
        }
        let edge = &mut graph.edges[1];
        std::mem::swap(&mut edge.a, &mut edge.b);
        let start_off = edge.corridor_offset as usize;
        let end_off = start_off + edge.corridor_len as usize;
        graph.corridor_pool[start_off..end_off].reverse();
        graph.nodes.swap(0, 2);
        let surface = Surface::from_test_graph(
            &state.artifact.surface,
            &state.artifact.graph,
            state.graph_config,
        );
        let expected = vec![
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(0, 1, 0),
            SurfaceCell::new(0, 2, 0),
            SurfaceCell::new(1, 2, 0),
            SurfaceCell::new(2, 2, 0),
            SurfaceCell::new(2, 1, 0),
            SurfaceCell::new(2, 0, 0),
        ];
        for (starts, goals, expected) in [
            (&starts, &goals, expected.clone()),
            (&goals, &starts, expected.into_iter().rev().collect()),
        ] {
            let route = sparse_search_opt(
                &state,
                &surface,
                starts,
                goals,
                &mut Budget { remaining: 100 },
                &[],
                &mut |_, _, _| 1,
            )
            .unwrap()
            .unwrap();
            assert_eq!(route, expected);
        }
    }

    #[test]
    fn sparse_search_routes_around_rejected_edge() {
        let (state, surface, starts, goals) = sparse_fixture(2.0);
        let blocked = SurfaceCell::new(1, 0, 0);
        let blocked_aabbs = [[blocked.x, blocked.x, blocked.y, blocked.y, blocked.z, blocked.z]];
        let route = sparse_search_opt(
            &state,
            &surface,
            &starts,
            &goals,
            &mut Budget { remaining: 100 },
            &blocked_aabbs,
            &mut |a, b, kind| i32::from(kind == 3 || (a != blocked && b != blocked)),
        )
        .unwrap()
        .expect("detour after rejecting the cheapest corridor");
        assert!(route.contains(&SurfaceCell::new(0, 2, 0)));
        assert!(!route.contains(&blocked));
    }

    #[test]
    fn reverse_node_search_uses_the_query_budget_and_cancel() {
        let (state, surface, starts, goals) = sparse_fixture(10.0);
        assert_eq!(
            sparse_search_opt(
                &state,
                &surface,
                &starts,
                &goals,
                &mut Budget { remaining: 0 },
                &[],
                &mut |_, _, _| 1,
            ),
            Err(QueryError::Budget)
        );
        assert_eq!(
            sparse_search_opt(
                &state,
                &surface,
                &starts,
                &goals,
                &mut Budget { remaining: 100 },
                &[],
                &mut |_, _, _| -1,
            ),
            Err(QueryError::Cancelled)
        );
    }

    #[test]
    fn equal_cost_sparse_routes_keep_their_cost() {
        let side = 20;
        let cells = (0..side)
            .flat_map(|x| (0..side).map(move |y| SurfaceCell::new(x, y, 0)))
            .collect::<Vec<_>>();
        let nodes = cells
            .iter()
            .enumerate()
            .map(|(id, &cell)| Node {
                id: id as u32,
                cell,
            })
            .collect();
        let mut raw_edges = Vec::new();
        for x in 0..side {
            for y in 0..side {
                for (dx, dy) in [(1, 0), (0, 1)] {
                    if x + dx < side && y + dy < side {
                        raw_edges.push((
                            (x * side + y) as u32,
                            ((x + dx) * side + y + dy) as u32,
                            1.0,
                            vec![
                                SurfaceCell::new(x, y, 0),
                                SurfaceCell::new(x + dx, y + dy, 0),
                            ],
                        ));
                    }
                }
            }
        }
        let state = state(cells, make_graph(nodes, raw_edges), GraphConfig::default());
        let surface = Surface::from_test_graph(
            &state.artifact.surface,
            &state.artifact.graph,
            state.graph_config,
        );
        let endpoint = |cell| {
            let index = surface.columns.find_index(cell).unwrap();
            Tree::from_seeds(&[(index, 0.0)])
        };
        let starts = endpoint(SurfaceCell::new(0, 0, 0));
        let goals = endpoint(SurfaceCell::new(side - 1, side - 1, 0));
        let mut checks = 0;
        let route = sparse_search_opt(
            &state,
            &surface,
            &starts,
            &goals,
            &mut Budget { remaining: 5000 },
            &[],
            &mut |_, _, kind| {
                if kind == 0 {
                    checks += 1;
                }
                1
            },
        )
        .unwrap()
        .expect("equal-cost grid route");
        let cost = route
            .windows(2)
            .map(|pair| (pair[0].dist_sq(pair[1]) as f32).sqrt())
            .sum::<f32>();
        assert_eq!(cost, (2 * (side - 1)) as f32);
        eprintln!("equal-cost grid: cost={cost} checked_edges={checks}");
        assert!(checks < (side * side) as usize);
    }

    #[test]
    fn endpoint_searches_share_the_query_budget() {
        let cells = (0..8).map(|x| SurfaceCell::new(x, 0, 0)).collect();
        let state = state(cells, SurfaceGraph::default(), GraphConfig::default());
        let result = plan(
            &state,
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(7, 0, 0),
            0,
            2,
            |_, _, _| 1,
        );
        assert_eq!(result, Err(QueryError::Budget));
    }

    #[test]
    fn cancellation_is_distinct_from_exhaustion() {
        let cells = vec![SurfaceCell::new(0, 0, 0)];
        let state = state(cells, SurfaceGraph::default(), GraphConfig::default());
        let result = plan(
            &state,
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(0, 0, 0),
            0,
            20,
            |_, _, _| -1,
        );
        assert_eq!(result, Err(QueryError::Cancelled));
        let result = plan(
            &state,
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(0, 0, 0),
            0,
            20,
            |_, _, kind| i32::from(kind == 3),
        );
        assert_eq!(result, Err(QueryError::StartUnreachable));
    }

    #[test]
    fn endpoint_lead_in_obeys_the_graph_wall_distance() {
        let cells = (0..5)
            .flat_map(|x| (0..3).map(move |y| SurfaceCell::new(x, y, 0)))
            .collect::<Vec<_>>();
        let state = state(
            cells,
            SurfaceGraph::default(),
            GraphConfig {
                wall_clearance_cells: 1,
                ..GraphConfig::default()
            },
        );
        let result = plan(
            &state,
            SurfaceCell::new(0, 1, 0),
            SurfaceCell::new(4, 1, 0),
            0,
            100,
            |_, _, _| 1,
        );
        assert_eq!(result, Err(QueryError::StartUnreachable));
    }

    #[test]
    fn surface_detour_stops_after_reaching_its_goal() {
        let cells = (0..100).map(|x| SurfaceCell::new(x, 0, 0)).collect();
        let state = state(cells, SurfaceGraph::default(), GraphConfig::default());
        let result = plan(
            &state,
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(1, 0, 0),
            0,
            6,
            |_, _, _| 1,
        )
        .expect("goal reached inside budget");
        assert_eq!(
            result,
            vec![SurfaceCell::new(0, 0, 0), SurfaceCell::new(1, 0, 0)]
        );
    }

    #[test]
    #[ignore]
    fn bench_w6_toponav() {
        use std::hint::black_box;
        use std::time::Instant;
        use crate::ground_query::{query_ground, LtTopoGroundConfig};
        use crate::route_check::{LtTopoPoint, LtTopoPose};

        fn median_us<F: FnMut()>(warmup: usize, samples: usize, inner_iters: usize, mut f: F) -> f64 {
            for _ in 0..warmup {
                f();
            }
            let mut times = Vec::with_capacity(samples);
            for _ in 0..samples {
                let t0 = Instant::now();
                for _ in 0..inner_iters {
                    f();
                }
                times.push(t0.elapsed().as_secs_f64() * 1e6 / (inner_iters as f64));
            }
            times.sort_by(|a, b| a.total_cmp(b));
            times[samples / 2]
        }

        // Synthesize realistic 2-level indoor building: two 140x140 floors (z=0, z=10)
        // with rooms, pillars, and a connecting ramp (~38,000 standable surface cells).
        let mut occupied = Vec::with_capacity(50_000);
        for x in 0..140 {
            for y in 0..140 {
                let is_pillar = (x % 20 == 10 || x % 20 == 11) && (y % 20 == 10 || y % 20 == 11);
                let is_wall = (y == 70 && !(60..=75).contains(&x) && !(15..=25).contains(&x))
                    || (x == 70 && !(30..=42).contains(&y) && !(100..=115).contains(&y));
                if is_pillar || is_wall {
                    for z in 0..=4 {
                        occupied.push(SurfaceCell::new(x, y, z));
                    }
                    for z in 10..=14 {
                        occupied.push(SurfaceCell::new(x, y, z));
                    }
                } else {
                    occupied.push(SurfaceCell::new(x, y, 0));
                    if !(120..135).contains(&x) || !(5..25).contains(&y) {
                        occupied.push(SurfaceCell::new(x, y, 10));
                    }
                }
            }
        }
        // Connecting ramp from z=0 at y=5 to z=10 at y=25 along x=125..130
        for step in 0..=10 {
            let y0 = 5 + step * 2;
            for x in 124..=131 {
                occupied.push(SurfaceCell::new(x, y0, step));
                occupied.push(SurfaceCell::new(x, y0 + 1, step));
            }
        }

        let surf_cfg = crate::SurfaceConfig {
            clearance_cells: 3,
            closing_passes: 0,
            closing_radius_cells: 0.0,
        };
        let graph_cfg = GraphConfig {
            node_spacing_cells: 3,
            max_link_cells: 2,
            wall_clearance_cells: 1,
            wall_buffer_cells: 2,
            wall_buffer_weight: 0.25,
            step_penalty_weight: 0.5,
            max_slope: 0.8,
            max_step_cells: 1,
            horizontal_hop_cells: 1,
        };
        let pstate = PlannerState::from_occupied_test(occupied, surf_cfg, graph_cfg);
        let n_cells = pstate.artifact.surface.observed.len();
        let n_nodes = pstate.artifact.graph.nodes.len();
        let n_edges = pstate.artifact.graph.edges.len();

        let res = 0.20;
        let start = LtTopoPose {
            point: LtTopoPoint { x: 5.0 * res, y: 5.0 * res, z: 1.0 * res },
            yaw: 0.0,
            has_yaw: 0,
        };
        let goal_same = LtTopoPose {
            point: LtTopoPoint { x: 132.0 * res, y: 132.0 * res, z: 1.0 * res },
            yaw: 0.0,
            has_yaw: 0,
        };
        let goal_upper = LtTopoPose {
            point: LtTopoPoint { x: 22.0 * res, y: 122.0 * res, z: 11.0 * res },
            yaw: 0.0,
            has_yaw: 0,
        };

        let cfg_raw = LtTopoGroundConfig {
            resolution: res,
            smooth: 0,
            ..LtTopoGroundConfig::default()
        };
        let cfg_smooth = LtTopoGroundConfig {
            resolution: res,
            smooth: 1,
            ..LtTopoGroundConfig::default()
        };

        // Prime lazy Surface + Index
        let r0 = query_ground(&pstate, start, goal_same, cfg_raw, &[], || false).unwrap();
        assert!(r0.len() > 10);
        let r1 = query_ground(&pstate, start, goal_upper, cfg_raw, &[], || false).unwrap();
        assert!(r1.len() > 10);

        let astar_same_us = median_us(5, 7, 50, || {
            let route = query_ground(&pstate, black_box(start), black_box(goal_same), cfg_raw, &[], || false).unwrap();
            black_box(route.len());
        });
        let astar_multi_us = median_us(5, 7, 50, || {
            let route = query_ground(&pstate, black_box(start), black_box(goal_upper), cfg_raw, &[], || false).unwrap();
            black_box(route.len());
        });
        let smooth_same_us = median_us(3, 7, 10, || {
            let route = query_ground(&pstate, black_box(start), black_box(goal_same), cfg_smooth, &[], || false).unwrap();
            black_box(route.len());
        });

        // Also benchmark full dense surface_search fallback directly
        let surface = pstate.query_surface.get().unwrap();
        let sc = SurfaceCell::new(5, 5, 0);
        let gc = SurfaceCell::new(132, 132, 0);
        let si = surface.columns.find_index(sc).unwrap();
        let gi = surface.columns.find_index(gc).unwrap();
        let goal_seeds = [(gi, 0.0_f32)];
        let dense_astar_us = median_us(2, 7, 5, || {
            let mut budget = Budget { remaining: 200_000 };
            let mut admitted: FastHashMap<u64, bool> = fast_map_with_capacity(256);
            let tree = surface_search(
                surface,
                &[(si, 0.0)],
                &[],
                Some(&goal_seeds),
                false,
                &mut budget,
                None,
                &mut |_, _, _| 1,
                &mut admitted,
            )
            .unwrap();
            black_box(tree.distance(gi));
        });

        println!(
            "[W6_BENCH toponav] cells={n_cells} nodes={n_nodes} edges={n_edges} | sparse_astar_1floor={astar_same_us:.1}us | sparse_astar_2floor={astar_multi_us:.1}us | ground_query_smoothed={smooth_same_us:.1}us | dense_surface_astar={dense_astar_us:.1}us"
        );
    }

    // Forward Euclidean A* produces exact optimal costs (matching goal-less Dijkstra)
    // across walled multi-room maps AND obeys asymmetric directed `check(u, v, 0)` callbacks.
    #[test]
    fn surface_astar_exact_optimality_and_asymmetric_callback() {
        let mut cells = Vec::new();
        for x in 0..32 {
            for y in 0..32 {
                if (x == 15 && !(y == 6 || y == 25)) || (y == 16 && !(x == 6 || x == 25)) {
                    continue;
                }
                cells.push(SurfaceCell::new(x, y, 0));
            }
        }
        let cfg = GraphConfig {
            node_spacing_cells: 4,
            wall_clearance_cells: 0,
            wall_buffer_cells: 2,
            wall_buffer_weight: 0.25,
            ..GraphConfig::default()
        };
        let (graph, cache) = edges::build_graph_with_cache(&cells, cfg, &[]);
        let surface = Surface::from_built(cache, &graph, cfg, true);
        assert!(surface.cells.len() >= 512);

        let pairs = [
            (SurfaceCell::new(2, 2, 0), SurfaceCell::new(29, 29, 0)),
            (SurfaceCell::new(2, 29, 0), SurfaceCell::new(29, 2, 0)),
            (SurfaceCell::new(4, 10, 0), SurfaceCell::new(28, 22, 0)),
        ];
        // Reference exact Dijkstra (goals=None) vs Bidirectional ALT (single goal) with asymmetric
        // one-way gate at x=15, y=6 (only x: 14->16 allowed, blocking reverse unless directed check is right).
        let asym_check = |a: SurfaceCell, b: SurfaceCell, kind: u32| -> i32 {
            if kind == 0 && a.y == 6 && a.x == 15 && b.x == 14 {
                return 0; // block westbound through lower door; eastbound 14->15->16 remains open
            }
            if kind == 0 && a.y == 25 && a.x == 14 && b.x == 15 {
                return 0; // block eastbound through upper door
            }
            1
        };
        for &(sc, gc) in &pairs {
            let si = surface.columns.find_index(sc).unwrap();
            let gi = surface.columns.find_index(gc).unwrap();
            let mut b_ref = Budget { remaining: 200_000 };
            let mut adm_ref = fast_map_with_capacity(64);
            let t_ref = surface_search(
                &surface,
                &[(si, 0.0)],
                &[],
                None,
                false,
                &mut b_ref,
                None,
                &mut |a, b, k| asym_check(a, b, k),
                &mut adm_ref,
            )
            .unwrap();
            let mut b_alt = Budget { remaining: 200_000 };
            let mut adm_alt = fast_map_with_capacity(64);
            let t_alt = surface_search(
                &surface,
                &[(si, 0.0)],
                &[],
                Some(&[(gi, 0.0)]),
                false,
                &mut b_alt,
                None,
                &mut |a, b, k| asym_check(a, b, k),
                &mut adm_alt,
            )
            .unwrap();
            let d_ref = t_ref.distance(gi);
            let d_alt = t_alt.distance(gi);
            assert!(
                (d_ref - d_alt).abs() <= 2e-3,
                "bidi ALT cost mismatch for {sc:?}->{gc:?}: ref={d_ref} vs alt={d_alt}"
            );
            let route = t_alt.route(&surface, &[(gi, 0.0)]).unwrap();
            assert_eq!(route.first().copied(), Some(sc));
            assert_eq!(route.last().copied(), Some(gc));
            for w in route.windows(2) {
                assert_eq!(
                    asym_check(w[0], w[1], 0),
                    1,
                    "bidi ALT violated asymmetric edge check {:?}->{:?}",
                    w[0],
                    w[1]
                );
            }
        }
    }

    // Forward Euclidean A* applies `edge_cost_scale`, matching exact Dijkstra cost
    // and detouring around high-cost semantic zones.
    #[test]
    fn surface_astar_respects_edge_cost_scale() {
        let mut cells = Vec::new();
        for x in 0..32 {
            for y in 0..32 {
                cells.push(SurfaceCell::new(x, y, 0));
            }
        }
        let cfg = GraphConfig {
            node_spacing_cells: 4,
            wall_clearance_cells: 0,
            ..GraphConfig::default()
        };
        let (graph, cache) = edges::build_graph_with_cache(&cells, cfg, &[]);
        let surface = Surface::from_built(cache, &graph, cfg, true);
        let res = 0.20;
        let si = surface.columns.find_index(SurfaceCell::new(4, 16, 0)).unwrap();
        let gi = surface.columns.find_index(SurfaceCell::new(28, 16, 0)).unwrap();
        let puddle = |pt: [f64; 3]| -> f32 {
            if (2.4..=4.0).contains(&pt[0]) && (2.4..=4.0).contains(&pt[1]) {
                20.0
            } else {
                1.0
            }
        };
        let scale: EdgeCostScale<'_> = Some((res, &puddle));

        let mut b_ref = Budget { remaining: 200_000 };
        let mut adm_ref = fast_map_with_capacity(64);
        let t_ref = surface_search(
            &surface,
            &[(si, 0.0)],
            &[],
            None,
            false,
            &mut b_ref,
            scale,
            &mut |_, _, _| 1,
            &mut adm_ref,
        )
        .unwrap();
        let mut b_alt = Budget { remaining: 200_000 };
        let mut adm_alt = fast_map_with_capacity(64);
        let t_alt = surface_search(
            &surface,
            &[(si, 0.0)],
            &[],
            Some(&[(gi, 0.0)]),
            false,
            &mut b_alt,
            scale,
            &mut |_, _, _| 1,
            &mut adm_alt,
        )
        .unwrap();
        let d_ref = t_ref.distance(gi);
        let d_alt = t_alt.distance(gi);
        assert!(
            (d_ref - d_alt).abs() <= 2e-3,
            "bidi ALT dropped semantic edge_cost_scale: ref={d_ref} vs alt={d_alt}"
        );
        let route = t_alt.route(&surface, &[(gi, 0.0)]).unwrap();
        assert!(
            route.iter().any(|c| (c.y - 16).abs() >= 3),
            "bidi ALT must detour around high-cost semantic zone"
        );
    }

    // Surface::cost passes metric surface_z so sub-4 cm voxel-boundary jitter avoids step penalty.
    #[test]
    fn surface_cost_ignores_jitter() {
        let cells = vec![
            SurfaceCell::new(0, 0, -1),
            SurfaceCell::new(1, 0, 0),
            SurfaceCell::new(2, 0, 1),
        ];
        let surface_z = vec![0.09_f32, 0.11, 0.26];
        let cfg = GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 2,
            step_penalty_weight: 4.0,
            ..GraphConfig::default()
        };
        let (graph, cache) = edges::build_graph_with_cache_occupied_metric_cols(
            cells,
            Some(surface_z),
            0.28,
            0.0,
            0.20,
            cfg,
            &[],
            None,
            None,
            None,
            None,
        );
        let surface = Surface::from_built(cache, &graph, cfg, true);
        assert!(
            (surface.cost(0, 1, 1.0) - 1.0).abs() < 1e-6,
            "2 cm jitter across cz=-1 -> cz=0 must not trigger floor-change penalty"
        );
        assert!(
            surface.cost(1, 2, 1.0) > 3.5,
            "15 cm real step must retain step_penalty_weight"
        );
    }

    // Reference exact forward Dijkstra over the sparse node graph for parity assertions.
    fn reference_sparse_dijkstra(
        graph: &SurfaceGraph,
        surface: &Surface,
        start_nodes: &[(usize, f32)],
        goal_nodes: &[(usize, f32)],
        mut allow_fwd: impl FnMut(SurfaceCell, SurfaceCell) -> bool,
    ) -> f32 {
        let n = graph.nodes.len();
        let mut dist = vec![f32::INFINITY; n];
        let mut heap = BinaryHeap::<Reverse<(OrderedF32, usize)>>::new();
        for &(u, d) in start_nodes {
            if d < dist[u] {
                dist[u] = d;
                heap.push(Reverse((OrderedF32(d), u)));
            }
        }
        while let Some(Reverse((OrderedF32(d), u))) = heap.pop() {
            if d > dist[u] + 1e-6 {
                continue;
            }
            for &(v_u32, edge_and_rev) in surface.node_links.neighbors(u) {
                let v = v_u32 as usize;
                let edge = (edge_and_rev & EDGE_MASK) as usize;
                let nd = d + graph.edges[edge].cost;
                if nd + 1e-6 >= dist[v] {
                    continue;
                }
                let reverse = (edge_and_rev & REVERSE_BIT) != 0;
                let raw = graph.edge_corridor(&graph.edges[edge]);
                let ok = if reverse {
                    raw.windows(2).rev().all(|p| allow_fwd(p[1], p[0]))
                } else {
                    raw.windows(2).all(|p| allow_fwd(p[0], p[1]))
                };
                if ok {
                    dist[v] = nd;
                    heap.push(Reverse((OrderedF32(nd), v)));
                }
            }
        }
        goal_nodes
            .iter()
            .map(|&(g, extra)| dist[g] + extra)
            .fold(f32::INFINITY, f32::min)
    }

    fn route_graph_cost(graph: &SurfaceGraph, surface: &Surface, route: &[SurfaceCell]) -> f32 {
        let mut total = 0.0_f32;
        for pair in route.windows(2) {
            let u = surface.cell_to_node[surface.columns.find_index(pair[0]).unwrap()] as usize;
            let v = surface.cell_to_node[surface.columns.find_index(pair[1]).unwrap()] as usize;
            let best_w = surface
                .node_links
                .neighbors(u)
                .iter()
                .filter(|&&(nb, _)| nb as usize == v)
                .map(|&(_, er)| graph.edges[(er & EDGE_MASK) as usize].cost)
                .fold(f32::INFINITY, f32::min);
            total += best_w;
        }
        total
    }

    // Bidirectional NBA* (< 4096 nodes) must evaluate blocked callbacks strictly in forward
    // travel order and match exact forward Dijkstra on asymmetric one-way obstacles.
    #[test]
    fn nba_matches_dijkstra_directed() {
        let mut cells = Vec::new();
        for x in 0..16 {
            for y in 0..16 {
                cells.push(SurfaceCell::new(x, y, 0));
            }
        }
        let cfg = GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 1,
            wall_clearance_cells: 0,
            ..GraphConfig::default()
        };
        let state = PlannerState::from_occupied_test(cells, crate::SurfaceConfig::default(), cfg);
        let surface = state.query_surface();
        assert!(state.artifact.graph.nodes.len() < ALT_MIN_COMP_NODES);

        let start = SurfaceCell::new(2, 2, 0);
        let goal = SurfaceCell::new(13, 2, 0);
        let si = surface.columns.find_index(start).unwrap();
        let gi = surface.columns.find_index(goal).unwrap();
        let sn = surface.cell_to_node[si] as usize;
        let gn = surface.cell_to_node[gi] as usize;

        // Asymmetric one-way barrier: blocks forward x=7 -> x=8 for y <= 11, permits reverse.
        let blocked = [[7, 8, 0, 11, 0, 0]];
        let allow_fwd = |a: SurfaceCell, b: SurfaceCell| !(a.x == 7 && b.x == 8 && a.y <= 11);
        let expected = reference_sparse_dijkstra(
            &state.artifact.graph,
            surface,
            &[(sn, 0.0)],
            &[(gn, 0.0)],
            allow_fwd,
        );
        let starts = Tree::from_seeds(&[(si, 0.0)]);
        let goals = Tree::from_seeds(&[(gi, 0.0)]);
        let outcome = sparse_search(
            &state,
            surface,
            &starts,
            &goals,
            &mut Budget { remaining: 50_000 },
            &blocked,
            None,
            &mut |a, b, kind| i32::from(kind != 0 || allow_fwd(a, b)),
        )
        .unwrap();
        let SparseOutcome::Found(route) = outcome else {
            panic!("expected Bidirectional NBA* route around asymmetric barrier");
        };
        assert!(
            route.windows(2).all(|w| allow_fwd(w[0], w[1])),
            "Bidirectional NBA* violated asymmetric forward-only barrier"
        );
        let got = route_graph_cost(&state.artifact.graph, surface, &route);
        assert!(
            (got - expected).abs() < 1e-3,
            "Bidirectional NBA* cost {got} != reference Dijkstra {expected}"
        );
    }

    // 16-landmark ALT + 4-ary heap A* (>= 4096 nodes) must match exact Dijkstra cost across
    // building detours for both single-seed and multi-seed endpoints.
    #[test]
    fn alt_matches_dijkstra_large() {
        let mut cells = Vec::with_capacity(70 * 70);
        for x in 0..70 {
            for y in 0..70 {
                // U-shaped building obstacle forcing a long non-Euclidean detour.
                let wall = (x == 35 && (10..=58).contains(&y))
                    || (y == 10 && (20..=35).contains(&x))
                    || (y == 58 && (20..=35).contains(&x));
                if !wall {
                    cells.push(SurfaceCell::new(x, y, 0));
                }
            }
        }
        let cfg = GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 1,
            wall_clearance_cells: 0,
            ..GraphConfig::default()
        };
        let state = PlannerState::from_occupied_test(cells, crate::SurfaceConfig::default(), cfg);
        let surface = state.query_surface();
        assert!(state.artifact.graph.nodes.len() >= ALT_MIN_COMP_NODES);

        let s1 = surface.columns.find_index(SurfaceCell::new(28, 34, 0)).unwrap();
        let g1 = surface.columns.find_index(SurfaceCell::new(45, 34, 0)).unwrap();
        let g2 = surface.columns.find_index(SurfaceCell::new(45, 50, 0)).unwrap();
        let sn1 = surface.cell_to_node[s1] as usize;
        let gn1 = surface.cell_to_node[g1] as usize;
        let gn2 = surface.cell_to_node[g2] as usize;

        for (label, g_seeds, g_nodes) in [
            ("single", vec![(g1, 0.0_f32)], vec![(gn1, 0.0_f32)]),
            (
                "multi",
                vec![(g1, 3.0_f32), (g2, 0.5_f32)],
                vec![(gn1, 3.0_f32), (gn2, 0.5_f32)],
            ),
        ] {
            let expected = reference_sparse_dijkstra(
                &state.artifact.graph,
                surface,
                &[(sn1, 0.0)],
                &g_nodes,
                |_, _| true,
            );
            let starts = Tree::from_seeds(&[(s1, 0.0)]);
            let goals = Tree::from_seeds(&g_seeds);
            let outcome = sparse_search(
                &state,
                surface,
                &starts,
                &goals,
                &mut Budget { remaining: 200_000 },
                &[],
                None,
                &mut |_, _, _| 1,
            )
            .unwrap();
            let SparseOutcome::Found(route) = outcome else {
                panic!("expected ALT route for {label} target");
            };
            let end_ci = surface.columns.find_index(*route.last().unwrap()).unwrap();
            let extra = g_seeds
                .iter()
                .find(|&&(ci, _)| ci == end_ci)
                .map_or(0.0, |&(_, e)| e);
            let got = route_graph_cost(&state.artifact.graph, surface, &route) + extra;
            assert!(
                (got - expected).abs() < 1e-3,
                "ALT {label} cost {got} != reference Dijkstra {expected}"
            );
        }
        assert!(
            surface.landmarks.is_some(),
            "large metric component must materialize in-memory ALT landmarks"
        );
    }

    // When pass 1 attaches both endpoints and searches without finding a route, pass 2
    // with no new candidates must preserve QueryStage::EdgeSearch (not EndpointAttach).
    #[test]
    fn pass2_empty_keeps_edge_search() {
        let mut cells = Vec::new();
        for x in 0..=4 {
            for y in 0..=4 {
                cells.push(SurfaceCell::new(x, y, 0));
                cells.push(SurfaceCell::new(x + 20, y, 0));
            }
        }
        let cfg = GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 1,
            wall_clearance_cells: 0,
            ..GraphConfig::default()
        };
        let state = PlannerState::from_occupied_test(cells, crate::SurfaceConfig::default(), cfg);
        let mut stage = QueryStage::None;
        let mut budget = Budget { remaining: 50_000 };
        let err = plan_budgeted_with_cost(
            &state,
            SurfaceCell::new(2, 2, 0),
            SurfaceCell::new(22, 2, 0),
            2,
            &mut budget,
            &[],
            None,
            &mut stage,
            // Admit only exact start/goal cells so pass 2 adds zero new candidates.
            |a, b, kind| match kind {
                1 => i32::from(b == SurfaceCell::new(2, 2, 0)),
                2 => i32::from(a == SurfaceCell::new(22, 2, 0)),
                _ => 1,
            },
        )
        .expect_err("disconnected islands must exhaust search");
        assert_eq!(err, QueryError::Exhausted);
        assert_eq!(
            stage,
            QueryStage::EdgeSearch,
            "pass 2 with no new candidates must preserve EdgeSearch stage"
        );
    }

    #[test]
    fn endpoint_failure_stage_distinguishes_attach_sides() {
        assert_eq!(
            endpoint_failure_stage(false, false),
            QueryStage::EndpointAttach
        );
        assert_eq!(
            endpoint_failure_stage(false, true),
            QueryStage::StartAttach
        );
        assert_eq!(
            endpoint_failure_stage(true, false),
            QueryStage::GoalAttach
        );
        assert_eq!(
            endpoint_failure_stage(true, true),
            QueryStage::EdgeSearch
        );
    }

    #[test]
    fn spur_cancel_eliminates_180_backtracks() {
        let mut route = Vec::new();
        for c in [
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(1, 0, 0),
            SurfaceCell::new(2, 0, 0),
            SurfaceCell::new(2, 1, 0),
            SurfaceCell::new(2, 2, 0),
            SurfaceCell::new(2, 1, 0),
            SurfaceCell::new(2, 0, 0),
            SurfaceCell::new(3, 0, 0),
        ] {
            push_cell_no_spur(&mut route, c);
        }
        assert_eq!(
            route,
            vec![
                SurfaceCell::new(0, 0, 0),
                SurfaceCell::new(1, 0, 0),
                SurfaceCell::new(2, 0, 0),
                SurfaceCell::new(3, 0, 0),
            ]
        );
    }

    // Diagonal pinch between (4,4) and (5,5) across wall==0 corners (5,4)/(4,5):
    // surface_search_with_scratch must reject the grazing hop just like the sparse graph.
    #[test]
    fn surface_search_respects_hop_wall() {
        let mut cells = Vec::new();
        for x in 0..=9 {
            for y in 0..=9 {
                if (x <= 4 && y >= 6) || (x >= 5 && y <= 3) {
                    continue;
                }
                cells.push(SurfaceCell::new(x, y, 0));
            }
        }
        let cfg = GraphConfig {
            node_spacing_cells: 1,
            max_link_cells: 1,
            wall_clearance_cells: 0,
            horizontal_hop_cells: 1,
            ..GraphConfig::default()
        };
        let (graph, cache) = edges::build_graph_with_cache_occupied_metric_cols(
            cells,
            None,
            0.0,
            0.20,
            0.20,
            cfg,
            &[],
            None,
            None,
            None,
            None,
        );
        let surface = Surface::from_built(cache, &graph, cfg, true);
        let a = SurfaceCell::new(4, 4, 0);
        let b = SurfaceCell::new(5, 5, 0);
        let ai = surface.columns.find_index(a).unwrap();
        let bi = surface.columns.find_index(b).unwrap();
        let c1i = surface.columns.find_index(SurfaceCell::new(5, 4, 0)).unwrap();
        let c2i = surface.columns.find_index(SurfaceCell::new(4, 5, 0)).unwrap();
        assert!(surface.allowed(ai) && surface.allowed(bi));
        assert_eq!(surface.wall_at(c1i), 0.0);
        assert_eq!(surface.wall_at(c2i), 0.0);
        assert!(surface.adjacency().has_edge(ai, bi as u32));
        let na = surface.cell_to_node[ai] as usize;
        let nb = surface.cell_to_node[bi] as usize;
        assert_ne!(surface.component_id[na], surface.component_id[nb]);

        let mut budget = Budget { remaining: 10_000 };
        let mut admitted = fast_map_with_capacity(64);
        let mut scratch = SurfaceQueueScratch::new();
        let blocked_tree = surface_search_with_scratch(
            &surface,
            &[(ai, 0.0)],
            &[],
            Some(&[(bi, 0.0)]),
            false,
            &mut budget,
            None,
            &mut |_, _, _| 1,
            &mut admitted,
            &mut scratch,
        )
        .unwrap();
        assert!(
            blocked_tree.route(&surface, &[(bi, 0.0)]).is_none(),
            "surface_search_with_scratch must reject diagonal corner grazing across wall==0"
        );

        let oi = surface.columns.find_index(SurfaceCell::new(1, 1, 0)).unwrap();
        let di = surface.columns.find_index(SurfaceCell::new(2, 2, 0)).unwrap();
        let open_tree = surface_search_with_scratch(
            &surface,
            &[(oi, 0.0)],
            &[],
            Some(&[(di, 0.0)]),
            false,
            &mut budget,
            None,
            &mut |_, _, _| 1,
            &mut admitted,
            &mut scratch,
        )
        .unwrap();
        assert_eq!(
            open_tree.route(&surface, &[(di, 0.0)]),
            Some(vec![SurfaceCell::new(1, 1, 0), SurfaceCell::new(2, 2, 0)])
        );
    }
}

#[cfg(test)]
pub(crate) use tests::plan_with_blocked;
