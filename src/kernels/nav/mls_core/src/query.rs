use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::sync::{Arc, OnceLock};

use crate::adjacency::{self, AdjacencySpec, CsrAdjacency, MetricStep};
use crate::fast_grid::{
    fast_map_with_capacity, fast_set_with_capacity, ColumnGrid, FastHashMap, FastHashSet,
    OrderedF32,
};
use crate::{edges, nodes, Edge, GraphConfig, PlannerState, SurfaceCell, SurfaceGraph};

type AStarQueue = BinaryHeap<Reverse<(OrderedF32, OrderedF32, u32)>>;

/// Cache-friendly 4-ary min-heap for A* `(f_bound, g_cost, node_u32)` entries:
/// lower `f_bound` first, breaking ties by higher `g_cost` then lower `node_u32`.
struct DaryHeap4 {
    data: Vec<(f32, f32, u32)>,
}

impl DaryHeap4 {
    fn new() -> Self {
        Self { data: Vec::new() }
    }

    #[inline(always)]
    fn better(a: (f32, f32, u32), b: (f32, f32, u32)) -> bool {
        a.0 < b.0 || (a.0 == b.0 && (a.1 > b.1 || (a.1 == b.1 && a.2 < b.2)))
    }

    #[inline(always)]
    fn clear(&mut self) {
        self.data.clear();
    }

    #[inline(always)]
    fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    #[inline]
    fn push(&mut self, bound: f32, cost: f32, node: u32) {
        let item = (bound, cost, node);
        let mut idx = self.data.len();
        self.data.push(item);
        while idx > 0 {
            let parent = (idx - 1) >> 2;
            let p_item = self.data[parent];
            if Self::better(item, p_item) {
                self.data[idx] = p_item;
                idx = parent;
            } else {
                break;
            }
        }
        self.data[idx] = item;
    }

    #[inline]
    fn pop(&mut self) -> Option<(f32, f32, u32)> {
        let len = self.data.len();
        if len == 0 {
            return None;
        }
        let top = self.data[0];
        let last = self.data.pop().unwrap();
        let n = len - 1;
        if n > 0 {
            let mut idx = 0usize;
            loop {
                let c0 = (idx << 2) + 1;
                if c0 >= n {
                    break;
                }
                let end = (c0 + 4).min(n);
                let mut best = c0;
                let mut best_item = self.data[c0];
                let mut c = c0 + 1;
                while c < end {
                    let cand = self.data[c];
                    if Self::better(cand, best_item) {
                        best = c;
                        best_item = cand;
                    }
                    c += 1;
                }
                if Self::better(best_item, last) {
                    self.data[idx] = best_item;
                    idx = best;
                } else {
                    break;
                }
            }
            self.data[idx] = last;
        }
        Some(top)
    }
}

const REVERSE_BIT: u32 = 1u32 << 31;
pub(crate) const EDGE_MASK: u32 = !REVERSE_BIT;
const MAX_DENSE_ID_RATIO: usize = 8;
const MAX_DENSE_ID_SLACK: usize = 65_536;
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

#[derive(Clone, Copy)]
struct EdgeInspection {
    aabb: [i32; 6],
    unit_edge: bool,
    corridor_matches: bool,
    metric_ok: bool,
}

fn inspect_edge(
    edge: &Edge,
    a_cell: SurfaceCell,
    b_cell: SurfaceCell,
    corridor: &[SurfaceCell],
) -> EdgeInspection {
    let unit_edge = corridor.len() == 2;
    let corridor_matches =
        corridor.len() >= 2 && corridor[0] == a_cell && corridor[corridor.len() - 1] == b_cell;
    let d = (squared_distance(a_cell, b_cell) as f32).sqrt();
    let metric_ok = edge.cost.is_finite() && edge.cost + 2e-6 * d.max(1.0) >= d;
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
    EdgeInspection {
        aabb: [min_x, max_x, min_y, max_y, min_z, max_z],
        unit_edge,
        corridor_matches,
        metric_ok,
    }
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

/// Compact 32-bit monotonic radix min-heap for fast `u32` landmark Dijkstras.
struct RadixHeapU32 {
    buckets: [Vec<(u32, u32)>; 33],
    non_empty: u64,
    last: u32,
    len: usize,
}

impl RadixHeapU32 {
    fn new() -> Self {
        Self {
            buckets: std::array::from_fn(|_| Vec::new()),
            non_empty: 0,
            last: 0,
            len: 0,
        }
    }

    fn reset(&mut self) {
        for b in &mut self.buckets {
            b.clear();
        }
        self.non_empty = 0;
        self.last = 0;
        self.len = 0;
    }

    #[inline(always)]
    fn bucket_of(key: u32, last: u32) -> usize {
        let diff = key ^ last;
        if diff == 0 {
            0
        } else {
            (32 - diff.leading_zeros()) as usize
        }
    }

    #[inline(always)]
    fn push(&mut self, key: u32, node: u32) {
        let k = key.max(self.last);
        let b = Self::bucket_of(k, self.last);
        self.buckets[b].push((k, node));
        self.non_empty |= 1u64 << b;
        self.len += 1;
    }

    #[cold]
    #[inline(never)]
    fn pull_next(&mut self) -> (u32, u32) {
        let bi = (self.non_empty >> 1).trailing_zeros() as usize + 1;
        self.non_empty &= !(1u64 << bi);
        if self.buckets[bi].len() == 1 {
            let entry = self.buckets[bi].pop().unwrap();
            self.last = entry.0;
            return entry;
        }
        let mut new_min = u32::MAX;
        for &(k, _) in &self.buckets[bi] {
            if k < new_min {
                new_min = k;
            }
        }
        self.last = new_min;
        let mut pulled = std::mem::take(&mut self.buckets[bi]);
        let mut mask = self.non_empty;
        for (k, n) in pulled.drain(..) {
            let nb = Self::bucket_of(k, new_min);
            self.buckets[nb].push((k, n));
            mask |= 1u64 << nb;
        }
        self.buckets[bi] = pulled;
        let entry = self.buckets[0].pop().unwrap();
        if self.buckets[0].is_empty() {
            mask &= !1u64;
        }
        self.non_empty = mask;
        entry
    }

    #[inline(always)]
    fn pop(&mut self) -> Option<(u32, u32)> {
        if self.len == 0 {
            return None;
        }
        self.len -= 1;
        if let Some(e) = self.buckets[0].pop() {
            if self.buckets[0].is_empty() {
                self.non_empty &= !1u64;
            }
            Some(e)
        } else {
            Some(self.pull_next())
        }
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
        heap: &mut RadixHeapU32,
    ) {
        dist.fill(u32::MAX);
        heap.reset();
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
            let mut heap = RadixHeapU32::new();
            for (k, &src) in seeds[..count].iter().enumerate() {
                Self::run_dijkstra(src, offsets, edges, &mut dist, &mut heap);
                let col = col_offset + k;
                if let Some(ref mut md) = min_d {
                    for i in 0..m {
                        let q = dist[i];
                        if q < md[i] {
                            md[i] = q;
                        }
                        dists[i][col] = if q == u32::MAX {
                            f32::INFINITY
                        } else {
                            (q as f32) * ALT_INV_Q_SCALE
                        };
                    }
                } else {
                    for i in 0..m {
                        let q = dist[i];
                        dists[i][col] = if q == u32::MAX {
                            f32::INFINITY
                        } else {
                            (q as f32) * ALT_INV_Q_SCALE
                        };
                    }
                }
            }
            return;
        }

        let chunk = count.div_ceil(workers);
        let parts: Vec<Vec<(usize, Vec<u32>)>> = std::thread::scope(|scope| {
            let mut handles = Vec::with_capacity(workers);
            for (wi, seed_chunk) in seeds[..count].chunks(chunk).enumerate() {
                let base_k = wi * chunk;
                handles.push(scope.spawn(move || {
                    let mut heap = RadixHeapU32::new();
                    let mut out = Vec::with_capacity(seed_chunk.len());
                    for (off, &src) in seed_chunk.iter().enumerate() {
                        let mut dist = vec![u32::MAX; m];
                        Self::run_dijkstra(src, offsets, edges, &mut dist, &mut heap);
                        out.push((base_k + off, dist));
                    }
                    out
                }));
            }
            handles
                .into_iter()
                .map(|h| h.join().expect("landmark dijkstra worker panicked"))
                .collect()
        });
        for group in parts {
            for (k, dist) in group {
                let col = col_offset + k;
                if let Some(ref mut md) = min_d {
                    for i in 0..m {
                        let q = dist[i];
                        if q < md[i] {
                            md[i] = q;
                        }
                        dists[i][col] = if q == u32::MAX {
                            f32::INFINITY
                        } else {
                            (q as f32) * ALT_INV_Q_SCALE
                        };
                    }
                } else {
                    for i in 0..m {
                        let q = dist[i];
                        dists[i][col] = if q == u32::MAX {
                            f32::INFINITY
                        } else {
                            (q as f32) * ALT_INV_Q_SCALE
                        };
                    }
                }
            }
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
        let mut best_val = [i64::MIN; 10];
        let mut best_idx = [usize::MAX; 10];
        let mut min_x = i32::MAX;
        let mut max_x = i32::MIN;
        let mut min_y = i32::MAX;
        let mut max_y = i32::MIN;
        for (i, node) in graph.nodes.iter().enumerate() {
            if component_id[i] != best_comp {
                continue;
            }
            let li = local_to_node.len();
            node_to_local[i] = li as u32;
            local_to_node.push(i as u32);
            let x = i64::from(node.cell.x);
            let y = i64::from(node.cell.y);
            let z = i64::from(node.cell.z);
            min_x = min_x.min(node.cell.x);
            max_x = max_x.max(node.cell.x);
            min_y = min_y.min(node.cell.y);
            max_y = max_y.max(node.cell.y);
            let projs = [
                x,
                -x,
                y,
                -y,
                x + y,
                -(x + y),
                x - y,
                y - x,
                z * 4 + x,
                -z * 4 - x,
            ];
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
        for &d in &[8usize, 9, 0, 1, 2, 3, 4, 5, 6, 7] {
            let li = best_idx[d];
            if li != usize::MAX && !chosen[li] {
                chosen[li] = true;
                wave1.push(li);
                if wave1.len() == 8 {
                    break;
                }
            }
        }
        let n1 = wave1.len().min(NUM_LANDMARKS);
        let mut dists = vec![[f32::INFINITY; NUM_LANDMARKS]; best_size];
        let mut min_d = vec![u32::MAX; best_size];
        Self::run_wave_into(&wave1, &q_offsets, &q_edges, 0, &mut dists, Some(&mut min_d));

        // Wave 2: up to 8 spatially separated farthest-point landmarks from Wave 1.
        let max_finite = min_d
            .iter()
            .copied()
            .filter(|&d| d != u32::MAX)
            .max()
            .unwrap_or(0);
        let thresh = max_finite / 4;
        let span = ((i64::from(max_x) - i64::from(min_x))
            .max(i64::from(max_y) - i64::from(min_y)))
        .max(1) as f64;
        let min_sep_sq = (span * 0.12).max(4.0).powi(2);
        let mut cands: Vec<(u32, usize)> = Vec::new();
        for (li, &d) in min_d.iter().enumerate() {
            if !chosen[li] && d != u32::MAX && d >= thresh {
                cands.push((d, li));
            }
        }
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
            let far = picked_cells.iter().all(|&p| {
                let dx = f64::from(c.x - p.x);
                let dy = f64::from(c.y - p.y);
                let dz = f64::from(c.z - p.z);
                dx * dx + dy * dy + dz * dz >= min_sep_sq
            });
            if far {
                chosen[li] = true;
                wave2.push(li);
                picked_cells.push(c);
            }
        }
        if wave2.len() < want2 {
            for &(_, li) in &cands {
                if wave2.len() == want2 {
                    break;
                }
                if !chosen[li] {
                    chosen[li] = true;
                    wave2.push(li);
                }
            }
        }
        if !wave2.is_empty() {
            Self::run_wave_into(&wave2, &q_offsets, &q_edges, n1, &mut dists, None);
        }
        let filled = (n1 + wave2.len()).min(NUM_LANDMARKS);
        if filled < NUM_LANDMARKS {
            for row in &mut dists {
                for slot in &mut row[filled..NUM_LANDMARKS] {
                    *slot = 0.0;
                }
            }
        }
        Some(Self {
            comp_id: best_comp,
            node_to_local,
            dists,
        })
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
    metric_costs: bool,
    full_surface_graph: bool,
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
            stair_exempt: built_stair_exempt,
            surface_z,
            metric_step_limit_m,
            metric_wall_clearance_cells,
            check_flat_metric,
            resolution,
        } = cache;
        let adj_spec = AdjacencySpec::new(config);
        let adjacency = OnceLock::new();
        if let Some(csr) = built_adjacency {
            let _ = adjacency.set(csr);
        }
        let stair_exempt = OnceLock::new();
        if let Some(se) = built_stair_exempt {
            let _ = stair_exempt.set(se);
        }

        let num_nodes = graph.nodes.len();
        let max_node_id = graph
            .nodes
            .iter()
            .map(|n| n.id as usize)
            .max()
            .unwrap_or(0);
        let dense_limit = num_nodes
            .saturating_mul(MAX_DENSE_ID_RATIO)
            .saturating_add(MAX_DENSE_ID_SLACK);
        let (id_to_slot, sparse_node_indices) = if num_nodes == 0 || max_node_id < dense_limit {
            let mut lut = vec![u32::MAX; if num_nodes == 0 { 0 } else { max_node_id + 1 }];
            for (i, node) in graph.nodes.iter().enumerate() {
                lut[node.id as usize] = i as u32;
            }
            (Some(lut), None)
        } else {
            let mut map = fast_map_with_capacity::<u32, u32>(num_nodes);
            for (i, node) in graph.nodes.iter().enumerate() {
                map.insert(node.id, i as u32);
            }
            (None, Some(map))
        };
        let lookup_node = |id: u32| -> Option<u32> {
            if let Some(ref lut) = id_to_slot {
                lut.get(id as usize).copied().filter(|&s| s != u32::MAX)
            } else {
                sparse_node_indices.as_ref().and_then(|m| m.get(&id).copied())
            }
        };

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
        let inspect_chunk = |base_i: usize, chunk: &[Edge]| {
            let mut local_aabbs = Vec::with_capacity(chunk.len());
            let mut local_res = Vec::with_capacity(chunk.len());
            let mut l_unit = true;
            let mut l_match = true;
            let mut l_metric = true;
            for (off, edge) in chunk.iter().enumerate() {
                let (Some(a_u32), Some(b_u32)) = (lookup_node(edge.a), lookup_node(edge.b)) else {
                    local_aabbs.push([
                        i32::MAX,
                        i32::MIN,
                        i32::MAX,
                        i32::MIN,
                        i32::MAX,
                        i32::MIN,
                    ]);
                    l_match = false;
                    continue;
                };
                let info = inspect_edge(
                    edge,
                    graph.nodes[a_u32 as usize].cell,
                    graph.nodes[b_u32 as usize].cell,
                    graph.edge_corridor(edge),
                );
                l_unit &= info.unit_edge;
                l_match &= info.corridor_matches;
                l_metric &= info.metric_ok;
                local_aabbs.push(info.aabb);
                local_res.push((a_u32, b_u32, (base_i + off) as u32));
            }
            (local_aabbs, local_res, l_unit, l_match, l_metric)
        };

        let inspect_threads = if graph.edges.len() >= 524_288 {
            std::thread::available_parallelism()
                .map(|t| t.get())
                .unwrap_or(1)
                .clamp(1, 4)
        } else {
            1
        };
        let (edge_aabbs, resolved_edges, all_unit_edges, corridors_match_endpoints, metric_costs) =
            if inspect_threads <= 1 {
                inspect_chunk(0, &graph.edges)
            } else {
                let chunk_size = graph.edges.len().div_ceil(inspect_threads);
                let inspect_ref = &inspect_chunk;
                let parts: Vec<_> = std::thread::scope(|scope| {
                    let mut handles = Vec::with_capacity(inspect_threads);
                    for (ci, chunk) in graph.edges.chunks(chunk_size).enumerate() {
                        let base_i = ci * chunk_size;
                        handles.push(scope.spawn(move || inspect_ref(base_i, chunk)));
                    }
                    handles
                        .into_iter()
                        .map(|h| h.join().expect("edge inspect worker panicked"))
                        .collect()
                });
                let mut edge_aabbs = Vec::with_capacity(graph.edges.len());
                let mut resolved_edges = Vec::with_capacity(graph.edges.len());
                let (mut u, mut m, mut mc) = (true, true, true);
                for (la, lr, lu, lm, lmc) in parts {
                    u &= lu;
                    m &= lm;
                    mc &= lmc;
                    edge_aabbs.extend_from_slice(&la);
                    resolved_edges.extend_from_slice(&lr);
                }
                (edge_aabbs, resolved_edges, u, m, mc)
            };
        for &(a_u32, b_u32, _) in &resolved_edges {
            degrees[a_u32 as usize] += 1;
            degrees[b_u32 as usize] += 1;
        }

        let (node_links, component_id) =
            build_csr_and_components(num_nodes, &degrees, &resolved_edges);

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

        let trusted_graph = trusted_source && corridors_match_endpoints;

        // Pre-warm stair exemption (on cache restores) and 16-landmark ALT during
        // prepare/load so query #1 incurs zero cold-build stall. At `node_spacing_cells <= 1`
        // on a trusted cache restore, every eligible `wall < clearance` cell is already a
        // graph node, so `stair_exempt` reconstructs in O(n) without rescanning risers.
        let eff_clearance = nodes::effective_wall_clearance(config, metric_wall_clearance_cells);
        let need_stair_recompute =
            stair_exempt.get().is_none() && eff_clearance > 0.0 && !cells.is_empty();
        let need_alt = metric_costs && num_nodes >= ALT_MIN_COMP_NODES;
        let mut landmarks = None;
        if need_stair_recompute && config.node_spacing_cells <= 1 && trusted_source {
            let clr = eff_clearance;
            let mut se = vec![0u8; cells.len()];
            let mut any = false;
            for i in 0..cells.len() {
                if cell_to_node[i] != u32::MAX && wall[i] + 1e-6 < clr {
                    se[i] = 1;
                    any = true;
                }
            }
            let _ = stair_exempt.set(if any { se } else { Vec::new() });
            if need_alt {
                landmarks = LandmarkTable::build(graph, &node_links, &component_id);
            }
        } else if need_stair_recompute && need_alt && cells.len() >= 131_072 {
            let (se, alt) = std::thread::scope(|scope| {
                let alt_h =
                    scope.spawn(|| LandmarkTable::build(graph, &node_links, &component_id));
                let se = nodes::compute_stair_exempt(
                    &cells,
                    &columns,
                    &wall,
                    config,
                    metric_wall_clearance_cells,
                    surface_z.as_deref(),
                    metric_step_limit_m,
                    resolution,
                );
                (se, alt_h.join().expect("landmark prewarm worker panicked"))
            });
            let _ = stair_exempt.set(se);
            landmarks = alt;
        } else {
            if need_stair_recompute {
                let se = nodes::compute_stair_exempt(
                    &cells,
                    &columns,
                    &wall,
                    config,
                    metric_wall_clearance_cells,
                    surface_z.as_deref(),
                    metric_step_limit_m,
                    resolution,
                );
                let _ = stair_exempt.set(se);
            }
            if need_alt {
                landmarks = LandmarkTable::build(graph, &node_links, &component_id);
            }
        }

        Self {
            cells,
            columns,
            adj_spec,
            adjacency,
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
            trusted_graph,
            metric_costs,
            full_surface_graph,
        }
    }

    #[inline]
    fn landmarks(&self) -> Option<&LandmarkTable> {
        self.landmarks.as_ref()
    }

    #[cfg(test)]
    pub(crate) fn from_test_graph(
        surface: &crate::SurfaceMap,
        graph: &SurfaceGraph,
        config: GraphConfig,
    ) -> Self {
        let cells = crate::state::sorted_graph_cells(surface);
        let columns = Arc::new(ColumnGrid::from_sorted_indexed(&cells));
        let adjacency =
            adjacency::build_adjacency_with_columns_metric(&cells, &columns, config, None);
        let step_cells = if config.max_step_cells > 0 {
            config.max_link_cells.max(1).min(config.max_step_cells)
        } else {
            config.max_link_cells.max(1)
        };
        let wall = nodes::wall_distances_grid_with_occupied(
            &cells,
            &adjacency,
            &columns,
            step_cells,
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

    #[inline]
    pub(crate) fn adjacency(&self) -> &CsrAdjacency {
        self.adjacency.get_or_init(|| {
            adjacency::build_adjacency_with_spec_metric(
                &self.cells,
                &self.columns,
                &self.adj_spec,
                self.metric_step(),
            )
        })
    }

    #[inline]
    pub(crate) fn has_metric_z(&self) -> bool {
        self.surface_z.is_some() && self.metric_step_limit_m > 0.0
    }

    #[inline]
    pub(crate) fn cells_slice(&self) -> &[SurfaceCell] {
        &self.cells
    }

    #[inline]
    pub(crate) fn wall_slice(&self) -> &[f32] {
        &self.wall
    }

    #[inline]
    pub(crate) fn surface_z(&self) -> Option<&[f32]> {
        self.surface_z.as_deref()
    }

    #[inline]
    pub(crate) fn metric_step(&self) -> Option<MetricStep<'_>> {
        self.surface_z.as_deref().and_then(|sz| {
            MetricStep::from_flag(
                sz,
                self.metric_step_limit_m,
                self.check_flat_metric,
                self.resolution,
            )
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
    pub(crate) fn columns_arc(&self) -> &Arc<ColumnGrid<(i32, u32)>> {
        &self.columns
    }

    #[inline]
    pub(crate) fn wall_clearance(&self) -> f32 {
        nodes::effective_wall_clearance(self.config, self.metric_wall_clearance_cells)
    }

    #[inline]
    fn stair_exempt_slice(&self) -> &[u8] {
        self.stair_exempt
            .get_or_init(|| {
                nodes::compute_stair_exempt(
                    &self.cells,
                    &self.columns,
                    &self.wall,
                    self.config,
                    self.metric_wall_clearance_cells,
                    self.surface_z.as_deref(),
                    self.metric_step_limit_m,
                    self.resolution,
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
        if clearance <= 0.0 {
            return false;
        }
        let exempt = self.stair_exempt_slice();
        !exempt.is_empty() && exempt[index] != 0
    }

    #[inline]
    pub(crate) fn is_cell_allowed(&self, cell: SurfaceCell) -> bool {
        self.columns
            .find_index(cell)
            .is_some_and(|idx| self.allowed(idx))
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
    fn cost(&self, from: usize, to: usize, base: f32) -> f32 {
        base + edges::PenaltyParams::new(
            self.config,
            self.wall_clearance(),
            self.surface_z.as_deref(),
            self.resolution,
        )
        .eval(
            from,
            self.cells[from].z,
            to,
            self.cells[to].z,
            self.wall[from].min(self.wall[to]),
            base,
        )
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

fn squared_distance(a: SurfaceCell, b: SurfaceCell) -> i64 {
    let dx = i64::from(a.x) - i64::from(b.x);
    let dy = i64::from(a.y) - i64::from(b.y);
    let dz = i64::from(a.z) - i64::from(b.z);
    dx * dx + dy * dy + dz * dz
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
    queue: DaryHeap4,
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
            queue: DaryHeap4::new(),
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
    let mut ok = true;
    if raw_corridor.len() >= 2 {
        if reverse {
            for pair in raw_corridor.windows(2).rev() {
                budget.spend()?;
                if !checked(check, pair[1], pair[0], 0)? {
                    ok = false;
                    break;
                }
            }
        } else {
            for pair in raw_corridor.windows(2) {
                budget.spend()?;
                if !checked(check, pair[0], pair[1], 0)? {
                    ok = false;
                    break;
                }
            }
        }
    } else {
        let a_cell = graph.nodes[from_node].cell;
        let b_cell = graph.nodes[to_node].cell;
        if let Some(&mid) = raw_corridor.first() {
            budget.spend()?;
            ok = checked(check, a_cell, mid, 0)?;
            if ok {
                budget.spend()?;
                ok = checked(check, mid, b_cell, 0)?;
            }
        } else {
            budget.spend()?;
            ok = checked(check, a_cell, b_cell, 0)?;
        }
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
        return (squared_distance(cell, scell) as f32).sqrt() + extra;
    }
    let mut best_h = f32::INFINITY;
    for &(scell, extra) in seeds {
        let h = (squared_distance(cell, scell) as f32).sqrt() + extra;
        if h < best_h {
            best_h = h;
        }
    }
    best_h
}

#[derive(Clone, Copy)]
struct DenseCellState {
    stamp: u32,
    prev: u32,
    dist: f32,
}

const DENSE_SEED_PREV: u32 = u32::MAX;

struct SurfaceQueueScratch {
    queue: AStarQueue,
    links: Vec<(u32, f32)>,
    goal_cells: Vec<(usize, SurfaceCell, f32)>,
    goal_map: FastHashMap<usize, f32>,
    gen: u32,
    dense_states: Vec<DenseCellState>,
    dense_touched: Vec<u32>,
}

impl SurfaceQueueScratch {
    fn new() -> Self {
        Self {
            queue: AStarQueue::new(),
            links: Vec::new(),
            goal_cells: Vec::new(),
            goal_map: FastHashMap::default(),
            gen: 0,
            dense_states: Vec::new(),
            dense_touched: Vec::new(),
        }
    }

    fn begin_dense(&mut self, n_cells: usize) {
        if self.dense_states.len() < n_cells {
            self.dense_states.resize(
                n_cells,
                DenseCellState {
                    stamp: 0,
                    prev: DENSE_SEED_PREV,
                    dist: f32::INFINITY,
                },
            );
        }
        self.gen = self.gen.wrapping_add(1);
        if self.gen == 0 {
            for s in &mut self.dense_states {
                s.stamp = 0;
            }
            self.gen = 1;
        }
        self.dense_touched.clear();
    }
}

std::thread_local! {
    static TLS_SPARSE_SCRATCH: std::cell::RefCell<SparseScratch> =
        std::cell::RefCell::new(SparseScratch::new());
    static TLS_SURFACE_SCRATCH: std::cell::RefCell<SurfaceQueueScratch> =
        std::cell::RefCell::new(SurfaceQueueScratch::new());
}

struct Tree {
    entries: FastHashMap<usize, (f32, usize)>,
    seeds: FastHashSet<usize>,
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
                    .map(|(index, &cell)| (squared_distance(self.target, cell), index))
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
        if !self.exact_checked {
            self.exact_checked = true;
            if let Some(index) = self.exact_index {
                budget.spend()?;
                let cell = surface.cells[index];
                let allowed = if self.goal {
                    checked(check, cell, self.target, 2)?
                } else {
                    checked(check, self.target, cell, 1)?
                };
                if allowed {
                    self.seeds.push((index, 0.0));
                    if !all {
                        return Ok(true);
                    }
                }
            }
        }
        if !self.expanded {
            self.populate_remaining(surface);
        }
        for (distance, index) in self.remaining.by_ref() {
            budget.spend()?;
            let cell = surface.cells[index];
            let allowed = if self.goal {
                checked(check, cell, self.target, 2)?
            } else {
                checked(check, self.target, cell, 1)?
            };
            if allowed {
                self.seeds.push((index, (distance as f32).sqrt()));
                if !all {
                    break;
                }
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
    let use_sparse = !centers.is_empty() && surface.cells.len() > 256;
    let mut sparse_entries: FastHashMap<usize, (f32, usize)> = if use_sparse {
        fast_map_with_capacity(64)
    } else {
        FastHashMap::default()
    };
    let mut sparse_seeds: FastHashSet<usize> = if use_sparse {
        fast_set_with_capacity(seeds.len().max(4))
    } else {
        FastHashSet::default()
    };
    if !use_sparse {
        scratch.begin_dense(surface.cells.len());
    }

    scratch.queue.clear();
    scratch.links.clear();
    scratch.goal_cells.clear();
    scratch.goal_map.clear();

    // Specialize 0-goal and 1-goal cases to avoid HashMap iteration & lookup in the inner loop.
    let single_goal: Option<(usize, SurfaceCell, f32)> = match goals {
        Some(&[(g_idx, g_extra)]) => Some((g_idx, surface.cells[g_idx], g_extra)),
        Some(slice) if !slice.is_empty() => {
            scratch.goal_cells.reserve(slice.len());
            for &(g_idx, g_extra) in slice {
                scratch.goal_cells.push((g_idx, surface.cells[g_idx], g_extra));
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

    let csr_adj = if let Some(existing) = surface.adjacency.get() {
        Some(existing)
    } else if centers.is_empty() && surface.cells.len() <= MAX_LAZY_CSR_CELLS {
        // Unbounded full-map fallback on small/medium maps: materialize CSR adjacency once.
        Some(surface.adjacency())
    } else {
        // Bounded local search or large cached maps (> 200k cells): compute exact
        // neighbors on-the-fly directly from `columns` without full CSR build.
        None
    };

    let edge_scale = |a: SurfaceCell, b: SurfaceCell| -> f32 {
        match edge_cost_scale {
            Some((res, scale_fn)) => {
                let p0 = cell_surface_world(a, res);
                let p1 = cell_surface_world(b, res);
                let mid = [
                    0.5 * (p0[0] + p1[0]),
                    0.5 * (p0[1] + p1[1]),
                    0.5 * (p0[2] + p1[2]),
                ];
                scale_fn(mid).max(1.0)
            }
            None => 1.0,
        }
    };

    let goal_cells = &scratch.goal_cells;
    let goal_map = &scratch.goal_map;
    let queue = &mut scratch.queue;
    let scratch_links = &mut scratch.links;
    let gen = scratch.gen;
    let dense_states = &mut scratch.dense_states;
    let dense_touched = &mut scratch.dense_touched;

    let estimate = |index: usize| -> f32 {
        if let Some((_, gcell, gextra)) = single_goal {
            return (squared_distance(surface.cells[index], gcell) as f32).sqrt() + gextra;
        }
        if !has_multi_goals {
            return 0.0;
        }
        let cell = surface.cells[index];
        let mut best_h = f32::INFINITY;
        for &(_, gcell, extra) in goal_cells {
            let h = (squared_distance(cell, gcell) as f32).sqrt() + extra;
            if h < best_h {
                best_h = h;
            }
        }
        best_h
    };

    for &(seed, cost) in seeds {
        if use_sparse {
            sparse_entries.insert(seed, (cost, usize::MAX));
            sparse_seeds.insert(seed);
        } else {
            let s = &mut dense_states[seed];
            if s.stamp != gen {
                s.stamp = gen;
                dense_touched.push(seed as u32);
            }
            s.dist = cost;
            s.prev = DENSE_SEED_PREV;
        }
        queue.push(Reverse((
            OrderedF32(cost + estimate(seed)),
            OrderedF32(-cost),
            seed as u32,
        )));
    }

    let mut best_goal = f32::INFINITY;
    let has_centers = !centers.is_empty();
    let cache_admitted = has_centers;
    let read_admitted = !admitted.is_empty();
    let clearance = surface.wall_clearance();
    let stair_exempt: &[u8] = if clearance > 0.0 {
        surface.stair_exempt_slice()
    } else {
        &[]
    };
    while let Some(Reverse((OrderedF32(bound), OrderedF32(neg_cost), current_u32))) = queue.pop() {
        let cost = -neg_cost;
        let current = current_u32 as usize;
        let cur_known = if use_sparse {
            sparse_entries
                .get(&current)
                .map_or(f32::INFINITY, |&(d, _)| d)
        } else {
            let s = dense_states[current];
            if s.stamp == gen { s.dist } else { f32::INFINITY }
        };
        if cost > cur_known + 1e-6 {
            continue;
        }
        if bound >= best_goal - 1e-6 {
            break;
        }
        budget.spend()?;
        checked(check, surface.cells[current], surface.cells[current], 3)?;
        if let Some((g_idx, _, g_extra)) = single_goal {
            if current == g_idx {
                best_goal = best_goal.min(cost + g_extra);
            }
        } else if has_multi_goals {
            if let Some(&extra) = goal_map.get(&current) {
                best_goal = best_goal.min(cost + extra);
            }
        }
        let links: &[(u32, f32)] = if let Some(csr) = csr_adj {
            csr.neighbors(current)
        } else {
            surface.adj_spec.neighbors_for_cell_metric(
                current,
                surface.cells[current],
                &surface.columns,
                surface.metric_step(),
                scratch_links,
            );
            scratch_links.as_slice()
        };
        for &(next_u32, base) in links {
            let next = next_u32 as usize;
            if !surface.allowed(next)
                || (has_centers
                    && !centers.iter().any(|&(point, radius)| {
                        squared_distance(point, surface.cells[next])
                            <= i64::from(radius) * i64::from(radius)
                    }))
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
            let next_cost = cost
                + surface.cost(current, next, base)
                    * edge_scale(surface.cells[current], surface.cells[next]);
            // Reject worse g-scores before computing heuristic or probing `admitted`.
            let cur_dist = if use_sparse {
                sparse_entries
                    .get(&next)
                    .map_or(f32::INFINITY, |&(d, _)| d)
            } else {
                let s = dense_states[next];
                if s.stamp == gen { s.dist } else { f32::INFINITY }
            };
            if next_cost + 1e-6 >= cur_dist {
                continue;
            }
            let next_bound = next_cost + estimate(next);
            if next_bound >= best_goal - 1e-6 {
                continue;
            }
            let pair = if reverse {
                (next, current)
            } else {
                (current, next)
            };
            // Unbounded dense A* expands each node once on metric graphs and nothing runs
            // after it, so avoid bloating `admitted` with ~100k one-shot edge insertions.
            let allowed = if cache_admitted {
                let pair_key = pack_edge_pair(pair.0, pair.1);
                match admitted.entry(pair_key) {
                    std::collections::hash_map::Entry::Occupied(e) => *e.get(),
                    std::collections::hash_map::Entry::Vacant(v) => {
                        let ok = checked(check, surface.cells[pair.0], surface.cells[pair.1], 0)?;
                        *v.insert(ok)
                    }
                }
            } else if read_admitted {
                let pair_key = pack_edge_pair(pair.0, pair.1);
                if let Some(&ok) = admitted.get(&pair_key) {
                    ok
                } else {
                    checked(check, surface.cells[pair.0], surface.cells[pair.1], 0)?
                }
            } else {
                checked(check, surface.cells[pair.0], surface.cells[pair.1], 0)?
            };
            if allowed {
                if use_sparse {
                    let prev_entry = sparse_entries.insert(next, (next_cost, current));
                    if prev_entry.is_some_and(|(d, p)| p == usize::MAX && d.is_finite()) {
                        sparse_seeds.remove(&next);
                    }
                } else {
                    let s = &mut dense_states[next];
                    if s.stamp != gen {
                        s.stamp = gen;
                        dense_touched.push(next as u32);
                    }
                    s.dist = next_cost;
                    s.prev = current_u32;
                }
                // Update `best_goal` immediately upon relaxing a goal so tight ALT bounds
                // terminate without expanding remaining equal-`f` octile-diamond states.
                if let Some((g_idx, _, g_extra)) = single_goal {
                    if next == g_idx && next_cost + g_extra < best_goal {
                        checked(check, surface.cells[g_idx], surface.cells[g_idx], 3)?;
                        best_goal = next_cost + g_extra;
                    }
                } else if has_multi_goals {
                    if let Some(&extra) = goal_map.get(&next) {
                        if next_cost + extra < best_goal {
                            checked(check, surface.cells[next], surface.cells[next], 3)?;
                            best_goal = next_cost + extra;
                        }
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

    if use_sparse {
        return Ok(Tree {
            entries: sparse_entries,
            seeds: sparse_seeds,
        });
    }

    // Export only the minimal settled chains when targeting explicit goals (zero 312 KB
    // full-map Tree allocation), or all touched states for goal-less Dijkstra queries.
    if let Some(goal_slice) = goals {
        let gen = scratch.gen;
        let mut entries = fast_map_with_capacity(64);
        let mut out_seeds = fast_set_with_capacity(seeds.len().max(4));
        for &(g_idx, _) in goal_slice {
            let mut cur = g_idx;
            loop {
                let st = scratch.dense_states[cur];
                if st.stamp != gen || !st.dist.is_finite() {
                    break;
                }
                let prev = if st.prev == DENSE_SEED_PREV {
                    usize::MAX
                } else {
                    st.prev as usize
                };
                if entries.insert(cur, (st.dist, prev)).is_some() {
                    break;
                }
                if prev == usize::MAX {
                    out_seeds.insert(cur);
                    break;
                }
                cur = prev;
            }
        }
        return Ok(Tree {
            entries,
            seeds: out_seeds,
        });
    }

    let gen = scratch.gen;
    let touched = &scratch.dense_touched;
    let mut entries = fast_map_with_capacity(touched.len().max(16));
    let mut out_seeds = fast_set_with_capacity(seeds.len().max(4));
    for &c_u32 in touched {
        let c = c_u32 as usize;
        let st = scratch.dense_states[c];
        if st.stamp == gen {
            let prev = if st.prev == DENSE_SEED_PREV {
                usize::MAX
            } else {
                st.prev as usize
            };
            entries.insert(c, (st.dist, prev));
            if prev == usize::MAX {
                out_seeds.insert(c);
            }
        }
    }
    Ok(Tree {
        entries,
        seeds: out_seeds,
    })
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
    TLS_SURFACE_SCRATCH.with(|cell| {
        if let Ok(mut scratch) = cell.try_borrow_mut() {
            surface_search_with_scratch(
                surface,
                seeds,
                centers,
                goals,
                reverse,
                budget,
                edge_cost_scale,
                check,
                admitted,
                &mut scratch,
            )
        } else {
            let mut tmp = SurfaceQueueScratch::new();
            surface_search_with_scratch(
                surface,
                seeds,
                centers,
                goals,
                reverse,
                budget,
                edge_cost_scale,
                check,
                admitted,
                &mut tmp,
            )
        }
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
    let &first = boxes.first()?;
    let mut u = first;
    for b in &boxes[1..] {
        u[0] = u[0].min(b[0]);
        u[1] = u[1].max(b[1]);
        u[2] = u[2].min(b[2]);
        u[3] = u[3].max(b[3]);
        u[4] = u[4].min(b[4]);
        u[5] = u[5].max(b[5]);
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
        let mut found = false;
        tree.for_each_reached(|cell, _| {
            if surface.cell_to_node[cell] != u32::MAX {
                found = true;
            }
        });
        return found;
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

    // Metric graphs use forward A* over a 4-ary heap with 16-landmark ALT bounds on large
    // connected components (>= 4096 nodes) and 3-D Euclidean bounds otherwise; non-metric
    // imported graphs fall back to exact reverse Dijkstra lower bounds.
    let mut single_goal: Option<(SurfaceCell, f32)> = None;
    let mut alt_ctx: Option<(
        u32,
        &[u32],
        &[[f32; NUM_LANDMARKS]],
        Option<([f32; NUM_LANDMARKS], f32)>,
        [f32; NUM_LANDMARKS],
        [f32; NUM_LANDMARKS],
    )> = None;
    if surface.metric_costs {
        let g_seeds = goals.seed_costs(surface);
        if g_seeds.is_empty() {
            scratch
                .goal_seeds
                .extend(scratch.goal_nodes.iter().map(|&(_, c, d)| (c, d)));
        } else {
            scratch.goal_seeds.extend(g_seeds);
        }
        single_goal = (scratch.goal_seeds.len() == 1).then(|| scratch.goal_seeds[0]);

        let mut shared_iter = scratch
            .start_comps
            .iter()
            .copied()
            .filter(|c| scratch.goal_comps.contains(c));
        let single_shared_comp = shared_iter
            .next()
            .filter(|_| shared_iter.next().is_none());
        let alt_table = if graph.nodes.len() >= ALT_MIN_COMP_NODES {
            single_shared_comp.and_then(|c| surface.landmarks().filter(|t| t.comp_id == c))
        } else {
            None
        };

        if let Some(table) = alt_table {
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
            alt_ctx = Some((
                comp_id,
                node_to_local,
                dists,
                single_alt_goal,
                hi_g,
                lo_g,
            ));
        }
    }

    // Non-metric / under-metric imported graphs: exact reverse Dijkstra lower bounds.
    let ctg = if surface.metric_costs {
        Vec::new()
    } else {
        let mut ctg = vec![f32::INFINITY; graph.nodes.len()];
        let mut reverse_queue = BinaryHeap::<Reverse<(OrderedF32, usize)>>::new();
        for &(node, _, cost) in &scratch.goal_nodes {
            if cost < ctg[node] {
                ctg[node] = cost;
                reverse_queue.push(Reverse((OrderedF32(cost), node)));
            }
        }
        while let Some(Reverse((OrderedF32(cost), current))) = reverse_queue.pop() {
            if cost > ctg[current] + 1e-6 {
                continue;
            }
            budget.spend()?;
            checked(
                check,
                graph.nodes[current].cell,
                graph.nodes[current].cell,
                3,
            )?;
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
                if next_cost + 1e-6 < ctg[next] {
                    ctg[next] = next_cost;
                    reverse_queue.push(Reverse((OrderedF32(next_cost), next)));
                }
            }
        }
        ctg
    };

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
        } else if surface.metric_costs {
            eval_euclidean_h(graph.nodes[node].cell, single_goal, goal_seeds)
        } else {
            ctg[node]
        }
    };

    let mut best = None::<(f32, usize)>;
    for i in 0..scratch.start_entries.len() {
        let (node, start_dist) = scratch.start_entries[i];
        if !scratch.goal_comps.contains(&surface.component_id[node]) {
            continue;
        }
        let h = eval_uni_h(node, &scratch.goal_seeds);
        if h.is_finite() && start_dist < scratch.dist(node) {
            scratch.set(node, start_dist, (u32::MAX, 0));
            let cell_u32 = node_cells[node];
            if cell_u32 != u32::MAX {
                let goal_dist = goals.distance(cell_u32 as usize);
                if goal_dist.is_finite() {
                    let total = start_dist + goal_dist;
                    if best.map_or(true, |(v, _)| total < v) {
                        best = Some((total, node));
                    }
                }
            }
            scratch.queue.push(start_dist + h, start_dist, node as u32);
        }
    }
    if scratch.queue.is_empty() {
        return Ok(SparseOutcome::Exhausted);
    }

    let mut expanded_any = false;
    while let Some((bound, cost, current_u32)) = scratch.queue.pop() {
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
        let cell = cell_u32 as usize;
        checked(check, surface.cells[cell], surface.cells[cell], 3)?;
        let goal_dist = goals.distance(cell);
        if goal_dist.is_finite() {
            let total = cost + goal_dist;
            if best.map_or(true, |(value, _)| total < value) {
                best = Some((total, current));
            }
        }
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
                let next_cell_u32 = node_cells[next];
                if next_cell_u32 != u32::MAX {
                    let goal_dist = goals.distance(next_cell_u32 as usize);
                    if goal_dist.is_finite() {
                        let total = next_cost + goal_dist;
                        if best.map_or(true, |(value, _)| total < value) {
                            checked(
                                check,
                                surface.cells[next_cell_u32 as usize],
                                surface.cells[next_cell_u32 as usize],
                                3,
                            )?;
                            best = Some((total, next));
                        }
                    }
                }
                scratch.queue.push(next_bound, next_cost, next_u32);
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
        let edge = (edge_and_rev & EDGE_MASK) as usize;
        let reverse = (edge_and_rev & REVERSE_BIT) != 0;
        let raw_corridor = graph.edge_corridor(&graph.edges[edge]);
        if reverse {
            for &c in raw_corridor.iter().rev() {
                push_cell_no_spur(&mut route, c);
            }
        } else {
            for &c in raw_corridor {
                push_cell_no_spur(&mut route, c);
            }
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
    TLS_SPARSE_SCRATCH.with(|cell| {
        if let Ok(mut scratch) = cell.try_borrow_mut() {
            sparse_search_with_scratch(
                state,
                surface,
                starts,
                goals,
                budget,
                blocked_aabbs,
                edge_cost_scale,
                check,
                &mut scratch,
            )
        } else {
            let mut tmp = SparseScratch::new();
            sparse_search_with_scratch(
                state,
                surface,
                starts,
                goals,
                budget,
                blocked_aabbs,
                edge_cost_scale,
                check,
                &mut tmp,
            )
        }
    })
}

#[cfg(test)]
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
        &mut Budget {
            remaining: max_iterations,
        },
        blocked_aabbs,
        None,
        &mut stage,
        check,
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
        if !all && squared_distance(start, goal) as f64 <= 4.0 * radius * radius {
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
        // On stride=1 trusted graphs with no blocked AABBs, every allowed surface cell is
        // already a graph node with exact 1-hop edges; skip both local attachment floods.
        let direct_nodes = surface.full_surface_graph
            || (surface.config.node_spacing_cells <= 1
                && surface.trusted_graph
                && blocked_aabbs.is_empty()
                && starts
                    .seeds
                    .iter()
                    .all(|&(s, _)| surface.cell_to_node[s] != u32::MAX)
                && goals
                    .seeds
                    .iter()
                    .all(|&(g, _)| surface.cell_to_node[g] != u32::MAX));
        let spacing = surface.config.node_spacing_cells.max(1);
        let s_narrow = !all && starts.seeds.len() == 1 && spacing > 1;
        let g_narrow = !all && goals.seeds.len() == 1 && spacing > 1;
        let (start_tree, goal_tree) = if direct_nodes {
            (
                Tree::from_seeds(&starts.seeds),
                Tree::from_seeds(&goals.seeds),
            )
        } else {
            // For single-seed first-pass attach on sparse graphs (stride >= 2), center the
            // flood on the snapped seed itself with radius `2 * spacing + 1` (covering its
            // Voronoi cell and adjacent nodes without flooding `max_snap_cells` around it).
            let full_attach_radius = if state.artifact.graph.nodes.is_empty() || spacing <= 1 {
                max_snap_cells
            } else {
                max_snap_cells.saturating_add(spacing.saturating_mul(2))
            };
            let start_tree = match if all && !start_added {
                prev_start_tree.take()
            } else {
                None
            } {
                Some(t) => t,
                None => {
                    let center = if s_narrow {
                        (
                            surface.cells[starts.seeds[0].0],
                            spacing.saturating_mul(2).saturating_add(1),
                        )
                    } else {
                        (start, full_attach_radius)
                    };
                    surface_search(
                        surface,
                        &starts.seeds,
                        &[center],
                        None,
                        false,
                        budget,
                        edge_cost_scale,
                        &mut check,
                        &mut admitted,
                    )?
                }
            };
            let goal_tree = match if all && !goal_added {
                prev_goal_tree.take()
            } else {
                None
            } {
                Some(t) => t,
                None => {
                    let center = if g_narrow {
                        (
                            surface.cells[goals.seeds[0].0],
                            spacing.saturating_mul(2).saturating_add(1),
                        )
                    } else {
                        (goal, full_attach_radius)
                    };
                    surface_search(
                        surface,
                        &goals.seeds,
                        &[center],
                        None,
                        true,
                        budget,
                        edge_cost_scale,
                        &mut check,
                        &mut admitted,
                    )?
                }
            };
            (start_tree, goal_tree)
        };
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
        if !all && !direct_nodes {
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
        // (or an exhausted unblocked search) cannot be bridged by full-map surface_search;
        // likewise when `full_surface_graph` already searched the full adjacency graph.
        if surface.full_surface_graph
            || (both_all_attached
                && (matches!(sparse_outcome, SparseOutcome::Disjoint) || blocked_aabbs.is_empty()))
        {
            continue;
        }
        // On large maps (> 200k surface cells), never flood the entire map or materialize
        // full-map lazy CSR; bound surface detour search around endpoints and blocked AABBs.
        let local_centers: Vec<(SurfaceCell, i32)>;
        let detour_centers: &[(SurfaceCell, i32)] = if surface.cells.len() > MAX_LAZY_CSR_CELLS {
            let pad = (surface.config.node_spacing_cells.max(1) * 4)
                .max(max_snap_cells)
                .max(16);
            local_centers = std::iter::once((start, pad))
                .chain(std::iter::once((goal, pad)))
                .chain(blocked_aabbs.iter().map(|b| {
                    let cx = b[0] / 2 + b[1] / 2;
                    let cy = b[2] / 2 + b[3] / 2;
                    let cz = b[4] / 2 + b[5] / 2;
                    let hx = (i64::from(b[1]) - i64::from(b[0]) + 1) / 2;
                    let hy = (i64::from(b[3]) - i64::from(b[2]) + 1) / 2;
                    let hz = (i64::from(b[5]) - i64::from(b[4]) + 1) / 2;
                    let r = ((hx * hx + hy * hy + hz * hz) as f64).sqrt().ceil() as i32;
                    (SurfaceCell::new(cx, cy, cz), r.saturating_add(pad))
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
