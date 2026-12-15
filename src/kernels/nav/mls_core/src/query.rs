use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::sync::{Arc, OnceLock};

use crate::adjacency::{self, AdjacencySpec, CsrAdjacency, MetricStep};
use crate::alt::AltLandmarks as SparseAltLandmarks;
use crate::corridor::{OrderedF32, RadixAStarHeap};
use crate::fast_grid::{
    fast_map_with_capacity, fast_set_with_capacity, ColumnGrid, FastHashMap, FastHashSet,
};
use crate::stable_graph::{EdgeSlotOp, LocalWallUpdate, NodeSlotOp, SurfaceGraphSlotOps};
use crate::{
    edges, nodes, Edge, GraphConfig, PlannerState, RegionBounds, SurfaceCell, SurfaceGraph,
    SurfaceMap,
};

const REVERSE_BIT: u32 = 1u32 << 31;
pub(crate) const EDGE_MASK: u32 = !REVERSE_BIT;
const DEAD_CELL: SurfaceCell = SurfaceCell::new(i32::MIN, i32::MIN, i32::MIN);
const MAX_DENSE_ID_RATIO: usize = 8;
const MAX_DENSE_ID_SLACK: usize = 65_536;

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
    max_step_cells: i32,
    max_step_m: f64,
    max_slope_ratio: f64,
}

fn inspect_edge(
    edge: &Edge,
    a_cell: SurfaceCell,
    b_cell: SurfaceCell,
    corridor: &[SurfaceCell],
    columns: &ColumnGrid<(i32, u32)>,
    surface_z: Option<&[f32]>,
    check_flat_metric: bool,
) -> EdgeInspection {
    let unit_edge = corridor.len() == 2;
    let corridor_matches =
        corridor.len() >= 2 && corridor[0] == a_cell && corridor[corridor.len() - 1] == b_cell;
    let d = (squared_distance(a_cell, b_cell) as f32).sqrt();
    let metric_ok = edge.cost.is_finite() && edge.cost + 1e-4 >= d;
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
    let mut max_step_cells = 0i32;
    let mut max_step_m = 0.0f64;
    let mut max_slope_ratio = 0.0f64;
    for pair in corridor.windows(2) {
        let dz = (pair[1].z - pair[0].z).abs();
        if let Some(sz) = surface_z {
            if dz > 0 || check_flat_metric {
                let step_m = match (columns.find_index(pair[0]), columns.find_index(pair[1])) {
                    (Some(ia), Some(ib)) => f64::from((sz[ib] - sz[ia]).abs()),
                    _ => f64::INFINITY,
                };
                if step_m > max_step_m {
                    max_step_m = step_m;
                }
            }
        }
        if dz > 0 {
            max_step_cells = max_step_cells.max(dz);
            let run = ((pair[1].x - pair[0].x) as f64).hypot((pair[1].y - pair[0].y) as f64);
            let ratio = if run > 0.0 {
                dz as f64 / run
            } else {
                f64::INFINITY
            };
            if ratio > max_slope_ratio {
                max_slope_ratio = ratio;
            }
        }
    }
    EdgeInspection {
        aabb: [min_x, max_x, min_y, max_y, min_z, max_z],
        unit_edge,
        corridor_matches,
        metric_ok,
        max_step_cells,
        max_step_m,
        max_slope_ratio,
    }
}

fn build_csr_and_components(
    num_nodes: usize,
    degrees: &[u32],
    resolved_edges: &[(u32, u32, u32)],
) -> (CsrNodeLinks, Vec<u32>, u32) {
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
    let node_links = CsrNodeLinks {
        offsets,
        entries,
        patched: fast_map_with_capacity(0),
    };
    let (component_id, next_comp) = compute_components(num_nodes, &node_links);
    (node_links, component_id, next_comp)
}

fn compute_components(num_nodes: usize, node_links: &CsrNodeLinks) -> (Vec<u32>, u32) {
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
    (component_id, next_comp)
}

#[derive(Clone, Debug, Default)]
pub(crate) struct CsrNodeLinks {
    offsets: Vec<u32>,
    /// `(next_node_idx, edge_idx | (REVERSE_BIT if traversed b -> a))`.
    entries: Vec<(u32, u32)>,
    /// Sparse per-node overlay updated in O(changed_edges) during incremental region edits.
    patched: FastHashMap<u32, Vec<(u32, u32)>>,
}

impl CsrNodeLinks {
    #[inline]
    pub(crate) fn neighbors(&self, node: usize) -> &[(u32, u32)] {
        if !self.patched.is_empty() {
            if let Some(v) = self.patched.get(&(node as u32)) {
                return v.as_slice();
            }
        }
        if node + 1 < self.offsets.len() {
            let start = self.offsets[node] as usize;
            let end = self.offsets[node + 1] as usize;
            &self.entries[start..end]
        } else {
            &[]
        }
    }

    fn ensure_mut(&mut self, node: u32) -> &mut Vec<(u32, u32)> {
        let idx = node as usize;
        self.patched.entry(node).or_insert_with(|| {
            if idx + 1 < self.offsets.len() {
                let start = self.offsets[idx] as usize;
                let end = self.offsets[idx + 1] as usize;
                self.entries[start..end].to_vec()
            } else {
                Vec::new()
            }
        })
    }

    fn remove_edge_entry(&mut self, node: u32, edge_slot: u32) {
        let list = self.ensure_mut(node);
        if let Some(pos) = list.iter().position(|&(_, code)| (code & EDGE_MASK) == edge_slot) {
            list.swap_remove(pos);
        }
    }

    fn remap_edge_slot(&mut self, node: u32, old_slot: u32, new_slot: u32) {
        let list = self.ensure_mut(node);
        for item in list.iter_mut() {
            if (item.1 & EDGE_MASK) == old_slot {
                item.1 = new_slot | (item.1 & REVERSE_BIT);
                break;
            }
        }
    }

    fn remap_neighbor_node(&mut self, node: u32, old_nb: u32, new_nb: u32) {
        let list = self.ensure_mut(node);
        for item in list.iter_mut() {
            if item.0 == old_nb {
                item.0 = new_nb;
            }
        }
    }
}

/// Optional fast-path admission contract for callers whose segment check is no
/// stricter than the prepared `GraphConfig` (e.g. `ground_query`).
#[derive(Clone, Copy)]
pub(crate) enum FastEdgePolicy<'a> {
    None,
    Trusted {
        /// Conservative integer-cell AABBs `[min_x, max_x, min_y, max_y, min_z, max_z]`
        /// of inflated blocked regions. Empty means no dynamic blocks exist.
        blocked_aabbs: &'a [[i32; 6]],
        /// True when the caller's segment callback enforces `hop_clears_wall`,
        /// making disjoint sparse-component short-circuit of full `surface_search` exact.
        enforces_hop_clearance: bool,
    },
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

const ALT_LANDMARKS: usize = 16;

/// Pick up to 8 geometrically extreme allowed cells in O(N) for Wave-1 parallel Dijkstra.
fn pick_dense_wave1_seeds(
    cells: &[SurfaceCell],
    allowed: &[bool],
    chosen: &mut [bool],
) -> Vec<usize> {
    let mut best_val = [i64::MIN; 10];
    let mut best_idx = [usize::MAX; 10];
    for (i, (&cell, &ok)) in cells.iter().zip(allowed.iter()).enumerate() {
        if !ok {
            continue;
        }
        let x = i64::from(cell.x);
        let y = i64::from(cell.y);
        let z = i64::from(cell.z);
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
        for (d, &p) in projs.iter().enumerate() {
            if p > best_val[d] {
                best_val[d] = p;
                best_idx[d] = i;
            }
        }
    }
    let mut seeds = Vec::with_capacity(8);
    // Prioritize Z extremes first (multi-floor layouts), then XY octagon.
    for &d in &[8usize, 9, 0, 1, 2, 3, 4, 5, 6, 7] {
        let idx = best_idx[d];
        if idx != usize::MAX && !chosen[idx] {
            chosen[idx] = true;
            seeds.push(idx);
            if seeds.len() == 8 {
                break;
            }
        }
    }
    seeds
}

/// Pick up to `want` spatially separated allowed cells maximizing graph distance from Wave 1.
fn pick_dense_wave2_seeds(
    cells: &[SurfaceCell],
    allowed: &[bool],
    min_dist: &[u32],
    chosen: &mut [bool],
    want: usize,
) -> Vec<usize> {
    if want == 0 || cells.is_empty() {
        return Vec::new();
    }
    let mut max_finite = 0u32;
    let mut min_x = i32::MAX;
    let mut max_x = i32::MIN;
    let mut min_y = i32::MAX;
    let mut max_y = i32::MIN;
    for (i, (&c, &ok)) in cells.iter().zip(allowed.iter()).enumerate() {
        if !ok {
            continue;
        }
        let d = min_dist[i];
        if d != u32::MAX && d > max_finite {
            max_finite = d;
        }
        min_x = min_x.min(c.x);
        max_x = max_x.max(c.x);
        min_y = min_y.min(c.y);
        max_y = max_y.max(c.y);
    }
    let span = ((i64::from(max_x) - i64::from(min_x)).max(i64::from(max_y) - i64::from(min_y)))
        .max(1) as f64;
    let min_sep = (span * 0.12).max(4.0);
    let min_sep_sq = min_sep * min_sep;

    let thresh = max_finite / 4;
    let mut cands: Vec<(u32, usize)> = Vec::new();
    let mut unreach_val = [i64::MIN; 10];
    let mut unreach_idx = [usize::MAX; 10];
    for (i, (&d, &ok)) in min_dist.iter().zip(allowed.iter()).enumerate() {
        if !ok || chosen[i] {
            continue;
        }
        if d != u32::MAX {
            if d >= thresh {
                cands.push((d, i));
            }
        } else {
            let c = cells[i];
            let x = i64::from(c.x);
            let y = i64::from(c.y);
            let z = i64::from(c.z);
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
            for (dir, &p) in projs.iter().enumerate() {
                if p > unreach_val[dir] {
                    unreach_val[dir] = p;
                    unreach_idx[dir] = i;
                }
            }
        }
    }
    cands.sort_unstable_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));

    let mut seeds: Vec<usize> = Vec::with_capacity(want);
    let mut seed_cells: Vec<SurfaceCell> = Vec::with_capacity(want);
    for &(_, idx) in &cands {
        if seeds.len() >= want {
            break;
        }
        let c = cells[idx];
        let far_enough = seed_cells.iter().all(|&sc| {
            let dx = (c.x - sc.x) as f64;
            let dy = (c.y - sc.y) as f64;
            let dz = (c.z - sc.z) as f64;
            dx * dx + dy * dy + dz * dz >= min_sep_sq
        });
        if far_enough {
            chosen[idx] = true;
            seeds.push(idx);
            seed_cells.push(c);
        }
    }
    for &dir in &[8usize, 9, 0, 1, 2, 3, 4, 5, 6, 7] {
        if seeds.len() >= want {
            break;
        }
        let idx = unreach_idx[dir];
        if idx != usize::MAX && !chosen[idx] {
            chosen[idx] = true;
            seeds.push(idx);
        }
    }
    for &(_, idx) in &cands {
        if seeds.len() >= want {
            break;
        }
        if !chosen[idx] {
            chosen[idx] = true;
            seeds.push(idx);
        }
    }
    seeds
}

/// Precomputed 16-landmark ALT (Goldberg & Harrelson) triangle-inequality table.
/// Distances are computed via floor-quantized `u32` Dijkstra (parallel 2-wave on
/// large surfaces) and stored in one 64-byte cache line (`[f32; 16]`) per cell with
/// a single map-wide additive rounding margin `eps`, ensuring 100% admissibility.
struct AltLandmarks {
    dist: Vec<[f32; ALT_LANDMARKS]>,
    count: usize,
    symmetric: bool,
    all_finite: bool,
    max_dist: f32,
    eps: f32,
}

impl AltLandmarks {
    fn build_dense(surface: &Surface) -> Self {
        let n = surface.cells.len();
        if n == 0 {
            return Self {
                dist: Vec::new(),
                count: 0,
                symmetric: true,
                all_finite: true,
                max_dist: 0.0,
                eps: 1e-5,
            };
        }

        let mut allowed_flags = vec![false; n];
        let mut first_allowed = usize::MAX;
        for (i, flag) in allowed_flags.iter_mut().enumerate() {
            let ok = surface.allowed(i);
            *flag = ok;
            if ok && first_allowed == usize::MAX {
                first_allowed = i;
            }
        }
        if first_allowed == usize::MAX {
            return Self {
                dist: Vec::new(),
                count: 0,
                symmetric: true,
                all_finite: false,
                max_dist: 0.0,
                eps: 1e-5,
            };
        }

        let csr = surface.adjacency();
        let n_threads = std::thread::available_parallelism()
            .map(|c| c.get())
            .unwrap_or(1)
            .clamp(1, 8);

        // Build floor-quantized u32 CSR and verify symmetry with half as many
        // `has_edge` lookups by checking only `u < v` edges and verifying `up == down`.
        let (q_csr, symmetric) = if n >= 100_000 && n_threads >= 2 {
            let chunk = n.div_ceil(n_threads);
            let allowed_ref = allowed_flags.as_slice();
            let parts: Vec<(Vec<u32>, Vec<(u32, u32)>, bool, u64, u64)> =
                std::thread::scope(|scope| {
                    let mut handles = Vec::with_capacity(n_threads);
                    for tid in 0..n_threads {
                        let start = tid * chunk;
                        if start >= n {
                            break;
                        }
                        let end = (start + chunk).min(n);
                        handles.push(scope.spawn(move || {
                            let mut counts = Vec::with_capacity(end - start);
                            let mut edges = Vec::with_capacity((end - start).saturating_mul(6));
                            let mut sym_ok = true;
                            let mut up_edges = 0u64;
                            let mut down_edges = 0u64;
                            for u in start..end {
                                let before = edges.len();
                                if allowed_ref[u] {
                                    for &(v_u32, base) in csr.neighbors(u) {
                                        let v = v_u32 as usize;
                                        if !allowed_ref[v] {
                                            continue;
                                        }
                                        if u < v {
                                            up_edges += 1;
                                            if sym_ok && !csr.has_edge(v, u as u32) {
                                                sym_ok = false;
                                            }
                                        } else if u > v {
                                            down_edges += 1;
                                        }
                                        edges.push((
                                            v_u32,
                                            crate::alt::quantize_weight_floor(
                                                surface.cost(u, v, base),
                                            ),
                                        ));
                                    }
                                }
                                counts.push((edges.len() - before) as u32);
                            }
                            (counts, edges, sym_ok, up_edges, down_edges)
                        }));
                    }
                    handles
                        .into_iter()
                        .map(|h| h.join().expect("dense ALT CSR worker panicked"))
                        .collect()
                });
            let total_edges: usize = parts.iter().map(|p| p.1.len()).sum();
            let mut offsets = Vec::with_capacity(n + 1);
            let mut edges = Vec::with_capacity(total_edges);
            offsets.push(0u32);
            let mut sym_ok = true;
            let mut up_total = 0u64;
            let mut down_total = 0u64;
            let mut cursor = 0u32;
            for (counts, local_edges, ok, up, down) in parts {
                sym_ok &= ok;
                up_total += up;
                down_total += down;
                for c in counts {
                    cursor += c;
                    offsets.push(cursor);
                }
                edges.extend_from_slice(&local_edges);
            }
            (
                crate::alt::PackedQuantizedCsr { offsets, edges },
                sym_ok && up_total == down_total,
            )
        } else {
            let mut offsets = Vec::with_capacity(n + 1);
            let mut edges = Vec::with_capacity(csr.edge_count());
            let mut sym_ok = true;
            let mut up_edges = 0u64;
            let mut down_edges = 0u64;
            offsets.push(0u32);
            for u in 0..n {
                if allowed_flags[u] {
                    for &(v_u32, base) in csr.neighbors(u) {
                        let v = v_u32 as usize;
                        if !allowed_flags[v] {
                            continue;
                        }
                        if u < v {
                            up_edges += 1;
                            if sym_ok && !csr.has_edge(v, u as u32) {
                                sym_ok = false;
                            }
                        } else if u > v {
                            down_edges += 1;
                        }
                        edges.push((
                            v_u32,
                            crate::alt::quantize_weight_floor(surface.cost(u, v, base)),
                        ));
                    }
                }
                offsets.push(edges.len() as u32);
            }
            (
                crate::alt::PackedQuantizedCsr { offsets, edges },
                sym_ok && up_edges == down_edges,
            )
        };

        let wave_threads = if n < 100_000 {
            n_threads.min(4)
        } else {
            n_threads
        };

        if n >= 8_192 && wave_threads >= 2 {
            let mut chosen = vec![false; n];
            let wave1 = pick_dense_wave1_seeds(&surface.cells, &allowed_flags, &mut chosen);
            let (cols1, max1) = crate::alt::run_wave_parallel(&wave1, &q_csr, wave_threads);
            let mut min_dist = vec![u32::MAX; n];
            for col in &cols1 {
                for (md, &d) in min_dist.iter_mut().zip(col.iter()) {
                    if d < *md {
                        *md = d;
                    }
                }
            }
            let want2 = ALT_LANDMARKS.saturating_sub(cols1.len());
            let wave2 = pick_dense_wave2_seeds(
                &surface.cells,
                &allowed_flags,
                &min_dist,
                &mut chosen,
                want2,
            );
            let (cols2, max2) = if wave2.is_empty() {
                (Vec::new(), 0u32)
            } else {
                crate::alt::run_wave_parallel(&wave2, &q_csr, wave_threads)
            };

            let count = (cols1.len() + cols2.len()).min(ALT_LANDMARKS);
            let mut all_cols: Vec<&[u32]> = Vec::with_capacity(count);
            for col in cols1.iter().chain(cols2.iter()).take(count) {
                all_cols.push(col.as_slice());
            }
            let mut dist = vec![[f32::INFINITY; ALT_LANDMARKS]; n];
            let all_finite = if n >= 100_000 {
                let chunk_n = n.div_ceil(wave_threads);
                let allowed_ref = allowed_flags.as_slice();
                std::thread::scope(|scope| {
                    let mut handles = Vec::with_capacity(wave_threads);
                    let cols_ref = all_cols.as_slice();
                    for (tid, out_chunk) in dist.chunks_mut(chunk_n).enumerate() {
                        let base = tid * chunk_n;
                        handles.push(scope.spawn(move || {
                            let mut fin = count == ALT_LANDMARKS;
                            for (off, row) in out_chunk.iter_mut().enumerate() {
                                let idx = base + off;
                                let ok = allowed_ref[idx];
                                for (k, col) in cols_ref.iter().enumerate() {
                                    let q = col[idx];
                                    row[k] = crate::alt::q_to_f32(q);
                                    if fin && ok && q == u32::MAX {
                                        fin = false;
                                    }
                                }
                            }
                            fin
                        }));
                    }
                    handles
                        .into_iter()
                        .all(|h| h.join().expect("dense ALT transpose worker panicked"))
                })
            } else {
                let mut fin = count == ALT_LANDMARKS;
                for (idx, row) in dist.iter_mut().enumerate() {
                    let ok = allowed_flags[idx];
                    for (k, col) in all_cols.iter().enumerate() {
                        let q = col[idx];
                        row[k] = crate::alt::q_to_f32(q);
                        if fin && ok && q == u32::MAX {
                            fin = false;
                        }
                    }
                }
                fin
            };
            let max_dist = (max1.max(max2) as f32) * crate::alt::INV_Q_SCALE;
            let eps = (4.0 * f32::EPSILON * max_dist).max(1e-5);
            return Self {
                dist,
                count,
                symmetric,
                all_finite,
                max_dist,
                eps,
            };
        }

        // Small surfaces or single-core hosts: sequential floor-quantized u32 Dijkstra.
        let mut heap = crate::alt::RadixMinHeapU32::new();
        let mut cur_dist = vec![u32::MAX; n];
        crate::alt::run_sparse_dijkstra_q(first_allowed, &q_csr, &mut cur_dist, &mut heap);
        let mut next_lm = first_allowed;
        let mut best_d = 0u32;
        for (i, &d) in cur_dist.iter().enumerate() {
            if d != u32::MAX && d >= best_d {
                best_d = d;
                next_lm = i;
            }
        }
        let mut dist = vec![[f32::INFINITY; ALT_LANDMARKS]; n];
        let mut min_dist = vec![u32::MAX; n];
        let mut chosen = vec![false; n];
        let mut count = 0usize;
        let mut max_q = 0u32;
        for k in 0..ALT_LANDMARKS {
            if chosen[next_lm] {
                break;
            }
            chosen[next_lm] = true;
            let lm_max =
                crate::alt::run_sparse_dijkstra_q(next_lm, &q_csr, &mut cur_dist, &mut heap);
            if lm_max > max_q {
                max_q = lm_max;
            }
            for ((row, &q), md) in dist
                .iter_mut()
                .zip(cur_dist.iter())
                .zip(min_dist.iter_mut())
            {
                row[k] = crate::alt::q_to_f32(q);
                if q < *md {
                    *md = q;
                }
            }
            count = k + 1;
            let mut far_idx = usize::MAX;
            let mut far_d = 0u32;
            let mut unreached = usize::MAX;
            for i in 0..n {
                if chosen[i] || !allowed_flags[i] {
                    continue;
                }
                let md = min_dist[i];
                if md != u32::MAX {
                    if md > far_d {
                        far_d = md;
                        far_idx = i;
                    }
                } else if unreached == usize::MAX {
                    unreached = i;
                }
            }
            if far_idx != usize::MAX && (unreached == usize::MAX || (k & 3) != 3) {
                next_lm = far_idx;
            } else if unreached != usize::MAX {
                next_lm = unreached;
            } else {
                break;
            }
        }
        let all_finite = count == ALT_LANDMARKS
            && dist
                .iter()
                .enumerate()
                .all(|(i, row)| !allowed_flags[i] || row.iter().all(|v| v.is_finite()));
        let max_dist = (max_q as f32) * crate::alt::INV_Q_SCALE;
        let eps = (4.0 * f32::EPSILON * max_dist).max(1e-5);
        Self {
            dist,
            count,
            symmetric,
            all_finite,
            max_dist,
            eps,
        }
    }

    #[inline(always)]
    fn lower_bound_single_f32_raw(&self, u: usize, goal_l: &[f32; ALT_LANDMARKS]) -> f32 {
        let node_l = &self.dist[u];
        let mut best = 0.0_f32;
        if self.all_finite && self.symmetric {
            for k in 0..ALT_LANDMARKS {
                let d = (goal_l[k] - node_l[k]).abs();
                if d > best {
                    best = d;
                }
            }
        } else if self.symmetric {
            for k in 0..self.count {
                let du = node_l[k];
                let dg = goal_l[k];
                if du.is_finite() && dg.is_finite() {
                    let d = (dg - du).abs();
                    if d > best {
                        best = d;
                    }
                }
            }
        } else {
            for k in 0..self.count {
                let du = node_l[k];
                let dg = goal_l[k];
                if du.is_finite() && dg.is_finite() {
                    let d = dg - du;
                    if d > best {
                        best = d;
                    }
                }
            }
        }
        best
    }

    #[inline(always)]
    fn lower_bound_single_f32(&self, u: usize, goal_l: &[f32; ALT_LANDMARKS]) -> f32 {
        (self.lower_bound_single_f32_raw(u, goal_l) - self.eps).max(0.0)
    }

    /// Precompute O(16) exact multi-target ALT bounds `(min_g (d(L,g) + e_g), max_g (d(L,g) - e_g))`
    /// over an arbitrary set of weighted goal nodes.
    fn prepare_multi_target(
        &self,
        goal_nodes: &[(usize, SurfaceCell, f32)],
    ) -> ([f32; ALT_LANDMARKS], [f32; ALT_LANDMARKS], u16) {
        let mut min_plus = [f32::INFINITY; ALT_LANDMARKS];
        let mut max_minus = [f32::NEG_INFINITY; ALT_LANDMARKS];
        let mut active_mask = 0u16;
        for k in 0..self.count {
            let mut ok = true;
            for &(g, _, extra) in goal_nodes {
                let dg = self.dist[g][k];
                if !dg.is_finite() {
                    ok = false;
                    break;
                }
                if dg + extra < min_plus[k] {
                    min_plus[k] = dg + extra;
                }
                if dg - extra > max_minus[k] {
                    max_minus[k] = dg - extra;
                }
            }
            if ok {
                active_mask |= 1u16 << k;
            }
        }
        (min_plus, max_minus, active_mask)
    }

    #[inline(always)]
    fn lower_bound_multi_f32(
        &self,
        u: usize,
        min_plus: &[f32; ALT_LANDMARKS],
        max_minus: &[f32; ALT_LANDMARKS],
        active_mask: u16,
    ) -> f32 {
        let node_l = &self.dist[u];
        let mut best = 0.0_f32;
        if active_mask == u16::MAX && self.all_finite && self.symmetric {
            for k in 0..ALT_LANDMARKS {
                let du = node_l[k];
                let d1 = min_plus[k] - du;
                let d2 = du - max_minus[k];
                let d = if d1 > d2 { d1 } else { d2 };
                if d > best {
                    best = d;
                }
            }
        } else if self.symmetric {
            let mut m = active_mask;
            while m != 0 {
                let k = m.trailing_zeros() as usize;
                m &= m - 1;
                let du = node_l[k];
                if du.is_finite() {
                    let d1 = min_plus[k] - du;
                    let d2 = du - max_minus[k];
                    let d = if d1 > d2 { d1 } else { d2 };
                    if d > best {
                        best = d;
                    }
                }
            }
        } else {
            let mut m = active_mask;
            while m != 0 {
                let k = m.trailing_zeros() as usize;
                m &= m - 1;
                let du = node_l[k];
                if du.is_finite() {
                    let d1 = min_plus[k] - du;
                    if d1 > best {
                        best = d1;
                    }
                }
            }
        }
        // Raw f32 triangle bound keeps exact integer-grid equal-cost tie termination;
        // `sparse_search` already applies `1e-6` pruning tolerance.
        best.max(0.0)
    }
}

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
    cells: Vec<SurfaceCell>,
    live_cells: usize,
    columns: Arc<ColumnGrid<(i32, u32)>>,
    adj_spec: AdjacencySpec,
    adjacency: OnceLock<CsrAdjacency>,
    alt: OnceLock<AltLandmarks>,
    sparse_alt: OnceLock<SparseAltLandmarks>,
    flat_tiles: OnceLock<Option<FlatSurfaceTiles>>,
    wall: Vec<f32>,
    surface_z: Option<Vec<f32>>,
    metric_step_limit_m: f32,
    check_flat_metric: bool,
    has_any_wall: bool,
    config: GraphConfig,
    detour_offsets: Vec<(SurfaceCell, f32)>,
    node_cells: Vec<u32>,
    id_to_slot: Option<Vec<u32>>,
    cell_to_node: Vec<u32>,
    node_links: CsrNodeLinks,
    component_id: Vec<u32>,
    next_comp_id: u32,
    edge_aabbs: Vec<[i32; 6]>,
    graph_max_step_cells: i32,
    graph_max_step_m: f64,
    graph_max_slope_ratio: f64,
    trusted_source: bool,
    corridors_match_endpoints: bool,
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
            surface_z,
            metric_step_limit_m,
            check_flat_metric,
        } = cache;
        let live_cells = cells.len();
        let has_any_wall = wall.iter().any(|&w| w > 0.0 && w.is_finite());
        let adj_spec = AdjacencySpec::new(config);
        let adjacency = OnceLock::new();
        if let Some(csr) = built_adjacency {
            let _ = adjacency.set(csr);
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
        let mut resolved_edges = Vec::with_capacity(graph.edges.len());
        let mut edge_aabbs = Vec::with_capacity(graph.edges.len());
        let mut metric_costs = true;
        let mut all_unit_edges = true;
        let mut corridors_match_endpoints = true;
        let mut graph_max_step_cells = 0i32;
        let mut graph_max_step_m = 0.0f64;
        let mut graph_max_slope_ratio = 0.0f64;
        let sz_ref = surface_z.as_deref();
        let cols_ref = columns.as_ref();

        let inspect_threads = if graph.edges.len() >= 131_072 {
            std::thread::available_parallelism()
                .map(|t| t.get())
                .unwrap_or(1)
                .clamp(1, 8)
        } else {
            1
        };
        if inspect_threads <= 1 {
            for (i, edge) in graph.edges.iter().enumerate() {
                let (Some(a_u32), Some(b_u32)) = (lookup_node(edge.a), lookup_node(edge.b)) else {
                    edge_aabbs.push([i32::MAX, i32::MIN, i32::MAX, i32::MIN, i32::MAX, i32::MIN]);
                    corridors_match_endpoints = false;
                    continue;
                };
                let a = a_u32 as usize;
                let b = b_u32 as usize;
                let info = inspect_edge(
                    edge,
                    graph.nodes[a].cell,
                    graph.nodes[b].cell,
                    graph.edge_corridor(edge),
                    cols_ref,
                    sz_ref,
                    check_flat_metric,
                );
                all_unit_edges &= info.unit_edge;
                corridors_match_endpoints &= info.corridor_matches;
                metric_costs &= info.metric_ok;
                graph_max_step_cells = graph_max_step_cells.max(info.max_step_cells);
                if info.max_step_m > graph_max_step_m {
                    graph_max_step_m = info.max_step_m;
                }
                if info.max_slope_ratio > graph_max_slope_ratio {
                    graph_max_slope_ratio = info.max_slope_ratio;
                }
                edge_aabbs.push(info.aabb);
                degrees[a] += 1;
                degrees[b] += 1;
                resolved_edges.push((a_u32, b_u32, i as u32));
            }
        } else {
            let chunk_size = graph.edges.len().div_ceil(inspect_threads);
            let id_lut_ref = id_to_slot.as_deref();
            let sparse_ref = sparse_node_indices.as_ref();
            let parts: Vec<_> = std::thread::scope(|scope| {
                let mut handles = Vec::with_capacity(inspect_threads);
                for (ci, chunk) in graph.edges.chunks(chunk_size).enumerate() {
                    let base_i = ci * chunk_size;
                    handles.push(scope.spawn(move || {
                        let mut local_aabbs = Vec::with_capacity(chunk.len());
                        let mut local_res = Vec::with_capacity(chunk.len());
                        let mut l_unit = true;
                        let mut l_match = true;
                        let mut l_metric = true;
                        let mut l_step = 0i32;
                        let mut l_step_m = 0.0f64;
                        let mut l_slope = 0.0f64;
                        let lookup = |id: u32| -> Option<u32> {
                            if let Some(lut) = id_lut_ref {
                                lut.get(id as usize).copied().filter(|&s| s != u32::MAX)
                            } else {
                                sparse_ref.and_then(|m| m.get(&id).copied())
                            }
                        };
                        for (off, edge) in chunk.iter().enumerate() {
                            let (Some(a_u32), Some(b_u32)) = (lookup(edge.a), lookup(edge.b)) else {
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
                                cols_ref,
                                sz_ref,
                                check_flat_metric,
                            );
                            l_unit &= info.unit_edge;
                            l_match &= info.corridor_matches;
                            l_metric &= info.metric_ok;
                            l_step = l_step.max(info.max_step_cells);
                            if info.max_step_m > l_step_m {
                                l_step_m = info.max_step_m;
                            }
                            if info.max_slope_ratio > l_slope {
                                l_slope = info.max_slope_ratio;
                            }
                            local_aabbs.push(info.aabb);
                            local_res.push((a_u32, b_u32, (base_i + off) as u32));
                        }
                        (
                            local_aabbs,
                            local_res,
                            l_unit,
                            l_match,
                            l_metric,
                            l_step,
                            l_step_m,
                            l_slope,
                        )
                    }));
                }
                handles
                    .into_iter()
                    .map(|h| h.join().expect("edge inspect worker panicked"))
                    .collect()
            });
            for (local_aabbs, local_res, l_unit, l_match, l_metric, l_step, l_step_m, l_slope) in
                parts
            {
                all_unit_edges &= l_unit;
                corridors_match_endpoints &= l_match;
                metric_costs &= l_metric;
                graph_max_step_cells = graph_max_step_cells.max(l_step);
                if l_step_m > graph_max_step_m {
                    graph_max_step_m = l_step_m;
                }
                if l_slope > graph_max_slope_ratio {
                    graph_max_slope_ratio = l_slope;
                }
                edge_aabbs.extend_from_slice(&local_aabbs);
                for &(a_u32, b_u32, _) in &local_res {
                    degrees[a_u32 as usize] += 1;
                    degrees[b_u32 as usize] += 1;
                }
                resolved_edges.extend_from_slice(&local_res);
            }
        }

        let (node_links, component_id, next_comp_id) =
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

        // For wall_clearance > 0 and vertical hops >= 3 cells, `hop_clears_wall`
        // rounding can be direction-sensitive; fall back to full corridor checks there.
        let trusted_graph = trusted_source
            && corridors_match_endpoints
            && (config.wall_clearance_cells <= 0 || graph_max_step_cells <= 2);

        let mut surface = Self {
            cells,
            live_cells,
            columns,
            adj_spec,
            adjacency,
            alt: OnceLock::new(),
            sparse_alt: OnceLock::new(),
            flat_tiles: OnceLock::new(),
            wall,
            surface_z,
            metric_step_limit_m,
            check_flat_metric,
            has_any_wall,
            config,
            detour_offsets: Vec::new(),
            node_cells,
            id_to_slot,
            cell_to_node,
            node_links,
            component_id,
            next_comp_id,
            edge_aabbs,
            graph_max_step_cells,
            graph_max_step_m,
            graph_max_slope_ratio,
            trusted_source,
            corridors_match_endpoints,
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
        let res = state.resolution.unwrap_or(0.20);
        let surface_z = crate::state::compute_surface_z(
            &cells,
            &state.occupied,
            &state.occupied_z,
            &columns,
            res,
        );
        let metric_step = surface_z
            .as_deref()
            .filter(|_| state.metric_step_limit_m > 0.0)
            .map(|sz| (sz, state.metric_step_limit_m));
        let check_flat_metric = surface_z.is_some()
            && state.metric_step_limit_m > 0.0
            && res.is_finite()
            && res > f64::from(state.metric_step_limit_m) - 1e-6;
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
                    metric_step,
                    res,
                )
            };
            if let Some(wall) = patched_wall {
                return Self::from_built(
                    edges::BuiltGraphCache {
                        cells,
                        columns,
                        adjacency: None,
                        wall,
                        surface_z,
                        metric_step_limit_m: state.metric_step_limit_m,
                        check_flat_metric,
                    },
                    &state.artifact.graph,
                    state.graph_config,
                    !state.surface_source,
                );
            }
        }
        let adj_metric = surface_z
            .as_deref()
            .and_then(|sz| MetricStep::from_flag(sz, state.metric_step_limit_m, check_flat_metric));
        let adjacency = adjacency::build_adjacency_with_columns_metric(
            &cells,
            &columns,
            state.graph_config,
            adj_metric,
        );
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
            metric_step,
        );
        Self::from_built(
            edges::BuiltGraphCache {
                cells,
                columns,
                adjacency: Some(adjacency),
                wall,
                surface_z,
                metric_step_limit_m: state.metric_step_limit_m,
                check_flat_metric,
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
    pub(crate) fn edge_aabbs(&self) -> &[[i32; 6]] {
        &self.edge_aabbs
    }

    #[inline]
    pub(crate) fn wall_base_parts(&self) -> (&ColumnGrid<(i32, u32)>, &[f32], bool) {
        (self.columns.as_ref(), self.wall.as_slice(), self.has_any_wall)
    }

    /// Incrementally patch `Surface` in-place after a bounded `update_region` so
    /// subsequent queries avoid rebuilding `ColumnGrid`, wall distances, and edge AABBs.
    /// Returns `false` if the update requires a full rebuild (out-of-bbox growth,
    /// unresolved outer wall halo, global graph fallback, or dead-slot compaction).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn apply_incremental_patch(
        &mut self,
        surface: &SurfaceMap,
        graph: &SurfaceGraph,
        occupied: &[SurfaceCell],
        occupied_z: &[f32],
        resolution: f64,
        surface_dirty: Option<RegionBounds>,
        wall_update: &LocalWallUpdate,
        slot_ops: &SurfaceGraphSlotOps,
    ) -> bool {
        if slot_ops.full_replace || !wall_update.own_resolved_in_window || !self.has_any_wall {
            return false;
        }
        let Some(ref mut id_to_slot) = self.id_to_slot else {
            return false;
        };
        let Some(columns_mut) = Arc::get_mut(&mut self.columns) else {
            return false;
        };

        // 1. Patch only modified surface (x, y) columns; reuse existing cell indices.
        if let Some(dirty) = surface_dirty {
            if !columns_mut.can_patch_xy_range(dirty.min_x, dirty.max_x, dirty.min_y, dirty.max_y) {
                return false;
            }
            let full_col_bounds = RegionBounds::new(
                dirty.min_x,
                dirty.max_x,
                dirty.min_y,
                dirty.max_y,
                i32::MIN,
                i32::MAX,
            );
            let local_surf = crate::state::collect_sorted_region(surface, full_col_bounds);
            let mut cursor = 0usize;
            let mut new_col = Vec::<(i32, u32)>::with_capacity(16);
            let mut old_col = Vec::<(i32, u32)>::with_capacity(16);
            let mut inferred_to_refresh = Vec::<(usize, SurfaceCell)>::new();
            let mut changed_observed = Vec::<SurfaceCell>::new();
            for x in dirty.min_x..=dirty.max_x {
                for y in dirty.min_y..=dirty.max_y {
                    while cursor < local_surf.len()
                        && (local_surf[cursor].x, local_surf[cursor].y) < (x, y)
                    {
                        cursor += 1;
                    }
                    let col_start = cursor;
                    while cursor < local_surf.len()
                        && local_surf[cursor].x == x
                        && local_surf[cursor].y == y
                    {
                        cursor += 1;
                    }
                    let new_cells = &local_surf[col_start..cursor];
                    old_col.clear();
                    if let Some(existing) = columns_mut.get(x, y) {
                        old_col.extend_from_slice(existing);
                    }
                    new_col.clear();
                    let (mut oi, mut ni) = (0usize, 0usize);
                    while oi < old_col.len() || ni < new_cells.len() {
                        match (oi < old_col.len(), ni < new_cells.len()) {
                            (true, true) if old_col[oi].0 == new_cells[ni].z => {
                                let existing_idx = old_col[oi].1 as usize;
                                if let Some(ref mut sz) = self.surface_z {
                                    let cell = new_cells[ni];
                                    let z_m = if occupied_z.len() == occupied.len() {
                                        occupied
                                            .binary_search(&cell)
                                            .ok()
                                            .map(|j| occupied_z[j])
                                    } else {
                                        None
                                    };
                                    match z_m {
                                        Some(z) => {
                                            if sz[existing_idx].to_bits() != z.to_bits() {
                                                sz[existing_idx] = z;
                                                changed_observed.push(cell);
                                            }
                                        }
                                        None => {
                                            sz[existing_idx] = f32::NAN;
                                            inferred_to_refresh.push((existing_idx, cell));
                                        }
                                    }
                                }
                                new_col.push(old_col[oi]);
                                oi += 1;
                                ni += 1;
                            }
                            (true, true) if old_col[oi].0 < new_cells[ni].z => {
                                let dead_idx = old_col[oi].1 as usize;
                                self.cells[dead_idx] = DEAD_CELL;
                                self.wall[dead_idx] = f32::NAN;
                                if let Some(ref mut sz) = self.surface_z {
                                    sz[dead_idx] = f32::NAN;
                                }
                                self.cell_to_node[dead_idx] = u32::MAX;
                                self.live_cells = self.live_cells.saturating_sub(1);
                                oi += 1;
                            }
                            (true, false) => {
                                let dead_idx = old_col[oi].1 as usize;
                                self.cells[dead_idx] = DEAD_CELL;
                                self.wall[dead_idx] = f32::NAN;
                                if let Some(ref mut sz) = self.surface_z {
                                    sz[dead_idx] = f32::NAN;
                                }
                                self.cell_to_node[dead_idx] = u32::MAX;
                                self.live_cells = self.live_cells.saturating_sub(1);
                                oi += 1;
                            }
                            (_, true) => {
                                let cell = new_cells[ni];
                                if self.cells.len() >= u32::MAX as usize {
                                    return false;
                                }
                                let idx = self.cells.len() as u32;
                                self.cells.push(cell);
                                self.wall.push(f32::INFINITY);
                                if let Some(ref mut sz) = self.surface_z {
                                    let z_m = if occupied_z.len() == occupied.len() {
                                        occupied
                                            .binary_search(&cell)
                                            .ok()
                                            .map(|j| occupied_z[j])
                                    } else {
                                        None
                                    };
                                    match z_m {
                                        Some(z) => {
                                            sz.push(z);
                                            changed_observed.push(cell);
                                        }
                                        None => {
                                            sz.push(f32::NAN);
                                            inferred_to_refresh.push((idx as usize, cell));
                                        }
                                    }
                                }
                                self.cell_to_node.push(u32::MAX);
                                self.live_cells += 1;
                                new_col.push((cell.z, idx));
                                ni += 1;
                            }
                            (false, false) => break,
                        }
                    }
                    if !columns_mut.patch_column(x, y, &new_col) {
                        return false;
                    }
                }
            }
            if !changed_observed.is_empty() && occupied_z.len() == occupied.len() {
                if let Some(ref mut sz) = self.surface_z {
                    for &c in &changed_observed {
                        for dx in -1..=1 {
                            for dy in -1..=1 {
                                if dx == 0 && dy == 0 {
                                    continue;
                                }
                                let nb = SurfaceCell::new(c.x + dx, c.y + dy, c.z);
                                if let Some(nb_idx) = columns_mut.find_index(nb) {
                                    if sz[nb_idx].is_finite() && occupied.binary_search(&nb).is_err()
                                    {
                                        sz[nb_idx] = f32::NAN;
                                        inferred_to_refresh.push((nb_idx, nb));
                                    }
                                }
                            }
                        }
                    }
                }
            }
            if !inferred_to_refresh.is_empty() {
                if let Some(ref mut sz) = self.surface_z {
                    for (idx, c) in inferred_to_refresh {
                        let mut sum = 0.0_f32;
                        let mut cnt = 0u32;
                        for (nx, ny) in [
                            (c.x - 1, c.y),
                            (c.x + 1, c.y),
                            (c.x, c.y - 1),
                            (c.x, c.y + 1),
                        ] {
                            if let Some(levels) = columns_mut.get(nx, ny) {
                                for &(tz, nb_idx) in levels {
                                    if tz == c.z {
                                        let v = sz[nb_idx as usize];
                                        if v.is_finite() {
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
                                if let Some(levels) = columns_mut.get(nx, ny) {
                                    for &(tz, nb_idx) in levels {
                                        if tz == c.z {
                                            let v = sz[nb_idx as usize];
                                            if v.is_finite() {
                                                sum += v;
                                                cnt += 1;
                                            }
                                        }
                                    }
                                }
                            }
                        }
                        sz[idx] = if cnt > 0 {
                            sum / cnt as f32
                        } else {
                            ((c.z as f64 + 1.0) * resolution) as f32
                        };
                    }
                }
            }
            if self.cells.len() > self.live_cells.saturating_mul(2).saturating_add(16_384) {
                return false;
            }
            columns_mut.maybe_compact_dense(self.live_cells);
        }

        // 2. Overwrite patched wall distances in-place for the local repair window.
        for (&cell, &w) in wall_update
            .local_cells
            .iter()
            .zip(wall_update.local_wall.iter())
        {
            if let Some(ci) = columns_mut.find_index(cell) {
                self.wall[ci] = w;
                if w > 0.0 && w.is_finite() {
                    self.has_any_wall = true;
                }
            }
        }

        // 3. Incrementally patch `node_links` + `component_id` in O(changed_edges) before/during
        // node-slot mutations so small local edits avoid scanning all edges or full-graph DFS.
        let mut perimeter_nodes: Vec<u32> = Vec::new();
        let mut removed_node_slots: Vec<u32> = Vec::new();
        let mut added_node_slots: Vec<u32> = Vec::new();
        let mut added_edge_pairs: Vec<(u32, u32)> = Vec::new();
        let mut links_ok = true;

        // 3a. Replay edge removals & overwrites while `id_to_slot` still reflects pre-patch slots.
        for &eop in &slot_ops.edge_ops {
            match eop {
                EdgeSlotOp::Remove {
                    slot,
                    old_a,
                    old_b,
                    moved_from,
                } => {
                    let sa = id_to_slot.get(old_a as usize).copied().unwrap_or(u32::MAX);
                    let sb = id_to_slot.get(old_b as usize).copied().unwrap_or(u32::MAX);
                    if sa == u32::MAX || sb == u32::MAX {
                        links_ok = false;
                        break;
                    }
                    self.node_links.remove_edge_entry(sa, slot as u32);
                    self.node_links.remove_edge_entry(sb, slot as u32);
                    perimeter_nodes.push(sa);
                    perimeter_nodes.push(sb);
                    if let Some((old_last, ma, mb)) = moved_from {
                        let sma = id_to_slot.get(ma as usize).copied().unwrap_or(u32::MAX);
                        let smb = id_to_slot.get(mb as usize).copied().unwrap_or(u32::MAX);
                        if sma == u32::MAX || smb == u32::MAX {
                            links_ok = false;
                            break;
                        }
                        self.node_links
                            .remap_edge_slot(sma, old_last as u32, slot as u32);
                        self.node_links
                            .remap_edge_slot(smb, old_last as u32, slot as u32);
                    }
                }
                EdgeSlotOp::Upsert {
                    slot,
                    old_endpoints: Some((oa, ob)),
                } => {
                    let sa = id_to_slot.get(oa as usize).copied().unwrap_or(u32::MAX);
                    let sb = id_to_slot.get(ob as usize).copied().unwrap_or(u32::MAX);
                    if sa == u32::MAX || sb == u32::MAX {
                        links_ok = false;
                        break;
                    }
                    self.node_links.remove_edge_entry(sa, slot as u32);
                    self.node_links.remove_edge_entry(sb, slot as u32);
                }
                EdgeSlotOp::Upsert {
                    old_endpoints: None,
                    ..
                } => {}
            }
        }

        // 3b. Replay exact node slot mutations onto `node_cells`, `cell_to_node`, `id_to_slot`,
        // `node_links`, and `component_id`.
        let dense_limit = graph
            .nodes
            .len()
            .saturating_mul(MAX_DENSE_ID_RATIO)
            .saturating_add(MAX_DENSE_ID_SLACK);
        for &op in &slot_ops.node_ops {
            match op {
                NodeSlotOp::Remove {
                    slot,
                    removed_id,
                    moved_id,
                } => {
                    if slot >= self.node_cells.len() {
                        return false;
                    }
                    let old_last = self.node_cells.len() - 1;
                    if links_ok {
                        // Any remaining neighbor of `slot` (if edges weren't already stripped)
                        // becomes part of the boundary; `slot` itself is being deleted.
                        for &(nb, _) in self.node_links.neighbors(slot) {
                            perimeter_nodes.push(nb);
                        }
                        let moved_list = if slot < old_last {
                            Some(self.node_links.neighbors(old_last).to_vec())
                        } else {
                            None
                        };
                        self.node_links.patched.remove(&(old_last as u32));
                        if let Some(mlist) = moved_list {
                            for &(nb, _) in &mlist {
                                if nb as usize != old_last {
                                    self.node_links.remap_neighbor_node(
                                        nb,
                                        old_last as u32,
                                        slot as u32,
                                    );
                                }
                            }
                            self.node_links.patched.insert(slot as u32, mlist);
                        } else {
                            self.node_links.patched.remove(&(slot as u32));
                        }
                        self.component_id.swap_remove(slot);
                        for p in &mut perimeter_nodes {
                            if *p == slot as u32 {
                                *p = u32::MAX;
                            } else if *p == old_last as u32 {
                                *p = slot as u32;
                            }
                        }
                        removed_node_slots.push(slot as u32);
                    }
                    let old_ci = self.node_cells[slot];
                    if old_ci != u32::MAX
                        && self.cell_to_node.get(old_ci as usize) == Some(&(slot as u32))
                    {
                        self.cell_to_node[old_ci as usize] = u32::MAX;
                    }
                    if let Some(entry) = id_to_slot.get_mut(removed_id as usize) {
                        *entry = u32::MAX;
                    }
                    self.node_cells.swap_remove(slot);
                    if let Some(mid) = moved_id {
                        if slot >= self.node_cells.len() || mid as usize >= id_to_slot.len() {
                            return false;
                        }
                        id_to_slot[mid as usize] = slot as u32;
                        let moved_ci = self.node_cells[slot];
                        if moved_ci != u32::MAX {
                            self.cell_to_node[moved_ci as usize] = slot as u32;
                        }
                    }
                }
                NodeSlotOp::Upsert { slot, id, cell } => {
                    let id_idx = id as usize;
                    if id_idx >= dense_limit {
                        return false;
                    }
                    if id_idx >= id_to_slot.len() {
                        id_to_slot.resize(id_idx + 1, u32::MAX);
                    }
                    let new_ci = columns_mut.find_index(cell).map_or(u32::MAX, |i| i as u32);
                    if slot < self.node_cells.len() {
                        let old_ci = self.node_cells[slot];
                        if old_ci != u32::MAX
                            && self.cell_to_node.get(old_ci as usize) == Some(&(slot as u32))
                        {
                            self.cell_to_node[old_ci as usize] = u32::MAX;
                        }
                        self.node_cells[slot] = new_ci;
                    } else if slot == self.node_cells.len() {
                        self.node_cells.push(new_ci);
                        if links_ok {
                            self.node_links.patched.insert(slot as u32, Vec::new());
                            self.component_id.push(u32::MAX);
                            added_node_slots.push(slot as u32);
                        }
                    } else {
                        return false;
                    }
                    id_to_slot[id_idx] = slot as u32;
                    if new_ci != u32::MAX {
                        self.cell_to_node[new_ci as usize] = slot as u32;
                    }
                }
            }
        }
        if self.node_cells.len() != graph.nodes.len() {
            return false;
        }

        // 4. Replay exact edge slot mutations onto `edge_aabbs`, edge invariants, and `node_links`.
        for &slot in &slot_ops.removed_edge_slots {
            if slot >= self.edge_aabbs.len() {
                return false;
            }
            self.edge_aabbs.swap_remove(slot);
        }
        for &slot in &slot_ops.upserted_edge_slots {
            let Some(edge) = graph.edges.get(slot) else {
                return false;
            };
            let a_slot = id_to_slot
                .get(edge.a as usize)
                .copied()
                .filter(|&s| s != u32::MAX);
            let b_slot = id_to_slot
                .get(edge.b as usize)
                .copied()
                .filter(|&s| s != u32::MAX);
            let (Some(a_u32), Some(b_u32)) = (a_slot, b_slot) else {
                return false;
            };
            let info = inspect_edge(
                edge,
                graph.nodes[a_u32 as usize].cell,
                graph.nodes[b_u32 as usize].cell,
                graph.edge_corridor(edge),
                columns_mut,
                self.surface_z.as_deref(),
                self.check_flat_metric,
            );
            self.corridors_match_endpoints &= info.corridor_matches;
            self.metric_costs &= info.metric_ok;
            self.graph_max_step_cells = self.graph_max_step_cells.max(info.max_step_cells);
            if info.max_step_m > self.graph_max_step_m {
                self.graph_max_step_m = info.max_step_m;
            }
            if info.max_slope_ratio > self.graph_max_slope_ratio {
                self.graph_max_slope_ratio = info.max_slope_ratio;
            }
            if slot < self.edge_aabbs.len() {
                self.edge_aabbs[slot] = info.aabb;
            } else if slot == self.edge_aabbs.len() {
                self.edge_aabbs.push(info.aabb);
            } else {
                return false;
            }
            if links_ok {
                let s_u32 = slot as u32;
                self.node_links.ensure_mut(a_u32).push((b_u32, s_u32));
                self.node_links
                    .ensure_mut(b_u32)
                    .push((a_u32, s_u32 | REVERSE_BIT));
                added_edge_pairs.push((a_u32, b_u32));
            }
        }
        if self.edge_aabbs.len() != graph.edges.len() {
            return false;
        }

        // 5. Verify/update `component_id` via exact local perimeter BFS (< 0.2 ms when no split/merge),
        // compacting or rebuilding full CSR only if overlay grows large or topology splits/merges.
        let num_nodes = graph.nodes.len();
        let need_compact = !links_ok
            || self.component_id.len() != num_nodes
            || self.node_links.patched.len().saturating_mul(8) > num_nodes.max(2048);
        if need_compact {
            let mut degrees = vec![0u32; num_nodes];
            let mut resolved_edges = Vec::with_capacity(graph.edges.len());
            for (i, edge) in graph.edges.iter().enumerate() {
                let a_u32 = id_to_slot
                    .get(edge.a as usize)
                    .copied()
                    .unwrap_or(u32::MAX);
                let b_u32 = id_to_slot
                    .get(edge.b as usize)
                    .copied()
                    .unwrap_or(u32::MAX);
                if a_u32 == u32::MAX || b_u32 == u32::MAX {
                    return false;
                }
                degrees[a_u32 as usize] += 1;
                degrees[b_u32 as usize] += 1;
                resolved_edges.push((a_u32, b_u32, i as u32));
            }
            let (node_links, component_id, next_comp_id) =
                build_csr_and_components(num_nodes, &degrees, &resolved_edges);
            self.node_links = node_links;
            self.component_id = component_id;
            self.next_comp_id = next_comp_id;
        } else {
            let mut comp_dirty = false;
            // Assign components to newly added nodes; detect merges across distinct components.
            if !added_node_slots.is_empty() {
                let mut stack = Vec::new();
                let mut group = Vec::new();
                for &seed in &added_node_slots {
                    if (seed as usize) >= num_nodes || self.component_id[seed as usize] != u32::MAX
                    {
                        continue;
                    }
                    group.clear();
                    stack.clear();
                    stack.push(seed);
                    self.component_id[seed as usize] = u32::MAX - 1;
                    let mut adj_comp: Option<u32> = None;
                    while let Some(u) = stack.pop() {
                        group.push(u);
                        for &(v, _) in self.node_links.neighbors(u as usize) {
                            let vc = self.component_id[v as usize];
                            if vc == u32::MAX {
                                self.component_id[v as usize] = u32::MAX - 1;
                                stack.push(v);
                            } else if vc != u32::MAX - 1 {
                                match adj_comp {
                                    None => adj_comp = Some(vc),
                                    Some(prev) if prev != vc => {
                                        comp_dirty = true;
                                    }
                                    _ => {}
                                }
                            }
                        }
                    }
                    if comp_dirty {
                        break;
                    }
                    let assigned = match adj_comp {
                        Some(c) => c,
                        None => {
                            let c = self.next_comp_id;
                            self.next_comp_id = self.next_comp_id.saturating_add(1);
                            c
                        }
                    };
                    for &u in &group {
                        self.component_id[u as usize] = assigned;
                    }
                }
            }
            if !comp_dirty {
                for &(a, b) in &added_edge_pairs {
                    if self.component_id[a as usize] != self.component_id[b as usize] {
                        comp_dirty = true;
                        break;
                    }
                }
            }
            // Exact perimeter connectivity proof: if every surviving perimeter node sharing an
            // original `component_id` stays mutually reachable in G' (via bounded local BFS),
            // then no connected component anywhere in the graph was split.
            if !comp_dirty && (!perimeter_nodes.is_empty() || !removed_node_slots.is_empty()) {
                perimeter_nodes.retain(|&u| (u as usize) < num_nodes);
                perimeter_nodes.sort_unstable();
                perimeter_nodes.dedup();
                let mut by_comp = fast_map_with_capacity::<u32, Vec<u32>>(4);
                for &u in &perimeter_nodes {
                    let c = self.component_id[u as usize];
                    if c != u32::MAX {
                        by_comp.entry(c).or_default().push(u);
                    }
                }
                const MAX_LOCAL_BFS_POPS: usize = 2048;
                let mut bfs_q = std::collections::VecDeque::new();
                let mut visited = fast_set_with_capacity::<u32>(256);
                for (_, group) in by_comp {
                    if group.len() <= 1 {
                        continue;
                    }
                    let target_set: FastHashSet<u32> = group.iter().copied().collect();
                    let mut remaining = target_set.len() - 1;
                    bfs_q.clear();
                    visited.clear();
                    let root = group[0];
                    visited.insert(root);
                    bfs_q.push_back(root);
                    let mut pops = 0usize;
                    while let Some(u) = bfs_q.pop_front() {
                        pops += 1;
                        for &(v, _) in self.node_links.neighbors(u as usize) {
                            if visited.insert(v) {
                                if target_set.contains(&v) {
                                    remaining -= 1;
                                    if remaining == 0 {
                                        break;
                                    }
                                }
                                bfs_q.push_back(v);
                            }
                        }
                        if remaining == 0 || pops >= MAX_LOCAL_BFS_POPS {
                            break;
                        }
                    }
                    if remaining > 0 {
                        comp_dirty = true;
                        break;
                    }
                }
            }
            if comp_dirty {
                let (component_id, next_comp_id) = compute_components(num_nodes, &self.node_links);
                self.component_id = component_id;
                self.next_comp_id = next_comp_id;
            }
        }
        if let Some(alt) = self.sparse_alt.get_mut() {
            let ok = alt.try_patch_incremental(
                graph,
                &self.node_links,
                &slot_ops.node_ops,
                &slot_ops.upserted_edge_slots,
                id_to_slot,
            );
            if !ok {
                self.sparse_alt.take();
            }
        }
        self.adjacency.take();
        self.alt.take();
        self.flat_tiles.take();
        self.full_surface_graph = false;
        self.trusted_graph = self.trusted_source
            && self.corridors_match_endpoints
            && (self.config.wall_clearance_cells <= 0 || self.graph_max_step_cells <= 2);
        true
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
    fn alt_landmarks(&self) -> &AltLandmarks {
        self.alt.get_or_init(|| AltLandmarks::build_dense(self))
    }

    #[inline]
    fn sparse_alt(&self, graph: &SurfaceGraph) -> &SparseAltLandmarks {
        self.sparse_alt
            .get_or_init(|| SparseAltLandmarks::build_sparse(graph, &self.node_links, &self.component_id))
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
    fn has_adjacent(&self, a: usize, b: usize) -> bool {
        if let Some(csr) = self.adjacency.get() {
            csr.has_edge(a, b as u32)
        } else {
            self.adj_spec.are_adjacent_metric(
                a,
                b,
                self.cells[a],
                self.cells[b],
                &self.columns,
                self.metric_step(),
            )
        }
    }

    #[inline]
    pub(crate) fn has_metric_z(&self) -> bool {
        self.surface_z.is_some() && self.metric_step_limit_m > 0.0
    }

    #[inline]
    pub(crate) fn checked_flat_metric_edges(&self) -> bool {
        self.check_flat_metric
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
    pub(crate) fn surface_z_for_cell(&self, cell: SurfaceCell) -> Option<f32> {
        let idx = self.columns.find_index(cell)?;
        self.surface_z.as_deref()?.get(idx).copied().filter(|v| v.is_finite())
    }

    #[inline]
    pub(crate) fn metric_step(&self) -> Option<MetricStep<'_>> {
        self.surface_z.as_deref().and_then(|sz| {
            MetricStep::from_flag(sz, self.metric_step_limit_m, self.check_flat_metric)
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
    pub(crate) fn graph_max_step_m(&self, res: f64) -> f64 {
        if self.surface_z.is_some() {
            self.graph_max_step_m
        } else {
            (self.graph_max_step_cells as f64) * res
        }
    }

    #[inline]
    pub(crate) fn columns_arc(&self) -> &Arc<ColumnGrid<(i32, u32)>> {
        &self.columns
    }

    #[inline]
    fn allowed(&self, index: usize) -> bool {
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
    pub(crate) fn graph_max_slope_ratio(&self) -> f64 {
        self.graph_max_slope_ratio
    }

    #[inline]
    fn cost(&self, from: usize, to: usize, base: f32) -> f32 {
        base + edges::edge_penalty(
            self.cells[from],
            self.cells[to],
            self.wall[from].min(self.wall[to]),
            self.config,
        )
    }

    fn connector_within_limits(&self, from: SurfaceCell, to: SurfaceCell) -> bool {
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

    fn detour_links(&self, index: usize, links: &mut Vec<(u32, f32)>) {
        links.clear();
        let from = self.cells[index];
        let metric = self.metric_step();
        links.extend(self.detour_offsets.iter().filter_map(|&(offset, cost)| {
            let cell = SurfaceCell::new(from.x + offset.x, from.y + offset.y, from.z + offset.z);
            let next = self.columns.find_index(cell)?;
            if let Some(m) = metric {
                if (offset.z != 0 || m.check_flat)
                    && (m.surface_z[next] - m.surface_z[index]).abs() > m.limit + 1e-4
                {
                    return None;
                }
            }
            Some((next as u32, cost))
        }));
    }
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
    queue: RadixAStarHeap,
    goal_nodes: Vec<(usize, SurfaceCell, f32)>,
    goal_comps: Vec<u32>,
    start_entries: Vec<(usize, f32)>,
    start_comps: Vec<u32>,
    goal_seeds: Vec<(SurfaceCell, f32)>,
    edge_admission: FastHashMap<u32, bool>,
    corridor: Vec<SurfaceCell>,
}

impl SparseScratch {
    fn new() -> Self {
        Self {
            gen: 0,
            states: Vec::new(),
            queue: RadixAStarHeap::new(),
            goal_nodes: Vec::new(),
            goal_comps: Vec::new(),
            start_entries: Vec::new(),
            start_comps: Vec::new(),
            goal_seeds: Vec::new(),
            edge_admission: FastHashMap::default(),
            corridor: Vec::new(),
        }
    }

    fn begin(&mut self, n_nodes: usize) {
        if self.states.len() < n_nodes {
            self.states.resize(
                n_nodes,
                NodeState {
                    stamp: 0,
                    dist: f32::INFINITY,
                    prev_node: u32::MAX,
                    prev_edge: 0,
                },
            );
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
        self.corridor.clear();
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
}

#[derive(Clone, Copy)]
struct DenseCellState {
    stamp: u32,
    prev: u32,
    dist: f32,
}

const DENSE_SEED_PREV: u32 = u32::MAX;

struct SurfaceQueueScratch {
    queue: RadixAStarHeap,
    rev_queue: RadixAStarHeap,
    links: Vec<(u32, f32)>,
    goal_cells: Vec<(usize, SurfaceCell, f32)>,
    goal_map: FastHashMap<usize, f32>,
    gen: u32,
    dense_states: Vec<DenseCellState>,
    rev_states: Vec<DenseCellState>,
    dense_touched: Vec<u32>,
}

impl SurfaceQueueScratch {
    fn new() -> Self {
        Self {
            queue: RadixAStarHeap::new(),
            rev_queue: RadixAStarHeap::new(),
            links: Vec::new(),
            goal_cells: Vec::new(),
            goal_map: FastHashMap::default(),
            gen: 0,
            dense_states: Vec::new(),
            rev_states: Vec::new(),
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
            for s in &mut self.rev_states {
                s.stamp = 0;
            }
            self.gen = 1;
        }
        self.dense_touched.clear();
    }

    fn ensure_rev(&mut self, n_cells: usize) {
        if self.rev_states.len() < n_cells {
            self.rev_states.resize(
                n_cells,
                DenseCellState {
                    stamp: 0,
                    prev: DENSE_SEED_PREV,
                    dist: f32::INFINITY,
                },
            );
        }
    }
}

std::thread_local! {
    static TLS_SPARSE_SCRATCH: std::cell::RefCell<SparseScratch> =
        std::cell::RefCell::new(SparseScratch::new());
    static TLS_SURFACE_SCRATCH: std::cell::RefCell<SurfaceQueueScratch> =
        std::cell::RefCell::new(SurfaceQueueScratch::new());
}

enum Tree {
    Dense {
        distance: Vec<f32>,
        previous: Vec<u32>,
        seeds: FastHashSet<usize>,
    },
    Sparse {
        entries: FastHashMap<usize, (f32, usize)>,
        seeds: FastHashSet<usize>,
    },
}

impl Tree {
    fn from_seeds(seeds_in: &[(usize, f32)]) -> Self {
        let mut entries = fast_map_with_capacity(seeds_in.len().max(4));
        let mut seeds = fast_set_with_capacity(seeds_in.len().max(4));
        for &(seed, cost) in seeds_in {
            entries.insert(seed, (cost, usize::MAX));
            seeds.insert(seed);
        }
        Self::Sparse { entries, seeds }
    }

    fn seed_costs(&self, surface: &Surface) -> Vec<(SurfaceCell, f32)> {
        match self {
            Self::Dense {
                distance, seeds, ..
            } => seeds
                .iter()
                .filter_map(|&s| {
                    let d = distance[s];
                    d.is_finite().then_some((surface.cells[s], d))
                })
                .collect(),
            Self::Sparse { entries, seeds } => seeds
                .iter()
                .filter_map(|&s| {
                    let &(d, _) = entries.get(&s)?;
                    d.is_finite().then_some((surface.cells[s], d))
                })
                .collect(),
        }
    }

    #[inline]
    fn distance(&self, cell: usize) -> f32 {
        match self {
            Self::Dense { distance, .. } => distance[cell],
            Self::Sparse { entries, .. } => entries.get(&cell).map_or(f32::INFINITY, |&(d, _)| d),
        }
    }

    #[inline]
    fn previous(&self, cell: usize) -> usize {
        match self {
            Self::Dense { previous, .. } => {
                let p = previous[cell];
                if p == u32::MAX {
                    usize::MAX
                } else {
                    p as usize
                }
            }
            Self::Sparse { entries, .. } => entries.get(&cell).map_or(usize::MAX, |&(_, p)| p),
        }
    }

    #[inline]
    fn is_seed(&self, cell: usize) -> bool {
        match self {
            Self::Dense { seeds, .. } | Self::Sparse { seeds, .. } => seeds.contains(&cell),
        }
    }

    fn for_each_reached(&self, mut f: impl FnMut(usize, f32)) {
        match self {
            Self::Dense { distance, .. } => {
                for (cell, &d) in distance.iter().enumerate() {
                    if d.is_finite() {
                        f(cell, d);
                    }
                }
            }
            Self::Sparse { entries, .. } => {
                for (&cell, &(d, _)) in entries {
                    if d.is_finite() {
                        f(cell, d);
                    }
                }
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
        if self.max_snap_cells < 0 {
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
    checked_detour: bool,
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

    let csr_adj = if !checked_detour {
        if let Some(existing) = surface.adjacency.get() {
            Some(existing)
        } else if centers.is_empty() {
            // Unbounded full-map fallback: materialize CSR adjacency once.
            Some(surface.adjacency())
        } else {
            // Bounded local search (start_tree / goal_tree / nearby): compute exact
            // neighbors on-the-fly directly from `columns` without full CSR build.
            None
        }
    } else {
        None
    };

    // Unbounded CSR A* activates cache-line-aligned 16-landmark ALT lower bounds
    // (Goldberg & Harrelson), collapsing expansions around walls and multi-floor ramps.
    let alt = if !checked_detour
        && centers.is_empty()
        && goals.is_some()
        && surface.cells.len() >= 512
    {
        let table = surface.alt_landmarks();
        (table.count > 0).then_some(table)
    } else {
        None
    };
    let single_goal_alt: Option<[f32; ALT_LANDMARKS]> = match (single_goal, alt) {
        (Some((g_idx, _, _)), Some(table)) => Some(table.dist[g_idx]),
        _ => None,
    };

    // Symmetric Bidirectional ALT (Goldberg & Harrelson consistent average potential) for
    // single-seed, single-goal unbounded dense searches: cuts search area by 2x-4x while
    // evaluating exact directed `check(u, v, 0)` on both forward and backward edges.
    if !use_sparse && !reverse && seeds.len() == 1 {
        if let (Some((g_idx, g_cell, _)), Some(table), Some(csr), Some(goal_l)) =
            (single_goal, alt, csr_adj, single_goal_alt)
        {
            if table.symmetric && surface.allowed(g_idx) {
                let (s_idx, s_cost) = seeds[0];
                if s_idx == g_idx {
                    checked(check, surface.cells[s_idx], surface.cells[s_idx], 3)?;
                    let mut entries = fast_map_with_capacity(4);
                    let mut out_seeds = fast_set_with_capacity(4);
                    entries.insert(s_idx, (s_cost, usize::MAX));
                    out_seeds.insert(s_idx);
                    return Ok(Tree::Sparse {
                        entries,
                        seeds: out_seeds,
                    });
                }
                let s_cell = surface.cells[s_idx];
                let start_l = table.dist[s_idx];
                let euclid_st = (squared_distance(s_cell, g_cell) as f32).sqrt();
                let offset = table.max_dist + euclid_st + 64.0;
                let two_offset = 2.0 * offset;
                let stop_slack = 1e-5_f32;

                scratch.ensure_rev(surface.cells.len());
                scratch.rev_queue.clear();
                let gen = scratch.gen;
                let fwd_states = &mut scratch.dense_states;
                let rev_states = &mut scratch.rev_states;
                let q_f = &mut scratch.queue;
                let q_b = &mut scratch.rev_queue;

                let pi_f = |u: usize| -> f32 {
                    let ht = (squared_distance(surface.cells[u], g_cell) as f32)
                        .sqrt()
                        .max(table.lower_bound_single_f32_raw(u, &goal_l));
                    let hs = (squared_distance(surface.cells[u], s_cell) as f32)
                        .sqrt()
                        .max(table.lower_bound_single_f32_raw(u, &start_l));
                    (offset + 0.5 * (ht - hs)).max(0.0)
                };
                let pi_b = |u: usize| -> f32 {
                    let ht = (squared_distance(surface.cells[u], g_cell) as f32)
                        .sqrt()
                        .max(table.lower_bound_single_f32_raw(u, &goal_l));
                    let hs = (squared_distance(surface.cells[u], s_cell) as f32)
                        .sqrt()
                        .max(table.lower_bound_single_f32_raw(u, &start_l));
                    (offset + 0.5 * (hs - ht)).max(0.0)
                };

                fwd_states[s_idx] = DenseCellState {
                    stamp: gen,
                    prev: DENSE_SEED_PREV,
                    dist: s_cost,
                };
                rev_states[g_idx] = DenseCellState {
                    stamp: gen,
                    prev: DENSE_SEED_PREV,
                    dist: 0.0,
                };
                let f0 = s_cost + pi_f(s_idx);
                let b0 = pi_b(g_idx);
                q_f.push(f0, s_cost, s_idx as u32);
                q_b.push(b0, 0.0, g_idx as u32);

                let mut min_f = f0;
                let mut min_b = b0;
                let mut best_mu = f32::INFINITY;
                let mut meet = usize::MAX;
                let read_admitted = !admitted.is_empty();

                while !q_f.is_empty() && !q_b.is_empty() {
                    if best_mu.is_finite() && min_f + min_b >= best_mu + two_offset - stop_slack {
                        break;
                    }
                    let expand_fwd = q_f.len() <= q_b.len();
                    if expand_fwd {
                        let Some((bound, cost, cur_u32)) = q_f.pop() else {
                            break;
                        };
                        let cur = cur_u32 as usize;
                        let st = fwd_states[cur];
                        if st.stamp != gen || cost > st.dist + 1e-6 {
                            continue;
                        }
                        min_f = bound;
                        if best_mu.is_finite() && min_f + min_b >= best_mu + two_offset - stop_slack
                        {
                            break;
                        }
                        budget.spend()?;
                        checked(check, surface.cells[cur], surface.cells[cur], 3)?;
                        for &(next_u32, base) in csr.neighbors(cur) {
                            let next = next_u32 as usize;
                            if !surface.allowed(next) {
                                continue;
                            }
                            let next_cost = cost + surface.cost(cur, next, base);
                            let nst = fwd_states[next];
                            if nst.stamp == gen && next_cost + 1e-6 >= nst.dist {
                                continue;
                            }
                            let next_bound = next_cost + pi_f(next);
                            if best_mu.is_finite()
                                && next_bound + min_b >= best_mu + two_offset - stop_slack
                            {
                                continue;
                            }
                            let ok = if read_admitted {
                                let key = pack_edge_pair(cur, next);
                                if let Some(&cached) = admitted.get(&key) {
                                    cached
                                } else {
                                    checked(check, surface.cells[cur], surface.cells[next], 0)?
                                }
                            } else {
                                checked(check, surface.cells[cur], surface.cells[next], 0)?
                            };
                            if ok {
                                fwd_states[next] = DenseCellState {
                                    stamp: gen,
                                    prev: cur_u32,
                                    dist: next_cost,
                                };
                                let rst = rev_states[next];
                                if rst.stamp == gen {
                                    let cand = next_cost + rst.dist;
                                    if cand < best_mu {
                                        best_mu = cand;
                                        meet = next;
                                    }
                                }
                                q_f.push(next_bound, next_cost, next_u32);
                            }
                        }
                    } else {
                        let Some((bound, cost, cur_u32)) = q_b.pop() else {
                            break;
                        };
                        let cur = cur_u32 as usize;
                        let st = rev_states[cur];
                        if st.stamp != gen || cost > st.dist + 1e-6 {
                            continue;
                        }
                        min_b = bound;
                        if best_mu.is_finite() && min_f + min_b >= best_mu + two_offset - stop_slack
                        {
                            break;
                        }
                        budget.spend()?;
                        checked(check, surface.cells[cur], surface.cells[cur], 3)?;
                        for &(prev_u32, base) in csr.neighbors(cur) {
                            let prev = prev_u32 as usize;
                            if !surface.allowed(prev) {
                                continue;
                            }
                            let prev_cost = cost + surface.cost(prev, cur, base);
                            let pst = rev_states[prev];
                            if pst.stamp == gen && prev_cost + 1e-6 >= pst.dist {
                                continue;
                            }
                            let prev_bound = prev_cost + pi_b(prev);
                            if best_mu.is_finite()
                                && min_f + prev_bound >= best_mu + two_offset - stop_slack
                            {
                                continue;
                            }
                            // Directed forward edge check `prev -> cur` preserves asymmetric callbacks.
                            let ok = if read_admitted {
                                let key = pack_edge_pair(prev, cur);
                                if let Some(&cached) = admitted.get(&key) {
                                    cached
                                } else {
                                    checked(check, surface.cells[prev], surface.cells[cur], 0)?
                                }
                            } else {
                                checked(check, surface.cells[prev], surface.cells[cur], 0)?
                            };
                            if ok {
                                rev_states[prev] = DenseCellState {
                                    stamp: gen,
                                    prev: cur_u32,
                                    dist: prev_cost,
                                };
                                let fst = fwd_states[prev];
                                if fst.stamp == gen {
                                    let cand = fst.dist + prev_cost;
                                    if cand < best_mu {
                                        best_mu = cand;
                                        meet = prev;
                                    }
                                }
                                q_b.push(prev_bound, prev_cost, prev_u32);
                            }
                        }
                    }
                }

                let mut entries = fast_map_with_capacity(64);
                let mut out_seeds = fast_set_with_capacity(4);
                out_seeds.insert(s_idx);
                entries.insert(s_idx, (s_cost, usize::MAX));
                if meet != usize::MAX {
                    // Stitch forward chain `s_idx <- ... <- meet` and reverse chain `meet -> ... -> g_idx`.
                    let mut cur = meet;
                    loop {
                        let st = fwd_states[cur];
                        let prev = if st.prev == DENSE_SEED_PREV {
                            usize::MAX
                        } else {
                            st.prev as usize
                        };
                        entries.insert(cur, (st.dist, prev));
                        if prev == usize::MAX {
                            break;
                        }
                        cur = prev;
                    }
                    let mut rcur = meet;
                    let mut acc = fwd_states[meet].dist;
                    loop {
                        let rst = rev_states[rcur];
                        if rst.prev == DENSE_SEED_PREV {
                            break;
                        }
                        let next = rst.prev as usize;
                        let step = rst.dist - rev_states[next].dist;
                        acc += step;
                        entries.insert(next, (acc, rcur));
                        rcur = next;
                    }
                }
                return Ok(Tree::Sparse {
                    entries,
                    seeds: out_seeds,
                });
            }
        }
    }

    let multi_goal_alt = if single_goal.is_none() && has_multi_goals {
        alt.map(|table| table.prepare_multi_target(&scratch.goal_cells))
    } else {
        None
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
            let euclid = (squared_distance(surface.cells[index], gcell) as f32).sqrt();
            let h = if let (Some(table), Some(ref gl)) = (alt, single_goal_alt) {
                euclid.max(table.lower_bound_single_f32(index, gl))
            } else {
                euclid
            };
            return h + gextra;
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
        if let (Some(table), Some((ref min_plus, ref max_minus, active))) = (alt, multi_goal_alt) {
            best_h.max(table.lower_bound_multi_f32(index, min_plus, max_minus, active))
        } else {
            best_h
        }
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
        queue.push(cost + estimate(seed), cost, seed as u32);
    }

    let mut best_goal = f32::INFINITY;
    let has_centers = !centers.is_empty();
    let cache_admitted = has_centers || checked_detour;
    let read_admitted = !admitted.is_empty();
    while let Some((bound, cost, current_u32)) = queue.pop() {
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
        let links: &[(u32, f32)] = if checked_detour {
            surface.detour_links(current, scratch_links);
            scratch_links.as_slice()
        } else if let Some(csr) = csr_adj {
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
            {
                continue;
            }
            let next_cost = cost
                + surface.cost(current, next, base)
                    * match edge_cost_scale {
                        Some((res, scale_fn)) => {
                            let p0 = cell_surface_world(surface.cells[current], res);
                            let p1 = cell_surface_world(surface.cells[next], res);
                            let mid = [
                                0.5 * (p0[0] + p1[0]),
                                0.5 * (p0[1] + p1[1]),
                                0.5 * (p0[2] + p1[2]),
                            ];
                            scale_fn(mid).max(1.0)
                        }
                        None => 1.0,
                    };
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
                queue.push(next_bound, next_cost, next_u32);
            }
        }
    }

    if use_sparse {
        return Ok(Tree::Sparse {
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
        return Ok(Tree::Sparse {
            entries,
            seeds: out_seeds,
        });
    }

    let gen = scratch.gen;
    let touched = &scratch.dense_touched;
    if touched.len() * 4 <= surface.cells.len() {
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
        Ok(Tree::Sparse {
            entries,
            seeds: out_seeds,
        })
    } else {
        let mut distance = vec![f32::INFINITY; surface.cells.len()];
        let mut previous = vec![u32::MAX; surface.cells.len()];
        let mut out_seeds = fast_set_with_capacity(seeds.len().max(4));
        for &c_u32 in touched {
            let c = c_u32 as usize;
            let st = scratch.dense_states[c];
            if st.stamp == gen {
                distance[c] = st.dist;
                previous[c] = st.prev;
                if st.prev == DENSE_SEED_PREV {
                    out_seeds.insert(c);
                }
            }
        }
        Ok(Tree::Dense {
            distance,
            previous,
            seeds: out_seeds,
        })
    }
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
    checked_detour: bool,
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
                checked_detour,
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
                checked_detour,
                &mut tmp,
            )
        }
    })
}

fn corridor_allowed(
    surface: &Surface,
    corridor: &[SurfaceCell],
    check: &mut impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
    admitted: &mut FastHashMap<u64, bool>,
    budget: &mut Budget,
) -> Result<bool, QueryError> {
    for pair in corridor.windows(2) {
        let (Some(a), Some(b)) = (
            surface.columns.find_index(pair[0]),
            surface.columns.find_index(pair[1]),
        ) else {
            return Ok(false);
        };
        if !surface.allowed(a) || !surface.allowed(b) || !surface.has_adjacent(a, b) {
            return Ok(false);
        }
        let key = pack_edge_pair(a, b);
        let allowed = match admitted.entry(key) {
            std::collections::hash_map::Entry::Occupied(e) => *e.get(),
            std::collections::hash_map::Entry::Vacant(v) => {
                budget.spend()?;
                let ok = checked(check, pair[0], pair[1], 0)?;
                *v.insert(ok)
            }
        };
        if !allowed {
            return Ok(false);
        }
    }
    Ok(!corridor.is_empty())
}

#[inline]
fn aabb_overlaps_any(edge: [i32; 6], boxes: &[[i32; 6]]) -> bool {
    for b in boxes {
        if edge[1] >= b[0]
            && edge[0] <= b[1]
            && edge[3] >= b[2]
            && edge[2] <= b[3]
            && edge[5] >= b[4]
            && edge[4] <= b[5]
        {
            return true;
        }
    }
    false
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

#[allow(clippy::too_many_arguments)]
fn sparse_search_with_scratch(
    state: &PlannerState,
    surface: &Surface,
    starts: &Tree,
    goals: &Tree,
    budget: &mut Budget,
    policy: FastEdgePolicy<'_>,
    edge_cost_scale: EdgeCostScale<'_>,
    check: &mut impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
    admitted: &mut FastHashMap<u64, bool>,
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

    // For metric graphs (every edge cost >= 3-D Euclidean distance), Euclidean
    // + 16-landmark ALT is an exact admissible heuristic, skipping reverse Dijkstra.
    let mut edge_scale_cache = if edge_cost_scale.is_some() {
        fast_map_with_capacity::<usize, f32>(256)
    } else {
        FastHashMap::default()
    };
    let cost_to_go = if surface.metric_costs {
        None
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
                    if let Some(&cached) = edge_scale_cache.get(&edge) {
                        cached
                    } else {
                        let computed = sample_edge_cost_scale(graph, edge, res, scale_fn);
                        edge_scale_cache.insert(edge, computed);
                        computed
                    }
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
        Some(ctg)
    };

    // By triangle inequality, every cell `g` in `goals` reached from a seed `s`
    // satisfies `extra(g) >= seed_cost(s) + ||g - s||_2`, so
    // `min_s (||u - s||_2 + seed_cost(s))` is an exact admissible heuristic
    // over O(1) seeds instead of O(radius^2) expanded goal-tree nodes.
    if surface.metric_costs {
        let seeds = goals.seed_costs(surface);
        if seeds.is_empty() {
            scratch
                .goal_seeds
                .extend(scratch.goal_nodes.iter().map(|&(_, c, d)| (c, d)));
        } else {
            scratch.goal_seeds.extend(seeds);
        }
    }
    let single_goal = if cost_to_go.is_none() && scratch.goal_seeds.len() == 1 {
        Some(scratch.goal_seeds[0])
    } else {
        None
    };

    let sparse_alt = if cost_to_go.is_none() && graph.nodes.len() >= 128 {
        let table = surface.sparse_alt(graph);
        (table.count > 0).then(|| {
            let (min_plus, max_minus, active) = table.prepare_multi_target(&scratch.goal_nodes);
            (table, min_plus, max_minus, active)
        })
    } else {
        None
    };

    let heuristic = |node: usize, goal_seeds: &[(SurfaceCell, f32)]| -> f32 {
        let base_h = if let Some((gcell, extra)) = single_goal {
            (squared_distance(graph.nodes[node].cell, gcell) as f32).sqrt() + extra
        } else if let Some(ref ctg) = cost_to_go {
            return ctg[node];
        } else {
            let cell = graph.nodes[node].cell;
            let mut best_h = f32::INFINITY;
            for &(gcell, extra) in goal_seeds {
                let h = (squared_distance(cell, gcell) as f32).sqrt() + extra;
                if h < best_h {
                    best_h = h;
                }
            }
            best_h
        };
        if let Some((table, ref min_plus, ref max_minus, active)) = sparse_alt {
            base_h.max(table.lower_bound_multi_f32(node, min_plus, max_minus, active))
        } else {
            base_h
        }
    };

    for i in 0..scratch.start_entries.len() {
        let (node, start_dist) = scratch.start_entries[i];
        let h = heuristic(node, &scratch.goal_seeds);
        if h.is_finite() && start_dist < scratch.dist(node) {
            scratch.set(node, start_dist, (u32::MAX, 0));
            scratch.queue.push(start_dist + h, start_dist, node as u32);
        }
    }
    if scratch.queue.is_empty() {
        return Ok(SparseOutcome::Exhausted);
    }

    let prune_tol = 1e-6_f32;

    let mut best = None::<(f32, usize)>;
    while let Some((bound, cost, current_u32)) = scratch.queue.pop() {
        let current = current_u32 as usize;
        if cost > scratch.dist(current) + 1e-6 {
            continue;
        }
        if best.is_some_and(|(best, _)| bound >= best - prune_tol) {
            break;
        }
        budget.spend()?;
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
            let reverse = (edge_and_rev & REVERSE_BIT) != 0;
            let scale = if let Some((res, scale_fn)) = edge_cost_scale {
                if let Some(&cached) = edge_scale_cache.get(&edge) {
                    cached
                } else {
                    let computed = sample_edge_cost_scale(graph, edge, res, scale_fn);
                    edge_scale_cache.insert(edge, computed);
                    computed
                }
            } else {
                1.0
            };
            let next_cost = cost + graph.edges[edge].cost * scale;
            // Reject worse g-scores before calling sqrt heuristic.
            if next_cost + 1e-6 >= scratch.dist(next) {
                continue;
            }
            let h_next = heuristic(next, &scratch.goal_seeds);
            let next_bound = next_cost + h_next;
            if !next_bound.is_finite()
                || best.is_some_and(|(best, _)| next_bound >= best - prune_tol)
            {
                continue;
            }
            let allowed = match policy {
                FastEdgePolicy::Trusted { blocked_aabbs, .. } => {
                    if blocked_aabbs.is_empty()
                        || !aabb_overlaps_any(surface.edge_aabbs[edge], blocked_aabbs)
                    {
                        true
                    } else if let Some(&ok) = scratch.edge_admission.get(&edge_and_rev) {
                        ok
                    } else {
                        let raw_corridor = graph.edge_corridor(&graph.edges[edge]);
                        let mut ok = true;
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
                        scratch.edge_admission.insert(edge_and_rev, ok);
                        ok
                    }
                }
                FastEdgePolicy::None => {
                    if let Some(&allowed) = scratch.edge_admission.get(&edge_and_rev) {
                        allowed
                    } else {
                        let raw_corridor = graph.edge_corridor(&graph.edges[edge]);
                        let a_cell = graph.nodes[current].cell;
                        let b_cell = graph.nodes[next].cell;
                        let allowed = if raw_corridor.len() == 2
                            && ((!reverse && raw_corridor[0] == a_cell && raw_corridor[1] == b_cell)
                                || (reverse
                                    && raw_corridor[1] == a_cell
                                    && raw_corridor[0] == b_cell))
                        {
                            let next_cell_u32 = node_cells[next];
                            if next_cell_u32 != u32::MAX {
                                let next_cell = next_cell_u32 as usize;
                                if !surface.allowed(cell)
                                    || !surface.allowed(next_cell)
                                    || !surface.has_adjacent(cell, next_cell)
                                {
                                    false
                                } else {
                                    let key = pack_edge_pair(cell, next_cell);
                                    match admitted.entry(key) {
                                        std::collections::hash_map::Entry::Occupied(e) => *e.get(),
                                        std::collections::hash_map::Entry::Vacant(v) => {
                                            budget.spend()?;
                                            let ok = checked(check, a_cell, b_cell, 0)?;
                                            *v.insert(ok)
                                        }
                                    }
                                }
                            } else {
                                false
                            }
                        } else {
                            scratch.corridor.clear();
                            scratch.corridor.push(a_cell);
                            if reverse {
                                scratch.corridor.extend(raw_corridor.iter().rev().copied());
                            } else {
                                scratch.corridor.extend(raw_corridor.iter().copied());
                            }
                            scratch.corridor.push(b_cell);
                            scratch.corridor.dedup();
                            corridor_allowed(
                                surface,
                                &scratch.corridor,
                                check,
                                admitted,
                                budget,
                            )?
                        };
                        scratch.edge_admission.insert(edge_and_rev, allowed);
                        allowed
                    }
                }
            };
            if allowed {
                scratch.set(next, next_cost, (current_u32, edge_and_rev));
                scratch.queue.push(next_bound, next_cost, next_u32);
            }
        }
    }
    let Some((_, finish)) = best else {
        return Ok(SparseOutcome::Exhausted);
    };
    let mut node = finish;
    let mut segments = Vec::new();
    while scratch.states[node].stamp == scratch.gen && scratch.states[node].prev_node != u32::MAX {
        let s = scratch.states[node];
        segments.push((s.prev_edge, node));
        node = s.prev_node as usize;
    }
    let mut route = starts
        .path(node_cells[node] as usize)
        .into_iter()
        .map(|i| surface.cells[i])
        .collect::<Vec<_>>();
    for (edge_and_rev, end_node) in segments.into_iter().rev() {
        let edge = (edge_and_rev & EDGE_MASK) as usize;
        let reverse = (edge_and_rev & REVERSE_BIT) != 0;
        let raw_corridor = graph.edge_corridor(&graph.edges[edge]);
        if reverse {
            route.extend(raw_corridor.iter().rev().copied());
        } else {
            route.extend(raw_corridor.iter().copied());
        }
        route.push(graph.nodes[end_node].cell);
    }
    route.extend(
        goals
            .path(node_cells[finish] as usize)
            .into_iter()
            .rev()
            .map(|i| surface.cells[i]),
    );
    route.dedup();
    Ok(SparseOutcome::Found(route))
}

#[allow(clippy::too_many_arguments)]
fn sparse_search(
    state: &PlannerState,
    surface: &Surface,
    starts: &Tree,
    goals: &Tree,
    budget: &mut Budget,
    policy: FastEdgePolicy<'_>,
    edge_cost_scale: EdgeCostScale<'_>,
    check: &mut impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
    admitted: &mut FastHashMap<u64, bool>,
) -> Result<SparseOutcome, QueryError> {
    TLS_SPARSE_SCRATCH.with(|cell| {
        if let Ok(mut scratch) = cell.try_borrow_mut() {
            sparse_search_with_scratch(
                state,
                surface,
                starts,
                goals,
                budget,
                policy,
                edge_cost_scale,
                check,
                admitted,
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
                policy,
                edge_cost_scale,
                check,
                admitted,
                &mut tmp,
            )
        }
    })
}

#[cfg(test)]
pub(crate) fn plan(
    state: &PlannerState,
    start: SurfaceCell,
    goal: SurfaceCell,
    max_snap_cells: i32,
    max_iterations: usize,
    geometry_checked: bool,
    check: impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
) -> Result<Vec<SurfaceCell>, QueryError> {
    plan_budgeted(
        state,
        start,
        goal,
        max_snap_cells,
        &mut Budget {
            remaining: max_iterations,
        },
        geometry_checked,
        check,
    )
}

#[cfg(test)]
pub(crate) fn plan_budgeted(
    state: &PlannerState,
    start: SurfaceCell,
    goal: SurfaceCell,
    max_snap_cells: i32,
    budget: &mut Budget,
    geometry_checked: bool,
    check: impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
) -> Result<Vec<SurfaceCell>, QueryError> {
    let mut stage = QueryStage::None;
    plan_budgeted_with_stage(
        state,
        start,
        goal,
        max_snap_cells,
        budget,
        geometry_checked,
        &mut stage,
        check,
    )
}

#[cfg(test)]
pub(crate) fn plan_budgeted_with_stage(
    state: &PlannerState,
    start: SurfaceCell,
    goal: SurfaceCell,
    max_snap_cells: i32,
    budget: &mut Budget,
    geometry_checked: bool,
    stage: &mut QueryStage,
    check: impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
) -> Result<Vec<SurfaceCell>, QueryError> {
    plan_budgeted_with_fast_policy(
        state,
        start,
        goal,
        max_snap_cells,
        budget,
        geometry_checked,
        FastEdgePolicy::None,
        stage,
        check,
    )
}

#[cfg(test)]
#[allow(clippy::too_many_arguments)]
pub(crate) fn plan_budgeted_with_fast_policy(
    state: &PlannerState,
    start: SurfaceCell,
    goal: SurfaceCell,
    max_snap_cells: i32,
    budget: &mut Budget,
    geometry_checked: bool,
    policy: FastEdgePolicy<'_>,
    stage: &mut QueryStage,
    check: impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
) -> Result<Vec<SurfaceCell>, QueryError> {
    plan_budgeted_with_fast_policy_and_cost(
        state,
        start,
        goal,
        max_snap_cells,
        budget,
        geometry_checked,
        policy,
        None,
        stage,
        check,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn plan_budgeted_with_fast_policy_and_cost(
    state: &PlannerState,
    start: SurfaceCell,
    goal: SurfaceCell,
    max_snap_cells: i32,
    budget: &mut Budget,
    geometry_checked: bool,
    policy: FastEdgePolicy<'_>,
    edge_cost_scale: EdgeCostScale<'_>,
    stage: &mut QueryStage,
    mut check: impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
) -> Result<Vec<SurfaceCell>, QueryError> {
    checked(&mut check, start, goal, 3)?;
    let surface = state.query_surface.get_or_init(|| Surface::new(state));
    let mut starts = SnapCandidates::new(surface, start, max_snap_cells, false);
    let mut goals = SnapCandidates::new(surface, goal, max_snap_cells, true);
    let mut admitted: FastHashMap<u64, bool> = FastHashMap::default();
    // Anchor the lead at the nearest executable surface. Other entries are
    // needed only when that surface cannot reach the goal.
    for all in [false, true] {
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
        if all && !start_added && !goal_added {
            *stage = QueryStage::EndpointAttach;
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
                geometry_checked,
            )?;
            if let Some(route) = tree.route(surface, &goals.seeds) {
                return Ok(route);
            }
        }
        let (start_tree, goal_tree) = if surface.full_surface_graph {
            (
                Tree::from_seeds(&starts.seeds),
                Tree::from_seeds(&goals.seeds),
            )
        } else {
            (
                surface_search(
                    surface,
                    &starts.seeds,
                    &[(start, max_snap_cells)],
                    None,
                    false,
                    budget,
                    edge_cost_scale,
                    &mut check,
                    &mut admitted,
                    false,
                )?,
                surface_search(
                    surface,
                    &goals.seeds,
                    &[(goal, max_snap_cells)],
                    None,
                    true,
                    budget,
                    edge_cost_scale,
                    &mut check,
                    &mut admitted,
                    false,
                )?,
            )
        };
        match sparse_search(
            state,
            surface,
            &start_tree,
            &goal_tree,
            budget,
            policy,
            edge_cost_scale,
            &mut check,
            &mut admitted,
        )? {
            SparseOutcome::Found(route) => return Ok(route),
            SparseOutcome::Disjoint => {
                // On a trusted prepared graph where the caller enforces the same
                // allowed+hop_clears_wall predicate, if every start and goal seed
                // reached a graph node and their sparse components are disjoint,
                // full-map surface_search cannot mathematically bridge them.
                if !geometry_checked
                    && surface.trusted_graph
                    && matches!(
                        policy,
                        FastEdgePolicy::Trusted {
                            enforces_hop_clearance: true,
                            ..
                        }
                    )
                    && all_seeds_reached_node(&start_tree, &starts.seeds, surface)
                    && all_seeds_reached_node(&goal_tree, &goals.seeds, surface)
                {
                    continue;
                }
            }
            SparseOutcome::Exhausted => {}
        }
        // When `full_surface_graph` is true and `geometry_checked` is false,
        // `sparse_search` already searched the complete surface adjacency graph.
        if surface.full_surface_graph && !geometry_checked {
            continue;
        }
        let tree = surface_search(
            surface,
            &starts.seeds,
            &[],
            Some(&goals.seeds),
            false,
            budget,
            edge_cost_scale,
            &mut check,
            &mut admitted,
            geometry_checked,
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

    #[test]
    fn updated_surface_changes_the_next_route() {
        let cells = (0..5).map(|x| SurfaceCell::new(x, 0, 0)).collect();
        let mut state = PlannerState::new(
            cells,
            Vec::new(),
            crate::SurfaceConfig::default(),
            GraphConfig::default(),
        );
        let start = SurfaceCell::new(0, 0, 0);
        let goal = SurfaceCell::new(4, 0, 0);
        assert!(plan(&state, start, goal, 0, 100, false, |_, _, _| 1).is_ok());
        state
            .update_region(crate::RegionBounds::new(2, 2, 0, 0, 0, 0), &[], &[])
            .unwrap();
        assert_eq!(
            plan(&state, start, goal, 0, 100, false, |_, _, _| 1),
            Err(QueryError::Exhausted)
        );
        let added = (2..=5)
            .map(|x| SurfaceCell::new(x, 0, 0))
            .collect::<Vec<_>>();
        state
            .update_region(crate::RegionBounds::new(2, 5, 0, 0, 0, 0), &added, &[])
            .unwrap();
        let restored = plan(
            &state,
            start,
            SurfaceCell::new(5, 0, 0),
            0,
            100,
            false,
            |_, _, _| 1,
        )
        .expect("restored graph reaches the new endpoint");
        assert_eq!(restored.first(), Some(&start));
        assert_eq!(restored.last(), Some(&SurfaceCell::new(5, 0, 0)));
    }

    fn state(cells: Vec<SurfaceCell>, graph: SurfaceGraph, config: GraphConfig) -> PlannerState {
        PlannerState::from_graph(cells, Vec::new(), graph, config)
    }

    #[test]
    fn prepared_detour_links_match_the_original_order_and_cost() {
        fn original(surface: &Surface, index: usize) -> Vec<(usize, f32)> {
            let from = surface.cells[index];
            let horizontal = surface.config.horizontal_hop_cells.max(1);
            let mut vertical = surface.config.max_link_cells.max(1);
            if surface.config.max_step_cells > 0 {
                vertical = vertical.min(surface.config.max_step_cells);
            }
            let mut links = Vec::new();
            for dz in -vertical..=vertical {
                let required_run = if surface.config.max_slope > 0.0 {
                    (dz.unsigned_abs() as f32 / surface.config.max_slope).ceil() as i32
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
                        let cell = SurfaceCell::new(from.x + dx, from.y + dy, from.z + dz);
                        let Some(next) = surface.columns.find_index(cell) else {
                            continue;
                        };
                        if surface.connector_within_limits(from, cell) {
                            links.push((next, run.hypot(dz as f32)));
                        }
                    }
                }
            }
            links
        }
        let cells = (-4..=4)
            .flat_map(|x| {
                (-4..=4).flat_map(move |y| {
                    (-2..=2)
                        .filter(move |&z| (x + y + z) % 5 != 0)
                        .map(move |z| SurfaceCell::new(x, y, z))
                })
            })
            .collect::<Vec<_>>();
        for (vertical, step, horizontal, slope) in [
            (1, 0, 1, 0.0),
            (3, 2, 1, 0.4),
            (4, 3, 2, 0.57735026),
            (4, 4, 2, 0.7),
        ] {
            let config = GraphConfig {
                max_link_cells: vertical,
                max_step_cells: step,
                horizontal_hop_cells: horizontal,
                max_slope: slope,
                ..GraphConfig::default()
            };
            let state = state(cells.clone(), SurfaceGraph::default(), config);
            let surface = Surface::new(&state);
            let mut links = Vec::new();
            for index in (0..surface.cells.len()).step_by(13) {
                surface.detour_links(index, &mut links);
                let got_bits = links
                    .iter()
                    .map(|&(next, cost)| (next as usize, cost.to_bits()))
                    .collect::<Vec<_>>();
                let exp_bits = original(&surface, index)
                    .iter()
                    .map(|&(next, cost)| (next, cost.to_bits()))
                    .collect::<Vec<_>>();
                assert_eq!(got_bits, exp_bits);
            }
        }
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
            false,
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
        let route = plan(&state, start, goal, 24, 10000, false, |_, _, kind| {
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
            false,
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
        let result = plan(&state, start, goal, 2, 100, false, |from, to, kind| {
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
            false,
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
        check: &mut impl FnMut(SurfaceCell, SurfaceCell, u32) -> i32,
        admitted: &mut FastHashMap<u64, bool>,
    ) -> Result<Option<Vec<SurfaceCell>>, QueryError> {
        match sparse_search(
            state,
            surface,
            starts,
            goals,
            budget,
            FastEdgePolicy::None,
            None,
            check,
            admitted,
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
        let route = plan(&state, start, goal, 0, 200, false, |a, b, kind| {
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
        let next = plan(&state, start, goal, 0, 200, false, |_, _, _| 1).expect("fresh query");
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
                    0.1,
                    (0..3).map(|y| SurfaceCell::new(0, y, 0)).collect(),
                ),
                (
                    2,
                    1,
                    0.1,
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
        let surface = Surface::new(&state);
        let endpoint = |cell| {
            let index = surface.columns.find_index(cell).unwrap();
            let mut distance = vec![f32::INFINITY; surface.cells.len()];
            distance[index] = 0.0;
            let mut seeds = fast_set_with_capacity(1);
            seeds.insert(index);
            Tree::Dense {
                distance,
                previous: vec![u32::MAX; surface.cells.len()],
                seeds,
            }
        };
        let starts = endpoint(start);
        let goals = endpoint(goal);
        (state, surface, starts, goals)
    }

    #[test]
    fn sparse_search_uses_declared_edge_costs() {
        let (state, surface, starts, goals) = sparse_fixture(1.0);
        let route = sparse_search_opt(
            &state,
            &surface,
            &starts,
            &goals,
            &mut Budget { remaining: 100 },
            &mut |_, _, _| 1,
            &mut fast_map_with_capacity(16),
        )
        .unwrap()
        .expect("low-cost sparse detour");
        // The longer route costs 0.2. The geometric shortcut costs 1.0.
        assert!(route.contains(&SurfaceCell::new(0, 2, 0)));
    }

    #[test]
    fn sparse_route_reconstructs_imported_node_ids_in_both_directions() {
        let (mut state, _, starts, goals) = sparse_fixture(1.0);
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
        let surface = Surface::new(&state);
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
                &mut |_, _, _| 1,
                &mut fast_map_with_capacity(16),
            )
            .unwrap()
            .unwrap();
            assert_eq!(route, expected);
        }
    }

    #[test]
    fn sparse_search_routes_around_rejected_edge() {
        let (state, surface, starts, goals) = sparse_fixture(0.01);
        let blocked = SurfaceCell::new(1, 0, 0);
        let route = sparse_search_opt(
            &state,
            &surface,
            &starts,
            &goals,
            &mut Budget { remaining: 100 },
            &mut |a, b, kind| i32::from(kind == 3 || (a != blocked && b != blocked)),
            &mut fast_map_with_capacity(16),
        )
        .unwrap()
        .expect("detour after rejecting the cheapest corridor");
        assert!(route.contains(&SurfaceCell::new(0, 2, 0)));
        assert!(!route.contains(&blocked));
    }

    #[test]
    fn reverse_node_search_uses_the_query_budget_and_cancel() {
        let (state, surface, starts, goals) = sparse_fixture(1.0);
        assert_eq!(
            sparse_search_opt(
                &state,
                &surface,
                &starts,
                &goals,
                &mut Budget { remaining: 0 },
                &mut |_, _, _| 1,
                &mut fast_map_with_capacity(16),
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
                &mut |_, _, _| -1,
                &mut fast_map_with_capacity(16),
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
        let surface = Surface::new(&state);
        let endpoint = |cell| {
            let index = surface.columns.find_index(cell).unwrap();
            let mut distance = vec![f32::INFINITY; surface.cells.len()];
            distance[index] = 0.0;
            let mut seeds = fast_set_with_capacity(1);
            seeds.insert(index);
            Tree::Dense {
                distance,
                previous: vec![u32::MAX; surface.cells.len()],
                seeds,
            }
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
            &mut |_, _, kind| {
                if kind == 0 {
                    checks += 1;
                }
                1
            },
            &mut fast_map_with_capacity(64),
        )
        .unwrap()
        .expect("equal-cost grid route");
        let cost = route
            .windows(2)
            .map(|pair| (squared_distance(pair[0], pair[1]) as f32).sqrt())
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
            false,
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
            false,
            |_, _, _| -1,
        );
        assert_eq!(result, Err(QueryError::Cancelled));
        let result = plan(
            &state,
            SurfaceCell::new(0, 0, 0),
            SurfaceCell::new(0, 0, 0),
            0,
            20,
            false,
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
            false,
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
            false,
            |_, _, _| 1,
        )
        .expect("goal reached inside budget");
        assert_eq!(
            result,
            vec![SurfaceCell::new(0, 0, 0), SurfaceCell::new(1, 0, 0)]
        );
    }

    #[test]
    fn checked_detour_connects_an_unequal_xy_stair_step() {
        let start = SurfaceCell::new(0, 0, 0);
        let goal = SurfaceCell::new(1, 2, 1);
        let config = GraphConfig {
            max_link_cells: 1,
            max_step_cells: 1,
            horizontal_hop_cells: 2,
            max_slope: 0.7,
            ..GraphConfig::default()
        };
        let stair = state(vec![start, goal], SurfaceGraph::default(), config);
        let route =
            plan(&stair, start, goal, 0, 20, true, |_, _, _| 1).expect("checked turn connection");
        assert_eq!(route, vec![start, goal]);
        let rejected = plan(&stair, start, goal, 0, 20, true, |_, _, kind| {
            i32::from(kind != 0)
        });
        assert_eq!(rejected, Err(QueryError::Exhausted));
        let limited = state(
            vec![start, goal],
            SurfaceGraph::default(),
            GraphConfig {
                max_slope: 0.4,
                ..config
            },
        );
        assert_eq!(
            plan(&limited, start, goal, 0, 20, true, |_, _, _| 1),
            Err(QueryError::Exhausted)
        );
    }

    #[test]
    fn angled_treads() {
        let start = SurfaceCell::new(0, 0, 0);
        let config = GraphConfig {
            max_link_cells: 5,
            max_step_cells: 5,
            horizontal_hop_cells: 2,
            max_slope: 0.577350269,
            ..GraphConfig::default()
        };
        for goal in [SurfaceCell::new(4, 4, 2), SurfaceCell::new(0, 8, 4)] {
            let stairs = state(vec![start, goal], SurfaceGraph::default(), config);
            for (from, to) in [(start, goal), (goal, start)] {
                assert_eq!(
                    plan(&stairs, from, to, 0, 30, true, |_, _, _| 1).unwrap(),
                    vec![from, to]
                );
                let mut checks = 0;
                assert_eq!(
                    plan(&stairs, from, to, 0, 30, true, |_, _, kind| {
                        if kind == 0 {
                            checks += 1;
                            0
                        } else {
                            1
                        }
                    }),
                    Err(QueryError::Exhausted)
                );
                assert!(checks > 0);
                assert_eq!(
                    plan(&stairs, from, to, 0, 30, false, |_, _, _| 1),
                    Err(QueryError::Exhausted)
                );
            }
        }
    }

    #[test]
    fn tall_treads() {
        let start = SurfaceCell::new(0, 0, 0);
        let goal = SurfaceCell::new(4, 0, 2);
        let config = GraphConfig {
            max_link_cells: 5,
            max_step_cells: 5,
            horizontal_hop_cells: 2,
            max_slope: 0.577350269,
            ..GraphConfig::default()
        };
        let ramp = state(vec![start, goal], SurfaceGraph::default(), config);
        for (from, to) in [(start, goal), (goal, start)] {
            let mut checked_segments = Vec::new();
            let route = plan(&ramp, from, to, 0, 30, true, |a, b, kind| {
                if kind == 0 {
                    checked_segments.push((a, b));
                }
                1
            })
            .expect("two-cell rise has a four-cell run");
            assert_eq!(route, vec![from, to]);
            assert_eq!(checked_segments, vec![(from, to)]);
        }
        for config in [
            GraphConfig {
                max_slope: 0.4,
                ..config
            },
            GraphConfig {
                max_step_cells: 1,
                ..config
            },
        ] {
            let limited = state(vec![start, goal], SurfaceGraph::default(), config);
            assert_eq!(
                plan(&limited, start, goal, 0, 30, true, |_, _, _| 1),
                Err(QueryError::Exhausted)
            );
        }
        // Wall and missing-support decisions remain with the segment checker.
        for (from, to) in [(start, goal), (goal, start)] {
            let mut rejected = false;
            assert_eq!(
                plan(&ramp, from, to, 0, 30, true, |a, b, kind| {
                    if kind == 0 && a != b {
                        rejected = true;
                        0
                    } else {
                        1
                    }
                }),
                Err(QueryError::Exhausted)
            );
            assert!(rejected);
        }
        assert_eq!(
            plan(&ramp, start, goal, 0, 30, false, |_, _, _| 1),
            Err(QueryError::Exhausted)
        );
        assert_eq!(
            plan(&ramp, start, goal, 0, 2, true, |_, _, _| 1),
            Err(QueryError::Budget)
        );
        assert_eq!(
            plan(&ramp, start, goal, 0, 30, true, |_, _, kind| {
                if kind == 0 {
                    -1
                } else {
                    1
                }
            }),
            Err(QueryError::Cancelled)
        );
        let flat_goal = SurfaceCell::new(4, 0, 0);
        let flat_gap = state(vec![start, flat_goal], SurfaceGraph::default(), config);
        assert_eq!(
            plan(&flat_gap, start, flat_goal, 0, 30, true, |_, _, _| 1),
            Err(QueryError::Exhausted)
        );
    }

    #[test]
    #[ignore]
    fn bench_w6_mls_core() {
        use std::hint::black_box;
        use std::time::Instant;
        use crate::ground_query::{query_ground, LtMlsGroundConfig};
        use crate::route_check::{LtMlsPoint, LtMlsPose};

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
        let pstate = PlannerState::new(occupied, Vec::new(), surf_cfg, graph_cfg);
        let n_cells = pstate.artifact.surface.observed.len();
        let n_nodes = pstate.artifact.graph.nodes.len();
        let n_edges = pstate.artifact.graph.edges.len();

        let res = 0.20;
        let start = LtMlsPose {
            point: LtMlsPoint { x: 5.0 * res, y: 5.0 * res, z: 1.0 * res },
            yaw: 0.0,
            has_yaw: 0,
        };
        let goal_same = LtMlsPose {
            point: LtMlsPoint { x: 132.0 * res, y: 132.0 * res, z: 1.0 * res },
            yaw: 0.0,
            has_yaw: 0,
        };
        let goal_upper = LtMlsPose {
            point: LtMlsPoint { x: 22.0 * res, y: 122.0 * res, z: 11.0 * res },
            yaw: 0.0,
            has_yaw: 0,
        };

        let cfg_raw = LtMlsGroundConfig {
            resolution: res,
            smooth: 0,
            ..LtMlsGroundConfig::default()
        };
        let cfg_smooth = LtMlsGroundConfig {
            resolution: res,
            smooth: 1,
            ..LtMlsGroundConfig::default()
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
                false,
            )
            .unwrap();
            black_box(tree.distance(gi));
        });

        println!(
            "[W6_BENCH mls_core] cells={n_cells} nodes={n_nodes} edges={n_edges} | sparse_astar_1floor={astar_same_us:.1}us | sparse_astar_2floor={astar_multi_us:.1}us | ground_query_smoothed={smooth_same_us:.1}us | dense_surface_astar={dense_astar_us:.1}us"
        );

        // Fresh-query dense ALT benchmark across 16 diverse cross-room and cross-floor pairs
        // (proving speedup on unseen endpoints, plus reporting one-time ALT build time & RAM).
        let fresh_surface = Surface::new(&pstate);
        let t_alt = Instant::now();
        let alt_tbl = fresh_surface.alt_landmarks();
        let alt_build_ms = t_alt.elapsed().as_secs_f64() * 1e3;
        let alt_mb = (alt_tbl.dist.len() * std::mem::size_of::<[f32; ALT_LANDMARKS]>()) as f64
            / (1024.0 * 1024.0);
        let pairs = [
            (SurfaceCell::new(5, 5, 0), SurfaceCell::new(132, 132, 0)),
            (SurfaceCell::new(5, 132, 0), SurfaceCell::new(132, 5, 0)),
            (SurfaceCell::new(5, 5, 0), SurfaceCell::new(22, 122, 10)),
            (SurfaceCell::new(132, 132, 0), SurfaceCell::new(15, 15, 10)),
            (SurfaceCell::new(15, 120, 0), SurfaceCell::new(120, 15, 0)),
            (SurfaceCell::new(40, 20, 0), SurfaceCell::new(105, 115, 0)),
            (SurfaceCell::new(25, 95, 10), SurfaceCell::new(115, 35, 0)),
            (SurfaceCell::new(90, 90, 0), SurfaceCell::new(20, 20, 10)),
        ];
        let idx_pairs: Vec<(usize, usize)> = pairs
            .iter()
            .filter_map(|&(a, b)| {
                Some((
                    fresh_surface.columns.find_index(a)?,
                    fresh_surface.columns.find_index(b)?,
                ))
            })
            .collect();
        let mut total_expanded = 0usize;
        let t_fresh = Instant::now();
        for &(s_idx, g_idx) in &idx_pairs {
            let mut budget = Budget { remaining: 200_000 };
            let mut admitted: FastHashMap<u64, bool> = fast_map_with_capacity(64);
            let tree = surface_search(
                &fresh_surface,
                &[(s_idx, 0.0)],
                &[],
                Some(&[(g_idx, 0.0)]),
                false,
                &mut budget,
                None,
                &mut |_, _, _| 1,
                &mut admitted,
                false,
            )
            .unwrap();
            assert!(tree.distance(g_idx).is_finite());
            total_expanded += 200_000 - budget.remaining;
        }
        let fresh_avg_us = t_fresh.elapsed().as_secs_f64() * 1e6 / (idx_pairs.len() as f64);
        let avg_exp = total_expanded / idx_pairs.len();
        println!(
            "[W6_BENCH mls_core ALT_FRESH] pairs={} | fresh_dense_avg={fresh_avg_us:.1}us | avg_expanded={avg_exp} | alt_build={alt_build_ms:.2}ms | alt_ram={alt_mb:.2}MB",
            idx_pairs.len()
        );
    }

    // Codex witness: imported graph with under-metric edges (S-M=0.99994, S-G=1.99998, M-G=1.0)
    // must route via exact reverse Dijkstra lower bounds and return optimal S-M-G (1.99994).
    #[test]
    fn under_metric_graph_returns_optimal_route() {
        let s = SurfaceCell::new(0, 0, 0);
        let m = SurfaceCell::new(1, 0, 0);
        let g = SurfaceCell::new(2, 0, 0);
        let detour = SurfaceCell::new(1, 1, 0);
        let cells = vec![s, m, g, detour];
        let graph = SurfaceGraph {
            nodes: vec![
                Node { id: 0, cell: s },
                Node { id: 1, cell: m },
                Node { id: 2, cell: g },
            ],
            edges: vec![
                Edge { a: 0, b: 1, cost: 0.99994, corridor_offset: 0, corridor_len: 2 },
                Edge { a: 0, b: 2, cost: 1.99998, corridor_offset: 2, corridor_len: 3 },
                Edge { a: 1, b: 2, cost: 1.0, corridor_offset: 5, corridor_len: 2 },
            ],
            corridor_pool: vec![s, m, s, detour, g, m, g],
        };
        let st = state(cells, graph, GraphConfig::default());
        let route = plan(&st, s, g, 0, 100, false, |_, _, _| 1).expect("route");
        assert_eq!(
            route,
            vec![s, m, g],
            "under-metric imported graph must choose optimal S-M-G (1.99994) over S-G (1.99998)"
        );
    }

    // Prove Bidirectional ALT produces exact optimal costs (matching goal-less Dijkstra)
    // across walled multi-room maps AND obeys asymmetric directed `check(u, v, 0)` callbacks.
    #[test]
    fn bidi_alt_exact_optimality_and_asymmetric_callback() {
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
                false,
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
                false,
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
}
