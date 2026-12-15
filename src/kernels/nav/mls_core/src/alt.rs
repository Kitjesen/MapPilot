//! Parallel 2-wave 16-landmark ALT (Goldberg & Harrelson) lower-bound tables
//! using exact floor-quantized `u32` radix Dijkstra and O(patch) decrease-only
//! incremental preservation across local graph edits.

use crate::query::{CsrNodeLinks, EDGE_MASK};
use crate::stable_graph::NodeSlotOp;
use crate::{SurfaceCell, SurfaceGraph};

pub(crate) const ALT_LANDMARKS: usize = 16;
// Floor-quantized fixed-point scale (4096 ticks/cell = ~0.00024 cell resolution,
// max representable distance ~1.04M cells = ~209 km at 20 cm voxels). Rounding edge
// weights DOWN guarantees `w_q / SCALE <= w` on every edge, so exact integer triangle
// inequality gives `|D_q(L, u) - D_q(L, g)| / SCALE <= d(u, g)` with zero float drift.
const Q_SCALE: f32 = 4096.0;
pub(crate) const INV_Q_SCALE: f32 = 1.0 / Q_SCALE;
const MAX_U32_SAFE_WEIGHT: f32 = 250_000.0;

/// Zero-allocation exact 32-bit monotonic radix min-heap for `u32` Dijkstra keys.
pub(crate) struct RadixMinHeapU32 {
    buckets: [Vec<(u32, u32)>; 33],
    non_empty: u64,
    last: u32,
    len: usize,
}

impl RadixMinHeapU32 {
    pub(crate) fn new() -> Self {
        Self {
            buckets: std::array::from_fn(|_| Vec::new()),
            non_empty: 0,
            last: 0,
            len: 0,
        }
    }

    fn clear(&mut self) {
        let mut mask = self.non_empty;
        while mask != 0 {
            let b = mask.trailing_zeros() as usize;
            self.buckets[b].clear();
            mask &= mask - 1;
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
    fn pull_next_bucket(&mut self) -> (u32, u32) {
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
        let entry = if let Some(e) = self.buckets[0].pop() {
            if self.buckets[0].is_empty() {
                self.non_empty &= !1u64;
            }
            e
        } else {
            self.pull_next_bucket()
        };
        Some(entry)
    }
}

/// Precomputed 16-landmark ALT triangle-inequality table for the sparse graph.
/// Distances are stored in one 64-byte cache line (`[f32; 16]`) per node.
pub(crate) struct AltLandmarks {
    dist: Vec<[f32; ALT_LANDMARKS]>,
    pub(crate) count: usize,
    valid_mask: u16,
    all_finite: bool,
    has_slack: bool,
    slack: [f32; ALT_LANDMARKS],
    max_dist: f32,
    eps: f32,
    patches: u8,
}

pub(crate) struct PackedQuantizedCsr {
    pub(crate) offsets: Vec<u32>,
    pub(crate) edges: Vec<(u32, u32)>,
}

#[inline(always)]
pub(crate) fn quantize_weight_floor(w: f32) -> u32 {
    if !w.is_finite() || w <= 0.0 {
        0
    } else if w >= MAX_U32_SAFE_WEIGHT {
        (MAX_U32_SAFE_WEIGHT * Q_SCALE) as u32
    } else {
        (w * Q_SCALE).floor() as u32
    }
}

impl PackedQuantizedCsr {
    fn from_graph(graph: &SurfaceGraph, links: &CsrNodeLinks) -> Self {
        let n = graph.nodes.len();
        let mut offsets = Vec::with_capacity(n + 1);
        let mut edges = Vec::with_capacity(graph.edges.len().saturating_mul(2));
        offsets.push(0u32);
        for u in 0..n {
            for &(v_u32, edge_and_rev) in links.neighbors(u) {
                let e = (edge_and_rev & EDGE_MASK) as usize;
                edges.push((v_u32, quantize_weight_floor(graph.edges[e].cost)));
            }
            offsets.push(edges.len() as u32);
        }
        Self { offsets, edges }
    }
}

pub(crate) fn run_sparse_dijkstra_q(
    src: usize,
    csr: &PackedQuantizedCsr,
    cur_dist: &mut [u32],
    heap: &mut RadixMinHeapU32,
) -> u32 {
    cur_dist.fill(u32::MAX);
    heap.clear();
    cur_dist[src] = 0;
    heap.push(0, src as u32);
    let mut local_max = 0u32;
    let offsets = csr.offsets.as_slice();
    let edges = csr.edges.as_slice();
    while let Some((d, u_u32)) = heap.pop() {
        let u = u_u32 as usize;
        if d > cur_dist[u] {
            continue;
        }
        if d > local_max {
            local_max = d;
        }
        let start = offsets[u] as usize;
        let end = offsets[u + 1] as usize;
        for &(v_u32, wq) in &edges[start..end] {
            let v = v_u32 as usize;
            let nd = d.saturating_add(wq);
            if nd < cur_dist[v] {
                cur_dist[v] = nd;
                heap.push(nd, v_u32);
            }
        }
    }
    local_max
}

pub(crate) fn run_wave_parallel(
    seeds: &[usize],
    csr: &PackedQuantizedCsr,
    n_threads: usize,
) -> (Vec<Vec<u32>>, u32) {
    let n = csr.offsets.len().saturating_sub(1);
    let k_cnt = seeds.len();
    let mut cols: Vec<Vec<u32>> = vec![Vec::new(); k_cnt];
    let mut col_max = vec![0u32; k_cnt];
    let threads = n_threads.min(k_cnt).max(1);
    let chunk = k_cnt.div_ceil(threads);
    std::thread::scope(|scope| {
        let mut c_slices: Vec<&mut [Vec<u32>]> = cols.chunks_mut(chunk).collect();
        let mut m_slices: Vec<&mut [u32]> = col_max.chunks_mut(chunk).collect();
        for (tid, (cs, ms)) in c_slices.drain(..).zip(m_slices.drain(..)).enumerate() {
            let base = tid * chunk;
            scope.spawn(move || {
                let mut heap = RadixMinHeapU32::new();
                for (off, (col_out, max_out)) in cs.iter_mut().zip(ms.iter_mut()).enumerate() {
                    let src = seeds[base + off];
                    col_out.resize(n, u32::MAX);
                    *max_out = run_sparse_dijkstra_q(src, csr, col_out, &mut heap);
                }
            });
        }
    });
    let max_q = col_max.into_iter().max().unwrap_or(0);
    (cols, max_q)
}

/// Compute the largest connected component `(comp_id, size)` in O(N) using a
/// flat counter array when component IDs are dense (avoiding 300k-key HashMaps on
/// fragmented cave clouds).
fn largest_component(component_id: &[u32]) -> (Option<u32>, usize) {
    let mut max_c = 0u32;
    let mut any = false;
    for &c in component_id {
        if c != u32::MAX {
            any = true;
            if c > max_c {
                max_c = c;
            }
        }
    }
    if !any {
        return (None, 0);
    }
    let dense_len = (max_c as usize).saturating_add(1);
    if dense_len <= component_id.len().saturating_mul(2).max(1024) {
        let mut counts = vec![0u32; dense_len];
        let mut best_c = 0u32;
        let mut best_cnt = 0u32;
        for &c in component_id {
            if c != u32::MAX {
                let cnt = &mut counts[c as usize];
                *cnt += 1;
                if *cnt > best_cnt {
                    best_cnt = *cnt;
                    best_c = c;
                }
            }
        }
        return (Some(best_c), best_cnt as usize);
    }
    let mut comp_counts = crate::fast_grid::fast_map_with_capacity::<u32, usize>(64);
    for &c in component_id {
        if c != u32::MAX {
            *comp_counts.entry(c).or_insert(0) += 1;
        }
    }
    match comp_counts.into_iter().max_by_key(|&(_, cnt)| cnt) {
        Some((c, cnt)) => (Some(c), cnt),
        None => (None, 0),
    }
}

/// Pick up to 8 geometrically extreme nodes inside the largest connected component
/// in O(N) for Wave-1 parallel Dijkstra seeding.
fn pick_wave1_seeds(
    graph: &SurfaceGraph,
    component_id: &[u32],
    main_comp: Option<u32>,
    chosen: &mut [bool],
) -> Vec<usize> {
    let n = graph.nodes.len();

    let mut best_val = [i64::MIN; 10];
    let mut best_idx = [usize::MAX; 10];
    for (i, node) in graph.nodes.iter().enumerate() {
        if main_comp.is_some_and(|mc| component_id.get(i).copied() != Some(mc)) {
            continue;
        }
        let x = i64::from(node.cell.x);
        let y = i64::from(node.cell.y);
        let z = i64::from(node.cell.z);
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
    // Prioritize Z extremes first (multi-floor garages/buildings), then XY octagon.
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
    if seeds.is_empty() && n > 0 {
        chosen[0] = true;
        seeds.push(0);
    }
    seeds
}

/// Pick up to `want` Wave-2 landmarks maximizing graph distance from Wave-1 landmarks
/// while enforcing spatial separation so parallel seeds cover distinct wings/floors.
fn pick_wave2_seeds(
    graph: &SurfaceGraph,
    min_dist: &[u32],
    chosen: &mut [bool],
    want: usize,
) -> Vec<usize> {
    let n = graph.nodes.len();
    if want == 0 || n == 0 {
        return Vec::new();
    }
    let mut max_finite = 0u32;
    let mut min_x = i32::MAX;
    let mut max_x = i32::MIN;
    let mut min_y = i32::MAX;
    let mut max_y = i32::MIN;
    for (i, &d) in min_dist.iter().enumerate() {
        if d != u32::MAX && d > max_finite {
            max_finite = d;
        }
        let c = graph.nodes[i].cell;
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
    let mut unreached: Option<usize> = None;
    for (i, &d) in min_dist.iter().enumerate() {
        if chosen[i] {
            continue;
        }
        if d != u32::MAX {
            if d >= thresh {
                cands.push((d, i));
            }
        } else if unreached.is_none() {
            unreached = Some(i);
        }
    }
    cands.sort_unstable_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));

    let mut seeds: Vec<usize> = Vec::with_capacity(want);
    let mut seed_cells: Vec<SurfaceCell> = Vec::with_capacity(want);
    for &(_, idx) in &cands {
        if seeds.len() >= want {
            break;
        }
        let c = graph.nodes[idx].cell;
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
    if seeds.len() < want {
        if let Some(u) = unreached {
            if !chosen[u] {
                chosen[u] = true;
                seeds.push(u);
            }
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

#[inline(always)]
pub(crate) fn q_to_f32(q: u32) -> f32 {
    if q == u32::MAX {
        f32::INFINITY
    } else {
        (q as f32) * INV_Q_SCALE
    }
}

impl AltLandmarks {
    pub(crate) fn build_sparse(
        graph: &SurfaceGraph,
        links: &CsrNodeLinks,
        component_id: &[u32],
    ) -> Self {
        let n = graph.nodes.len();
        let (main_comp, main_comp_size) = largest_component(component_id);
        // Fragmented multi-hundred-thousand-node clouds whose largest connected component
        // is small (< 2048 nodes) search in < 2 ms without ALT; skip allocating a huge table.
        if n == 0 || (n >= 4096 && main_comp_size < 2048) {
            return Self {
                dist: Vec::new(),
                count: 0,
                valid_mask: 0,
                all_finite: true,
                has_slack: false,
                slack: [0.0; ALT_LANDMARKS],
                max_dist: 0.0,
                eps: 1e-5,
                patches: 0,
            };
        }
        let n_threads = std::thread::available_parallelism()
            .map(|c| c.get())
            .unwrap_or(1)
            .clamp(1, 8);
        let csr = PackedQuantizedCsr::from_graph(graph, links);

        if n >= 2048 && n_threads >= 2 {
            let mut chosen = vec![false; n];
            let wave1 = pick_wave1_seeds(graph, component_id, main_comp, &mut chosen);
            let (cols1, max1) = run_wave_parallel(&wave1, &csr, n_threads);
            let mut min_dist = vec![u32::MAX; n];
            for col in &cols1 {
                for (md, &d) in min_dist.iter_mut().zip(col.iter()) {
                    if d < *md {
                        *md = d;
                    }
                }
            }
            let want2 = ALT_LANDMARKS.saturating_sub(cols1.len());
            let wave2 = pick_wave2_seeds(graph, &min_dist, &mut chosen, want2);
            let (cols2, max2) = if wave2.is_empty() {
                (Vec::new(), 0u32)
            } else {
                run_wave_parallel(&wave2, &csr, n_threads)
            };

            let count = (cols1.len() + cols2.len()).min(ALT_LANDMARKS);
            let mut all_cols: Vec<&[u32]> = Vec::with_capacity(count);
            for col in cols1.iter().chain(cols2.iter()).take(count) {
                all_cols.push(col.as_slice());
            }
            let mut dist = vec![[f32::INFINITY; ALT_LANDMARKS]; n];
            let chunk_n = n.div_ceil(n_threads);
            let all_finite = std::thread::scope(|scope| {
                let mut handles = Vec::with_capacity(n_threads);
                let cols_ref = all_cols.as_slice();
                for (tid, out_chunk) in dist.chunks_mut(chunk_n).enumerate() {
                    let base = tid * chunk_n;
                    handles.push(scope.spawn(move || {
                        let mut fin = count == ALT_LANDMARKS;
                        for (off, row) in out_chunk.iter_mut().enumerate() {
                            let idx = base + off;
                            for (k, col) in cols_ref.iter().enumerate() {
                                let q = col[idx];
                                row[k] = q_to_f32(q);
                                if fin && q == u32::MAX {
                                    fin = false;
                                }
                            }
                        }
                        fin
                    }));
                }
                handles
                    .into_iter()
                    .all(|h| h.join().expect("alt transpose worker panicked"))
            });
            let max_dist = (max1.max(max2) as f32) * INV_Q_SCALE;
            let eps = (4.0 * f32::EPSILON * max_dist).max(1e-5);
            let valid_mask = if count >= 16 { u16::MAX } else { (1u16 << count) - 1 };
            return Self {
                dist,
                count,
                valid_mask,
                all_finite,
                has_slack: false,
                slack: [0.0; ALT_LANDMARKS],
                max_dist,
                eps,
                patches: 0,
            };
        }

        // Small graphs or single-core hosts: sequential farthest-point landmark selection.
        let mut heap = RadixMinHeapU32::new();
        let mut cur_dist = vec![u32::MAX; n];
        run_sparse_dijkstra_q(0, &csr, &mut cur_dist, &mut heap);
        let mut next_lm = 0usize;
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
            let lm_max = run_sparse_dijkstra_q(next_lm, &csr, &mut cur_dist, &mut heap);
            if lm_max > max_q {
                max_q = lm_max;
            }
            for ((row, &q), md) in dist
                .iter_mut()
                .zip(cur_dist.iter())
                .zip(min_dist.iter_mut())
            {
                row[k] = q_to_f32(q);
                if q < *md {
                    *md = q;
                }
            }
            count = k + 1;
            let mut far_idx = usize::MAX;
            let mut far_d = 0u32;
            let mut unreached = usize::MAX;
            for i in 0..n {
                if chosen[i] {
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
        let max_dist_f32 = (max_q as f32) * INV_Q_SCALE;
        let all_finite = count == ALT_LANDMARKS
            && dist.iter().all(|row| row.iter().all(|v| v.is_finite()));
        let eps = (4.0 * f32::EPSILON * max_dist_f32).max(1e-5);
        let valid_mask = if count >= 16 { u16::MAX } else { (1u16 << count) - 1 };
        Self {
            dist,
            count,
            valid_mask,
            all_finite,
            has_slack: false,
            slack: [0.0; ALT_LANDMARKS],
            max_dist: max_dist_f32,
            eps,
            patches: 0,
        }
    }

    /// Exact O(local patch) incremental preservation of ALT potentials after
    /// `Surface::apply_incremental_patch`.
    ///
    /// Admissibility proof: on any simple path `P`, each edge `e` appears at most once.
    /// After locally relaxing newly created nodes `dirty_slots`, summing any remaining
    /// edge violation `delta_k(e) = max(0, |p_k(a) - p_k(b)| - w(e))` over upserted/dirty
    /// edges into `slack[k]` guarantees `|p_k(u) - p_k(g)| - slack[k] <= cost(P)` for
    /// EVERY simple path `P` in `G'` with zero global graph propagation.
    pub(crate) fn try_patch_incremental(
        &mut self,
        graph: &SurfaceGraph,
        links: &CsrNodeLinks,
        node_ops: &[NodeSlotOp],
        upserted_edge_slots: &[usize],
        id_to_slot: &[u32],
    ) -> bool {
        const MAX_PATCH_COUNT: u8 = 16;
        const MAX_DIRTY_NODES: usize = 2048;
        const MAX_INF_BRIDGE: usize = 2048;
        const MIN_VALID_LANDMARKS: u32 = 6;
        let max_slack_per_lm = (self.max_dist * 0.25).clamp(24.0, 128.0);
        if self.count == 0
            || self.patches >= MAX_PATCH_COUNT
            || self.valid_mask.count_ones() < MIN_VALID_LANDMARKS.min(self.count as u32)
        {
            return false;
        }
        let mut dirty_slots: Vec<u32> = Vec::new();
        for &op in node_ops {
            match op {
                NodeSlotOp::Remove { slot, .. } => {
                    if slot >= self.dist.len() {
                        return false;
                    }
                    let old_last = self.dist.len() - 1;
                    self.dist.swap_remove(slot);
                    for s in &mut dirty_slots {
                        if *s == slot as u32 {
                            *s = u32::MAX;
                        } else if *s == old_last as u32 {
                            *s = slot as u32;
                        }
                    }
                }
                NodeSlotOp::Upsert { slot, .. } => {
                    if slot < self.dist.len() {
                        self.dist[slot] = [f32::INFINITY; ALT_LANDMARKS];
                    } else if slot == self.dist.len() {
                        self.dist.push([f32::INFINITY; ALT_LANDMARKS]);
                    } else {
                        return false;
                    }
                    dirty_slots.push(slot as u32);
                }
            }
        }
        if self.dist.len() != graph.nodes.len() {
            return false;
        }
        dirty_slots.retain(|&s| (s as usize) < self.dist.len());
        dirty_slots.sort_unstable();
        dirty_slots.dedup();
        if dirty_slots.len() > MAX_DIRTY_NODES {
            return false;
        }

        // Deduplicated list of upserted + dirty-incident undirected edges `(lo, hi, wq)`.
        let mut check_edges: Vec<(u32, u32, u32)> =
            Vec::with_capacity(upserted_edge_slots.len() + dirty_slots.len() * 6);
        for &slot in upserted_edge_slots {
            let Some(edge) = graph.edges.get(slot) else {
                return false;
            };
            let a = id_to_slot
                .get(edge.a as usize)
                .copied()
                .filter(|&s| s != u32::MAX);
            let b = id_to_slot
                .get(edge.b as usize)
                .copied()
                .filter(|&s| s != u32::MAX);
            let (Some(au), Some(bu)) = (a, b) else {
                return false;
            };
            let (lo, hi) = if au <= bu { (au, bu) } else { (bu, au) };
            check_edges.push((lo, hi, quantize_weight_floor(edge.cost)));
        }
        for &u_u32 in &dirty_slots {
            for &(v_u32, edge_and_rev) in links.neighbors(u_u32 as usize) {
                let e = (edge_and_rev & EDGE_MASK) as usize;
                let (lo, hi) = if u_u32 <= v_u32 {
                    (u_u32, v_u32)
                } else {
                    (v_u32, u_u32)
                };
                check_edges.push((lo, hi, quantize_weight_floor(graph.edges[e].cost)));
            }
        }
        if check_edges.is_empty() {
            return true;
        }
        check_edges.sort_unstable_by(|a, b| (a.0, a.1, a.2).cmp(&(b.0, b.1, b.2)));
        check_edges.dedup_by(|a, b| a.0 == b.0 && a.1 == b.1);

        let f32_to_q = |v: f32| -> u32 {
            if v.is_finite() {
                (v * Q_SCALE).round() as u32
            } else {
                u32::MAX
            }
        };

        let mut dirty_set = crate::fast_grid::fast_set_with_capacity::<u32>(dirty_slots.len());
        for &u in &dirty_slots {
            dirty_set.insert(u);
        }
        let mut heap = RadixMinHeapU32::new();
        let mut local_q = crate::fast_grid::fast_map_with_capacity::<u32, u32>(dirty_slots.len() * 2);
        let mut newly_bridged: Vec<u32> = Vec::new();
        let mut any_non_finite = !self.all_finite;
        let mut new_max_dist = self.max_dist;
        let mut mask_iter = self.valid_mask;
        let min_keep = MIN_VALID_LANDMARKS.min(self.count as u32);
        while mask_iter != 0 {
            let k = mask_iter.trailing_zeros() as usize;
            mask_iter &= mask_iter - 1;

            // Bounded local Dijkstra over `dirty_slots` and any newly bridged previously-`INF`
            // pockets: O((|dirty| + |bridged|) log N) with zero global graph propagation.
            heap.clear();
            local_q.clear();
            newly_bridged.clear();
            let mut bridged_inf = false;
            for &(au, bu, wq) in &check_edges {
                let da = f32_to_q(self.dist[au as usize][k]);
                let db = f32_to_q(self.dist[bu as usize][k]);
                if da != u32::MAX && (db == u32::MAX || dirty_set.contains(&bu)) {
                    let cand = da.saturating_add(wq);
                    let cur = local_q.get(&bu).copied().unwrap_or(u32::MAX);
                    if cand < cur {
                        local_q.insert(bu, cand);
                        heap.push(cand, bu);
                    }
                } else if db != u32::MAX && (da == u32::MAX || dirty_set.contains(&au)) {
                    let cand = db.saturating_add(wq);
                    let cur = local_q.get(&au).copied().unwrap_or(u32::MAX);
                    if cand < cur {
                        local_q.insert(au, cand);
                        heap.push(cand, au);
                    }
                }
            }
            while let Some((d, u_u32)) = heap.pop() {
                if local_q.get(&u_u32).copied().unwrap_or(u32::MAX) < d {
                    continue;
                }
                let u = u_u32 as usize;
                let was_inf = !self.dist[u][k].is_finite();
                if was_inf && !dirty_set.contains(&u_u32) {
                    if newly_bridged.len() >= MAX_INF_BRIDGE {
                        bridged_inf = true;
                        break;
                    }
                    newly_bridged.push(u_u32);
                }
                let df = q_to_f32(d);
                self.dist[u][k] = df;
                if df > new_max_dist {
                    new_max_dist = df;
                }
                for &(v_u32, edge_and_rev) in links.neighbors(u) {
                    let v = v_u32 as usize;
                    let v_allow = !self.dist[v][k].is_finite()
                        || dirty_set.contains(&v_u32)
                        || local_q.contains_key(&v_u32);
                    if !v_allow {
                        continue;
                    }
                    let e = (edge_and_rev & EDGE_MASK) as usize;
                    let cand = d.saturating_add(quantize_weight_floor(graph.edges[e].cost));
                    let cur = local_q.get(&v_u32).copied().unwrap_or(u32::MAX);
                    if cand < cur {
                        local_q.insert(v_u32, cand);
                        heap.push(cand, v_u32);
                    }
                }
            }
            if bridged_inf {
                for &u in &newly_bridged {
                    self.dist[u as usize][k] = f32::INFINITY;
                }
                self.valid_mask &= !(1u16 << k);
                if self.valid_mask.count_ones() < min_keep {
                    return false;
                }
                continue;
            }

            // Sum any remaining triangle violation across the local patch & newly bridged boundary.
            let mut extra_q: u64 = 0;
            for &(au, bu, wq) in &check_edges {
                let da = f32_to_q(self.dist[au as usize][k]);
                let db = f32_to_q(self.dist[bu as usize][k]);
                match (da != u32::MAX, db != u32::MAX) {
                    (false, false) => {}
                    (true, true) => {
                        let diff = da.abs_diff(db);
                        if diff > wq {
                            extra_q += u64::from(diff - wq);
                        }
                    }
                    _ => {
                        bridged_inf = true;
                        break;
                    }
                }
            }
            if !bridged_inf && !newly_bridged.is_empty() {
                for &u_u32 in &newly_bridged {
                    let du = f32_to_q(self.dist[u_u32 as usize][k]);
                    for &(v_u32, edge_and_rev) in links.neighbors(u_u32 as usize) {
                        if local_q.contains_key(&v_u32) || dirty_set.contains(&v_u32) {
                            continue;
                        }
                        let dv = f32_to_q(self.dist[v_u32 as usize][k]);
                        if dv == u32::MAX {
                            bridged_inf = true;
                            break;
                        }
                        let e = (edge_and_rev & EDGE_MASK) as usize;
                        let wq = quantize_weight_floor(graph.edges[e].cost);
                        let diff = du.abs_diff(dv);
                        if diff > wq {
                            extra_q += u64::from(diff - wq);
                        }
                    }
                    if bridged_inf {
                        break;
                    }
                }
            }
            let next_slack = self.slack[k] + (extra_q as f32) * INV_Q_SCALE;
            if bridged_inf || next_slack > max_slack_per_lm {
                self.valid_mask &= !(1u16 << k);
                if self.valid_mask.count_ones() < min_keep {
                    return false;
                }
                continue;
            }
            if extra_q > 0 {
                self.slack[k] = next_slack;
                self.has_slack = true;
            }
            if !any_non_finite {
                for &u in &dirty_slots {
                    if !self.dist[u as usize][k].is_finite() {
                        any_non_finite = true;
                        break;
                    }
                }
            }
        }
        let all_valid_mask = if self.count >= 16 {
            u16::MAX
        } else {
            (1u16 << self.count) - 1
        };
        self.all_finite = !any_non_finite && self.valid_mask == all_valid_mask;
        self.max_dist = new_max_dist;
        self.patches = self.patches.saturating_add(1);
        self.eps = (4.0 * f32::EPSILON * new_max_dist).max(1e-5);
        true
    }

    /// Precompute O(16) exact multi-target ALT bounds `(min_g (d(L,g) + e_g), max_g (d(L,g) - e_g))`.
    pub(crate) fn prepare_multi_target(
        &self,
        goal_nodes: &[(usize, SurfaceCell, f32)],
    ) -> ([f32; ALT_LANDMARKS], [f32; ALT_LANDMARKS], u16) {
        let mut min_plus = [f32::INFINITY; ALT_LANDMARKS];
        let mut max_minus = [f32::NEG_INFINITY; ALT_LANDMARKS];
        let mut active_mask = 0u16;
        let mut valid = self.valid_mask;
        while valid != 0 {
            let k = valid.trailing_zeros() as usize;
            valid &= valid - 1;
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
                if self.has_slack {
                    // Fold exact per-landmark slack directly into target bounds (zero hot-loop cost!).
                    let s = self.slack[k];
                    min_plus[k] -= s;
                    max_minus[k] += s;
                }
                active_mask |= 1u16 << k;
            }
        }
        (min_plus, max_minus, active_mask)
    }

    #[inline(always)]
    pub(crate) fn lower_bound_multi_f32(
        &self,
        u: usize,
        min_plus: &[f32; ALT_LANDMARKS],
        max_minus: &[f32; ALT_LANDMARKS],
        active_mask: u16,
    ) -> f32 {
        let node_l = &self.dist[u];
        let mut best = 0.0_f32;
        let full_mask = if ALT_LANDMARKS >= 16 {
            u16::MAX
        } else {
            (1u16 << ALT_LANDMARKS) - 1
        };
        if active_mask == full_mask && self.all_finite {
            for k in 0..ALT_LANDMARKS {
                let du = node_l[k];
                let d1 = min_plus[k] - du;
                let d2 = du - max_minus[k];
                let d = if d1 > d2 { d1 } else { d2 };
                if d > best {
                    best = d;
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
                    let d2 = du - max_minus[k];
                    let d = if d1 > d2 { d1 } else { d2 };
                    if d > best {
                        best = d;
                    }
                }
            }
        }
        // Subtract floating-point ULP margin so `alt_h <= true_dist` holds strictly
        // with zero overestimation, keeping `sparse_search` pruning exact at `1e-6`.
        (best - self.eps).max(0.0)
    }
}
