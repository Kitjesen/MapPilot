//! ALT (Goldberg & Harrelson) landmark lower-bound tables and exact f64 radix Dijkstra heap.

use crate::{SurfaceCell, SurfaceGraph};

use super::surface::Surface;
use super::EDGE_MASK;

pub(super) const ALT_LANDMARKS: usize = 16;

/// Zero-allocation exact 64-bit monotonic radix min-heap for `f64` Dijkstra keys.
struct RadixMinHeapF64 {
    buckets: [Vec<(u64, u32)>; 65],
    non_empty: u128,
    last: u64,
    len: usize,
}

impl RadixMinHeapF64 {
    fn new() -> Self {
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
    fn bucket_of(key: u64, last: u64) -> usize {
        let diff = key ^ last;
        if diff == 0 {
            0
        } else {
            (64 - diff.leading_zeros()) as usize
        }
    }

    #[inline(always)]
    fn push(&mut self, cost: f64, node: u32) {
        let raw = if cost <= 0.0 { 0u64 } else { cost.to_bits() };
        let key = raw.max(self.last);
        let b = Self::bucket_of(key, self.last);
        self.buckets[b].push((key, node));
        self.non_empty |= 1u128 << b;
        self.len += 1;
    }

    #[cold]
    #[inline(never)]
    fn pull_next_bucket(&mut self) -> (u64, u32) {
        let bi = (self.non_empty >> 1).trailing_zeros() as usize + 1;
        self.non_empty &= !(1u128 << bi);
        if self.buckets[bi].len() == 1 {
            let entry = self.buckets[bi].pop().unwrap();
            self.last = entry.0;
            return entry;
        }
        let mut new_min = u64::MAX;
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
            mask |= 1u128 << nb;
        }
        self.buckets[bi] = pulled;
        let entry = self.buckets[0].pop().unwrap();
        if self.buckets[0].is_empty() {
            mask &= !1u128;
        }
        self.non_empty = mask;
        entry
    }

    #[inline(always)]
    fn pop(&mut self) -> Option<(f64, u32)> {
        if self.len == 0 {
            return None;
        }
        self.len -= 1;
        let (k, n) = if let Some(entry) = self.buckets[0].pop() {
            if self.buckets[0].is_empty() {
                self.non_empty &= !1u128;
            }
            entry
        } else {
            self.pull_next_bucket()
        };
        Some((f64::from_bits(k), n))
    }
}

/// Precomputed 16-landmark ALT (Goldberg & Harrelson) triangle-inequality table.
/// Distances are computed via exact `f64` Dijkstra and stored in one 64-byte cache line
/// (`[f32; 16]`) per cell with a single map-wide additive rounding margin `eps`, ensuring
/// 100% admissibility with zero multiplicative slope distortion.
pub(super) struct AltLandmarks {
    pub(super) dist: Vec<[f32; ALT_LANDMARKS]>,
    pub(super) count: usize,
    pub(super) symmetric: bool,
    pub(super) all_finite: bool,
    pub(super) max_dist: f32,
    eps: f32,
}

impl AltLandmarks {
    fn build_from_runner<A, R>(n: usize, symmetric: bool, is_allowed: A, mut run_dijkstra: R) -> Self
    where
        A: Fn(usize) -> bool,
        R: FnMut(usize, &mut [f64], &mut RadixMinHeapF64),
    {
        if n == 0 {
            return Self {
                dist: Vec::new(),
                count: 0,
                symmetric,
                all_finite: true,
                max_dist: 0.0,
                eps: 1e-5,
            };
        }
        let Some(first_allowed) = (0..n).find(|&i| is_allowed(i)) else {
            return Self {
                dist: Vec::new(),
                count: 0,
                symmetric,
                all_finite: false,
                max_dist: 0.0,
                eps: 1e-5,
            };
        };

        let mut heap = RadixMinHeapF64::new();
        let mut cur_dist = vec![f64::INFINITY; n];

        // Pick peripheral landmark 0 via one farthest-point warm pass from `first_allowed`.
        run_dijkstra(first_allowed, &mut cur_dist, &mut heap);
        let mut next_lm = first_allowed;
        let mut best_d = -1.0_f64;
        for (i, &d) in cur_dist.iter().enumerate() {
            if d.is_finite() && d > best_d {
                best_d = d;
                next_lm = i;
            }
        }

        let mut dist = vec![[f32::INFINITY; ALT_LANDMARKS]; n];
        let mut min_dist = vec![f64::INFINITY; n];
        let mut chosen = vec![false; n];
        let mut count = 0usize;
        let mut max_dist = 0.0_f64;

        for k in 0..ALT_LANDMARKS {
            if chosen[next_lm] {
                break;
            }
            chosen[next_lm] = true;
            run_dijkstra(next_lm, &mut cur_dist, &mut heap);
            for ((row, &d), min_d) in dist.iter_mut().zip(cur_dist.iter()).zip(min_dist.iter_mut()) {
                row[k] = d as f32;
                if d.is_finite() && d > max_dist {
                    max_dist = d;
                }
                if d < *min_d {
                    *min_d = d;
                }
            }
            count = k + 1;

            let mut far_idx = usize::MAX;
            let mut far_d = 0.0_f64;
            let mut unreached_idx = usize::MAX;
            let mut unreached_cnt = 0usize;
            for i in 0..n {
                if chosen[i] || !is_allowed(i) {
                    continue;
                }
                let md = min_dist[i];
                if md.is_finite() {
                    if md > far_d {
                        far_d = md;
                        far_idx = i;
                    }
                } else {
                    if unreached_idx == usize::MAX {
                        unreached_idx = i;
                    }
                    unreached_cnt += 1;
                }
            }
            if far_idx != usize::MAX && (unreached_cnt == 0 || (k & 3) != 3) {
                next_lm = far_idx;
            } else if unreached_idx != usize::MAX {
                next_lm = unreached_idx;
            } else {
                break;
            }
        }

        let all_finite = count == ALT_LANDMARKS
            && dist
                .iter()
                .enumerate()
                .all(|(i, row)| !is_allowed(i) || row.iter().all(|v| v.is_finite()));
        // 4 ULPs at map diameter absorbs both `d(L, u)` and `d(L, g)` f32 rounding strictly.
        let max_dist_f32 = max_dist as f32;
        let eps = (4.0 * f32::EPSILON * max_dist_f32).max(1e-5);

        Self {
            dist,
            count,
            symmetric,
            all_finite,
            max_dist: max_dist_f32,
            eps,
        }
    }

    fn select_dense_landmarks(surface: &Surface, allowed_flags: &[bool]) -> Vec<usize> {
        let n_nodes = surface.node_cells.len();
        if n_nodes < ALT_LANDMARKS {
            return Vec::new();
        }
        let node_allowed: Vec<bool> = surface
            .node_cells
            .iter()
            .map(|&c| allowed_flags.get(c as usize).copied().unwrap_or(false))
            .collect();
        let Some(first_node) = node_allowed.iter().position(|&ok| ok) else {
            return Vec::new();
        };
        let links = &surface.node_links;
        let cells = &surface.cells;
        let node_cells = &surface.node_cells;
        let run_sparse = |src: usize, cur_dist: &mut [f64], heap: &mut RadixMinHeapF64| {
            cur_dist.fill(f64::INFINITY);
            heap.clear();
            cur_dist[src] = 0.0;
            heap.push(0.0, src as u32);
            while let Some((d, u_u32)) = heap.pop() {
                let u = u_u32 as usize;
                if d > cur_dist[u] {
                    continue;
                }
                let cu = cells[node_cells[u] as usize];
                for &(v_u32, _) in links.neighbors(u) {
                    let v = v_u32 as usize;
                    if !node_allowed[v] {
                        continue;
                    }
                    let cv = cells[node_cells[v] as usize];
                    let dx = (cv.x - cu.x) as f64;
                    let dy = (cv.y - cu.y) as f64;
                    let dz = (cv.z - cu.z) as f64;
                    let w = (dx * dx + dy * dy + dz * dz).sqrt().max(1e-3);
                    let nd = d + w;
                    if nd < cur_dist[v] {
                        cur_dist[v] = nd;
                        heap.push(nd, v_u32);
                    }
                }
            }
        };

        let mut heap = RadixMinHeapF64::new();
        let mut cur_dist = vec![f64::INFINITY; n_nodes];
        run_sparse(first_node, &mut cur_dist, &mut heap);
        let mut next_lm = first_node;
        let mut best_d = -1.0_f64;
        for (i, &d) in cur_dist.iter().enumerate() {
            if d.is_finite() && d > best_d {
                best_d = d;
                next_lm = i;
            }
        }

        let mut min_dist = vec![f64::INFINITY; n_nodes];
        let mut chosen = vec![false; n_nodes];
        let mut landmarks = Vec::with_capacity(ALT_LANDMARKS);
        for k in 0..ALT_LANDMARKS {
            if chosen[next_lm] {
                break;
            }
            chosen[next_lm] = true;
            let cell = node_cells[next_lm] as usize;
            if !landmarks.contains(&cell) {
                landmarks.push(cell);
            }
            run_sparse(next_lm, &mut cur_dist, &mut heap);
            for (md, &d) in min_dist.iter_mut().zip(cur_dist.iter()) {
                if d < *md {
                    *md = d;
                }
            }
            let mut far_idx = usize::MAX;
            let mut far_d = 0.0_f64;
            let mut unreached_idx = usize::MAX;
            let mut unreached_cnt = 0usize;
            for i in 0..n_nodes {
                if chosen[i] || !node_allowed[i] {
                    continue;
                }
                let md = min_dist[i];
                if md.is_finite() {
                    if md > far_d {
                        far_d = md;
                        far_idx = i;
                    }
                } else {
                    if unreached_idx == usize::MAX {
                        unreached_idx = i;
                    }
                    unreached_cnt += 1;
                }
            }
            if far_idx != usize::MAX && (unreached_cnt == 0 || (k & 3) != 3) {
                next_lm = far_idx;
            } else if unreached_idx != usize::MAX {
                next_lm = unreached_idx;
            } else {
                break;
            }
        }
        landmarks
    }

    pub(super) fn build_dense(surface: &Surface) -> Self {
        let n = surface.cells.len();
        let csr = surface.adjacency();
        let mut symmetric = true;
        // Precompute weighted CSR adjacency once across all landmark Dijkstras.
        let mut offsets = Vec::with_capacity(n + 1);
        let mut weighted_edges: Vec<(u32, f64)> = Vec::with_capacity(csr.edge_count());
        let mut allowed_flags = vec![false; n];
        offsets.push(0u32);
        for (u, flag) in allowed_flags.iter_mut().enumerate() {
            let u_ok = surface.allowed(u);
            *flag = u_ok;
            if u_ok {
                for &(v_u32, base) in csr.neighbors(u) {
                    let v = v_u32 as usize;
                    if !surface.allowed(v) {
                        continue;
                    }
                    if symmetric && !csr.has_edge(v, u as u32) {
                        symmetric = false;
                    }
                    weighted_edges.push((v_u32, f64::from(surface.cost(u, v, base))));
                }
            }
            offsets.push(weighted_edges.len() as u32);
        }

        let cores = std::thread::available_parallelism()
            .map(|c| c.get())
            .unwrap_or(1);
        let landmarks = if n >= 2048 && cores >= 2 {
            Self::select_dense_landmarks(surface, &allowed_flags)
        } else {
            Vec::new()
        };
        if landmarks.len() >= 4 {
            let count = landmarks.len().min(ALT_LANDMARKS);
            let n_threads = (cores / 2).clamp(1, 8).min(count).max(1);
            let mut cols: Vec<Vec<f32>> = vec![vec![f32::INFINITY; n]; count];
            let mut col_max = vec![0.0_f64; count];
            let offsets_ref = &offsets;
            let edges_ref = &weighted_edges;
            let lm_ref = &landmarks[..count];
            let chunk = count.div_ceil(n_threads);
            std::thread::scope(|s| {
                let mut col_slices: Vec<&mut [Vec<f32>]> = cols.chunks_mut(chunk).collect();
                let mut max_slices: Vec<&mut [f64]> = col_max.chunks_mut(chunk).collect();
                for (tid, (c_slice, m_slice)) in
                    col_slices.drain(..).zip(max_slices.drain(..)).enumerate()
                {
                    let base_k = tid * chunk;
                    s.spawn(move || {
                        let mut heap = RadixMinHeapF64::new();
                        let mut cur_dist = vec![f64::INFINITY; n];
                        for (local_i, (col_out, max_out)) in
                            c_slice.iter_mut().zip(m_slice.iter_mut()).enumerate()
                        {
                            let src = lm_ref[base_k + local_i];
                            cur_dist.fill(f64::INFINITY);
                            heap.clear();
                            cur_dist[src] = 0.0;
                            heap.push(0.0, src as u32);
                            while let Some((d, u_u32)) = heap.pop() {
                                let u = u_u32 as usize;
                                if d > cur_dist[u] {
                                    continue;
                                }
                                let start = offsets_ref[u] as usize;
                                let end = offsets_ref[u + 1] as usize;
                                for &(v_u32, w) in &edges_ref[start..end] {
                                    let v = v_u32 as usize;
                                    let nd = d + w;
                                    if nd < cur_dist[v] {
                                        cur_dist[v] = nd;
                                        heap.push(nd, v_u32);
                                    }
                                }
                            }
                            let mut local_max = 0.0_f64;
                            for (dst, &d) in col_out.iter_mut().zip(cur_dist.iter()) {
                                *dst = d as f32;
                                if d.is_finite() && d > local_max {
                                    local_max = d;
                                }
                            }
                            *max_out = local_max;
                        }
                    });
                }
            });
            let mut dist = vec![[f32::INFINITY; ALT_LANDMARKS]; n];
            for (k, col) in cols.iter().enumerate() {
                for (row, &v) in dist.iter_mut().zip(col.iter()) {
                    row[k] = v;
                }
            }
            let max_dist = col_max.into_iter().fold(0.0_f64, f64::max);
            let all_finite = count == ALT_LANDMARKS
                && dist
                    .iter()
                    .enumerate()
                    .all(|(i, row)| !allowed_flags[i] || row.iter().all(|v| v.is_finite()));
            let max_dist_f32 = max_dist as f32;
            let eps = (4.0 * f32::EPSILON * max_dist_f32).max(1e-5);
            return Self {
                dist,
                count,
                symmetric,
                all_finite,
                max_dist: max_dist_f32,
                eps,
            };
        }

        Self::build_from_runner(n, symmetric, |i| allowed_flags[i], |src, cur_dist, heap| {
            cur_dist.fill(f64::INFINITY);
            heap.clear();
            cur_dist[src] = 0.0;
            heap.push(0.0, src as u32);
            while let Some((d, u_u32)) = heap.pop() {
                let u = u_u32 as usize;
                if d > cur_dist[u] {
                    continue;
                }
                let start = offsets[u] as usize;
                let end = offsets[u + 1] as usize;
                for &(v_u32, w) in &weighted_edges[start..end] {
                    let v = v_u32 as usize;
                    let nd = d + w;
                    if nd < cur_dist[v] {
                        cur_dist[v] = nd;
                        heap.push(nd, v_u32);
                    }
                }
            }
        })
    }

    pub(super) fn build_sparse(surface: &Surface, graph: &SurfaceGraph) -> Self {
        let n = graph.nodes.len();
        let links = &surface.node_links;
        Self::build_from_runner(n, true, |_| true, |src, cur_dist, heap| {
            cur_dist.fill(f64::INFINITY);
            heap.clear();
            cur_dist[src] = 0.0;
            heap.push(0.0, src as u32);
            while let Some((d, u_u32)) = heap.pop() {
                let u = u_u32 as usize;
                if d > cur_dist[u] {
                    continue;
                }
                for &(v_u32, edge_and_rev) in links.neighbors(u) {
                    let v = v_u32 as usize;
                    let e = (edge_and_rev & EDGE_MASK) as usize;
                    let nd = d + f64::from(graph.edges[e].cost);
                    if nd < cur_dist[v] {
                        cur_dist[v] = nd;
                        heap.push(nd, v_u32);
                    }
                }
            }
        })
    }

    #[inline(always)]
    pub(super) fn lower_bound_single_f32_raw(&self, u: usize, goal_l: &[f32; ALT_LANDMARKS]) -> f32 {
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
    pub(super) fn lower_bound_single_f32(&self, u: usize, goal_l: &[f32; ALT_LANDMARKS]) -> f32 {
        (self.lower_bound_single_f32_raw(u, goal_l) - self.eps).max(0.0)
    }

    /// Precompute O(16) exact multi-target ALT bounds `(min_g (d(L,g) + e_g), max_g (d(L,g) - e_g))`
    /// over an arbitrary set of weighted goal nodes.
    pub(super) fn prepare_multi_target(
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
    pub(super) fn lower_bound_multi_f32(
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
