//! Dense/local surface A* search, endpoint snapping, and search-tree reconstruction.

use crate::corridor::RadixAStarHeap;
use crate::fast_grid::{
    fast_map_with_capacity, fast_set_with_capacity, FastHashMap, FastHashSet,
};
use crate::SurfaceCell;

use super::alt::ALT_LANDMARKS;
use super::surface::Surface;
use super::{checked, pack_edge_pair, squared_distance, Budget, QueryError};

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
    static TLS_SURFACE_SCRATCH: std::cell::RefCell<SurfaceQueueScratch> =
        std::cell::RefCell::new(SurfaceQueueScratch::new());
}

pub(super) enum Tree {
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
    pub(super) fn from_seeds(seeds_in: &[(usize, f32)]) -> Self {
        let mut entries = fast_map_with_capacity(seeds_in.len().max(4));
        let mut seeds = fast_set_with_capacity(seeds_in.len().max(4));
        for &(seed, cost) in seeds_in {
            entries.insert(seed, (cost, usize::MAX));
            seeds.insert(seed);
        }
        Self::Sparse { entries, seeds }
    }

    pub(super) fn seed_costs(&self, surface: &Surface) -> Vec<(SurfaceCell, f32)> {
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
    pub(super) fn distance(&self, cell: usize) -> f32 {
        match self {
            Self::Dense { distance, .. } => distance[cell],
            Self::Sparse { entries, .. } => entries.get(&cell).map_or(f32::INFINITY, |&(d, _)| d),
        }
    }

    #[inline]
    pub(super) fn previous(&self, cell: usize) -> usize {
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
    pub(super) fn is_seed(&self, cell: usize) -> bool {
        match self {
            Self::Dense { seeds, .. } | Self::Sparse { seeds, .. } => seeds.contains(&cell),
        }
    }

    pub(super) fn for_each_reached(&self, mut f: impl FnMut(usize, f32)) {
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

    pub(super) fn path(&self, mut cell: usize) -> Vec<usize> {
        let mut result = vec![cell];
        while !self.is_seed(cell) {
            cell = self.previous(cell);
            result.push(cell);
        }
        result.reverse();
        result
    }

    pub(super) fn route(&self, surface: &Surface, goals: &[(usize, f32)]) -> Option<Vec<SurfaceCell>> {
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

pub(super) struct SnapCandidates {
    target: SurfaceCell,
    max_snap_cells: i32,
    goal: bool,
    exact_index: Option<usize>,
    exact_checked: bool,
    expanded: bool,
    remaining: std::vec::IntoIter<(i64, usize)>,
    pub(super) seeds: Vec<(usize, f32)>,
}

impl SnapCandidates {
    pub(super) fn new(surface: &Surface, target: SurfaceCell, max_snap_cells: i32, goal: bool) -> Self {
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

    pub(super) fn extend(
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
            surface.adj_spec.neighbors_for_cell(
                surface.cells[current],
                &surface.columns,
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
            let next_cost = cost + surface.cost(current, next, base);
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
pub(super) fn surface_search(
    surface: &Surface,
    seeds: &[(usize, f32)],
    centers: &[(SurfaceCell, i32)],
    goals: Option<&[(usize, f32)]>,
    reverse: bool,
    budget: &mut Budget,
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
                check,
                admitted,
                checked_detour,
                &mut tmp,
            )
        }
    })
}
