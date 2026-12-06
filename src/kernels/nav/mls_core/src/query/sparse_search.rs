//! Sparse prepared-graph A* search with fast-edge admission and corridor validation.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use crate::corridor::{OrderedF32, RadixAStarHeap};
use crate::fast_grid::{fast_set_with_capacity, FastHashMap};
use crate::{PlannerState, SurfaceCell};

use super::dense_search::Tree;
use super::surface::Surface;
use super::{
    checked, pack_edge_pair, squared_distance, Budget, FastEdgePolicy, QueryError, SparseOutcome,
    EDGE_MASK, REVERSE_BIT,
};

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

std::thread_local! {
    static TLS_SPARSE_SCRATCH: std::cell::RefCell<SparseScratch> =
        std::cell::RefCell::new(SparseScratch::new());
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

pub(super) fn all_seeds_reached_node(tree: &Tree, seeds: &[(usize, f32)], surface: &Surface) -> bool {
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
    // distance to the nearest goal node is an exact admissible heuristic, so
    // we skip the full-map reverse Dijkstra completely. Imported non-metric
    // graphs retain the exact reverse Dijkstra lower bound.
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
                let next_cost = cost + graph.edges[edge].cost;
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

    // Multi-target 16-landmark ALT on metric sparse graphs tightens cross-floor and walled-room
    // lower bounds in O(16) per relaxation while keeping non-metric imported graphs on exact ctg.
    let sparse_alt = if cost_to_go.is_none() && graph.nodes.len() >= 128 {
        let table = surface.sparse_alt_landmarks(graph);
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

    let mut best = None::<(f32, usize)>;
    while let Some((bound, cost, current_u32)) = scratch.queue.pop() {
        let current = current_u32 as usize;
        if cost > scratch.dist(current) + 1e-6 {
            continue;
        }
        if best.is_some_and(|(best, _)| bound >= best - 1e-6) {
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
            let next_cost = cost + graph.edges[edge].cost;
            // Reject worse g-scores before calling sqrt heuristic.
            if next_cost + 1e-6 >= scratch.dist(next) {
                continue;
            }
            let h_next = heuristic(next, &scratch.goal_seeds);
            let next_bound = next_cost + h_next;
            if !next_bound.is_finite() || best.is_some_and(|(best, _)| next_bound >= best - 1e-6) {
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
                                scratch
                                    .corridor
                                    .extend(raw_corridor.iter().rev().copied());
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
    while scratch.states[node].prev_node != u32::MAX {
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
pub(super) fn sparse_search(
    state: &PlannerState,
    surface: &Surface,
    starts: &Tree,
    goals: &Tree,
    budget: &mut Budget,
    policy: FastEdgePolicy<'_>,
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
                check,
                admitted,
                &mut tmp,
            )
        }
    })
}
