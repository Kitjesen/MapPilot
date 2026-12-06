//! Multi-level surface graph query entrypoint, budget/stage contracts, and shared types.

mod alt;
mod dense_search;
mod sparse_search;
mod surface;

#[cfg(test)]
mod tests;

use crate::fast_grid::FastHashMap;
use crate::{PlannerState, SurfaceCell};

use self::dense_search::{surface_search, SnapCandidates, Tree};
use self::sparse_search::{all_seeds_reached_node, sparse_search};

pub(crate) use self::surface::Surface;

pub(super) const REVERSE_BIT: u32 = 1u32 << 31;
pub(super) const EDGE_MASK: u32 = !REVERSE_BIT;

#[derive(Clone, Debug, Default)]
pub(super) struct CsrNodeLinks {
    pub(super) offsets: Vec<u32>,
    /// `(next_node_idx, edge_idx | (REVERSE_BIT if traversed b -> a))`.
    pub(super) entries: Vec<(u32, u32)>,
}

impl CsrNodeLinks {
    #[inline]
    pub(super) fn neighbors(&self, node: usize) -> &[(u32, u32)] {
        let start = self.offsets[node] as usize;
        let end = self.offsets[node + 1] as usize;
        &self.entries[start..end]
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
pub(super) enum SparseOutcome {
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

pub(super) fn squared_distance(a: SurfaceCell, b: SurfaceCell) -> i64 {
    let dx = i64::from(a.x) - i64::from(b.x);
    let dy = i64::from(a.y) - i64::from(b.y);
    let dz = i64::from(a.z) - i64::from(b.z);
    dx * dx + dy * dy + dz * dz
}

pub(super) fn checked(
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
pub(super) fn pack_edge_pair(a: usize, b: usize) -> u64 {
    ((a as u64) << 32) | (b as u32 as u64)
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
