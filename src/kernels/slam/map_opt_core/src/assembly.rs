//! Pose-graph constraint merging and sequential bridge selection.
//!
//! Pure safe Rust (`0 unsafe`, `std` only).

use crate::pgo::{connected_pose_indices, LtMapOptEdge};

/// Merge sequential edges followed by loop edges stable-sorted by `(from_index, to_index)`
/// (exact match to `assembly.cpp::merge_pose_graph_constraints`).
pub fn merge_pose_graph_constraints(
    sequential: &[LtMapOptEdge],
    loops: &[LtMapOptEdge],
) -> Vec<LtMapOptEdge> {
    let mut sorted_loops = loops.to_vec();
    sorted_loops.sort_by(|lhs, rhs| {
        if lhs.from_index != rhs.from_index {
            lhs.from_index.cmp(&rhs.from_index)
        } else {
            lhs.to_index.cmp(&rhs.to_index)
        }
    });
    let mut merged = Vec::with_capacity(sequential.len() + sorted_loops.len());
    merged.extend_from_slice(sequential);
    merged.extend_from_slice(&sorted_loops);
    merged
}

/// Select recent predecessor indices in `[to_index - max_gap ..= to_index - 2]` that are
/// not yet connected to `to_index`, using the fast unbroken-tail short-circuit matching `assembly.cpp`.
pub fn select_sequential_bridges(
    pose_count: usize,
    edges: &[(usize, usize)],
    to_index: usize,
    adjacent_ok: bool,
    max_gap_limit: usize,
) -> Result<Vec<usize>, &'static str> {
    if to_index < 2 || to_index >= pose_count {
        return Ok(Vec::new());
    }
    let max_gap = max_gap_limit.min(to_index);
    if max_gap < 2 {
        return Ok(Vec::new());
    }
    if adjacent_ok && edges.len() >= max_gap {
        let mut unbroken_tail = true;
        for k in 0..max_gap {
            let (from, to) = edges[edges.len() - 1 - k];
            if from != to_index - 1 - k || to != to_index - k {
                unbroken_tail = false;
                break;
            }
        }
        if unbroken_tail {
            return Ok(Vec::new());
        }
    }
    let component = connected_pose_indices(pose_count, edges, to_index)?;
    let mut bridges = Vec::new();
    for gap in 2..=max_gap {
        let from = to_index - gap;
        if component.binary_search(&from).is_err() {
            bridges.push(from);
        }
    }
    Ok(bridges)
}
