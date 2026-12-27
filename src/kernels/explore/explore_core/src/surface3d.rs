//! 3D multi-level surface frontier analysis, RAEM staircase centerline alignment,
//! and same-floor-first gating for multi-floor autonomous exploration.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, VecDeque};

use crate::frontier::{cell_to_world, mix64, world_to_cell, GridView, LtExplorePose2D};
use crate::tare_policy::LtExploreCandidate;

pub const SURFACE_FLAG_FRONTIER: u8 = 1;
pub const SURFACE_FLAG_STAIR: u8 = 2;
pub const SAME_FLOOR_DZ_M: f64 = 0.75;
pub const DEFAULT_SURFACE_MAX_STEP_M: f64 = 0.28;
const STEP_EPS_M: f64 = 1e-6;
const SURFACE_SHEET_TOL_M: f64 = 0.35;
const NEIGHBOR_8: [(i32, i32, f64); 8] = [
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, std::f64::consts::SQRT_2),
    (1, -1, std::f64::consts::SQRT_2),
    (-1, 1, std::f64::consts::SQRT_2),
    (-1, -1, std::f64::consts::SQRT_2),
];

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SurfaceNode3D {
    pub row: i32,
    pub col: i32,
    pub z_m: f32,
    pub terrain_cost: u8,
    pub flags: u8,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtExplorePose3D {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub yaw: f64,
}

impl LtExplorePose3D {
    #[inline]
    pub fn to_2d(self) -> LtExplorePose2D {
        LtExplorePose2D {
            x: self.x,
            y: self.y,
            yaw: self.yaw,
        }
    }
}

#[derive(Clone, Debug)]
pub struct SurfaceCluster3D {
    pub id: u64,
    pub centroid_idx: usize,
    pub node_indices: Vec<usize>,
}

#[derive(Clone, Debug, Default)]
pub struct SurfaceAnalysis3D {
    pub valid: bool,
    pub start_idx: usize,
    pub start_z_m: f64,
    pub travel_m: Vec<f64>,
    pub path_len_m: Vec<f64>,
    pub parent: Vec<usize>,
    pub clusters: Vec<SurfaceCluster3D>,
    pub reachable_nodes: usize,
    pub frontier_nodes: usize,
}

#[derive(Clone, Copy)]
struct HeapItem {
    dist: f64,
    idx: usize,
}

impl PartialEq for HeapItem {
    fn eq(&self, other: &Self) -> bool {
        self.dist.to_bits() == other.dist.to_bits() && self.idx == other.idx
    }
}
impl Eq for HeapItem {}
impl PartialOrd for HeapItem {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for HeapItem {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .dist
            .total_cmp(&self.dist)
            .then_with(|| other.idx.cmp(&self.idx))
    }
}

pub fn build_surface_columns(
    nodes: &[SurfaceNode3D],
    width: i32,
    height: i32,
) -> Vec<Vec<usize>> {
    let plane = (width.max(0) as usize) * (height.max(0) as usize);
    let mut cols: Vec<Vec<usize>> = vec![Vec::new(); plane];
    let w = width as usize;
    for (idx, n) in nodes.iter().enumerate() {
        if n.row >= 0 && n.row < height && n.col >= 0 && n.col < width && n.z_m.is_finite() {
            cols[(n.row as usize) * w + (n.col as usize)].push(idx);
        }
    }
    cols
}

/// 2-side diagonal sheet support check preventing corner-cutting across missing,
/// high-risk, or vertically separated cells between `(row_a, col_a)` and `(row_b, col_b)`.
pub fn has_diagonal_support(
    nodes: &[SurfaceNode3D],
    cols: &[Vec<usize>],
    grid: &GridView<'_>,
    row_a: i32,
    col_a: i32,
    z_a: f64,
    row_b: i32,
    col_b: i32,
    z_b: f64,
    risk_limit: u8,
    max_step_m: f64,
) -> bool {
    if row_a == row_b || col_a == col_b {
        return true;
    }
    if !max_step_m.is_finite() || max_step_m < 0.0 || !z_a.is_finite() || !z_b.is_finite() {
        return false;
    }
    let mid_z = 0.5 * (z_a + z_b);
    let max_dz = max_step_m + STEP_EPS_M;
    let has_side = |sr: i32, sc: i32| {
        grid.in_bounds(sr, sc)
            && cols[grid.index(sr, sc)].iter().any(|&si| {
                let sn = nodes[si];
                sn.terrain_cost <= risk_limit && (f64::from(sn.z_m) - mid_z).abs() <= max_dz
            })
    };
    has_side(row_a, col_b) && has_side(row_b, col_a)
}

/// Visit all valid 8-connected 3D surface transitions from `idx`, enforcing `risk_limit`,
/// `max_step_m`, and 2-side diagonal sheet support.
pub fn for_each_surface_neighbor(
    nodes: &[SurfaceNode3D],
    cols: &[Vec<usize>],
    grid: &GridView<'_>,
    idx: usize,
    risk_limit: u8,
    max_step_m: f64,
    mut visit: impl FnMut(usize, f64, f64),
) {
    if !max_step_m.is_finite() || max_step_m < 0.0 {
        return;
    }
    let cur = nodes[idx];
    let cz = f64::from(cur.z_m);
    if !cz.is_finite() {
        return;
    }
    let max_dz = max_step_m + STEP_EPS_M;
    for &(dr, dc, xy_cells) in &NEIGHBOR_8 {
        let nr = cur.row + dr;
        let nc = cur.col + dc;
        if !grid.in_bounds(nr, nc) {
            continue;
        }
        let xy_step = xy_cells * grid.resolution;
        for &nidx in &cols[grid.index(nr, nc)] {
            let nxt = nodes[nidx];
            if nxt.terrain_cost > risk_limit {
                continue;
            }
            let nz = f64::from(nxt.z_m);
            let dz = (nz - cz).abs();
            if dz > max_dz {
                continue;
            }
            if !has_diagonal_support(
                nodes, cols, grid, cur.row, cur.col, cz, nr, nc, nz, risk_limit, max_step_m,
            ) {
                continue;
            }
            visit(nidx, xy_step, dz);
        }
    }
}

/// Multi-level 3D surface Dijkstra and connected-component 3D frontier clustering.
/// Nodes at the same `(row, col)` on stacked floors stay completely separate; edges only
/// connect adjacent cells within `max_step_m` vertically (e.g. stairs/ramps).
pub fn analyze_surfaces_3d(
    nodes: &[SurfaceNode3D],
    cols: &[Vec<usize>],
    grid: &GridView<'_>,
    robot: LtExplorePose3D,
    risk_limit: u8,
    max_step_m: f64,
    min_frontier_size: i32,
) -> SurfaceAnalysis3D {
    let mut out = SurfaceAnalysis3D::default();
    if nodes.is_empty()
        || !grid.valid()
        || !robot.x.is_finite()
        || !robot.y.is_finite()
        || !robot.z.is_finite()
        || !max_step_m.is_finite()
        || max_step_m < 0.0
    {
        return out;
    }
    let w = grid.width;
    let h = grid.height;
    let res = grid.resolution;

    // Anchor robot to the closest traversable ground surface at or below body Z
    // (<= 1.2 m XY, ground in [robot.z - 0.75, robot.z + 0.15]) so crates/steps at
    // body elevation cannot beat the floor directly beneath the robot.
    let mut best_start: Option<(f64, usize)> = None;
    for (idx, n) in nodes.iter().enumerate() {
        if n.terrain_cost > risk_limit
            || n.row < 0
            || n.row >= h
            || n.col < 0
            || n.col >= w
            || !n.z_m.is_finite()
        {
            continue;
        }
        let sz = f64::from(n.z_m);
        if sz > robot.z + 0.15 || robot.z - sz > 0.75 {
            continue;
        }
        let (wx, wy) = cell_to_world(grid, n.row, n.col);
        let dxy = (wx - robot.x).hypot(wy - robot.y);
        if dxy > 1.2 {
            continue;
        }
        let below = (robot.z - sz).max(0.0);
        let above = (sz - robot.z).max(0.0);
        let metric = dxy + below * 0.25 + above * 2.0;
        if best_start.is_none_or(|b| metric < b.0) {
            best_start = Some((metric, idx));
        }
    }
    let Some((_, start_idx)) = best_start else {
        return out;
    };

    let n_len = nodes.len();
    let mut travel = vec![f64::INFINITY; n_len];
    let mut path_len_m = vec![f64::INFINITY; n_len];
    let mut parent = vec![usize::MAX; n_len];
    let mut heap = BinaryHeap::new();
    travel[start_idx] = 0.0;
    path_len_m[start_idx] = 0.0;
    heap.push(HeapItem {
        dist: 0.0,
        idx: start_idx,
    });

    let mut reachable_nodes = 0usize;
    let w_usize = w as usize;
    while let Some(HeapItem { dist, idx }) = heap.pop() {
        if dist > travel[idx] + 1e-9 {
            continue;
        }
        reachable_nodes += 1;
        let cur = nodes[idx];
        for_each_surface_neighbor(
            nodes,
            cols,
            grid,
            idx,
            risk_limit,
            max_step_m,
            |nidx, xy_step, dz| {
                let nxt = nodes[nidx];
                let avg_cost =
                    0.5 * (f64::from(cur.terrain_cost) + f64::from(nxt.terrain_cost));
                let geom_step = xy_step.hypot(dz);
                let step = geom_step * (1.0 + avg_cost / 100.0);
                let nd = dist + step;
                if nd + 1e-9 < travel[nidx] {
                    travel[nidx] = nd;
                    path_len_m[nidx] = path_len_m[idx] + geom_step;
                    parent[nidx] = idx;
                    heap.push(HeapItem {
                        dist: nd,
                        idx: nidx,
                    });
                }
            },
        );
    }

    // 3D connected-component clustering over reachable frontier surface nodes.
    let mut visited = vec![false; n_len];
    let mut queue = VecDeque::new();
    let mut clusters = Vec::new();
    let mut frontier_nodes = 0usize;
    let min_sz = min_frontier_size.max(1) as usize;

    for i in 0..n_len {
        if visited[i]
            || !travel[i].is_finite()
            || (nodes[i].flags & SURFACE_FLAG_FRONTIER) == 0
        {
            continue;
        }
        visited[i] = true;
        queue.clear();
        queue.push_back(i);
        let mut comp = Vec::new();
        while let Some(u) = queue.pop_front() {
            comp.push(u);
            frontier_nodes += 1;
            let cu = nodes[u];
            let uz = f64::from(cu.z_m);
            for dr in -1..=1 {
                let nr = cu.row + dr;
                if nr < 0 || nr >= h {
                    continue;
                }
                for dc in -1..=1 {
                    if dr == 0 && dc == 0 {
                        continue;
                    }
                    let nc = cu.col + dc;
                    if nc < 0 || nc >= w {
                        continue;
                    }
                    for &v in &cols[(nr as usize) * w_usize + (nc as usize)] {
                        if visited[v]
                            || !travel[v].is_finite()
                            || (nodes[v].flags & SURFACE_FLAG_FRONTIER) == 0
                        {
                            continue;
                        }
                        if (f64::from(nodes[v].z_m) - uz).abs() <= 0.35 {
                            visited[v] = true;
                            queue.push_back(v);
                        }
                    }
                }
            }
        }
        if comp.len() < min_sz {
            continue;
        }
        let (mut sx, mut sy, mut sz) = (0.0, 0.0, 0.0);
        for &ni in &comp {
            let (wx, wy) = cell_to_world(grid, nodes[ni].row, nodes[ni].col);
            sx += wx;
            sy += wy;
            sz += f64::from(nodes[ni].z_m);
        }
        let inv = 1.0 / (comp.len() as f64);
        let (mx, my, mz) = (sx * inv, sy * inv, sz * inv);
        let mut best_c = comp[0];
        let mut best_d2 = f64::INFINITY;
        for &ni in &comp {
            let (wx, wy) = cell_to_world(grid, nodes[ni].row, nodes[ni].col);
            let dz = f64::from(nodes[ni].z_m) - mz;
            let d2 = (wx - mx) * (wx - mx) + (wy - my) * (wy - my) + dz * dz;
            if d2 < best_d2 {
                best_d2 = d2;
                best_c = ni;
            }
        }
        let cn = nodes[best_c];
        let (cx, cy) = cell_to_world(grid, cn.row, cn.col);
        let qx = (cx / res.max(1e-6)).round() as i64;
        let qy = (cy / res.max(1e-6)).round() as i64;
        let qz = (f64::from(cn.z_m) / res.max(1e-6)).round() as i64;
        let id = mix64(qx as u64)
            ^ (mix64(qy as u64) << 1)
            ^ (mix64(qz as u64) << 2)
            ^ mix64(comp.len() as u64);
        clusters.push(SurfaceCluster3D {
            id,
            centroid_idx: best_c,
            node_indices: comp,
        });
    }

    out.valid = true;
    out.start_idx = start_idx;
    out.start_z_m = f64::from(nodes[start_idx].z_m);
    out.travel_m = travel;
    out.path_len_m = path_len_m;
    out.parent = parent;
    out.clusters = clusters;
    out.reachable_nodes = reachable_nodes;
    out.frontier_nodes = frontier_nodes;
    out
}

/// Check a 3D body-frame polyline against a multi-level surface sheet graph using the
/// inferred body-to-ground offset `z_lift`, rejecting raised steps/cliffs and unsupported diagonals.
pub fn surface_path_clear_3d(
    nodes: &[SurfaceNode3D],
    cols: &[Vec<usize>],
    grid: &GridView<'_>,
    start: [f64; 3],
    path: &[[f64; 3]],
    risk_limit: u8,
    max_step_m: f64,
) -> bool {
    if nodes.is_empty()
        || !grid.valid()
        || !start.iter().all(|v| v.is_finite())
        || !max_step_m.is_finite()
        || max_step_m < 0.0
    {
        return false;
    }
    let Some(mut prev) = world_to_cell(grid, start[0], start[1]) else {
        return false;
    };
    let sheet_tol = max_step_m.max(SURFACE_SHEET_TOL_M);
    let mut best_start: Option<(f64, f64)> = None;
    for &idx in &cols[grid.index(prev.row, prev.col)] {
        let n = nodes[idx];
        if n.terrain_cost > risk_limit {
            continue;
        }
        let sz = f64::from(n.z_m);
        if sz > start[2] + sheet_tol || start[2] - sz > SAME_FLOOR_DZ_M {
            continue;
        }
        let d = if sz <= start[2] + 0.15 {
            (start[2] - sz).max(0.0)
        } else {
            2.0 + (sz - start[2])
        };
        if best_start.is_none_or(|b| d < b.0) {
            best_start = Some((d, sz));
        }
    }
    let Some((_, mut cur_sz)) = best_start else {
        return false;
    };
    let z_lift = (start[2] - cur_sz).clamp(0.0, 0.55);
    let find_sheet = |row: i32, col: i32, z: f64, prev_sz: f64| -> Option<f64> {
        let expected_sz = z - z_lift;
        let mut best: Option<(f64, f64)> = None;
        for &idx in &cols[grid.index(row, col)] {
            let n = nodes[idx];
            if n.terrain_cost > risk_limit {
                continue;
            }
            let sz = f64::from(n.z_m);
            if (sz - expected_sz).abs() > sheet_tol || (sz - prev_sz).abs() > sheet_tol {
                continue;
            }
            let d = (sz - expected_sz).abs();
            if best.is_none_or(|b| d < b.0) {
                best = Some((d, sz));
            }
        }
        best.map(|(_, sz)| sz)
    };
    let mut from = start;
    for &to in path {
        if !to.iter().all(|v| v.is_finite()) || world_to_cell(grid, to[0], to[1]).is_none() {
            return false;
        }
        let dx = to[0] - from[0];
        let dy = to[1] - from[1];
        let dz = to[2] - from[2];
        let steps = (2.0 * dx.abs().max(dy.abs()) / grid.resolution)
            .ceil()
            .max(1.0) as usize;
        for k in 1..=steps {
            let t = k as f64 / steps as f64;
            let z = from[2] + t * dz;
            let Some(next) = world_to_cell(grid, from[0] + t * dx, from[1] + t * dy) else {
                return false;
            };
            let Some(next_sz) = find_sheet(next.row, next.col, z, cur_sz) else {
                return false;
            };
            if !has_diagonal_support(
                nodes,
                cols,
                grid,
                prev.row,
                prev.col,
                cur_sz,
                next.row,
                next.col,
                next_sz,
                risk_limit,
                max_step_m,
            ) {
                return false;
            }
            prev = next;
            cur_sz = next_sz;
        }
        from = to;
    }
    true
}

/// Multi-level 3D surface A* sharing the same neighbor, `max_step_m`, and 2-side diagonal
/// support rules as `analyze_surfaces_3d`. Preserves `z_lift`, waypoint thinning, and safety check.
pub fn plan_surface_path_3d(
    nodes: &[SurfaceNode3D],
    cols: &[Vec<usize>],
    grid: &GridView<'_>,
    start_xyz: [f64; 3],
    target_xyz: [f64; 3],
    risk_limit: u8,
    max_step_m: f64,
    max_distance_m: f64,
) -> Result<Vec<[f64; 3]>, &'static str> {
    if !start_xyz.iter().all(|v| v.is_finite())
        || !target_xyz.iter().all(|v| v.is_finite())
        || !max_step_m.is_finite()
        || max_step_m < 0.0
        || !max_distance_m.is_finite()
        || max_distance_m < 0.0
    {
        return Err("segment_start_not_traversable");
    }
    let dist_direct = (target_xyz[0] - start_xyz[0])
        .hypot(target_xyz[1] - start_xyz[1])
        .hypot(target_xyz[2] - start_xyz[2]);
    if dist_direct > max_distance_m {
        return Err("segment_exceeds_max_distance");
    }
    if nodes.is_empty() || !grid.valid() {
        return Err("segment_start_not_traversable");
    }
    let find_node = |pos: [f64; 3], z_ref_lift: f64, max_r: i32| -> Option<usize> {
        let c = world_to_cell(grid, pos[0], pos[1])?;
        let mut best: Option<(i32, f64, usize)> = None;
        for dr in -max_r..=max_r {
            let nr = c.row + dr;
            if nr < 0 || nr >= grid.height {
                continue;
            }
            for dc in -max_r..=max_r {
                let nc = c.col + dc;
                if nc < 0 || nc >= grid.width {
                    continue;
                }
                let d2 = dr * dr + dc * dc;
                if d2 > max_r * max_r {
                    continue;
                }
                for &idx in &cols[grid.index(nr, nc)] {
                    let n = nodes[idx];
                    if n.terrain_cost > risk_limit {
                        continue;
                    }
                    let sz = f64::from(n.z_m);
                    if sz <= pos[2] + SURFACE_SHEET_TOL_M && pos[2] - sz <= SAME_FLOOR_DZ_M {
                        let d = (pos[2] - (sz + z_ref_lift)).abs().min((pos[2] - sz).abs());
                        if best.is_none_or(|b| d2 < b.0 || (d2 == b.0 && d < b.1)) {
                            best = Some((d2, d, idx));
                        }
                    }
                }
            }
        }
        best.map(|(_, _, i)| i)
    };

    let start_idx = find_node(start_xyz, 0.0, 0).ok_or("segment_start_not_traversable")?;
    let z_lift = (start_xyz[2] - f64::from(nodes[start_idx].z_m)).clamp(0.0, 0.55);
    let goal_idx = find_node(target_xyz, z_lift, 1).ok_or("segment_target_not_traversable")?;
    let goal_out_z = f64::from(nodes[goal_idx].z_m) + z_lift;
    if start_idx == goal_idx {
        let s = nodes[goal_idx];
        let (gx, gy) = cell_to_world(grid, s.row, s.col);
        return Ok(vec![start_xyz, [gx, gy, goal_out_z]]);
    }

    let n = nodes.len();
    let mut g_score = vec![f64::INFINITY; n];
    let mut came_from = vec![usize::MAX; n];
    let mut closed = vec![false; n];
    let mut open = BinaryHeap::new();
    g_score[start_idx] = 0.0;
    open.push(HeapItem {
        dist: 0.0,
        idx: start_idx,
    });

    let goal_s = nodes[goal_idx];
    let res = grid.resolution;
    let mut found = false;
    while let Some(HeapItem { idx, .. }) = open.pop() {
        if idx == goal_idx {
            found = true;
            break;
        }
        if closed[idx] {
            continue;
        }
        closed[idx] = true;
        let g_cur = g_score[idx];
        for_each_surface_neighbor(
            nodes,
            cols,
            grid,
            idx,
            risk_limit,
            max_step_m,
            |nidx, xy_step, dz| {
                if closed[nidx] {
                    return;
                }
                let ns = nodes[nidx];
                let step_m = xy_step.hypot(dz);
                let risk_pen = f64::from(ns.terrain_cost) / 100.0 * 1.5;
                let cand = g_cur + step_m * (1.0 + risk_pen);
                if cand < g_score[nidx] {
                    g_score[nidx] = cand;
                    came_from[nidx] = idx;
                    let h_est = ((ns.col - goal_s.col) as f64 * res)
                        .hypot((ns.row - goal_s.row) as f64 * res)
                        .hypot(f64::from(ns.z_m - goal_s.z_m));
                    open.push(HeapItem {
                        dist: cand + h_est,
                        idx: nidx,
                    });
                }
            },
        );
    }
    if !found {
        return Err("segment_no_path");
    }

    let mut rev = Vec::new();
    let mut cur = goal_idx;
    while cur != usize::MAX {
        rev.push(cur);
        if cur == start_idx {
            break;
        }
        cur = came_from[cur];
    }
    rev.reverse();

    let node_to_world = |idx: usize| -> [f64; 3] {
        let s = nodes[idx];
        let (wx, wy) = cell_to_world(grid, s.row, s.col);
        [wx, wy, f64::from(s.z_m) + z_lift]
    };
    let mut out = Vec::with_capacity(rev.len().min(64) + 2);
    out.push(start_xyz);
    let start_center = node_to_world(start_idx);
    if (start_center[0] - start_xyz[0]).hypot(start_center[1] - start_xyz[1]) > 1e-3 {
        out.push(start_center);
    }
    let mut last = *out.last().unwrap();
    for w3 in rev.windows(3) {
        let s0 = nodes[w3[0]];
        let s1 = nodes[w3[1]];
        let s2 = nodes[w3[2]];
        let pt = node_to_world(w3[1]);
        let straight_xy = s0.col + s2.col == 2 * s1.col && s0.row + s2.row == 2 * s1.row;
        let straight_z = (s0.z_m + s2.z_m - 2.0 * s1.z_m).abs() < 0.04;
        let step_d = (pt[0] - last[0]).hypot(pt[1] - last[1]).hypot(pt[2] - last[2]);
        if !straight_xy || !straight_z || step_d >= 0.25 {
            out.push(pt);
            last = pt;
        }
    }
    let goal_center = node_to_world(goal_idx);
    if (goal_center[0] - last[0]).hypot(goal_center[1] - last[1]) > 1e-3 {
        out.push(goal_center);
    }
    if world_to_cell(grid, target_xyz[0], target_xyz[1])
        .is_some_and(|c| c.col == goal_s.col && c.row == goal_s.row)
        && (target_xyz[0] - goal_center[0]).hypot(target_xyz[1] - goal_center[1]) > 1e-3
    {
        out.push([target_xyz[0], target_xyz[1], goal_out_z]);
    }

    let distance: f64 = out
        .windows(2)
        .map(|p| {
            (p[1][0] - p[0][0])
                .hypot(p[1][1] - p[0][1])
                .hypot(p[1][2] - p[0][2])
        })
        .sum();
    if distance > max_distance_m + 1e-6 {
        return Err("segment_exceeds_max_distance");
    }
    if !surface_path_clear_3d(nodes, cols, grid, start_xyz, &out[1..], risk_limit, max_step_m) {
        return Err("segment_path_safety_validation_failed");
    }
    Ok(out)
}

/// Same-sheet 3D surface line-of-sight check: rejects candidate viewpoints separated from
/// a frontier centroid by a partition wall or elevation discontinuity.
pub fn has_surface_los(
    nodes: &[SurfaceNode3D],
    cols: &[Vec<usize>],
    grid: &GridView<'_>,
    from_idx: usize,
    to_idx: usize,
    risk_limit: u8,
    max_step_m: f64,
) -> bool {
    let a = nodes[from_idx];
    let b = nodes[to_idx];
    let w = grid.width;
    let h = grid.height;
    let w_usize = w as usize;
    let mut r = a.row;
    let mut c = a.col;
    let mut cur_z = f64::from(a.z_m);
    let step_lim = max_step_m.max(0.35);
    let dr = (b.row - a.row).abs();
    let dc = (b.col - a.col).abs();
    let sr = if a.row < b.row { 1 } else { -1 };
    let sc = if a.col < b.col { 1 } else { -1 };
    let mut err = dc - dr;

    let find_z = |row: i32, col: i32, ref_z: f64| -> Option<f64> {
        if row < 0 || row >= h || col < 0 || col >= w {
            return None;
        }
        let mut best: Option<(f64, f64)> = None;
        for &ni in &cols[(row as usize) * w_usize + (col as usize)] {
            let n = nodes[ni];
            if n.terrain_cost > risk_limit {
                continue;
            }
            let nz = f64::from(n.z_m);
            let dz = (nz - ref_z).abs();
            if dz <= step_lim && best.is_none_or(|b| dz < b.0) {
                best = Some((dz, nz));
            }
        }
        best.map(|(_, nz)| nz)
    };

    while r != b.row || c != b.col {
        let e2 = 2 * err;
        let prev_r = r;
        let prev_c = c;
        if e2 > -dr {
            err -= dr;
            c += sc;
        }
        if e2 < dc {
            err += dc;
            r += sr;
        }
        if r != prev_r && c != prev_c {
            if find_z(prev_r, c, cur_z).is_none() || find_z(r, prev_c, cur_z).is_none() {
                return false;
            }
        }
        let Some(nz) = find_z(r, c, cur_z) else {
            return false;
        };
        cur_z = nz;
    }
    (cur_z - f64::from(b.z_m)).abs() <= step_lim
}

const RAEM_TREAD_DZ_M: f64 = 0.12;
const RAEM_TREAD_MAX_CELLS: usize = 24;

/// RAEM Eq. 13 staircase centerline alignment: coplanar BFS grows the single contiguous
/// stair tread (`|dz| <= 0.12 m`, capped at 24 cells) without jumping stairwell walls,
/// centers the target on the tread, and aligns heading along the climb/descent gradient.
pub fn align_stair_pose(
    nodes: &[SurfaceNode3D],
    cols: &[Vec<usize>],
    grid: &GridView<'_>,
    node_idx: usize,
    default_yaw: f64,
    risk_limit: u8,
) -> LtExplorePose3D {
    let base = nodes[node_idx];
    let (bx, by) = cell_to_world(grid, base.row, base.col);
    let bz = f64::from(base.z_m);
    if (base.flags & SURFACE_FLAG_STAIR) == 0 {
        return LtExplorePose3D {
            x: bx,
            y: by,
            z: bz,
            yaw: default_yaw,
        };
    }

    let w = grid.width;
    let h = grid.height;
    let w_usize = w as usize;
    let mut tread: Vec<usize> = Vec::with_capacity(RAEM_TREAD_MAX_CELLS);
    tread.push(node_idx);
    let mut head = 0usize;
    while head < tread.len() && tread.len() < RAEM_TREAD_MAX_CELLS {
        let cur = nodes[tread[head]];
        head += 1;
        for &(dr, dc) in &[(-1, 0), (1, 0), (0, -1), (0, 1)] {
            let nr = cur.row + dr;
            let nc = cur.col + dc;
            if nr < 0 || nr >= h || nc < 0 || nc >= w {
                continue;
            }
            for &ni in &cols[(nr as usize) * w_usize + (nc as usize)] {
                let n = nodes[ni];
                if n.terrain_cost > risk_limit
                    || (f64::from(n.z_m) - bz).abs() > RAEM_TREAD_DZ_M
                    || tread.contains(&ni)
                {
                    continue;
                }
                tread.push(ni);
                if tread.len() >= RAEM_TREAD_MAX_CELLS {
                    break;
                }
            }
            if tread.len() >= RAEM_TREAD_MAX_CELLS {
                break;
            }
        }
    }

    let (mut sx, mut sy) = (0.0_f64, 0.0_f64);
    let (mut gx, mut gy) = (0.0_f64, 0.0_f64);
    for &ui in &tread {
        let u = nodes[ui];
        let (ux, uy) = cell_to_world(grid, u.row, u.col);
        let uz = f64::from(u.z_m);
        sx += ux;
        sy += uy;
        for dr in -1..=1 {
            let nr = u.row + dr;
            if nr < 0 || nr >= h {
                continue;
            }
            for dc in -1..=1 {
                if dr == 0 && dc == 0 {
                    continue;
                }
                let nc = u.col + dc;
                if nc < 0 || nc >= w {
                    continue;
                }
                for &vi in &cols[(nr as usize) * w_usize + (nc as usize)] {
                    let v = nodes[vi];
                    if v.terrain_cost > risk_limit {
                        continue;
                    }
                    let dz = f64::from(v.z_m) - uz;
                    if dz.abs() >= 0.06 && dz.abs() <= 0.35 {
                        let (vx, vy) = cell_to_world(grid, v.row, v.col);
                        gx += (vx - ux) * dz;
                        gy += (vy - uy) * dz;
                    }
                }
            }
        }
    }

    let count = tread.len() as f64;
    let (cx, cy, cz) = if count >= 2.0 {
        let (mx, my) = (sx / count, sy / count);
        // Snap centroid to the closest actual traversable node inside `tread`
        // so L/U-turn stair landings never place targets inside a corner wall.
        let mut best = (f64::INFINITY, bx, by, bz);
        for &ui in &tread {
            let u = nodes[ui];
            let (ux, uy) = cell_to_world(grid, u.row, u.col);
            let d = (ux - mx).hypot(uy - my);
            if d < best.0 {
                best = (d, ux, uy, f64::from(u.z_m));
            }
        }
        (best.1, best.2, best.3)
    } else {
        (bx, by, bz)
    };
    let yaw = if gx.hypot(gy) > 1e-4 {
        let grad_yaw = gy.atan2(gx);
        if (grad_yaw - default_yaw).cos() >= 0.0 {
            grad_yaw
        } else {
            grad_yaw + std::f64::consts::PI
        }
    } else {
        default_yaw
    };
    LtExplorePose3D {
        x: cx,
        y: cy,
        z: cz,
        yaw,
    }
}

/// Same-floor-first gate: while any candidate lies on the current floor (`|z - robot_z| <= 0.75 m`),
/// hold cross-floor candidates so the robot clears one floor before climbing/descending stairs,
/// unless an explicit cross-floor directed target overrides it.
pub fn filter_same_floor_first(
    candidates: Vec<LtExploreCandidate>,
    robot_z: f64,
    directed_target_z: Option<f64>,
) -> Vec<LtExploreCandidate> {
    if directed_target_z.is_some_and(|tz| (tz - robot_z).abs() > SAME_FLOOR_DZ_M) {
        return candidates;
    }
    let has_same_floor = candidates
        .iter()
        .any(|c| (c.z - robot_z).abs() <= SAME_FLOOR_DZ_M);
    if !has_same_floor {
        return candidates;
    }
    candidates
        .into_iter()
        .filter(|c| (c.z - robot_z).abs() <= SAME_FLOOR_DZ_M)
        .collect()
}
