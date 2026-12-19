//! 3D multi-level surface frontier analysis, RAEM staircase centerline alignment,
//! and same-floor-first gating for multi-floor autonomous exploration.

use std::cmp::Ordering;
use std::collections::{BinaryHeap, VecDeque};

use crate::frontier::{cell_to_world, mix64, GridView, LtExplorePose2D};
use crate::tare_policy::LtExploreCandidate;

pub const SURFACE_FLAG_FRONTIER: u8 = 1;
pub const SURFACE_FLAG_STAIR: u8 = 2;
pub const SAME_FLOOR_DZ_M: f64 = 0.75;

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
    if nodes.is_empty() || !grid.valid() {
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
        let cz = f64::from(cur.z_m);
        for dr in -1..=1 {
            let nr = cur.row + dr;
            if nr < 0 || nr >= h {
                continue;
            }
            for dc in -1..=1 {
                if dr == 0 && dc == 0 {
                    continue;
                }
                let nc = cur.col + dc;
                if nc < 0 || nc >= w {
                    continue;
                }
                let xy_step = if dr != 0 && dc != 0 {
                    res * std::f64::consts::SQRT_2
                } else {
                    res
                };
                for &nidx in &cols[(nr as usize) * w_usize + (nc as usize)] {
                    let nxt = nodes[nidx];
                    if nxt.terrain_cost > risk_limit {
                        continue;
                    }
                    let dz = (f64::from(nxt.z_m) - cz).abs();
                    if dz > max_step_m + 1e-6 {
                        continue;
                    }
                    // Match navd's 2-side diagonal support rule to prevent corner-cutting.
                    if dr != 0 && dc != 0 {
                        let mid_z = 0.5 * (cz + f64::from(nxt.z_m));
                        let has_side = |sr: i32, sc: i32| {
                            cols[(sr as usize) * w_usize + (sc as usize)].iter().any(|&si| {
                                let sn = nodes[si];
                                sn.terrain_cost <= risk_limit
                                    && (f64::from(sn.z_m) - mid_z).abs() <= max_step_m + 1e-6
                            })
                        };
                        if !has_side(cur.row, nc) || !has_side(nr, cur.col) {
                            continue;
                        }
                    }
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
                }
            }
        }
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
