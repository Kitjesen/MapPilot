use std::collections::VecDeque;

pub const CELL_FREE: i8 = 0;
pub const CELL_OCCUPIED: i8 = 100;
pub const CELL_UNKNOWN: i8 = -1;

const NEIGHBOR_8: [(i32, i32); 8] = [
    (-1, -1),
    (-1, 0),
    (-1, 1),
    (0, -1),
    (0, 1),
    (1, -1),
    (1, 0),
    (1, 1),
];
const BOUNDARY_TOLERANCE: f64 = 1e-5;
const DIAGONAL_COST: f64 = 1.4142135623730951;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LtExploreCell {
    pub row: i32,
    pub col: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LtExplorePose2D {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct GridView<'a> {
    pub width: i32,
    pub height: i32,
    pub resolution: f64,
    pub origin_x: f64,
    pub origin_y: f64,
    pub cells: &'a [i8],
}

impl<'a> GridView<'a> {
    #[inline]
    pub fn valid(&self) -> bool {
        if self.width <= 0 || self.height <= 0 || !(self.resolution > 0.0) {
            return false;
        }
        let Some(expected) = (self.width as usize).checked_mul(self.height as usize) else {
            return false;
        };
        self.cells.len() == expected
    }

    #[inline]
    pub fn contract_valid(&self) -> bool {
        if !self.valid()
            || !self.resolution.is_finite()
            || !self.origin_x.is_finite()
            || !self.origin_y.is_finite()
        {
            return false;
        }
        self.cells
            .iter()
            .all(|&v| v == CELL_UNKNOWN || v == CELL_FREE || v == CELL_OCCUPIED)
    }

    #[inline]
    pub fn in_bounds(&self, row: i32, col: i32) -> bool {
        row >= 0 && row < self.height && col >= 0 && col < self.width
    }

    #[inline]
    pub fn index(&self, row: i32, col: i32) -> usize {
        (row as usize) * (self.width as usize) + (col as usize)
    }

    #[inline]
    pub fn at(&self, row: i32, col: i32) -> i8 {
        self.cells[self.index(row, col)]
    }

    #[inline]
    pub fn is_free(&self, row: i32, col: i32) -> bool {
        self.in_bounds(row, col) && self.at(row, col) == CELL_FREE
    }
}

#[derive(Clone, Debug)]
pub struct FrontierCluster {
    pub id: u64,
    pub centroid: LtExploreCell,
    pub cells: Vec<LtExploreCell>,
}

#[derive(Clone, Debug, Default)]
pub struct FrontierAnalysis {
    pub valid: bool,
    pub resource_limited: bool,
    pub reason: &'static str,
    pub robot_cell: LtExploreCell,
    pub reachable: Vec<u8>,
    pub travel_distance_m: Vec<f64>,
    pub clusters: Vec<FrontierCluster>,
    pub reachable_free_cells: usize,
    pub frontier_cells: usize,
}

#[inline]
fn stable_floor(mut value: f64) -> Option<i32> {
    if !value.is_finite() {
        return None;
    }
    let nearest = value.round();
    if (value - nearest).abs() <= BOUNDARY_TOLERANCE {
        value = nearest;
    }
    let floored = value.floor();
    if floored < (i32::MIN as f64) || floored > (i32::MAX as f64) {
        return None;
    }
    Some(floored as i32)
}

#[inline]
pub fn world_to_cell(grid: &GridView<'_>, x: f64, y: f64) -> Option<LtExploreCell> {
    if !grid.valid() || !x.is_finite() || !y.is_finite() {
        return None;
    }
    let col = stable_floor((x - grid.origin_x) / grid.resolution)?;
    let row = stable_floor((y - grid.origin_y) / grid.resolution)?;
    if !grid.in_bounds(row, col) {
        return None;
    }
    Some(LtExploreCell { row, col })
}

#[inline]
pub fn cell_to_world(grid: &GridView<'_>, row: i32, col: i32) -> (f64, f64) {
    (
        grid.origin_x + (col as f64 + 0.5) * grid.resolution,
        grid.origin_y + (row as f64 + 0.5) * grid.resolution,
    )
}

#[inline]
pub(crate) fn mix64(mut value: u64) -> u64 {
    value ^= value >> 30;
    value = value.wrapping_mul(0xbf58_476d_1ce4_e5b9);
    value ^= value >> 27;
    value = value.wrapping_mul(0x94d0_49bb_1331_11eb);
    value ^ (value >> 31)
}

fn cluster_id(grid: &GridView<'_>, centroid: LtExploreCell, size: usize) -> u64 {
    let (x, y) = cell_to_world(grid, centroid.row, centroid.col);
    let denom = grid.resolution.max(1e-9);
    let qx = (x / denom).round() as i64;
    let qy = (y / denom).round() as i64;
    mix64(qx as u64) ^ (mix64(qy as u64) << 1) ^ mix64(size as u64)
}

fn centroid_cell(cluster: &[LtExploreCell]) -> LtExploreCell {
    let mut row_sum = 0.0;
    let mut col_sum = 0.0;
    for cell in cluster {
        row_sum += cell.row as f64;
        col_sum += cell.col as f64;
    }
    let inv_len = 1.0 / (cluster.len() as f64);
    let center_row = row_sum * inv_len;
    let center_col = col_sum * inv_len;

    let mut best = cluster[0];
    let mut best_cost = f64::INFINITY;
    for &cell in cluster {
        let dr = cell.row as f64 - center_row;
        let dc = cell.col as f64 - center_col;
        let cost = dr * dr + dc * dc;
        if cost < best_cost {
            best_cost = cost;
            best = cell;
        }
    }
    best
}

pub fn has_free_line_of_sight(grid: &GridView<'_>, from: LtExplorePose2D, to: LtExplorePose2D) -> bool {
    let Some(start) = world_to_cell(grid, from.x, from.y) else {
        return false;
    };
    let Some(goal) = world_to_cell(grid, to.x, to.y) else {
        return false;
    };
    if !grid.is_free(start.row, start.col) || !grid.is_free(goal.row, goal.col) {
        return false;
    }

    let mut x = start.col;
    let mut y = start.row;
    let goal_x = goal.col;
    let goal_y = goal.row;
    let dx = (goal_x - x).abs();
    let sx = if x < goal_x { 1 } else { -1 };
    let dy = -(goal_y - y).abs();
    let sy = if y < goal_y { 1 } else { -1 };
    let mut error = dx + dy;

    loop {
        if !grid.is_free(y, x) {
            return false;
        }
        if x == goal_x && y == goal_y {
            return true;
        }
        let previous_x = x;
        let previous_y = y;
        let twice_error = 2 * error;
        if twice_error >= dy {
            error += dy;
            x += sx;
        }
        if twice_error <= dx {
            error += dx;
            y += sy;
        }
        if x != previous_x
            && y != previous_y
            && (!grid.is_free(previous_y, x) || !grid.is_free(y, previous_x))
        {
            return false;
        }
    }
}

/// Monotone 65-bucket radix min-heap on non-negative `f64::to_bits()` for O(N) 2D Dijkstra.
struct RadixMinHeapF64 {
    buckets: [Vec<(u64, u32)>; 65],
    non_empty: u128,
    last: u64,
    scratch: Vec<(u64, u32)>,
}

impl RadixMinHeapF64 {
    fn new() -> Self {
        Self {
            buckets: std::array::from_fn(|_| Vec::new()),
            non_empty: 0,
            last: 0,
            scratch: Vec::new(),
        }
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
    fn push(&mut self, dist: f64, pos: u32) {
        let key = dist.to_bits();
        let bi = Self::bucket_of(key, self.last);
        self.buckets[bi].push((key, pos));
        self.non_empty |= 1u128 << bi;
    }

    #[inline]
    fn pop(&mut self) -> Option<(f64, u32)> {
        if self.non_empty == 0 {
            return None;
        }
        let bi = self.non_empty.trailing_zeros() as usize;
        if bi == 0 {
            let (k, p) = self.buckets[0].pop().unwrap();
            if self.buckets[0].is_empty() {
                self.non_empty &= !1u128;
            }
            return Some((f64::from_bits(k), p));
        }
        self.non_empty &= !(1u128 << bi);
        std::mem::swap(&mut self.scratch, &mut self.buckets[bi]);
        let mut min_k = u64::MAX;
        for &(k, _) in &self.scratch {
            if k < min_k {
                min_k = k;
            }
        }
        self.last = min_k;
        for (k, p) in self.scratch.drain(..) {
            let nb = Self::bucket_of(k, min_k);
            self.buckets[nb].push((k, p));
            self.non_empty |= 1u128 << nb;
        }
        let (k, p) = self.buckets[0].pop().unwrap();
        if self.buckets[0].is_empty() {
            self.non_empty &= !1u128;
        }
        Some((f64::from_bits(k), p))
    }
}

pub fn analyze_frontiers<F>(
    grid: &GridView<'_>,
    robot: LtExplorePose2D,
    min_frontier_size: i32,
    max_frontier_cells: usize,
    max_frontier_clusters: usize,
    cancel: &mut F,
) -> FrontierAnalysis
where
    F: FnMut() -> bool,
{
    let mut result = FrontierAnalysis::default();
    if !grid.valid() {
        result.reason = "missing_grid";
        return result;
    }
    let Some(robot_cell) = world_to_cell(grid, robot.x, robot.y) else {
        result.reason = "robot_not_in_free_space";
        return result;
    };
    if !grid.is_free(robot_cell.row, robot_cell.col) {
        result.reason = "robot_not_in_free_space";
        return result;
    }
    result.robot_cell = robot_cell;

    let w = grid.width as usize;
    let h = grid.height as usize;
    let cell_count = grid.cells.len();
    let cells = grid.cells;
    result.reachable = vec![0u8; cell_count];
    result.travel_distance_m = vec![f64::INFINITY; cell_count];

    let step_orth = grid.resolution;
    let step_diag = DIAGONAL_COST * grid.resolution;
    let mut queue = RadixMinHeapF64::new();
    let start_index = grid.index(robot_cell.row, robot_cell.col);
    result.travel_distance_m[start_index] = 0.0;
    queue.push(0.0, start_index as u32);

    let mut iterations: usize = 0;
    let reachable = &mut result.reachable;
    let dists = &mut result.travel_distance_m;
    while let Some((dist, pos_u32)) = queue.pop() {
        let pos = pos_u32 as usize;
        if dist > dists[pos] + 1e-9 {
            continue;
        }
        if reachable[pos] == 0 {
            reachable[pos] = 1;
            result.reachable_free_cells += 1;
        }
        iterations += 1;
        if (iterations & 1023) == 0 && cancel() {
            result.reason = "cancelled";
            return result;
        }

        let row = pos / w;
        let col = pos - row * w;
        let has_u = row > 0;
        let has_d = row + 1 < h;
        let has_l = col > 0;
        let has_r = col + 1 < w;

        let free_u = has_u && cells[pos - w] == CELL_FREE;
        let free_d = has_d && cells[pos + w] == CELL_FREE;
        let free_l = has_l && cells[pos - 1] == CELL_FREE;
        let free_r = has_r && cells[pos + 1] == CELL_FREE;

        let nd_orth = dist + step_orth;
        if free_u {
            let np = pos - w;
            if nd_orth + 1e-9 < dists[np] {
                dists[np] = nd_orth;
                queue.push(nd_orth, np as u32);
            }
        }
        if free_d {
            let np = pos + w;
            if nd_orth + 1e-9 < dists[np] {
                dists[np] = nd_orth;
                queue.push(nd_orth, np as u32);
            }
        }
        if free_l {
            let np = pos - 1;
            if nd_orth + 1e-9 < dists[np] {
                dists[np] = nd_orth;
                queue.push(nd_orth, np as u32);
            }
        }
        if free_r {
            let np = pos + 1;
            if nd_orth + 1e-9 < dists[np] {
                dists[np] = nd_orth;
                queue.push(nd_orth, np as u32);
            }
        }

        let nd_diag = dist + step_diag;
        if free_u && free_l {
            let np = pos - w - 1;
            if cells[np] == CELL_FREE && nd_diag + 1e-9 < dists[np] {
                dists[np] = nd_diag;
                queue.push(nd_diag, np as u32);
            }
        }
        if free_u && free_r {
            let np = pos - w + 1;
            if cells[np] == CELL_FREE && nd_diag + 1e-9 < dists[np] {
                dists[np] = nd_diag;
                queue.push(nd_diag, np as u32);
            }
        }
        if free_d && free_l {
            let np = pos + w - 1;
            if cells[np] == CELL_FREE && nd_diag + 1e-9 < dists[np] {
                dists[np] = nd_diag;
                queue.push(nd_diag, np as u32);
            }
        }
        if free_d && free_r {
            let np = pos + w + 1;
            if cells[np] == CELL_FREE && nd_diag + 1e-9 < dists[np] {
                dists[np] = nd_diag;
                queue.push(nd_diag, np as u32);
            }
        }
    }

    let mut frontier = vec![0u8; cell_count];
    for row in 0..h {
        let row_off = row * w;
        let has_u = row > 0;
        let has_d = row + 1 < h;
        for col in 0..w {
            let position = row_off + col;
            if result.reachable[position] == 0 {
                continue;
            }
            let touches_unknown = (has_u && cells[position - w] == CELL_UNKNOWN)
                || (has_d && cells[position + w] == CELL_UNKNOWN)
                || (col > 0 && cells[position - 1] == CELL_UNKNOWN)
                || (col + 1 < w && cells[position + 1] == CELL_UNKNOWN);
            if touches_unknown {
                frontier[position] = 1;
                result.frontier_cells += 1;
                if result.frontier_cells > max_frontier_cells {
                    result.resource_limited = true;
                    result.reason = "resource_limit_frontier_cells";
                    return result;
                }
            }
        }
    }

    let min_size = min_frontier_size.max(1) as usize;
    let mut seen = vec![0u8; cell_count];
    let mut pending = VecDeque::new();
    for row in 0..grid.height {
        for col in 0..grid.width {
            let start = grid.index(row, col);
            if frontier[start] == 0 || seen[start] != 0 {
                continue;
            }
            let mut cells = Vec::new();
            seen[start] = 1;
            pending.push_back(LtExploreCell { row, col });
            while let Some(current) = pending.pop_front() {
                cells.push(current);
                iterations += 1;
                if (iterations & 1023) == 0 && cancel() {
                    result.reason = "cancelled";
                    return result;
                }
                for &(dr, dc) in &NEIGHBOR_8 {
                    let next_row = current.row + dr;
                    let next_col = current.col + dc;
                    if !grid.in_bounds(next_row, next_col) {
                        continue;
                    }
                    let position = grid.index(next_row, next_col);
                    if frontier[position] == 0 || seen[position] != 0 {
                        continue;
                    }
                    seen[position] = 1;
                    pending.push_back(LtExploreCell {
                        row: next_row,
                        col: next_col,
                    });
                }
            }
            if cells.len() < min_size {
                continue;
            }
            if result.clusters.len() >= max_frontier_clusters {
                result.resource_limited = true;
                result.reason = "resource_limit_frontier_clusters";
                return result;
            }
            let centroid = centroid_cell(&cells);
            let id = cluster_id(grid, centroid, cells.len());
            result.clusters.push(FrontierCluster {
                id,
                centroid,
                cells,
            });
        }
    }

    result.valid = true;
    result.reason = if result.clusters.is_empty() {
        "no_frontiers"
    } else {
        "ok"
    };
    result
}
