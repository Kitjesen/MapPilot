use std::cmp::Ordering;
use std::collections::{BinaryHeap, VecDeque};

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

#[derive(Clone, Copy)]
struct QueueEntry {
    dist_bits: u64,
    pos: usize,
}

impl PartialEq for QueueEntry {
    fn eq(&self, other: &Self) -> bool {
        self.dist_bits == other.dist_bits && self.pos == other.pos
    }
}

impl Eq for QueueEntry {}

impl PartialOrd for QueueEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for QueueEntry {
    #[inline]
    fn cmp(&self, other: &Self) -> Ordering {
        // For finite non-negative distances and row-major `pos = row * width + col`,
        // integer comparison matches `(dist, row, col)` min-heap ordering identically.
        other
            .dist_bits
            .cmp(&self.dist_bits)
            .then_with(|| other.pos.cmp(&self.pos))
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
    let cells = grid.cells;
    let cell_count = cells.len();
    result.reachable = vec![0u8; cell_count];
    result.travel_distance_m = vec![f64::INFINITY; cell_count];

    let step_card = grid.resolution;
    let step_diag = DIAGONAL_COST * grid.resolution;

    let mut queue = BinaryHeap::with_capacity((cell_count / 8).clamp(64, 4096));
    let start_index = grid.index(robot_cell.row, robot_cell.col);
    result.travel_distance_m[start_index] = 0.0;
    queue.push(QueueEntry {
        dist_bits: 0.0f64.to_bits(),
        pos: start_index,
    });

    let mut iterations: usize = 0;
    while let Some(entry) = queue.pop() {
        let position = entry.pos;
        if result.reachable[position] != 0 {
            continue;
        }
        let dist = f64::from_bits(entry.dist_bits);
        if dist > result.travel_distance_m[position] + 1e-9 {
            continue;
        }
        result.reachable[position] = 1;
        result.reachable_free_cells += 1;

        iterations += 1;
        if (iterations & 1023) == 0 && cancel() {
            result.reason = "cancelled";
            return result;
        }

        let row = position / w;
        let col = position - row * w;
        let has_up = row > 0;
        let has_dn = row + 1 < h;
        let has_lt = col > 0;
        let has_rt = col + 1 < w;

        let up_pos = position.wrapping_sub(w);
        let dn_pos = position + w;
        let lt_pos = position.wrapping_sub(1);
        let rt_pos = position + 1;

        let up_free = has_up && cells[up_pos] == CELL_FREE;
        let dn_free = has_dn && cells[dn_pos] == CELL_FREE;
        let lt_free = has_lt && cells[lt_pos] == CELL_FREE;
        let rt_free = has_rt && cells[rt_pos] == CELL_FREE;

        let d_card = dist + step_card;
        let d_diag = dist + step_diag;

        // Expand cardinal neighbors first, then corner-cut-free diagonals reusing the
        // 4 cardinal free flags (cuts grid reads per settled cell by >2x).
        if up_free && d_card + 1e-9 < result.travel_distance_m[up_pos] {
            result.travel_distance_m[up_pos] = d_card;
            queue.push(QueueEntry {
                dist_bits: d_card.to_bits(),
                pos: up_pos,
            });
        }
        if dn_free && d_card + 1e-9 < result.travel_distance_m[dn_pos] {
            result.travel_distance_m[dn_pos] = d_card;
            queue.push(QueueEntry {
                dist_bits: d_card.to_bits(),
                pos: dn_pos,
            });
        }
        if lt_free && d_card + 1e-9 < result.travel_distance_m[lt_pos] {
            result.travel_distance_m[lt_pos] = d_card;
            queue.push(QueueEntry {
                dist_bits: d_card.to_bits(),
                pos: lt_pos,
            });
        }
        if rt_free && d_card + 1e-9 < result.travel_distance_m[rt_pos] {
            result.travel_distance_m[rt_pos] = d_card;
            queue.push(QueueEntry {
                dist_bits: d_card.to_bits(),
                pos: rt_pos,
            });
        }
        if up_free && lt_free {
            let p = up_pos - 1;
            if cells[p] == CELL_FREE && d_diag + 1e-9 < result.travel_distance_m[p] {
                result.travel_distance_m[p] = d_diag;
                queue.push(QueueEntry {
                    dist_bits: d_diag.to_bits(),
                    pos: p,
                });
            }
        }
        if up_free && rt_free {
            let p = up_pos + 1;
            if cells[p] == CELL_FREE && d_diag + 1e-9 < result.travel_distance_m[p] {
                result.travel_distance_m[p] = d_diag;
                queue.push(QueueEntry {
                    dist_bits: d_diag.to_bits(),
                    pos: p,
                });
            }
        }
        if dn_free && lt_free {
            let p = dn_pos - 1;
            if cells[p] == CELL_FREE && d_diag + 1e-9 < result.travel_distance_m[p] {
                result.travel_distance_m[p] = d_diag;
                queue.push(QueueEntry {
                    dist_bits: d_diag.to_bits(),
                    pos: p,
                });
            }
        }
        if dn_free && rt_free {
            let p = dn_pos + 1;
            if cells[p] == CELL_FREE && d_diag + 1e-9 < result.travel_distance_m[p] {
                result.travel_distance_m[p] = d_diag;
                queue.push(QueueEntry {
                    dist_bits: d_diag.to_bits(),
                    pos: p,
                });
            }
        }
    }

    let mut frontier = vec![0u8; cell_count];
    let mut frontier_positions = Vec::new();
    for row in 0..h {
        let row_off = row * w;
        let has_up = row > 0;
        let has_dn = row + 1 < h;
        for col in 0..w {
            let position = row_off + col;
            if result.reachable[position] == 0 {
                continue;
            }
            let touches_unknown = (has_up && cells[position - w] == CELL_UNKNOWN)
                || (has_dn && cells[position + w] == CELL_UNKNOWN)
                || (col > 0 && cells[position - 1] == CELL_UNKNOWN)
                || (col + 1 < w && cells[position + 1] == CELL_UNKNOWN);
            if touches_unknown {
                frontier[position] = 1;
                frontier_positions.push(position);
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
    let mut pending = VecDeque::new();
    for &start in &frontier_positions {
        if frontier[start] != 1 {
            continue;
        }
        let start_row = (start / w) as i32;
        let start_col = (start - (start_row as usize) * w) as i32;
        let mut cluster_cells = Vec::new();
        frontier[start] = 2;
        pending.push_back(LtExploreCell {
            row: start_row,
            col: start_col,
        });
        while let Some(current) = pending.pop_front() {
            cluster_cells.push(current);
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
                if frontier[position] != 1 {
                    continue;
                }
                frontier[position] = 2;
                pending.push_back(LtExploreCell {
                    row: next_row,
                    col: next_col,
                });
            }
        }
        if cluster_cells.len() < min_size {
            continue;
        }
        if result.clusters.len() >= max_frontier_clusters {
            result.resource_limited = true;
            result.reason = "resource_limit_frontier_clusters";
            return result;
        }
        let centroid = centroid_cell(&cluster_cells);
        let id = cluster_id(grid, centroid, cluster_cells.len());
        result.clusters.push(FrontierCluster {
            id,
            centroid,
            cells: cluster_cells,
        });
    }

    result.valid = true;
    result.reason = if result.clusters.is_empty() {
        "no_frontiers"
    } else {
        "ok"
    };
    result
}
