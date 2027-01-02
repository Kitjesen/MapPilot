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

#[inline(always)]
pub fn has_free_line_of_sight_cells(
    grid: &GridView<'_>,
    start: LtExploreCell,
    goal: LtExploreCell,
) -> bool {
    if !grid.in_bounds(start.row, start.col) || !grid.in_bounds(goal.row, goal.col) {
        return false;
    }
    let w = grid.width as isize;
    let cells = grid.cells;
    let mut x = start.col;
    let mut y = start.row;
    let mut pos = (y as isize) * w + (x as isize);
    let goal_x = goal.col;
    let goal_y = goal.row;
    let goal_pos = (goal_y as isize) * w + (goal_x as isize);
    if cells[pos as usize] != CELL_FREE || cells[goal_pos as usize] != CELL_FREE {
        return false;
    }
    if x == goal_x && y == goal_y {
        return true;
    }

    let dx = (goal_x - x).abs();
    let sx = if x < goal_x { 1 } else { -1 };
    let dy = -(goal_y - y).abs();
    let sy = if y < goal_y { 1 } else { -1 };
    let step_x = sx as isize;
    let step_y = (sy as isize) * w;
    let mut error = dx + dy;

    loop {
        let prev_x = x;
        let prev_y = y;
        let prev_pos = pos;
        let twice_error = 2 * error;
        if twice_error >= dy {
            error += dy;
            x += sx;
            pos += step_x;
        }
        if twice_error <= dx {
            error += dx;
            y += sy;
            pos += step_y;
        }
        if x != prev_x
            && y != prev_y
            && (cells[(prev_pos + step_x) as usize] != CELL_FREE
                || cells[(prev_pos + step_y) as usize] != CELL_FREE)
        {
            return false;
        }
        if cells[pos as usize] != CELL_FREE {
            return false;
        }
        if x == goal_x && y == goal_y {
            return true;
        }
    }
}

pub fn has_free_line_of_sight(grid: &GridView<'_>, from: LtExplorePose2D, to: LtExplorePose2D) -> bool {
    let Some(start) = world_to_cell(grid, from.x, from.y) else {
        return false;
    };
    let Some(goal) = world_to_cell(grid, to.x, to.y) else {
        return false;
    };
    has_free_line_of_sight_cells(grid, start, goal)
}

// Exact 8-slot Dial ring buffer for full uniform-grid Dijkstra.
// Bucket width is `0.5 * resolution`; every edge adds `>= 1.0 * resolution` (`>= +2` bins,
// `< +4` bins for diagonal `sqrt(2)`). Because pushes to any cell strictly decrease its
// distance and buckets pop LIFO, the minimum-distance entry for a cell always pops first
// and `travel_distance_m[pos]` holds its exact distance, so each slot stores only 4B packed `(r,c)`.
struct DialRingQueue {
    buckets: [Vec<u32>; 8],
    cur_bin: u64,
    remaining: usize,
}

impl DialRingQueue {
    fn new() -> Self {
        Self {
            buckets: std::array::from_fn(|_| Vec::new()),
            cur_bin: 0,
            remaining: 0,
        }
    }

    fn reset(&mut self) {
        for b in &mut self.buckets {
            b.clear();
        }
        self.cur_bin = 0;
        self.remaining = 0;
    }

    #[inline(always)]
    fn push(&mut self, bin: u64, item: u32) {
        debug_assert!(bin >= self.cur_bin && bin - self.cur_bin < 8);
        self.buckets[(bin & 7) as usize].push(item);
        self.remaining += 1;
    }

    #[inline(always)]
    fn pop(&mut self) -> Option<(u64, u32)> {
        if self.remaining == 0 {
            return None;
        }
        loop {
            let slot = (self.cur_bin & 7) as usize;
            if let Some(item) = self.buckets[slot].pop() {
                self.remaining -= 1;
                return Some((self.cur_bin, item));
            }
            self.cur_bin += 1;
        }
    }
}

/// Exact monotone 65-bucket Radix Heap over non-negative IEEE-754 `f64::to_bits()` keys (`O(1)` push/pop).
struct RadixHeap {
    buckets: [Vec<(u64, u32, u32)>; 65],
    scratch: Vec<(u64, u32, u32)>,
    non_empty: u128,
    last: u64,
    len: usize,
}

impl RadixHeap {
    fn new() -> Self {
        Self {
            buckets: std::array::from_fn(|_| Vec::new()),
            scratch: Vec::new(),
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
    fn push(&mut self, key: u64, row: u32, col: u32) {
        debug_assert!(key >= self.last);
        let b = (64 - (key ^ self.last).leading_zeros()) as usize;
        self.buckets[b].push((key, row, col));
        self.non_empty |= 1u128 << b;
        self.len += 1;
    }

    #[inline(always)]
    fn pop(&mut self) -> Option<(u64, u32, u32)> {
        if self.len == 0 {
            return None;
        }
        if self.buckets[0].is_empty() {
            let b = self.non_empty.trailing_zeros() as usize;
            self.non_empty &= !(1u128 << b);
            std::mem::swap(&mut self.buckets[b], &mut self.scratch);
            let mut min_k = u64::MAX;
            for &(k, _, _) in &self.scratch {
                if k < min_k {
                    min_k = k;
                }
            }
            self.last = min_k;
            for (k, r, c) in self.scratch.drain(..) {
                let nb = (64 - (k ^ min_k).leading_zeros()) as usize;
                self.buckets[nb].push((k, r, c));
                self.non_empty |= 1u128 << nb;
            }
        }
        let item = self.buckets[0].pop().unwrap();
        if self.buckets[0].is_empty() {
            self.non_empty &= !1u128;
        }
        self.len -= 1;
        Some(item)
    }
}

#[inline(always)]
fn touches_unknown_cell(cells: &[i8], w: usize, h: usize, row: usize, col: usize, pos: usize) -> bool {
    (row > 0 && cells[pos - w] == CELL_UNKNOWN)
        || (row + 1 < h && cells[pos + w] == CELL_UNKNOWN)
        || (col > 0 && cells[pos - 1] == CELL_UNKNOWN)
        || (col + 1 < w && cells[pos + 1] == CELL_UNKNOWN)
}

#[allow(clippy::too_many_arguments)]
fn run_dijkstra_full<F>(
    cells: &[i8],
    w: usize,
    h: usize,
    resolution: f64,
    robot_cell: LtExploreCell,
    reachable: &mut [u8],
    travel_distance_m: &mut [f64],
    frontier_flags: &mut [u8],
    frontier_positions: &mut Vec<usize>,
    queue: &mut DialRingQueue,
    cancel: &mut F,
) -> Result<(usize, usize), ()>
where
    F: FnMut() -> bool,
{
    let step_card = resolution;
    let step_diag = DIAGONAL_COST * resolution;
    let half_step = 0.5 * resolution;
    let packed_rc = w <= 65535 && h <= 65535;
    queue.reset();
    frontier_positions.clear();

    let start_r = robot_cell.row as u32;
    let start_c = robot_cell.col as u32;
    let start_index = (start_r as usize) * w + (start_c as usize);
    travel_distance_m[start_index] = 0.0;
    let start_item = if packed_rc {
        (start_r << 16) | start_c
    } else {
        start_index as u32
    };
    queue.push(0, start_item);

    let mut reachable_count: usize = 0;
    let mut iterations: usize = 0;
    let mut last_bin = u64::MAX;
    let mut diag_thresh = 0.0f64;

    if packed_rc {
        while let Some((cur_bin, item)) = queue.pop() {
            let row = (item >> 16) as usize;
            let col = (item & 0xffff) as usize;
            let position = row * w + col;
            if reachable[position] != 0 {
                continue;
            }
            reachable[position] = 1;
            reachable_count += 1;
            let dist = travel_distance_m[position];

            iterations += 1;
            if (iterations & 1023) == 0 && cancel() {
                return Err(());
            }

            if cur_bin != last_bin {
                last_bin = cur_bin;
                diag_thresh = ((cur_bin + 3) as f64) * half_step;
            }

            let up_pos = position.wrapping_sub(w);
            let dn_pos = position + w;
            let lt_pos = position.wrapping_sub(1);
            let rt_pos = position + 1;

            let c_up = if row > 0 { cells[up_pos] } else { CELL_OCCUPIED };
            let c_dn = if row + 1 < h { cells[dn_pos] } else { CELL_OCCUPIED };
            let c_lt = if col > 0 { cells[lt_pos] } else { CELL_OCCUPIED };
            let c_rt = if col + 1 < w { cells[rt_pos] } else { CELL_OCCUPIED };

            if (c_up == CELL_UNKNOWN)
                | (c_dn == CELL_UNKNOWN)
                | (c_lt == CELL_UNKNOWN)
                | (c_rt == CELL_UNKNOWN)
            {
                frontier_flags[position] = 1;
                frontier_positions.push(position);
            }

            let up_free = c_up == CELL_FREE;
            let dn_free = c_dn == CELL_FREE;
            let lt_free = c_lt == CELL_FREE;
            let rt_free = c_rt == CELL_FREE;

            let d_card = dist + step_card;
            let d_card_eps = d_card + 1e-9;
            let card_slot = ((cur_bin + 2) & 7) as usize;
            let mut pushed = 0usize;
            {
                let b_card = &mut queue.buckets[card_slot];
                if up_free && reachable[up_pos] == 0 && d_card_eps < travel_distance_m[up_pos] {
                    travel_distance_m[up_pos] = d_card;
                    b_card.push(item - (1 << 16));
                    pushed += 1;
                }
                if dn_free && reachable[dn_pos] == 0 && d_card_eps < travel_distance_m[dn_pos] {
                    travel_distance_m[dn_pos] = d_card;
                    b_card.push(item + (1 << 16));
                    pushed += 1;
                }
                if lt_free && reachable[lt_pos] == 0 && d_card_eps < travel_distance_m[lt_pos] {
                    travel_distance_m[lt_pos] = d_card;
                    b_card.push(item - 1);
                    pushed += 1;
                }
                if rt_free && reachable[rt_pos] == 0 && d_card_eps < travel_distance_m[rt_pos] {
                    travel_distance_m[rt_pos] = d_card;
                    b_card.push(item + 1);
                    pushed += 1;
                }
            }

            if (up_free | dn_free) & (lt_free | rt_free) {
                let d_diag = dist + step_diag;
                let d_diag_eps = d_diag + 1e-9;
                // Exact bucket without float-to-int conversion: `step_diag = sqrt(2)*res`
                // lies in `(2.828, 3.829)` half-steps above `cur_bin`.
                let diag_slot = ((cur_bin + 2 + u64::from(d_diag >= diag_thresh)) & 7) as usize;
                let b_diag = &mut queue.buckets[diag_slot];
                if up_free && lt_free {
                    let p = up_pos - 1;
                    if reachable[p] == 0 && cells[p] == CELL_FREE && d_diag_eps < travel_distance_m[p] {
                        travel_distance_m[p] = d_diag;
                        b_diag.push(item - (1 << 16) - 1);
                        pushed += 1;
                    }
                }
                if up_free && rt_free {
                    let p = up_pos + 1;
                    if reachable[p] == 0 && cells[p] == CELL_FREE && d_diag_eps < travel_distance_m[p] {
                        travel_distance_m[p] = d_diag;
                        b_diag.push(item - (1 << 16) + 1);
                        pushed += 1;
                    }
                }
                if dn_free && lt_free {
                    let p = dn_pos - 1;
                    if reachable[p] == 0 && cells[p] == CELL_FREE && d_diag_eps < travel_distance_m[p] {
                        travel_distance_m[p] = d_diag;
                        b_diag.push(item + (1 << 16) - 1);
                        pushed += 1;
                    }
                }
                if dn_free && rt_free {
                    let p = dn_pos + 1;
                    if reachable[p] == 0 && cells[p] == CELL_FREE && d_diag_eps < travel_distance_m[p] {
                        travel_distance_m[p] = d_diag;
                        b_diag.push(item + (1 << 16) + 1);
                        pushed += 1;
                    }
                }
            }
            queue.remaining += pushed;
        }
    } else {
        while let Some((cur_bin, item)) = queue.pop() {
            let position = item as usize;
            let row = position / w;
            let col = position - row * w;
            if reachable[position] != 0 {
                continue;
            }
            reachable[position] = 1;
            reachable_count += 1;
            let dist = travel_distance_m[position];

            iterations += 1;
            if (iterations & 1023) == 0 && cancel() {
                return Err(());
            }

            if cur_bin != last_bin {
                last_bin = cur_bin;
                diag_thresh = ((cur_bin + 3) as f64) * half_step;
            }

            let up_pos = position.wrapping_sub(w);
            let dn_pos = position + w;
            let lt_pos = position.wrapping_sub(1);
            let rt_pos = position + 1;

            let c_up = if row > 0 { cells[up_pos] } else { CELL_OCCUPIED };
            let c_dn = if row + 1 < h { cells[dn_pos] } else { CELL_OCCUPIED };
            let c_lt = if col > 0 { cells[lt_pos] } else { CELL_OCCUPIED };
            let c_rt = if col + 1 < w { cells[rt_pos] } else { CELL_OCCUPIED };

            if (c_up == CELL_UNKNOWN)
                | (c_dn == CELL_UNKNOWN)
                | (c_lt == CELL_UNKNOWN)
                | (c_rt == CELL_UNKNOWN)
            {
                frontier_flags[position] = 1;
                frontier_positions.push(position);
            }

            let up_free = c_up == CELL_FREE;
            let dn_free = c_dn == CELL_FREE;
            let lt_free = c_lt == CELL_FREE;
            let rt_free = c_rt == CELL_FREE;

            let d_card = dist + step_card;
            let d_card_eps = d_card + 1e-9;
            let card_bin = cur_bin + 2;

            if up_free && reachable[up_pos] == 0 && d_card_eps < travel_distance_m[up_pos] {
                travel_distance_m[up_pos] = d_card;
                queue.push(card_bin, up_pos as u32);
            }
            if dn_free && reachable[dn_pos] == 0 && d_card_eps < travel_distance_m[dn_pos] {
                travel_distance_m[dn_pos] = d_card;
                queue.push(card_bin, dn_pos as u32);
            }
            if lt_free && reachable[lt_pos] == 0 && d_card_eps < travel_distance_m[lt_pos] {
                travel_distance_m[lt_pos] = d_card;
                queue.push(card_bin, lt_pos as u32);
            }
            if rt_free && reachable[rt_pos] == 0 && d_card_eps < travel_distance_m[rt_pos] {
                travel_distance_m[rt_pos] = d_card;
                queue.push(card_bin, rt_pos as u32);
            }

            if (up_free | dn_free) & (lt_free | rt_free) {
                let d_diag = dist + step_diag;
                let d_diag_eps = d_diag + 1e-9;
                let diag_bin = cur_bin + 2 + u64::from(d_diag >= diag_thresh);
                if up_free && lt_free {
                    let p = up_pos - 1;
                    if reachable[p] == 0 && cells[p] == CELL_FREE && d_diag_eps < travel_distance_m[p] {
                        travel_distance_m[p] = d_diag;
                        queue.push(diag_bin, p as u32);
                    }
                }
                if up_free && rt_free {
                    let p = up_pos + 1;
                    if reachable[p] == 0 && cells[p] == CELL_FREE && d_diag_eps < travel_distance_m[p] {
                        travel_distance_m[p] = d_diag;
                        queue.push(diag_bin, p as u32);
                    }
                }
                if dn_free && lt_free {
                    let p = dn_pos - 1;
                    if reachable[p] == 0 && cells[p] == CELL_FREE && d_diag_eps < travel_distance_m[p] {
                        travel_distance_m[p] = d_diag;
                        queue.push(diag_bin, p as u32);
                    }
                }
                if dn_free && rt_free {
                    let p = dn_pos + 1;
                    if reachable[p] == 0 && cells[p] == CELL_FREE && d_diag_eps < travel_distance_m[p] {
                        travel_distance_m[p] = d_diag;
                        queue.push(diag_bin, p as u32);
                    }
                }
            }
        }
    }
    Ok((reachable_count, iterations))
}

#[allow(clippy::too_many_arguments)]
fn cluster_frontiers<F>(
    grid: &GridView<'_>,
    frontier_flags: &mut [u8],
    frontier_positions: &[usize],
    min_frontier_size: i32,
    max_frontier_clusters: usize,
    pending: &mut Vec<usize>,
    clusters: &mut Vec<FrontierCluster>,
    iterations: &mut usize,
    cancel: &mut F,
) -> Result<(), &'static str>
where
    F: FnMut() -> bool,
{
    let w = grid.width as usize;
    let h = grid.height as usize;
    let min_size = min_frontier_size.max(1) as usize;
    clusters.clear();

    let mut status: Result<(), &'static str> = Ok(());
    'outer: for &start in frontier_positions {
        if frontier_flags[start] != 1 {
            continue;
        }
        let mut cluster_cells = Vec::new();
        frontier_flags[start] = 2;
        pending.clear();
        pending.push(start);
        let mut head = 0usize;
        while head < pending.len() {
            let cur_pos = pending[head];
            head += 1;
            let row = cur_pos / w;
            let col = cur_pos - row * w;
            cluster_cells.push(LtExploreCell {
                row: row as i32,
                col: col as i32,
            });
            *iterations += 1;
            if (*iterations & 1023) == 0 && cancel() {
                status = Err("cancelled");
                break 'outer;
            }
            let r_min = row.saturating_sub(1);
            let r_max = (row + 1).min(h - 1);
            let c_min = col.saturating_sub(1);
            let c_max = (col + 1).min(w - 1);
            for nr in r_min..=r_max {
                let row_off = nr * w;
                for nc in c_min..=c_max {
                    let nb = row_off + nc;
                    if frontier_flags[nb] == 1 {
                        frontier_flags[nb] = 2;
                        pending.push(nb);
                    }
                }
            }
        }
        if cluster_cells.len() < min_size {
            continue;
        }
        if clusters.len() >= max_frontier_clusters {
            status = Err("resource_limit_frontier_clusters");
            break;
        }
        let centroid = centroid_cell(&cluster_cells);
        let id = cluster_id(grid, centroid, cluster_cells.len());
        clusters.push(FrontierCluster {
            id,
            centroid,
            cells: cluster_cells,
        });
    }

    // Restore frontier markers to `1` so incremental updates can reuse `frontier_flags`.
    for &p in frontier_positions {
        frontier_flags[p] = 1;
    }
    status
}

// Resolve the robot's cell, bridging up to 1.0 m when the exact body footprint falls
// inside a LiDAR under-belly blind spot or 2D obstacle-inflation rim.
fn resolve_robot_free_cell(grid: &GridView<'_>, robot: LtExplorePose2D) -> Option<LtExploreCell> {
    let origin = world_to_cell(grid, robot.x, robot.y)?;
    if grid.is_free(origin.row, origin.col) {
        return Some(origin);
    }
    let max_cells = (1.0 / grid.resolution).ceil().clamp(1.0, 8.0) as i32;
    let max_d2 = max_cells * max_cells;
    let mut best: Option<(i32, LtExploreCell)> = None;
    for dr in -max_cells..=max_cells {
        let nr = origin.row + dr;
        if nr < 0 || nr >= grid.height {
            continue;
        }
        for dc in -max_cells..=max_cells {
            let d2 = dr * dr + dc * dc;
            if d2 == 0 || d2 > max_d2 {
                continue;
            }
            let nc = origin.col + dc;
            if nc < 0 || nc >= grid.width || !grid.is_free(nr, nc) {
                continue;
            }
            let cand = LtExploreCell { row: nr, col: nc };
            let better = match best {
                None => true,
                Some((bd2, bc)) => {
                    d2 < bd2 || (d2 == bd2 && (cand.row, cand.col) < (bc.row, bc.col))
                }
            };
            if better {
                best = Some((d2, cand));
            }
        }
    }
    best.map(|(_, c)| c)
}

struct FrontierScratch {
    queue: DialRingQueue,
    frontier_flags: Vec<u8>,
    frontier_positions: Vec<usize>,
    pending: Vec<usize>,
}

impl FrontierScratch {
    fn new() -> Self {
        Self {
            queue: DialRingQueue::new(),
            frontier_flags: Vec::new(),
            frontier_positions: Vec::new(),
            pending: Vec::new(),
        }
    }
}

std::thread_local! {
    static TLS_FRONTIER_SCRATCH: std::cell::RefCell<FrontierScratch> =
        std::cell::RefCell::new(FrontierScratch::new());
}

fn analyze_frontiers_with_scratch<F>(
    grid: &GridView<'_>,
    robot: LtExplorePose2D,
    min_frontier_size: i32,
    max_frontier_cells: usize,
    max_frontier_clusters: usize,
    scratch: &mut FrontierScratch,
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
    let Some(robot_cell) = resolve_robot_free_cell(grid, robot) else {
        result.reason = "robot_not_in_free_space";
        return result;
    };
    result.robot_cell = robot_cell;

    let w = grid.width as usize;
    let h = grid.height as usize;
    let cells = grid.cells;
    let cell_count = cells.len();
    result.reachable = vec![0u8; cell_count];
    result.travel_distance_m = vec![f64::INFINITY; cell_count];

    if scratch.frontier_flags.len() < cell_count {
        scratch.frontier_flags.resize(cell_count, 0);
    } else {
        for &p in &scratch.frontier_positions {
            if p < scratch.frontier_flags.len() {
                scratch.frontier_flags[p] = 0;
            }
        }
    }

    let Ok((reachable_count, mut iterations)) = run_dijkstra_full(
        cells,
        w,
        h,
        grid.resolution,
        robot_cell,
        &mut result.reachable,
        &mut result.travel_distance_m,
        &mut scratch.frontier_flags[..cell_count],
        &mut scratch.frontier_positions,
        &mut scratch.queue,
        cancel,
    ) else {
        result.reason = "cancelled";
        return result;
    };
    result.reachable_free_cells = reachable_count;
    result.frontier_cells = scratch.frontier_positions.len();
    if result.frontier_cells > max_frontier_cells {
        result.resource_limited = true;
        result.reason = "resource_limit_frontier_cells";
        return result;
    }
    scratch.frontier_positions.sort_unstable();

    if let Err(err) = cluster_frontiers(
        grid,
        &mut scratch.frontier_flags[..cell_count],
        &scratch.frontier_positions,
        min_frontier_size,
        max_frontier_clusters,
        &mut scratch.pending,
        &mut result.clusters,
        &mut iterations,
        cancel,
    ) {
        result.resource_limited = err == "resource_limit_frontier_clusters";
        result.reason = err;
        return result;
    }

    result.valid = true;
    result.reason = if result.clusters.is_empty() {
        "no_frontiers"
    } else {
        "ok"
    };
    result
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
    TLS_FRONTIER_SCRATCH.with(|cell| {
        if let Ok(mut guard) = cell.try_borrow_mut() {
            analyze_frontiers_with_scratch(
                grid,
                robot,
                min_frontier_size,
                max_frontier_cells,
                max_frontier_clusters,
                &mut guard,
                cancel,
            )
        } else {
            let mut local = FrontierScratch::new();
            analyze_frontiers_with_scratch(
                grid,
                robot,
                min_frontier_size,
                max_frontier_cells,
                max_frontier_clusters,
                &mut local,
                cancel,
            )
        }
    })
}

/// Reusable frontier analysis workspace with exact cache-hit and monotone incremental
/// wavefront fast paths (bit-exact parity with `analyze_frontiers`).
pub struct FrontierCache {
    width: i32,
    height: i32,
    resolution_bits: u64,
    origin_x_bits: u64,
    origin_y_bits: u64,
    min_frontier_size: i32,
    max_frontier_cells: usize,
    max_frontier_clusters: usize,
    prev_cells: Vec<i8>,
    analysis: FrontierAnalysis,
    frontier_flags: Vec<u8>,
    frontier_positions: Vec<usize>,
    dial_queue: DialRingQueue,
    inc_heap: RadixHeap,
    pending: Vec<usize>,
    dirty: Vec<usize>,
    dirty_free: Vec<usize>,
    newly_reached: Vec<usize>,
    seed_epoch: Vec<u32>,
    expand_epoch: Vec<u32>,
    check_epoch: Vec<u32>,
    epoch: u32,
    valid: bool,
}

impl Default for FrontierCache {
    fn default() -> Self {
        Self::new()
    }
}

impl FrontierCache {
    pub fn new() -> Self {
        Self {
            width: 0,
            height: 0,
            resolution_bits: 0,
            origin_x_bits: 0,
            origin_y_bits: 0,
            min_frontier_size: 0,
            max_frontier_cells: 0,
            max_frontier_clusters: 0,
            prev_cells: Vec::new(),
            analysis: FrontierAnalysis::default(),
            frontier_flags: Vec::new(),
            frontier_positions: Vec::new(),
            dial_queue: DialRingQueue::new(),
            inc_heap: RadixHeap::new(),
            pending: Vec::new(),
            dirty: Vec::new(),
            dirty_free: Vec::new(),
            newly_reached: Vec::new(),
            seed_epoch: Vec::new(),
            expand_epoch: Vec::new(),
            check_epoch: Vec::new(),
            epoch: 0,
            valid: false,
        }
    }

    pub fn clear(&mut self) {
        self.valid = false;
        self.prev_cells.clear();
        self.frontier_positions.clear();
    }

    #[inline]
    fn meta_matches(&self, grid: &GridView<'_>) -> bool {
        self.width == grid.width
            && self.height == grid.height
            && self.resolution_bits == grid.resolution.to_bits()
            && self.origin_x_bits == grid.origin_x.to_bits()
            && self.origin_y_bits == grid.origin_y.to_bits()
    }

    /// True if `grid` matches the already-validated cached occupancy grid byte-for-byte.
    #[inline]
    pub fn matches_validated_grid(&self, grid: &GridView<'_>) -> bool {
        self.valid && self.meta_matches(grid) && self.prev_cells.as_slice() == grid.cells
    }

    fn next_epoch(&mut self, cell_count: usize) -> u32 {
        if self.seed_epoch.len() != cell_count {
            self.seed_epoch.resize(cell_count, 0);
            self.expand_epoch.resize(cell_count, 0);
            self.check_epoch.resize(cell_count, 0);
        }
        self.epoch = self.epoch.wrapping_add(1);
        if self.epoch == 0 {
            self.seed_epoch.fill(0);
            self.expand_epoch.fill(0);
            self.check_epoch.fill(0);
            self.epoch = 1;
        }
        self.epoch
    }

    pub fn analyze<F>(
        &mut self,
        grid: &GridView<'_>,
        robot: LtExplorePose2D,
        min_frontier_size: i32,
        max_frontier_cells: usize,
        max_frontier_clusters: usize,
        cancel: &mut F,
    ) -> &FrontierAnalysis
    where
        F: FnMut() -> bool,
    {
        if !grid.valid() {
            self.valid = false;
            self.analysis.valid = false;
            self.analysis.resource_limited = false;
            self.analysis.reason = "missing_grid";
            self.analysis.reachable_free_cells = 0;
            self.analysis.frontier_cells = 0;
            self.analysis.clusters.clear();
            return &self.analysis;
        }
        let Some(robot_cell) = resolve_robot_free_cell(grid, robot) else {
            self.valid = false;
            self.analysis.valid = false;
            self.analysis.resource_limited = false;
            self.analysis.reason = "robot_not_in_free_space";
            self.analysis.reachable_free_cells = 0;
            self.analysis.frontier_cells = 0;
            self.analysis.clusters.clear();
            return &self.analysis;
        };

        let cell_count = grid.cells.len();
        let params_match = self.valid
            && self.meta_matches(grid)
            && self.analysis.robot_cell == robot_cell
            && self.min_frontier_size == min_frontier_size
            && self.max_frontier_cells == max_frontier_cells
            && self.max_frontier_clusters == max_frontier_clusters;

        if params_match {
            // Fast path 1: byte-identical grid -> O(N) memcmp (~2us for 40KB), zero recompute.
            if self.prev_cells.as_slice() == grid.cells {
                return &self.analysis;
            }
            // Fast path 2: monotone incremental wavefront when <= 10% cells changed and no
            // previously reachable cell became non-free.
            if self.try_incremental_update(grid, min_frontier_size, max_frontier_clusters, max_frontier_cells, cancel) {
                return &self.analysis;
            }
        }

        // Cold path: reuse workspace buffers without reallocating.
        self.valid = false;
        self.analysis.valid = false;
        self.analysis.resource_limited = false;
        self.analysis.reason = "";
        self.analysis.robot_cell = robot_cell;
        self.analysis.reachable_free_cells = 0;
        self.analysis.frontier_cells = 0;
        self.analysis.clusters.clear();

        self.analysis.reachable.resize(cell_count, 0);
        self.analysis.reachable.fill(0);
        self.analysis.travel_distance_m.resize(cell_count, f64::INFINITY);
        self.analysis.travel_distance_m.fill(f64::INFINITY);
        self.frontier_flags.resize(cell_count, 0);
        self.frontier_flags.fill(0);
        self.frontier_positions.clear();

        let w = grid.width as usize;
        let h = grid.height as usize;
        let cells = grid.cells;

        let Ok((reachable_count, mut iterations)) = run_dijkstra_full(
            cells,
            w,
            h,
            grid.resolution,
            robot_cell,
            &mut self.analysis.reachable,
            &mut self.analysis.travel_distance_m,
            &mut self.frontier_flags,
            &mut self.frontier_positions,
            &mut self.dial_queue,
            cancel,
        ) else {
            self.analysis.reason = "cancelled";
            return &self.analysis;
        };
        self.analysis.reachable_free_cells = reachable_count;
        self.analysis.frontier_cells = self.frontier_positions.len();
        if self.analysis.frontier_cells > max_frontier_cells {
            self.analysis.resource_limited = true;
            self.analysis.reason = "resource_limit_frontier_cells";
            return &self.analysis;
        }
        self.frontier_positions.sort_unstable();

        if let Err(err) = cluster_frontiers(
            grid,
            &mut self.frontier_flags,
            &self.frontier_positions,
            min_frontier_size,
            max_frontier_clusters,
            &mut self.pending,
            &mut self.analysis.clusters,
            &mut iterations,
            cancel,
        ) {
            self.analysis.resource_limited = err == "resource_limit_frontier_clusters";
            self.analysis.reason = err;
            return &self.analysis;
        }

        self.analysis.valid = true;
        self.analysis.reason = if self.analysis.clusters.is_empty() {
            "no_frontiers"
        } else {
            "ok"
        };
        self.width = grid.width;
        self.height = grid.height;
        self.resolution_bits = grid.resolution.to_bits();
        self.origin_x_bits = grid.origin_x.to_bits();
        self.origin_y_bits = grid.origin_y.to_bits();
        self.min_frontier_size = min_frontier_size;
        self.max_frontier_cells = max_frontier_cells;
        self.max_frontier_clusters = max_frontier_clusters;
        self.prev_cells.clear();
        self.prev_cells.extend_from_slice(cells);
        self.valid = true;
        &self.analysis
    }

    fn try_incremental_update<F>(
        &mut self,
        grid: &GridView<'_>,
        min_frontier_size: i32,
        max_frontier_clusters: usize,
        max_frontier_cells: usize,
        cancel: &mut F,
    ) -> bool
    where
        F: FnMut() -> bool,
    {
        let cells = grid.cells;
        let cell_count = cells.len();
        let max_dirty = (cell_count / 10).max(64);
        self.dirty.clear();
        self.dirty_free.clear();

        // Scan in 64-byte chunks so unchanged blocks skip byte-by-byte branching.
        let prev = self.prev_cells.as_slice();
        let reachable = self.analysis.reachable.as_slice();
        let mut idx = 0usize;
        for (p_blk, c_blk) in prev.chunks_exact(64).zip(cells.chunks_exact(64)) {
            if p_blk != c_blk {
                for off in 0..64 {
                    if p_blk[off] != c_blk[off] {
                        let j = idx + off;
                        if reachable[j] != 0 && c_blk[off] != CELL_FREE {
                            return false;
                        }
                        self.dirty.push(j);
                        if c_blk[off] == CELL_FREE {
                            self.dirty_free.push(j);
                        }
                        if self.dirty.len() > max_dirty {
                            return false;
                        }
                    }
                }
            }
            idx += 64;
        }
        for j in idx..cell_count {
            if prev[j] != cells[j] {
                if reachable[j] != 0 && cells[j] != CELL_FREE {
                    return false;
                }
                self.dirty.push(j);
                if cells[j] == CELL_FREE {
                    self.dirty_free.push(j);
                }
                if self.dirty.len() > max_dirty {
                    return false;
                }
            }
        }

        // Mutating cached state below: mark invalid until the full update commits cleanly.
        self.valid = false;
        let w = grid.width as usize;
        let h = grid.height as usize;
        let epoch = self.next_epoch(cell_count);

        self.newly_reached.clear();
        let mut iterations: usize = 0;

        if !self.dirty_free.is_empty() {
            self.inc_heap.clear();
            for &pos in &self.dirty_free {
                let r = (pos / w) as i32;
                let c = (pos - (r as usize) * w) as i32;
                for &(dr, dc) in &NEIGHBOR_8 {
                    let nr = r + dr;
                    let nc = c + dc;
                    if !grid.in_bounds(nr, nc) {
                        continue;
                    }
                    let nb = (nr as usize) * w + (nc as usize);
                    if self.analysis.reachable[nb] != 0 && self.seed_epoch[nb] != epoch {
                        self.seed_epoch[nb] = epoch;
                        self.inc_heap.push(
                            self.analysis.travel_distance_m[nb].to_bits(),
                            nr as u32,
                            nc as u32,
                        );
                    }
                }
            }

            let step_card = grid.resolution;
            let step_diag = DIAGONAL_COST * grid.resolution;
            while let Some((dist_bits, r32, c32)) = self.inc_heap.pop() {
                let row = r32 as usize;
                let col = c32 as usize;
                let position = row * w + col;
                if self.expand_epoch[position] == epoch {
                    continue;
                }
                let dist = f64::from_bits(dist_bits);
                if dist > self.analysis.travel_distance_m[position] + 1e-9 {
                    continue;
                }
                self.expand_epoch[position] = epoch;
                if self.analysis.reachable[position] == 0 {
                    self.analysis.reachable[position] = 1;
                    self.analysis.reachable_free_cells += 1;
                    self.newly_reached.push(position);
                }

                iterations += 1;
                if (iterations & 1023) == 0 && cancel() {
                    self.analysis.valid = false;
                    self.analysis.resource_limited = false;
                    self.analysis.reason = "cancelled";
                    return true;
                }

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
                let d_card_bits = d_card.to_bits();
                let d_diag = dist + step_diag;
                let d_diag_bits = d_diag.to_bits();

                if up_free && d_card + 1e-9 < self.analysis.travel_distance_m[up_pos] {
                    self.analysis.travel_distance_m[up_pos] = d_card;
                    self.inc_heap.push(d_card_bits, r32 - 1, c32);
                }
                if dn_free && d_card + 1e-9 < self.analysis.travel_distance_m[dn_pos] {
                    self.analysis.travel_distance_m[dn_pos] = d_card;
                    self.inc_heap.push(d_card_bits, r32 + 1, c32);
                }
                if lt_free && d_card + 1e-9 < self.analysis.travel_distance_m[lt_pos] {
                    self.analysis.travel_distance_m[lt_pos] = d_card;
                    self.inc_heap.push(d_card_bits, r32, c32 - 1);
                }
                if rt_free && d_card + 1e-9 < self.analysis.travel_distance_m[rt_pos] {
                    self.analysis.travel_distance_m[rt_pos] = d_card;
                    self.inc_heap.push(d_card_bits, r32, c32 + 1);
                }
                if up_free && lt_free {
                    let p = up_pos - 1;
                    if cells[p] == CELL_FREE && d_diag + 1e-9 < self.analysis.travel_distance_m[p] {
                        self.analysis.travel_distance_m[p] = d_diag;
                        self.inc_heap.push(d_diag_bits, r32 - 1, c32 - 1);
                    }
                }
                if up_free && rt_free {
                    let p = up_pos + 1;
                    if cells[p] == CELL_FREE && d_diag + 1e-9 < self.analysis.travel_distance_m[p] {
                        self.analysis.travel_distance_m[p] = d_diag;
                        self.inc_heap.push(d_diag_bits, r32 - 1, c32 + 1);
                    }
                }
                if dn_free && lt_free {
                    let p = dn_pos - 1;
                    if cells[p] == CELL_FREE && d_diag + 1e-9 < self.analysis.travel_distance_m[p] {
                        self.analysis.travel_distance_m[p] = d_diag;
                        self.inc_heap.push(d_diag_bits, r32 + 1, c32 - 1);
                    }
                }
                if dn_free && rt_free {
                    let p = dn_pos + 1;
                    if cells[p] == CELL_FREE && d_diag + 1e-9 < self.analysis.travel_distance_m[p] {
                        self.analysis.travel_distance_m[p] = d_diag;
                        self.inc_heap.push(d_diag_bits, r32 + 1, c32 + 1);
                    }
                }
            }
        }

        // Update frontier flags only around dirty and newly-reached cells.
        let mut any_added = false;
        let mut any_removed = false;
        let reachable = self.analysis.reachable.as_slice();
        let frontier_cells = &mut self.analysis.frontier_cells;
        let check_epoch = &mut self.check_epoch;
        let frontier_flags = &mut self.frontier_flags;
        let frontier_positions = &mut self.frontier_positions;
        let mut update_cell = |pos: usize, row: usize, col: usize| {
            if check_epoch[pos] == epoch {
                return;
            }
            check_epoch[pos] = epoch;
            let now = reachable[pos] != 0 && touches_unknown_cell(cells, w, h, row, col, pos);
            let old = frontier_flags[pos] != 0;
            if now && !old {
                frontier_flags[pos] = 1;
                frontier_positions.push(pos);
                *frontier_cells += 1;
                any_added = true;
            } else if !now && old {
                frontier_flags[pos] = 0;
                *frontier_cells -= 1;
                any_removed = true;
            }
        };

        for &pos in &self.dirty {
            let r = pos / w;
            let c = pos - r * w;
            update_cell(pos, r, c);
            if r > 0 {
                update_cell(pos - w, r - 1, c);
            }
            if r + 1 < h {
                update_cell(pos + w, r + 1, c);
            }
            if c > 0 {
                update_cell(pos - 1, r, c - 1);
            }
            if c + 1 < w {
                update_cell(pos + 1, r, c + 1);
            }
        }
        for &pos in &self.newly_reached {
            let r = pos / w;
            let c = pos - r * w;
            update_cell(pos, r, c);
        }

        if self.analysis.frontier_cells > max_frontier_cells {
            // Defer to cold path for exact row-major frontier_cells count on limit hit.
            return false;
        }

        if any_added || any_removed {
            if any_removed {
                let flags = &self.frontier_flags;
                self.frontier_positions.retain(|&p| flags[p] == 1);
            }
            if any_added {
                self.frontier_positions.sort_unstable();
            }
            if let Err(err) = cluster_frontiers(
                grid,
                &mut self.frontier_flags,
                &self.frontier_positions,
                min_frontier_size,
                max_frontier_clusters,
                &mut self.pending,
                &mut self.analysis.clusters,
                &mut iterations,
                cancel,
            ) {
                self.analysis.valid = false;
                self.analysis.resource_limited = err == "resource_limit_frontier_clusters";
                self.analysis.reason = err;
                return true;
            }
        }

        for &pos in &self.dirty {
            self.prev_cells[pos] = cells[pos];
        }
        self.analysis.valid = true;
        self.analysis.resource_limited = false;
        self.analysis.reason = if self.analysis.clusters.is_empty() {
            "no_frontiers"
        } else {
            "ok"
        };
        self.valid = true;
        true
    }
}
