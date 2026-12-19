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

// Exact 8-slot Dial ring buffer for full uniform-grid Dijkstra.
// Bucket width is `0.5 * resolution`; every edge adds `>= 1.0 * resolution` (`>= +2` bins,
// `< +4` bins for diagonal `sqrt(2)`), so no cell in bucket `cur` can relax another cell
// in bucket `cur` or `cur + 1`, guaranteeing exact shortest distances in O(1) push/pop.
struct DialRingQueue {
    buckets: [Vec<(f64, u32, u32)>; 8],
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
    fn push(&mut self, bin: u64, dist: f64, row: u32, col: u32) {
        debug_assert!(bin >= self.cur_bin && bin - self.cur_bin < 8);
        self.buckets[(bin & 7) as usize].push((dist, row, col));
        self.remaining += 1;
    }

    #[inline(always)]
    fn pop(&mut self) -> Option<(f64, u32, u32)> {
        if self.remaining == 0 {
            return None;
        }
        loop {
            let slot = (self.cur_bin & 7) as usize;
            if let Some(item) = self.buckets[slot].pop() {
                self.remaining -= 1;
                return Some(item);
            }
            self.cur_bin += 1;
        }
    }
}

#[derive(Clone, Copy)]
struct HeapEntry {
    dist_bits: u64,
    row: u32,
    col: u32,
}

impl PartialEq for HeapEntry {
    fn eq(&self, other: &Self) -> bool {
        self.dist_bits == other.dist_bits && self.row == other.row && self.col == other.col
    }
}

impl Eq for HeapEntry {}

impl PartialOrd for HeapEntry {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for HeapEntry {
    #[inline]
    fn cmp(&self, other: &Self) -> Ordering {
        other.dist_bits.cmp(&self.dist_bits)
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
    queue: &mut DialRingQueue,
    cancel: &mut F,
) -> Result<(usize, usize), ()>
where
    F: FnMut() -> bool,
{
    let step_card = resolution;
    let step_diag = DIAGONAL_COST * resolution;
    let inv_half_step = 2.0 / resolution;
    queue.reset();

    let start_r = robot_cell.row as u32;
    let start_c = robot_cell.col as u32;
    let start_index = (start_r as usize) * w + (start_c as usize);
    travel_distance_m[start_index] = 0.0;
    queue.push(0, 0.0, start_r, start_c);

    let mut reachable_count: usize = 0;
    let mut iterations: usize = 0;
    while let Some((dist, r32, c32)) = queue.pop() {
        let row = r32 as usize;
        let col = c32 as usize;
        let position = row * w + col;
        if reachable[position] != 0 {
            continue;
        }
        if dist > travel_distance_m[position] + 1e-9 {
            continue;
        }
        reachable[position] = 1;
        reachable_count += 1;

        iterations += 1;
        if (iterations & 1023) == 0 && cancel() {
            return Err(());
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
        let card_bin = (d_card * inv_half_step) as u64;
        let d_diag = dist + step_diag;
        let diag_bin = (d_diag * inv_half_step) as u64;

        if up_free && d_card + 1e-9 < travel_distance_m[up_pos] {
            travel_distance_m[up_pos] = d_card;
            queue.push(card_bin, d_card, r32 - 1, c32);
        }
        if dn_free && d_card + 1e-9 < travel_distance_m[dn_pos] {
            travel_distance_m[dn_pos] = d_card;
            queue.push(card_bin, d_card, r32 + 1, c32);
        }
        if lt_free && d_card + 1e-9 < travel_distance_m[lt_pos] {
            travel_distance_m[lt_pos] = d_card;
            queue.push(card_bin, d_card, r32, c32 - 1);
        }
        if rt_free && d_card + 1e-9 < travel_distance_m[rt_pos] {
            travel_distance_m[rt_pos] = d_card;
            queue.push(card_bin, d_card, r32, c32 + 1);
        }
        if up_free && lt_free {
            let p = up_pos - 1;
            if cells[p] == CELL_FREE && d_diag + 1e-9 < travel_distance_m[p] {
                travel_distance_m[p] = d_diag;
                queue.push(diag_bin, d_diag, r32 - 1, c32 - 1);
            }
        }
        if up_free && rt_free {
            let p = up_pos + 1;
            if cells[p] == CELL_FREE && d_diag + 1e-9 < travel_distance_m[p] {
                travel_distance_m[p] = d_diag;
                queue.push(diag_bin, d_diag, r32 - 1, c32 + 1);
            }
        }
        if dn_free && lt_free {
            let p = dn_pos - 1;
            if cells[p] == CELL_FREE && d_diag + 1e-9 < travel_distance_m[p] {
                travel_distance_m[p] = d_diag;
                queue.push(diag_bin, d_diag, r32 + 1, c32 - 1);
            }
        }
        if dn_free && rt_free {
            let p = dn_pos + 1;
            if cells[p] == CELL_FREE && d_diag + 1e-9 < travel_distance_m[p] {
                travel_distance_m[p] = d_diag;
                queue.push(diag_bin, d_diag, r32 + 1, c32 + 1);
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
    pending: &mut VecDeque<LtExploreCell>,
    clusters: &mut Vec<FrontierCluster>,
    iterations: &mut usize,
    cancel: &mut F,
) -> Result<(), &'static str>
where
    F: FnMut() -> bool,
{
    let w = grid.width as usize;
    let min_size = min_frontier_size.max(1) as usize;
    clusters.clear();
    pending.clear();

    let mut status: Result<(), &'static str> = Ok(());
    'outer: for &start in frontier_positions {
        if frontier_flags[start] != 1 {
            continue;
        }
        let start_row = (start / w) as i32;
        let start_col = (start - (start_row as usize) * w) as i32;
        let mut cluster_cells = Vec::new();
        frontier_flags[start] = 2;
        pending.push_back(LtExploreCell {
            row: start_row,
            col: start_col,
        });
        while let Some(current) = pending.pop_front() {
            cluster_cells.push(current);
            *iterations += 1;
            if (*iterations & 1023) == 0 && cancel() {
                status = Err("cancelled");
                break 'outer;
            }
            for &(dr, dc) in &NEIGHBOR_8 {
                let next_row = current.row + dr;
                let next_col = current.col + dc;
                if !grid.in_bounds(next_row, next_col) {
                    continue;
                }
                let position = grid.index(next_row, next_col);
                if frontier_flags[position] != 1 {
                    continue;
                }
                frontier_flags[position] = 2;
                pending.push_back(LtExploreCell {
                    row: next_row,
                    col: next_col,
                });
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

    let mut queue = DialRingQueue::new();
    let Ok((reachable_count, mut iterations)) = run_dijkstra_full(
        cells,
        w,
        h,
        grid.resolution,
        robot_cell,
        &mut result.reachable,
        &mut result.travel_distance_m,
        &mut queue,
        cancel,
    ) else {
        result.reason = "cancelled";
        return result;
    };
    result.reachable_free_cells = reachable_count;

    let mut frontier = vec![0u8; cell_count];
    let mut frontier_positions = Vec::new();
    for row in 0..h {
        let row_off = row * w;
        for col in 0..w {
            let position = row_off + col;
            if result.reachable[position] == 0 {
                continue;
            }
            if touches_unknown_cell(cells, w, h, row, col, position) {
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

    let mut pending = VecDeque::new();
    if let Err(err) = cluster_frontiers(
        grid,
        &mut frontier,
        &frontier_positions,
        min_frontier_size,
        max_frontier_clusters,
        &mut pending,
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
    inc_heap: BinaryHeap<HeapEntry>,
    pending: VecDeque<LtExploreCell>,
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
            inc_heap: BinaryHeap::new(),
            pending: VecDeque::new(),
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
            &mut self.dial_queue,
            cancel,
        ) else {
            self.analysis.reason = "cancelled";
            return &self.analysis;
        };
        self.analysis.reachable_free_cells = reachable_count;

        for row in 0..h {
            let row_off = row * w;
            for col in 0..w {
                let position = row_off + col;
                if self.analysis.reachable[position] == 0 {
                    continue;
                }
                if touches_unknown_cell(cells, w, h, row, col, position) {
                    self.frontier_flags[position] = 1;
                    self.frontier_positions.push(position);
                    self.analysis.frontier_cells += 1;
                    if self.analysis.frontier_cells > max_frontier_cells {
                        self.analysis.resource_limited = true;
                        self.analysis.reason = "resource_limit_frontier_cells";
                        return &self.analysis;
                    }
                }
            }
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

        // Scan in 32-byte chunks so unchanged blocks skip byte-by-byte branching.
        let prev = self.prev_cells.as_slice();
        let reachable = self.analysis.reachable.as_slice();
        let mut idx = 0usize;
        while idx + 32 <= cell_count {
            if prev[idx..idx + 32] != cells[idx..idx + 32] {
                for j in idx..(idx + 32) {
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
            }
            idx += 32;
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
                        self.inc_heap.push(HeapEntry {
                            dist_bits: self.analysis.travel_distance_m[nb].to_bits(),
                            row: nr as u32,
                            col: nc as u32,
                        });
                    }
                }
            }

            let step_card = grid.resolution;
            let step_diag = DIAGONAL_COST * grid.resolution;
            while let Some(entry) = self.inc_heap.pop() {
                let r32 = entry.row;
                let c32 = entry.col;
                let row = r32 as usize;
                let col = c32 as usize;
                let position = row * w + col;
                if self.expand_epoch[position] == epoch {
                    continue;
                }
                let dist = f64::from_bits(entry.dist_bits);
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
                    self.inc_heap.push(HeapEntry {
                        dist_bits: d_card_bits,
                        row: r32 - 1,
                        col: c32,
                    });
                }
                if dn_free && d_card + 1e-9 < self.analysis.travel_distance_m[dn_pos] {
                    self.analysis.travel_distance_m[dn_pos] = d_card;
                    self.inc_heap.push(HeapEntry {
                        dist_bits: d_card_bits,
                        row: r32 + 1,
                        col: c32,
                    });
                }
                if lt_free && d_card + 1e-9 < self.analysis.travel_distance_m[lt_pos] {
                    self.analysis.travel_distance_m[lt_pos] = d_card;
                    self.inc_heap.push(HeapEntry {
                        dist_bits: d_card_bits,
                        row: r32,
                        col: c32 - 1,
                    });
                }
                if rt_free && d_card + 1e-9 < self.analysis.travel_distance_m[rt_pos] {
                    self.analysis.travel_distance_m[rt_pos] = d_card;
                    self.inc_heap.push(HeapEntry {
                        dist_bits: d_card_bits,
                        row: r32,
                        col: c32 + 1,
                    });
                }
                if up_free && lt_free {
                    let p = up_pos - 1;
                    if cells[p] == CELL_FREE && d_diag + 1e-9 < self.analysis.travel_distance_m[p] {
                        self.analysis.travel_distance_m[p] = d_diag;
                        self.inc_heap.push(HeapEntry {
                            dist_bits: d_diag_bits,
                            row: r32 - 1,
                            col: c32 - 1,
                        });
                    }
                }
                if up_free && rt_free {
                    let p = up_pos + 1;
                    if cells[p] == CELL_FREE && d_diag + 1e-9 < self.analysis.travel_distance_m[p] {
                        self.analysis.travel_distance_m[p] = d_diag;
                        self.inc_heap.push(HeapEntry {
                            dist_bits: d_diag_bits,
                            row: r32 - 1,
                            col: c32 + 1,
                        });
                    }
                }
                if dn_free && lt_free {
                    let p = dn_pos - 1;
                    if cells[p] == CELL_FREE && d_diag + 1e-9 < self.analysis.travel_distance_m[p] {
                        self.analysis.travel_distance_m[p] = d_diag;
                        self.inc_heap.push(HeapEntry {
                            dist_bits: d_diag_bits,
                            row: r32 + 1,
                            col: c32 - 1,
                        });
                    }
                }
                if dn_free && rt_free {
                    let p = dn_pos + 1;
                    if cells[p] == CELL_FREE && d_diag + 1e-9 < self.analysis.travel_distance_m[p] {
                        self.analysis.travel_distance_m[p] = d_diag;
                        self.inc_heap.push(HeapEntry {
                            dist_bits: d_diag_bits,
                            row: r32 + 1,
                            col: c32 + 1,
                        });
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
