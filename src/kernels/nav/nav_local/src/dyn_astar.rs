//! Deterministic 3D Dynamic A* voxel pathfinder for SCAN local planning.
//!
//! Zero `unsafe` in pure logic: C callback bridges are adapted at the `extern "C"` boundary
//! (`lib.rs`) via closures.
//!
//! Matches C++ `nav_kernel::local::scan::upstream::AStar` 100%:
//! - Reusable `(pool_x * pool_y)` `GridNode` pool with monotonic `rounds` stamp
//! - Exact 8-neighbor iteration order, 3D diagonal heuristic with `1 + 1/10000` tie-breaker,
//!   and identical Floyd binary min-heap ordering (`std::push_heap` / `std::pop_heap`)
//! - Start/end index adjustment (backward ray walk + 12-cell XY ring search + 8-heading
//!   guide endpoint admissibility) and Z-plane linear interpolation along XY chord
//! - Direct zero-overhead Rust `ScanGridView::cylinder_occupancy` fast path

use std::time::Instant;

use lingtu_nav_geom::scan_grid::ScanGridView;

const SQRT_2: f64 = std::f64::consts::SQRT_2;
const SQRT_3: f64 = 1.732_050_807_568_877_2;
const INFINITY_SCORE: f64 = (1 << 20) as f64;
const TIE_BREAKER: f64 = 1.0 + 1.0 / 10000.0;
const TIMEOUT_S: f64 = 0.2;

pub const LT_SCAN_ASTAR_SUCCESS: i32 = 0;
pub const LT_SCAN_ASTAR_INIT_ERROR: i32 = 1;
pub const LT_SCAN_ASTAR_SEARCH_ERROR: i32 = 2;

#[derive(Clone, Copy)]
struct NeighborOffset {
    dx: i32,
    dy: i32,
    yaw: f64,
    xy_dist_sq: i32,
    flat_step_cost: f64,
    dz1_step_cost: f64,
}

#[inline]
fn neighbor_offsets() -> [NeighborOffset; 8] {
    [
        NeighborOffset {
            dx: -1,
            dy: -1,
            yaw: (-1.0_f64).atan2(-1.0),
            xy_dist_sq: 2,
            flat_step_cost: SQRT_2,
            dz1_step_cost: SQRT_3,
        },
        NeighborOffset {
            dx: -1,
            dy: 0,
            yaw: (0.0_f64).atan2(-1.0),
            xy_dist_sq: 1,
            flat_step_cost: 1.0,
            dz1_step_cost: SQRT_2,
        },
        NeighborOffset {
            dx: -1,
            dy: 1,
            yaw: (1.0_f64).atan2(-1.0),
            xy_dist_sq: 2,
            flat_step_cost: SQRT_2,
            dz1_step_cost: SQRT_3,
        },
        NeighborOffset {
            dx: 0,
            dy: -1,
            yaw: (-1.0_f64).atan2(0.0),
            xy_dist_sq: 1,
            flat_step_cost: 1.0,
            dz1_step_cost: SQRT_2,
        },
        NeighborOffset {
            dx: 0,
            dy: 1,
            yaw: (1.0_f64).atan2(0.0),
            xy_dist_sq: 1,
            flat_step_cost: 1.0,
            dz1_step_cost: SQRT_2,
        },
        NeighborOffset {
            dx: 1,
            dy: -1,
            yaw: (-1.0_f64).atan2(1.0),
            xy_dist_sq: 2,
            flat_step_cost: SQRT_2,
            dz1_step_cost: SQRT_3,
        },
        NeighborOffset {
            dx: 1,
            dy: 0,
            yaw: (0.0_f64).atan2(1.0),
            xy_dist_sq: 1,
            flat_step_cost: 1.0,
            dz1_step_cost: SQRT_2,
        },
        NeighborOffset {
            dx: 1,
            dy: 1,
            yaw: (1.0_f64).atan2(1.0),
            xy_dist_sq: 2,
            flat_step_cost: SQRT_2,
            dz1_step_cost: SQRT_3,
        },
    ]
}

#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
enum NodeState {
    OpenSet = 1,
    ClosedSet = 2,
    Undefined = 3,
}

#[derive(Clone, Copy)]
struct GridNode {
    rounds: u32,
    state: NodeState,
    index: [i32; 3],
    g_score: f64,
    f_score: f64,
    came_from: u32,
}

impl Default for GridNode {
    fn default() -> Self {
        Self {
            rounds: 0,
            state: NodeState::Undefined,
            index: [0, 0, 0],
            g_score: INFINITY_SCORE,
            f_score: INFINITY_SCORE,
            came_from: u32::MAX,
        }
    }
}

#[derive(Clone, Copy)]
struct OpenEntry {
    node_idx: u32,
    f_score: f64,
}

#[inline(always)]
fn heap_push(heap: &mut Vec<OpenEntry>, entry: OpenEntry) {
    let mut hole = heap.len();
    heap.push(entry);
    while hole > 0 {
        let parent = (hole - 1) >> 1;
        if heap[parent].f_score > entry.f_score {
            heap[hole] = heap[parent];
            hole = parent;
        } else {
            break;
        }
    }
    heap[hole] = entry;
}

#[inline(always)]
fn heap_pop(heap: &mut Vec<OpenEntry>) -> Option<OpenEntry> {
    let len = heap.len();
    if len == 0 {
        return None;
    }
    let top = heap[0];
    let last = heap.pop().unwrap();
    let new_len = len - 1;
    if new_len > 0 {
        let mut hole = 0usize;
        let mut second_child = 2usize;
        while second_child < new_len {
            if heap[second_child].f_score > heap[second_child - 1].f_score {
                second_child -= 1;
            }
            heap[hole] = heap[second_child];
            hole = second_child;
            second_child = (hole + 1) << 1;
        }
        if second_child == new_len {
            heap[hole] = heap[second_child - 1];
            hole = second_child - 1;
        }
        while hole > 0 {
            let parent = (hole - 1) >> 1;
            if heap[parent].f_score > last.f_score {
                heap[hole] = heap[parent];
                hole = parent;
            } else {
                break;
            }
        }
        heap[hole] = last;
    }
    Some(top)
}

#[inline(always)]
fn diag_heuristic(idx1: [i32; 3], idx2: [i32; 3]) -> f64 {
    let mut a = (idx1[0] - idx2[0]).abs();
    let mut b = (idx1[1] - idx2[1]).abs();
    let mut c = (idx1[2] - idx2[2]).abs();
    if a > b {
        std::mem::swap(&mut a, &mut b);
    }
    if b > c {
        std::mem::swap(&mut b, &mut c);
    }
    if a > b {
        std::mem::swap(&mut a, &mut b);
    }
    SQRT_3 * (a as f64) + SQRT_2 * ((b - a) as f64) + ((c - b) as f64)
}

#[inline(always)]
fn heuristic(idx1: [i32; 3], idx2: [i32; 3]) -> f64 {
    TIE_BREAKER * diag_heuristic(idx1, idx2)
}

pub struct DynAStar {
    pool_size: [i32; 3],
    center_index: [i32; 3],
    step_size: f64,
    inv_step_size: f64,
    center: [f64; 3],
    grid_nodes: Vec<GridNode>,
    open_set: Vec<OpenEntry>,
    path_coords: Vec<[f64; 3]>,
    rounds: u32,
    expanded_nodes: i32,
}

impl Default for DynAStar {
    fn default() -> Self {
        Self::new()
    }
}

impl DynAStar {
    pub fn new() -> Self {
        Self {
            pool_size: [0, 0, 0],
            center_index: [0, 0, 0],
            step_size: 0.0,
            inv_step_size: 0.0,
            center: [0.0, 0.0, 0.0],
            grid_nodes: Vec::new(),
            open_set: Vec::new(),
            path_coords: Vec::new(),
            rounds: 0,
            expanded_nodes: 0,
        }
    }

    pub fn init_pool(&mut self, pool_size: [i32; 3]) {
        if pool_size[0] <= 0 || pool_size[1] <= 0 || pool_size[2] <= 0 {
            self.grid_nodes.clear();
            self.path_coords.clear();
            self.open_set.clear();
            self.pool_size = [0, 0, 0];
            self.center_index = [0, 0, 0];
            return;
        }
        if !self.grid_nodes.is_empty() && pool_size == self.pool_size {
            return;
        }
        let Some(node_count) = (pool_size[0] as usize).checked_mul(pool_size[1] as usize) else {
            self.grid_nodes.clear();
            self.pool_size = [0, 0, 0];
            return;
        };
        if node_count > (u32::MAX as usize) {
            self.grid_nodes.clear();
            self.pool_size = [0, 0, 0];
            return;
        }
        self.path_coords.clear();
        self.open_set.clear();
        self.pool_size = pool_size;
        self.center_index = [pool_size[0] / 2, pool_size[1] / 2, pool_size[2] / 2];
        self.rounds = 0;
        self.grid_nodes.clear();
        self.grid_nodes.resize(node_count, GridNode::default());
        self.open_set.reserve(1024usize.min(node_count));
    }

    #[inline]
    pub fn path(&self) -> &[[f64; 3]] {
        &self.path_coords
    }

    #[inline(always)]
    fn node_idx(&self, x: i32, y: i32) -> usize {
        (x as usize) * (self.pool_size[1] as usize) + (y as usize)
    }

    #[inline(always)]
    fn index_to_coord(&self, idx: [i32; 3]) -> [f64; 3] {
        [
            ((idx[0] - self.center_index[0]) as f64) * self.step_size + self.center[0],
            ((idx[1] - self.center_index[1]) as f64) * self.step_size + self.center[1],
            ((idx[2] - self.center_index[2]) as f64) * self.step_size + self.center[2],
        ]
    }

    #[inline(always)]
    fn coord_to_index(&self, pt: [f64; 3]) -> Option<[i32; 3]> {
        let mut idx = [0i32; 3];
        for axis in 0..3 {
            let v = ((pt[axis] - self.center[axis]) * self.inv_step_size).round();
            if !v.is_finite() || !(-1.0e8..=1.0e8).contains(&v) {
                return None;
            }
            idx[axis] = (v as i32) + self.center_index[axis];
        }
        if idx[0] >= 0
            && idx[0] < self.pool_size[0]
            && idx[1] >= 0
            && idx[1] < self.pool_size[1]
            && idx[2] >= 0
            && idx[2] < self.pool_size[2]
        {
            Some(idx)
        } else {
            None
        }
    }

    fn convert_and_adjust<F>(
        &self,
        mut start: [f64; 3],
        mut end: [f64; 3],
        occ_fn: &mut F,
        offsets: &[NeighborOffset; 8],
    ) -> Option<([i32; 3], [i32; 3])>
    where
        F: FnMut([f64; 3], f64) -> i32,
    {
        let mut start_idx = self.coord_to_index(start)?;
        let mut end_idx = self.coord_to_index(end)?;

        let mut dir = [end[0] - start[0], end[1] - start[1], end[2] - start[2]];
        let norm = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
        if !norm.is_finite() || norm < 1e-6 {
            return None;
        }
        let path_yaw = dir[1].atan2(dir[0]);
        dir[0] /= norm;
        dir[1] /= norm;
        dir[2] /= norm;

        let orig_start = start;
        let orig_start_idx = start_idx;
        let mut occ = occ_fn(self.index_to_coord(start_idx), path_yaw);
        if occ != 0 {
            let mut found = false;
            loop {
                start[0] -= dir[0] * self.step_size;
                start[1] -= dir[1] * self.step_size;
                start[2] -= dir[2] * self.step_size;
                let Some(next_idx) = self.coord_to_index(start) else {
                    break;
                };
                start_idx = next_idx;
                occ = occ_fn(self.index_to_coord(start_idx), path_yaw);
                if occ == -1 {
                    break;
                }
                if occ == 0 {
                    found = true;
                    break;
                }
            }
            if !found {
                const MAX_ADJUST_RADIUS_CELLS: i32 = 12;
                let mut best_dist_sq = f64::INFINITY;
                let mut radius = 1;
                while radius <= MAX_ADJUST_RADIUS_CELLS && !found {
                    for dx in -radius..=radius {
                        for dy in -radius..=radius {
                            if dx.abs().max(dy.abs()) != radius {
                                continue;
                            }
                            let cand = [
                                orig_start_idx[0] + dx,
                                orig_start_idx[1] + dy,
                                orig_start_idx[2],
                            ];
                            if cand[0] < 1
                                || cand[0] >= self.pool_size[0] - 1
                                || cand[1] < 1
                                || cand[1] >= self.pool_size[1] - 1
                                || cand[2] < 0
                                || cand[2] >= self.pool_size[2]
                            {
                                continue;
                            }
                            let world = self.index_to_coord(cand);
                            if occ_fn(world, path_yaw) != 0 {
                                continue;
                            }
                            let dist_sq = (world[0] - orig_start[0]).powi(2)
                                + (world[1] - orig_start[1]).powi(2);
                            if dist_sq < best_dist_sq {
                                best_dist_sq = dist_sq;
                                start_idx = cand;
                                found = true;
                            }
                        }
                    }
                    radius += 1;
                }
                if !found {
                    return None;
                }
            }
        }

        let mut end_occupancy = |idx: [i32; 3]| -> i32 {
            let pt = self.index_to_coord(idx);
            let state = occ_fn(pt, path_yaw);
            if state != 0 {
                return state;
            }
            for off in offsets {
                if occ_fn(pt, off.yaw) == 0 {
                    return 0;
                }
            }
            1
        };

        occ = end_occupancy(end_idx);
        if occ != 0 {
            loop {
                end[0] += dir[0] * self.step_size;
                end[1] += dir[1] * self.step_size;
                end[2] += dir[2] * self.step_size;
                end_idx = self.coord_to_index(end)?;
                occ = end_occupancy(end_idx);
                if occ == -1 {
                    return None;
                }
                if occ == 0 {
                    break;
                }
            }
        }
        Some((start_idx, end_idx))
    }

    pub fn search_with_grid_budget(
        &mut self,
        step_size: f64,
        start: [f64; 3],
        end: [f64; 3],
        max_expansions: i32,
        timeout_s: f64,
        grid_view: ScanGridView<'_>,
    ) -> i32 {
        self.search_fn_with_budget(
            step_size,
            start,
            end,
            max_expansions,
            timeout_s,
            |pos, yaw| grid_view.cylinder_occupancy(pos, yaw),
            None,
        )
    }

    pub fn search_fn<F>(
        &mut self,
        step_size: f64,
        start: [f64; 3],
        end: [f64; 3],
        occ_fn: F,
        custom_time: Option<&mut dyn FnMut() -> f64>,
    ) -> i32
    where
        F: FnMut([f64; 3], f64) -> i32,
    {
        self.search_fn_with_cost(step_size, start, end, occ_fn, custom_time, None)
    }

    pub fn search_fn_with_cost<F>(
        &mut self,
        step_size: f64,
        start: [f64; 3],
        end: [f64; 3],
        occ_fn: F,
        custom_time: Option<&mut dyn FnMut() -> f64>,
        cost_scale: Option<&dyn Fn([f64; 3]) -> f64>,
    ) -> i32
    where
        F: FnMut([f64; 3], f64) -> i32,
    {
        self.search_fn_with_budget_and_cost(
            step_size,
            start,
            end,
            i32::MAX,
            TIMEOUT_S,
            occ_fn,
            custom_time,
            cost_scale,
        )
    }

    pub fn search_fn_with_budget<F>(
        &mut self,
        step_size: f64,
        start: [f64; 3],
        end: [f64; 3],
        max_expansions: i32,
        timeout_s: f64,
        occ_fn: F,
        custom_time: Option<&mut dyn FnMut() -> f64>,
    ) -> i32
    where
        F: FnMut([f64; 3], f64) -> i32,
    {
        self.search_fn_with_budget_and_cost(
            step_size,
            start,
            end,
            max_expansions,
            timeout_s,
            occ_fn,
            custom_time,
            None,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn search_fn_with_budget_and_cost<F>(
        &mut self,
        step_size: f64,
        start: [f64; 3],
        end: [f64; 3],
        max_expansions: i32,
        timeout_s: f64,
        mut occ_fn: F,
        mut custom_time: Option<&mut dyn FnMut() -> f64>,
        cost_scale: Option<&dyn Fn([f64; 3]) -> f64>,
    ) -> i32
    where
        F: FnMut([f64; 3], f64) -> i32,
    {
        let steady_started = if custom_time.is_none() {
            Some(Instant::now())
        } else {
            None
        };
        let started_s = match custom_time.as_deref_mut() {
            Some(tfn) => tfn(),
            None => 0.0,
        };

        if self.rounds == u32::MAX {
            for n in &mut self.grid_nodes {
                n.rounds = 0;
            }
            self.rounds = 1;
        } else {
            self.rounds += 1;
        }
        let round = self.rounds;
        self.expanded_nodes = 0;
        self.path_coords.clear();
        self.step_size = step_size;
        self.inv_step_size = 1.0 / step_size;
        self.center = [
            0.5 * (start[0] + end[0]),
            0.5 * (start[1] + end[1]),
            0.5 * (start[2] + end[2]),
        ];

        if self.grid_nodes.is_empty() || !step_size.is_finite() || step_size <= 0.0 {
            return LT_SCAN_ASTAR_INIT_ERROR;
        }
        let offsets = neighbor_offsets();
        let Some((start_idx, end_idx)) =
            self.convert_and_adjust(start, end, &mut occ_fn, &offsets)
        else {
            return LT_SCAN_ASTAR_INIT_ERROR;
        };

        let search_start = self.index_to_coord(start_idx);
        let search_end = self.index_to_coord(end_idx);
        let search_dx = search_end[0] - search_start[0];
        let search_dy = search_end[1] - search_start[1];
        let search_len_sq = search_dx * search_dx + search_dy * search_dy;
        let flat_z = start_idx[2] == end_idx[2] || search_len_sq < 1e-8;
        let ratio_scale_x = if flat_z {
            0.0
        } else {
            search_dx * (self.step_size / search_len_sq)
        };
        let ratio_scale_y = if flat_z {
            0.0
        } else {
            search_dy * (self.step_size / search_len_sq)
        };
        let start_z_offset = (start_idx[2] - self.center_index[2]) as f64;
        let delta_z_index = (end_idx[2] - start_idx[2]) as f64;
        let center_z = self.center_index[2];

        let interpolate_z = |nx: i32, ny: i32| -> i32 {
            if flat_z {
                start_idx[2]
            } else {
                let ratio = (((nx - start_idx[0]) as f64) * ratio_scale_x
                    + ((ny - start_idx[1]) as f64) * ratio_scale_y)
                    .clamp(0.0, 1.0);
                ((start_z_offset + ratio * delta_z_index).round() as i32) + center_z
            }
        };

        self.open_set.clear();
        let start_node_pos = self.node_idx(start_idx[0], start_idx[1]);
        let start_f = heuristic(start_idx, end_idx);
        self.grid_nodes[start_node_pos] = GridNode {
            rounds: round,
            state: NodeState::OpenSet,
            index: start_idx,
            g_score: 0.0,
            f_score: start_f,
            came_from: u32::MAX,
        };
        heap_push(
            &mut self.open_set,
            OpenEntry {
                node_idx: start_node_pos as u32,
                f_score: start_f,
            },
        );

        let max_x = self.pool_size[0] - 1;
        let max_y = self.pool_size[1] - 1;
        let max_z = self.pool_size[2] - 1;

        while let Some(entry) = heap_pop(&mut self.open_set) {
            let cur_pos = entry.node_idx as usize;
            let cur = self.grid_nodes[cur_pos];
            if cur.state == NodeState::ClosedSet || entry.f_score != cur.f_score {
                continue;
            }
            self.expanded_nodes += 1;

            if cur.index == end_idx {
                let mut walk = cur_pos as u32;
                while walk != u32::MAX {
                    let n = self.grid_nodes[walk as usize];
                    self.path_coords.push(self.index_to_coord(n.index));
                    walk = n.came_from;
                }
                self.path_coords.reverse();
                return LT_SCAN_ASTAR_SUCCESS;
            }
            self.grid_nodes[cur_pos].state = NodeState::ClosedSet;

            for off in &offsets {
                let nx = cur.index[0] + off.dx;
                let ny = cur.index[1] + off.dy;
                if nx < 1 || nx >= max_x || ny < 1 || ny >= max_y {
                    continue;
                }
                let nz = interpolate_z(nx, ny);
                if nz < 1 || nz >= max_z {
                    continue;
                }

                let nb_pos = self.node_idx(nx, ny);
                let nb = self.grid_nodes[nb_pos];
                let explored = nb.rounds == round;
                if explored && nb.state == NodeState::ClosedSet {
                    continue;
                }

                let nb_index = [nx, ny, nz];
                let nb_coord = self.index_to_coord(nb_index);
                if occ_fn(nb_coord, off.yaw) != 0 {
                    continue;
                }

                let abs_dz = (nz - cur.index[2]).abs();
                let base_step_cost = if abs_dz == 0 {
                    off.flat_step_cost
                } else if abs_dz == 1 {
                    off.dz1_step_cost
                } else {
                    ((off.xy_dist_sq + abs_dz * abs_dz) as f64).sqrt()
                };
                let scale = cost_scale.map(|f| f(nb_coord).max(1.0)).unwrap_or(1.0);
                let step_cost = base_step_cost * scale;
                let tentative_g = cur.g_score + step_cost;
                if !explored {
                    let f = tentative_g + heuristic(nb_index, end_idx);
                    self.grid_nodes[nb_pos] = GridNode {
                        rounds: round,
                        state: NodeState::OpenSet,
                        index: nb_index,
                        g_score: tentative_g,
                        f_score: f,
                        came_from: cur_pos as u32,
                    };
                    heap_push(
                        &mut self.open_set,
                        OpenEntry {
                            node_idx: nb_pos as u32,
                            f_score: f,
                        },
                    );
                } else if tentative_g < nb.g_score {
                    let f = tentative_g + heuristic(nb_index, end_idx);
                    let slot = &mut self.grid_nodes[nb_pos];
                    slot.came_from = cur_pos as u32;
                    slot.g_score = tentative_g;
                    slot.f_score = f;
                    heap_push(
                        &mut self.open_set,
                        OpenEntry {
                            node_idx: nb_pos as u32,
                            f_score: f,
                        },
                    );
                }
            }

            if self.expanded_nodes >= max_expansions {
                return LT_SCAN_ASTAR_SEARCH_ERROR;
            }
            if let Some(tfn) = custom_time.as_deref_mut() {
                let now = tfn();
                if now - started_s > timeout_s {
                    return LT_SCAN_ASTAR_SEARCH_ERROR;
                }
            } else if (self.expanded_nodes & 63) == 0 {
                if let Some(t0) = steady_started {
                    if t0.elapsed().as_secs_f64() > timeout_s {
                        return LT_SCAN_ASTAR_SEARCH_ERROR;
                    }
                }
            }
        }
        LT_SCAN_ASTAR_SEARCH_ERROR
    }
}

/// Search pool sizing keeping a 10 m XY physical span on finer grids.
pub fn search_pool_size(resolution: f64) -> [i32; 3] {
    const POOL_SPAN_M: f64 = 10.0;
    const MIN_CELLS: i32 = 100;
    const MAX_CELLS: i32 = 256;
    let xy = if resolution > 1e-6 {
        ((POOL_SPAN_M / resolution).ceil() as i32).clamp(MIN_CELLS, MAX_CELLS)
    } else {
        MIN_CELLS
    };
    [xy, xy, MIN_CELLS]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wall_occ(pos: [f64; 3], _yaw: f64) -> i32 {
        let (x, y) = (pos[0], pos[1]);
        if (0.9..=1.1).contains(&x) && (-0.6..=0.6).contains(&y) {
            1
        } else if !(-5.0..=5.0).contains(&x) || !(-5.0..=5.0).contains(&y) {
            -1
        } else {
            0
        }
    }

    #[test]
    fn detours_around_wall_and_interpolates_3d_z() {
        let mut astar = DynAStar::new();
        astar.init_pool([100, 100, 100]);
        let rc = astar.search_fn(0.1, [0.0, 0.0, 0.2], [2.0, 0.0, 0.8], wall_occ, None);
        assert_eq!(rc, LT_SCAN_ASTAR_SUCCESS);
        let path = astar.path();
        assert!(path.len() >= 20);
        assert!((path[0][0] - 0.0).abs() < 1e-6);
        assert!((path[0][2] - 0.2).abs() < 0.11);
        let last = *path.last().unwrap();
        assert!((last[0] - 2.0).abs() < 1e-6);
        assert!((last[2] - 0.8).abs() < 0.11);
        for p in path {
            assert!(!((0.9..=1.1).contains(&p[0]) && (-0.6..=0.6).contains(&p[1])));
        }
    }

    fn halo_occ(pos: [f64; 3], _yaw: f64) -> i32 {
        let (x, y) = (pos[0], pos[1]);
        if y <= 0.15 {
            1
        } else if !(-5.0..=5.0).contains(&x) || !(-5.0..=5.0).contains(&y) {
            -1
        } else {
            0
        }
    }

    #[test]
    fn xy_ring_start_adjust_pool_reuse_and_custom_timeout() {
        let mut astar = DynAStar::new();
        astar.init_pool([100, 100, 100]);

        let rc1 = astar.search_fn(0.1, [0.0, 0.0, 0.5], [1.5, 0.4, 0.5], halo_occ, None);
        assert_eq!(rc1, LT_SCAN_ASTAR_SUCCESS);
        assert!(astar.path()[0][1] > 0.15);

        astar.init_pool([100, 100, 100]);
        let mut ticks = 0u32;
        let mut clock = || {
            let cur = ticks;
            ticks += 1;
            if cur == 0 {
                10.0
            } else {
                10.5
            }
        };
        let rc2 = astar.search_fn(
            0.1,
            [0.0, 0.5, 0.5],
            [2.0, 0.5, 0.5],
            halo_occ,
            Some(&mut clock),
        );
        assert_eq!(rc2, LT_SCAN_ASTAR_SEARCH_ERROR);
    }

    #[test]
    fn search_with_cost_scale_detours_flat_semantic_zone_without_changing_baseline() {
        let flat_occ = |pos: [f64; 3], _yaw: f64| -> i32 {
            if !(-5.0..=5.0).contains(&pos[0]) || !(-5.0..=5.0).contains(&pos[1]) {
                -1
            } else {
                0
            }
        };

        let mut base_astar = DynAStar::new();
        base_astar.init_pool([100, 100, 20]);
        let rc_base = base_astar.search_fn(0.1, [0.0, 0.0, 0.2], [3.0, 0.0, 0.2], flat_occ, None);
        assert_eq!(rc_base, LT_SCAN_ASTAR_SUCCESS);
        let base_max_abs_y = base_astar
            .path()
            .iter()
            .map(|p| p[1].abs())
            .fold(0.0_f64, f64::max);
        assert!(base_max_abs_y < 0.05, "baseline should stay straight: {base_max_abs_y}");

        let puddle_cost = |pos: [f64; 3]| -> f64 {
            if (0.8..=2.2).contains(&pos[0]) && (-0.5..=0.5).contains(&pos[1]) {
                25.0
            } else {
                1.0
            }
        };

        let mut sem_astar = DynAStar::new();
        sem_astar.init_pool([100, 100, 20]);
        let rc_sem = sem_astar.search_fn_with_cost(
            0.1,
            [0.0, 0.0, 0.2],
            [3.0, 0.0, 0.2],
            flat_occ,
            None,
            Some(&puddle_cost),
        );
        assert_eq!(rc_sem, LT_SCAN_ASTAR_SUCCESS);
        let sem_max_abs_y = sem_astar
            .path()
            .iter()
            .map(|p| p[1].abs())
            .fold(0.0_f64, f64::max);
        assert!(
            sem_max_abs_y > 0.45,
            "semantic scale must detour around flat zone, max_abs_y={sem_max_abs_y}"
        );
        for p in sem_astar.path() {
            assert!(
                !((1.0..=2.0).contains(&p[0]) && (-0.35..=0.35).contains(&p[1])),
                "path crossed puddle center: {p:?}"
            );
        }
    }
}
