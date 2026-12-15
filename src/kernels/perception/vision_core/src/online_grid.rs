//! Online 2D RGB-D occupancy grid integration, Bresenham ray clearing, A* planning, and frontier extraction.

#[cfg(feature = "extension-module")]
use std::cell::Cell;
use std::cmp::Ordering;
use std::collections::{BinaryHeap, VecDeque};

#[cfg(feature = "extension-module")]
use pyo3::buffer::{ElementType, PyBuffer, PyUntypedBuffer, ReadOnlyCell};
#[cfg(feature = "extension-module")]
use pyo3::exceptions::PyValueError;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;

#[cfg(feature = "extension-module")]
use crate::py_array::{make_u8_array_shape, read_f32_vec, read_f64_vec, read_i32_vec, read_u8_vec};
use crate::topdown_render::BgrCanvas;

pub const CELL_UNKNOWN: u8 = 0;
pub const CELL_FREE: u8 = 1;
pub const CELL_OCCUPIED: u8 = 2;

/// Read-only cell trait allowing pure-Rust cores to scan `&[T]` or zero-copy `&[ReadOnlyCell<T>]`.
pub trait CellSliceRead<T: Copy> {
    fn get_val(&self, idx: usize) -> T;
    fn len_cells(&self) -> usize;
}

impl<T: Copy> CellSliceRead<T> for [T] {
    #[inline]
    fn get_val(&self, idx: usize) -> T {
        self[idx]
    }
    #[inline]
    fn len_cells(&self) -> usize {
        self.len()
    }
}

impl<T: Copy> CellSliceRead<T> for Vec<T> {
    #[inline]
    fn get_val(&self, idx: usize) -> T {
        self[idx]
    }
    #[inline]
    fn len_cells(&self) -> usize {
        self.len()
    }
}

#[cfg(feature = "extension-module")]
struct ReadOnlyCellSlice<'a, T: pyo3::buffer::Element>(&'a [ReadOnlyCell<T>]);

#[cfg(feature = "extension-module")]
impl<T: Copy + pyo3::buffer::Element> CellSliceRead<T> for ReadOnlyCellSlice<'_, T> {
    #[inline]
    fn get_val(&self, idx: usize) -> T {
        self.0[idx].get()
    }
    #[inline]
    fn len_cells(&self) -> usize {
        self.0.len()
    }
}

/// Shared safe trait allowing pure-Rust cores to mutate `&mut [T]` in unit tests
/// and `&[Cell<T>]` directly inside PyBuffer zero-copy entry points.
pub trait CellSliceMut<T: Copy> {
    fn get_val(&self, idx: usize) -> T;
    fn set_val(&mut self, idx: usize, val: T);
    fn len_cells(&self) -> usize;
}

impl<T: Copy> CellSliceMut<T> for [T] {
    #[inline]
    fn get_val(&self, idx: usize) -> T {
        self[idx]
    }
    #[inline]
    fn set_val(&mut self, idx: usize, val: T) {
        self[idx] = val;
    }
    #[inline]
    fn len_cells(&self) -> usize {
        self.len()
    }
}

#[cfg(feature = "extension-module")]
struct CellSliceRef<'a, T>(&'a [Cell<T>]);

#[cfg(feature = "extension-module")]
impl<T: Copy> CellSliceMut<T> for CellSliceRef<'_, T> {
    #[inline]
    fn get_val(&self, idx: usize) -> T {
        self.0[idx].get()
    }
    #[inline]
    fn set_val(&mut self, idx: usize, val: T) {
        self.0[idx].set(val);
    }
    #[inline]
    fn len_cells(&self) -> usize {
        self.0.len()
    }
}

#[inline]
pub fn world_to_cell(x: f64, y: f64, origin: f64, res: f64, dim: usize) -> (usize, usize) {
    let max_i = (dim as isize) - 1;
    let ix = (((x - origin) / res).floor() as isize).clamp(0, max_i) as usize;
    let iy = (((y - origin) / res).floor() as isize).clamp(0, max_i) as usize;
    (ix, iy)
}

#[inline]
pub fn cell_to_world(ix: usize, iy: usize, origin: f64, res: f64) -> (f64, f64) {
    (
        origin + ((ix as f64) + 0.5) * res,
        origin + ((iy as f64) + 0.5) * res,
    )
}

#[inline]
fn transform_point(mat: &[f64; 16], xc: f64, yc: f64, zc: f64) -> [f64; 3] {
    [
        mat[0] * xc + mat[1] * yc + mat[2] * zc + mat[3],
        mat[4] * xc + mat[5] * yc + mat[6] * zc + mat[7],
        mat[8] * xc + mat[9] * yc + mat[10] * zc + mat[11],
    ]
}

/// Bresenham integer grid ray traversal clearing `_UNKNOWN` cells to `_FREE`.
#[inline]
fn bresenham_clear<G: CellSliceMut<u8> + ?Sized>(
    grid: &mut G,
    dim: usize,
    x0: isize,
    y0: isize,
    x1: isize,
    y1: isize,
) {
    let mut x = x0;
    let mut y = y0;
    let dx = (x1 - x0).abs();
    let dy = -(y1 - y0).abs();
    let sx = if x0 < x1 { 1 } else { -1 };
    let sy = if y0 < y1 { 1 } else { -1 };
    let mut err = dx + dy;
    let dim_i = dim as isize;

    loop {
        if x >= 0 && x < dim_i && y >= 0 && y < dim_i {
            let idx = (y as usize) * dim + (x as usize);
            if grid.get_val(idx) == CELL_UNKNOWN {
                grid.set_val(idx, CELL_FREE);
            }
        }
        if x == x1 && y == y1 {
            break;
        }
        let e2 = 2 * err;
        if e2 >= dy {
            err += dy;
            x += sx;
        }
        if e2 <= dx {
            err += dx;
            y += sy;
        }
    }
}

/// Integrate a depth frame into `grid` using stride-8 back-projection and Bresenham ray clearing.
#[allow(clippy::too_many_arguments)]
pub fn online_grid_integrate_core<G: CellSliceMut<u8> + ?Sized, D: Fn(usize) -> f64>(
    grid: &mut G,
    dim: usize,
    origin: f64,
    res: f64,
    depth_at: D,
    h: usize,
    w: usize,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    mat: &[f64; 16],
    robot_xy: [f64; 2],
    max_range: f64,
    blocked_cells: &[(i32, i32)],
) {
    if dim == 0 || h == 0 || w == 0 || fx <= 0.0 || fy <= 0.0 || grid.len_cells() < dim * dim {
        return;
    }

    let stride = 8usize;
    let sx = robot_xy[0];
    let sy = robot_xy[1];
    let inv_fx = 1.0 / fx;
    let inv_fy = 1.0 / fy;
    let inv_res = 1.0 / res;
    let max_i = (dim as isize) - 1;
    let mut obs_cells: Vec<(usize, usize)> = Vec::with_capacity(512);
    let mut any_valid = false;

    for r in (0..h).step_by(stride) {
        let row_off = r * w;
        let y_unit = ((r as f64) - cy) * inv_fy;
        for c in (0..w).step_by(stride) {
            let d = depth_at(row_off + c);
            if !d.is_finite() || d <= 0.15 {
                continue;
            }
            any_valid = true;
            let is_hit = d <= max_range;
            let d_ray = if is_hit { d } else { max_range - 0.15 };
            let xc = ((c as f64) - cx) * inv_fx * d_ray;
            let yc = y_unit * d_ray;
            let wp = transform_point(mat, xc, yc, d_ray);

            if wp[2] <= 0.85 {
                let x0 = (((sx + 0.05 * (wp[0] - sx)) - origin) * inv_res).floor() as isize;
                let y0 = (((sy + 0.05 * (wp[1] - sy)) - origin) * inv_res).floor() as isize;
                let x1 = (((sx + 0.92 * (wp[0] - sx)) - origin) * inv_res).floor() as isize;
                let y1 = (((sy + 0.92 * (wp[1] - sy)) - origin) * inv_res).floor() as isize;
                bresenham_clear(
                    grid,
                    dim,
                    x0.clamp(0, max_i),
                    y0.clamp(0, max_i),
                    x1.clamp(0, max_i),
                    y1.clamp(0, max_i),
                );
            }

            if is_hit && wp[2] >= 0.22 && wp[2] <= 1.75 {
                let ox = (((wp[0] - origin) * inv_res).floor() as isize).clamp(0, max_i) as usize;
                let oy = (((wp[1] - origin) * inv_res).floor() as isize).clamp(0, max_i) as usize;
                obs_cells.push((ox, oy));
            }
        }
    }

    if !any_valid {
        return;
    }
    for (ox, oy) in obs_cells {
        grid.set_val(oy * dim + ox, CELL_OCCUPIED);
    }

    let (rix, riy) = world_to_cell(sx, sy, origin, res, dim);
    let disk_rad = ((0.22 / res).round_ties_even() as isize).max(1);
    for dy in -disk_rad..=disk_rad {
        for dx in -disk_rad..=disk_rad {
            if dx * dx + dy * dy <= disk_rad * disk_rad {
                let cx_i = (rix as isize) + dx;
                let cy_i = (riy as isize) + dy;
                if cx_i >= 0 && cx_i < (dim as isize) && cy_i >= 0 && cy_i < (dim as isize) {
                    grid.set_val((cy_i as usize) * dim + (cx_i as usize), CELL_FREE);
                }
            }
        }
    }

    for &(bx, by) in blocked_cells {
        if bx >= 0 && (bx as usize) < dim && by >= 0 && (by as usize) < dim {
            grid.set_val((by as usize) * dim + (bx as usize), CELL_OCCUPIED);
        }
    }
}

/// Project directional L/C/R semantic values with cos^2 FOV confidence into `value_sum`/`weight_sum`.
#[allow(clippy::too_many_arguments)]
pub fn online_grid_update_semantic_core<
    V: CellSliceMut<f32> + ?Sized,
    W: CellSliceMut<f32> + ?Sized,
    D: Fn(usize) -> f64,
>(
    value_sum: &mut V,
    weight_sum: &mut W,
    dim: usize,
    origin: f64,
    res: f64,
    values_lcr: [f64; 3],
    depth_at: D,
    h: usize,
    w: usize,
    intr_w: usize,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    mat: &[f64; 16],
    robot_xy: [f64; 2],
    max_range: f64,
) {
    if dim == 0
        || h == 0
        || w == 0
        || fx <= 0.0
        || fy <= 0.0
        || value_sum.len_cells() < dim * dim
        || weight_sum.len_cells() < dim * dim
    {
        return;
    }

    let stride = 16usize;
    let w_img = (intr_w.max(1)) as f64;
    let vl = values_lcr[0].clamp(0.0, 1.0);
    let vc = values_lcr[1].clamp(0.0, 1.0);
    let vr = values_lcr[2].clamp(0.0, 1.0);
    let inv_fx = 1.0 / fx;
    let inv_fy = 1.0 / fy;
    let inv_res = 1.0 / res;
    let max_i = (dim as isize) - 1;
    let sx = robot_xy[0];
    let sy = robot_xy[1];

    for r in (0..h).step_by(stride) {
        let row_off = r * w;
        let y_unit = ((r as f64) - cy) * inv_fy;
        for c in (0..w).step_by(stride) {
            let d = depth_at(row_off + c);
            if !d.is_finite() || d <= 0.15 {
                continue;
            }
            let d_raw = d.min(max_range);
            let u = c as f64;
            let sec_val = if u < 0.35 * w_img {
                vl
            } else if u <= 0.65 * w_img {
                vc
            } else {
                vr
            };
            let tan_theta = (u - cx) * inv_fx;
            let cos2 = 1.0 / (1.0 + tan_theta * tan_theta);
            let range_fade = (1.0 - (d_raw - 0.5) / (2.0 * max_range)).clamp(0.25, 1.0);
            let weight = cos2 * range_fade * range_fade;

            let xc = tan_theta * d_raw;
            let yc = y_unit * d_raw;
            let wp = transform_point(mat, xc, yc, d_raw);

            let w_f32 = weight as f32;
            let vw_f32 = (sec_val * weight) as f32;
            for t in [0.45_f64, 0.85_f64] {
                let px = sx + (wp[0] - sx) * t;
                let py = sy + (wp[1] - sy) * t;
                let ix = (((px - origin) * inv_res).floor() as isize).clamp(0, max_i) as usize;
                let iy = (((py - origin) * inv_res).floor() as isize).clamp(0, max_i) as usize;
                let idx = iy * dim + ix;
                value_sum.set_val(idx, value_sum.get_val(idx) + vw_f32);
                weight_sum.set_val(idx, weight_sum.get_val(idx) + w_f32);
            }
        }
    }
}

#[inline]
fn snap_free<G: CellSliceRead<u8> + ?Sized>(
    grid: &G,
    dim: usize,
    start: (usize, usize),
    max_rad: isize,
) -> Option<(usize, usize)> {
    let (sx, sy) = start;
    if grid.get_val(sy * dim + sx) == CELL_FREE {
        return Some((sx, sy));
    }
    let dim_i = dim as isize;
    for rad in 1..=max_rad {
        for dy in -rad..=rad {
            let ny = (sy as isize) + dy;
            if ny < 0 || ny >= dim_i {
                continue;
            }
            for dx in -rad..=rad {
                let nx = (sx as isize) + dx;
                if nx >= 0 && nx < dim_i && grid.get_val((ny as usize) * dim + (nx as usize)) == CELL_FREE {
                    return Some((nx as usize, ny as usize));
                }
            }
        }
    }
    None
}

#[inline]
fn query_value_core<V: CellSliceRead<f32> + ?Sized, W: CellSliceRead<f32> + ?Sized>(
    value_sum: &V,
    weight_sum: &W,
    dim: usize,
    origin: f64,
    res: f64,
    x: f64,
    y: f64,
    radius_m: f64,
) -> f64 {
    let (ix, iy) = world_to_cell(x, y, origin, res, dim);
    let rad = ((radius_m / res).round_ties_even() as isize).max(1) as usize;
    let x0 = ix.saturating_sub(rad);
    let x1 = (ix + rad + 1).min(dim);
    let y0 = iy.saturating_sub(rad);
    let y1 = (iy + rad + 1).min(dim);
    let mut w_tot = 0.0_f64;
    let mut v_tot = 0.0_f64;
    for yy in y0..y1 {
        let off = yy * dim;
        for xx in x0..x1 {
            w_tot += weight_sum.get_val(off + xx) as f64;
            v_tot += value_sum.get_val(off + xx) as f64;
        }
    }
    if w_tot <= 1e-6 {
        0.5
    } else {
        (v_tot / w_tot).clamp(0.0, 1.0)
    }
}

pub type RawFrontierTuple = (f64, f64, f64, f64, usize, f64);

/// Reachable BFS + 8-connected frontier extraction matching `OnlineDepthMap.extract_frontiers`.
pub fn online_grid_extract_frontiers_core<
    G: CellSliceRead<u8> + ?Sized,
    V: CellSliceRead<f32> + ?Sized,
    W: CellSliceRead<f32> + ?Sized,
>(
    grid: &G,
    value_sum: &V,
    weight_sum: &W,
    dim: usize,
    origin: f64,
    res: f64,
    robot_xy: [f64; 2],
) -> Option<Vec<RawFrontierTuple>> {
    let total = dim * dim;
    if dim == 0
        || grid.len_cells() < total
        || value_sum.len_cells() < total
        || weight_sum.len_cells() < total
    {
        return Some(Vec::new());
    }

    let start = snap_free(
        grid,
        dim,
        world_to_cell(robot_xy[0], robot_xy[1], origin, res, dim),
        4,
    )?;

    let mut dists = vec![-1_i32; total];
    let mut queue: VecDeque<(usize, usize)> = VecDeque::with_capacity(512);
    dists[start.1 * dim + start.0] = 0;
    queue.push_back(start);

    while let Some((cx, cy)) = queue.pop_front() {
        let next_d = dists[cy * dim + cx] + 1;
        if cx + 1 < dim {
            let idx = cy * dim + (cx + 1);
            if grid.get_val(idx) == CELL_FREE && dists[idx] < 0 {
                dists[idx] = next_d;
                queue.push_back((cx + 1, cy));
            }
        }
        if cx > 0 {
            let idx = cy * dim + (cx - 1);
            if grid.get_val(idx) == CELL_FREE && dists[idx] < 0 {
                dists[idx] = next_d;
                queue.push_back((cx - 1, cy));
            }
        }
        if cy + 1 < dim {
            let idx = (cy + 1) * dim + cx;
            if grid.get_val(idx) == CELL_FREE && dists[idx] < 0 {
                dists[idx] = next_d;
                queue.push_back((cx, cy + 1));
            }
        }
        if cy > 0 {
            let idx = (cy - 1) * dim + cx;
            if grid.get_val(idx) == CELL_FREE && dists[idx] < 0 {
                dists[idx] = next_d;
                queue.push_back((cx, cy - 1));
            }
        }
    }

    let mut frontier_mask = vec![0_u8; total];
    let mut frontier_count = 0usize;

    for y in 0..dim {
        let row = y * dim;
        for x in 0..dim {
            let idx = row + x;
            if dists[idx] < 0 {
                continue;
            }
            let has_unk = (y > 0 && grid.get_val(idx - dim) == CELL_UNKNOWN)
                || (y + 1 < dim && grid.get_val(idx + dim) == CELL_UNKNOWN)
                || (x > 0 && grid.get_val(idx - 1) == CELL_UNKNOWN)
                || (x + 1 < dim && grid.get_val(idx + 1) == CELL_UNKNOWN);
            if has_unk {
                frontier_mask[idx] = 1;
                frontier_count += 1;
            }
        }
    }

    let min_cluster = if frontier_count >= 6 { 3usize } else { 1usize };
    let mut out: Vec<RawFrontierTuple> = Vec::new();
    let mut comp: Vec<(usize, usize)> = Vec::with_capacity(64);
    let mut clear_cells: Vec<(usize, usize)> = Vec::with_capacity(64);

    for y in 0..dim {
        for x in 0..dim {
            let start_idx = y * dim + x;
            if frontier_mask[start_idx] == 0 {
                continue;
            }
            frontier_mask[start_idx] = 0;
            comp.clear();
            queue.clear();
            queue.push_back((x, y));

            while let Some((cx, cy)) = queue.pop_front() {
                comp.push((cx, cy));
                let y_lo = cy.saturating_sub(1);
                let y_hi = (cy + 1).min(dim - 1);
                let x_lo = cx.saturating_sub(1);
                let x_hi = (cx + 1).min(dim - 1);
                for ny in y_lo..=y_hi {
                    for nx in x_lo..=x_hi {
                        let n_idx = ny * dim + nx;
                        if frontier_mask[n_idx] != 0 {
                            frontier_mask[n_idx] = 0;
                            queue.push_back((nx, ny));
                        }
                    }
                }
            }

            let vis_cells = comp.len();
            if vis_cells < min_cluster {
                continue;
            }

            clear_cells.clear();
            for &(cx, cy) in &comp {
                if !is_adj_occupied(grid, dim, cx, cy) {
                    clear_cells.push((cx, cy));
                }
            }
            let active = if clear_cells.is_empty() {
                &mut comp
            } else {
                &mut clear_cells
            };
            // Match NumPy row-major `np.where` / `np.argmin` tie-breaking order.
            active.sort_unstable_by_key(|&(cx, cy)| (cy, cx));

            let inv_n = 1.0 / (active.len() as f64);
            let mean_x = active.iter().map(|&(cx, _)| cx as f64).sum::<f64>() * inv_n;
            let mean_y = active.iter().map(|&(_, cy)| cy as f64).sum::<f64>() * inv_n;

            let mut best_cell = active[0];
            let mut best_d2 = f64::INFINITY;
            for &(cx, cy) in active.iter() {
                let dx = (cx as f64) - mean_x;
                let dy = (cy as f64) - mean_y;
                let d2 = dx * dx + dy * dy;
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_cell = (cx, cy);
                }
            }

            let (fx, fy) = best_cell;
            let (wx, wy) = cell_to_world(fx, fy, origin, res);
            let route_cost_m = (dists[fy * dim + fx] as f64) * res;

            let mut sum_ox = 0.0_f64;
            let mut sum_oy = 0.0_f64;
            let mut unk_cnt = 0usize;
            for (ox, oy) in [(1_isize, 0_isize), (-1, 0), (0, 1), (0, -1)] {
                let ux = (fx as isize) + ox;
                let uy = (fy as isize) + oy;
                if ux >= 0
                    && ux < (dim as isize)
                    && uy >= 0
                    && uy < (dim as isize)
                    && grid.get_val((uy as usize) * dim + (ux as usize)) == CELL_UNKNOWN
                {
                    sum_ox += ox as f64;
                    sum_oy += oy as f64;
                    unk_cnt += 1;
                }
            }
            let yaw = if unk_cnt > 0 {
                sum_oy.atan2(sum_ox)
            } else {
                (wy - robot_xy[1]).atan2(wx - robot_xy[0])
            };
            let sem_val = query_value_core(value_sum, weight_sum, dim, origin, res, wx, wy, 1.2);
            out.push((wx, wy, yaw, route_cost_m, vis_cells, sem_val));
        }
    }

    Some(out)
}

#[derive(Clone, Copy)]
struct AstarNode {
    f: f64,
    g: f64,
    idx: usize,
}

impl PartialEq for AstarNode {
    fn eq(&self, other: &Self) -> bool {
        self.f == other.f && self.g == other.g && self.idx == other.idx
    }
}

impl Eq for AstarNode {}

impl Ord for AstarNode {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .f
            .total_cmp(&self.f)
            .then_with(|| other.g.total_cmp(&self.g))
            .then_with(|| other.idx.cmp(&self.idx))
    }
}

impl PartialOrd for AstarNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[inline]
fn is_adj_occupied<G: CellSliceRead<u8> + ?Sized>(grid: &G, dim: usize, x: usize, y: usize) -> bool {
    let idx = y * dim + x;
    (x + 1 < dim && grid.get_val(idx + 1) == CELL_OCCUPIED)
        || (x > 0 && grid.get_val(idx - 1) == CELL_OCCUPIED)
        || (y + 1 < dim && grid.get_val(idx + dim) == CELL_OCCUPIED)
        || (y > 0 && grid.get_val(idx - dim) == CELL_OCCUPIED)
}

/// 8-connected A* matching `OnlineDepthMap.plan_path`.
pub fn online_grid_plan_path_core<G: CellSliceRead<u8> + ?Sized>(
    grid: &G,
    dim: usize,
    origin: f64,
    res: f64,
    start_xy: [f64; 2],
    goal_xy: [f64; 2],
    allow_unknown: bool,
) -> Option<Vec<(f64, f64)>> {
    let total = dim * dim;
    if dim == 0 || grid.len_cells() < total {
        return None;
    }

    let raw_start = world_to_cell(start_xy[0], start_xy[1], origin, res, dim);
    let s_cell = snap_free(grid, dim, raw_start, 4).unwrap_or(raw_start);
    let g_cell = world_to_cell(goal_xy[0], goal_xy[1], origin, res, dim);
    if grid.get_val(g_cell.1 * dim + g_cell.0) == CELL_OCCUPIED {
        return None;
    }

    let start_idx = s_cell.1 * dim + s_cell.0;
    let goal_idx = g_cell.1 * dim + g_cell.0;
    let gx = g_cell.0 as f64;
    let gy = g_cell.1 as f64;

    let mut best_g = vec![f64::INFINITY; total];
    let mut came_from = vec![-1_i32; total];
    let mut heap: BinaryHeap<AstarNode> = BinaryHeap::with_capacity(256);

    best_g[start_idx] = 0.0;
    heap.push(AstarNode {
        f: 0.0,
        g: 0.0,
        idx: start_idx,
    });

    const NEIGHBORS: [(isize, isize, f64); 8] = [
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, 1.414),
        (1, -1, 1.414),
        (-1, 1, 1.414),
        (-1, -1, 1.414),
    ];

    let dim_i = dim as isize;
    while let Some(node) = heap.pop() {
        let cur = node.idx;
        if cur == goal_idx {
            let mut raw_cells: Vec<(usize, usize)> = Vec::new();
            let mut walk = cur as i32;
            while walk >= 0 {
                let u = walk as usize;
                raw_cells.push((u % dim, u / dim));
                walk = came_from[u];
            }
            raw_cells.reverse();
            let mut world_pts: Vec<(f64, f64)> = raw_cells
                .into_iter()
                .step_by(2)
                .map(|(ix, iy)| cell_to_world(ix, iy, origin, res))
                .collect();
            let g_pt = (goal_xy[0], goal_xy[1]);
            if world_pts.last().copied() != Some(g_pt) {
                world_pts.push(g_pt);
            }
            return Some(world_pts);
        }
        if node.g > best_g[cur] {
            continue;
        }
        let cx = (cur % dim) as isize;
        let cy = (cur / dim) as isize;

        for (dx, dy, step_len) in NEIGHBORS {
            let nx_i = cx + dx;
            let ny_i = cy + dy;
            if nx_i < 0 || nx_i >= dim_i || ny_i < 0 || ny_i >= dim_i {
                continue;
            }
            let nx = nx_i as usize;
            let ny = ny_i as usize;
            let n_idx = ny * dim + nx;
            let val = grid.get_val(n_idx);
            if val == CELL_OCCUPIED || (val == CELL_UNKNOWN && !allow_unknown) {
                continue;
            }
            if dx != 0
                && dy != 0
                && (grid.get_val((cy as usize) * dim + nx) == CELL_OCCUPIED
                    || grid.get_val(ny * dim + (cx as usize)) == CELL_OCCUPIED)
            {
                continue;
            }
            let mut step_cost = step_len * if val == CELL_UNKNOWN { 2.5 } else { 1.0 };
            if is_adj_occupied(grid, dim, nx, ny) {
                step_cost += 2.0;
            }
            let cand_g = node.g + step_cost;
            if cand_g < best_g[n_idx] {
                best_g[n_idx] = cand_g;
                came_from[n_idx] = cur as i32;
                let h = (gx - (nx as f64)).hypot(gy - (ny as f64));
                heap.push(AstarNode {
                    f: cand_g + h,
                    g: cand_g,
                    idx: n_idx,
                });
            }
        }
    }

    None
}

/// Render top-down BGR preview centered on explored space matching `OnlineDepthMap.render_map_bgr`.
#[allow(clippy::too_many_arguments)]
pub fn online_grid_render_map_bgr_core<
    G: CellSliceRead<u8> + ?Sized,
    V: CellSliceRead<f32> + ?Sized,
    W: CellSliceRead<f32> + ?Sized,
>(
    grid: &G,
    value_sum: &V,
    weight_sum: &W,
    dim: usize,
    origin: f64,
    res: f64,
    robot_xy: [f64; 2],
    robot_yaw: f64,
    path_xy: &[f64],
    goal_xy: Option<[f64; 2]>,
    size: usize,
) -> (usize, Vec<u8>) {
    let sz = size.max(1);
    let total = dim * dim;
    if dim == 0
        || grid.len_cells() < total
        || value_sum.len_cells() < total
        || weight_sum.len_cells() < total
    {
        return (sz, vec![38_u8; sz * sz * 3]);
    }

    let mut min_x = dim;
    let mut max_x = 0usize;
    let mut min_y = dim;
    let mut max_y = 0usize;
    let mut found = false;
    for y in 0..dim {
        let row = y * dim;
        for x in 0..dim {
            if grid.get_val(row + x) != CELL_UNKNOWN {
                found = true;
                min_x = min_x.min(x);
                max_x = max_x.max(x);
                min_y = min_y.min(y);
                max_y = max_y.max(y);
            }
        }
    }

    if !found {
        let (rix, riy) = world_to_cell(robot_xy[0], robot_xy[1], origin, res, dim);
        min_x = rix.saturating_sub(15);
        max_x = (rix + 15).min(dim - 1);
        min_y = riy.saturating_sub(15);
        max_y = (riy + 15).min(dim - 1);
    } else {
        min_x = min_x.saturating_sub(8);
        max_x = (max_x + 8).min(dim - 1);
        min_y = min_y.saturating_sub(8);
        max_y = (max_y + 8).min(dim - 1);
    }

    let side = 24usize.max(max_x - min_x + 1).max(max_y - min_y + 1);
    let crop_w = (min_x + side).min(dim) - min_x;
    let crop_h = (min_y + side).min(dim) - min_y;

    let mut buf = vec![0_u8; sz * sz * 3];
    let col_src: Vec<usize> = (0..sz).map(|px| min_x + (px * crop_w) / sz).collect();
    for py in 0..sz {
        let flip_row = crop_h - 1 - ((py * crop_h) / sz).min(crop_h - 1);
        let sy = min_y + flip_row;
        let row_base = sy * dim;
        let out_row = &mut buf[py * sz * 3..(py + 1) * sz * 3];
        for (px, &sx) in col_src.iter().enumerate() {
            let idx = row_base + sx;
            let color: [u8; 3] = match grid.get_val(idx) {
                CELL_FREE => {
                    let w = weight_sum.get_val(idx);
                    if w > 1e-4 {
                        let sem = (value_sum.get_val(idx) / w).clamp(0.0, 1.0);
                        [
                            (210.0 - 170.0 * sem).clamp(35.0, 220.0) as u8,
                            (145.0 + 60.0 * sem).clamp(120.0, 215.0) as u8,
                            (105.0 + 150.0 * sem).clamp(80.0, 255.0) as u8,
                        ]
                    } else {
                        [176, 182, 188]
                    }
                }
                CELL_OCCUPIED => [32, 34, 150],
                _ => [38, 42, 48],
            };
            let off = px * 3;
            out_row[off] = color[0];
            out_row[off + 1] = color[1];
            out_row[off + 2] = color[2];
        }
    }

    let to_px = |wx: f64, wy: f64| -> (isize, isize) {
        let cix = (wx - origin) / res - (min_x as f64);
        let ciy = (wy - origin) / res - (min_y as f64);
        let px = ((cix / (side as f64)) * (sz as f64)).clamp(0.0, (sz - 1) as f64) as isize;
        let py = ((((crop_h as f64) - 1.0 - ciy) / (crop_h.max(1) as f64)) * (sz as f64))
            .clamp(0.0, (sz - 1) as f64) as isize;
        (px, py)
    };

    let mut cv = BgrCanvas {
        buf: &mut buf,
        w: sz,
        h: sz,
    };
    let n_path = path_xy.len() / 2;
    if n_path >= 2 {
        for i in 0..(n_path - 1) {
            let p0 = to_px(path_xy[i * 2], path_xy[i * 2 + 1]);
            let p1 = to_px(path_xy[(i + 1) * 2], path_xy[(i + 1) * 2 + 1]);
            cv.draw_line(p0.0, p0.1, p1.0, p1.1, [255, 220, 40], 2);
        }
    }
    if let Some([gx, gy]) = goal_xy {
        let (gx_p, gy_p) = to_px(gx, gy);
        cv.draw_circle_filled(gx_p, gy_p, 6, [0, 220, 255]);
    }
    let (rx_p, ry_p) = to_px(robot_xy[0], robot_xy[1]);
    let (hx_p, hy_p) = to_px(
        robot_xy[0] + 0.6 * robot_yaw.cos(),
        robot_xy[1] + 0.6 * robot_yaw.sin(),
    );
    cv.draw_circle_filled(rx_p, ry_p, 6, [60, 230, 80]);
    cv.draw_arrow(rx_p, ry_p, hx_p, hy_p, [20, 255, 20], 0.35);

    (sz, buf)
}

#[cfg(feature = "extension-module")]
fn read_mat4(arr: &Bound<'_, PyAny>) -> PyResult<[f64; 16]> {
    let vals = read_f64_vec(arr)?;
    if vals.len() < 16 {
        return Err(PyValueError::new_err("map_from_camera must have 16 elements"));
    }
    let mut out = [0.0_f64; 16];
    out.copy_from_slice(&vals[..16]);
    Ok(out)
}

#[cfg(feature = "extension-module")]
#[inline]
fn run_with_depth_2d<F>(
    py: Python<'_>,
    depth_arr: &Bound<'_, PyAny>,
    mut f: F,
) -> PyResult<()>
where
    F: FnMut(usize, usize, &dyn Fn(usize) -> f64),
{
    let shape: Vec<usize> = depth_arr.getattr("shape")?.extract()?;
    if shape.len() != 2 {
        return Err(PyValueError::new_err("depth_f32 must be 2D"));
    }
    let (h, w) = (shape[0], shape[1]);
    let total = h * w;
    #[allow(deprecated)]
    if let Ok(untyped) = PyUntypedBuffer::get(depth_arr) {
        if untyped.dimensions() == 2 {
            match ElementType::from_format(untyped.format()) {
                ElementType::Float { bytes: 4 } => {
                    if let Ok(buf) = untyped.into_typed::<f32>() {
                        if let Some(s) = buf.as_slice(py) {
                            if s.len() >= total {
                                let getter = |idx: usize| s[idx].get() as f64;
                                f(h, w, &getter);
                                return Ok(());
                            }
                        }
                    }
                }
                ElementType::Float { bytes: 8 } => {
                    if let Ok(buf) = untyped.into_typed::<f64>() {
                        if let Some(s) = buf.as_slice(py) {
                            if s.len() >= total {
                                let getter = |idx: usize| s[idx].get();
                                f(h, w, &getter);
                                return Ok(());
                            }
                        }
                    }
                }
                _ => {}
            }
        }
    }
    let d_vec = read_f32_vec(depth_arr)?;
    if d_vec.len() < total {
        return Err(PyValueError::new_err("depth buffer smaller than h * w"));
    }
    let getter = |idx: usize| d_vec[idx] as f64;
    f(h, w, &getter);
    Ok(())
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (grid, dim, origin, res, depth_f32, fx, fy, cx, cy, map_from_camera, robot_x, robot_y, max_range=4.5, blocked_xy=None))]
#[allow(clippy::too_many_arguments)]
pub fn online_grid_integrate(
    py: Python<'_>,
    grid: &Bound<'_, PyAny>,
    dim: usize,
    origin: f64,
    res: f64,
    depth_f32: &Bound<'_, PyAny>,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    map_from_camera: &Bound<'_, PyAny>,
    robot_x: f64,
    robot_y: f64,
    max_range: f64,
    blocked_xy: Option<&Bound<'_, PyAny>>,
) -> PyResult<()> {
    let mat = read_mat4(map_from_camera)?;
    let blocked: Vec<(i32, i32)> = match blocked_xy {
        Some(obj) if !obj.is_none() => {
            let flat = read_i32_vec(obj)?;
            flat.chunks_exact(2).map(|p| (p[0], p[1])).collect()
        }
        _ => Vec::new(),
    };

    let grid_buf = PyBuffer::<u8>::get(grid)?;
    #[allow(deprecated)]
    let Some(grid_cells) = grid_buf.as_mut_slice(py) else {
        return Err(PyValueError::new_err("grid must be writable and C-contiguous uint8"));
    };
    let mut grid_mut = CellSliceRef(grid_cells);

    run_with_depth_2d(py, depth_f32, |h, w, depth_at| {
        online_grid_integrate_core(
            &mut grid_mut,
            dim,
            origin,
            res,
            depth_at,
            h,
            w,
            fx,
            fy,
            cx,
            cy,
            &mat,
            [robot_x, robot_y],
            max_range,
            &blocked,
        );
    })
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (value_sum, weight_sum, dim, origin, res, values_lcr, depth_f32, intr_w, fx, fy, cx, cy, map_from_camera, robot_x, robot_y, max_range=5.5))]
#[allow(clippy::too_many_arguments)]
pub fn online_grid_update_semantic(
    py: Python<'_>,
    value_sum: &Bound<'_, PyAny>,
    weight_sum: &Bound<'_, PyAny>,
    dim: usize,
    origin: f64,
    res: f64,
    values_lcr: [f64; 3],
    depth_f32: &Bound<'_, PyAny>,
    intr_w: usize,
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    map_from_camera: &Bound<'_, PyAny>,
    robot_x: f64,
    robot_y: f64,
    max_range: f64,
) -> PyResult<()> {
    let mat = read_mat4(map_from_camera)?;
    let val_buf = PyBuffer::<f32>::get(value_sum)?;
    let wgt_buf = PyBuffer::<f32>::get(weight_sum)?;
    #[allow(deprecated)]
    let (Some(val_cells), Some(wgt_cells)) = (val_buf.as_mut_slice(py), wgt_buf.as_mut_slice(py))
    else {
        return Err(PyValueError::new_err(
            "value_sum and weight_sum must be writable C-contiguous float32",
        ));
    };
    let mut val_mut = CellSliceRef(val_cells);
    let mut wgt_mut = CellSliceRef(wgt_cells);

    run_with_depth_2d(py, depth_f32, |h, w, depth_at| {
        online_grid_update_semantic_core(
            &mut val_mut,
            &mut wgt_mut,
            dim,
            origin,
            res,
            values_lcr,
            depth_at,
            h,
            w,
            intr_w,
            fx,
            fy,
            cx,
            cy,
            &mat,
            [robot_x, robot_y],
            max_range,
        );
    })
}

#[cfg(feature = "extension-module")]
#[inline]
#[allow(deprecated)]
fn try_u8_cells<'py>(
    py: Python<'py>,
    arr: &'py Bound<'py, PyAny>,
    total: usize,
) -> Option<(PyBuffer<u8>, usize)> {
    let untyped = PyUntypedBuffer::get(arr).ok()?;
    if untyped.dimensions() == 2
        && ElementType::from_format(untyped.format()) == (ElementType::UnsignedInteger { bytes: 1 })
    {
        if let Ok(buf) = untyped.into_typed::<u8>() {
            if buf.as_slice(py).is_some_and(|s| s.len() >= total) {
                return Some((buf, total));
            }
        }
    }
    None
}

#[cfg(feature = "extension-module")]
#[inline]
#[allow(deprecated)]
fn try_f32_cells<'py>(
    py: Python<'py>,
    arr: &'py Bound<'py, PyAny>,
    total: usize,
) -> Option<PyBuffer<f32>> {
    let untyped = PyUntypedBuffer::get(arr).ok()?;
    if untyped.dimensions() == 2
        && ElementType::from_format(untyped.format()) == (ElementType::Float { bytes: 4 })
    {
        if let Ok(buf) = untyped.into_typed::<f32>() {
            if buf.as_slice(py).is_some_and(|s| s.len() >= total) {
                return Some(buf);
            }
        }
    }
    None
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (grid, value_sum, weight_sum, dim, origin, res, robot_x, robot_y))]
#[allow(clippy::too_many_arguments, deprecated)]
pub fn online_grid_extract_frontiers(
    py: Python<'_>,
    grid: &Bound<'_, PyAny>,
    value_sum: &Bound<'_, PyAny>,
    weight_sum: &Bound<'_, PyAny>,
    dim: usize,
    origin: f64,
    res: f64,
    robot_x: f64,
    robot_y: f64,
) -> PyResult<Option<Vec<RawFrontierTuple>>> {
    let total = dim * dim;
    if let (Some((g_buf, _)), Some(v_buf), Some(w_buf)) = (
        try_u8_cells(py, grid, total),
        try_f32_cells(py, value_sum, total),
        try_f32_cells(py, weight_sum, total),
    ) {
        if let (Some(gs), Some(vs), Some(ws)) =
            (g_buf.as_slice(py), v_buf.as_slice(py), w_buf.as_slice(py))
        {
            return Ok(online_grid_extract_frontiers_core(
                &ReadOnlyCellSlice(gs),
                &ReadOnlyCellSlice(vs),
                &ReadOnlyCellSlice(ws),
                dim,
                origin,
                res,
                [robot_x, robot_y],
            ));
        }
    }
    let g_vec = read_u8_vec(grid)?;
    let v_vec = read_f32_vec(value_sum)?;
    let w_vec = read_f32_vec(weight_sum)?;
    Ok(online_grid_extract_frontiers_core(
        &g_vec,
        &v_vec,
        &w_vec,
        dim,
        origin,
        res,
        [robot_x, robot_y],
    ))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (grid, dim, origin, res, start_x, start_y, goal_x, goal_y, allow_unknown=true))]
#[allow(clippy::too_many_arguments, deprecated)]
pub fn online_grid_plan_path(
    py: Python<'_>,
    grid: &Bound<'_, PyAny>,
    dim: usize,
    origin: f64,
    res: f64,
    start_x: f64,
    start_y: f64,
    goal_x: f64,
    goal_y: f64,
    allow_unknown: bool,
) -> PyResult<Option<Vec<(f64, f64)>>> {
    let total = dim * dim;
    if let Some((g_buf, _)) = try_u8_cells(py, grid, total) {
        if let Some(gs) = g_buf.as_slice(py) {
            return Ok(online_grid_plan_path_core(
                &ReadOnlyCellSlice(gs),
                dim,
                origin,
                res,
                [start_x, start_y],
                [goal_x, goal_y],
                allow_unknown,
            ));
        }
    }
    let g_vec = read_u8_vec(grid)?;
    Ok(online_grid_plan_path_core(
        &g_vec,
        dim,
        origin,
        res,
        [start_x, start_y],
        [goal_x, goal_y],
        allow_unknown,
    ))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (grid, value_sum, weight_sum, dim, origin, res, robot_x, robot_y, robot_yaw, path_xy=None, goal_x=None, goal_y=None, size=320))]
#[allow(clippy::too_many_arguments, deprecated)]
pub fn online_grid_render_map_bgr(
    py: Python<'_>,
    grid: &Bound<'_, PyAny>,
    value_sum: &Bound<'_, PyAny>,
    weight_sum: &Bound<'_, PyAny>,
    dim: usize,
    origin: f64,
    res: f64,
    robot_x: f64,
    robot_y: f64,
    robot_yaw: f64,
    path_xy: Option<&Bound<'_, PyAny>>,
    goal_x: Option<f64>,
    goal_y: Option<f64>,
    size: usize,
) -> PyResult<Py<PyAny>> {
    let path_vec: Vec<f64> = match path_xy {
        Some(obj) if !obj.is_none() => read_f64_vec(obj)?,
        _ => Vec::new(),
    };
    let goal = match (goal_x, goal_y) {
        (Some(gx), Some(gy)) => Some([gx, gy]),
        _ => None,
    };
    let total = dim * dim;
    let (sz, buf) = if let (Some((g_buf, _)), Some(v_buf), Some(w_buf)) = (
        try_u8_cells(py, grid, total),
        try_f32_cells(py, value_sum, total),
        try_f32_cells(py, weight_sum, total),
    ) {
        if let (Some(gs), Some(vs), Some(ws)) =
            (g_buf.as_slice(py), v_buf.as_slice(py), w_buf.as_slice(py))
        {
            online_grid_render_map_bgr_core(
                &ReadOnlyCellSlice(gs),
                &ReadOnlyCellSlice(vs),
                &ReadOnlyCellSlice(ws),
                dim,
                origin,
                res,
                [robot_x, robot_y],
                robot_yaw,
                &path_vec,
                goal,
                size,
            )
        } else {
            let g_vec = read_u8_vec(grid)?;
            let v_vec = read_f32_vec(value_sum)?;
            let w_vec = read_f32_vec(weight_sum)?;
            online_grid_render_map_bgr_core(
                &g_vec,
                &v_vec,
                &w_vec,
                dim,
                origin,
                res,
                [robot_x, robot_y],
                robot_yaw,
                &path_vec,
                goal,
                size,
            )
        }
    } else {
        let g_vec = read_u8_vec(grid)?;
        let v_vec = read_f32_vec(value_sum)?;
        let w_vec = read_f32_vec(weight_sum)?;
        online_grid_render_map_bgr_core(
            &g_vec,
            &v_vec,
            &w_vec,
            dim,
            origin,
            res,
            [robot_x, robot_y],
            robot_yaw,
            &path_vec,
            goal,
            size,
        )
    };
    make_u8_array_shape(py, &[sz, sz, 3], &buf)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn online_grid_integrate_and_frontiers_and_astar_work() {
        let dim = 120usize;
        let origin = -12.0;
        let res = 0.2;
        let mut grid = vec![CELL_UNKNOWN; dim * dim];
        let mut val_sum = vec![0.0_f32; dim * dim];
        let mut wgt_sum = vec![0.0_f32; dim * dim];

        // Camera at origin looking +X (map frame: +X fwd, +Y left, +Z up).
        // Optical frame (+Z fwd, +X right, +Y down) -> map (+X, -Y, -Z).
        let mat = [
            0.0, 0.0, 1.0, 0.0,
            -1.0, 0.0, 0.0, 0.0,
            0.0, -1.0, 0.0, 0.87,
            0.0, 0.0, 0.0, 1.0,
        ];
        let (h, w) = (480usize, 640usize);
        let fy = 240.0 / (79.0_f64.to_radians() * 0.5).tan();
        let mut depth = vec![2.0_f64; h * w];
        for r in 100..380 {
            for c in 220..420 {
                depth[r * w + c] = 6.5;
            }
        }

        online_grid_integrate_core(
            &mut *grid,
            dim,
            origin,
            res,
            |idx| depth[idx],
            h,
            w,
            fy,
            fy,
            319.5,
            239.5,
            &mat,
            [0.0, 0.0],
            4.5,
            &[],
        );

        online_grid_update_semantic_core(
            &mut *val_sum,
            &mut *wgt_sum,
            dim,
            origin,
            res,
            [0.9, 0.8, 0.2],
            |idx| depth[idx],
            h,
            w,
            w,
            fy,
            fy,
            319.5,
            239.5,
            &mat,
            [0.0, 0.0],
            5.5,
        );

        let raw_frontiers =
            online_grid_extract_frontiers_core(&grid, &val_sum, &wgt_sum, dim, origin, res, [0.0, 0.0])
                .expect("start cell should snap free");
        assert!(!raw_frontiers.is_empty());
        assert!(raw_frontiers.iter().any(|c| c.0 > 1.2 && c.4 >= 1));

        let path = online_grid_plan_path_core(
            &grid,
            dim,
            origin,
            res,
            [0.0, 0.0],
            [raw_frontiers[0].0, raw_frontiers[0].1],
            true,
        );
        assert!(path.is_some());
        let pts = path.unwrap();
        assert!(!pts.is_empty());

        let flat_path: Vec<f64> = pts.iter().flat_map(|&(x, y)| [x, y]).collect();
        let (sz, bgr) = online_grid_render_map_bgr_core(
            &grid,
            &val_sum,
            &wgt_sum,
            dim,
            origin,
            res,
            [0.0, 0.0],
            0.25,
            &flat_path,
            Some([raw_frontiers[0].0, raw_frontiers[0].1]),
            160,
        );
        assert_eq!(sz, 160);
        assert_eq!(bgr.len(), 160 * 160 * 3);
        assert!(bgr.chunks_exact(3).any(|px| px == [32, 34, 150] || px != [38, 42, 48]));
    }
}
