//! Occupancy-grid frontier clustering and greedy information-gain TSP ordering kernels.

use std::collections::VecDeque;

#[cfg(feature = "extension-module")]
use pyo3::buffer::{ElementType, PyBuffer, PyUntypedBuffer, ReadOnlyCell};
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::PyBytes;

#[cfg(feature = "extension-module")]
use crate::py_array::{ensure_array, read_f64_vec, read_i64_vec, read_u8_vec};

#[cfg(any(feature = "extension-module", test))]
#[expect(clippy::approx_constant, reason = "Match the exact configured default in decision/frontiers/scorer.py")]
const DEFAULT_GROUNDING_ANGLE: f64 = 0.7854;

/// Build a frontier indicator grid (`1` = free cell adjacent to unknown) from signed int8 cells.
pub fn build_frontier_state_i8(raw: &[u8], rows: usize, cols: usize) -> Vec<u8> {
    let total = rows * cols;
    let mut state = vec![0u8; total];
    if rows < 3 || cols < 3 || raw.len() < total {
        return state;
    }
    // FREE_CELL == 0i8 (0x00), UNKNOWN_CELL == -1i8 (0xFF).
    for r in 1..(rows - 1) {
        let prev = (r - 1) * cols;
        let curr = r * cols;
        let next = (r + 1) * cols;
        for c in 1..(cols - 1) {
            if raw[curr + c] == 0
                && (raw[prev + c] == 0xFF
                    || raw[next + c] == 0xFF
                    || raw[curr + c - 1] == 0xFF
                    || raw[curr + c + 1] == 0xFF)
            {
                state[curr + c] = 1;
            }
        }
    }
    state
}

/// Group frontier indicator cells (`state[idx] == 1`) into connected BFS clusters.
pub fn extract_clusters_from_state(
    state: &mut [u8],
    rows: usize,
    cols: usize,
    cluster_radius_cells: i64,
    min_frontier_size: i64,
) -> Vec<Vec<(i64, i64)>> {
    if rows < 3 || cols < 3 || state.len() < rows * cols {
        return Vec::new();
    }

    let mut clusters: Vec<Vec<(i64, i64)>> = Vec::new();
    let mut queue: VecDeque<(usize, usize)> = VecDeque::with_capacity(256);
    let max_dim = rows.max(cols) as u64;

    for r in 1..(rows - 1) {
        let row_off = r * cols;
        for c in 1..(cols - 1) {
            if state[row_off + c] == 1 {
                state[row_off + c] = 0;
                queue.clear();
                queue.push_back((r, c));
                let mut cluster: Vec<(i64, i64)> = Vec::with_capacity(32);

                while let Some((cr, cc)) = queue.pop_front() {
                    cluster.push((cr as i64, cc as i64));
                    if cluster_radius_cells >= 0 {
                        let rad = (cluster_radius_cells as u64).min(max_dim) as usize;
                        let nr_lo = cr.saturating_sub(rad);
                        let nr_hi = (cr + rad).min(rows - 1);
                        let nc_lo = cc.saturating_sub(rad);
                        let nc_hi = (cc + rad).min(cols - 1);
                        for nr in nr_lo..=nr_hi {
                            let n_off = nr * cols;
                            for nc in nc_lo..=nc_hi {
                                if state[n_off + nc] == 1 {
                                    state[n_off + nc] = 0;
                                    queue.push_back((nr, nc));
                                }
                            }
                        }
                    }
                }

                if (cluster.len() as i64) >= min_frontier_size {
                    clusters.push(cluster);
                }
            }
        }
    }

    clusters
}

/// Greedy visitation order minimizing `1.0 / ig[j] + euclidean_dist`.
pub fn tsp_greedy_order(
    ig: &[f64],
    xy_vals: &[f64],
    xy_stride: usize,
    robot_x: f64,
    robot_y: f64,
) -> Vec<i64> {
    let n = ig.len();
    let mut visited = vec![false; n];
    let mut order = Vec::with_capacity(n);
    let mut curr_x = robot_x;
    let mut curr_y = robot_y;

    for _ in 0..n {
        let mut best_idx: Option<usize> = None;
        let mut best_cost = f64::INFINITY;
        for j in 0..n {
            if visited[j] {
                continue;
            }
            let dx = curr_x - xy_vals[j * xy_stride];
            let dy = curr_y - xy_vals[j * xy_stride + 1];
            let dist = (dx * dx + dy * dy).sqrt();
            let cost = 1.0 / ig[j] + dist;
            if cost < best_cost {
                best_cost = cost;
                best_idx = Some(j);
            }
        }
        let Some(idx) = best_idx else {
            break;
        };
        visited[idx] = true;
        order.push(idx as i64);
        curr_x = xy_vals[idx * xy_stride];
        curr_y = xy_vals[idx * xy_stride + 1];
    }

    order
}

#[cfg(feature = "extension-module")]
fn build_frontier_state_i8_cells(
    cells: &[ReadOnlyCell<i8>],
    rows: usize,
    cols: usize,
) -> Vec<u8> {
    let total = rows * cols;
    let mut state = vec![0u8; total];
    if rows < 3 || cols < 3 || cells.len() < total {
        return state;
    }
    for r in 1..(rows - 1) {
        let prev = (r - 1) * cols;
        let curr = r * cols;
        let next = (r + 1) * cols;
        for c in 1..(cols - 1) {
            if cells[curr + c].get() == 0
                && (cells[prev + c].get() == -1
                    || cells[next + c].get() == -1
                    || cells[curr + c - 1].get() == -1
                    || cells[curr + c + 1].get() == -1)
            {
                state[curr + c] = 1;
            }
        }
    }
    state
}

#[cfg(feature = "extension-module")]
fn build_frontier_state(grid: &Bound<'_, PyAny>, rows: usize, cols: usize) -> PyResult<Vec<u8>> {
    let py = grid.py();
    let total = rows * cols;
    if let Ok(untyped) = PyUntypedBuffer::get(grid) {
        if ElementType::from_format(untyped.format()) == (ElementType::SignedInteger { bytes: 1 }) {
            if let Ok(buf) = untyped.into_typed::<i8>() {
                #[allow(deprecated)]
                if let Some(slice) = buf.as_slice(py) {
                    if slice.len() >= total {
                        return Ok(build_frontier_state_i8_cells(slice, rows, cols));
                    }
                }
            }
        }
    }
    let dtype_str: String = grid.getattr("dtype")?.getattr("str")?.extract()?;

    if dtype_str == "|i1" {
        let raw_obj = grid.call_method0("tobytes")?;
        let py_bytes: Bound<'_, PyBytes> = raw_obj.extract()?;
        return Ok(build_frontier_state_i8(py_bytes.as_bytes(), rows, cols));
    }

    let mut state = vec![0u8; total];
    let f64_obj = grid
        .call_method1("astype", ("float64",))?
        .call_method0("tobytes")?;
    let py_bytes: Bound<'_, PyBytes> = f64_obj.extract()?;
    let raw = py_bytes.as_bytes();
    let mut classes = vec![0u8; total];
    for (idx, chunk) in raw.chunks_exact(8).take(total).enumerate() {
        let val = f64::from_le_bytes([
            chunk[0], chunk[1], chunk[2], chunk[3], chunk[4], chunk[5], chunk[6], chunk[7],
        ]);
        if val == 0.0 {
            classes[idx] = 1;
        } else if val == -1.0 {
            classes[idx] = 2;
        }
    }
    for r in 1..(rows - 1) {
        let prev = (r - 1) * cols;
        let curr = r * cols;
        let next = (r + 1) * cols;
        for c in 1..(cols - 1) {
            if classes[curr + c] == 1
                && (classes[prev + c] == 2
                    || classes[next + c] == 2
                    || classes[curr + c - 1] == 2
                    || classes[curr + c + 1] == 2)
            {
                state[curr + c] = 1;
            }
        }
    }
    Ok(state)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn extract_frontier_clusters(
    grid: &Bound<'_, PyAny>,
    cluster_radius_cells: i64,
    min_frontier_size: i64,
) -> PyResult<Vec<Vec<(i64, i64)>>> {
    let ndim: usize = grid.getattr("ndim")?.extract()?;
    if ndim != 2 {
        return Ok(Vec::new());
    }
    let (rows, cols): (usize, usize) = grid.getattr("shape")?.extract()?;
    if rows < 3 || cols < 3 {
        return Ok(Vec::new());
    }

    let mut state = build_frontier_state(grid, rows, cols)?;
    Ok(extract_clusters_from_state(
        &mut state,
        rows,
        cols,
        cluster_radius_cells,
        min_frontier_size,
    ))
}

#[cfg(feature = "extension-module")]
enum GridView<'a> {
    Int8Cells {
        rows: usize,
        cols: usize,
        cells: &'a [ReadOnlyCell<i8>],
    },
    Int8 {
        rows: usize,
        cols: usize,
        bytes: &'a [u8],
    },
    Float64 {
        rows: usize,
        cols: usize,
        vals: Vec<f64>,
    },
}

#[cfg(feature = "extension-module")]
impl GridView<'_> {
    fn dims(&self) -> (usize, usize) {
        match self {
            Self::Int8Cells { rows, cols, .. }
            | Self::Int8 { rows, cols, .. }
            | Self::Float64 { rows, cols, .. } => (*rows, *cols),
        }
    }

    fn count_unknown(&self, r_lo: usize, r_hi: usize, c_lo: usize, c_hi: usize) -> usize {
        match self {
            Self::Int8Cells { cols, cells, .. } => {
                let mut count = 0usize;
                for r in r_lo..r_hi {
                    let row = &cells[r * cols + c_lo..r * cols + c_hi];
                    for c in row {
                        if c.get() == -1 {
                            count += 1;
                        }
                    }
                }
                count
            }
            Self::Int8 { cols, bytes, .. } => {
                let mut count = 0usize;
                for r in r_lo..r_hi {
                    let row = &bytes[r * cols + c_lo..r * cols + c_hi];
                    for &b in row {
                        if b == 0xFF {
                            count += 1;
                        }
                    }
                }
                count
            }
            Self::Float64 { cols, vals, .. } => {
                let mut count = 0usize;
                for r in r_lo..r_hi {
                    let row = &vals[r * cols + c_lo..r * cols + c_hi];
                    for &v in row {
                        if v == -1.0 {
                            count += 1;
                        }
                    }
                }
                count
            }
        }
    }
}

#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn tsp_sort_order(
    centers_rc: &Bound<'_, PyAny>,
    centers_xy: &Bound<'_, PyAny>,
    sizes: &Bound<'_, PyAny>,
    robot_xy: &Bound<'_, PyAny>,
    grid: &Bound<'_, PyAny>,
    frontier_limit: i64,
    ig_radius_cells: i64,
) -> PyResult<Vec<i64>> {
    let xy_ndim: usize = centers_xy.getattr("ndim")?.extract()?;
    let rc_ndim: usize = centers_rc.getattr("ndim")?.extract()?;
    let xy_shape: Vec<usize> = centers_xy.getattr("shape")?.extract()?;
    let rc_shape: Vec<usize> = centers_rc.getattr("shape")?.extract()?;
    let n = centers_xy.len()?;

    if xy_ndim != 2
        || rc_ndim != 2
        || xy_shape.get(1).copied().unwrap_or(0) < 2
        || rc_shape.get(1).copied().unwrap_or(0) < 2
    {
        return Ok((0..n as i64).collect());
    }

    let rc_len = centers_rc.len()?;
    let sizes_len = sizes.len()?;
    let robot_len = robot_xy.len()?;
    if (n as i64) < 2
        || (n as i64) > frontier_limit
        || rc_len != n
        || sizes_len != n
        || robot_len < 2
    {
        return Ok((0..n as i64).collect());
    }

    let rc_vals = read_f64_vec(centers_rc)?;
    let xy_vals = read_f64_vec(centers_xy)?;
    let size_vals = read_f64_vec(sizes)?;
    let robot_vals = read_f64_vec(robot_xy)?;
    let rc_stride = rc_shape[1];
    let xy_stride = xy_shape[1];

    let py = grid.py();
    let grid_buf_holder: Option<PyBuffer<i8>>;
    let grid_bytes_holder: Option<Bound<'_, PyBytes>>;
    let grid_view: Option<GridView<'_>> = if !grid.is_none() && ig_radius_cells >= 0 {
        let g_ndim: usize = grid.getattr("ndim")?.extract()?;
        if g_ndim == 2 {
            let (g_rows, g_cols): (usize, usize) = grid.getattr("shape")?.extract()?;
            let mut zero_copy_buf: Option<PyBuffer<i8>> = None;
            if let Ok(untyped) = PyUntypedBuffer::get(grid) {
                if ElementType::from_format(untyped.format())
                    == (ElementType::SignedInteger { bytes: 1 })
                {
                    if let Ok(buf) = untyped.into_typed::<i8>() {
                        #[allow(deprecated)]
                        if buf.as_slice(py).is_some_and(|s| s.len() >= g_rows * g_cols) {
                            zero_copy_buf = Some(buf);
                        }
                    }
                }
            }
            if let Some(buf) = zero_copy_buf {
                grid_buf_holder = Some(buf);
                #[allow(deprecated)]
                let cells = grid_buf_holder.as_ref().unwrap().as_slice(py).unwrap();
                Some(GridView::Int8Cells {
                    rows: g_rows,
                    cols: g_cols,
                    cells,
                })
            } else {
                let dtype_str: String = grid.getattr("dtype")?.getattr("str")?.extract()?;
                if dtype_str == "|i1" {
                    let b_obj = grid.call_method0("tobytes")?;
                    let pb: Bound<'_, PyBytes> = b_obj.extract()?;
                    grid_bytes_holder = Some(pb);
                    let bytes = grid_bytes_holder.as_ref().unwrap().as_bytes();
                    if bytes.len() >= g_rows * g_cols {
                        Some(GridView::Int8 {
                            rows: g_rows,
                            cols: g_cols,
                            bytes,
                        })
                    } else {
                        None
                    }
                } else {
                    let vals = read_f64_vec(grid)?;
                    if vals.len() >= g_rows * g_cols {
                        Some(GridView::Float64 {
                            rows: g_rows,
                            cols: g_cols,
                            vals,
                        })
                    } else {
                        None
                    }
                }
            }
        } else {
            None
        }
    } else {
        None
    };

    let mut ig = Vec::with_capacity(n);
    for idx in 0..n {
        let Some(ref gv) = grid_view else {
            ig.push(size_vals[idx].max(1.0));
            continue;
        };
        let r_val = rc_vals[idx * rc_stride];
        let c_val = rc_vals[idx * rc_stride + 1];
        if !r_val.is_finite() || !c_val.is_finite() {
            ig.push(1.0);
            continue;
        }
        let (rows, cols) = gv.dims();
        let center_r = r_val.round_ties_even() as i128;
        let center_c = c_val.round_ties_even() as i128;
        let rad = ig_radius_cells as i128;
        let r_lo = (center_r - rad).max(0);
        let r_hi = (center_r + rad + 1).min(rows as i128);
        let c_lo = (center_c - rad).max(0);
        let c_hi = (center_c + rad + 1).min(cols as i128);
        if r_hi <= r_lo || c_hi <= c_lo {
            ig.push(1.0);
        } else {
            let unknown_count =
                gv.count_unknown(r_lo as usize, r_hi as usize, c_lo as usize, c_hi as usize);
            ig.push((unknown_count as f64).max(1.0));
        }
    }

    Ok(tsp_greedy_order(
        &ig,
        &xy_vals,
        xy_stride,
        robot_vals[0],
        robot_vals[1],
    ))
}

pub type FrontierScoreNumericOutput = (
    Vec<f64>,
    Vec<f64>,
    Vec<f64>,
    Vec<f64>,
    Vec<f64>,
    Vec<f64>,
    Vec<f64>,
    Vec<Vec<i64>>,
);

#[inline]
fn angle_diff_rad(a: f64, b: f64) -> f64 {
    let pi = std::f64::consts::PI;
    let tau = std::f64::consts::TAU;
    (a - b + pi).rem_euclid(tau) - pi
}

/// Numeric frontier scoring core covering distance, novelty, nearby objects,
/// directional grounding, relation hits, failure penalty, and sticky penalty.
#[allow(clippy::too_many_arguments)]
pub fn score_frontiers_numeric_core(
    frontier_xy: &[f64],
    frontier_dists: &[f64],
    robot_xy: [f64; 2],
    visited_xy: &[f64],
    obj_xy: &[f64],
    obj_kw_match: &[u8],
    obj_cooc: &[f64],
    obj_rel_hits: &[i64],
    failed_xy: &[f64],
    sticky_xy: &[f64],
    sticky_ages: &[f64],
    novelty_distance: f64,
    nearby_object_radius: f64,
    grounding_angle_threshold: f64,
    grounding_spatial_bonus: f64,
    grounding_keyword_bonus: f64,
    grounding_relation_bonus: f64,
    failure_penalty_radius: f64,
    failure_penalty_decay: f64,
    sticky_distance: f64,
    sticky_cooldown: f64,
    sticky_max_penalty: f64,
) -> FrontierScoreNumericOutput {
    let nf = frontier_dists.len().min(frontier_xy.len() / 2);
    if nf == 0 {
        return (
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
        );
    }

    let nv = visited_xy.len() / 2;
    let no = (obj_xy.len() / 2)
        .min(obj_kw_match.len())
        .min(obj_cooc.len())
        .min(obj_rel_hits.len());
    let nk = failed_xy.len() / 2;
    let ns = (sticky_xy.len() / 2).min(sticky_ages.len());

    let mut max_dist = 1.0_f64;
    for &d in &frontier_dists[..nf] {
        if d > max_dist {
            max_dist = d;
        }
    }

    let rx = robot_xy[0];
    let ry = robot_xy[1];
    let mut obj_dirs: Vec<(f64, bool)> = Vec::with_capacity(no);
    for oi in 0..no {
        let dx = obj_xy[oi * 2] - rx;
        let dy = obj_xy[oi * 2 + 1] - ry;
        let dist = (dx * dx + dy * dy).sqrt();
        if dist > 0.5 {
            obj_dirs.push((dy.atan2(dx), obj_kw_match[oi] != 0));
        }
    }

    let mut dist_scores = Vec::with_capacity(nf);
    let mut novelty_scores = Vec::with_capacity(nf);
    let mut language_scores = Vec::with_capacity(nf);
    let mut grounding_scores = Vec::with_capacity(nf);
    let mut frontier_angles = Vec::with_capacity(nf);
    let mut failure_penalties = Vec::with_capacity(nf);
    let mut sticky_penalties = Vec::with_capacity(nf);
    let mut nearby_indices = Vec::with_capacity(nf);

    for fi in 0..nf {
        let fx = frontier_xy[fi * 2];
        let fy = frontier_xy[fi * 2 + 1];

        dist_scores.push(1.0 - (frontier_dists[fi] / max_dist));

        let novelty = if nv > 0 {
            let mut min_v = f64::INFINITY;
            for vi in 0..nv {
                let dx = visited_xy[vi * 2] - fx;
                let dy = visited_xy[vi * 2 + 1] - fy;
                let d = (dx * dx + dy * dy).sqrt();
                if d < min_v {
                    min_v = d;
                }
            }
            (min_v / novelty_distance).min(1.0)
        } else {
            1.0
        };
        novelty_scores.push(novelty);

        let mut lang = 0.0_f64;
        let mut rel_hits = 0i64;
        let mut nearby = Vec::new();
        for oi in 0..no {
            let dx = obj_xy[oi * 2] - fx;
            let dy = obj_xy[oi * 2 + 1] - fy;
            let d = (dx * dx + dy * dy).sqrt();
            if d < nearby_object_radius {
                nearby.push(oi as i64);
                if obj_kw_match[oi] != 0 {
                    lang += 0.5;
                }
                lang += obj_cooc[oi];
                rel_hits += obj_rel_hits[oi];
            }
        }
        language_scores.push(lang.min(1.0));
        nearby_indices.push(nearby);

        let f_angle = (fy - ry).atan2(fx - rx);
        frontier_angles.push(f_angle);

        let mut grounding = 0.0_f64;
        for &(obj_angle, kw_match) in &obj_dirs {
            if angle_diff_rad(f_angle, obj_angle).abs() < grounding_angle_threshold {
                grounding += grounding_spatial_bonus;
                if kw_match {
                    grounding += grounding_keyword_bonus;
                }
            }
        }
        if rel_hits > 0 {
            grounding += (rel_hits as f64) * grounding_relation_bonus;
        }
        grounding_scores.push(grounding.min(1.0));

        let mut max_fail = 0.0_f64;
        if nk > 0 && failure_penalty_radius > 0.0 {
            for ki in 0..nk {
                let dx = fx - failed_xy[ki * 2];
                let dy = fy - failed_xy[ki * 2 + 1];
                let d = (dx * dx + dy * dy).sqrt();
                if d < failure_penalty_radius {
                    let p = failure_penalty_decay * (1.0 - d / failure_penalty_radius);
                    if p > max_fail {
                        max_fail = p;
                    }
                }
            }
        }
        failure_penalties.push(max_fail.min(1.0));

        let mut max_sticky = 0.0_f64;
        if ns > 0 && sticky_distance > 0.0 && sticky_cooldown > 0.0 {
            for si in 0..ns {
                let age = sticky_ages[si];
                if age > sticky_cooldown {
                    continue;
                }
                let dx = fx - sticky_xy[si * 2];
                let dy = fy - sticky_xy[si * 2 + 1];
                let d = (dx * dx + dy * dy).sqrt();
                if d < sticky_distance {
                    let tf = 1.0 - (age / sticky_cooldown);
                    let df = 1.0 - (d / sticky_distance);
                    let p = sticky_max_penalty * tf * df;
                    if p > max_sticky {
                        max_sticky = p;
                    }
                }
            }
        }
        sticky_penalties.push(max_sticky.min(1.0));
    }

    (
        dist_scores,
        novelty_scores,
        language_scores,
        grounding_scores,
        frontier_angles,
        failure_penalties,
        sticky_penalties,
        nearby_indices,
    )
}

#[cfg(feature = "extension-module")]
fn read_optional_xy(py: Python<'_>, obj: Option<&Bound<'_, PyAny>>) -> PyResult<Vec<f64>> {
    let Some(bound) = obj else {
        return Ok(Vec::new());
    };
    if bound.is_none() {
        return Ok(Vec::new());
    }
    let arr = ensure_array(py, bound)?;
    let ndim: usize = arr.getattr("ndim")?.extract()?;
    if ndim != 2 {
        return Ok(Vec::new());
    }
    let shape: Vec<usize> = arr.getattr("shape")?.extract()?;
    if shape[0] == 0 || shape[1] < 2 {
        return Ok(Vec::new());
    }
    let raw = read_f64_vec(&arr)?;
    if shape[1] == 2 {
        Ok(raw)
    } else {
        Ok(raw
            .chunks_exact(shape[1])
            .take(shape[0])
            .flat_map(|r| [r[0], r[1]])
            .collect())
    }
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (
    frontier_xy,
    frontier_dists,
    robot_xy,
    visited_xy=None,
    obj_xy=None,
    obj_kw_match=None,
    obj_cooc=None,
    obj_rel_hits=None,
    failed_xy=None,
    sticky_xy=None,
    sticky_ages=None,
    novelty_distance=5.0,
    nearby_object_radius=3.0,
    grounding_angle_threshold=DEFAULT_GROUNDING_ANGLE,
    grounding_spatial_bonus=0.1,
    grounding_keyword_bonus=0.4,
    grounding_relation_bonus=0.15,
    failure_penalty_radius=3.0,
    failure_penalty_decay=0.7,
    sticky_distance=1.5,
    sticky_cooldown=60.0,
    sticky_max_penalty=0.5
))]
#[allow(clippy::too_many_arguments)]
pub fn score_frontiers_numeric(
    py: Python<'_>,
    frontier_xy: &Bound<'_, PyAny>,
    frontier_dists: &Bound<'_, PyAny>,
    robot_xy: &Bound<'_, PyAny>,
    visited_xy: Option<&Bound<'_, PyAny>>,
    obj_xy: Option<&Bound<'_, PyAny>>,
    obj_kw_match: Option<&Bound<'_, PyAny>>,
    obj_cooc: Option<&Bound<'_, PyAny>>,
    obj_rel_hits: Option<&Bound<'_, PyAny>>,
    failed_xy: Option<&Bound<'_, PyAny>>,
    sticky_xy: Option<&Bound<'_, PyAny>>,
    sticky_ages: Option<&Bound<'_, PyAny>>,
    novelty_distance: f64,
    nearby_object_radius: f64,
    grounding_angle_threshold: f64,
    grounding_spatial_bonus: f64,
    grounding_keyword_bonus: f64,
    grounding_relation_bonus: f64,
    failure_penalty_radius: f64,
    failure_penalty_decay: f64,
    sticky_distance: f64,
    sticky_cooldown: f64,
    sticky_max_penalty: f64,
) -> PyResult<FrontierScoreNumericOutput> {
    let f_xy = read_optional_xy(py, Some(frontier_xy))?;
    let f_dists = read_f64_vec(&ensure_array(py, frontier_dists)?)?;
    let r_vals = read_f64_vec(&ensure_array(py, robot_xy)?)?;
    if f_xy.is_empty() || f_dists.is_empty() || r_vals.len() < 2 {
        return Ok((
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
            Vec::new(),
        ));
    }

    let v_xy = read_optional_xy(py, visited_xy)?;
    let o_xy = read_optional_xy(py, obj_xy)?;
    let o_kw = match obj_kw_match {
        Some(obj) if !obj.is_none() => read_u8_vec(&ensure_array(py, obj)?)?,
        _ => Vec::new(),
    };
    let o_cooc = match obj_cooc {
        Some(obj) if !obj.is_none() => read_f64_vec(&ensure_array(py, obj)?)?,
        _ => Vec::new(),
    };
    let o_rel = match obj_rel_hits {
        Some(obj) if !obj.is_none() => read_i64_vec(&ensure_array(py, obj)?)?,
        _ => Vec::new(),
    };
    let k_xy = read_optional_xy(py, failed_xy)?;
    let s_xy = read_optional_xy(py, sticky_xy)?;
    let s_ages = match sticky_ages {
        Some(obj) if !obj.is_none() => read_f64_vec(&ensure_array(py, obj)?)?,
        _ => Vec::new(),
    };

    Ok(score_frontiers_numeric_core(
        &f_xy,
        &f_dists,
        [r_vals[0], r_vals[1]],
        &v_xy,
        &o_xy,
        &o_kw,
        &o_cooc,
        &o_rel,
        &k_xy,
        &s_xy,
        &s_ages,
        novelty_distance,
        nearby_object_radius,
        grounding_angle_threshold,
        grounding_spatial_bonus,
        grounding_keyword_bonus,
        grounding_relation_bonus,
        failure_penalty_radius,
        failure_penalty_decay,
        sticky_distance,
        sticky_cooldown,
        sticky_max_penalty,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frontier_clusters_extracts_separated_regions() {
        let (rows, cols) = (10, 12);
        // Fill grid with unknown (0xFF = -1i8).
        let mut grid = vec![0xFFu8; rows * cols];
        // Two separated free patches (0i8).
        for r in 2..4 {
            for c in 2..5 {
                grid[r * cols + c] = 0;
            }
        }
        for r in 7..9 {
            for c in 8..10 {
                grid[r * cols + c] = 0;
            }
        }

        let mut state = build_frontier_state_i8(&grid, rows, cols);
        let clusters = extract_clusters_from_state(&mut state, rows, cols, 1, 4);
        assert_eq!(clusters.len(), 2);
        assert_eq!(clusters[0].len(), 6);
        assert_eq!(clusters[1].len(), 4);
    }

    #[test]
    fn tsp_greedy_order_visits_nearest_chain() {
        let ig = [10.0, 10.0, 10.0];
        let xy = [
            10.0, 0.0, // far
            1.0, 0.0, // nearest to origin
            3.0, 0.0, // next nearest to (1, 0)
        ];
        let order = tsp_greedy_order(&ig, &xy, 2, 0.0, 0.0);
        assert_eq!(order, vec![1, 2, 0]);
    }

    #[test]
    fn score_frontiers_numeric_computes_components_and_penalties() {
        let f_xy = [2.0, 0.0, 0.0, 6.0];
        let f_dists = [2.0, 6.0];
        let visited = [2.0, 0.0];
        let obj_xy = [2.2, 0.1];
        let obj_kw = [1u8];
        let obj_cooc = [0.25];
        let obj_rel = [2i64];
        let failed = [0.0, 6.0];
        let sticky_xy = [2.0, 0.0];
        let sticky_ages = [0.0];

        let res = score_frontiers_numeric_core(
            &f_xy,
            &f_dists,
            [0.0, 0.0],
            &visited,
            &obj_xy,
            &obj_kw,
            &obj_cooc,
            &obj_rel,
            &failed,
            &sticky_xy,
            &sticky_ages,
            5.0,
            3.0,
            DEFAULT_GROUNDING_ANGLE,
            0.1,
            0.4,
            0.15,
            3.0,
            0.7,
            1.5,
            60.0,
            0.5,
        );
        // dist scores: 1 - 2/6, 1 - 6/6
        assert!((res.0[0] - 2.0 / 3.0).abs() < 1e-12);
        assert!((res.0[1] - 0.0).abs() < 1e-12);
        // novelty: frontier 0 at visited -> 0.0; frontier 1 far -> 1.0
        assert!((res.1[0] - 0.0).abs() < 1e-12);
        assert!((res.1[1] - 1.0).abs() < 1e-12);
        // language: frontier 0 sees object 0 (0.5 + 0.25 = 0.75)
        assert!((res.2[0] - 0.75).abs() < 1e-12);
        assert_eq!(res.7[0], vec![0]);
        assert!(res.7[1].is_empty());
        // grounding: spatial(0.1) + keyword(0.4) + 2*relation(0.3) = 0.8
        assert!((res.3[0] - 0.8).abs() < 1e-12);
        // penalties: frontier 1 at failed (0.7), frontier 0 at sticky age 0 (0.5)
        assert!((res.5[1] - 0.7).abs() < 1e-12);
        assert!((res.6[0] - 0.5).abs() < 1e-12);
    }
}
