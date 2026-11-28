//! Pure-Rust Jonker-Volgenant / Crouse LSAP box association kernel for ByteTrack.

#[cfg(feature = "extension-module")]
use pyo3::exceptions::PyValueError;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::{PySlice, PyTuple};

#[cfg(feature = "extension-module")]
use crate::py_array::{read_f32_vec, read_i32_vec};

/// Exact Jonker-Volgenant / Crouse (2016) shortest-augmenting-path solver matching SciPy `_lsap`.
pub fn solve_square_lsap(n: usize, cost: &[f64]) -> Result<Vec<usize>, &'static str> {
    if n == 0 {
        return Ok(Vec::new());
    }
    if cost.len() < n * n || !cost[..n * n].iter().all(|v| v.is_finite()) {
        return Err("cost matrix is infeasible");
    }

    let mut u = vec![0.0_f64; n];
    let mut v = vec![0.0_f64; n];
    let mut shortest_path_costs = vec![0.0_f64; n];
    let mut path = vec![usize::MAX; n];
    let mut col4row = vec![usize::MAX; n];
    let mut row4col = vec![usize::MAX; n];
    let mut sr = vec![false; n];
    let mut sc = vec![false; n];
    let mut remaining = vec![0usize; n];

    for cur_row in 0..n {
        let mut min_val = 0.0_f64;
        let mut num_remaining = n;
        for it in 0..n {
            remaining[it] = n - it - 1;
        }
        sr.fill(false);
        sc.fill(false);
        shortest_path_costs.fill(f64::INFINITY);

        let mut i = cur_row;
        let mut sink = usize::MAX;

        while sink == usize::MAX {
            sr[i] = true;
            let mut index = usize::MAX;
            let mut lowest = f64::INFINITY;
            let row_off = i * n;

            for it in 0..num_remaining {
                let j = remaining[it];
                let r = min_val + cost[row_off + j] - u[i] - v[j];
                if r < shortest_path_costs[j] {
                    path[j] = i;
                    shortest_path_costs[j] = r;
                }
                if shortest_path_costs[j] < lowest
                    || (shortest_path_costs[j] == lowest && row4col[j] == usize::MAX)
                {
                    lowest = shortest_path_costs[j];
                    index = it;
                }
            }

            min_val = lowest;
            if !min_val.is_finite() {
                return Err("cost matrix is infeasible");
            }

            let j = remaining[index];
            if row4col[j] == usize::MAX {
                sink = j;
            } else {
                i = row4col[j];
            }

            sc[j] = true;
            num_remaining -= 1;
            remaining[index] = remaining[num_remaining];
        }

        u[cur_row] += min_val;
        for ii in 0..n {
            if sr[ii] && ii != cur_row {
                u[ii] += min_val - shortest_path_costs[col4row[ii]];
            }
        }
        for jj in 0..n {
            if sc[jj] {
                v[jj] -= min_val - shortest_path_costs[jj];
            }
        }

        let mut j = sink;
        loop {
            let ip = path[j];
            row4col[j] = ip;
            std::mem::swap(&mut col4row[ip], &mut j);
            if ip == cur_row {
                break;
            }
        }
    }

    Ok(col4row)
}

/// Class-gated IoU cost + augmented square LSAP partial assignment.
pub fn associate_boxes_core(
    t_flat: &[f32],
    t_cls: &[i32],
    d_flat: &[f32],
    d_cls: &[i32],
    max_cost: f64,
) -> Result<(Vec<(i64, i64)>, Vec<i64>, Vec<i64>), &'static str> {
    let t_cnt = t_cls.len();
    let d_cnt = d_cls.len();
    if t_cnt == 0 || d_cnt == 0 {
        return Ok((
            Vec::new(),
            (0..t_cnt as i64).collect(),
            (0..d_cnt as i64).collect(),
        ));
    }
    if !max_cost.is_finite() {
        return Err("max_cost must be finite");
    }
    if t_flat.len() < t_cnt * 4
        || d_flat.len() < d_cnt * 4
        || !t_flat[..t_cnt * 4].iter().all(|v| v.is_finite())
        || !d_flat[..d_cnt * 4].iter().all(|v| v.is_finite())
    {
        return Err("boxes must contain finite coordinates");
    }

    let mut t_areas = Vec::with_capacity(t_cnt);
    for b in t_flat[..t_cnt * 4].chunks_exact(4) {
        let w = (b[2] - b[0]).max(0.0_f32);
        let h = (b[3] - b[1]).max(0.0_f32);
        t_areas.push(w * h);
    }
    let mut d_areas = Vec::with_capacity(d_cnt);
    for b in d_flat[..d_cnt * 4].chunks_exact(4) {
        let w = (b[2] - b[0]).max(0.0_f32);
        let h = (b[3] - b[1]).max(0.0_f32);
        d_areas.push(w * h);
    }

    let total_n = t_cnt + d_cnt;
    let half_gate = max_cost / 2.0;
    let mut assign_cost = vec![half_gate; total_n * total_n];
    for r in t_cnt..total_n {
        let row_off = r * total_n;
        assign_cost[row_off + d_cnt..row_off + total_n].fill(0.0_f64);
    }

    let mut pair_cost_f32 = vec![0.0_f32; t_cnt * d_cnt];
    for r in 0..t_cnt {
        let tb = &t_flat[r * 4..r * 4 + 4];
        let ta = t_areas[r];
        let tc = t_cls[r];
        let assign_off = r * total_n;
        let pair_off = r * d_cnt;

        for c in 0..d_cnt {
            let c_val = if tc != d_cls[c] {
                1e6_f32
            } else {
                let db = &d_flat[c * 4..c * 4 + 4];
                let ix1 = tb[0].max(db[0]);
                let iy1 = tb[1].max(db[1]);
                let ix2 = tb[2].min(db[2]);
                let iy2 = tb[3].min(db[3]);
                let iw = (ix2 - ix1).max(0.0_f32);
                let ih = (iy2 - iy1).max(0.0_f32);
                let inter = iw * ih;
                let union = ta + d_areas[c] - inter;
                let iou = if union > 1e-6_f32 {
                    inter / union
                } else {
                    0.0_f32
                };
                1.0_f32 - iou
            };
            pair_cost_f32[pair_off + c] = c_val;
            assign_cost[assign_off + c] = c_val as f64;
        }
    }

    let col4row = solve_square_lsap(total_n, &assign_cost)?;

    let mut matches = Vec::with_capacity(t_cnt.min(d_cnt));
    let mut matched_t = vec![false; t_cnt];
    let mut matched_d = vec![false; d_cnt];

    for (row, &col) in col4row.iter().take(t_cnt).enumerate() {
        if col >= d_cnt {
            continue;
        }
        let c_val = pair_cost_f32[row * d_cnt + col] as f64;
        if c_val > max_cost {
            continue;
        }
        matches.push((row as i64, col as i64));
        matched_t[row] = true;
        matched_d[col] = true;
    }

    let unmatched_tracks: Vec<i64> = (0..t_cnt)
        .filter(|&i| !matched_t[i])
        .map(|i| i as i64)
        .collect();
    let unmatched_dets: Vec<i64> = (0..d_cnt)
        .filter(|&j| !matched_d[j])
        .map(|j| j as i64)
        .collect();

    Ok((matches, unmatched_tracks, unmatched_dets))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn associate_boxes(
    py: Python<'_>,
    track_boxes: &Bound<'_, PyAny>,
    track_classes: &Bound<'_, PyAny>,
    detection_boxes: &Bound<'_, PyAny>,
    detection_classes: &Bound<'_, PyAny>,
    max_cost: f64,
) -> PyResult<(Vec<(i64, i64)>, Vec<i64>, Vec<i64>)> {
    let tb_ndim: usize = track_boxes.getattr("ndim")?.extract()?;
    let db_ndim: usize = detection_boxes.getattr("ndim")?.extract()?;
    let tc_ndim: usize = track_classes.getattr("ndim")?.extract()?;
    let dc_ndim: usize = detection_classes.getattr("ndim")?.extract()?;

    let tb_len = track_boxes.len()?;
    let db_len = detection_boxes.len()?;
    if tb_ndim != 2 || db_ndim != 2 || tc_ndim != 1 || dc_ndim != 1 {
        return Ok((
            Vec::new(),
            (0..tb_len as i64).collect(),
            (0..db_len as i64).collect(),
        ));
    }

    let tb_shape: Vec<usize> = track_boxes.getattr("shape")?.extract()?;
    let db_shape: Vec<usize> = detection_boxes.getattr("shape")?.extract()?;
    if tb_shape[1] < 4 || db_shape[1] < 4 {
        return Ok((
            Vec::new(),
            (0..tb_len as i64).collect(),
            (0..db_len as i64).collect(),
        ));
    }

    let tc_len = track_classes.len()?;
    let dc_len = detection_classes.len()?;
    let t_cnt = tb_shape[0].min(tc_len);
    let d_cnt = db_shape[0].min(dc_len);
    if t_cnt == 0 || d_cnt == 0 {
        return Ok((
            Vec::new(),
            (0..t_cnt as i64).collect(),
            (0..d_cnt as i64).collect(),
        ));
    }
    if !max_cost.is_finite() {
        return Err(PyValueError::new_err("max_cost must be finite"));
    }

    let tb_sub = if tb_shape[0] == t_cnt && tb_shape[1] == 4 {
        track_boxes.clone()
    } else {
        let s0 = PySlice::new(py, 0, t_cnt as isize, 1);
        let s1 = PySlice::new(py, 0, 4, 1);
        track_boxes.get_item(PyTuple::new(py, &[&s0, &s1])?)?
    };
    let db_sub = if db_shape[0] == d_cnt && db_shape[1] == 4 {
        detection_boxes.clone()
    } else {
        let s0 = PySlice::new(py, 0, d_cnt as isize, 1);
        let s1 = PySlice::new(py, 0, 4, 1);
        detection_boxes.get_item(PyTuple::new(py, &[&s0, &s1])?)?
    };
    let tc_sub = if tc_len == t_cnt {
        track_classes.clone()
    } else {
        track_classes.get_item(PySlice::new(py, 0, t_cnt as isize, 1))?
    };
    let dc_sub = if dc_len == d_cnt {
        detection_classes.clone()
    } else {
        detection_classes.get_item(PySlice::new(py, 0, d_cnt as isize, 1))?
    };

    let t_flat = read_f32_vec(&tb_sub)?;
    let d_flat = read_f32_vec(&db_sub)?;
    let t_cls = read_i32_vec(&tc_sub)?;
    let d_cls = read_i32_vec(&dc_sub)?;

    associate_boxes_core(
        &t_flat[..t_cnt * 4],
        &t_cls[..t_cnt],
        &d_flat[..d_cnt * 4],
        &d_cls[..d_cnt],
        max_cost,
    )
    .map_err(PyValueError::new_err)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn lsap_finds_minimum_cost_permutation() {
        // Optimal: (0->1: 1), (1->2: 2), (2->0: 3) = 6
        let cost = [10.0, 1.0, 9.0, 8.0, 7.0, 2.0, 3.0, 6.0, 5.0];
        let assign = solve_square_lsap(3, &cost).unwrap();
        assert_eq!(assign, vec![1, 2, 0]);
    }

    #[test]
    fn lsap_rejects_non_finite_cost() {
        let cost = [0.0, f64::NAN, 1.0, 0.0];
        assert!(solve_square_lsap(2, &cost).is_err());
    }

    #[test]
    fn associate_boxes_respects_class_gate_and_cost_threshold() {
        let t_boxes = [
            0.0, 0.0, 100.0, 100.0, // class 0
            200.0, 200.0, 300.0, 300.0, // class 1
        ];
        let t_cls = [0, 1];
        let d_boxes = [
            5.0, 5.0, 105.0, 105.0, // overlaps track 0, class 0
            205.0, 205.0, 305.0, 305.0, // overlaps track 1, wrong class 2
            500.0, 500.0, 600.0, 600.0, // far detection, class 1
        ];
        let d_cls = [0, 2, 1];

        let (matches, ut, ud) =
            associate_boxes_core(&t_boxes, &t_cls, &d_boxes, &d_cls, 0.8).unwrap();
        assert_eq!(matches, vec![(0, 0)]);
        assert_eq!(ut, vec![1]);
        assert_eq!(ud, vec![1, 2]);
    }
}
