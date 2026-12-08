//! Pure-Rust Jonker-Volgenant / Crouse LSAP box association kernel for ByteTrack.

#[cfg(feature = "extension-module")]
use pyo3::exceptions::PyValueError;
#[cfg(feature = "extension-module")]
use pyo3::prelude::*;
#[cfg(feature = "extension-module")]
use pyo3::types::{PySlice, PyTuple};

#[cfg(feature = "extension-module")]
use crate::py_array::{
    ensure_array, make_bool_array1, make_f32_array1, make_f32_array2, make_f64_array1,
    make_i32_array1, make_i64_array1, read_f32_vec, read_f64_vec, read_i32_vec, read_i64_vec,
};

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

/// One persistent 2D ByteTrack state entry.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackState {
    pub track_id: i64,
    pub bbox: [f32; 4],
    pub obs_bbox: [f32; 4],
    pub velocity: [f32; 4],
    pub score: f32,
    pub class_id: i32,
    pub det_idx: i32,
    pub unobserved_s: f64,
    pub hits: i64,
    pub is_activated: bool,
}

/// Parameters controlling one ByteTrack frame step.
#[derive(Clone, Copy, Debug)]
pub struct ByteTrackParams {
    pub dt: f64,
    pub camera_transform: Option<[f32; 6]>,
    pub next_track_id: i64,
    pub track_high_thresh: f64,
    pub track_low_thresh: f64,
    pub new_track_thresh: f64,
    pub match_thresh: f64,
    pub low_match_thresh: f64,
    pub max_unobserved_s: f64,
}

/// Result of one ByteTrack frame update: sorted active `(K, 8)` rows, kept track states, and next id.
#[derive(Clone, Debug)]
pub struct ByteTrackStepOutput {
    pub active_rows: Vec<f32>,
    pub active_count: usize,
    pub tracks: Vec<TrackState>,
    pub next_track_id: i64,
}

#[inline]
fn warp_box_affine(b: [f32; 4], t: &[f32; 6]) -> [f32; 4] {
    let c0x = b[0] * t[0] + b[1] * t[1] + t[2];
    let c0y = b[0] * t[3] + b[1] * t[4] + t[5];
    let c1x = b[2] * t[0] + b[3] * t[1] + t[2];
    let c1y = b[2] * t[3] + b[3] * t[4] + t[5];
    [c0x.min(c1x), c0y.min(c1y), c0x.max(c1x), c0y.max(c1y)]
}

#[inline]
fn warp_velocity_affine(v: [f32; 4], t: &[f32; 6]) -> [f32; 4] {
    [
        v[0] * t[0] + v[1] * t[1],
        v[0] * t[3] + v[1] * t[4],
        v[2] * t[0] + v[3] * t[1],
        v[2] * t[3] + v[3] * t[4],
    ]
}

/// Advance one track by constant-velocity motion over `dt` seconds.
#[inline]
pub fn predict_track(tr: &mut TrackState, dt: f64) {
    let dt_f = dt as f32;
    for k in 0..4 {
        tr.bbox[k] += tr.velocity[k] * dt_f;
    }
    tr.unobserved_s += dt;
    tr.is_activated = false;
}

/// Apply global 2x3 camera motion transform `[r00, r01, tx, r10, r11, ty]` to a track.
#[inline]
pub fn warp_track_camera_motion(tr: &mut TrackState, t: &[f32; 6]) {
    tr.bbox = warp_box_affine(tr.bbox, t);
    tr.obs_bbox = warp_box_affine(tr.obs_bbox, t);
    tr.velocity = warp_velocity_affine(tr.velocity, t);
}

/// Update one matched track with new detection observation and EMA velocity estimate.
#[inline]
pub fn update_track_state(tr: &mut TrackState, det_box: [f32; 4], det_score: f32, orig_idx: i32) {
    if tr.unobserved_s > 0.0 {
        let inv_dt = 1.0_f64 / tr.unobserved_s;
        for k in 0..4 {
            let measured = ((det_box[k] - tr.obs_bbox[k]) as f64) * inv_dt;
            tr.velocity[k] = (0.7_f64 * (tr.velocity[k] as f64) + 0.3_f64 * measured) as f32;
        }
    }
    tr.bbox = det_box;
    tr.obs_bbox = det_box;
    tr.score = det_score;
    tr.det_idx = orig_idx;
    tr.unobserved_s = 0.0;
    tr.hits += 1;
    tr.is_activated = true;
}

fn associate_subset(
    tracks: &[TrackState],
    track_indices: &[usize],
    det_indices: &[usize],
    det_boxes: &[f32],
    det_classes: &[i32],
    max_cost: f64,
) -> Result<(Vec<(usize, usize)>, Vec<usize>, Vec<usize>), &'static str> {
    if track_indices.is_empty() || det_indices.is_empty() {
        return Ok((Vec::new(), track_indices.to_vec(), det_indices.to_vec()));
    }

    let mut t_flat = Vec::with_capacity(track_indices.len() * 4);
    let mut t_cls = Vec::with_capacity(track_indices.len());
    for &ti in track_indices {
        t_flat.extend_from_slice(&tracks[ti].bbox);
        t_cls.push(tracks[ti].class_id);
    }

    let mut d_flat = Vec::with_capacity(det_indices.len() * 4);
    let mut d_cls = Vec::with_capacity(det_indices.len());
    for &di in det_indices {
        d_flat.extend_from_slice(&det_boxes[di * 4..di * 4 + 4]);
        d_cls.push(det_classes[di]);
    }

    let (local_m, local_ut, local_ud) =
        associate_boxes_core(&t_flat, &t_cls, &d_flat, &d_cls, max_cost)?;
    let matches = local_m
        .into_iter()
        .map(|(r, c)| (track_indices[r as usize], det_indices[c as usize]))
        .collect();
    let unmatched_tracks = local_ut
        .into_iter()
        .map(|r| track_indices[r as usize])
        .collect();
    let unmatched_dets = local_ud
        .into_iter()
        .map(|c| det_indices[c as usize])
        .collect();
    Ok((matches, unmatched_tracks, unmatched_dets))
}

/// Full pure-Rust ByteTrack frame step: predict, optional camera-motion warp,
/// two-stage high/low LSAP association, EMA velocity update, track spawn/expiry,
/// and sorted active `[x1, y1, x2, y2, track_id, score, class_id, det_idx]` emission.
pub fn byte_tracker_step_core(
    mut tracks: Vec<TrackState>,
    det_boxes: &[f32],
    det_scores: &[f32],
    det_classes: &[i32],
    orig_indices: &[i32],
    params: ByteTrackParams,
) -> Result<ByteTrackStepOutput, &'static str> {
    if !params.dt.is_finite() || params.dt < 0.0 {
        return Err("dt must be finite and non-negative");
    }
    let d_cnt = det_scores.len().min(det_classes.len()).min(orig_indices.len());
    if det_boxes.len() < d_cnt * 4 {
        return Err("det_boxes shorter than 4 * det_count");
    }

    for tr in &mut tracks {
        predict_track(tr, params.dt);
        if let Some(ref xf) = params.camera_transform {
            warp_track_camera_motion(tr, xf);
        }
    }
    let expire_limit = params.max_unobserved_s + 1e-9_f64;
    tracks.retain(|tr| tr.unobserved_s <= expire_limit);

    let mut high_indices: Vec<usize> = Vec::with_capacity(d_cnt);
    let mut low_indices: Vec<usize> = Vec::new();
    for i in 0..d_cnt {
        let s = det_scores[i] as f64;
        if s >= params.track_high_thresh {
            high_indices.push(i);
        } else if s >= params.track_low_thresh && s < params.track_high_thresh {
            low_indices.push(i);
        }
    }

    let all_tracks: Vec<usize> = (0..tracks.len()).collect();
    let (high_matches, rem_tracks, unmatched_high) = associate_subset(
        &tracks,
        &all_tracks,
        &high_indices,
        det_boxes,
        det_classes,
        params.match_thresh,
    )?;
    for (ti, di) in high_matches {
        let b = [
            det_boxes[di * 4],
            det_boxes[di * 4 + 1],
            det_boxes[di * 4 + 2],
            det_boxes[di * 4 + 3],
        ];
        update_track_state(&mut tracks[ti], b, det_scores[di], orig_indices[di]);
    }

    let (low_matches, _unmatched_after_low, _unmatched_low) = associate_subset(
        &tracks,
        &rem_tracks,
        &low_indices,
        det_boxes,
        det_classes,
        params.low_match_thresh,
    )?;
    for (ti, di) in low_matches {
        let b = [
            det_boxes[di * 4],
            det_boxes[di * 4 + 1],
            det_boxes[di * 4 + 2],
            det_boxes[di * 4 + 3],
        ];
        update_track_state(&mut tracks[ti], b, det_scores[di], orig_indices[di]);
    }

    let mut next_id = params.next_track_id;
    for di in unmatched_high {
        if (det_scores[di] as f64) < params.new_track_thresh {
            continue;
        }
        let b = [
            det_boxes[di * 4],
            det_boxes[di * 4 + 1],
            det_boxes[di * 4 + 2],
            det_boxes[di * 4 + 3],
        ];
        tracks.push(TrackState {
            track_id: next_id,
            bbox: b,
            obs_bbox: b,
            velocity: [0.0; 4],
            score: det_scores[di],
            class_id: det_classes[di],
            det_idx: orig_indices[di],
            unobserved_s: 0.0,
            hits: 1,
            is_activated: true,
        });
        next_id += 1;
    }

    let mut active_refs: Vec<&TrackState> = tracks.iter().filter(|t| t.is_activated).collect();
    active_refs.sort_by_key(|t| t.track_id);
    let active_count = active_refs.len();
    let mut active_rows = Vec::with_capacity(active_count * 8);
    for tr in active_refs {
        active_rows.extend_from_slice(&[
            tr.bbox[0],
            tr.bbox[1],
            tr.bbox[2],
            tr.bbox[3],
            tr.track_id as f32,
            tr.score,
            tr.class_id as f32,
            tr.det_idx as f32,
        ]);
    }

    Ok(ByteTrackStepOutput {
        active_rows,
        active_count,
        tracks,
        next_track_id: next_id,
    })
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

#[cfg(feature = "extension-module")]
#[allow(clippy::type_complexity)]
pub type ByteTrackerStepPyOut = (
    Py<PyAny>, // active_rows (K, 8) f32
    Py<PyAny>, // bboxes (T', 4) f32
    Py<PyAny>, // obs_bboxes (T', 4) f32
    Py<PyAny>, // velocities (T', 4) f32
    Py<PyAny>, // ids (T',) i64
    Py<PyAny>, // scores (T',) f32
    Py<PyAny>, // classes (T',) i32
    Py<PyAny>, // det_indices (T',) i32
    Py<PyAny>, // unobserved_s (T',) f64
    Py<PyAny>, // hits (T',) i64
    Py<PyAny>, // is_activated (T',) bool
    i64,       // next_track_id
);

#[cfg(feature = "extension-module")]
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn byte_tracker_step(
    py: Python<'_>,
    track_bboxes: &Bound<'_, PyAny>,
    track_obs_bboxes: &Bound<'_, PyAny>,
    track_velocities: &Bound<'_, PyAny>,
    track_ids: &Bound<'_, PyAny>,
    track_scores: &Bound<'_, PyAny>,
    track_classes: &Bound<'_, PyAny>,
    track_det_indices: &Bound<'_, PyAny>,
    track_unobserved_s: &Bound<'_, PyAny>,
    track_hits: &Bound<'_, PyAny>,
    det_boxes: &Bound<'_, PyAny>,
    det_scores: &Bound<'_, PyAny>,
    det_classes: &Bound<'_, PyAny>,
    orig_indices: &Bound<'_, PyAny>,
    dt: f64,
    camera_transform: Option<&Bound<'_, PyAny>>,
    next_track_id: i64,
    track_high_thresh: f64,
    track_low_thresh: f64,
    new_track_thresh: f64,
    match_thresh: f64,
    low_match_thresh: f64,
    max_unobserved_s: f64,
) -> PyResult<ByteTrackerStepPyOut> {
    let t_ids = read_i64_vec(&ensure_array(py, track_ids)?)?;
    let t_cnt = t_ids.len();

    let mut tracks = Vec::with_capacity(t_cnt);
    if t_cnt > 0 {
        let t_bb = read_f32_vec(&ensure_array(py, track_bboxes)?)?;
        let t_obs = read_f32_vec(&ensure_array(py, track_obs_bboxes)?)?;
        let t_vel = read_f32_vec(&ensure_array(py, track_velocities)?)?;
        let t_sc = read_f32_vec(&ensure_array(py, track_scores)?)?;
        let t_cls = read_i32_vec(&ensure_array(py, track_classes)?)?;
        let t_det = read_i32_vec(&ensure_array(py, track_det_indices)?)?;
        let t_unobs = read_f64_vec(&ensure_array(py, track_unobserved_s)?)?;
        let t_hits = read_i64_vec(&ensure_array(py, track_hits)?)?;
        if t_bb.len() < t_cnt * 4
            || t_obs.len() < t_cnt * 4
            || t_vel.len() < t_cnt * 4
            || t_sc.len() < t_cnt
            || t_cls.len() < t_cnt
            || t_det.len() < t_cnt
            || t_unobs.len() < t_cnt
            || t_hits.len() < t_cnt
        {
            return Err(PyValueError::new_err("inconsistent track state array lengths"));
        }
        for i in 0..t_cnt {
            let o = i * 4;
            tracks.push(TrackState {
                track_id: t_ids[i],
                bbox: [t_bb[o], t_bb[o + 1], t_bb[o + 2], t_bb[o + 3]],
                obs_bbox: [t_obs[o], t_obs[o + 1], t_obs[o + 2], t_obs[o + 3]],
                velocity: [t_vel[o], t_vel[o + 1], t_vel[o + 2], t_vel[o + 3]],
                score: t_sc[i],
                class_id: t_cls[i],
                det_idx: t_det[i],
                unobserved_s: t_unobs[i],
                hits: t_hits[i],
                is_activated: false,
            });
        }
    }

    let d_sc = read_f32_vec(&ensure_array(py, det_scores)?)?;
    let d_cls = read_i32_vec(&ensure_array(py, det_classes)?)?;
    let d_orig = read_i32_vec(&ensure_array(py, orig_indices)?)?;
    let d_bb = if d_sc.is_empty() {
        Vec::new()
    } else {
        read_f32_vec(&ensure_array(py, det_boxes)?)?
    };

    let cam_xf = match camera_transform {
        Some(obj) if !obj.is_none() => {
            let v = read_f32_vec(&ensure_array(py, obj)?)?;
            if v.len() < 6 {
                return Err(PyValueError::new_err("camera_transform must have 6 elements (2x3)"));
            }
            Some([v[0], v[1], v[2], v[3], v[4], v[5]])
        }
        _ => None,
    };

    let out = byte_tracker_step_core(
        tracks,
        &d_bb,
        &d_sc,
        &d_cls,
        &d_orig,
        ByteTrackParams {
            dt,
            camera_transform: cam_xf,
            next_track_id,
            track_high_thresh,
            track_low_thresh,
            new_track_thresh,
            match_thresh,
            low_match_thresh,
            max_unobserved_s,
        },
    )
    .map_err(PyValueError::new_err)?;

    let n = out.tracks.len();
    let mut bboxes = Vec::with_capacity(n * 4);
    let mut obs_bboxes = Vec::with_capacity(n * 4);
    let mut velocities = Vec::with_capacity(n * 4);
    let mut ids = Vec::with_capacity(n);
    let mut scores = Vec::with_capacity(n);
    let mut classes = Vec::with_capacity(n);
    let mut det_indices = Vec::with_capacity(n);
    let mut unobserved_s = Vec::with_capacity(n);
    let mut hits = Vec::with_capacity(n);
    let mut is_activated = Vec::with_capacity(n);

    for tr in &out.tracks {
        bboxes.extend_from_slice(&tr.bbox);
        obs_bboxes.extend_from_slice(&tr.obs_bbox);
        velocities.extend_from_slice(&tr.velocity);
        ids.push(tr.track_id);
        scores.push(tr.score);
        classes.push(tr.class_id);
        det_indices.push(tr.det_idx);
        unobserved_s.push(tr.unobserved_s);
        hits.push(tr.hits);
        is_activated.push(tr.is_activated);
    }

    Ok((
        make_f32_array2(py, out.active_count, 8, &out.active_rows)?,
        make_f32_array2(py, n, 4, &bboxes)?,
        make_f32_array2(py, n, 4, &obs_bboxes)?,
        make_f32_array2(py, n, 4, &velocities)?,
        make_i64_array1(py, &ids)?,
        make_f32_array1(py, &scores)?,
        make_i32_array1(py, &classes)?,
        make_i32_array1(py, &det_indices)?,
        make_f64_array1(py, &unobserved_s)?,
        make_i64_array1(py, &hits)?,
        make_bool_array1(py, &is_activated)?,
        out.next_track_id,
    ))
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

    fn default_params(dt: f64, next_id: i64) -> ByteTrackParams {
        ByteTrackParams {
            dt,
            camera_transform: None,
            next_track_id: next_id,
            track_high_thresh: 0.5,
            track_low_thresh: 0.1,
            new_track_thresh: 0.5,
            match_thresh: 0.8,
            low_match_thresh: 0.5,
            max_unobserved_s: 1.0,
        }
    }

    #[test]
    fn byte_tracker_step_recovers_low_conf_and_blocks_low_spawn() {
        // Low-confidence detection alone cannot spawn a new track.
        let r0 = byte_tracker_step_core(
            Vec::new(),
            &[10.0, 10.0, 50.0, 110.0],
            &[0.2],
            &[0],
            &[0],
            default_params(1.0 / 30.0, 1),
        )
        .unwrap();
        assert_eq!(r0.active_count, 0);
        assert!(r0.tracks.is_empty());

        // High-confidence spawns track 1; low-confidence next frame recovers track 1.
        let r1 = byte_tracker_step_core(
            Vec::new(),
            &[10.0, 10.0, 50.0, 110.0],
            &[0.9],
            &[0],
            &[0],
            default_params(1.0 / 30.0, 1),
        )
        .unwrap();
        assert_eq!(r1.active_count, 1);
        assert_eq!(r1.active_rows[4], 1.0);

        let r2 = byte_tracker_step_core(
            r1.tracks,
            &[12.0, 10.0, 52.0, 110.0],
            &[0.2],
            &[0],
            &[0],
            default_params(1.0 / 30.0, r1.next_track_id),
        )
        .unwrap();
        assert_eq!(r2.active_count, 1);
        assert_eq!(r2.active_rows[4], 1.0);
        assert_eq!(r2.tracks[0].hits, 2);
        assert!(r2.tracks[0].velocity[0] > 0.0);
    }

    #[test]
    fn byte_tracker_step_predicts_motion_across_gap_and_expires_after_buffer() {
        let mut tracks = Vec::new();
        let mut next_id = 1;
        for step in 0..8 {
            let left = 100.0 + 10.0 * (step as f32);
            let out = byte_tracker_step_core(
                tracks,
                &[left, 10.0, left + 40.0, 110.0],
                &[0.9],
                &[0],
                &[0],
                default_params(0.1, next_id),
            )
            .unwrap();
            assert_eq!(out.active_rows[4], 1.0);
            tracks = out.tracks;
            next_id = out.next_track_id;
        }
        // 0.6s gap with 100 px/s velocity -> predicted left ~ 230
        let jumped = byte_tracker_step_core(
            tracks,
            &[230.0, 10.0, 270.0, 110.0],
            &[0.9],
            &[0],
            &[0],
            default_params(0.6, next_id),
        )
        .unwrap();
        assert_eq!(jumped.active_count, 1);
        assert_eq!(jumped.active_rows[4], 1.0);

        // Direct > 1.0s jump without an empty frame must expire before re-association too.
        let direct_jump = byte_tracker_step_core(
            jumped.tracks.clone(),
            &[230.0, 10.0, 270.0, 110.0],
            &[0.9],
            &[0],
            &[0],
            default_params(1.6, jumped.next_track_id),
        )
        .unwrap();
        assert_eq!(direct_jump.active_count, 1);
        assert_ne!(direct_jump.active_rows[4], 1.0);

        // 1.5s unobserved > 1.0s buffer -> expires
        let expired = byte_tracker_step_core(
            jumped.tracks,
            &[],
            &[],
            &[],
            &[],
            default_params(1.5, jumped.next_track_id),
        )
        .unwrap();
        assert!(expired.tracks.is_empty());
        assert_eq!(expired.active_count, 0);
    }

    #[test]
    fn byte_tracker_step_applies_camera_motion_transform() {
        let r1 = byte_tracker_step_core(
            Vec::new(),
            &[300.0, 60.0, 340.0, 200.0],
            &[0.9],
            &[0],
            &[0],
            default_params(1.0 / 30.0, 1),
        )
        .unwrap();
        let mut params = default_params(1.0 / 30.0, r1.next_track_id);
        params.camera_transform = Some([1.0, 0.0, -60.0, 0.0, 1.0, 0.0]);
        let r2 = byte_tracker_step_core(
            r1.tracks,
            &[240.0, 60.0, 280.0, 200.0],
            &[0.9],
            &[0],
            &[0],
            params,
        )
        .unwrap();
        assert_eq!(r2.active_count, 1);
        assert_eq!(r2.active_rows[4], 1.0);
        // Zero relative velocity since camera shift accounted for the whole displacement.
        assert!(r2.tracks[0].velocity[0].abs() < 1e-5);
    }
}
