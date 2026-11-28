//! KG-augmented loopy belief propagation numeric step kernel (upward, downward, lateral).

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

#[cfg(feature = "extension-module")]
use pyo3::prelude::*;

#[cfg(feature = "extension-module")]
use crate::py_array::{ensure_array, read_f64_vec, read_i64_vec, read_u8_vec};

#[derive(Default)]
struct Cell2Hasher(u64);

impl Hasher for Cell2Hasher {
    #[inline]
    fn finish(&self) -> u64 {
        self.0
    }

    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        let mut h = self.0;
        for &b in bytes {
            h = h.wrapping_mul(0x9e37_79b9_7f4a_7c15).wrapping_add(b as u64);
        }
        self.0 = h;
    }

    #[inline]
    fn write_i64(&mut self, i: i64) {
        let mut x = (i as u64).wrapping_add(0x9e37_79b9_7f4a_7c15);
        x = (x ^ (x >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        self.0 = self.0.rotate_left(13) ^ x ^ (x >> 31);
    }
}

type Cell2Map<V> = HashMap<(i64, i64), V, BuildHasherDefault<Cell2Hasher>>;

pub type BpMessageTuple = (i64, i64, f64, f64, f64);

pub type BpStepOutput = (
    Vec<f64>,
    Vec<f64>,
    Vec<f64>,
    Vec<i8>,
    Vec<i64>,
    Vec<f64>,
    Vec<f64>,
    Vec<bool>,
    Vec<i64>,
    Vec<f64>,
    Vec<BpMessageTuple>,
);

/// Execute one numeric BP iteration (upward Object->Room, downward Room->Object, lateral sharing).
#[allow(clippy::too_many_arguments)]
pub fn propagate_beliefs_step_core(
    positions_2d: &[f64],
    label_ids: &[i64],
    detection_counts: &[i64],
    belief_alpha: &[f64],
    belief_beta: &[f64],
    kg_prior_alpha: &[f64],
    credibility: &[f64],
    region_offsets: &[i64],
    region_obj_indices: &[i64],
    expected_matrix: &[u8],
    n_room_types: usize,
    n_labels: usize,
    total_room_types: i64,
    obj_to_room_weight: f64,
    kg_prior_boost: f64,
    room_to_obj_weight: f64,
    kg_unexpected_penalty: f64,
    relation_near_threshold: f64,
    lateral_decay: f64,
    lateral_share: f64,
    do_upward: bool,
    do_downward: bool,
    do_lateral: bool,
) -> BpStepOutput {
    let n_obj = belief_alpha.len();
    let n_regions = region_offsets.len().saturating_sub(1);

    let mut out_alpha = belief_alpha.to_vec();
    let mut out_beta = belief_beta.to_vec();
    let mut out_kg_alpha = kg_prior_alpha.to_vec();
    let mut expected_state = vec![-1i8; n_obj];
    let mut source_region_idx = vec![-1i64; n_obj];

    let mut room_posteriors = vec![0.0_f64; n_regions * n_room_types];
    let mut room_log_posteriors = vec![0.0_f64; n_regions * n_room_types];
    let mut room_has_posterior = vec![false; n_regions];
    let mut room_best_type_idx = vec![-1i64; n_regions];
    let mut room_best_conf = vec![0.0_f64; n_regions];
    let mut messages: Vec<BpMessageTuple> = Vec::new();

    let matrix_valid = n_room_types > 0
        && n_labels > 0
        && expected_matrix.len() >= n_room_types * n_labels;

    // Phase 1: Upward (Object -> Room Type Posterior)
    if do_upward && matrix_valid && n_regions > 0 {
        let log_prior = -(total_room_types.max(1) as f64).ln();
        let log_08 = 0.8_f64.ln();
        let log_005 = 0.05_f64.ln();

        for r in 0..n_regions {
            let start = (region_offsets[r].max(0) as usize).min(region_obj_indices.len());
            let end = (region_offsets[r + 1].max(0) as usize).min(region_obj_indices.len());
            if start >= end {
                continue;
            }
            let slice = &region_obj_indices[start..end];
            let base = r * n_room_types;
            let mut max_log = f64::NEG_INFINITY;

            for t in 0..n_room_types {
                let row_off = t * n_labels;
                let mut log_likelihood = 0.0_f64;
                for &oi_raw in slice {
                    let oi = oi_raw as usize;
                    if oi < n_obj {
                        let lbl = label_ids[oi] as usize;
                        if lbl < n_labels && expected_matrix[row_off + lbl] != 0 {
                            log_likelihood += log_08;
                        } else {
                            log_likelihood += log_005;
                        }
                    }
                }
                let lp = log_prior + log_likelihood * obj_to_room_weight;
                room_log_posteriors[base + t] = lp;
                if lp > max_log {
                    max_log = lp;
                }
            }

            let mut total = 0.0_f64;
            for t in 0..n_room_types {
                let ev = (room_log_posteriors[base + t] - max_log).exp();
                room_posteriors[base + t] = ev;
                total += ev;
            }

            room_has_posterior[r] = true;
            if total > 0.0 {
                let mut best_t = 0usize;
                let mut best_p = -1.0_f64;
                for t in 0..n_room_types {
                    let p = room_posteriors[base + t] / total;
                    room_posteriors[base + t] = p;
                    if p > best_p {
                        best_p = p;
                        best_t = t;
                    }
                }
                room_best_type_idx[r] = best_t as i64;
                room_best_conf[r] = best_p;
            } else {
                for t in 0..n_room_types {
                    room_posteriors[base + t] = 0.0;
                }
            }
        }
    }

    // Phase 2: Downward (Room Posterior -> Object KG Prior Injection)
    if do_downward && do_upward && matrix_valid && n_regions > 0 {
        for r in 0..n_regions {
            if !room_has_posterior[r]
                || room_best_type_idx[r] < 0
                || room_best_conf[r] < 0.1
            {
                continue;
            }
            let start = (region_offsets[r].max(0) as usize).min(region_obj_indices.len());
            let end = (region_offsets[r + 1].max(0) as usize).min(region_obj_indices.len());
            let base = r * n_room_types;

            for &oi_raw in &region_obj_indices[start..end] {
                let oi = oi_raw as usize;
                if oi >= n_obj {
                    continue;
                }
                let lbl = label_ids[oi] as usize;
                let mut p_expected = 0.0_f64;
                if lbl < n_labels {
                    for t in 0..n_room_types {
                        if expected_matrix[t * n_labels + lbl] != 0 {
                            p_expected += room_posteriors[base + t];
                        }
                    }
                }

                if p_expected > 0.3 {
                    let delta_a = kg_prior_boost * p_expected * room_to_obj_weight;
                    out_kg_alpha[oi] += delta_a;
                    out_alpha[oi] += delta_a;
                    expected_state[oi] = 1;
                    source_region_idx[oi] = r as i64;
                    messages.push((r as i64, oi as i64, delta_a, 0.0, p_expected));
                } else if p_expected < 0.1 && detection_counts[oi] <= 2 {
                    let delta_b = kg_unexpected_penalty * (1.0 - p_expected);
                    out_beta[oi] += delta_b;
                    expected_state[oi] = 0;
                    messages.push((r as i64, oi as i64, 0.0, delta_b, 1.0 - p_expected));
                }
            }
        }
    }

    // Phase 3: Lateral (Spatial Neighbor Belief Sharing)
    if do_lateral && n_obj >= 2 && positions_2d.len() >= n_obj * 2 && credibility.len() >= n_obj {
        let denom = (lateral_decay * relation_near_threshold).max(0.1);
        let r_sq_pad = if relation_near_threshold > 0.0 && relation_near_threshold.is_finite() {
            let p = relation_near_threshold * (1.0 + 1e-9);
            p * p
        } else {
            0.0
        };

        let mut apply_pair = |i: usize, j: usize, dist: f64| {
            let decay = (-dist / denom).exp();
            let c1 = credibility[i];
            let c2 = credibility[j];
            if c2 > c1 + 0.1 {
                let delta = lateral_share * decay * (c2 - 0.5);
                if delta > 0.0 {
                    out_alpha[i] += delta;
                }
            } else if c1 > c2 + 0.1 {
                let delta = lateral_share * decay * (c1 - 0.5);
                if delta > 0.0 {
                    out_alpha[j] += delta;
                }
            }
        };

        let can_hash = n_obj > 30
            && relation_near_threshold > 0.0
            && relation_near_threshold.is_finite()
            && positions_2d[..n_obj * 2]
                .iter()
                .all(|&v| v.is_finite() && (v / relation_near_threshold).abs() < 1e14);

        if can_hash {
            let inv_r = 1.0 / relation_near_threshold;
            let mut buckets: Cell2Map<Vec<usize>> =
                HashMap::with_capacity_and_hasher(n_obj, BuildHasherDefault::default());
            let mut cell_of = Vec::with_capacity(n_obj);
            for i in 0..n_obj {
                let key = (
                    (positions_2d[i * 2] * inv_r).floor() as i64,
                    (positions_2d[i * 2 + 1] * inv_r).floor() as i64,
                );
                buckets.entry(key).or_default().push(i);
                cell_of.push(key);
            }
            let mut neighbors = Vec::with_capacity(32);
            for i in 0..n_obj {
                let (cx, cy) = cell_of[i];
                let x1 = positions_2d[i * 2];
                let y1 = positions_2d[i * 2 + 1];
                neighbors.clear();
                for ox in -1..=1 {
                    for oy in -1..=1 {
                        if let Some(bucket) = buckets.get(&(cx + ox, cy + oy)) {
                            for &j in bucket {
                                if j > i {
                                    neighbors.push(j);
                                }
                            }
                        }
                    }
                }
                neighbors.sort_unstable();
                for &j in &neighbors {
                    let dx = x1 - positions_2d[j * 2];
                    let dy = y1 - positions_2d[j * 2 + 1];
                    let d_sq = dx * dx + dy * dy;
                    if d_sq <= r_sq_pad {
                        let dist = d_sq.sqrt();
                        if dist < relation_near_threshold {
                            apply_pair(i, j, dist);
                        }
                    }
                }
            }
        } else {
            for i in 0..n_obj {
                let x1 = positions_2d[i * 2];
                let y1 = positions_2d[i * 2 + 1];
                for j in (i + 1)..n_obj {
                    let dx = x1 - positions_2d[j * 2];
                    let dy = y1 - positions_2d[j * 2 + 1];
                    let dist = (dx * dx + dy * dy).sqrt();
                    if dist < relation_near_threshold {
                        apply_pair(i, j, dist);
                    }
                }
            }
        }
    }

    (
        out_alpha,
        out_beta,
        out_kg_alpha,
        expected_state,
        source_region_idx,
        room_posteriors,
        room_log_posteriors,
        room_has_posterior,
        room_best_type_idx,
        room_best_conf,
        messages,
    )
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (
    positions_2d,
    label_ids,
    detection_counts,
    belief_alpha,
    belief_beta,
    kg_prior_alpha,
    credibility,
    region_offsets,
    region_obj_indices,
    expected_matrix,
    total_room_types,
    obj_to_room_weight=0.8,
    kg_prior_boost=1.5,
    room_to_obj_weight=0.6,
    kg_unexpected_penalty=0.3,
    relation_near_threshold=1.5,
    lateral_decay=0.7,
    lateral_share=0.1,
    do_upward=true,
    do_downward=true,
    do_lateral=true
))]
#[allow(clippy::too_many_arguments)]
pub fn propagate_beliefs_step(
    py: Python<'_>,
    positions_2d: &Bound<'_, PyAny>,
    label_ids: &Bound<'_, PyAny>,
    detection_counts: &Bound<'_, PyAny>,
    belief_alpha: &Bound<'_, PyAny>,
    belief_beta: &Bound<'_, PyAny>,
    kg_prior_alpha: &Bound<'_, PyAny>,
    credibility: &Bound<'_, PyAny>,
    region_offsets: &Bound<'_, PyAny>,
    region_obj_indices: &Bound<'_, PyAny>,
    expected_matrix: &Bound<'_, PyAny>,
    total_room_types: i64,
    obj_to_room_weight: f64,
    kg_prior_boost: f64,
    room_to_obj_weight: f64,
    kg_unexpected_penalty: f64,
    relation_near_threshold: f64,
    lateral_decay: f64,
    lateral_share: f64,
    do_upward: bool,
    do_downward: bool,
    do_lateral: bool,
) -> PyResult<BpStepOutput> {
    let pos_arr = ensure_array(py, positions_2d)?;
    let lbl_arr = ensure_array(py, label_ids)?;
    let det_arr = ensure_array(py, detection_counts)?;
    let alpha_arr = ensure_array(py, belief_alpha)?;
    let beta_arr = ensure_array(py, belief_beta)?;
    let kg_arr = ensure_array(py, kg_prior_alpha)?;
    let cred_arr = ensure_array(py, credibility)?;
    let off_arr = ensure_array(py, region_offsets)?;
    let idx_arr = ensure_array(py, region_obj_indices)?;

    let pos_vals = read_f64_vec(&pos_arr)?;
    let lbl_vals = read_i64_vec(&lbl_arr)?;
    let det_vals = read_i64_vec(&det_arr)?;
    let alpha_vals = read_f64_vec(&alpha_arr)?;
    let beta_vals = read_f64_vec(&beta_arr)?;
    let kg_vals = read_f64_vec(&kg_arr)?;
    let cred_vals = read_f64_vec(&cred_arr)?;
    let off_vals = read_i64_vec(&off_arr)?;
    let idx_vals = read_i64_vec(&idx_arr)?;

    let (mat_vals, n_room_types, n_labels) = if expected_matrix.is_none() {
        (Vec::new(), 0usize, 0usize)
    } else {
        let mat_arr = ensure_array(py, expected_matrix)?;
        let mat_shape: Vec<usize> = mat_arr.getattr("shape")?.extract()?;
        if mat_shape.len() == 2 && mat_shape[0] > 0 && mat_shape[1] > 0 {
            (read_u8_vec(&mat_arr)?, mat_shape[0], mat_shape[1])
        } else {
            (Vec::new(), 0usize, 0usize)
        }
    };

    Ok(propagate_beliefs_step_core(
        &pos_vals,
        &lbl_vals,
        &det_vals,
        &alpha_vals,
        &beta_vals,
        &kg_vals,
        &cred_vals,
        &off_vals,
        &idx_vals,
        &mat_vals,
        n_room_types,
        n_labels,
        total_room_types,
        obj_to_room_weight,
        kg_prior_boost,
        room_to_obj_weight,
        kg_unexpected_penalty,
        relation_near_threshold,
        lateral_decay,
        lateral_share,
        do_upward,
        do_downward,
        do_lateral,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn upward_downward_and_lateral_update_beliefs() {
        // 2 objects in 1 region: label 0 expected in room type 0, label 1 unexpected in both.
        let pos = [0.0, 0.0, 0.5, 0.0];
        let labels = [0, 1];
        let dets = [3, 1];
        let alpha = [2.0, 1.5];
        let beta = [1.0, 1.0];
        let kg_a = [0.0, 0.0];
        let cred = [0.85, 0.4];
        let offsets = [0, 2];
        let obj_idx = [0, 1];
        // 2 room types x 2 labels: rt0 expects lbl0; rt1 expects nothing (none of observed)
        let expected = [1u8, 0, 0, 0];

        let res = propagate_beliefs_step_core(
            &pos, &labels, &dets, &alpha, &beta, &kg_a, &cred, &offsets, &obj_idx, &expected, 2, 2,
            2, 0.8, 1.5, 0.6, 0.3, 1.5, 0.7, 0.1, true, true, true,
        );
        // Room type 0 should dominate posterior
        assert_eq!(res.8[0], 0);
        assert!(res.9[0] > 0.8);
        // Object 0 gets KG alpha boost; Object 1 gets beta penalty and lateral alpha boost from Object 0
        assert!(res.0[0] > 2.0);
        assert!(res.2[0] > 0.0);
        assert_eq!(res.3[0], 1);
        assert!(res.1[1] > 1.0);
        assert!(res.0[1] > 1.5);
        assert_eq!(res.3[1], 0);
        assert_eq!(res.10.len(), 2);
    }
}
