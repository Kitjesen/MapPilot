//! 3D object tracking kernels: point-cloud geometric similarity and Hungarian 3D assignment.

use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

#[cfg(feature = "extension-module")]
use pyo3::prelude::*;

#[cfg(feature = "extension-module")]
use crate::py_array::{ensure_array, read_f64_vec};

#[derive(Default)]
struct CellHasher(u64);

impl Hasher for CellHasher {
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

type CellMap<V> = HashMap<(i64, i64, i64), V, BuildHasherDefault<CellHasher>>;

/// 27-neighbor offsets ordered center -> 6 faces -> 12 edges -> 8 corners for fastest early exit.
const NEIGHBOR_OFFSETS_3D: [(i64, i64, i64); 27] = [
    (0, 0, 0),
    (-1, 0, 0), (1, 0, 0), (0, -1, 0), (0, 1, 0), (0, 0, -1), (0, 0, 1),
    (-1, -1, 0), (-1, 1, 0), (1, -1, 0), (1, 1, 0),
    (-1, 0, -1), (-1, 0, 1), (1, 0, -1), (1, 0, 1),
    (0, -1, -1), (0, -1, 1), (0, 1, -1), (0, 1, 1),
    (-1, -1, -1), (-1, -1, 1), (-1, 1, -1), (-1, 1, 1),
    (1, -1, -1), (1, -1, 1), (1, 1, -1), (1, 1, 1),
];

/// USS-Nav Eq. 1 geometric similarity: fraction of points in `cloud_a` within `tau` of `cloud_b`.
pub fn geometric_similarity_core(
    cloud_a: &[f64],
    stride_a: usize,
    cloud_b: &[f64],
    stride_b: usize,
    tau: f64,
) -> f64 {
    if stride_a < 3 || stride_b < 3 {
        return 0.0;
    }
    let na = cloud_a.len() / stride_a;
    let nb = cloud_b.len() / stride_b;
    if na == 0 || nb == 0 || tau.is_nan() || tau < 0.0 {
        return 0.0;
    }

    let tau_pad = if tau.is_finite() {
        let p = tau * (1.0 + 1e-9);
        p * p
    } else {
        f64::INFINITY
    };

    // Direct scan for small clouds, zero tau, infinite tau, or extreme coordinates.
    let can_hash = nb > 32
        && tau > 0.0
        && tau.is_finite()
        && cloud_b.chunks_exact(stride_b).take(nb).all(|p| {
            p[0].is_finite()
                && p[1].is_finite()
                && p[2].is_finite()
                && (p[0] / tau).abs() < 1e14
                && (p[1] / tau).abs() < 1e14
                && (p[2] / tau).abs() < 1e14
        });

    let mut matched = 0usize;
    if !can_hash {
        for i in 0..na {
            let a = &cloud_a[i * stride_a..i * stride_a + 3];
            let (ax, ay, az) = (a[0], a[1], a[2]);
            if !(ax.is_finite() && ay.is_finite() && az.is_finite()) {
                continue;
            }
            for j in 0..nb {
                let b = &cloud_b[j * stride_b..j * stride_b + 3];
                let dx = ax - b[0];
                let dy = ay - b[1];
                let dz = az - b[2];
                let d_sq = dx * dx + dy * dy + dz * dz;
                if d_sq <= tau_pad && d_sq.sqrt() <= tau {
                    matched += 1;
                    break;
                }
            }
        }
        return (matched as f64) / (na as f64);
    }

    let inv_tau = 1.0 / tau;
    let mut grid: CellMap<Vec<[f64; 3]>> =
        HashMap::with_capacity_and_hasher(nb, BuildHasherDefault::default());
    for j in 0..nb {
        let b = &cloud_b[j * stride_b..j * stride_b + 3];
        let key = (
            (b[0] * inv_tau).floor() as i64,
            (b[1] * inv_tau).floor() as i64,
            (b[2] * inv_tau).floor() as i64,
        );
        grid.entry(key).or_default().push([b[0], b[1], b[2]]);
    }

    for i in 0..na {
        let a = &cloud_a[i * stride_a..i * stride_a + 3];
        let (ax, ay, az) = (a[0], a[1], a[2]);
        if !(ax.is_finite() && ay.is_finite() && az.is_finite()) {
            continue;
        }
        let fx = ax * inv_tau;
        let fy = ay * inv_tau;
        let fz = az * inv_tau;
        if fx.abs() >= 1e14 || fy.abs() >= 1e14 || fz.abs() >= 1e14 {
            for j in 0..nb {
                let b = &cloud_b[j * stride_b..j * stride_b + 3];
                let dx = ax - b[0];
                let dy = ay - b[1];
                let dz = az - b[2];
                let d_sq = dx * dx + dy * dy + dz * dz;
                if d_sq <= tau_pad && d_sq.sqrt() <= tau {
                    matched += 1;
                    break;
                }
            }
            continue;
        }
        let cx = fx.floor() as i64;
        let cy = fy.floor() as i64;
        let cz = fz.floor() as i64;

        'probe: for &(ox, oy, oz) in &NEIGHBOR_OFFSETS_3D {
            if let Some(bucket) = grid.get(&(cx + ox, cy + oy, cz + oz)) {
                for p in bucket {
                    let dx = ax - p[0];
                    let dy = ay - p[1];
                    let dz = az - p[2];
                    let d_sq = dx * dx + dy * dy + dz * dz;
                    if d_sq <= tau_pad && d_sq.sqrt() <= tau {
                        matched += 1;
                        break 'probe;
                    }
                }
            }
        }
    }

    (matched as f64) / (na as f64)
}

/// Rectangular Jonker-Volgenant / Crouse (2016) LSAP matching SciPy `linear_sum_assignment`.
pub fn solve_rectangular_lsap(
    rows: usize,
    cols: usize,
    cost: &[f64],
) -> Result<Vec<(usize, usize)>, &'static str> {
    if rows == 0 || cols == 0 {
        return Ok(Vec::new());
    }
    if cost.len() < rows * cols || !cost[..rows * cols].iter().all(|v| v.is_finite()) {
        return Err("cost matrix is infeasible");
    }

    let transposed = rows > cols;
    let (nr, nc) = if transposed { (cols, rows) } else { (rows, cols) };

    let mut work: Vec<f64> = Vec::new();
    let mat: &[f64] = if transposed {
        work.resize(nr * nc, 0.0);
        for r in 0..rows {
            for c in 0..cols {
                work[c * rows + r] = cost[r * cols + c];
            }
        }
        &work
    } else {
        cost
    };

    let mut u = vec![0.0_f64; nr];
    let mut v = vec![0.0_f64; nc];
    let mut shortest_path_costs = vec![0.0_f64; nc];
    let mut path = vec![usize::MAX; nc];
    let mut col4row = vec![usize::MAX; nr];
    let mut row4col = vec![usize::MAX; nc];
    let mut sr = vec![false; nr];
    let mut sc = vec![false; nc];
    let mut remaining = vec![0usize; nc];

    for cur_row in 0..nr {
        let mut min_val = 0.0_f64;
        let mut num_remaining = nc;
        for it in 0..nc {
            remaining[it] = nc - it - 1;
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
            let row_off = i * nc;

            for it in 0..num_remaining {
                let j = remaining[it];
                let r = min_val + mat[row_off + j] - u[i] - v[j];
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
        for ii in 0..nr {
            if sr[ii] && ii != cur_row {
                u[ii] += min_val - shortest_path_costs[col4row[ii]];
            }
        }
        for jj in 0..nc {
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

    let mut pairs: Vec<(usize, usize)> = Vec::with_capacity(nr);
    if transposed {
        for (col, &row) in col4row.iter().enumerate() {
            pairs.push((row, col));
        }
        pairs.sort_unstable_by_key(|&(r, _)| r);
    } else {
        for (row, &col) in col4row.iter().enumerate() {
            pairs.push((row, col));
        }
    }
    Ok(pairs)
}

/// Global-optimal Hungarian 3D detection-to-track assignment matching `InstanceTracker._match_detections_hungarian`.
#[allow(clippy::too_many_arguments)]
pub fn match_detections_3d_core(
    det_positions: &[f64],
    det_features: &[f64],
    cand_positions: &[f64],
    cand_features: &[f64],
    n_det: usize,
    n_cand: usize,
    feat_dim: usize,
    merge_distance: f64,
    sem_weight: f64,
    geo_weight: f64,
    min_combined: f64,
) -> Vec<(i64, i64)> {
    const INVALID: f64 = 999.0;
    if n_det == 0 || n_cand == 0 {
        return Vec::new();
    }
    if det_positions.len() < n_det * 3 || cand_positions.len() < n_cand * 3 {
        return Vec::new();
    }

    // Pre-normalize feature vectors once so inner pair loop is a pure dot product.
    let mut det_unit = vec![0.0_f64; n_det * feat_dim];
    let mut det_has_norm = vec![false; n_det];
    let mut cand_unit = vec![0.0_f64; n_cand * feat_dim];
    let mut cand_has_norm = vec![false; n_cand];

    if feat_dim > 0
        && det_features.len() >= n_det * feat_dim
        && cand_features.len() >= n_cand * feat_dim
    {
        for i in 0..n_det {
            let src = &det_features[i * feat_dim..(i + 1) * feat_dim];
            let norm_sq: f64 = src.iter().map(|&v| v * v).sum();
            let norm = norm_sq.sqrt();
            if norm > 0.0 && norm.is_finite() {
                det_has_norm[i] = true;
                let inv = 1.0 / norm;
                let dst = &mut det_unit[i * feat_dim..(i + 1) * feat_dim];
                for k in 0..feat_dim {
                    dst[k] = src[k] * inv;
                }
            }
        }
        for j in 0..n_cand {
            let src = &cand_features[j * feat_dim..(j + 1) * feat_dim];
            let norm_sq: f64 = src.iter().map(|&v| v * v).sum();
            let norm = norm_sq.sqrt();
            if norm > 0.0 && norm.is_finite() {
                cand_has_norm[j] = true;
                let inv = 1.0 / norm;
                let dst = &mut cand_unit[j * feat_dim..(j + 1) * feat_dim];
                for k in 0..feat_dim {
                    dst[k] = src[k] * inv;
                }
            }
        }
    }

    let mut cost = vec![INVALID; n_det * n_cand];
    for i in 0..n_det {
        let dp = &det_positions[i * 3..i * 3 + 3];
        let df = if det_has_norm[i] {
            Some(&det_unit[i * feat_dim..(i + 1) * feat_dim])
        } else {
            None
        };
        let row_off = i * n_cand;

        for j in 0..n_cand {
            let cp = &cand_positions[j * 3..j * 3 + 3];
            let dx = cp[0] - dp[0];
            let dy = cp[1] - dp[1];
            let dz = cp[2] - dp[2];
            let dist = (dx * dx + dy * dy + dz * dz).sqrt();

            let omega_sem = if let Some(d_vec) = df {
                if cand_has_norm[j] {
                    let c_vec = &cand_unit[j * feat_dim..(j + 1) * feat_dim];
                    let mut dot = 0.0_f64;
                    for k in 0..feat_dim {
                        dot += d_vec[k] * c_vec[k];
                    }
                    dot
                } else {
                    0.0
                }
            } else {
                0.0
            };

            let omega_geo = if dist < merge_distance && merge_distance > 0.0 {
                1.0 - dist / merge_distance
            } else {
                0.0
            };

            let combined = sem_weight * omega_sem + geo_weight * omega_geo;
            if combined > min_combined && combined.is_finite() {
                cost[row_off + j] = -combined;
            }
        }
    }

    let Ok(pairs) = solve_rectangular_lsap(n_det, n_cand, &cost) else {
        return Vec::new();
    };

    let mut out = Vec::with_capacity(pairs.len());
    for (i, j) in pairs {
        if cost[i * n_cand + j] < INVALID {
            out.push((i as i64, j as i64));
        }
    }
    out
}

#[cfg(feature = "extension-module")]
#[pyfunction]
pub fn geometric_similarity(
    py: Python<'_>,
    cloud_a: &Bound<'_, PyAny>,
    cloud_b: &Bound<'_, PyAny>,
    tau: f64,
) -> PyResult<f64> {
    if cloud_a.is_none() || cloud_b.is_none() {
        return Ok(0.0);
    }
    let arr_a = ensure_array(py, cloud_a)?;
    let arr_b = ensure_array(py, cloud_b)?;

    let ndim_a: usize = arr_a.getattr("ndim")?.extract()?;
    let ndim_b: usize = arr_b.getattr("ndim")?.extract()?;
    if ndim_a != 2 || ndim_b != 2 {
        return Ok(0.0);
    }
    let shape_a: Vec<usize> = arr_a.getattr("shape")?.extract()?;
    let shape_b: Vec<usize> = arr_b.getattr("shape")?.extract()?;
    if shape_a[0] == 0 || shape_b[0] == 0 || shape_a[1] < 3 || shape_b[1] < 3 {
        return Ok(0.0);
    }

    let vals_a = read_f64_vec(&arr_a)?;
    let vals_b = read_f64_vec(&arr_b)?;
    Ok(geometric_similarity_core(
        &vals_a,
        shape_a[1],
        &vals_b,
        shape_b[1],
        tau,
    ))
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (det_positions, det_features, cand_positions, cand_features, merge_distance, sem_weight=0.6, geo_weight=0.4, min_combined=0.3))]
#[allow(clippy::too_many_arguments)]
pub fn match_detections_3d(
    py: Python<'_>,
    det_positions: &Bound<'_, PyAny>,
    det_features: &Bound<'_, PyAny>,
    cand_positions: &Bound<'_, PyAny>,
    cand_features: &Bound<'_, PyAny>,
    merge_distance: f64,
    sem_weight: f64,
    geo_weight: f64,
    min_combined: f64,
) -> PyResult<Vec<(i64, i64)>> {
    let dp_arr = ensure_array(py, det_positions)?;
    let cp_arr = ensure_array(py, cand_positions)?;
    let dp_ndim: usize = dp_arr.getattr("ndim")?.extract()?;
    let cp_ndim: usize = cp_arr.getattr("ndim")?.extract()?;
    if dp_ndim != 2 || cp_ndim != 2 {
        return Ok(Vec::new());
    }
    let dp_shape: Vec<usize> = dp_arr.getattr("shape")?.extract()?;
    let cp_shape: Vec<usize> = cp_arr.getattr("shape")?.extract()?;
    let n_det = dp_shape[0];
    let n_cand = cp_shape[0];
    if n_det == 0 || n_cand == 0 || dp_shape[1] < 3 || cp_shape[1] < 3 {
        return Ok(Vec::new());
    }

    let dp_raw = read_f64_vec(&dp_arr)?;
    let cp_raw = read_f64_vec(&cp_arr)?;
    let dp_xyz: Vec<f64> = if dp_shape[1] == 3 {
        dp_raw
    } else {
        dp_raw
            .chunks_exact(dp_shape[1])
            .take(n_det)
            .flat_map(|r| [r[0], r[1], r[2]])
            .collect()
    };
    let cp_xyz: Vec<f64> = if cp_shape[1] == 3 {
        cp_raw
    } else {
        cp_raw
            .chunks_exact(cp_shape[1])
            .take(n_cand)
            .flat_map(|r| [r[0], r[1], r[2]])
            .collect()
    };

    let (df_vals, cf_vals, feat_dim) = if det_features.is_none() || cand_features.is_none() {
        (Vec::new(), Vec::new(), 0usize)
    } else {
        let df_arr = ensure_array(py, det_features)?;
        let cf_arr = ensure_array(py, cand_features)?;
        let df_ndim: usize = df_arr.getattr("ndim")?.extract()?;
        let cf_ndim: usize = cf_arr.getattr("ndim")?.extract()?;
        if df_ndim == 2 && cf_ndim == 2 {
            let df_shape: Vec<usize> = df_arr.getattr("shape")?.extract()?;
            let cf_shape: Vec<usize> = cf_arr.getattr("shape")?.extract()?;
            if df_shape[0] == n_det
                && cf_shape[0] == n_cand
                && df_shape[1] == cf_shape[1]
                && df_shape[1] > 0
            {
                (read_f64_vec(&df_arr)?, read_f64_vec(&cf_arr)?, df_shape[1])
            } else {
                (Vec::new(), Vec::new(), 0usize)
            }
        } else {
            (Vec::new(), Vec::new(), 0usize)
        }
    };

    Ok(match_detections_3d_core(
        &dp_xyz,
        &df_vals,
        &cp_xyz,
        &cf_vals,
        n_det,
        n_cand,
        feat_dim,
        merge_distance,
        sem_weight,
        geo_weight,
        min_combined,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geometric_similarity_matches_brute_force_with_spatial_hash() {
        let mut cloud_b = Vec::new();
        for i in 0..80 {
            cloud_b.extend_from_slice(&[(i as f64) * 0.05, ((i % 7) as f64) * 0.05, 0.1]);
        }
        let cloud_a = [
            0.0, 0.0, 0.1, // exact hit
            0.05, 0.05, 0.14, // within 0.08
            10.0, 10.0, 10.0, // miss
            20.0, 0.0, 0.0, // miss
        ];
        let sim = geometric_similarity_core(&cloud_a, 3, &cloud_b, 3, 0.08);
        assert!((sim - 0.5).abs() < 1e-12);
    }

    #[test]
    fn rectangular_hungarian_matches_optimal_pairs() {
        let det_pos = [
            0.0, 0.0, 0.0, // near cand 0
            0.85, 0.0, 0.0, // near cand 1
            10.0, 0.0, 0.0, // far unmatched
        ];
        let cand_pos = [0.40, 0.0, 0.0, 0.90, 0.0, 0.0];
        let det_feat = [1.0, 0.0, 1.0, 0.0, 0.0, 1.0];
        let cand_feat = [1.0, 0.0, 1.0, 0.0];
        let pairs = match_detections_3d_core(
            &det_pos, &det_feat, &cand_pos, &cand_feat, 3, 2, 2, 1.0, 0.6, 0.4, 0.3,
        );
        assert_eq!(pairs, vec![(0, 0), (1, 1)]);
    }
}
