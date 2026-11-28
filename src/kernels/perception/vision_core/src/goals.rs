//! Target belief expected-utility selection kernel for `decision.goals.resolver`.

#[cfg(feature = "extension-module")]
use pyo3::prelude::*;

#[cfg(feature = "extension-module")]
use crate::py_array::{ensure_array, read_f64_vec, read_i64_vec};

/// Select the index maximizing `beta * posterior - nav_cost / 10.0 + rho * info_gain`.
#[allow(clippy::too_many_arguments)]
pub fn select_next_target_index_core(
    positions: &[f64],
    dim: usize,
    object_ids: &[i64],
    posteriors: &[f64],
    robot_xy: Option<[f64; 2]>,
    beta: f64,
    rho: f64,
    info_radius: f64,
    info_bonus: f64,
) -> Option<i64> {
    let n = object_ids.len().min(posteriors.len());
    if n == 0 || dim < 2 || positions.len() < n * dim {
        return None;
    }

    let r_sq_loose = if info_radius > 0.0 && info_radius.is_finite() {
        let r_pad = info_radius * (1.0 + 1e-9);
        r_pad * r_pad
    } else {
        0.0
    };

    let mut best_idx: Option<usize> = None;
    let mut best_utility = f64::NEG_INFINITY;

    for i in 0..n {
        let pi = &positions[i * dim..(i + 1) * dim];
        let nav_cost = match robot_xy {
            Some([rx, ry]) => {
                let dx = pi[0] - rx;
                let dy = pi[1] - ry;
                (dx * dx + dy * dy).sqrt()
            }
            None => 0.0,
        };

        let mut info_gain = 0.0_f64;
        if info_radius > 0.0 {
            let oid_i = object_ids[i];
            for j in 0..n {
                if object_ids[j] == oid_i {
                    continue;
                }
                let pj = &positions[j * dim..(j + 1) * dim];
                let mut d_sq = 0.0_f64;
                for k in 0..dim {
                    let diff = pi[k] - pj[k];
                    d_sq += diff * diff;
                }
                if (info_radius.is_infinite() || d_sq <= r_sq_loose) && d_sq.sqrt() < info_radius {
                    info_gain += info_bonus;
                }
            }
        }

        let utility = beta * posteriors[i] - nav_cost / 10.0 + rho * info_gain;
        if utility > best_utility {
            best_utility = utility;
            best_idx = Some(i);
        }
    }

    best_idx.map(|idx| idx as i64)
}

#[cfg(feature = "extension-module")]
#[pyfunction]
#[pyo3(signature = (positions, object_ids, posteriors, robot_xy=None, beta=0.5, rho=0.2, info_radius=3.0, info_bonus=0.3))]
#[allow(clippy::too_many_arguments)]
pub fn select_next_target_index(
    py: Python<'_>,
    positions: &Bound<'_, PyAny>,
    object_ids: &Bound<'_, PyAny>,
    posteriors: &Bound<'_, PyAny>,
    robot_xy: Option<&Bound<'_, PyAny>>,
    beta: f64,
    rho: f64,
    info_radius: f64,
    info_bonus: f64,
) -> PyResult<Option<i64>> {
    let pos_arr = ensure_array(py, positions)?;
    let oid_arr = ensure_array(py, object_ids)?;
    let post_arr = ensure_array(py, posteriors)?;

    let pos_ndim: usize = pos_arr.getattr("ndim")?.extract()?;
    if pos_ndim != 2 {
        return Ok(None);
    }
    let pos_shape: Vec<usize> = pos_arr.getattr("shape")?.extract()?;
    let n = pos_shape[0];
    let dim = pos_shape[1];
    if n == 0 || dim < 2 {
        return Ok(None);
    }

    let pos_vals = read_f64_vec(&pos_arr)?;
    let oid_vals = read_i64_vec(&oid_arr)?;
    let post_vals = read_f64_vec(&post_arr)?;

    let robot = match robot_xy {
        Some(obj) if !obj.is_none() => {
            let r_arr = ensure_array(py, obj)?;
            let r_vals = read_f64_vec(&r_arr)?;
            if r_vals.len() >= 2 {
                Some([r_vals[0], r_vals[1]])
            } else {
                None
            }
        }
        _ => None,
    };

    Ok(select_next_target_index_core(
        &pos_vals,
        dim,
        &oid_vals,
        &post_vals,
        robot,
        beta,
        rho,
        info_radius,
        info_bonus,
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn prefers_high_posterior_and_clustered_information_gain() {
        let pos = [
            0.0, 0.0, 0.0, // close to robot and to target 1
            1.0, 0.0, 0.0, // close to target 0
            20.0, 0.0, 0.0, // far away
        ];
        let oids = [10, 11, 12];
        let posts = [0.45, 0.40, 0.50];
        let idx = select_next_target_index_core(
            &pos,
            3,
            &oids,
            &posts,
            Some([0.0, 0.0]),
            0.5,
            0.2,
            3.0,
            0.3,
        );
        assert_eq!(idx, Some(0));
    }

    #[test]
    fn skips_same_object_id_in_info_gain_and_handles_empty() {
        assert_eq!(
            select_next_target_index_core(&[], 3, &[], &[], None, 0.5, 0.2, 3.0, 0.3),
            None
        );
        // Duplicate object_id does not self-boost info_gain; higher posterior wins.
        let pos = [0.0, 0.0, 0.0, 0.1, 0.0, 0.0];
        let oids = [5, 5];
        let posts = [0.2, 0.8];
        let idx = select_next_target_index_core(&pos, 3, &oids, &posts, None, 0.5, 0.2, 3.0, 0.3);
        assert_eq!(idx, Some(1));
    }
}
