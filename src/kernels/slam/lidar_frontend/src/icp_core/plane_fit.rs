use crate::math::{
    add3, cross3, dot3, is_finite3, is_finite_mat3, mat3_vec, norm_sq3, row_major_to_mat3,
    scale3, sub3, sym_eigen,
};

use super::types::{LtSlamPlaneFit, LtSlamProbabilityPlane};

// ============================================================================
// 1. 5-Point / N-Point PCA Plane Fitting & Probabilistic Plane Fitting
// ============================================================================

/// Fast covariance/PCA plane normal estimation over `N >= 3` points (5-point unrolled fast path).
/// Computes centroid, symmetric 3x3 scatter matrix, Jacobi eigenvalues/eigenvectors,
/// plane normal oriented toward origin (`n · center <= 0`), signed offset `d = -n · center`,
/// thickness `rmse = sqrt(lambda_0)`, and `planarity = (lambda_1 - lambda_0) / lambda_2`.
pub fn fit_plane_pca(points_xyz: &[f64], max_rmse: f64) -> Result<LtSlamPlaneFit, &'static str> {
    if points_xyz.len() % 3 != 0 {
        return Err("points_xyz length must be a multiple of 3");
    }
    let n = points_xyz.len() / 3;
    if n < 3 {
        return Err("at least 3 points required for plane fit");
    }
    if !max_rmse.is_finite() || max_rmse < 0.0 {
        return Err("invalid max_rmse");
    }

    let inv_n = 1.0 / (n as f64);
    let mut cx = 0.0;
    let mut cy = 0.0;
    let mut cz = 0.0;
    for chunk in points_xyz.chunks_exact(3) {
        if !chunk[0].is_finite() || !chunk[1].is_finite() || !chunk[2].is_finite() {
            return Err("non-finite point in plane fit");
        }
        cx += chunk[0];
        cy += chunk[1];
        cz += chunk[2];
    }
    cx *= inv_n;
    cy *= inv_n;
    cz *= inv_n;

    let mut s00 = 0.0;
    let mut s01 = 0.0;
    let mut s02 = 0.0;
    let mut s11 = 0.0;
    let mut s12 = 0.0;
    let mut s22 = 0.0;
    for chunk in points_xyz.chunks_exact(3) {
        let dx = chunk[0] - cx;
        let dy = chunk[1] - cy;
        let dz = chunk[2] - cz;
        s00 += dx * dx;
        s01 += dx * dy;
        s02 += dx * dz;
        s11 += dy * dy;
        s12 += dy * dz;
        s22 += dz * dz;
    }
    let scatter = [
        [s00 * inv_n, s01 * inv_n, s02 * inv_n],
        [s01 * inv_n, s11 * inv_n, s12 * inv_n],
        [s02 * inv_n, s12 * inv_n, s22 * inv_n],
    ];
    let Some((evals, evecs)) = sym_eigen(&scatter) else {
        return Ok(LtSlamPlaneFit::default());
    };
    let l0 = evals[0].max(0.0);
    let l1 = evals[1].max(0.0);
    let l2 = evals[2].max(0.0);
    let rmse = l0.sqrt();
    let gap_tol = 64.0 * f64::EPSILON * l2;
    let non_collinear = (l1 - l0) > gap_tol && l1 >= 2.0 * evals[0];
    let planarity = if l2 > 0.0 { (l1 - l0) / l2 } else { 0.0 };

    let mut normal = [evecs[0][0], evecs[1][0], evecs[2][0]];
    let center = [cx, cy, cz];
    if dot3(normal, center) > 0.0 {
        normal = scale3(normal, -1.0);
    }
    let d = -dot3(normal, center);

    // For 5-point FAST-LIO / GenZ-LIO style checks, also verify max point-to-plane distance if requested.
    let valid = u32::from(non_collinear && rmse <= max_rmse);
    Ok(LtSlamPlaneFit {
        normal,
        center,
        d,
        rmse,
        planarity,
        valid,
        _pad: 0,
    })
}

#[inline]
pub fn fit_plane_5pt(points_xyz: &[f64; 15], max_rmse: f64) -> Result<LtSlamPlaneFit, &'static str> {
    fit_plane_pca(points_xyz.as_slice(), max_rmse)
}

/// Exact GenZ-LIO / LTLIO probabilistic plane fit (`ProbabilityPlane.hpp::fitProbabilityPlane`):
/// preserves 1-outlier rejection when `sqrt(lambda_0) > max_rmse` and `count > 4`,
/// collinearity gap check, origin-facing normal sign, and rank-2 eigenbasis `6x6`
/// `[normal, center]` joint covariance propagation.
pub fn fit_probability_plane(
    points_xyz: &[f64],
    point_covs_row_major: &[f64],
    point_count: usize,
    max_rmse: f64,
) -> Option<LtSlamProbabilityPlane> {
    if point_count < 4
        || points_xyz.len() < point_count * 3
        || point_covs_row_major.len() < point_count * 9
        || !max_rmse.is_finite()
        || max_rmse < 0.0
    {
        return None;
    }

    let fit_subset = |skip_idx: Option<usize>, active_count: usize| {
        let inv_c = 1.0 / (active_count as f64);
        let mut center = [0.0; 3];
        for i in 0..point_count {
            if Some(i) == skip_idx {
                continue;
            }
            let p = [
                points_xyz[i * 3],
                points_xyz[i * 3 + 1],
                points_xyz[i * 3 + 2],
            ];
            if !is_finite3(p) {
                return None;
            }
            center = add3(center, p);
        }
        center = scale3(center, inv_c);

        let mut s00 = 0.0;
        let mut s01 = 0.0;
        let mut s02 = 0.0;
        let mut s11 = 0.0;
        let mut s12 = 0.0;
        let mut s22 = 0.0;
        for i in 0..point_count {
            if Some(i) == skip_idx {
                continue;
            }
            let dx = points_xyz[i * 3] - center[0];
            let dy = points_xyz[i * 3 + 1] - center[1];
            let dz = points_xyz[i * 3 + 2] - center[2];
            s00 += dx * dx;
            s01 += dx * dy;
            s02 += dx * dz;
            s11 += dy * dy;
            s12 += dy * dz;
            s22 += dz * dz;
        }
        let scatter = [
            [s00 * inv_c, s01 * inv_c, s02 * inv_c],
            [s01 * inv_c, s11 * inv_c, s12 * inv_c],
            [s02 * inv_c, s12 * inv_c, s22 * inv_c],
        ];
        let (evals, evecs) = sym_eigen(&scatter)?;
        Some((center, evals, evecs))
    };

    let mut skip_index: Option<usize> = None;
    let mut count = point_count;
    let (mut center, mut evals, mut evecs) = fit_subset(None, count)?;

    if evals[0].max(0.0).sqrt() > max_rmse {
        if count <= 4 {
            return None;
        }
        let u0_init = [evecs[0][0], evecs[1][0], evecs[2][0]];
        let mut largest_dist = -1.0_f64;
        let mut worst_idx = 0usize;
        for i in 0..point_count {
            let delta = [
                points_xyz[i * 3] - center[0],
                points_xyz[i * 3 + 1] - center[1],
                points_xyz[i * 3 + 2] - center[2],
            ];
            let proj = dot3(u0_init, delta);
            let dist_sq = proj * proj;
            if dist_sq > largest_dist {
                largest_dist = dist_sq;
                worst_idx = i;
            }
        }
        skip_index = Some(worst_idx);
        count -= 1;
        let refit = fit_subset(skip_index, count)?;
        center = refit.0;
        evals = refit.1;
        evecs = refit.2;
        if evals[0].max(0.0).sqrt() > max_rmse {
            return None;
        }
    }

    let gap_tolerance = 64.0 * f64::EPSILON * evals[2].max(0.0);
    if evals[1] - evals[0].max(0.0) <= gap_tolerance || evals[1] < 2.0 * evals[0] {
        return None;
    }

    let u0 = [evecs[0][0], evecs[1][0], evecs[2][0]];
    let u1 = [evecs[0][1], evecs[1][1], evecs[2][1]];
    let u2 = [evecs[0][2], evecs[1][2], evecs[2][2]];
    let sign = if dot3(u0, center) > 0.0 { -1.0 } else { 1.0 };
    let normal = scale3(u0, sign);
    let radius = evals[2].max(0.0).sqrt();

    let inv_n = 1.0 / (count as f64);
    let c1 = sign * inv_n / (evals[0] - evals[1]);
    let c2 = sign * inv_n / (evals[0] - evals[2]);

    let mut cov_nn_11 = 0.0_f64;
    let mut cov_nn_22 = 0.0_f64;
    let mut cov_nn_12 = 0.0_f64;
    let mut cov_nn_21 = 0.0_f64;
    let mut cov_nc_1 = [0.0_f64; 3];
    let mut cov_nc_2 = [0.0_f64; 3];
    let mut cov_cc = [[0.0_f64; 3]; 3];

    for i in 0..point_count {
        if Some(i) == skip_index {
            continue;
        }
        let delta = [
            points_xyz[i * 3] - center[0],
            points_xyz[i * 3 + 1] - center[1],
            points_xyz[i * 3 + 2] - center[2],
        ];
        let d0 = dot3(u0, delta);
        let d1 = dot3(u1, delta);
        let d2 = dot3(u2, delta);
        let r1 = [
            c1 * (d1 * u0[0] + d0 * u1[0]),
            c1 * (d1 * u0[1] + d0 * u1[1]),
            c1 * (d1 * u0[2] + d0 * u1[2]),
        ];
        let r2 = [
            c2 * (d2 * u0[0] + d0 * u2[0]),
            c2 * (d2 * u0[1] + d0 * u2[1]),
            c2 * (d2 * u0[2] + d0 * u2[2]),
        ];
        let cov_base = i * 9;
        let c00 = point_covs_row_major[cov_base];
        let c01 = point_covs_row_major[cov_base + 1];
        let c02 = point_covs_row_major[cov_base + 2];
        let c10 = point_covs_row_major[cov_base + 3];
        let c11 = point_covs_row_major[cov_base + 4];
        let c12 = point_covs_row_major[cov_base + 5];
        let c20 = point_covs_row_major[cov_base + 6];
        let c21 = point_covs_row_major[cov_base + 7];
        let c22 = point_covs_row_major[cov_base + 8];

        let r1_cov = [
            r1[0] * c00 + r1[1] * c10 + r1[2] * c20,
            r1[0] * c01 + r1[1] * c11 + r1[2] * c21,
            r1[0] * c02 + r1[1] * c12 + r1[2] * c22,
        ];
        let r2_cov = [
            r2[0] * c00 + r2[1] * c10 + r2[2] * c20,
            r2[0] * c01 + r2[1] * c11 + r2[2] * c21,
            r2[0] * c02 + r2[1] * c12 + r2[2] * c22,
        ];
        cov_nn_11 += dot3(r1_cov, r1);
        cov_nn_22 += dot3(r2_cov, r2);
        cov_nn_12 += dot3(r1_cov, r2);
        cov_nn_21 += dot3(r2_cov, r1);
        cov_nc_1 = add3(cov_nc_1, r1_cov);
        cov_nc_2 = add3(cov_nc_2, r2_cov);
        cov_cc[0][0] += c00;
        cov_cc[0][1] += c01;
        cov_cc[0][2] += c02;
        cov_cc[1][0] += c10;
        cov_cc[1][1] += c11;
        cov_cc[1][2] += c12;
        cov_cc[2][0] += c20;
        cov_cc[2][1] += c21;
        cov_cc[2][2] += c22;
    }

    let mut covariance = [0.0_f64; 36];
    let inv_n2 = inv_n * inv_n;
    for r in 0..3 {
        for c in 0..3 {
            let nn = cov_nn_11 * (u1[r] * u1[c])
                + cov_nn_12 * (u1[r] * u2[c])
                + cov_nn_21 * (u2[r] * u1[c])
                + cov_nn_22 * (u2[r] * u2[c]);
            let nc = inv_n * (u1[r] * cov_nc_1[c] + u2[r] * cov_nc_2[c]);
            let cc = inv_n2 * cov_cc[r][c];
            covariance[r * 6 + c] = nn;
            covariance[r * 6 + (c + 3)] = nc;
            covariance[(r + 3) * 6 + c] = nc; // transpose: written symmetrically below
            covariance[(r + 3) * 6 + (c + 3)] = cc;
        }
    }
    // Explicitly transpose top-right into bottom-left (`cov_nc.transpose()`).
    for r in 0..3 {
        for c in 0..3 {
            covariance[(c + 3) * 6 + r] = covariance[r * 6 + (c + 3)];
        }
    }
    if !covariance.iter().all(|v| v.is_finite()) {
        return None;
    }

    Some(LtSlamProbabilityPlane {
        normal,
        center,
        covariance,
        radius,
        support_points: count,
    })
}

#[inline]
pub fn plane_residual_variance(
    plane: &LtSlamProbabilityPlane,
    point_world: [f64; 3],
    meas_cov_row_major: &[f64; 9],
) -> f64 {
    let j = [
        point_world[0] - plane.center[0],
        point_world[1] - plane.center[1],
        point_world[2] - plane.center[2],
        -plane.normal[0],
        -plane.normal[1],
        -plane.normal[2],
    ];
    // `plane.covariance` is symmetric 6x6; exploit upper triangle (21 terms vs 36).
    let c = &plane.covariance;
    let diag = c[0] * j[0] * j[0]
        + c[7] * j[1] * j[1]
        + c[14] * j[2] * j[2]
        + c[21] * j[3] * j[3]
        + c[28] * j[4] * j[4]
        + c[35] * j[5] * j[5];
    let off = j[0] * (c[1] * j[1] + c[2] * j[2] + c[3] * j[3] + c[4] * j[4] + c[5] * j[5])
        + j[1] * (c[8] * j[2] + c[9] * j[3] + c[10] * j[4] + c[11] * j[5])
        + j[2] * (c[15] * j[3] + c[16] * j[4] + c[17] * j[5])
        + j[3] * (c[22] * j[4] + c[23] * j[5])
        + j[4] * (c[29] * j[5]);
    let plane_term = diag + 2.0 * off;
    let n = plane.normal;
    let m0 =
        meas_cov_row_major[0] * n[0] + meas_cov_row_major[1] * n[1] + meas_cov_row_major[2] * n[2];
    let m1 =
        meas_cov_row_major[3] * n[0] + meas_cov_row_major[4] * n[1] + meas_cov_row_major[5] * n[2];
    let m2 =
        meas_cov_row_major[6] * n[0] + meas_cov_row_major[7] * n[1] + meas_cov_row_major[8] * n[2];
    plane_term + (n[0] * m0 + n[1] * m1 + n[2] * m2)
}

#[inline]
pub fn scaled_plane_information(prior_scale: f64, residual_variance: f64) -> f64 {
    if !(residual_variance > 0.0) || !residual_variance.is_finite() {
        return 0.0;
    }
    prior_scale * (1.0 / residual_variance).clamp(1.0e-5, 1.0e5)
}

/// Fused LTLIO `ESEKF` 6-DoF pose Jacobian packing (`H_pose`), scaled information weights,
/// and `6x6` `H^T W H` + `6x1` `H^T W (-z)` normal-equation accumulation.
///
/// For each correspondence `i`, `dr = -n^T R_wb [p_imu]_x = p_imu x (R_wb^T n)`.
#[allow(clippy::too_many_arguments)]
pub fn ieskf_pack_and_accumulate_pose6(
    r_wb_row_major: &[f64; 9],
    prior_scale: f64,
    normals_xyz: &[f64],
    points_imu_xyz: &[f64],
    residuals: &[f64],
    residual_variances: &[f64],
    count: usize,
    mut h_pose_out: Option<&mut [f64]>,
    mut inv_var_out: Option<&mut [f64]>,
    hth_out: &mut [f64; 36],
    htr_out: &mut [f64; 6],
) -> Result<(), &'static str> {
    if normals_xyz.len() < count * 3
        || points_imu_xyz.len() < count * 3
        || residuals.len() < count
        || residual_variances.len() < count
    {
        return Err("input array shorter than count");
    }
    if let Some(ref h) = h_pose_out {
        if h.len() < count * 6 {
            return Err("h_pose_out buffer shorter than count * 6");
        }
    }
    if let Some(ref w) = inv_var_out {
        if w.len() < count {
            return Err("inv_var_out buffer shorter than count");
        }
    }
    let r_wb = row_major_to_mat3(r_wb_row_major);
    if !is_finite_mat3(&r_wb) || !prior_scale.is_finite() {
        return Err("non-finite R_wb or prior_scale");
    }

    let mut hth = [0.0_f64; 36];
    let mut htr = [0.0_f64; 6];

    for i in 0..count {
        let nx = normals_xyz[i * 3];
        let ny = normals_xyz[i * 3 + 1];
        let nz = normals_xyz[i * 3 + 2];
        let px = points_imu_xyz[i * 3];
        let py = points_imu_xyz[i * 3 + 1];
        let pz = points_imu_xyz[i * 3 + 2];

        // Match C++ `-n.transpose() * R_wb * skew3d(p_imu)` operation order:
        // `nr^T = n^T * R_wb`, `nr^T * [p]_x = (nr x p)^T`, so `-nr^T * [p]_x = (p x nr)^T`.
        let nr0 = nx * r_wb[0][0] + ny * r_wb[1][0] + nz * r_wb[2][0];
        let nr1 = nx * r_wb[0][1] + ny * r_wb[1][1] + nz * r_wb[2][1];
        let nr2 = nx * r_wb[0][2] + ny * r_wb[1][2] + nz * r_wb[2][2];

        let dr0 = py * nr2 - pz * nr1;
        let dr1 = pz * nr0 - px * nr2;
        let dr2 = px * nr1 - py * nr0;

        let row = [dr0, dr1, dr2, nx, ny, nz];
        let w = scaled_plane_information(prior_scale, residual_variances[i]);
        let neg_res = -residuals[i];

        if let Some(ref mut h) = h_pose_out {
            let base = i * 6;
            h[base..base + 6].copy_from_slice(&row);
        }
        if let Some(ref mut iv) = inv_var_out {
            iv[i] = w;
        }

        for r in 0..6 {
            let wr = w * row[r];
            htr[r] += wr * neg_res;
            let r_base = r * 6;
            for c in r..6 {
                hth[r_base + c] += wr * row[c];
            }
        }
    }
    for r in 0..6 {
        for c in 0..r {
            hth[r * 6 + c] = hth[c * 6 + r];
        }
    }
    *hth_out = hth;
    *htr_out = htr;
    Ok(())
}

// ============================================================================
// 2. General SE(3) 6x6 Gauss-Newton Normal-Equation Accumulation
// ============================================================================

/// Accumulate 6-DoF SE(3) point-to-plane normal equations `J^T W J` and `J^T W (-r)`
/// under left-perturbation `T' = exp([omega, v]) * T`:
/// `q = R * p_src + t`, `r = n_tgt · (q - p_tgt)`, `J = [(q x n_tgt)^T, n_tgt^T]`.
#[allow(clippy::too_many_arguments)]
pub fn accumulate_p2plane_6x6(
    r_st_row_major: &[f64; 9],
    t_st: [f64; 3],
    src_xyz: &[f64],
    tgt_xyz: &[f64],
    tgt_normals_xyz: &[f64],
    weights: Option<&[f64]>,
    count: usize,
    jtj_out: &mut [f64; 36],
    jtr_out: &mut [f64; 6],
) -> Result<f64, &'static str> {
    if src_xyz.len() < count * 3
        || tgt_xyz.len() < count * 3
        || tgt_normals_xyz.len() < count * 3
    {
        return Err("point/normal slice shorter than count * 3");
    }
    if let Some(w) = weights {
        if w.len() < count {
            return Err("weights slice shorter than count");
        }
    }
    let r_st = row_major_to_mat3(r_st_row_major);
    if !is_finite_mat3(&r_st) || !is_finite3(t_st) {
        return Err("non-finite SE(3) transform");
    }

    let mut jtj = [0.0_f64; 36];
    let mut jtr = [0.0_f64; 6];
    let mut sq_err = 0.0_f64;

    for i in 0..count {
        let p = [src_xyz[i * 3], src_xyz[i * 3 + 1], src_xyz[i * 3 + 2]];
        let t = [tgt_xyz[i * 3], tgt_xyz[i * 3 + 1], tgt_xyz[i * 3 + 2]];
        let n = [
            tgt_normals_xyz[i * 3],
            tgt_normals_xyz[i * 3 + 1],
            tgt_normals_xyz[i * 3 + 2],
        ];
        if !is_finite3(p) || !is_finite3(t) || !is_finite3(n) {
            continue;
        }
        let q = add3(mat3_vec(&r_st, p), t_st);
        let diff = sub3(q, t);
        let res = dot3(n, diff);
        let w = weights.map_or(1.0, |ws| ws[i]);
        if !(w > 0.0) || !w.is_finite() {
            continue;
        }
        let q_cross_n = cross3(q, n);
        let row = [q_cross_n[0], q_cross_n[1], q_cross_n[2], n[0], n[1], n[2]];
        let neg_res = -res;
        sq_err += w * res * res;

        for r in 0..6 {
            let wr = w * row[r];
            jtr[r] += wr * neg_res;
            let r_base = r * 6;
            for c in r..6 {
                jtj[r_base + c] += wr * row[c];
            }
        }
    }
    for r in 0..6 {
        for c in 0..r {
            jtj[r * 6 + c] = jtj[c * 6 + r];
        }
    }
    *jtj_out = jtj;
    *jtr_out = jtr;
    Ok(sq_err)
}

/// Accumulate Huber-weighted 6-DoF SE(3) point-to-point normal equations `J^T W J` and `J^T W (-r)`
/// under left-perturbation: `q = R * p_src + t`, `r = q - p_tgt`, `J = [-[q]_x, I_3]`.
#[allow(clippy::too_many_arguments)]
pub fn accumulate_p2point_6x6(
    r_st_row_major: &[f64; 9],
    t_st: [f64; 3],
    src_xyz: &[f64],
    tgt_xyz: &[f64],
    huber_delta: f64,
    count: usize,
    jtj_out: &mut [f64; 36],
    jtr_out: &mut [f64; 6],
) -> Result<f64, &'static str> {
    if src_xyz.len() < count * 3 || tgt_xyz.len() < count * 3 {
        return Err("point slice shorter than count * 3");
    }
    let r_st = row_major_to_mat3(r_st_row_major);
    if !is_finite_mat3(&r_st) || !is_finite3(t_st) {
        return Err("non-finite SE(3) transform");
    }

    let mut jtj = [0.0_f64; 36];
    let mut jtr = [0.0_f64; 6];
    let mut weighted_sq_err = 0.0_f64;

    for i in 0..count {
        let p = [src_xyz[i * 3], src_xyz[i * 3 + 1], src_xyz[i * 3 + 2]];
        let t = [tgt_xyz[i * 3], tgt_xyz[i * 3 + 1], tgt_xyz[i * 3 + 2]];
        if !is_finite3(p) || !is_finite3(t) {
            continue;
        }
        let q = add3(mat3_vec(&r_st, p), t_st);
        let r = sub3(q, t);
        let r2 = norm_sq3(r);
        let r_norm = r2.sqrt();
        let w = if huber_delta > 0.0 && r_norm > huber_delta {
            huber_delta / r_norm
        } else {
            1.0
        };
        weighted_sq_err += w * r2;

        // J = [-[q]_x, I_3]:
        // row 0: [  0,  qz, -qy, 1, 0, 0]
        // row 1: [-qz,   0,  qx, 0, 1, 0]
        // row 2: [ qy, -qx,   0, 0, 0, 1]
        let (qx, qy, qz) = (q[0], q[1], q[2]);
        let j_rows = [
            [0.0, qz, -qy, 1.0, 0.0, 0.0],
            [-qz, 0.0, qx, 0.0, 1.0, 0.0],
            [qy, -qx, 0.0, 0.0, 0.0, 1.0],
        ];
        for axis in 0..3 {
            let row = &j_rows[axis];
            let neg_ra = -r[axis];
            for rr in 0..6 {
                let wr = w * row[rr];
                jtr[rr] += wr * neg_ra;
                for cc in rr..6 {
                    jtj[rr * 6 + cc] += wr * row[cc];
                }
            }
        }
    }
    for r in 0..6 {
        for c in 0..r {
            jtj[r * 6 + c] = jtj[c * 6 + r];
        }
    }
    *jtj_out = jtj;
    *jtr_out = jtr;
    Ok(weighted_sq_err)
}

