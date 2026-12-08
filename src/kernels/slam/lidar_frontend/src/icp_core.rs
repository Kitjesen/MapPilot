//! Spatial-voxel & flat KD-tree nearest-neighbor lookup, 5-point / probabilistic
//! plane normal & covariance estimation, SE(3) 6x6 normal-equation accumulation,
//! and bounded planar Gauss-Newton ICP refinement.

use std::cmp::Ordering;
use std::sync::atomic::{AtomicUsize, Ordering as AtomicOrdering};
use std::sync::Mutex;

use crate::math::{
    add3, cross3, dot3, is_finite3, is_finite_mat3, mat3_vec, norm3, norm_sq3, row_major_to_mat3,
    scale3, solve_spd_3x3, sub3, sym_eigen,
};
use crate::voxelizer::voxel_hash;

const MIN_GICP_POINTS: usize = 20;

#[repr(C)]
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSlamPlaneFit {
    pub normal: [f64; 3],
    pub center: [f64; 3],
    pub d: f64,
    pub rmse: f64,
    pub planarity: f64,
    pub valid: u32,
    pub _pad: u32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamProbabilityPlane {
    pub normal: [f64; 3],
    pub center: [f64; 3],
    /// Row-major 6x6 joint covariance of `[unit_normal, center]`.
    pub covariance: [f64; 36],
    pub radius: f64,
    pub support_points: usize,
}

impl Default for LtSlamProbabilityPlane {
    fn default() -> Self {
        Self {
            normal: [0.0; 3],
            center: [0.0; 3],
            covariance: [0.0; 36],
            radius: 0.0,
            support_points: 0,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamIcpEvalResult {
    pub fitness: f64,
    pub squared_error: f64,
    pub pos_cov_trace: f64,
    pub evaluated_points: i32,
    pub inliers: i32,
    pub converged: u8,
    pub _pad: [u8; 7],
}

impl Default for LtSlamIcpEvalResult {
    fn default() -> Self {
        Self {
            fitness: -1.0,
            squared_error: 0.0,
            pos_cov_trace: -1.0,
            evaluated_points: 0,
            inliers: -1,
            converged: 0,
            _pad: [0; 7],
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamIcpPlanarConfig {
    pub max_correspondence_distance_m: f64,
    pub max_xy_m: f64,
    pub max_z_m: f64,
    pub max_yaw_rad: f64,
    pub max_iterations: i32,
    pub compute_covariance: u8,
    pub _pad: [u8; 3],
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamIcpPlanarResult {
    pub transform_col_major: [f32; 16],
    pub fitness_score: f64,
    pub pos_cov_trace: f64,
    pub iterations: i32,
    pub inliers: i32,
    pub evaluated_points: i32,
    pub ok: u8,
    pub converged: u8,
    pub _pad: [u8; 2],
}

impl Default for LtSlamIcpPlanarResult {
    fn default() -> Self {
        Self {
            transform_col_major: [
                1.0, 0.0, 0.0, 0.0, // col 0
                0.0, 1.0, 0.0, 0.0, // col 1
                0.0, 0.0, 1.0, 0.0, // col 2
                0.0, 0.0, 0.0, 1.0, // col 3
            ],
            fitness_score: -1.0,
            pos_cov_trace: -1.0,
            iterations: 0,
            inliers: -1,
            evaluated_points: 0,
            ok: 0,
            converged: 0,
            _pad: [0; 2],
        }
    }
}

pub const LT_SLAM_SEED_OK: u8 = 0;
pub const LT_SLAM_SEED_INVALID: u8 = 1;
pub const LT_SLAM_SEED_CANCELLED: u8 = 2;
pub const LT_SLAM_SEED_QUALITY_REJECTED: u8 = 3;
pub const LT_SLAM_SEED_OUTSIDE_SEARCH: u8 = 4;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamIcpSeedConfig {
    pub correspondence_distance_m: f64,
    pub coarse_distance_m: f64,
    pub max_seed_mse: f64,
    pub min_overlap_ratio: f64,
    pub max_xy_m: f64,
    pub max_z_m: f64,
    pub max_yaw_rad: f64,
    pub coarse_max_iterations: i32,
    pub fine_max_iterations: i32,
    pub num_threads: i32,
    pub _pad: i32,
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamIcpSeedResult {
    pub transform_col_major: [f32; 16],
    pub fitness_score: f64,
    pub pos_cov_trace: f64,
    pub support_ratio: f64,
    pub overlap_inlier_ratio: f64,
    pub iterations: i32,
    pub inliers: i32,
    pub input_points: i32,
    pub evaluated_points: i32,
    pub converged: u8,
    pub status: u8,
    pub _pad: [u8; 6],
}

impl Default for LtSlamIcpSeedResult {
    fn default() -> Self {
        Self {
            transform_col_major: [
                1.0, 0.0, 0.0, 0.0,
                0.0, 1.0, 0.0, 0.0,
                0.0, 0.0, 1.0, 0.0,
                0.0, 0.0, 0.0, 1.0,
            ],
            fitness_score: -1.0,
            pos_cov_trace: -1.0,
            support_ratio: -1.0,
            overlap_inlier_ratio: -1.0,
            iterations: -1,
            inliers: -1,
            input_points: 0,
            evaluated_points: 0,
            converged: 0,
            status: LT_SLAM_SEED_INVALID,
            _pad: [0; 6],
        }
    }
}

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

// ============================================================================
// 3. 3D Spatial-Voxel Nearest-Neighbor Index
// ============================================================================

#[derive(Clone, Copy)]
struct IndexedPoint {
    x: f32,
    y: f32,
    z: f32,
    index: u32,
}

/// Cache-contiguous CSR spatial-hash voxel grid for fast bounded-radius 1-NN and k-NN queries.
pub struct VoxelNearestIndex {
    inv_voxel: f64,
    voxel_size: f64,
    table_keys: Vec<[i64; 3]>,
    table_bucket: Vec<u32>,
    mask: usize,
    bucket_offsets: Vec<u32>,
    points: Vec<IndexedPoint>,
}

impl VoxelNearestIndex {
    pub fn build(points_xyz: &[f32], point_count: usize, voxel_size: f64) -> Option<Self> {
        if !(voxel_size > 0.0) || !voxel_size.is_finite() || points_xyz.len() < point_count * 3 {
            return None;
        }
        let inv_voxel = 1.0 / voxel_size;
        let mut valid_pts = Vec::with_capacity(point_count);
        for i in 0..point_count {
            let x = points_xyz[i * 3];
            let y = points_xyz[i * 3 + 1];
            let z = points_xyz[i * 3 + 2];
            if x.is_finite() && y.is_finite() && z.is_finite() {
                valid_pts.push(IndexedPoint {
                    x,
                    y,
                    z,
                    index: i as u32,
                });
            }
        }

        let cap = (valid_pts.len() * 2).max(64).next_power_of_two();
        let mask = cap - 1;
        let mut table_keys = vec![[0i64; 3]; cap];
        let mut table_bucket = vec![u32::MAX; cap];
        let mut bucket_counts: Vec<u32> = Vec::new();
        let mut pt_bucket = Vec::with_capacity(valid_pts.len());

        for p in &valid_pts {
            let key = [
                ((p.x as f64) * inv_voxel).floor() as i64,
                ((p.y as f64) * inv_voxel).floor() as i64,
                ((p.z as f64) * inv_voxel).floor() as i64,
            ];
            let mut slot = (voxel_hash(key[0], key[1], key[2]) as usize) & mask;
            let b_idx = loop {
                let existing = table_bucket[slot];
                if existing == u32::MAX {
                    let nb = bucket_counts.len() as u32;
                    table_keys[slot] = key;
                    table_bucket[slot] = nb;
                    bucket_counts.push(0);
                    break nb;
                }
                if table_keys[slot] == key {
                    break existing;
                }
                slot = (slot + 1) & mask;
            };
            bucket_counts[b_idx as usize] += 1;
            pt_bucket.push(b_idx);
        }

        let mut bucket_offsets = Vec::with_capacity(bucket_counts.len() + 1);
        let mut running = 0u32;
        for &c in &bucket_counts {
            bucket_offsets.push(running);
            running += c;
        }
        bucket_offsets.push(running);

        let mut cursor = bucket_offsets.clone();
        let mut csr_points = vec![
            IndexedPoint {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                index: 0,
            };
            valid_pts.len()
        ];
        for (p, &b_idx) in valid_pts.iter().zip(&pt_bucket) {
            let pos = cursor[b_idx as usize] as usize;
            csr_points[pos] = *p;
            cursor[b_idx as usize] += 1;
        }

        Some(Self {
            inv_voxel,
            voxel_size,
            table_keys,
            table_bucket,
            mask,
            bucket_offsets,
            points: csr_points,
        })
    }

    #[inline]
    fn lookup_bucket(&self, key: [i64; 3]) -> Option<(usize, usize)> {
        let mut slot = (voxel_hash(key[0], key[1], key[2]) as usize) & self.mask;
        loop {
            let b = self.table_bucket[slot];
            if b == u32::MAX {
                return None;
            }
            if self.table_keys[slot] == key {
                let bi = b as usize;
                return Some((
                    self.bucket_offsets[bi] as usize,
                    self.bucket_offsets[bi + 1] as usize,
                ));
            }
            slot = (slot + 1) & self.mask;
        }
    }

    pub fn nearest_within(&self, qx_f: f32, qy_f: f32, qz_f: f32, max_d2: f64) -> Option<(usize, f64)> {
        if self.points.is_empty()
            || !(max_d2 >= 0.0)
            || !qx_f.is_finite()
            || !qy_f.is_finite()
            || !qz_f.is_finite()
        {
            return None;
        }
        let qx = qx_f as f64;
        let qy = qy_f as f64;
        let qz = qz_f as f64;
        let radius = max_d2.sqrt();
        let reach = (radius * self.inv_voxel).ceil() as i64;
        let cx = (qx * self.inv_voxel).floor() as i64;
        let cy = (qy * self.inv_voxel).floor() as i64;
        let cz = (qz * self.inv_voxel).floor() as i64;

        let mut best_d2 = max_d2;
        let mut best_idx = 0usize;
        let mut found = false;

        for dz in -reach..=reach {
            let vz = cz + dz;
            let min_z = (vz as f64) * self.voxel_size;
            let max_z = min_z + self.voxel_size;
            let box_dz = if qz < min_z {
                min_z - qz
            } else if qz > max_z {
                qz - max_z
            } else {
                0.0
            };
            if box_dz * box_dz > best_d2 {
                continue;
            }
            for dy in -reach..=reach {
                let vy = cy + dy;
                let min_y = (vy as f64) * self.voxel_size;
                let max_y = min_y + self.voxel_size;
                let box_dy = if qy < min_y {
                    min_y - qy
                } else if qy > max_y {
                    qy - max_y
                } else {
                    0.0
                };
                if box_dz * box_dz + box_dy * box_dy > best_d2 {
                    continue;
                }
                for dx in -reach..=reach {
                    let vx = cx + dx;
                    let min_x = (vx as f64) * self.voxel_size;
                    let max_x = min_x + self.voxel_size;
                    let box_dx = if qx < min_x {
                        min_x - qx
                    } else if qx > max_x {
                        qx - max_x
                    } else {
                        0.0
                    };
                    if box_dz * box_dz + box_dy * box_dy + box_dx * box_dx > best_d2 {
                        continue;
                    }
                    if let Some((start, end)) = self.lookup_bucket([vx, vy, vz]) {
                        for p in &self.points[start..end] {
                            let ddx = (p.x as f64) - qx;
                            let ddy = (p.y as f64) - qy;
                            let ddz = (p.z as f64) - qz;
                            let d2 = ddx * ddx + ddy * ddy + ddz * ddz;
                            let p_idx = p.index as usize;
                            if d2 < best_d2 || (d2 == best_d2 && (!found || p_idx < best_idx)) {
                                best_d2 = d2;
                                best_idx = p_idx;
                                found = true;
                            }
                        }
                    }
                }
            }
        }
        if found {
            Some((best_idx, best_d2))
        } else {
            None
        }
    }

    pub fn knn(
        &self,
        qx_f: f32,
        qy_f: f32,
        qz_f: f32,
        k: usize,
        max_d2: f64,
        indices_out: &mut [usize],
        dists_out: &mut [f64],
    ) -> usize {
        let cap = k.min(indices_out.len()).min(dists_out.len());
        if cap == 0
            || self.points.is_empty()
            || !(max_d2 >= 0.0)
            || !qx_f.is_finite()
            || !qy_f.is_finite()
            || !qz_f.is_finite()
        {
            return 0;
        }
        let qx = qx_f as f64;
        let qy = qy_f as f64;
        let qz = qz_f as f64;
        let reach = (max_d2.sqrt() * self.inv_voxel).ceil() as i64;
        let cx = (qx * self.inv_voxel).floor() as i64;
        let cy = (qy * self.inv_voxel).floor() as i64;
        let cz = (qz * self.inv_voxel).floor() as i64;

        let mut count = 0usize;
        let mut worst_d2 = max_d2;

        for dz in -reach..=reach {
            let vz = cz + dz;
            let min_z = (vz as f64) * self.voxel_size;
            let box_dz = if qz < min_z {
                min_z - qz
            } else if qz > min_z + self.voxel_size {
                qz - (min_z + self.voxel_size)
            } else {
                0.0
            };
            if box_dz * box_dz > worst_d2 {
                continue;
            }
            for dy in -reach..=reach {
                let vy = cy + dy;
                let min_y = (vy as f64) * self.voxel_size;
                let box_dy = if qy < min_y {
                    min_y - qy
                } else if qy > min_y + self.voxel_size {
                    qy - (min_y + self.voxel_size)
                } else {
                    0.0
                };
                if box_dz * box_dz + box_dy * box_dy > worst_d2 {
                    continue;
                }
                for dx in -reach..=reach {
                    let vx = cx + dx;
                    let min_x = (vx as f64) * self.voxel_size;
                    let box_dx = if qx < min_x {
                        min_x - qx
                    } else if qx > min_x + self.voxel_size {
                        qx - (min_x + self.voxel_size)
                    } else {
                        0.0
                    };
                    if box_dz * box_dz + box_dy * box_dy + box_dx * box_dx > worst_d2 {
                        continue;
                    }
                    if let Some((start, end)) = self.lookup_bucket([vx, vy, vz]) {
                        for p in &self.points[start..end] {
                            let ddx = (p.x as f64) - qx;
                            let ddy = (p.y as f64) - qy;
                            let ddz = (p.z as f64) - qz;
                            let d2 = ddx * ddx + ddy * ddy + ddz * ddz;
                            let p_idx = p.index as usize;
                            if d2 > worst_d2 {
                                continue;
                            }
                            if count == cap
                                && (d2 > dists_out[count - 1]
                                    || (d2 == dists_out[count - 1] && p_idx >= indices_out[count - 1]))
                            {
                                continue;
                            }
                            let insert_pos = {
                                let mut pos = count.min(cap - 1);
                                if count < cap {
                                    count += 1;
                                    pos = count - 1;
                                }
                                while pos > 0
                                    && (d2 < dists_out[pos - 1]
                                        || (d2 == dists_out[pos - 1] && p_idx < indices_out[pos - 1]))
                                {
                                    dists_out[pos] = dists_out[pos - 1];
                                    indices_out[pos] = indices_out[pos - 1];
                                    pos -= 1;
                                }
                                pos
                            };
                            dists_out[insert_pos] = d2;
                            indices_out[insert_pos] = p_idx;
                            if count == cap {
                                worst_d2 = dists_out[cap - 1];
                            }
                        }
                    }
                }
            }
        }
        count
    }
}

// ============================================================================
// 4. Flat Immutable 3D KD-Tree & Relocalization Planar ICP
// ============================================================================

#[derive(Clone, Copy)]
struct KdNode {
    split_value: f32,
    left_or_start: u32,
    right_or_end: u32,
    axis: u8, // 0:x, 1:y, 2:z, 3:leaf
}

/// Lock-free immutable 3D KD-tree matching `ICPLocalizer::RefineKdTree` exactly
/// (inclusive `max_distance_sq` and smallest-index tie breaking).
pub struct FlatKdTree {
    points: Vec<IndexedPoint>,
    nodes: Vec<KdNode>,
}

impl FlatKdTree {
    const LEAF_SIZE: usize = 16;

    pub fn build(points_xyz: &[f32], point_count: usize) -> Self {
        let cap = point_count.min(points_xyz.len() / 3);
        let mut points = Vec::with_capacity(cap);
        for i in 0..cap {
            let x = points_xyz[i * 3];
            let y = points_xyz[i * 3 + 1];
            let z = points_xyz[i * 3 + 2];
            if x.is_finite() && y.is_finite() && z.is_finite() {
                points.push(IndexedPoint {
                    x,
                    y,
                    z,
                    index: i as u32,
                });
            }
        }
        if points.is_empty() {
            return Self {
                points,
                nodes: Vec::new(),
            };
        }
        let mut nodes = Vec::with_capacity((points.len() / 8) + 2);
        let len = points.len();
        Self::build_node(&mut points, &mut nodes, 0, len);
        Self { points, nodes }
    }

    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    fn build_node(
        points: &mut [IndexedPoint],
        nodes: &mut Vec<KdNode>,
        begin: usize,
        end: usize,
    ) -> u32 {
        let node_idx = nodes.len() as u32;
        nodes.push(KdNode {
            split_value: 0.0,
            left_or_start: begin as u32,
            right_or_end: end as u32,
            axis: 3,
        });
        if end - begin <= Self::LEAF_SIZE {
            return node_idx;
        }
        let first = points[begin];
        let (mut min_x, mut max_x) = (first.x, first.x);
        let (mut min_y, mut max_y) = (first.y, first.y);
        let (mut min_z, mut max_z) = (first.z, first.z);
        for p in &points[(begin + 1)..end] {
            if p.x < min_x {
                min_x = p.x;
            } else if p.x > max_x {
                max_x = p.x;
            }
            if p.y < min_y {
                min_y = p.y;
            } else if p.y > max_y {
                max_y = p.y;
            }
            if p.z < min_z {
                min_z = p.z;
            } else if p.z > max_z {
                max_z = p.z;
            }
        }
        let span_x = (max_x as f64) - (min_x as f64);
        let span_y = (max_y as f64) - (min_y as f64);
        let span_z = (max_z as f64) - (min_z as f64);
        let axis: u8 = if span_x >= span_y && span_x >= span_z {
            0
        } else if span_y >= span_z {
            1
        } else {
            2
        };
        let mid_offset = (end - begin) / 2;
        let mid = begin + mid_offset;
        let axis_val = |p: &IndexedPoint| -> f32 {
            match axis {
                0 => p.x,
                1 => p.y,
                _ => p.z,
            }
        };
        points[begin..end].select_nth_unstable_by(mid_offset, |a, b| {
            let va = axis_val(a);
            let vb = axis_val(b);
            if va < vb {
                Ordering::Less
            } else if va > vb {
                Ordering::Greater
            } else {
                a.index.cmp(&b.index)
            }
        });
        let split_value = axis_val(&points[mid]);
        let left = Self::build_node(points, nodes, begin, mid);
        let right = Self::build_node(points, nodes, mid, end);
        nodes[node_idx as usize] = KdNode {
            split_value,
            left_or_start: left,
            right_or_end: right,
            axis,
        };
        node_idx
    }

    pub fn nearest_within(
        &self,
        qx_f: f32,
        qy_f: f32,
        qz_f: f32,
        max_distance_sq: f64,
    ) -> Option<(usize, f64)> {
        if self.nodes.is_empty()
            || !(max_distance_sq >= 0.0)
            || !qx_f.is_finite()
            || !qy_f.is_finite()
            || !qz_f.is_finite()
        {
            return None;
        }
        let qx = qx_f as f64;
        let qy = qy_f as f64;
        let qz = qz_f as f64;
        let q = [qx, qy, qz];

        let mut best_d2 = max_distance_sq;
        let mut best_idx = 0usize;
        let mut found = false;

        #[derive(Clone, Copy)]
        struct Frame {
            node: u32,
            min_d2: f64,
        }
        let mut stack = [Frame {
            node: 0,
            min_d2: 0.0,
        }; 64];
        let mut sp = 0usize;
        let mut curr = 0usize;

        loop {
            let node = self.nodes[curr];
            if node.axis == 3 {
                for p in &self.points[(node.left_or_start as usize)..(node.right_or_end as usize)] {
                    let dx = (p.x as f64) - qx;
                    let dy = (p.y as f64) - qy;
                    let dz = (p.z as f64) - qz;
                    let d2 = dx * dx + dy * dy + dz * dz;
                    let p_idx = p.index as usize;
                    if d2 < best_d2 || (d2 == best_d2 && (!found || p_idx < best_idx)) {
                        best_d2 = d2;
                        best_idx = p_idx;
                        found = true;
                    }
                }
                let mut has_next = false;
                while sp > 0 {
                    sp -= 1;
                    let f = stack[sp];
                    if f.min_d2 <= best_d2 {
                        curr = f.node as usize;
                        has_next = true;
                        break;
                    }
                }
                if !has_next {
                    break;
                }
            } else {
                let diff = q[node.axis as usize] - (node.split_value as f64);
                let plane_d2 = diff * diff;
                let (near_child, far_child) = if diff < 0.0 {
                    (node.left_or_start, node.right_or_end)
                } else {
                    (node.right_or_end, node.left_or_start)
                };
                if plane_d2 <= best_d2 {
                    stack[sp] = Frame {
                        node: far_child,
                        min_d2: plane_d2,
                    };
                    sp += 1;
                }
                curr = near_child as usize;
            }
        }
        if found {
            Some((best_idx, best_d2))
        } else {
            None
        }
    }
}

#[derive(Clone, Copy)]
struct CorrespondenceMatch {
    source_index: u32,
    target_index: u32,
    query: [f32; 3],
}

struct CorrespondenceEval {
    matches: Vec<CorrespondenceMatch>,
    evaluated_points: i32,
    inliers: i32,
    squared_error: f64,
    fitness: f64,
    converged: bool,
}

impl CorrespondenceEval {
    fn new() -> Self {
        Self {
            matches: Vec::new(),
            evaluated_points: 0,
            inliers: -1,
            squared_error: 0.0,
            fitness: -1.0,
            converged: false,
        }
    }
}

#[inline]
fn col_major_is_finite(m: &[f32; 16]) -> bool {
    m.iter().all(|v| v.is_finite())
}

#[inline]
fn transform_point_col_major(m: &[f32; 16], x: f32, y: f32, z: f32) -> [f32; 3] {
    [
        (m[0] * x + m[4] * y + m[8] * z) + m[12],
        (m[1] * x + m[5] * y + m[9] * z) + m[13],
        (m[2] * x + m[6] * y + m[10] * z) + m[14],
    ]
}

#[inline]
fn rotate_point_col_major(m: &[f32; 16], x: f32, y: f32, z: f32) -> [f32; 3] {
    [
        m[0] * x + m[4] * y + m[8] * z,
        m[1] * x + m[5] * y + m[9] * z,
        m[2] * x + m[6] * y + m[10] * z,
    ]
}

#[allow(clippy::too_many_arguments)]
fn evaluate_correspondences(
    source_xyz: &[f32],
    source_count: usize,
    target_count: usize,
    tree: &FlatKdTree,
    source_to_target: &[f32; 16],
    max_correspondence_distance_m: f64,
    target_min_bound: [f32; 3],
    target_max_bound: [f32; 3],
    out: &mut CorrespondenceEval,
) {
    out.matches.clear();
    out.evaluated_points = 0;
    out.inliers = -1;
    out.squared_error = 0.0;
    out.fitness = -1.0;
    out.converged = false;

    if source_count == 0
        || target_count == 0
        || tree.is_empty()
        || !col_major_is_finite(source_to_target)
        || !(max_correspondence_distance_m > 0.0)
        || !target_min_bound.iter().all(|v| v.is_finite())
        || !target_max_bound.iter().all(|v| v.is_finite())
    {
        return;
    }

    let max_distance_sq = max_correspondence_distance_m * max_correspondence_distance_m;
    let margin = max_correspondence_distance_m as f32;
    let support_min = [
        target_min_bound[0] - margin,
        target_min_bound[1] - margin,
        target_min_bound[2] - margin,
    ];
    let support_max = [
        target_max_bound[0] + margin,
        target_max_bound[1] + margin,
        target_max_bound[2] + margin,
    ];

    out.matches.reserve(source_count);
    let mut squared_error = 0.0_f64;
    let mut evaluated_points = 0i32;
    let mut inliers = 0i32;

    for src_idx in 0..source_count {
        let sx = source_xyz[src_idx * 3];
        let sy = source_xyz[src_idx * 3 + 1];
        let sz = source_xyz[src_idx * 3 + 2];
        if !sx.is_finite() || !sy.is_finite() || !sz.is_finite() {
            continue;
        }
        let q = transform_point_col_major(source_to_target, sx, sy, sz);
        if !q[0].is_finite() || !q[1].is_finite() || !q[2].is_finite() {
            continue;
        }
        if q[0] < support_min[0]
            || q[1] < support_min[1]
            || q[2] < support_min[2]
            || q[0] > support_max[0]
            || q[1] > support_max[1]
            || q[2] > support_max[2]
        {
            continue;
        }
        evaluated_points += 1;
        if let Some((tgt_idx, d2)) = tree.nearest_within(q[0], q[1], q[2], max_distance_sq) {
            if d2.is_finite() {
                out.matches.push(CorrespondenceMatch {
                    source_index: src_idx as u32,
                    target_index: tgt_idx as u32,
                    query: q,
                });
                squared_error += d2;
                inliers += 1;
            }
        }
    }

    out.evaluated_points = evaluated_points;
    out.inliers = inliers;
    out.squared_error = squared_error;
    if inliers > 0 {
        out.fitness = squared_error / (inliers as f64);
    }
    out.converged = evaluated_points >= (MIN_GICP_POINTS as i32)
        && inliers >= (MIN_GICP_POINTS as i32)
        && out.fitness.is_finite()
        && out.fitness >= 0.0;
}

fn compute_fixed_transform_covariance(eval: &CorrespondenceEval) -> f64 {
    if eval.inliers < 6 || eval.matches.is_empty() {
        return -1.0;
    }
    // Center the Jacobian at the matched scan centroid so translation covariance
    // measures body-frame uncertainty and stays invariant under large map offsets.
    let inv_n = 1.0 / (eval.matches.len() as f64);
    let mut cx = 0.0_f64;
    let mut cy = 0.0_f64;
    let mut cz = 0.0_f64;
    for m in &eval.matches {
        cx += m.query[0] as f64;
        cy += m.query[1] as f64;
        cz += m.query[2] as f64;
    }
    cx *= inv_n;
    cy *= inv_n;
    cz *= inv_n;

    let mut hessian = [[0.0_f64; 6]; 6];
    for m in &eval.matches {
        let qx = m.query[0] as f64 - cx;
        let qy = m.query[1] as f64 - cy;
        let qz = m.query[2] as f64 - cz;
        // J^T J for J = [-[q - c]_x, I_3]:
        // Top-left 3x3: [d]_x^T [d]_x = ||d||^2 I_3 - d d^T
        // Top-right 3x3: -[d]_x^T = [d]_x
        // Bottom-right 3x3: I_3
        hessian[0][0] += qy * qy + qz * qz;
        hessian[0][1] -= qx * qy;
        hessian[0][2] -= qx * qz;
        hessian[1][1] += qx * qx + qz * qz;
        hessian[1][2] -= qy * qz;
        hessian[2][2] += qx * qx + qy * qy;

        hessian[0][4] -= qz;
        hessian[0][5] += qy;
        hessian[1][3] += qz;
        hessian[1][5] -= qx;
        hessian[2][3] -= qy;
        hessian[2][4] += qx;

        hessian[3][3] += 1.0;
        hessian[4][4] += 1.0;
        hessian[5][5] += 1.0;
    }
    for r in 0..6 {
        for c in 0..r {
            hessian[r][c] = hessian[c][r];
        }
    }

    let Some((evals, evecs)) = sym_eigen(&hessian) else {
        return -1.0;
    };
    let min_ev = evals[0];
    let max_ev = evals[5];
    if !min_ev.is_finite() || !max_ev.is_finite() || max_ev <= 0.0 || min_ev / max_ev < 1.0e-9 {
        return -1.0;
    }
    let dof = (3 * eval.inliers - 6).max(1) as f64;
    let residual_variance = (eval.squared_error / dof).max(1.0e-6);

    // Trace of bottom-right 3x3 block of `residual_variance * V * diag(1/evals) * V^T`
    // = residual_variance * sum_{r=3..6} sum_{k=0..6} V[r][k]^2 / evals[k].
    let mut trace_inv_pos = 0.0_f64;
    for r in 3..6 {
        for k in 0..6 {
            trace_inv_pos += (evecs[r][k] * evecs[r][k]) / evals[k];
        }
    }
    let trace = residual_variance * trace_inv_pos;
    if trace.is_finite() && trace >= 0.0 {
        trace
    } else {
        -1.0
    }
}

#[allow(clippy::too_many_arguments)]
pub fn evaluate_fixed_transform(
    tree: &FlatKdTree,
    source_xyz: &[f32],
    source_count: usize,
    target_xyz: &[f32],
    target_count: usize,
    source_to_target_col_major: &[f32; 16],
    max_correspondence_distance_m: f64,
    target_min_bound: [f32; 3],
    target_max_bound: [f32; 3],
    compute_covariance: bool,
) -> Result<LtSlamIcpEvalResult, &'static str> {
    if source_xyz.len() < source_count * 3 || target_xyz.len() < target_count * 3 {
        return Err("point buffer shorter than count * 3");
    }
    let mut eval = CorrespondenceEval::new();
    evaluate_correspondences(
        source_xyz,
        source_count,
        target_count,
        tree,
        source_to_target_col_major,
        max_correspondence_distance_m,
        target_min_bound,
        target_max_bound,
        &mut eval,
    );
    let pos_cov_trace = if compute_covariance && eval.inliers > 0 {
        compute_fixed_transform_covariance(&eval)
    } else {
        -1.0
    };
    Ok(LtSlamIcpEvalResult {
        fitness: eval.fitness,
        squared_error: eval.squared_error,
        pos_cov_trace,
        evaluated_points: eval.evaluated_points,
        inliers: eval.inliers,
        converged: u8::from(eval.converged),
        _pad: [0; 7],
    })
}

/// Gravity-preserving 4-DoF `(yaw, tx, ty, tz)` Huber Gauss-Newton ICP refinement,
/// matching `ICPLocalizer::alignPlanarConst` in `icp_localizer.cpp` verbatim.
#[allow(clippy::too_many_arguments)]
pub fn align_planar(
    tree: &FlatKdTree,
    source_xyz: &[f32],
    source_count: usize,
    target_xyz: &[f32],
    target_count: usize,
    guess_col_major: &[f32; 16],
    target_min_bound: [f32; 3],
    target_max_bound: [f32; 3],
    cfg: &LtSlamIcpPlanarConfig,
) -> Result<LtSlamIcpPlanarResult, &'static str> {
    if source_xyz.len() < source_count * 3 || target_xyz.len() < target_count * 3 {
        return Err("point buffer shorter than count * 3");
    }
    let mut out = LtSlamIcpPlanarResult {
        transform_col_major: *guess_col_major,
        ..Default::default()
    };

    if !col_major_is_finite(guess_col_major)
        || !(cfg.max_correspondence_distance_m > 0.0)
        || cfg.max_iterations <= 0
        || cfg.max_xy_m < 0.0
        || cfg.max_z_m < 0.0
        || cfg.max_yaw_rad < 0.0
        || !target_min_bound.iter().all(|v| v.is_finite())
        || !target_max_bound.iter().all(|v| v.is_finite())
        || !(target_min_bound[0] <= target_max_bound[0]
            && target_min_bound[1] <= target_max_bound[1]
            && target_min_bound[2] <= target_max_bound[2])
        || source_count < MIN_GICP_POINTS
        || target_count < MIN_GICP_POINTS
        || tree.is_empty()
    {
        return Ok(out);
    }

    let mut seed_eval = CorrespondenceEval::new();
    evaluate_correspondences(
        source_xyz,
        source_count,
        target_count,
        tree,
        guess_col_major,
        cfg.max_correspondence_distance_m,
        target_min_bound,
        target_max_bound,
        &mut seed_eval,
    );
    if !seed_eval.converged {
        out.evaluated_points = seed_eval.evaluated_points;
        out.inliers = seed_eval.inliers;
        out.fitness_score = seed_eval.fitness;
        out.iterations = 0;
        out.converged = 0;
        if cfg.compute_covariance != 0 && seed_eval.inliers > 0 {
            out.pos_cov_trace = compute_fixed_transform_covariance(&seed_eval);
        }
        return Ok(out);
    }

    let seed = *guess_col_major;
    let mut best = seed;
    let mut completed_iterations = 0i32;
    let max_distance_sq = cfg.max_correspondence_distance_m * cfg.max_correspondence_distance_m;
    let capped_error = |eval: &CorrespondenceEval| -> f64 {
        let overlap = (eval.inliers as f64) / (eval.evaluated_points as f64);
        overlap * eval.fitness + (1.0 - overlap) * max_distance_sq
    };

    let mut current_eval = CorrespondenceEval {
        matches: seed_eval.matches.clone(),
        evaluated_points: seed_eval.evaluated_points,
        inliers: seed_eval.inliers,
        squared_error: seed_eval.squared_error,
        fitness: seed_eval.fitness,
        converged: seed_eval.converged,
    };
    let mut candidate_eval = CorrespondenceEval::new();
    let mut best_error = capped_error(&current_eval);
    let huber_threshold = (0.5 * cfg.max_correspondence_distance_m).max(0.02);

    let mut current = seed;
    for _iter in 0..cfg.max_iterations {
        let mut hessian = [[0.0_f64; 4]; 4];
        let mut gradient = [0.0_f64; 4];
        let mut weighted_sq_err = 0.0_f64;
        let inliers = current_eval.matches.len() as i32;

        for m in &current_eval.matches {
            let s_base = (m.source_index as usize) * 3;
            let t_base = (m.target_index as usize) * 3;
            let res = [
                (target_xyz[t_base] - m.query[0]) as f64,
                (target_xyz[t_base + 1] - m.query[1]) as f64,
                (target_xyz[t_base + 2] - m.query[2]) as f64,
            ];
            let res_norm = norm3(res);
            let weight = if res_norm > huber_threshold {
                huber_threshold / res_norm
            } else {
                1.0
            };
            let rotated = rotate_point_col_major(
                &current,
                source_xyz[s_base],
                source_xyz[s_base + 1],
                source_xyz[s_base + 2],
            );
            let rx = rotated[0] as f64;
            let ry = rotated[1] as f64;

            // J = [[-ry, 1, 0, 0], [rx, 0, 1, 0], [0, 0, 0, 1]]
            hessian[0][0] += weight * (ry * ry + rx * rx);
            hessian[0][1] += weight * (-ry);
            hessian[0][2] += weight * rx;
            hessian[1][1] += weight;
            hessian[2][2] += weight;
            hessian[3][3] += weight;

            gradient[0] += weight * (-ry * res[0] + rx * res[1]);
            gradient[1] += weight * res[0];
            gradient[2] += weight * res[1];
            gradient[3] += weight * res[2];
            weighted_sq_err += weight * norm_sq3(res);
        }
        hessian[1][0] = hessian[0][1];
        hessian[2][0] = hessian[0][2];

        if inliers < (MIN_GICP_POINTS as i32)
            || !hessian.iter().all(|row| row.iter().all(|v| v.is_finite()))
            || !gradient.iter().all(|v| v.is_finite())
        {
            break;
        }
        let Some((evals, evecs)) = sym_eigen(&hessian) else {
            break;
        };
        let min_ev = evals[0];
        let max_ev = evals[3];
        if !min_ev.is_finite()
            || !max_ev.is_finite()
            || min_ev <= 0.0
            || max_ev <= 0.0
            || min_ev / max_ev < 1.0e-9
        {
            break;
        }

        let trans_hess = [
            [hessian[1][1], hessian[1][2], hessian[1][3]],
            [hessian[2][1], hessian[2][2], hessian[2][3]],
            [hessian[3][1], hessian[3][2], hessian[3][3]],
        ];
        let yaw_trans = [hessian[0][1], hessian[0][2], hessian[0][3]];
        let Some(solved_yt) = solve_spd_3x3(&trans_hess, yaw_trans) else {
            break;
        };
        let yaw_information = hessian[0][0] - dot3(yaw_trans, solved_yt);
        let residual_variance = weighted_sq_err / ((3 * inliers - 4).max(1) as f64);
        let yaw_variance = if yaw_information > 0.0 {
            residual_variance / yaw_information
        } else {
            f64::INFINITY
        };
        const MAX_YAW_STDDEV_RAD: f64 = 0.017_453_292_519_943_295;
        if !yaw_variance.is_finite() || yaw_variance < 0.0 || yaw_variance.sqrt() > MAX_YAW_STDDEV_RAD {
            break;
        }

        // delta = V * diag(1/evals) * V^T * gradient
        let mut delta = [0.0_f64; 4];
        for k in 0..4 {
            let mut vt_g = 0.0_f64;
            for r in 0..4 {
                vt_g += evecs[r][k] * gradient[r];
            }
            let scale = vt_g / evals[k];
            for r in 0..4 {
                delta[r] += evecs[r][k] * scale;
            }
        }
        if !delta.iter().all(|v| v.is_finite()) {
            break;
        }

        delta[0] = delta[0].clamp(-0.5 * cfg.max_yaw_rad, 0.5 * cfg.max_yaw_rad);
        let per_iter_xy = 0.5 * cfg.max_xy_m;
        let xy_norm = (delta[1] * delta[1] + delta[2] * delta[2]).sqrt();
        if xy_norm > per_iter_xy && xy_norm > 0.0 {
            let s = per_iter_xy / xy_norm;
            delta[1] *= s;
            delta[2] *= s;
        }
        delta[3] = delta[3].clamp(-0.5 * cfg.max_z_m, 0.5 * cfg.max_z_m);

        let (s64, c64) = delta[0].sin_cos();
        let mut candidate = current;
        // Left-multiply top-left 3x3 rotation by Z-yaw in f64 and re-orthonormalize
        // columns to prevent f32 drift across iterations.
        let mut cols = [[0.0_f64; 3]; 3];
        for col in 0..3 {
            let r0 = current[col * 4] as f64;
            let r1 = current[col * 4 + 1] as f64;
            let r2 = current[col * 4 + 2] as f64;
            cols[col] = [c64 * r0 - s64 * r1, s64 * r0 + c64 * r1, r2];
        }
        let n0 = (cols[0][0] * cols[0][0] + cols[0][1] * cols[0][1] + cols[0][2] * cols[0][2]).sqrt();
        if n0 > 1.0e-12 {
            for r in 0..3 {
                cols[0][r] /= n0;
            }
            let dot01 = cols[0][0] * cols[1][0] + cols[0][1] * cols[1][1] + cols[0][2] * cols[1][2];
            for r in 0..3 {
                cols[1][r] -= dot01 * cols[0][r];
            }
            let n1 = (cols[1][0] * cols[1][0] + cols[1][1] * cols[1][1] + cols[1][2] * cols[1][2]).sqrt();
            if n1 > 1.0e-12 {
                for r in 0..3 {
                    cols[1][r] /= n1;
                }
                cols[2] = [
                    cols[0][1] * cols[1][2] - cols[0][2] * cols[1][1],
                    cols[0][2] * cols[1][0] - cols[0][0] * cols[1][2],
                    cols[0][0] * cols[1][1] - cols[0][1] * cols[1][0],
                ];
            }
        }
        for col in 0..3 {
            candidate[col * 4] = cols[col][0] as f32;
            candidate[col * 4 + 1] = cols[col][1] as f32;
            candidate[col * 4 + 2] = cols[col][2] as f32;
        }
        candidate[12] += delta[1] as f32;
        candidate[13] += delta[2] as f32;
        candidate[14] += delta[3] as f32;

        let total_dx = (candidate[12] - seed[12]) as f64;
        let total_dy = (candidate[13] - seed[13]) as f64;
        let total_dz = (candidate[14] - seed[14]) as f64;
        // `correction_rotation = candidate_rot * seed_rot^T` -> `(0,0)` and `(1,0)` entries:
        let corr_r00 = (candidate[0] * seed[0] + candidate[4] * seed[4] + candidate[8] * seed[8]) as f64;
        let corr_r10 = (candidate[1] * seed[0] + candidate[5] * seed[4] + candidate[9] * seed[8]) as f64;
        let corr_yaw = corr_r10.atan2(corr_r00).abs();

        if !col_major_is_finite(&candidate)
            || (total_dx * total_dx + total_dy * total_dy).sqrt() > cfg.max_xy_m
            || total_dz.abs() > cfg.max_z_m
            || corr_yaw > cfg.max_yaw_rad
        {
            break;
        }

        evaluate_correspondences(
            source_xyz,
            source_count,
            target_count,
            tree,
            &candidate,
            cfg.max_correspondence_distance_m,
            target_min_bound,
            target_max_bound,
            &mut candidate_eval,
        );
        if !candidate_eval.converged {
            break;
        }
        completed_iterations += 1;
        let candidate_error = capped_error(&candidate_eval);
        if candidate_error <= best_error {
            best = candidate;
            best_error = candidate_error;
            current = candidate;
            std::mem::swap(&mut current_eval, &mut candidate_eval);
        } else {
            break;
        }
        let tail_norm = (delta[1] * delta[1] + delta[2] * delta[2] + delta[3] * delta[3]).sqrt();
        if delta[0].abs() < 1.0e-5 && tail_norm < 1.0e-4 {
            break;
        }
    }

    let mut snapped_to_seed = false;
    let best_dx = (best[12] - seed[12]) as f64;
    let best_dy = (best[13] - seed[13]) as f64;
    let best_dz = (best[14] - seed[14]) as f64;
    let best_r00 = (best[0] * seed[0] + best[4] * seed[4] + best[8] * seed[8]) as f64;
    let best_r10 = (best[1] * seed[0] + best[5] * seed[4] + best[9] * seed[8]) as f64;
    let best_yaw = best_r10.atan2(best_r00).abs();
    if (best_dx * best_dx + best_dy * best_dy).sqrt() < 0.002
        && best_dz.abs() < 0.002
        && best_yaw < 0.000_349_065_850_398_865_93
    {
        best = seed;
        snapped_to_seed = true;
    }

    let final_eval = if snapped_to_seed {
        &seed_eval
    } else {
        &current_eval
    };
    out.ok = u8::from(final_eval.converged);
    out.transform_col_major = best;
    out.evaluated_points = final_eval.evaluated_points;
    out.inliers = final_eval.inliers;
    out.fitness_score = final_eval.fitness;
    out.iterations = completed_iterations;
    out.converged = u8::from(final_eval.converged);
    out.pos_cov_trace = if cfg.compute_covariance != 0 {
        compute_fixed_transform_covariance(final_eval)
    } else {
        -1.0
    };
    Ok(out)
}

#[derive(Clone, Copy)]
struct SeedOutcome {
    fine_ok: bool,
    res: LtSlamIcpPlanarResult,
    support_ratio: f64,
    overlap_ratio: f64,
}

impl Default for SeedOutcome {
    fn default() -> Self {
        Self {
            fine_ok: false,
            res: LtSlamIcpPlanarResult::default(),
            support_ratio: -1.0,
            overlap_ratio: -1.0,
        }
    }
}

/// 7-offset bounded two-stage (coarse -> fine) planar seed verification with optional
/// scoped worker threads, deterministic best-offset selection, and capture-range check.
#[allow(clippy::too_many_arguments)]
pub fn verify_seed_planar<F>(
    tree: &FlatKdTree,
    source_xyz: &[f32],
    source_count: usize,
    target_xyz: &[f32],
    target_count: usize,
    guess_col_major: &[f32; 16],
    target_min_bound: [f32; 3],
    target_max_bound: [f32; 3],
    cfg: &LtSlamIcpSeedConfig,
    is_cancelled: &F,
) -> Result<LtSlamIcpSeedResult, &'static str>
where
    F: Fn() -> bool + Sync,
{
    if source_xyz.len() < source_count * 3 || target_xyz.len() < target_count * 3 {
        return Err("point buffer shorter than count * 3");
    }
    let mut out = LtSlamIcpSeedResult::default();
    if !col_major_is_finite(guess_col_major)
        || !(cfg.correspondence_distance_m > 0.0)
        || !cfg.correspondence_distance_m.is_finite()
        || !(cfg.coarse_distance_m > 0.0)
        || !cfg.coarse_distance_m.is_finite()
        || cfg.coarse_max_iterations <= 0
        || cfg.fine_max_iterations <= 0
        || cfg.max_xy_m < 0.0
        || cfg.max_z_m < 0.0
        || cfg.max_yaw_rad < 0.0
    {
        out.status = LT_SLAM_SEED_INVALID;
        return Ok(out);
    }

    let yaw_step = (cfg.max_yaw_rad / 3.0) as f32;
    let offsets: [[f32; 3]; 7] = [
        [0.0, 0.0, 0.0],
        [0.3, 0.0, 0.0],
        [-0.3, 0.0, 0.0],
        [0.0, 0.3, 0.0],
        [0.0, -0.3, 0.0],
        [0.0, 0.0, yaw_step],
        [0.0, 0.0, -yaw_step],
    ];
    let input_points = source_count as i32;
    let coarse_cfg = LtSlamIcpPlanarConfig {
        max_correspondence_distance_m: cfg.coarse_distance_m,
        max_xy_m: cfg.max_xy_m,
        max_z_m: cfg.max_z_m,
        max_yaw_rad: cfg.max_yaw_rad,
        max_iterations: cfg.coarse_max_iterations,
        compute_covariance: 0,
        _pad: [0; 3],
    };
    let fine_cfg = LtSlamIcpPlanarConfig {
        max_correspondence_distance_m: cfg.correspondence_distance_m,
        max_xy_m: cfg.max_xy_m,
        max_z_m: cfg.max_z_m,
        max_yaw_rad: cfg.max_yaw_rad,
        max_iterations: cfg.fine_max_iterations,
        compute_covariance: 1,
        _pad: [0; 3],
    };

    let eval_offset = |idx: usize| -> SeedOutcome {
        if is_cancelled() {
            return SeedOutcome::default();
        }
        let offset = offsets[idx];
        let mut seed = *guess_col_major;
        seed[12] += offset[0];
        seed[13] += offset[1];
        let c = offset[2].cos();
        let s = offset[2].sin();
        for col in 0..3 {
            let r0 = guess_col_major[col * 4];
            let r1 = guess_col_major[col * 4 + 1];
            seed[col * 4] = c * r0 - s * r1;
            seed[col * 4 + 1] = s * r0 + c * r1;
        }
        let coarse = align_planar(
            tree,
            source_xyz,
            source_count,
            target_xyz,
            target_count,
            &seed,
            target_min_bound,
            target_max_bound,
            &coarse_cfg,
        )
        .unwrap_or_default();
        if is_cancelled() {
            return SeedOutcome::default();
        }
        let (fine_ok, final_res) = if coarse.ok != 0 {
            let fine = align_planar(
                tree,
                source_xyz,
                source_count,
                target_xyz,
                target_count,
                &coarse.transform_col_major,
                target_min_bound,
                target_max_bound,
                &fine_cfg,
            )
            .unwrap_or_default();
            (fine.ok != 0, fine)
        } else {
            (false, coarse)
        };
        let support_ratio = if input_points > 0 {
            (final_res.evaluated_points as f64) / (input_points as f64)
        } else {
            -1.0
        };
        let overlap_ratio = if final_res.evaluated_points > 0 && final_res.inliers >= 0 {
            (final_res.inliers as f64) / (final_res.evaluated_points as f64)
        } else {
            -1.0
        };
        SeedOutcome {
            fine_ok,
            res: final_res,
            support_ratio,
            overlap_ratio,
        }
    };

    let workers = offsets.len().min(cfg.num_threads.max(1) as usize);
    let mut outcomes = [SeedOutcome::default(); 7];
    if workers <= 1 {
        for (i, slot) in outcomes.iter_mut().enumerate() {
            if is_cancelled() {
                out.status = LT_SLAM_SEED_CANCELLED;
                return Ok(out);
            }
            *slot = eval_offset(i);
        }
    } else {
        let slots: [Mutex<SeedOutcome>; 7] =
            std::array::from_fn(|_| Mutex::new(SeedOutcome::default()));
        let next = AtomicUsize::new(0);
        std::thread::scope(|scope| {
            let run_worker = || {
                while !is_cancelled() {
                    let i = next.fetch_add(1, AtomicOrdering::Relaxed);
                    if i >= offsets.len() {
                        break;
                    }
                    let outcome = eval_offset(i);
                    if let Ok(mut guard) = slots[i].lock() {
                        *guard = outcome;
                    }
                }
            };
            for _ in 1..workers {
                scope.spawn(run_worker);
            }
            run_worker();
        });
        for (i, slot) in outcomes.iter_mut().enumerate() {
            if let Ok(guard) = slots[i].lock() {
                *slot = *guard;
            }
        }
    }

    if is_cancelled() {
        out.status = LT_SLAM_SEED_CANCELLED;
        return Ok(out);
    }

    let corr_sq = cfg.correspondence_distance_m * cfg.correspondence_distance_m;
    let mut best_error = f64::INFINITY;
    let mut best_idx: Option<usize> = None;
    for (i, outcome) in outcomes.iter().enumerate() {
        let passes = outcome.fine_ok
            && outcome.res.converged != 0
            && outcome.res.fitness_score >= 0.0
            && outcome.res.fitness_score <= cfg.max_seed_mse
            && outcome.overlap_ratio >= cfg.min_overlap_ratio;
        if !passes {
            continue;
        }
        let error =
            outcome.overlap_ratio * outcome.res.fitness_score + (1.0 - outcome.overlap_ratio) * corr_sq;
        if error < best_error {
            best_error = error;
            best_idx = Some(i);
        }
    }

    let fill_from = |dst: &mut LtSlamIcpSeedResult, src: &SeedOutcome| {
        dst.fitness_score = src.res.fitness_score;
        dst.pos_cov_trace = src.res.pos_cov_trace;
        dst.support_ratio = src.support_ratio;
        dst.overlap_inlier_ratio = src.overlap_ratio;
        dst.iterations = src.res.iterations;
        dst.inliers = src.res.inliers;
        dst.input_points = input_points;
        dst.evaluated_points = src.res.evaluated_points;
        dst.converged = src.res.converged;
    };

    let Some(idx) = best_idx else {
        fill_from(&mut out, &outcomes[outcomes.len() - 1]);
        out.status = LT_SLAM_SEED_QUALITY_REJECTED;
        return Ok(out);
    };

    let best = &outcomes[idx];
    fill_from(&mut out, best);
    out.transform_col_major = best.res.transform_col_major;

    // A better match outside the hint's capture range invalidates the hint rather than
    // promoting a worse in-range false minimum.
    let dx = best.res.transform_col_major[12] - guess_col_major[12];
    let dy = best.res.transform_col_major[13] - guess_col_major[13];
    let dz = best.res.transform_col_major[14] - guess_col_major[14];
    let r00 = best.res.transform_col_major[0] * guess_col_major[0]
        + best.res.transform_col_major[4] * guess_col_major[4]
        + best.res.transform_col_major[8] * guess_col_major[8];
    let r10 = best.res.transform_col_major[1] * guess_col_major[0]
        + best.res.transform_col_major[5] * guess_col_major[4]
        + best.res.transform_col_major[9] * guess_col_major[8];
    let xy_norm = ((dx * dx + dy * dy).sqrt()) as f64;
    let yaw = (r10.atan2(r00).abs()) as f64;
    if xy_norm > cfg.max_xy_m || (dz.abs() as f64) > cfg.max_z_m || yaw > cfg.max_yaw_rad {
        out.status = LT_SLAM_SEED_OUTSIDE_SEARCH;
    } else {
        out.status = LT_SLAM_SEED_OK;
    }
    Ok(out)
}
