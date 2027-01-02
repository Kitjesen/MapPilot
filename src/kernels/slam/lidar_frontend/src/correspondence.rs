//! Batch scan-to-map correspondence evaluation, GenZ-LIO hybrid point/plane
//! matching, 6-DoF localizability eigensolver, and fused IEKF pose6/full21
//! normal-equation accumulation (`#![forbid(unsafe_code)]`, `std`-only).
//!
//! Queries `IkdMap` (`VoxelMap`) directly inside Rust.

#![forbid(unsafe_code)]

use crate::deskew::{LtSlamExtrinsic, LtSlamPoint};
use crate::esekf::{full21_iter_step, skew3, LtSlamEskfState, STATE_DIM};
use crate::icp_core::scaled_plane_information;
use crate::ikd_map::{IkdMap, LtSlamHybridMapPoint};
use crate::math::{
    add3, dot3, is_finite3, is_finite_mat3, mat3_mul, mat3_vec, norm3, norm_sq3,
    quat_wxyz_to_rot, row_major_to_mat3, scale3, sub3, sym_eigen,
};
use crate::voxel_map::{CompactPlane, PlaneMatchQuery};

pub const LT_SLAM_LOCALIZABILITY_OBSERVABLE: u8 = 0;
pub const LT_SLAM_LOCALIZABILITY_PARTIAL: u8 = 1;
pub const LT_SLAM_LOCALIZABILITY_UNOBSERVABLE: u8 = 2;

const MIN_ALIGNMENT_COS80: f64 = 0.17364817766693033;
const UNOBSERVABLE_REL_INFO: f64 = 1.0e-4;
const PARTIAL_REL_INFO: f64 = 0.02;
const PARALLEL_SCAN_THRESHOLD: usize = 512;

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamLocalizabilityResult {
    pub condition_number: f64,
    pub min_eigenvalue: f64,
    pub max_eigenvalue: f64,
    pub rotation_scale_m: f64,
    pub eigenvalues: [f64; 6],
    /// 6 modes x 6 axes, row-major `[mode * 6 + axis]`.
    pub principal_directions: [f64; 36],
    pub support_ratios: [f64; 6],
    pub degenerate_dof_count: i32,
    pub available: u8,
    pub detected: u8,
    /// `0 = OBSERVABLE`, `1 = PARTIAL`, `2 = UNOBSERVABLE`.
    pub categories: [u8; 6],
    pub _pad: [u8; 4],
}

impl Default for LtSlamLocalizabilityResult {
    fn default() -> Self {
        Self {
            condition_number: 0.0,
            min_eigenvalue: 0.0,
            max_eigenvalue: 0.0,
            rotation_scale_m: 0.0,
            eigenvalues: [0.0; 6],
            principal_directions: [0.0; 36],
            support_ratios: [0.0; 6],
            degenerate_dof_count: 0,
            available: 0,
            detected: 0,
            categories: [0; 6],
            _pad: [0; 4],
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamMatchParams {
    pub neighbor_max_dist2: f64,
    pub plane_fit_rmse_threshold: f64,
    pub lidar_prior_scale: f64,
    pub hybrid_point_weight: f64,
    pub hybrid_point_initial_threshold_m: f64,
    pub matching_deviation_q_wxyz: [f64; 4],
    pub matching_deviation_t: [f64; 3],
    pub knn: i32,
    pub iteration_index: i32,
    pub hybrid_enabled: u8,
    pub correspondence_pruning_enabled: u8,
    pub kd_research_en: u8,
    pub _pad: [u8; 5],
}

impl Default for LtSlamMatchParams {
    fn default() -> Self {
        Self {
            neighbor_max_dist2: 5.0,
            plane_fit_rmse_threshold: 0.05,
            lidar_prior_scale: 0.001,
            hybrid_point_weight: 0.05,
            hybrid_point_initial_threshold_m: 0.5,
            matching_deviation_q_wxyz: [1.0, 0.0, 0.0, 0.0],
            matching_deviation_t: [0.0; 3],
            knn: 5,
            iteration_index: 0,
            hybrid_enabled: 0,
            correspondence_pruning_enabled: 0,
            kd_research_en: 1,
            _pad: [0; 5],
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct LtSlamMatchEvalResult {
    /// Row-major 6x6 `H^T W H`.
    pub hth_rm: [f64; 36],
    /// `6x1` `H^T W (-z)`.
    pub htr: [f64; 6],
    pub effective_count: usize,
    pub plane_match_count: usize,
    pub point_match_count: usize,
    pub linearization_all_coincident: u8,
    pub _pad: [u8; 7],
}

impl Default for LtSlamMatchEvalResult {
    fn default() -> Self {
        Self {
            hth_rm: [0.0; 36],
            htr: [0.0; 6],
            effective_count: 0,
            plane_match_count: 0,
            point_match_count: 0,
            linearization_all_coincident: 0,
            _pad: [0; 7],
        }
    }
}

// ============================================================================
// 1. 6-DoF Localizability Analysis (`Localizability.hpp`)
// ============================================================================

/// Weighted 6x6 information eigensolver and degeneracy diagnostics in IMU axes,
/// matching `Localizability.hpp::analyzeLocalizability`.
pub fn analyze_localizability(
    pose_jacobian_rm: &[f64],
    inverse_variances: &[f64],
    row_count: usize,
    world_from_imu_rm: &[f64; 9],
) -> LtSlamLocalizabilityResult {
    let mut result = LtSlamLocalizabilityResult::default();
    if row_count < 10
        || pose_jacobian_rm.len() < row_count * 6
        || inverse_variances.len() < row_count
    {
        return result;
    }
    let r_wi = row_major_to_mat3(world_from_imu_rm);
    if !is_finite_mat3(&r_wi) {
        return result;
    }

    let mut weight_sum = 0.0_f64;
    let mut raw_m = [[0.0_f64; 6]; 6];

    // Pass 1: accumulate symmetric 6x6 normal matrix using 2-wide SSE2-friendly row blocks.
    // Because `w > 0.0` is finite, any non-finite `h[k]` propagates NaN/+Inf into `raw_m[k][k]`
    // and is caught after the loop without 6 per-row `is_finite()` checks.
    let h_slice = &pose_jacobian_rm[..row_count * 6];
    let w_slice = &inverse_variances[..row_count];
    for (h, &w) in h_slice.chunks_exact(6).zip(w_slice.iter()) {
        if !(w > 0.0 && w < f64::INFINITY) {
            return result;
        }
        weight_sum += w;
        let w0 = w * h[0];
        let w1 = w * h[1];
        let w2 = w * h[2];
        let w3 = w * h[3];
        let w4 = w * h[4];
        let w5 = w * h[5];
        for c in 0..6 {
            let hc = h[c];
            raw_m[0][c] += w0 * hc;
            raw_m[1][c] += w1 * hc;
        }
        for c in 2..6 {
            let hc = h[c];
            raw_m[2][c] += w2 * hc;
            raw_m[3][c] += w3 * hc;
        }
        for c in 4..6 {
            let hc = h[c];
            raw_m[4][c] += w4 * hc;
            raw_m[5][c] += w5 * hc;
        }
    }
    for r in 0..6 {
        for c in 0..r {
            raw_m[r][c] = raw_m[c][r];
        }
    }
    if !(raw_m[0][0].is_finite()
        && raw_m[1][1].is_finite()
        && raw_m[2][2].is_finite()
        && raw_m[3][3].is_finite()
        && raw_m[4][4].is_finite()
        && raw_m[5][5].is_finite())
    {
        return result;
    }
    let rotation_energy = raw_m[0][0] + raw_m[1][1] + raw_m[2][2];
    let translation_energy = raw_m[3][3] + raw_m[4][4] + raw_m[5][5];
    if !weight_sum.is_finite()
        || !rotation_energy.is_finite()
        || !translation_energy.is_finite()
        || !(translation_energy > 0.0)
    {
        return result;
    }

    let rotation_scale = if rotation_energy > translation_energy * 1.0e-12 {
        (rotation_energy / translation_energy).sqrt()
    } else {
        1.0
    };
    let inv_rot_scale = 1.0 / rotation_scale;
    let inv_rot_sq = inv_rot_scale * inv_rot_scale;
    let inv_w_sum = 1.0 / weight_sum;

    // Exact congruence: `information = (1 / weight_sum) * A * raw_m * A^T`
    // where `A = diag(inv_rot_scale * I_3, R_wi^T)`.
    let mut information = [[0.0_f64; 6]; 6];
    let rr_scale = inv_rot_sq * inv_w_sum;
    for r in 0..3 {
        for c in 0..3 {
            information[r][c] = raw_m[r][c] * rr_scale;
        }
    }
    let rt_scale = inv_rot_scale * inv_w_sum;
    for r in 0..3 {
        for c in 0..3 {
            let v = (raw_m[r][3] * r_wi[0][c]
                + raw_m[r][4] * r_wi[1][c]
                + raw_m[r][5] * r_wi[2][c])
                * rt_scale;
            information[r][3 + c] = v;
            information[3 + c][r] = v;
        }
    }
    let mut mtt_r = [[0.0_f64; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            mtt_r[r][c] = raw_m[3 + r][3] * r_wi[0][c]
                + raw_m[3 + r][4] * r_wi[1][c]
                + raw_m[3 + r][5] * r_wi[2][c];
        }
    }
    for r in 0..3 {
        for c in r..3 {
            let v = (r_wi[0][r] * mtt_r[0][c]
                + r_wi[1][r] * mtt_r[1][c]
                + r_wi[2][r] * mtt_r[2][c])
                * inv_w_sum;
            information[3 + r][3 + c] = v;
            information[3 + c][3 + r] = v;
        }
    }

    let Some((evals, evecs)) = sym_eigen::<6>(&information) else {
        return result;
    };
    if !evals.iter().all(|v| v.is_finite()) || !(evals[5] > 0.0) {
        return result;
    }

    result.rotation_scale_m = rotation_scale;
    result.min_eigenvalue = evals[0].max(0.0);
    result.max_eigenvalue = evals[5];
    result.condition_number = if result.min_eigenvalue > result.max_eigenvalue * 1.0e-12 {
        result.max_eigenvalue / result.min_eigenvalue
    } else {
        f64::INFINITY
    };

    // Pre-transform all 6 principal directions back into raw Jacobian coordinates:
    // `dot(A * h, dir) == dot(h, A^T * dir)`.
    let mut dirs = [[0.0_f64; 6]; 6];
    let mut u_dirs = [[0.0_f64; 6]; 6];
    for mode in 0..6 {
        let dir = [
            evecs[0][mode],
            evecs[1][mode],
            evecs[2][mode],
            evecs[3][mode],
            evecs[4][mode],
            evecs[5][mode],
        ];
        dirs[mode] = dir;
        u_dirs[mode] = [
            dir[0] * inv_rot_scale,
            dir[1] * inv_rot_scale,
            dir[2] * inv_rot_scale,
            r_wi[0][0] * dir[3] + r_wi[0][1] * dir[4] + r_wi[0][2] * dir[5],
            r_wi[1][0] * dir[3] + r_wi[1][1] * dir[4] + r_wi[1][2] * dir[5],
            r_wi[2][0] * dir[3] + r_wi[2][1] * dir[4] + r_wi[2][2] * dir[5],
        ];
    }

    let mut ortho = true;
    for r in 0..3 {
        for c in r..3 {
            let d = r_wi[0][r] * r_wi[0][c] + r_wi[1][r] * r_wi[1][c] + r_wi[2][r] * r_wi[2][c];
            let target = if r == c { 1.0 } else { 0.0 };
            if (d - target).abs() > 1.0e-11 {
                ortho = false;
            }
        }
    }

    // Pass 2: transposed `u_t[axis][mode]` layout enables 2-wide SSE2 auto-vectorization
    // across all 6 eigenmodes simultaneously with branchless support accumulation.
    let cos80_sq = MIN_ALIGNMENT_COS80 * MIN_ALIGNMENT_COS80;
    let mut ut = [[0.0_f64; 6]; 6];
    for axis in 0..6 {
        for mode in 0..6 {
            ut[axis][mode] = u_dirs[mode][axis];
        }
    }
    let (ut0, ut1, ut2, ut3, ut4, ut5) = (ut[0], ut[1], ut[2], ut[3], ut[4], ut[5]);
    let mut supports = [0.0_f64; 6];

    if ortho {
        for (h, &w) in h_slice.chunks_exact(6).zip(w_slice.iter()) {
            let (h0, h1, h2, h3, h4, h5) = (h[0], h[1], h[2], h[3], h[4], h[5]);
            let norm_sq =
                (h0 * h0 + h1 * h1 + h2 * h2) * inv_rot_sq + (h3 * h3 + h4 * h4 + h5 * h5);
            if norm_sq > 0.0 {
                let thresh = norm_sq * cos80_sq;
                for m in 0..6 {
                    let d = h0 * ut0[m]
                        + h1 * ut1[m]
                        + h2 * ut2[m]
                        + h3 * ut3[m]
                        + h4 * ut4[m]
                        + h5 * ut5[m];
                    supports[m] += if d * d >= thresh { w } else { 0.0 };
                }
            }
        }
    } else {
        for (h, &w) in h_slice.chunks_exact(6).zip(w_slice.iter()) {
            let (h0, h1, h2, h3, h4, h5) = (h[0], h[1], h[2], h[3], h[4], h[5]);
            let s3 = h3 * r_wi[0][0] + h4 * r_wi[1][0] + h5 * r_wi[2][0];
            let s4 = h3 * r_wi[0][1] + h4 * r_wi[1][1] + h5 * r_wi[2][1];
            let s5 = h3 * r_wi[0][2] + h4 * r_wi[1][2] + h5 * r_wi[2][2];
            let norm_sq =
                (h0 * h0 + h1 * h1 + h2 * h2) * inv_rot_sq + (s3 * s3 + s4 * s4 + s5 * s5);
            if norm_sq > 0.0 {
                let thresh = norm_sq * cos80_sq;
                for m in 0..6 {
                    let d = h0 * ut0[m]
                        + h1 * ut1[m]
                        + h2 * ut2[m]
                        + h3 * ut3[m]
                        + h4 * ut4[m]
                        + h5 * ut5[m];
                    supports[m] += if d * d >= thresh { w } else { 0.0 };
                }
            }
        }
    }

    for mode in 0..6 {
        let value = evals[mode].max(0.0);
        let rel_info = value / result.max_eigenvalue;
        let support_ratio = supports[mode] * inv_w_sum;
        result.eigenvalues[mode] = value;
        result.support_ratios[mode] = support_ratio;
        result.principal_directions[mode * 6..(mode + 1) * 6].copy_from_slice(&dirs[mode]);

        let category = if rel_info <= UNOBSERVABLE_REL_INFO || support_ratio < 0.01 {
            LT_SLAM_LOCALIZABILITY_UNOBSERVABLE
        } else if rel_info < PARTIAL_REL_INFO || support_ratio < 0.1 {
            LT_SLAM_LOCALIZABILITY_PARTIAL
        } else {
            LT_SLAM_LOCALIZABILITY_OBSERVABLE
        };
        result.categories[mode] = category;
        if category != LT_SLAM_LOCALIZABILITY_OBSERVABLE {
            result.degenerate_dof_count += 1;
        }
    }

    result.available = 1;
    result.detected = u8::from(result.degenerate_dof_count > 0);
    result
}

// ============================================================================
// 2. GenZ-LIO Hybrid Point Correspondence (`HybridCorrespondence.hpp`)
// ============================================================================

#[inline]
pub fn hybrid_point_gate_squared(
    point_lidar: [f64; 3],
    correction_q_wxyz: [f64; 4],
    correction_t: [f64; 3],
    initial_threshold: f64,
) -> f64 {
    let range = norm3(point_lidar).clamp(0.1, 100.0);
    let v_norm = (correction_q_wxyz[1] * correction_q_wxyz[1]
        + correction_q_wxyz[2] * correction_q_wxyz[2]
        + correction_q_wxyz[3] * correction_q_wxyz[3])
        .sqrt();
    let angle = 2.0 * v_norm.atan2(correction_q_wxyz[0].abs());
    let rotation_motion = 2.0 * range * (0.5 * angle).sin();
    let motion = norm3(correction_t) + rotation_motion;
    let sigma = initial_threshold.max(motion);
    2.5 * 2.5 * sigma * sigma
}

#[inline]
pub fn hybrid_discretization_variance(candidate_roots: usize, candidate_points: usize) -> f64 {
    if candidate_points > 0 {
        (candidate_roots as f64) / (candidate_points as f64)
    } else {
        0.0
    }
}

#[derive(Clone, Copy, Debug)]
pub enum LinearizeResult {
    Valid {
        direction: [f64; 3],
        residual: f64,
        variance: f64,
    },
    Rejected {
        residual: f64,
        coincident: bool,
    },
}

#[inline]
pub fn linearize_hybrid_point(
    query: [f64; 3],
    target: &LtSlamHybridMapPoint,
    sensor_cov_rm: &[f64; 9],
    discretization_variance: f64,
    weight: f64,
) -> LinearizeResult {
    let diff = sub3(query, target.position);
    let residual = norm3(diff);
    if !(residual > 1.0e-9) || !residual.is_finite() {
        return LinearizeResult::Rejected {
            residual,
            coincident: residual.is_finite() && residual <= 1.0e-9,
        };
    }
    let direction = scale3(diff, 1.0 / residual);
    let mut quad = 0.0_f64;
    for r in 0..3 {
        let base = r * 3;
        let row_dot = (sensor_cov_rm[base] + target.covariance[base]) * direction[0]
            + (sensor_cov_rm[base + 1] + target.covariance[base + 1]) * direction[1]
            + (sensor_cov_rm[base + 2] + target.covariance[base + 2]) * direction[2];
        quad += direction[r] * row_dot;
    }
    if !(weight > 0.0) || !weight.is_finite() {
        return LinearizeResult::Rejected {
            residual,
            coincident: false,
        };
    }
    let variance = (quad + discretization_variance) / weight.max(1.0e-6);
    if variance > 0.0 && variance.is_finite() {
        LinearizeResult::Valid {
            direction,
            residual,
            variance,
        }
    } else {
        LinearizeResult::Rejected {
            residual,
            coincident: false,
        }
    }
}

// ============================================================================
// 3. Matching-Point Pose Covariance & Map Point Covariance Helper
// ============================================================================

#[derive(Clone, Copy)]
struct PoseCovBlocks {
    p_rr: [[f64; 3]; 3],
    p_rt: [[f64; 3]; 3],
    p_tr: [[f64; 3]; 3],
    p_tt: [[f64; 3]; 3],
}

impl PoseCovBlocks {
    #[inline]
    fn from_state_cov(state_cov_21_rm: &[f64; STATE_DIM * STATE_DIM]) -> Self {
        let mut p_rr = [[0.0; 3]; 3];
        let mut p_rt = [[0.0; 3]; 3];
        let mut p_tr = [[0.0; 3]; 3];
        let mut p_tt = [[0.0; 3]; 3];
        for r in 0..3 {
            let row_r = r * STATE_DIM;
            let row_t = (r + 3) * STATE_DIM;
            for c in 0..3 {
                p_rr[r][c] = state_cov_21_rm[row_r + c];
                p_rt[r][c] = state_cov_21_rm[row_r + c + 3];
                p_tr[r][c] = state_cov_21_rm[row_t + c];
                p_tt[r][c] = state_cov_21_rm[row_t + c + 3];
            }
        }
        Self { p_rr, p_rt, p_tr, p_tt }
    }

    /// Evaluates `J * P[0..6, 0..6] * J^T` for `J = [A, I_3]` where `A = -R_wb * [p_imu]_x`:
    /// `A * P_rr * A^T + A * P_rt + P_tr * A^T + P_tt` (72 mul-adds vs 162 for dense 3x6x6).
    #[inline]
    fn eval(&self, point_imu: [f64; 3], r_wb: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
        let sk = skew3(point_imu);
        let r_sk = mat3_mul(r_wb, &sk);
        let a = [
            [-r_sk[0][0], -r_sk[0][1], -r_sk[0][2]],
            [-r_sk[1][0], -r_sk[1][1], -r_sk[1][2]],
            [-r_sk[2][0], -r_sk[2][1], -r_sk[2][2]],
        ];
        let mut ap_rr = [[0.0_f64; 3]; 3];
        let mut ap_rt = [[0.0_f64; 3]; 3];
        for r in 0..3 {
            let (a0, a1, a2) = (a[r][0], a[r][1], a[r][2]);
            for c in 0..3 {
                ap_rr[r][c] = a0 * self.p_rr[0][c] + a1 * self.p_rr[1][c] + a2 * self.p_rr[2][c];
                ap_rt[r][c] = a0 * self.p_rt[0][c] + a1 * self.p_rt[1][c] + a2 * self.p_rt[2][c];
            }
        }
        let mut out = [[0.0_f64; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                let (ac0, ac1, ac2) = (a[c][0], a[c][1], a[c][2]);
                let aa = ap_rr[r][0] * ac0 + ap_rr[r][1] * ac1 + ap_rr[r][2] * ac2;
                let tr_at = self.p_tr[r][0] * ac0 + self.p_tr[r][1] * ac1 + self.p_tr[r][2] * ac2;
                out[r][c] = aa + ap_rt[r][c] + tr_at + self.p_tt[r][c];
            }
        }
        out
    }
}

/// Exact `ProbabilityPlane.hpp::matchingPointPoseCovariance`:
/// `J = [-R_wb * [p_imu]_x, I_3]`, returns `J * P[0..6, 0..6] * J^T` (3x3 row-major).
#[inline]
pub fn matching_point_pose_covariance(
    point_imu: [f64; 3],
    r_wb: &[[f64; 3]; 3],
    state_cov_21_rm: &[f64; STATE_DIM * STATE_DIM],
) -> [[f64; 3]; 3] {
    PoseCovBlocks::from_state_cov(state_cov_21_rm).eval(point_imu, r_wb)
}

/// Computes the world-frame anisotropic LiDAR measurement covariance for one return:
/// `cov_w = sigma_p^2 * I_3 + (sigma_r^2 - sigma_p^2) * d_w * d_w^T`,
/// where `d_w = R_wl * p_lidar / ||p_lidar||` and `sigma_p = ||p_lidar|| * sin(angle_sigma)`.
#[inline]
pub fn anisotropic_world_covariance(
    point_lidar: [f64; 3],
    r_wl: &[[f64; 3]; 3],
    range_sigma_m: f64,
    sin_angle_sigma: f64,
) -> [f64; 9] {
    let r2 = norm_sq3(point_lidar);
    if !r2.is_finite() || !(r2 > 1.0e-12) {
        return [0.0; 9];
    }
    let r = r2.sqrt();
    let inv_r = 1.0 / r;
    let d_l = [
        point_lidar[0] * inv_r,
        point_lidar[1] * inv_r,
        point_lidar[2] * inv_r,
    ];
    let d_w = mat3_vec(r_wl, d_l);
    let sigma_r2 = range_sigma_m * range_sigma_m;
    let perp = r * sin_angle_sigma;
    let sigma_p2 = perp * perp;
    let diff = sigma_r2 - sigma_p2;
    let d00 = diff * d_w[0] * d_w[0];
    let d01 = diff * d_w[0] * d_w[1];
    let d02 = diff * d_w[0] * d_w[2];
    let d11 = diff * d_w[1] * d_w[1];
    let d12 = diff * d_w[1] * d_w[2];
    let d22 = diff * d_w[2] * d_w[2];
    [
        sigma_p2 + d00,
        d01,
        d02,
        d01,
        sigma_p2 + d11,
        d12,
        d02,
        d12,
        sigma_p2 + d22,
    ]
}

/// Anisotropic scan-match covariance floored at `min_var` so close-range walls
/// (elevator cabins, stairwells) do not collapse below `lidar_prior_scale` and
/// over-tighten plane gates or hybrid weights, while far grazing returns retain
/// full angular down-weighting.
#[inline]
fn match_aniso_cov(
    point_lidar: [f64; 3],
    r_wl: &[[f64; 3]; 3],
    range_sigma_m: f64,
    sin_angle_sigma: f64,
    min_var: f64,
) -> [f64; 9] {
    let r2 = norm_sq3(point_lidar);
    if !r2.is_finite() || !(r2 > 1.0e-12) {
        return [min_var, 0.0, 0.0, 0.0, min_var, 0.0, 0.0, 0.0, min_var];
    }
    let r = r2.sqrt();
    let inv_r = 1.0 / r;
    let d_w = mat3_vec(
        r_wl,
        [
            point_lidar[0] * inv_r,
            point_lidar[1] * inv_r,
            point_lidar[2] * inv_r,
        ],
    );
    let sigma_r2 = (range_sigma_m * range_sigma_m).max(min_var);
    let perp = r * sin_angle_sigma;
    let sigma_p2 = (perp * perp).max(min_var);
    let diff = sigma_r2 - sigma_p2;
    let d00 = diff * d_w[0] * d_w[0];
    let d01 = diff * d_w[0] * d_w[1];
    let d02 = diff * d_w[0] * d_w[2];
    let d11 = diff * d_w[1] * d_w[1];
    let d12 = diff * d_w[1] * d_w[2];
    let d22 = diff * d_w[2] * d_w[2];
    [
        sigma_p2 + d00,
        d01,
        d02,
        d01,
        sigma_p2 + d11,
        d12,
        d02,
        d12,
        sigma_p2 + d22,
    ]
}

/// Same as `compute_map_point_covariances_aniso`, but floors the anisotropic
/// sensor covariance at `lidar_prior_scale` so near-range voxel planes match the
/// query-side `match_aniso_cov` floor instead of collapsing to ~1e-5 m^2.
pub fn compute_map_point_covariances_aniso_floored(
    lidar_points: &[LtSlamPoint],
    extrinsic: &LtSlamExtrinsic,
    state: &LtSlamEskfState,
    lidar_prior_scale: f64,
    range_sigma_m: f64,
    angle_sigma_deg: f64,
    covs_rm_out: &mut [f64],
) -> Result<(), &'static str> {
    compute_map_point_covariances_impl(
        lidar_points,
        extrinsic,
        state,
        lidar_prior_scale,
        range_sigma_m,
        angle_sigma_deg,
        lidar_prior_scale,
        covs_rm_out,
    )
}

fn compute_map_point_covariances_impl(
    lidar_points: &[LtSlamPoint],
    extrinsic: &LtSlamExtrinsic,
    state: &LtSlamEskfState,
    lidar_prior_scale: f64,
    range_sigma_m: f64,
    angle_sigma_deg: f64,
    aniso_floor_var: f64,
    covs_rm_out: &mut [f64],
) -> Result<(), &'static str> {
    if covs_rm_out.len() < lidar_points.len() * 9 {
        return Err("covs_rm_out shorter than point_count * 9");
    }
    if !lidar_prior_scale.is_finite()
        || !range_sigma_m.is_finite()
        || range_sigma_m < 0.0
        || !angle_sigma_deg.is_finite()
        || angle_sigma_deg < 0.0
    {
        return Err("non-finite or negative lidar covariance parameter");
    }
    let r_il = row_major_to_mat3(&extrinsic.r_il);
    let r_wb = quat_wxyz_to_rot(state.q_wxyz).ok_or("invalid state quaternion")?;
    if !is_finite_mat3(&r_il) || !is_finite3(extrinsic.t_il) {
        return Err("non-finite extrinsic");
    }
    let r_wl = mat3_mul(&r_wb, &r_il);
    let use_aniso = range_sigma_m > 0.0 && angle_sigma_deg > 0.0;
    let sin_ang = if use_aniso {
        angle_sigma_deg.to_radians().sin()
    } else {
        0.0
    };

    let pose_cov_blocks = PoseCovBlocks::from_state_cov(&state.cov);
    for (i, pt) in lidar_points.iter().enumerate() {
        let p_lidar = [pt.x as f64, pt.y as f64, pt.z as f64];
        let p_imu = add3(mat3_vec(&r_il, p_lidar), extrinsic.t_il);
        let pose_cov = pose_cov_blocks.eval(p_imu, &r_wb);
        let sensor_cov = if use_aniso {
            if aniso_floor_var > 0.0 {
                match_aniso_cov(p_lidar, &r_wl, range_sigma_m, sin_ang, aniso_floor_var)
            } else {
                anisotropic_world_covariance(p_lidar, &r_wl, range_sigma_m, sin_ang)
            }
        } else {
            [
                lidar_prior_scale,
                0.0,
                0.0,
                0.0,
                lidar_prior_scale,
                0.0,
                0.0,
                0.0,
                lidar_prior_scale,
            ]
        };
        let dst = &mut covs_rm_out[i * 9..(i + 1) * 9];
        for r in 0..3 {
            for c in 0..3 {
                let base = r * 3 + c;
                dst[base] = sensor_cov[base] + 0.5 * (pose_cov[r][c] + pose_cov[c][r]);
            }
        }
    }
    Ok(())
}

pub fn compute_map_point_covariances_aniso(
    lidar_points: &[LtSlamPoint],
    extrinsic: &LtSlamExtrinsic,
    state: &LtSlamEskfState,
    lidar_prior_scale: f64,
    range_sigma_m: f64,
    angle_sigma_deg: f64,
    covs_rm_out: &mut [f64],
) -> Result<(), &'static str> {
    compute_map_point_covariances_impl(
        lidar_points,
        extrinsic,
        state,
        lidar_prior_scale,
        range_sigma_m,
        angle_sigma_deg,
        0.0,
        covs_rm_out,
    )
}

pub fn compute_map_point_covariances(
    lidar_points: &[LtSlamPoint],
    extrinsic: &LtSlamExtrinsic,
    state: &LtSlamEskfState,
    lidar_prior_scale: f64,
    covs_rm_out: &mut [f64],
) -> Result<(), &'static str> {
    compute_map_point_covariances_aniso(
        lidar_points,
        extrinsic,
        state,
        lidar_prior_scale,
        0.0,
        0.0,
        covs_rm_out,
    )
}

// ============================================================================
// 4. Stateful Batch Scan-to-Map Correspondence & IEKF Accumulator
// ============================================================================

/// Pack symmetric upper triangle of `P[0..6, 0..6]` with off-diagonal entries doubled
/// (`P[r][c] + P[c][r]`) for exact 21-FMA quadratic-form evaluation `h^T P_06 h`.
#[inline]
fn pack_p06_ut2(cov_21_rm: &[f64; STATE_DIM * STATE_DIM]) -> [f64; 21] {
    let p = |r: usize, c: usize| cov_21_rm[r * STATE_DIM + c];
    let s = |r: usize, c: usize| p(r, c) + p(c, r);
    [
        p(0, 0), s(0, 1), s(0, 2), s(0, 3), s(0, 4), s(0, 5),
        p(1, 1), s(1, 2), s(1, 3), s(1, 4), s(1, 5),
        p(2, 2), s(2, 3), s(2, 4), s(2, 5),
        p(3, 3), s(3, 4), s(3, 5),
        p(4, 4), s(4, 5),
        p(5, 5),
    ]
}

#[inline(always)]
fn aniso_sensor_params(
    point_lidar: [f64; 3],
    r_wl: &[[f64; 3]; 3],
    range_sigma_m: f64,
    sin_angle_sigma: f64,
    min_var: f64,
) -> (f64, f64, [f64; 3]) {
    let r2 = norm_sq3(point_lidar);
    if !r2.is_finite() || !(r2 > 1.0e-12) {
        return (min_var, 0.0, [0.0; 3]);
    }
    let r = r2.sqrt();
    let inv_r = 1.0 / r;
    let d_w = mat3_vec(
        r_wl,
        [
            point_lidar[0] * inv_r,
            point_lidar[1] * inv_r,
            point_lidar[2] * inv_r,
        ],
    );
    let sigma_r2 = (range_sigma_m * range_sigma_m).max(min_var);
    let perp = r * sin_angle_sigma;
    let sigma_p2 = (perp * perp).max(min_var);
    (sigma_p2, sigma_r2 - sigma_p2, d_w)
}

#[inline(always)]
fn sensor_var_from_params(n: [f64; 3], iso: f64, aniso_diff: f64, ray_w: [f64; 3]) -> f64 {
    let base = iso * dot3(n, n);
    if aniso_diff != 0.0 {
        let dn = dot3(ray_w, n);
        base + aniso_diff * dn * dn
    } else {
        base
    }
}

#[derive(Clone, Copy)]
enum MatchGeom {
    Plane(CompactPlane),
    Point {
        target: LtSlamHybridMapPoint,
        discretization_variance: f64,
    },
}

impl Default for MatchGeom {
    fn default() -> Self {
        Self::Plane(CompactPlane::default())
    }
}

/// 64-byte (single cache line) hot correspondence payload written by parallel workers and
/// consumed sequentially by the HTH/Htr packer without pulling `MatchGeom` across L3.
#[derive(Clone, Copy, Default)]
struct HotMatchRow {
    dr: [f64; 3],
    norm_vec: [f64; 3],
    d: f64,
    residual_variance: f64,
}

/// Reusable per-estimator workspace holding scan points, cached correspondences
/// across IEKF iterations, and the latest valid `H_pose` / `residuals` / `inv_var`.
#[derive(Default)]
pub struct ScanMatchCache {
    point_lidar: Vec<[f64; 3]>,
    point_imu: Vec<[f64; 3]>,
    r_il: [[f64; 3]; 3],
    lidar_range_sigma_m: f64,
    lidar_sin_angle_sigma: f64,
    hot_rows: Vec<HotMatchRow>,
    geoms: Vec<MatchGeom>,
    status: Vec<u8>, // 0 = invalid, 1 = plane match, 2 = coincident, 3 = hybrid point match
    effective_indices: Vec<usize>,
    previous_effective: Vec<usize>,
    // Retained valid packed rows from the latest iterate with `effective_count > 0`
    // (preserving previous valid H/inv_var on all-coincident early exit).
    valid_h_pose: Vec<f64>,
    valid_residuals: Vec<f64>,
    valid_inv_var: Vec<f64>,
    valid_row_count: usize,
    // Reusable scratch for full21 step (`n_eff * 21`).
    full21_h_scratch: Vec<f64>,
}

impl ScanMatchCache {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn set_sensor_noise(
        &mut self,
        range_sigma_m: f64,
        angle_sigma_deg: f64,
    ) -> Result<(), &'static str> {
        if !range_sigma_m.is_finite()
            || range_sigma_m < 0.0
            || !angle_sigma_deg.is_finite()
            || angle_sigma_deg < 0.0
        {
            return Err("non-finite or negative lidar sensor noise");
        }
        self.lidar_range_sigma_m = range_sigma_m;
        self.lidar_sin_angle_sigma = if range_sigma_m > 0.0 && angle_sigma_deg > 0.0 {
            angle_sigma_deg.to_radians().sin()
        } else {
            0.0
        };
        Ok(())
    }

    pub fn prepare(
        &mut self,
        lidar_points: &[LtSlamPoint],
        extrinsic: &LtSlamExtrinsic,
    ) -> Result<(), &'static str> {
        let r_il = row_major_to_mat3(&extrinsic.r_il);
        if !is_finite_mat3(&r_il) || !is_finite3(extrinsic.t_il) {
            return Err("non-finite extrinsic");
        }
        self.r_il = r_il;
        let n = lidar_points.len();
        self.point_lidar.clear();
        self.point_imu.clear();
        self.point_lidar.reserve(n);
        self.point_imu.reserve(n);
        for pt in lidar_points {
            let p_l = [pt.x as f64, pt.y as f64, pt.z as f64];
            let p_i = add3(mat3_vec(&r_il, p_l), extrinsic.t_il);
            self.point_lidar.push(p_l);
            self.point_imu.push(p_i);
        }
        self.hot_rows.resize(n, HotMatchRow::default());
        self.geoms.resize(n, MatchGeom::default());
        self.status.clear();
        self.status.resize(n, 0);
        self.effective_indices.clear();
        self.previous_effective.clear();
        self.valid_row_count = 0;
        Ok(())
    }

    /// Evaluates the entire scan against `map` (or relinearizes cached matches when
    /// `params.kd_research_en == 0`), packs `H_pose` / `residuals` / `inv_var`, and
    /// accumulates `6x6` `HTH` and `6x1` `Htr` in a single Rust call with zero
    /// per-point FFI crossings.
    pub fn evaluate_and_accumulate_pose6(
        &mut self,
        map: &mut IkdMap,
        state: &LtSlamEskfState,
        params: &LtSlamMatchParams,
    ) -> Result<LtSlamMatchEvalResult, &'static str> {
        let r_wb = quat_wxyz_to_rot(state.q_wxyz).ok_or("invalid state quaternion")?;
        if !is_finite3(state.p)
            || !params.lidar_prior_scale.is_finite()
            || !params.neighbor_max_dist2.is_finite()
            || !params.plane_fit_rmse_threshold.is_finite()
        {
            return Err("non-finite state or match parameter");
        }
        let n = self.point_imu.len();
        let sensor_cov_iso = [
            params.lidar_prior_scale,
            0.0,
            0.0,
            0.0,
            params.lidar_prior_scale,
            0.0,
            0.0,
            0.0,
            params.lidar_prior_scale,
        ];
        let use_aniso = self.lidar_range_sigma_m > 0.0 && self.lidar_sin_angle_sigma > 0.0;
        let range_sigma = self.lidar_range_sigma_m;
        let sin_angle = self.lidar_sin_angle_sigma;
        let r_wl = if use_aniso {
            mat3_mul(&r_wb, &self.r_il)
        } else {
            [[0.0; 3]; 3]
        };
        let hybrid_enabled = params.hybrid_enabled != 0;
        let pruning_enabled = params.correspondence_pruning_enabled != 0;
        let state_p = state.p;

        self.previous_effective.clear();
        if hybrid_enabled && params.iteration_index > 0 {
            self.previous_effective
                .extend_from_slice(&self.effective_indices);
        }

        if params.kd_research_en == 0 {
            // Single fused relinearize + pack + HTH/Htr pass (zero point_world array traffic).
            let max_eff = self.effective_indices.len();
            if self.valid_h_pose.len() < max_eff * 6 {
                self.valid_h_pose.resize(max_eff * 6, 0.0);
            }
            if self.valid_residuals.len() < max_eff {
                self.valid_residuals.resize(max_eff, 0.0);
            }
            if self.valid_inv_var.len() < max_eff {
                self.valid_inv_var.resize(max_eff, 0.0);
            }

            let mut hth = [0.0_f64; 36];
            let mut htr = [0.0_f64; 6];
            let mut point_matches = 0usize;
            let mut plane_matches = 0usize;
            let mut write_idx = 0usize;

            for read_idx in 0..max_eff {
                let idx = self.effective_indices[read_idx];
                let p_imu = self.point_imu[idx];
                let pt = add3(mat3_vec(&r_wb, p_imu), state_p);
                let m = &mut self.hot_rows[idx];
                let (nx, ny, nz, d_val, res_var, is_pt) = match self.geoms[idx] {
                    MatchGeom::Plane(ref plane) => {
                        let (iso, diff, ray_w) = if use_aniso {
                            aniso_sensor_params(
                                self.point_lidar[idx],
                                &r_wl,
                                range_sigma,
                                sin_angle,
                                params.lidar_prior_scale,
                            )
                        } else {
                            (params.lidar_prior_scale, 0.0, [0.0; 3])
                        };
                        let n_v = plane.normal;
                        let delta = sub3(pt, plane.center);
                        let d_new = dot3(n_v, delta);
                        let s_var = sensor_var_from_params(n_v, iso, diff, ray_w);
                        let rv = plane.residual_variance_delta(delta, s_var);
                        m.d = d_new;
                        m.residual_variance = rv;
                        (n_v[0], n_v[1], n_v[2], d_new, rv, false)
                    }
                    MatchGeom::Point {
                        ref target,
                        discretization_variance,
                    } => {
                        let sensor_cov_i = if use_aniso {
                            match_aniso_cov(
                                self.point_lidar[idx],
                                &r_wl,
                                range_sigma,
                                sin_angle,
                                params.lidar_prior_scale,
                            )
                        } else {
                            sensor_cov_iso
                        };
                        match linearize_hybrid_point(
                            pt,
                            target,
                            &sensor_cov_i,
                            discretization_variance,
                            params.hybrid_point_weight,
                        ) {
                            LinearizeResult::Valid {
                                direction,
                                residual,
                                variance,
                            } => {
                                m.norm_vec = direction;
                                m.d = residual;
                                m.residual_variance = variance;
                                (direction[0], direction[1], direction[2], residual, variance, true)
                            }
                            LinearizeResult::Rejected {
                                residual,
                                coincident,
                            } => {
                                m.d = residual;
                                self.status[idx] = if coincident { 2 } else { 0 };
                                continue;
                            }
                        }
                    }
                };

                self.effective_indices[write_idx] = idx;
                if is_pt {
                    point_matches += 1;
                } else {
                    plane_matches += 1;
                }

                let nr0 = nx * r_wb[0][0] + ny * r_wb[1][0] + nz * r_wb[2][0];
                let nr1 = nx * r_wb[0][1] + ny * r_wb[1][1] + nz * r_wb[2][1];
                let nr2 = nx * r_wb[0][2] + ny * r_wb[1][2] + nz * r_wb[2][2];
                let dr0 = p_imu[1] * nr2 - p_imu[2] * nr1;
                let dr1 = p_imu[2] * nr0 - p_imu[0] * nr2;
                let dr2 = p_imu[0] * nr1 - p_imu[1] * nr0;

                let row = [dr0, dr1, dr2, nx, ny, nz];
                let w = scaled_plane_information(params.lidar_prior_scale, res_var);
                let neg_res = -d_val;

                self.valid_h_pose[write_idx * 6..(write_idx + 1) * 6].copy_from_slice(&row);
                self.valid_residuals[write_idx] = d_val;
                self.valid_inv_var[write_idx] = w;
                write_idx += 1;

                let wr0 = w * row[0];
                let wr1 = w * row[1];
                let wr2 = w * row[2];
                let wr3 = w * row[3];
                let wr4 = w * row[4];
                let wr5 = w * row[5];
                htr[0] += wr0 * neg_res;
                htr[1] += wr1 * neg_res;
                htr[2] += wr2 * neg_res;
                htr[3] += wr3 * neg_res;
                htr[4] += wr4 * neg_res;
                htr[5] += wr5 * neg_res;
                for c in 0..6 {
                    let rc = row[c];
                    hth[c] += wr0 * rc;
                    hth[6 + c] += wr1 * rc;
                }
                for c in 2..6 {
                    let rc = row[c];
                    hth[12 + c] += wr2 * rc;
                    hth[18 + c] += wr3 * rc;
                }
                for c in 4..6 {
                    let rc = row[c];
                    hth[24 + c] += wr4 * rc;
                    hth[30 + c] += wr5 * rc;
                }
            }
            self.effective_indices.truncate(write_idx);

            let all_coincident = write_idx == 0
                && !self.previous_effective.is_empty()
                && self.previous_effective.iter().all(|&idx| self.status[idx] == 2);
            let mut out = LtSlamMatchEvalResult {
                effective_count: write_idx,
                linearization_all_coincident: u8::from(all_coincident),
                ..Default::default()
            };
            if write_idx == 0 {
                return Ok(out);
            }
            self.valid_h_pose.truncate(write_idx * 6);
            self.valid_residuals.truncate(write_idx);
            self.valid_inv_var.truncate(write_idx);
            self.valid_row_count = write_idx;
            for r in 0..6 {
                for c in 0..r {
                    hth[r * 6 + c] = hth[c * 6 + r];
                }
            }
            out.hth_rm = hth;
            out.htr = htr;
            out.plane_match_count = plane_matches;
            out.point_match_count = point_matches;
            return Ok(out);
        }

        // Rematch path (`kd_research_en != 0`): fuse point_world transform, status reset,
        // lazy scalar pose variance, and Jacobian `dr` computation into parallel chunks.
        let vm = map.voxel_map();
        self.effective_indices.clear();
        let max_d2 = params.neighbor_max_dist2;
        let p_imu_all = &self.point_imu;
        let p_lidar_all = &self.point_lidar;
        let p06_ut2 = pack_p06_ut2(&state.cov);
        let init_thresh = params.hybrid_point_initial_threshold_m;
        let hybrid_weight = params.hybrid_point_weight;
        let root_vs_sq = vm.config().root_voxel_size_m * vm.config().root_voxel_size_m;

        // Hoist scan-constant deviation rotation & translation terms out of per-point hybrid gate.
        let dev_q = params.matching_deviation_q_wxyz;
        let dev_v_norm = (dev_q[1] * dev_q[1] + dev_q[2] * dev_q[2] + dev_q[3] * dev_q[3]).sqrt();
        let dev_rot_factor = 2.0 * dev_v_norm.atan2(dev_q[0].abs()).sin();
        let dev_t_norm = norm3(params.matching_deviation_t);

        let vm_worker = |start: usize,
                         hot_slice: &mut [HotMatchRow],
                         geom_slice: &mut [MatchGeom],
                         status_slice: &mut [u8]| {
            for local_i in 0..hot_slice.len() {
                let i = start + local_i;
                let p_imu = p_imu_all[i];
                let pt_world = add3(mat3_vec(&r_wb, p_imu), state_p);
                let (sensor_iso, sensor_aniso_diff, sensor_ray_w) = if use_aniso {
                    aniso_sensor_params(
                        p_lidar_all[i],
                        &r_wl,
                        range_sigma,
                        sin_angle,
                        params.lidar_prior_scale,
                    )
                } else {
                    (params.lidar_prior_scale, 0.0, [0.0; 3])
                };
                let query = PlaneMatchQuery {
                    pt_world,
                    pt_imu: p_imu,
                    r_wb: &r_wb,
                    p06_ut2: &p06_ut2,
                    sensor_iso,
                    sensor_aniso_diff,
                    sensor_ray_w,
                };
                let h_out = &mut hot_slice[local_i];
                let st_out = &mut status_slice[local_i];
                *st_out = 0;

                if let Some((plane, dr, pd, res_var)) = vm.match_plane_query(&query) {
                    h_out.norm_vec = plane.normal;
                    h_out.dr = dr;
                    h_out.d = pd;
                    h_out.residual_variance = res_var;
                    geom_slice[local_i] = MatchGeom::Plane(plane);
                    *st_out = 1;
                } else if hybrid_enabled {
                    let range = norm3(p_lidar_all[i]).clamp(0.1, 100.0);
                    let sigma = init_thresh.max(dev_t_norm + range * dev_rot_factor);
                    let gate = max_d2.min(6.25 * sigma * sigma);
                    let Some((target, visited_roots, searched_points)) =
                        vm.match_hybrid_point(pt_world, gate, pruning_enabled)
                    else {
                        continue;
                    };
                    let disc_var =
                        root_vs_sq * hybrid_discretization_variance(visited_roots, searched_points);
                    let sensor_cov_i = if use_aniso {
                        match_aniso_cov(
                            p_lidar_all[i],
                            &r_wl,
                            range_sigma,
                            sin_angle,
                            params.lidar_prior_scale,
                        )
                    } else {
                        sensor_cov_iso
                    };
                    match linearize_hybrid_point(
                        pt_world,
                        &target,
                        &sensor_cov_i,
                        disc_var,
                        hybrid_weight,
                    ) {
                        LinearizeResult::Valid {
                            direction,
                            residual,
                            variance,
                        } => {
                            let nr0 = direction[0] * r_wb[0][0]
                                + direction[1] * r_wb[1][0]
                                + direction[2] * r_wb[2][0];
                            let nr1 = direction[0] * r_wb[0][1]
                                + direction[1] * r_wb[1][1]
                                + direction[2] * r_wb[2][1];
                            let nr2 = direction[0] * r_wb[0][2]
                                + direction[1] * r_wb[1][2]
                                + direction[2] * r_wb[2][2];
                            h_out.norm_vec = direction;
                            h_out.dr = [
                                p_imu[1] * nr2 - p_imu[2] * nr1,
                                p_imu[2] * nr0 - p_imu[0] * nr2,
                                p_imu[0] * nr1 - p_imu[1] * nr0,
                            ];
                            h_out.d = residual;
                            h_out.residual_variance = variance;
                            geom_slice[local_i] = MatchGeom::Point {
                                target,
                                discretization_variance: disc_var,
                            };
                            *st_out = 3;
                        }
                        LinearizeResult::Rejected {
                            residual,
                            coincident,
                        } => {
                            h_out.d = residual;
                            if coincident {
                                *st_out = 2;
                            }
                        }
                    }
                }
            }
        };

        if n >= PARALLEL_SCAN_THRESHOLD {
            crate::worker_pool::parallel_for_chunks3(
                &mut self.hot_rows,
                &mut self.geoms,
                &mut self.status,
                128,
                |start, h_c, g_c, s_c| {
                    vm_worker(start, h_c, g_c, s_c);
                },
            );
        } else {
            vm_worker(0, &mut self.hot_rows, &mut self.geoms, &mut self.status);
        }

        // Fused effective-index collection, H_pose packing, and HTH/Htr accumulation reading ONLY
        // the 64-byte `HotMatchRow` cache line + `status` (never touching `geoms`).
        if self.valid_h_pose.len() < n * 6 {
            self.valid_h_pose.resize(n * 6, 0.0);
        }
        if self.valid_residuals.len() < n {
            self.valid_residuals.resize(n, 0.0);
        }
        if self.valid_inv_var.len() < n {
            self.valid_inv_var.resize(n, 0.0);
        }

        let mut hth = [0.0_f64; 36];
        let mut htr = [0.0_f64; 6];
        let mut point_matches = 0usize;
        let mut plane_matches = 0usize;
        let mut r_idx = 0usize;

        for i in 0..n {
            let st = self.status[i];
            if st != 1 && st != 3 {
                continue;
            }
            self.effective_indices.push(i);
            if st == 1 {
                plane_matches += 1;
            } else {
                point_matches += 1;
            }
            let m = &self.hot_rows[i];
            let row = [
                m.dr[0],
                m.dr[1],
                m.dr[2],
                m.norm_vec[0],
                m.norm_vec[1],
                m.norm_vec[2],
            ];
            let w = scaled_plane_information(params.lidar_prior_scale, m.residual_variance);
            let neg_res = -m.d;

            self.valid_h_pose[r_idx * 6..(r_idx + 1) * 6].copy_from_slice(&row);
            self.valid_residuals[r_idx] = m.d;
            self.valid_inv_var[r_idx] = w;
            r_idx += 1;

            let wr0 = w * row[0];
            let wr1 = w * row[1];
            let wr2 = w * row[2];
            let wr3 = w * row[3];
            let wr4 = w * row[4];
            let wr5 = w * row[5];
            htr[0] += wr0 * neg_res;
            htr[1] += wr1 * neg_res;
            htr[2] += wr2 * neg_res;
            htr[3] += wr3 * neg_res;
            htr[4] += wr4 * neg_res;
            htr[5] += wr5 * neg_res;
            for c in 0..6 {
                let rc = row[c];
                hth[c] += wr0 * rc;
                hth[6 + c] += wr1 * rc;
            }
            for c in 2..6 {
                let rc = row[c];
                hth[12 + c] += wr2 * rc;
                hth[18 + c] += wr3 * rc;
            }
            for c in 4..6 {
                let rc = row[c];
                hth[24 + c] += wr4 * rc;
                hth[30 + c] += wr5 * rc;
            }
        }

        let all_coincident = r_idx == 0
            && !self.previous_effective.is_empty()
            && self.previous_effective.iter().all(|&idx| self.status[idx] == 2);
        let mut out = LtSlamMatchEvalResult {
            effective_count: r_idx,
            linearization_all_coincident: u8::from(all_coincident),
            ..Default::default()
        };
        if r_idx == 0 {
            return Ok(out);
        }

        self.valid_h_pose.truncate(r_idx * 6);
        self.valid_residuals.truncate(r_idx);
        self.valid_inv_var.truncate(r_idx);
        self.valid_row_count = r_idx;
        for r in 0..6 {
            for c in 0..r {
                hth[r * 6 + c] = hth[c * 6 + r];
            }
        }

        out.hth_rm = hth;
        out.htr = htr;
        out.plane_match_count = plane_matches;
        out.point_match_count = point_matches;
        Ok(out)
    }

    pub fn full21_iter_step(
        &mut self,
        prior: &LtSlamEskfState,
        s_next: &mut LtSlamEskfState,
        lidar_prior_scale: f64,
        update_x_out: &mut [f64; STATE_DIM],
        p_post_rm_out: &mut [f64; STATE_DIM * STATE_DIM],
    ) -> Result<(), &'static str> {
        let m = self.valid_row_count;
        let h_len = m.checked_mul(STATE_DIM).ok_or("row count overflow")?;
        self.full21_h_scratch.clear();
        self.full21_h_scratch.resize(h_len, 0.0);
        for r in 0..m {
            let src = &self.valid_h_pose[r * 6..(r + 1) * 6];
            self.full21_h_scratch[r * STATE_DIM..r * STATE_DIM + 6].copy_from_slice(src);
        }
        full21_iter_step(
            prior,
            s_next,
            &self.full21_h_scratch,
            &self.valid_residuals[..m],
            &self.valid_inv_var[..m],
            m,
            lidar_prior_scale,
            update_x_out,
            p_post_rm_out,
        )
    }

    pub fn analyze_localizability(
        &self,
        world_from_imu_rm: &[f64; 9],
    ) -> LtSlamLocalizabilityResult {
        analyze_localizability(
            &self.valid_h_pose,
            &self.valid_inv_var,
            self.valid_row_count,
            world_from_imu_rm,
        )
    }

    #[inline]
    pub fn valid_packed(
        &self,
    ) -> (&[f64], &[f64], &[f64], usize) {
        (
            &self.valid_h_pose,
            &self.valid_residuals,
            &self.valid_inv_var,
            self.valid_row_count,
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Smaller hybrid_point_weight must inflate variance and shrink information weight.
    #[test]
    fn hybrid_point_weight_scales_variance() {
        let target = LtSlamHybridMapPoint {
            position: [1.0, 2.0, 3.0],
            covariance: [0.002, 0.0, 0.0, 0.0, 0.002, 0.0, 0.0, 0.0, 0.002],
        };
        let sensor_cov = [0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001];
        let query = [1.0, 2.0, 3.1];
        let disc_var = 0.01;
        let prior_scale = 0.001;

        let var_unit = match linearize_hybrid_point(query, &target, &sensor_cov, disc_var, 1.0) {
            LinearizeResult::Valid { variance, .. } => variance,
            other => panic!("expected valid unit-weight match, got {other:?}"),
        };
        let var_down = match linearize_hybrid_point(query, &target, &sensor_cov, disc_var, 0.05) {
            LinearizeResult::Valid { variance, .. } => variance,
            other => panic!("expected valid 0.05-weight match, got {other:?}"),
        };
        assert!(
            (var_down - var_unit / 0.05).abs() < 1e-12,
            "expected 20x larger variance at weight=0.05: unit={var_unit} down={var_down}"
        );
        let info_unit = scaled_plane_information(prior_scale, var_unit);
        let info_down = scaled_plane_information(prior_scale, var_down);
        assert!(
            info_down < info_unit && (info_down / info_unit - 0.05).abs() < 1e-12,
            "expected 20x smaller info weight: unit={info_unit} down={info_down}"
        );

        assert!(matches!(
            linearize_hybrid_point(query, &target, &sensor_cov, disc_var, 0.0),
            LinearizeResult::Rejected { coincident: false, .. }
        ));
    }
}
