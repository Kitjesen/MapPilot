//! Batch scan-to-map correspondence evaluation, GenZ-LIO hybrid point/plane
//! matching, 6-DoF localizability eigensolver, and fused IEKF pose6/full21
//! normal-equation accumulation (`#![forbid(unsafe_code)]`, `std`-only).
//!
//! Eliminates thousands of per-point C++<->Rust FFI crossings per LiDAR scan
//! by querying `IkdMap` (`VoxelMap` or clean-room `SpatialPointGrid`) directly inside Rust.

#![forbid(unsafe_code)]

use crate::deskew::{LtSlamExtrinsic, LtSlamPoint};
use crate::esekf::{full21_iter_step, skew3, LtSlamEskfState, STATE_DIM};
use crate::icp_core::{
    plane_residual_variance, scaled_plane_information, LtSlamProbabilityPlane,
};
use crate::ikd_map::{
    root_key, root_key_xyz, FastHashMap, HybridPointBucket, IkdMap, LtSlamHybridMapPoint,
    LtSlamHybridPointBucketSpan, RootKey,
};
use crate::math::{
    add3, dot3, is_finite3, is_finite_mat3, mat3_mul, mat3_vec, norm3, norm_sq3,
    quat_wxyz_to_rot, row_major_to_mat3, scale3, sub3, sym_eigen,
};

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
#[derive(Clone, Copy, Debug, Default)]
pub struct LtSlamHybridPointMatch {
    pub target: LtSlamHybridMapPoint,
    pub candidate_points: usize,
    pub visited_buckets: usize,
    pub evaluated_points: usize,
    pub found: u8,
    pub _pad: [u8; 7],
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

    // Pass 1: validate finiteness and accumulate unscaled 6x6 normal matrix `M = sum w_i h_i h_i^T`.
    for row in 0..row_count {
        let w = inverse_variances[row];
        if !w.is_finite() || !(w > 0.0) {
            return result;
        }
        let base = row * 6;
        let h = [
            pose_jacobian_rm[base],
            pose_jacobian_rm[base + 1],
            pose_jacobian_rm[base + 2],
            pose_jacobian_rm[base + 3],
            pose_jacobian_rm[base + 4],
            pose_jacobian_rm[base + 5],
        ];
        if !h[0].is_finite()
            || !h[1].is_finite()
            || !h[2].is_finite()
            || !h[3].is_finite()
            || !h[4].is_finite()
            || !h[5].is_finite()
        {
            return result;
        }
        weight_sum += w;
        for r in 0..6 {
            let wh = w * h[r];
            for c in r..6 {
                raw_m[r][c] += wh * h[c];
            }
        }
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
    for r in 0..6 {
        for c in 0..r {
            raw_m[r][c] = raw_m[c][r];
        }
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

    // Pass 2: fuse all 6 mode support sums into one allocation-free, sqrt-free, div-free pass.
    let cos80_sq = MIN_ALIGNMENT_COS80 * MIN_ALIGNMENT_COS80;
    let mut supports = [0.0_f64; 6];
    for row in 0..row_count {
        let base = row * 6;
        let h0 = pose_jacobian_rm[base];
        let h1 = pose_jacobian_rm[base + 1];
        let h2 = pose_jacobian_rm[base + 2];
        let h3 = pose_jacobian_rm[base + 3];
        let h4 = pose_jacobian_rm[base + 4];
        let h5 = pose_jacobian_rm[base + 5];
        let trans_sq = if ortho {
            h3 * h3 + h4 * h4 + h5 * h5
        } else {
            let s3 = h3 * r_wi[0][0] + h4 * r_wi[1][0] + h5 * r_wi[2][0];
            let s4 = h3 * r_wi[0][1] + h4 * r_wi[1][1] + h5 * r_wi[2][1];
            let s5 = h3 * r_wi[0][2] + h4 * r_wi[1][2] + h5 * r_wi[2][2];
            s3 * s3 + s4 * s4 + s5 * s5
        };
        let norm_sq = (h0 * h0 + h1 * h1 + h2 * h2) * inv_rot_sq + trans_sq;
        if norm_sq > 0.0 {
            let thresh = norm_sq * cos80_sq;
            let w = inverse_variances[row];
            for mode in 0..6 {
                let u = &u_dirs[mode];
                let dot = h0 * u[0] + h1 * u[1] + h2 * u[2] + h3 * u[3] + h4 * u[4] + h5 * u[5];
                if dot * dot >= thresh {
                    supports[mode] += w;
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

#[inline]
fn point_bucket_distance_squared_bounds(
    query: [f64; 3],
    minimum: [f64; 3],
    maximum: [f64; 3],
) -> f64 {
    let mut d2 = 0.0_f64;
    for a in 0..3 {
        let clamped = query[a].max(minimum[a]).min(maximum[a]);
        let diff = clamped - query[a];
        d2 += diff * diff;
    }
    d2
}

pub fn find_hybrid_point_match_buckets(
    query: [f64; 3],
    buckets: &[HybridPointBucket],
    candidates: &[usize],
    max_distance_squared: f64,
    prune: bool,
) -> LtSlamHybridPointMatch {
    let mut result = LtSlamHybridPointMatch::default();
    let mut closest = max_distance_squared;
    for &index in candidates {
        let Some(bucket) = buckets.get(index) else {
            continue;
        };
        result.candidate_points += bucket.points.len();
        if prune
            && point_bucket_distance_squared_bounds(query, bucket.minimum, bucket.maximum) >= closest
        {
            continue;
        }
        result.visited_buckets += 1;
        for pt in &bucket.points {
            result.evaluated_points += 1;
            let distance = norm_sq3(sub3(pt.position, query));
            if distance >= closest {
                continue;
            }
            closest = distance;
            result.target = *pt;
            result.found = 1;
        }
    }
    result
}

pub fn find_hybrid_point_match_flat(
    query: [f64; 3],
    buckets: &[LtSlamHybridPointBucketSpan],
    bucket_points: &[LtSlamHybridMapPoint],
    candidates: &[usize],
    max_distance_squared: f64,
    prune: bool,
) -> Result<LtSlamHybridPointMatch, &'static str> {
    let mut result = LtSlamHybridPointMatch::default();
    let mut closest = max_distance_squared;
    for &index in candidates {
        let Some(bucket) = buckets.get(index) else {
            return Err("candidate bucket index out of bounds");
        };
        let Some(end) = bucket.point_offset.checked_add(bucket.point_count) else {
            return Err("bucket point span overflow");
        };
        if end > bucket_points.len() {
            return Err("bucket point span exceeds point buffer");
        }
        result.candidate_points += bucket.point_count;
        if prune
            && point_bucket_distance_squared_bounds(query, bucket.minimum, bucket.maximum) >= closest
        {
            continue;
        }
        result.visited_buckets += 1;
        for pt in &bucket_points[bucket.point_offset..end] {
            result.evaluated_points += 1;
            let distance = norm_sq3(sub3(pt.position, query));
            if distance >= closest {
                continue;
            }
            closest = distance;
            result.target = *pt;
            result.found = 1;
        }
    }
    Ok(result)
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
    let variance = weight * (quad + discretization_variance);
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

pub fn compute_map_point_covariances_aniso(
    lidar_points: &[LtSlamPoint],
    extrinsic: &LtSlamExtrinsic,
    state: &LtSlamEskfState,
    lidar_prior_scale: f64,
    range_sigma_m: f64,
    angle_sigma_deg: f64,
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
            anisotropic_world_covariance(p_lidar, &r_wl, range_sigma_m, sin_ang)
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

#[derive(Clone, Copy, Default)]
struct CachedMatch {
    norm_vec: [f64; 3],
    d: f64,
    plane: LtSlamProbabilityPlane,
    residual_variance: f64,
    point_match: bool,
    point_target: LtSlamHybridMapPoint,
    discretization_variance: f64,
}

/// Inline small-set of unique root keys per query (zero heap allocation for `k <= 7`).
#[derive(Clone, Default)]
struct QueryRoots {
    inline: [RootKey; 8],
    len: u8,
    spill: Vec<RootKey>,
}

impl QueryRoots {
    #[inline]
    fn clear(&mut self) {
        self.len = 0;
        self.spill.clear();
    }

    #[inline]
    fn push_unique(&mut self, key: RootKey) {
        let n = self.len as usize;
        for i in 0..n {
            if self.inline[i] == key {
                return;
            }
        }
        if !self.spill.is_empty() && self.spill.contains(&key) {
            return;
        }
        if n < self.inline.len() {
            self.inline[n] = key;
            self.len = (n + 1) as u8;
        } else {
            self.spill.push(key);
        }
    }

    #[inline]
    fn for_each<F: FnMut(RootKey)>(&self, mut f: F) {
        for i in 0..(self.len as usize) {
            f(self.inline[i]);
        }
        for &k in &self.spill {
            f(k);
        }
    }
}

/// Reusable per-estimator workspace holding scan points, cached correspondences
/// across IEKF iterations, and the latest valid `H_pose` / `residuals` / `inv_var`.
#[derive(Default)]
pub struct ScanMatchCache {
    point_lidar: Vec<[f64; 3]>,
    point_imu: Vec<[f64; 3]>,
    point_world: Vec<[f64; 3]>,
    r_il: [[f64; 3]; 3],
    lidar_range_sigma_m: f64,
    lidar_sin_angle_sigma: f64,
    query_roots: Vec<QueryRoots>,
    eligible: Vec<u8>,
    matches: Vec<CachedMatch>,
    status: Vec<u8>, // 0 = invalid, 1 = effective, 2 = coincident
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
    dirty_seen_scratch: FastHashMap<RootKey, ()>,
    dirty_keys_scratch: Vec<RootKey>,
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
        self.point_world.resize(n, [0.0; 3]);
        self.query_roots.resize_with(n, QueryRoots::default);
        self.eligible.resize(n, 0);
        self.matches.resize(n, CachedMatch::default());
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
        let sensor_cov = [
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
        let r_wl = mat3_mul(&r_wb, &self.r_il);
        let hybrid_enabled = params.hybrid_enabled != 0;
        let pruning_enabled = params.correspondence_pruning_enabled != 0;

        self.previous_effective.clear();
        if hybrid_enabled && params.iteration_index > 0 {
            self.previous_effective
                .extend_from_slice(&self.effective_indices);
        }

        // Transform IMU-frame scan points to world frame at current state iterate.
        for i in 0..n {
            self.point_world[i] = add3(mat3_vec(&r_wb, self.point_imu[i]), state.p);
        }

        if params.kd_research_en == 0 {
            // Keep correspondence identity until rematch, relinearizing residual & variance.
            for &idx in &self.effective_indices {
                let pt = self.point_world[idx];
                let sensor_cov_i = if use_aniso {
                    anisotropic_world_covariance(
                        self.point_lidar[idx],
                        &r_wl,
                        range_sigma,
                        sin_angle,
                    )
                } else {
                    sensor_cov
                };
                let m = &mut self.matches[idx];
                if m.point_match {
                    match linearize_hybrid_point(
                        pt,
                        &m.point_target,
                        &sensor_cov_i,
                        m.discretization_variance,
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
                        }
                        LinearizeResult::Rejected {
                            residual,
                            coincident,
                        } => {
                            m.d = residual;
                            self.status[idx] = if coincident { 2 } else { 0 };
                        }
                    }
                } else {
                    m.d = dot3(m.norm_vec, sub3(pt, m.plane.center));
                    m.residual_variance = plane_residual_variance(&m.plane, pt, &sensor_cov_i);
                }
            }
            let status_ref = &self.status;
            self.effective_indices.retain(|&idx| status_ref[idx] == 1);
        } else if let Some(vm) = map.voxel_map() {
            self.status.fill(0);
            self.effective_indices.clear();
            let max_d2 = params.neighbor_max_dist2;
            let p_imu_all = &self.point_imu;
            let p_lidar_all = &self.point_lidar;
            let p_world_all = &self.point_world;
            let pose_cov_blocks = PoseCovBlocks::from_state_cov(&state.cov);
            let dev_q = params.matching_deviation_q_wxyz;
            let dev_t = params.matching_deviation_t;
            let init_thresh = params.hybrid_point_initial_threshold_m;
            let hybrid_weight = params.hybrid_point_weight;
            let root_vs_sq = vm.config().root_voxel_size_m * vm.config().root_voxel_size_m;

            let vm_worker =
                |start: usize, match_slice: &mut [CachedMatch], status_slice: &mut [u8]| {
                    for local_i in 0..match_slice.len() {
                        let i = start + local_i;
                        let pt_world = p_world_all[i];
                        let pose_cov = pose_cov_blocks.eval(p_imu_all[i], &r_wb);
                        let sensor_cov_i = if use_aniso {
                            anisotropic_world_covariance(
                                p_lidar_all[i],
                                &r_wl,
                                range_sigma,
                                sin_angle,
                            )
                        } else {
                            sensor_cov
                        };
                        let m_out = &mut match_slice[local_i];
                        let st_out = &mut status_slice[local_i];

                        if let Some((plane, pd, res_var)) =
                            vm.match_plane(pt_world, &pose_cov, &sensor_cov_i)
                        {
                            m_out.norm_vec = plane.normal;
                            m_out.d = pd;
                            m_out.plane = plane;
                            m_out.residual_variance = res_var;
                            m_out.point_match = false;
                            *st_out = 1;
                        } else if hybrid_enabled {
                            let gate = max_d2.min(hybrid_point_gate_squared(
                                p_lidar_all[i],
                                dev_q,
                                dev_t,
                                init_thresh,
                            ));
                            let Some((target, visited_roots, searched_points)) =
                                vm.match_hybrid_point(pt_world, gate, pruning_enabled)
                            else {
                                continue;
                            };
                            let disc_var = root_vs_sq
                                * hybrid_discretization_variance(visited_roots, searched_points);
                            m_out.discretization_variance = disc_var;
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
                                    m_out.norm_vec = direction;
                                    m_out.d = residual;
                                    m_out.residual_variance = variance;
                                    m_out.point_match = true;
                                    m_out.point_target = target;
                                    *st_out = 1;
                                }
                                LinearizeResult::Rejected {
                                    residual,
                                    coincident,
                                } => {
                                    m_out.d = residual;
                                    if coincident {
                                        *st_out = 2;
                                    }
                                }
                            }
                        }
                    }
                };

            if n >= PARALLEL_SCAN_THRESHOLD {
                crate::worker_pool::parallel_for_chunks2(
                    &mut self.matches,
                    &mut self.status,
                    128,
                    |start, m_c, s_c| {
                        vm_worker(start, m_c, s_c);
                    },
                );
            } else {
                vm_worker(0, &mut self.matches, &mut self.status);
            }
            for i in 0..n {
                if self.status[i] == 1 {
                    self.effective_indices.push(i);
                }
            }
        } else {
            self.status.fill(0);
            self.effective_indices.clear();

            let near_k = params.knn.max(1) as usize;
            let max_d2 = params.neighbor_max_dist2;
            self.eligible.fill(0);

            // Both plane and GenZ-LIO hybrid matching require at least one neighbor within `max_d2`,
            // so always bound KNN by `max_d2.sqrt()` instead of `f64::INFINITY` (which triggers
            // O(N_scan * N_map_buckets) full-map scans on isolated scan points).
            let tree = map.tree();
            let pw = &self.point_world;
            let knn_max_dist = max_d2.sqrt();

            let knn_worker = |pw_slice: &[[f64; 3]],
                              roots_out: &mut [QueryRoots],
                              elig_out: &mut [u8]| {
                let mut near_stack = [LtSlamPoint::default(); 32];
                let mut d2_stack = [0.0_f32; 32];
                let mut near_heap = if near_k > 32 {
                    vec![LtSlamPoint::default(); near_k]
                } else {
                    Vec::new()
                };
                let mut d2_heap = if near_k > 32 {
                    vec![0.0_f32; near_k]
                } else {
                    Vec::new()
                };
                for i in 0..pw_slice.len() {
                    roots_out[i].clear();
                    let qf = [
                        pw_slice[i][0] as f32,
                        pw_slice[i][1] as f32,
                        pw_slice[i][2] as f32,
                    ];
                    let (near_buf, d2_buf): (&mut [LtSlamPoint], &mut [f32]) = if near_k <= 32 {
                        (&mut near_stack[..near_k], &mut d2_stack[..near_k])
                    } else {
                        (&mut near_heap[..near_k], &mut d2_heap[..near_k])
                    };
                    let found = tree.nearest_search(qf, near_k, knn_max_dist, near_buf, d2_buf);
                    let enough_neighbors = found >= near_k;
                    let hybrid_neighbors =
                        hybrid_enabled && found > 0 && (d2_buf[0] as f64) <= max_d2;
                    if !hybrid_neighbors
                        && (!enough_neighbors || (d2_buf[near_k - 1] as f64) > max_d2)
                    {
                        continue;
                    }
                    elig_out[i] = 1;
                    roots_out[i].push_unique(root_key_xyz(qf[0], qf[1], qf[2]));
                    for near_pt in near_buf.iter().take(found) {
                        roots_out[i].push_unique(root_key(near_pt));
                    }
                }
            };

            if n >= PARALLEL_SCAN_THRESHOLD {
                crate::worker_pool::parallel_for_chunks2(
                    &mut self.query_roots,
                    &mut self.eligible,
                    128,
                    |start, roots_c, elig_c| {
                        knn_worker(&pw[start..start + roots_c.len()], roots_c, elig_c);
                    },
                );
            } else {
                knn_worker(pw, &mut self.query_roots, &mut self.eligible);
            }

            // Phase 2: Refresh only dirty/missing roots in parallel (zero work on warm cache!).
            let max_rmse = params.plane_fit_rmse_threshold;
            self.dirty_seen_scratch.clear();
            self.dirty_keys_scratch.clear();
            for i in 0..n {
                if self.eligible[i] == 0 {
                    continue;
                }
                self.query_roots[i].for_each(|k| {
                    if map.root_needs_refresh(k, max_rmse, hybrid_enabled)
                        && self.dirty_seen_scratch.insert(k, ()).is_none()
                    {
                        self.dirty_keys_scratch.push(k);
                    }
                });
            }
            if !self.dirty_keys_scratch.is_empty() {
                map.ensure_roots_refreshed(&self.dirty_keys_scratch, max_rmse, hybrid_enabled);
            }

            // Phase 3: Score candidate planes and optional GenZ-LIO hybrid point fallbacks
            // directly against read-only `&map` with zero `PlaneBatch` copying.
            let map_ref: &IkdMap = map;
            let p_imu_all = &self.point_imu;
            let p_lidar_all = &self.point_lidar;
            let p_world_all = &self.point_world;
            let q_roots_all = &self.query_roots;
            let eligible_all = &self.eligible;
            let pose_cov_blocks = PoseCovBlocks::from_state_cov(&state.cov);
            let dev_q = params.matching_deviation_q_wxyz;
            let dev_t = params.matching_deviation_t;
            let init_thresh = params.hybrid_point_initial_threshold_m;
            let hybrid_weight = params.hybrid_point_weight;

            let score_worker = |start: usize,
                                match_slice: &mut [CachedMatch],
                                status_slice: &mut [u8]| {
                for local_i in 0..match_slice.len() {
                    let i = start + local_i;
                    if eligible_all[i] == 0 {
                        continue;
                    }
                    let pt_world = p_world_all[i];
                    let pose_cov = pose_cov_blocks.eval(p_imu_all[i], &r_wb);
                    let sensor_cov_i = if use_aniso {
                        anisotropic_world_covariance(p_lidar_all[i], &r_wl, range_sigma, sin_angle)
                    } else {
                        sensor_cov
                    };
                    let mut best_ll = f64::NEG_INFINITY;
                    let m_out = &mut match_slice[local_i];
                    let st_out = &mut status_slice[local_i];

                    q_roots_all[i].for_each(|rkey| {
                        map_ref.visit_root_planes(rkey, &mut |plane| {
                            let delta = sub3(pt_world, plane.center);
                            let pd = dot3(plane.normal, delta);
                            let tangent_d2 = (norm_sq3(delta) - pd * pd).max(0.0);
                            let max_tangent = 9.0 * plane.radius * plane.radius;
                            if tangent_d2 > max_tangent {
                                return;
                            }
                            let res_var = plane_residual_variance(plane, pt_world, &sensor_cov_i);
                            let n_v = plane.normal;
                            let pc_n = mat3_vec(&pose_cov, n_v);
                            let assoc_var = res_var + dot3(n_v, pc_n);
                            if !assoc_var.is_finite()
                                || !(res_var > 0.0)
                                || !(assoc_var > 0.0)
                                || pd * pd >= 9.0 * assoc_var
                            {
                                return;
                            }
                            let ll = -0.5 * (assoc_var.ln() + (pd * pd) / assoc_var);
                            if ll <= best_ll {
                                return;
                            }
                            best_ll = ll;
                            m_out.norm_vec = plane.normal;
                            m_out.d = pd;
                            m_out.plane = *plane;
                            m_out.residual_variance = res_var;
                            m_out.point_match = false;
                            *st_out = 1;
                        });
                    });

                    if *st_out == 0 && hybrid_enabled {
                        let gate = max_d2.min(hybrid_point_gate_squared(
                            p_lidar_all[i],
                            dev_q,
                            dev_t,
                            init_thresh,
                        ));
                        let mut closest = gate;
                        let mut found = false;
                        let mut best_target = LtSlamHybridMapPoint::default();
                        let mut candidate_points = 0usize;
                        let mut candidate_roots = 0usize;

                        q_roots_all[i].for_each(|rkey| {
                            if map_ref.has_root(rkey) {
                                candidate_roots += 1;
                                map_ref.visit_root_point_buckets(rkey, &mut |bucket| {
                                    candidate_points += bucket.points.len();
                                    if pruning_enabled
                                        && point_bucket_distance_squared_bounds(
                                            pt_world,
                                            bucket.minimum,
                                            bucket.maximum,
                                        ) >= closest
                                    {
                                        return;
                                    }
                                    for pt in &bucket.points {
                                        let dist = norm_sq3(sub3(pt.position, pt_world));
                                        if dist >= closest {
                                            continue;
                                        }
                                        closest = dist;
                                        best_target = *pt;
                                        found = true;
                                    }
                                });
                            }
                        });
                        if !found {
                            continue;
                        }
                        let disc_var =
                            hybrid_discretization_variance(candidate_roots, candidate_points);
                        m_out.discretization_variance = disc_var;
                        match linearize_hybrid_point(
                            pt_world,
                            &best_target,
                            &sensor_cov_i,
                            disc_var,
                            hybrid_weight,
                        ) {
                            LinearizeResult::Valid {
                                direction,
                                residual,
                                variance,
                            } => {
                                m_out.norm_vec = direction;
                                m_out.d = residual;
                                m_out.residual_variance = variance;
                                m_out.point_match = true;
                                m_out.point_target = best_target;
                                *st_out = 1;
                            }
                            LinearizeResult::Rejected {
                                residual,
                                coincident,
                            } => {
                                m_out.d = residual;
                                if coincident {
                                    *st_out = 2;
                                }
                            }
                        }
                    }
                }
            };

            if n >= PARALLEL_SCAN_THRESHOLD {
                crate::worker_pool::parallel_for_chunks2(
                    &mut self.matches,
                    &mut self.status,
                    128,
                    |start, m_c, s_c| {
                        score_worker(start, m_c, s_c);
                    },
                );
            } else {
                score_worker(0, &mut self.matches, &mut self.status);
            }

            for i in 0..n {
                if self.status[i] == 1 {
                    self.effective_indices.push(i);
                }
            }
        }

        let all_coincident = self.effective_indices.is_empty()
            && !self.previous_effective.is_empty()
            && self.previous_effective.iter().all(|&idx| self.status[idx] == 2);

        let n_eff = self.effective_indices.len();
        let mut out = LtSlamMatchEvalResult {
            effective_count: n_eff,
            linearization_all_coincident: u8::from(all_coincident),
            ..Default::default()
        };
        if n_eff == 0 {
            return Ok(out);
        }

        // Pack `H_pose`, `residuals`, `inv_var`, and accumulate `6x6` `HTH` & `Htr`.
        self.valid_h_pose.resize(n_eff * 6, 0.0);
        self.valid_residuals.resize(n_eff, 0.0);
        self.valid_inv_var.resize(n_eff, 0.0);
        self.valid_row_count = n_eff;

        let mut hth = [0.0_f64; 36];
        let mut htr = [0.0_f64; 6];
        let mut point_matches = 0usize;
        let mut plane_matches = 0usize;

        for (r_idx, &vi) in self.effective_indices.iter().enumerate() {
            let m = &self.matches[vi];
            if m.point_match {
                point_matches += 1;
            } else {
                plane_matches += 1;
            }
            let nx = m.norm_vec[0];
            let ny = m.norm_vec[1];
            let nz = m.norm_vec[2];
            let p_imu = self.point_imu[vi];
            let px = p_imu[0];
            let py = p_imu[1];
            let pz = p_imu[2];

            // `dr = -n^T * R_wb * [p_imu]_x = p_imu x (R_wb^T * n)`
            let nr0 = nx * r_wb[0][0] + ny * r_wb[1][0] + nz * r_wb[2][0];
            let nr1 = nx * r_wb[0][1] + ny * r_wb[1][1] + nz * r_wb[2][1];
            let nr2 = nx * r_wb[0][2] + ny * r_wb[1][2] + nz * r_wb[2][2];

            let dr0 = py * nr2 - pz * nr1;
            let dr1 = pz * nr0 - px * nr2;
            let dr2 = px * nr1 - py * nr0;

            let row = [dr0, dr1, dr2, nx, ny, nz];
            let w = scaled_plane_information(params.lidar_prior_scale, m.residual_variance);
            let neg_res = -m.d;

            self.valid_h_pose[r_idx * 6..(r_idx + 1) * 6].copy_from_slice(&row);
            self.valid_residuals[r_idx] = m.d;
            self.valid_inv_var[r_idx] = w;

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
