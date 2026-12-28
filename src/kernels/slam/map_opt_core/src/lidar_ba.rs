//! BALM2 Point-Cluster Multi-Scale Voxel LiDAR Bundle Adjustment.
//!
//! Implements Liu & Zhang (IEEE RA-L 2023), *Efficient and Consistent Bundle
//! Adjustment on Lidar Point Clouds*:
//! - Pre-accumulated local point clusters `(count, mean_local, scatter_local)`
//!   per `(voxel, keyframe)` so world covariance and derivatives run in `O(K)`
//!   frames rather than `O(N)` points, with shift-invariant centered scatter.
//! - Multi-scale adaptive octree subdivision (`root_voxel_size_m` down to
//!   `max_depth`) selecting planar eigen-factors (`lambda_0 / lambda_1`).
//! - Exact analytical first-order gradient and second-order eigen-Hessian
//!   (including mean and plane-normal Schur complements) under decoupled
//!   `SO(3) x R^3` boxplus perturbations:
//!   `R_new = R * Exp(dtheta)`, `t_new = t + dt`.
//! - Cauchy robust per-voxel loss, horizontal floor/ground coplanarity boost,
//!   weak sequential odometry priors, optional soft gravity priors, and a
//!   block-sparse Cholesky Levenberg-Marquardt solver.
//!
//! Pure safe Rust (`0 unsafe`, `std` only).

#![forbid(unsafe_code)]

use crate::cloud_io::Keyframe;
use crate::pgo::{evaluate_gravity_prior, BlockSparseSystem};
use crate::se3::{
    add3, between_poses, cross3, dot3, fast_map_with_capacity, is_valid_pose, mat3_mul,
    mat3_t_vec, mat3_transpose, mat3_vec, normalize_pose, pose_from_rt, scale3,
    se3_between_residual_and_jacobians, se3_log, skew3, so3_exp, so3_log, so3_right_jacobian_inv,
    sub3, sym_eigen, FastHashMap, LtMapOptPoint, Mat3, Mat6, RigidTransform,
};

/// Configuration for BALM2 multi-scale voxel LiDAR bundle adjustment.
#[derive(Clone, Debug)]
pub struct LidarBaConfig {
    /// Root voxel edge length in meters (default `1.0`).
    pub root_voxel_size_m: f64,
    /// Maximum octree subdivision depth (`2` -> `1.0 m -> 0.5 m -> 0.25 m`).
    pub max_depth: usize,
    /// Minimum total points required to accept a planar voxel (default `20`).
    pub min_points_per_voxel: usize,
    /// Minimum distinct observing keyframes per voxel (default `2`).
    pub min_frames_per_voxel: usize,
    /// Maximum observing keyframes retained per voxel via span-preserving stride (default `32`).
    pub max_frames_per_voxel: usize,
    /// Planarity ratio threshold `lambda_0 / lambda_1` (default `0.06`).
    pub eigen_ratio_thresh: f64,
    /// Maximum accepted smallest eigenvalue `lambda_0` in m^2 (default `0.02`).
    pub max_plane_var_m2: f64,
    /// Effective per-frame point-to-plane noise standard deviation in meters (default `0.02`).
    pub plane_sigma_m: f64,
    /// Cauchy robust scale `delta` in meters (`w = 1 / (1 + lambda_0 / delta^2)`;
    /// `<= 0` disables robust weighting; default `0.05`).
    pub cauchy_delta_m: f64,
    /// Minimum `|normal_z|` for horizontal floor/ground voxel classification (default `0.90`).
    pub ground_normal_z_thresh: f64,
    /// Weight multiplier for horizontal floor/ground voxels, clamped to `[0.5, 5.0]` (default `1.5`).
    pub ground_weight_scale: f64,
    /// Number of outer coarse-to-fine voxel re-association rounds (default `2`).
    pub outer_rounds: usize,
    /// Maximum Levenberg-Marquardt iterations per outer round (default `15`).
    pub max_iterations: usize,
    /// Relative objective decrease tolerance for LM convergence (default `1e-6`).
    pub relative_cost_tol: f64,
    /// Minimum body-frame point range in meters (default `0.15`).
    pub min_range_m: f64,
    /// Maximum body-frame point range in meters (default `60.0`).
    pub max_range_m: f64,
    /// Weak sequential odometry translation sigma in meters (`<= 0` disables; default `0.20`).
    pub odom_trans_sigma_m: f64,
    /// Weak sequential odometry rotation sigma in radians (`<= 0` disables; default `0.05`).
    pub odom_rot_sigma_rad: f64,
    /// Optional soft gravity prior sigma in radians (`<= 0` disables; default `0.10`).
    pub gravity_prior_sigma_rad: f64,
    /// Hold keyframe 0 strictly fixed as gauge anchor (`true`), or apply a weak 6-DoF prior (`false`).
    pub fix_first_pose: bool,
    /// Weak pose-0 anchor translation sigma when `fix_first_pose == false` (default `0.05`).
    pub anchor_trans_sigma_m: f64,
    /// Weak pose-0 anchor rotation sigma when `fix_first_pose == false` (default `0.02`).
    pub anchor_rot_sigma_rad: f64,
    /// Initial Levenberg-Marquardt damping factor (default `1e-3`).
    pub lambda_initial: f64,
    /// Levenberg-Marquardt damping scaling factor (default `10.0`).
    pub lambda_factor: f64,
}

impl Default for LidarBaConfig {
    fn default() -> Self {
        Self {
            root_voxel_size_m: 1.0,
            max_depth: 2,
            min_points_per_voxel: 20,
            min_frames_per_voxel: 2,
            max_frames_per_voxel: 32,
            eigen_ratio_thresh: 0.06,
            max_plane_var_m2: 0.02,
            plane_sigma_m: 0.02,
            cauchy_delta_m: 0.05,
            ground_normal_z_thresh: 0.90,
            ground_weight_scale: 1.5,
            outer_rounds: 2,
            max_iterations: 20,
            relative_cost_tol: 1e-6,
            min_range_m: 0.15,
            max_range_m: 60.0,
            odom_trans_sigma_m: 0.05,
            odom_rot_sigma_rad: 0.015,
            gravity_prior_sigma_rad: 0.025,
            fix_first_pose: true,
            anchor_trans_sigma_m: 0.05,
            anchor_rot_sigma_rad: 0.02,
            lambda_initial: 1e-3,
            lambda_factor: 10.0,
        }
    }
}

/// Summary diagnostics returned by [`run_lidar_ba`].
#[derive(Clone, Copy, Debug, Default)]
pub struct LidarBaReport {
    pub converged: bool,
    pub iterations: usize,
    pub initial_plane_cost: f64,
    pub final_plane_cost: f64,
    pub voxel_count: usize,
    pub ground_voxel_count: usize,
    pub mean_plane_rmse_before_m: f64,
    pub mean_plane_rmse_after_m: f64,
}

#[derive(Clone, Copy)]
struct IndexedPoint {
    frame: u32,
    local: [f32; 3],
    world: [f32; 3],
}

/// Pre-accumulated local-frame point statistics for one keyframe inside a voxel.
///
/// Storing `(count, mean_local, scatter_local)` is algebraically equivalent to
/// `(N_k, sum_p, sum_pp)` via `sum_pp = scatter_local + N_k * mean_local * mean_local^T`,
/// while eliminating floating-point cancellation at large world coordinates.
#[derive(Clone, Copy)]
struct VoxelCluster {
    frame: usize,
    count: usize,
    mean_local: [f64; 3],
    scatter_local: Mat3,
}

struct PlanarVoxel {
    clusters: Vec<VoxelCluster>,
    total_count: f64,
    is_ground: bool,
    weight: f64,
}

#[derive(Clone, Copy)]
struct OdomEdge {
    from: usize,
    to: usize,
    rel_r: Mat3,
    rel_t: [f64; 3],
}

#[derive(Clone, Copy)]
struct GravityRef {
    frame: usize,
    body_up: [f64; 3],
}

struct VoxelEigen {
    lam0: f64,
    lam1: f64,
    lam2: f64,
    u0: [f64; 3],
    u1: [f64; 3],
    u2: [f64; 3],
    offsets: Vec<[f64; 3]>,
}

struct VoxelDerivatives {
    lam0: f64,
    grad: Vec<[f64; 6]>,
    h_diag: Vec<Mat6>,
    a_vec: Vec<[f64; 6]>,
    b1_vec: Vec<[f64; 6]>,
    b2_vec: Vec<[f64; 6]>,
    c1: f64,
    c2: f64,
}

fn validate_inputs(
    keyframes: &[Keyframe],
    clouds_local: &[Vec<LtMapOptPoint>],
    cfg: &LidarBaConfig,
) -> Result<(), String> {
    if keyframes.is_empty() {
        return Err("lidar_ba requires at least one keyframe".to_string());
    }
    if keyframes.len() != clouds_local.len() {
        return Err(format!(
            "keyframe count ({}) does not match cloud count ({})",
            keyframes.len(),
            clouds_local.len()
        ));
    }
    for (idx, kf) in keyframes.iter().enumerate() {
        if !is_valid_pose(kf.pose) {
            return Err(format!("keyframe {idx} has an invalid pose"));
        }
    }
    if !cfg.root_voxel_size_m.is_finite() || cfg.root_voxel_size_m <= 0.0 {
        return Err("root_voxel_size_m must be finite and positive".to_string());
    }
    if cfg.min_points_per_voxel < 3 {
        return Err("min_points_per_voxel must be at least 3".to_string());
    }
    if cfg.min_frames_per_voxel < 2 {
        return Err("min_frames_per_voxel must be at least 2".to_string());
    }
    if !cfg.eigen_ratio_thresh.is_finite() || cfg.eigen_ratio_thresh <= 0.0 {
        return Err("eigen_ratio_thresh must be finite and positive".to_string());
    }
    if !cfg.max_plane_var_m2.is_finite() || cfg.max_plane_var_m2 <= 0.0 {
        return Err("max_plane_var_m2 must be finite and positive".to_string());
    }
    if !cfg.plane_sigma_m.is_finite() || cfg.plane_sigma_m <= 0.0 {
        return Err("plane_sigma_m must be finite and positive".to_string());
    }
    if !cfg.cauchy_delta_m.is_finite() {
        return Err("cauchy_delta_m must be finite".to_string());
    }
    if !cfg.ground_normal_z_thresh.is_finite()
        || cfg.ground_normal_z_thresh < 0.0
        || cfg.ground_normal_z_thresh > 1.0
    {
        return Err("ground_normal_z_thresh must be in [0, 1]".to_string());
    }
    if !cfg.ground_weight_scale.is_finite() || cfg.ground_weight_scale <= 0.0 {
        return Err("ground_weight_scale must be finite and positive".to_string());
    }
    if cfg.outer_rounds == 0 || cfg.max_iterations == 0 {
        return Err("outer_rounds and max_iterations must be positive".to_string());
    }
    if !cfg.relative_cost_tol.is_finite() || cfg.relative_cost_tol < 0.0 {
        return Err("relative_cost_tol must be finite and non-negative".to_string());
    }
    if !cfg.min_range_m.is_finite()
        || !cfg.max_range_m.is_finite()
        || cfg.min_range_m < 0.0
        || cfg.max_range_m <= cfg.min_range_m
    {
        return Err("invalid [min_range_m, max_range_m] bounds".to_string());
    }
    if !cfg.lambda_initial.is_finite()
        || cfg.lambda_initial <= 0.0
        || !cfg.lambda_factor.is_finite()
        || cfg.lambda_factor <= 1.0
    {
        return Err("invalid Levenberg-Marquardt damping parameters".to_string());
    }
    if !cfg.fix_first_pose
        && (!cfg.anchor_trans_sigma_m.is_finite()
            || cfg.anchor_trans_sigma_m <= 0.0
            || !cfg.anchor_rot_sigma_rad.is_finite()
            || cfg.anchor_rot_sigma_rad <= 0.0)
    {
        return Err("anchor sigmas must be finite and positive when pose 0 is free".to_string());
    }
    Ok(())
}

#[inline]
fn cauchy_cost_and_weight(lam0: f64, delta_sq: f64) -> (f64, f64) {
    let s = lam0.max(0.0);
    if delta_sq > 0.0 {
        let ratio = s / delta_sq;
        (delta_sq * (1.0 + ratio).ln(), 1.0 / (1.0 + ratio))
    } else {
        (s, 1.0)
    }
}

/// Evaluates world covariance and eigenbasis of a voxel in `O(K_frames)` using
/// parallel-axis centered cluster statistics.
fn eval_voxel_eigen(voxel: &PlanarVoxel, states: &[(Mat3, [f64; 3])]) -> Option<VoxelEigen> {
    let k_len = voxel.clusters.len();
    if k_len < 2 || voxel.total_count <= 0.0 {
        return None;
    }

    let mut centroids = Vec::with_capacity(k_len);
    let mut mean_w = [0.0_f64; 3];
    for cl in &voxel.clusters {
        let (ref r_k, t_k) = states[cl.frame];
        let c_k = add3(mat3_vec(r_k, cl.mean_local), t_k);
        let nk = cl.count as f64;
        mean_w[0] += nk * c_k[0];
        mean_w[1] += nk * c_k[1];
        mean_w[2] += nk * c_k[2];
        centroids.push(c_k);
    }
    let inv_n = 1.0 / voxel.total_count;
    mean_w = scale3(mean_w, inv_n);

    let mut offsets = Vec::with_capacity(k_len);
    let mut cov = [[0.0_f64; 3]; 3];
    for (cl, c_k) in voxel.clusters.iter().zip(centroids.into_iter()) {
        let (ref r_k, _) = states[cl.frame];
        let d_k = sub3(c_k, mean_w);
        offsets.push(d_k);

        let nk = cl.count as f64;
        let rc = mat3_mul(r_k, &cl.scatter_local);
        for row in 0..3 {
            for col in row..3 {
                let rot_term =
                    rc[row][0] * r_k[col][0] + rc[row][1] * r_k[col][1] + rc[row][2] * r_k[col][2];
                cov[row][col] += rot_term + nk * d_k[row] * d_k[col];
            }
        }
    }
    for row in 0..3 {
        for col in row..3 {
            cov[row][col] *= inv_n;
            cov[col][row] = cov[row][col];
        }
    }

    let (evals, evecs) = sym_eigen::<3>(&cov)?;
    Some(VoxelEigen {
        lam0: evals[0].max(0.0),
        lam1: evals[1].max(0.0),
        lam2: evals[2].max(0.0),
        u0: [evecs[0][0], evecs[1][0], evecs[2][0]],
        u1: [evecs[0][1], evecs[1][1], evecs[2][1]],
        u2: [evecs[0][2], evecs[1][2], evecs[2][2]],
        offsets,
    })
}

/// Computes exact BALM2 analytical gradient and second-order Hessian factors of
/// `lambda_0` w.r.t. `[dtheta_k; dt_k]` under `R_k' = R_k * Exp(dtheta_k)`, `t_k' = t_k + dt_k`.
///
/// The full `6x6` Hessian block between local cluster indices `a <= b` is:
/// `H(a, b) = delta_{ab} * h_diag[a] - 2 * a_vec[a] a_vec[b]^T + c1 * b1[a] b1[b]^T + c2 * b2[a] b2[b]^T`.
fn eval_voxel_derivatives(
    voxel: &PlanarVoxel,
    states: &[(Mat3, [f64; 3])],
) -> Option<VoxelDerivatives> {
    let eig = eval_voxel_eigen(voxel, states)?;
    let k_len = voxel.clusters.len();
    let inv_n = 1.0 / voxel.total_count;

    let gap_tol = 1e-5 * eig.lam2.max(1e-4);
    let gap1 = eig.lam1 - eig.lam0;
    let gap2 = eig.lam2 - eig.lam0;
    // Guard against eigenvalue crossing if an intermediate iterate temporarily thickens a voxel.
    let planar_enough = eig.lam1 > gap_tol && eig.lam0 < 0.5 * eig.lam1;
    let c1 = if planar_enough && gap1 > gap_tol {
        -2.0 / gap1
    } else {
        0.0
    };
    let c2 = if planar_enough && gap2 > gap_tol {
        -2.0 / gap2
    } else {
        0.0
    };

    let mut grad = Vec::with_capacity(k_len);
    let mut h_diag = Vec::with_capacity(k_len);
    let mut a_vec = Vec::with_capacity(k_len);
    let mut b1_vec = Vec::with_capacity(k_len);
    let mut b2_vec = Vec::with_capacity(k_len);

    for (cl, &d_k) in voxel.clusters.iter().zip(eig.offsets.iter()) {
        let (ref r_k, _) = states[cl.frame];
        let nk = cl.count as f64;
        let frac = nk * inv_n;
        let mu = cl.mean_local;

        let u0_k = mat3_t_vec(r_k, eig.u0);
        let u1_k = mat3_t_vec(r_k, eig.u1);
        let u2_k = mat3_t_vec(r_k, eig.u2);

        let eta0 = dot3(eig.u0, d_k);
        let eta1 = dot3(eig.u1, d_k);
        let eta2 = dot3(eig.u2, d_k);

        let w0 = add3(scale3(mu, nk * eta0), mat3_vec(&cl.scatter_local, u0_k));
        let w1 = add3(scale3(mu, nk * eta1), mat3_vec(&cl.scatter_local, u1_k));
        let w2 = add3(scale3(mu, nk * eta2), mat3_vec(&cl.scatter_local, u2_k));

        let g_rot = scale3(cross3(w0, u0_k), 2.0 * inv_n);
        let g_tr = scale3(eig.u0, 2.0 * frac * eta0);
        grad.push([g_rot[0], g_rot[1], g_rot[2], g_tr[0], g_tr[1], g_tr[2]]);

        let mu_x_u0 = cross3(mu, u0_k);
        a_vec.push([
            frac * mu_x_u0[0],
            frac * mu_x_u0[1],
            frac * mu_x_u0[2],
            frac * eig.u0[0],
            frac * eig.u0[1],
            frac * eig.u0[2],
        ]);

        let b1_rot = scale3(add3(cross3(w0, u1_k), cross3(w1, u0_k)), inv_n);
        let b1_tr = scale3(add3(scale3(eig.u1, eta0), scale3(eig.u0, eta1)), frac);
        b1_vec.push([
            b1_rot[0], b1_rot[1], b1_rot[2], b1_tr[0], b1_tr[1], b1_tr[2],
        ]);

        let b2_rot = scale3(add3(cross3(w0, u2_k), cross3(w2, u0_k)), inv_n);
        let b2_tr = scale3(add3(scale3(eig.u2, eta0), scale3(eig.u0, eta2)), frac);
        b2_vec.push([
            b2_rot[0], b2_rot[1], b2_rot[2], b2_tr[0], b2_tr[1], b2_tr[2],
        ]);

        // Block-diagonal fixed-plane Hessian `H_1a + H_1c`.
        let s_u0 = skew3(u0_k);
        let s_c = mat3_mul(&s_u0, &cl.scatter_local);
        let u0_dot_w0 = dot3(u0_k, w0);

        let mut hd = [[0.0_f64; 6]; 6];
        for r in 0..3 {
            for c in 0..3 {
                let ucut =
                    s_c[r][0] * s_u0[c][0] + s_c[r][1] * s_u0[c][1] + s_c[r][2] * s_u0[c][2];
                let h1a_rr = 2.0 * inv_n * (ucut + nk * mu_x_u0[r] * mu_x_u0[c]);
                let diag_curv = if r == c { u0_dot_w0 } else { 0.0 };
                let h1c_rr =
                    2.0 * inv_n * (0.5 * (u0_k[r] * w0[c] + w0[r] * u0_k[c]) - diag_curv);
                hd[r][c] = h1a_rr + h1c_rr;

                let h1a_rt = 2.0 * frac * mu_x_u0[r] * eig.u0[c];
                hd[r][3 + c] = h1a_rt;
                hd[3 + c][r] = h1a_rt;

                hd[3 + r][3 + c] = 2.0 * frac * eig.u0[r] * eig.u0[c];
            }
        }
        h_diag.push(hd);
    }

    Some(VoxelDerivatives {
        lam0: eig.lam0,
        grad,
        h_diag,
        a_vec,
        b1_vec,
        b2_vec,
        c1,
        c2,
    })
}

fn thin_clusters(clusters: Vec<VoxelCluster>, max_frames: usize) -> Vec<VoxelCluster> {
    if max_frames < 2 || clusters.len() <= max_frames {
        return clusters;
    }
    let len = clusters.len();
    let mut out = Vec::with_capacity(max_frames);
    for slot in 0..max_frames {
        let idx = slot * (len - 1) / (max_frames - 1);
        out.push(clusters[idx]);
    }
    out
}

fn make_planar_voxel(
    pts: &[IndexedPoint],
    u0: [f64; 3],
    cfg: &LidarBaConfig,
) -> Option<PlanarVoxel> {
    // Points inherit strictly non-decreasing `frame` ordering from root insertion.
    let mut clusters: Vec<VoxelCluster> = Vec::new();
    let mut start = 0usize;
    while start < pts.len() {
        let frame = pts[start].frame;
        let mut end = start + 1;
        while end < pts.len() && pts[end].frame == frame {
            end += 1;
        }
        let run = &pts[start..end];
        let count = run.len();
        let inv_c = 1.0 / (count as f64);
        let mut mean = [0.0_f64; 3];
        for p in run {
            mean[0] += p.local[0] as f64;
            mean[1] += p.local[1] as f64;
            mean[2] += p.local[2] as f64;
        }
        mean = scale3(mean, inv_c);

        let mut scatter = [[0.0_f64; 3]; 3];
        for p in run {
            let d = [
                p.local[0] as f64 - mean[0],
                p.local[1] as f64 - mean[1],
                p.local[2] as f64 - mean[2],
            ];
            for r in 0..3 {
                for c in r..3 {
                    scatter[r][c] += d[r] * d[c];
                }
            }
        }
        for r in 0..3 {
            for c in (r + 1)..3 {
                scatter[c][r] = scatter[r][c];
            }
        }
        clusters.push(VoxelCluster {
            frame: frame as usize,
            count,
            mean_local: mean,
            scatter_local: scatter,
        });
        start = end;
    }

    if clusters.len() < cfg.min_frames_per_voxel {
        return None;
    }
    let clusters = thin_clusters(clusters, cfg.max_frames_per_voxel);
    let total_count: f64 = clusters.iter().map(|c| c.count as f64).sum();
    if total_count <= 0.0 {
        return None;
    }

    let min_kf = clusters.first().map(|c| c.frame).unwrap_or(0);
    let max_kf = clusters.last().map(|c| c.frame).unwrap_or(min_kf);
    let frame_span = max_kf.saturating_sub(min_kf);
    let is_ground = u0[2].abs() > cfg.ground_normal_z_thresh;

    // Weight by number of observing keyframes so multi-revisit planes keep uniform per-frame pull.
    let mut weight = (clusters.len() as f64) / (2.0 * cfg.plane_sigma_m * cfg.plane_sigma_m);
    if is_ground {
        let g_scale = cfg.ground_weight_scale.clamp(0.5, 5.0);
        let span_bonus = if frame_span >= 10 {
            1.0 + 0.5 * (g_scale - 1.0).max(0.0)
        } else {
            1.0
        };
        weight *= (g_scale * span_bonus).clamp(0.5, 5.0);
    }

    Some(PlanarVoxel {
        clusters,
        total_count,
        is_ground,
        weight,
    })
}

fn count_distinct_sorted_frames(pts: &[IndexedPoint]) -> usize {
    if pts.is_empty() {
        return 0;
    }
    let mut count = 1usize;
    let mut prev = pts[0].frame;
    for p in &pts[1..] {
        if p.frame != prev {
            count += 1;
            prev = p.frame;
        }
    }
    count
}

fn world_points_eigen(pts: &[IndexedPoint]) -> Option<([f64; 3], [f64; 3])> {
    let inv_n = 1.0 / (pts.len() as f64);
    let mut mean = [0.0_f64; 3];
    for p in pts {
        mean[0] += p.world[0] as f64;
        mean[1] += p.world[1] as f64;
        mean[2] += p.world[2] as f64;
    }
    mean = scale3(mean, inv_n);

    let mut cov = [[0.0_f64; 3]; 3];
    for p in pts {
        let d = [
            p.world[0] as f64 - mean[0],
            p.world[1] as f64 - mean[1],
            p.world[2] as f64 - mean[2],
        ];
        for r in 0..3 {
            for c in r..3 {
                cov[r][c] += d[r] * d[c];
            }
        }
    }
    for r in 0..3 {
        for c in r..3 {
            cov[r][c] *= inv_n;
            cov[c][r] = cov[r][c];
        }
    }
    let (evals, evecs) = sym_eigen::<3>(&cov)?;
    Some((
        [evals[0].max(0.0), evals[1].max(0.0), evals[2].max(0.0)],
        [evecs[0][0], evecs[1][0], evecs[2][0]],
    ))
}

fn subdivide_voxel(
    pts: Vec<IndexedPoint>,
    origin: [f64; 3],
    size: f64,
    depth: usize,
    cfg: &LidarBaConfig,
    root_ratio_thresh: f64,
    out: &mut Vec<PlanarVoxel>,
) {
    if pts.len() < cfg.min_points_per_voxel {
        return;
    }
    if count_distinct_sorted_frames(&pts) < cfg.min_frames_per_voxel {
        return;
    }

    let Some((evals, u0)) = world_points_eigen(&pts) else {
        return;
    };
    let ratio_thresh = if depth == 0 {
        root_ratio_thresh
    } else {
        cfg.eigen_ratio_thresh
    };
    let is_planar =
        evals[1] > 1e-4 && (evals[0] / evals[1]) < ratio_thresh && evals[0] < cfg.max_plane_var_m2;

    if is_planar {
        if let Some(voxel) = make_planar_voxel(&pts, u0, cfg) {
            out.push(voxel);
        }
        return;
    }

    if depth >= cfg.max_depth {
        return;
    }

    let half = 0.5 * size;
    let center = [origin[0] + half, origin[1] + half, origin[2] + half];
    let mut children: [Vec<IndexedPoint>; 8] = std::array::from_fn(|_| Vec::new());
    for p in pts {
        let ox = usize::from((p.world[0] as f64) >= center[0]);
        let oy = usize::from((p.world[1] as f64) >= center[1]);
        let oz = usize::from((p.world[2] as f64) >= center[2]);
        children[ox | (oy << 1) | (oz << 2)].push(p);
    }

    for (oct, child_pts) in children.into_iter().enumerate() {
        if child_pts.len() < cfg.min_points_per_voxel {
            continue;
        }
        let child_origin = [
            origin[0] + if (oct & 1) != 0 { half } else { 0.0 },
            origin[1] + if (oct & 2) != 0 { half } else { 0.0 },
            origin[2] + if (oct & 4) != 0 { half } else { 0.0 },
        ];
        subdivide_voxel(
            child_pts,
            child_origin,
            half,
            depth + 1,
            cfg,
            root_ratio_thresh,
            out,
        );
    }
}

fn build_planar_voxels(
    states: &[(Mat3, [f64; 3])],
    clouds_local: &[Vec<LtMapOptPoint>],
    cfg: &LidarBaConfig,
    root_ratio_thresh: f64,
) -> Vec<PlanarVoxel> {
    let root_size = cfg.root_voxel_size_m;
    let inv_root = 1.0 / root_size;
    let min_r2 = cfg.min_range_m * cfg.min_range_m;
    let max_r2 = cfg.max_range_m * cfg.max_range_m;

    let mut grid: FastHashMap<(i32, i32, i32), Vec<IndexedPoint>> = fast_map_with_capacity(4096);
    for (frame_idx, (cloud, &(ref r_i, t_i))) in clouds_local.iter().zip(states.iter()).enumerate() {
        let frame = frame_idx as u32;
        for &p in cloud {
            if !p.is_finite() {
                continue;
            }
            let lx = p.x as f64;
            let ly = p.y as f64;
            let lz = p.z as f64;
            let r2 = lx * lx + ly * ly + lz * lz;
            if r2 < min_r2 || r2 > max_r2 {
                continue;
            }
            let pw = add3(mat3_vec(r_i, [lx, ly, lz]), t_i);
            // Center voxel (0,0,0) on [-0.5*s, 0.5*s)^3 so origin planes do not straddle boundaries.
            let ix = ((pw[0] + 0.5 * root_size) * inv_root).floor() as i32;
            let iy = ((pw[1] + 0.5 * root_size) * inv_root).floor() as i32;
            let iz = ((pw[2] + 0.5 * root_size) * inv_root).floor() as i32;
            grid.entry((ix, iy, iz)).or_default().push(IndexedPoint {
                frame,
                local: [p.x, p.y, p.z],
                world: [pw[0] as f32, pw[1] as f32, pw[2] as f32],
            });
        }
    }

    // Sort root voxel keys for deterministic accumulation order across platforms.
    let mut keys: Vec<(i32, i32, i32)> = grid.keys().copied().collect();
    keys.sort_unstable();

    let mut voxels = Vec::with_capacity(keys.len());
    for key in keys {
        if let Some(pts) = grid.remove(&key) {
            let origin = [
                (key.0 as f64 - 0.5) * root_size,
                (key.1 as f64 - 0.5) * root_size,
                (key.2 as f64 - 0.5) * root_size,
            ];
            subdivide_voxel(
                pts,
                origin,
                root_size,
                0,
                cfg,
                root_ratio_thresh,
                &mut voxels,
            );
        }
    }
    voxels
}

/// Converts a right-tangent SE(3) Jacobian (`dt = R * dv`) to decoupled
/// `SO(3) x R^3` boxplus (`dt_world`) via `dv = R^T * dt_world`.
#[inline]
fn convert_se3_jac_to_boxplus(h_se3: &Mat6, rot: &Mat3) -> Mat6 {
    let mut out = [[0.0_f64; 6]; 6];
    for r in 0..6 {
        out[r][0] = h_se3[r][0];
        out[r][1] = h_se3[r][1];
        out[r][2] = h_se3[r][2];
        for c in 0..3 {
            out[r][3 + c] =
                h_se3[r][3] * rot[c][0] + h_se3[r][4] * rot[c][1] + h_se3[r][5] * rot[c][2];
        }
    }
    out
}

#[inline]
fn se3_between_residual_only(
    z_r: &Mat3,
    z_t: [f64; 3],
    from_r: &Mat3,
    from_t: [f64; 3],
    to_r: &Mat3,
    to_t: [f64; 3],
) -> [f64; 6] {
    let from_rt = mat3_transpose(from_r);
    let p_r = mat3_mul(&from_rt, to_r);
    let p_t = mat3_vec(&from_rt, sub3(to_t, from_t));
    let z_rt = mat3_transpose(z_r);
    let d_r = mat3_mul(&z_rt, &p_r);
    let d_t = mat3_vec(&z_rt, sub3(p_t, z_t));
    se3_log(&d_r, d_t)
}

fn eval_plane_metrics(
    voxels: &[PlanarVoxel],
    states: &[(Mat3, [f64; 3])],
    cauchy_delta_sq: f64,
) -> (f64, f64) {
    if voxels.is_empty() {
        return (0.0, 0.0);
    }
    let mut cost_sum = 0.0;
    let mut rmse_sum = 0.0;
    let mut valid = 0usize;
    for voxel in voxels {
        if let Some(eig) = eval_voxel_eigen(voxel, states) {
            let (rho, _) = cauchy_cost_and_weight(eig.lam0, cauchy_delta_sq);
            cost_sum += voxel.weight * rho;
            rmse_sum += eig.lam0.sqrt();
            valid += 1;
        }
    }
    let mean_rmse = if valid > 0 {
        rmse_sum / (valid as f64)
    } else {
        0.0
    };
    (cost_sum, mean_rmse)
}

fn eval_total_cost(
    voxels: &[PlanarVoxel],
    odom_edges: &[OdomEdge],
    grav_refs: &[GravityRef],
    init_pose0: &(Mat3, [f64; 3]),
    states: &[(Mat3, [f64; 3])],
    cfg: &LidarBaConfig,
) -> f64 {
    let delta_sq = if cfg.cauchy_delta_m > 0.0 {
        cfg.cauchy_delta_m * cfg.cauchy_delta_m
    } else {
        0.0
    };
    let mut total = 0.0;

    for voxel in voxels {
        if let Some(eig) = eval_voxel_eigen(voxel, states) {
            let (rho, _) = cauchy_cost_and_weight(eig.lam0, delta_sq);
            total += voxel.weight * rho;
        }
    }

    let w_odom_r = if cfg.odom_rot_sigma_rad > 0.0 {
        1.0 / (cfg.odom_rot_sigma_rad * cfg.odom_rot_sigma_rad)
    } else {
        0.0
    };
    let w_odom_t = if cfg.odom_trans_sigma_m > 0.0 {
        1.0 / (cfg.odom_trans_sigma_m * cfg.odom_trans_sigma_m)
    } else {
        0.0
    };
    if w_odom_r > 0.0 || w_odom_t > 0.0 {
        for edge in odom_edges {
            let (ref fr, ft) = states[edge.from];
            let (ref tr, tt) = states[edge.to];
            let err = se3_between_residual_only(&edge.rel_r, edge.rel_t, fr, ft, tr, tt);
            let er2 = err[0] * err[0] + err[1] * err[1] + err[2] * err[2];
            let et2 = err[3] * err[3] + err[4] * err[4] + err[5] * err[5];
            total += 0.5 * (w_odom_r * er2 + w_odom_t * et2);
        }
    }

    if cfg.gravity_prior_sigma_rad > 0.0 {
        let w_g = 1.0 / (cfg.gravity_prior_sigma_rad * cfg.gravity_prior_sigma_rad);
        for gr in grav_refs {
            let (eg, _) = evaluate_gravity_prior(&states[gr.frame].0, gr.body_up);
            total += 0.5 * w_g * dot3(eg, eg);
        }
    }

    if !cfg.fix_first_pose {
        let w_ar = 1.0 / (cfg.anchor_rot_sigma_rad * cfg.anchor_rot_sigma_rad);
        let w_at = 1.0 / (cfg.anchor_trans_sigma_m * cfg.anchor_trans_sigma_m);
        let (ref r0, t0) = states[0];
        let r_rel = mat3_mul(&mat3_transpose(&init_pose0.0), r0);
        let er = so3_log(&r_rel);
        let et = sub3(t0, init_pose0.1);
        total += 0.5 * (w_ar * dot3(er, er) + w_at * dot3(et, et));
    }

    total
}

fn assemble_normal_system(
    sys: &mut BlockSparseSystem<6>,
    voxels: &[PlanarVoxel],
    odom_edges: &[OdomEdge],
    grav_refs: &[GravityRef],
    init_pose0: &(Mat3, [f64; 3]),
    states: &[(Mat3, [f64; 3])],
    cfg: &LidarBaConfig,
) {
    sys.clear();
    let free_offset = usize::from(cfg.fix_first_pose);
    let delta_sq = if cfg.cauchy_delta_m > 0.0 {
        cfg.cauchy_delta_m * cfg.cauchy_delta_m
    } else {
        0.0
    };

    // 1. BALM2 multi-frame planar eigen-factors.
    for voxel in voxels {
        let Some(deriv) = eval_voxel_derivatives(voxel, states) else {
            continue;
        };
        let (_, w_cauchy) = cauchy_cost_and_weight(deriv.lam0, delta_sq);
        let w_eff = voxel.weight * w_cauchy;
        if !(w_eff > 0.0) || !w_eff.is_finite() {
            continue;
        }
        let k_len = voxel.clusters.len();
        for a in 0..k_len {
            let fa_raw = voxel.clusters[a].frame;
            if fa_raw < free_offset {
                continue;
            }
            let fa = fa_raw - free_offset;
            let mut g_scaled = [0.0_f64; 6];
            for r in 0..6 {
                g_scaled[r] = w_eff * deriv.grad[a][r];
            }
            sys.add_grad(fa, &g_scaled);

            for b in a..k_len {
                let fb_raw = voxel.clusters[b].frame;
                if fb_raw < free_offset {
                    continue;
                }
                let fb = fb_raw - free_offset;
                let mut blk = [[0.0_f64; 6]; 6];
                for r in 0..6 {
                    let ar = deriv.a_vec[a][r];
                    let b1r = deriv.b1_vec[a][r];
                    let b2r = deriv.b2_vec[a][r];
                    for c in 0..6 {
                        let diag_val = if a == b { deriv.h_diag[a][r][c] } else { 0.0 };
                        let val = diag_val
                            - 2.0 * ar * deriv.a_vec[b][c]
                            + deriv.c1 * b1r * deriv.b1_vec[b][c]
                            + deriv.c2 * b2r * deriv.b2_vec[b][c];
                        blk[r][c] = w_eff * val;
                    }
                }
                sys.add_block(fa, fb, &blk);
            }
        }
    }

    // 2. Weak sequential odometry priors.
    let w_odom_r = if cfg.odom_rot_sigma_rad > 0.0 {
        1.0 / (cfg.odom_rot_sigma_rad * cfg.odom_rot_sigma_rad)
    } else {
        0.0
    };
    let w_odom_t = if cfg.odom_trans_sigma_m > 0.0 {
        1.0 / (cfg.odom_trans_sigma_m * cfg.odom_trans_sigma_m)
    } else {
        0.0
    };
    if w_odom_r > 0.0 || w_odom_t > 0.0 {
        let diag_w = [w_odom_r, w_odom_r, w_odom_r, w_odom_t, w_odom_t, w_odom_t];
        for edge in odom_edges {
            let (ref fr, ft) = states[edge.from];
            let (ref tr, tt) = states[edge.to];
            let (err, hf_se3, ht_se3) =
                se3_between_residual_and_jacobians(&edge.rel_r, edge.rel_t, fr, ft, tr, tt);
            let hf = convert_se3_jac_to_boxplus(&hf_se3, fr);
            let ht = convert_se3_jac_to_boxplus(&ht_se3, tr);

            if edge.from >= free_offset {
                let fi = edge.from - free_offset;
                let mut hff = [[0.0_f64; 6]; 6];
                let mut gf = [0.0_f64; 6];
                for r in 0..6 {
                    let mut gsum = 0.0;
                    for k in 0..6 {
                        gsum += hf[k][r] * diag_w[k] * err[k];
                    }
                    gf[r] = gsum;
                    for c in 0..6 {
                        let mut sum = 0.0;
                        for k in 0..6 {
                            sum += hf[k][r] * diag_w[k] * hf[k][c];
                        }
                        hff[r][c] = sum;
                    }
                }
                sys.add_block(fi, fi, &hff);
                sys.add_grad(fi, &gf);
            }

            if edge.to >= free_offset {
                let ti = edge.to - free_offset;
                let mut htt = [[0.0_f64; 6]; 6];
                let mut gt = [0.0_f64; 6];
                for r in 0..6 {
                    let mut gsum = 0.0;
                    for k in 0..6 {
                        gsum += ht[k][r] * diag_w[k] * err[k];
                    }
                    gt[r] = gsum;
                    for c in 0..6 {
                        let mut sum = 0.0;
                        for k in 0..6 {
                            sum += ht[k][r] * diag_w[k] * ht[k][c];
                        }
                        htt[r][c] = sum;
                    }
                }
                sys.add_block(ti, ti, &htt);
                sys.add_grad(ti, &gt);

                if edge.from >= free_offset {
                    let fi = edge.from - free_offset;
                    let mut hft = [[0.0_f64; 6]; 6];
                    for r in 0..6 {
                        for c in 0..6 {
                            let mut sum = 0.0;
                            for k in 0..6 {
                                sum += hf[k][r] * diag_w[k] * ht[k][c];
                            }
                            hft[r][c] = sum;
                        }
                    }
                    sys.add_block(fi, ti, &hft);
                }
            }
        }
    }

    // 3. Optional soft gravity priors.
    if cfg.gravity_prior_sigma_rad > 0.0 {
        let w_g = 1.0 / (cfg.gravity_prior_sigma_rad * cfg.gravity_prior_sigma_rad);
        for gr in grav_refs {
            if gr.frame < free_offset {
                continue;
            }
            let ni = gr.frame - free_offset;
            let (eg, jr) = evaluate_gravity_prior(&states[gr.frame].0, gr.body_up);
            let mut h_blk = [[0.0_f64; 6]; 6];
            let mut g_vec = [0.0_f64; 6];
            for r in 0..3 {
                let mut gsum = 0.0;
                for k in 0..3 {
                    gsum += jr[k][r] * eg[k];
                }
                g_vec[r] = w_g * gsum;
                for c in 0..3 {
                    let mut sum = 0.0;
                    for k in 0..3 {
                        sum += jr[k][r] * jr[k][c];
                    }
                    h_blk[r][c] = w_g * sum;
                }
            }
            sys.add_block(ni, ni, &h_blk);
            sys.add_grad(ni, &g_vec);
        }
    }

    // 4. Optional weak 6-DoF gauge anchor on keyframe 0 when pose 0 is free.
    if !cfg.fix_first_pose {
        let w_ar = 1.0 / (cfg.anchor_rot_sigma_rad * cfg.anchor_rot_sigma_rad);
        let w_at = 1.0 / (cfg.anchor_trans_sigma_m * cfg.anchor_trans_sigma_m);
        let (ref r0, t0) = states[0];
        let r_rel = mat3_mul(&mat3_transpose(&init_pose0.0), r0);
        let er = so3_log(&r_rel);
        let jr_inv = so3_right_jacobian_inv(er);
        let et = sub3(t0, init_pose0.1);

        let mut h0 = [[0.0_f64; 6]; 6];
        let mut g0 = [0.0_f64; 6];
        let g_rot = scale3(mat3_t_vec(&jr_inv, er), w_ar);
        for r in 0..3 {
            g0[r] = g_rot[r];
            g0[3 + r] = w_at * et[r];
            h0[3 + r][3 + r] = w_at;
            for c in 0..3 {
                let mut sum = 0.0;
                for k in 0..3 {
                    sum += jr_inv[k][r] * jr_inv[k][c];
                }
                h0[r][c] = w_ar * sum;
            }
        }
        sys.add_block(0, 0, &h0);
        sys.add_grad(0, &g0);
    }
}

fn solve_lm_round(
    voxels: &[PlanarVoxel],
    odom_edges: &[OdomEdge],
    grav_refs: &[GravityRef],
    init_pose0: &(Mat3, [f64; 3]),
    states: &mut [(Mat3, [f64; 3])],
    cfg: &LidarBaConfig,
) -> (bool, usize) {
    let n = states.len();
    let free_offset = usize::from(cfg.fix_first_pose);
    let free_n = n.saturating_sub(free_offset);
    if free_n == 0 || voxels.is_empty() {
        return (true, 0);
    }

    // Pre-register sparsity structure once per outer round for minimum-degree ordering.
    let mut sys = BlockSparseSystem::<6>::new(free_n);
    for edge in odom_edges {
        if edge.from >= free_offset && edge.to >= free_offset {
            sys.add_block(
                edge.from - free_offset,
                edge.to - free_offset,
                &[[0.0; 6]; 6],
            );
        }
    }
    for voxel in voxels {
        let k_len = voxel.clusters.len();
        for a in 0..k_len {
            let fa = voxel.clusters[a].frame;
            if fa < free_offset {
                continue;
            }
            for b in (a + 1)..k_len {
                let fb = voxel.clusters[b].frame;
                if fb < free_offset {
                    continue;
                }
                sys.add_block(fa - free_offset, fb - free_offset, &[[0.0; 6]; 6]);
            }
        }
    }
    let order = sys.compute_min_degree_order();

    let mut current_cost = eval_total_cost(voxels, odom_edges, grav_refs, init_pose0, states, cfg);
    let mut lambda = cfg.lambda_initial;
    let max_lambda = 1e14;
    let mut iterations = 0usize;
    let mut converged = false;
    let mut candidate = states.to_vec();

    for _iter in 0..cfg.max_iterations {
        assemble_normal_system(
            &mut sys, voxels, odom_edges, grav_refs, init_pose0, states, cfg,
        );
        if sys.grad_inf_norm() <= 1e-9 {
            converged = true;
            break;
        }

        let prev_cost = current_cost;
        let mut accepted = false;
        let mut max_step = 0.0_f64;
        for _try in 0..24 {
            if let Some(dx) = sys.solve_sparse_cholesky(lambda, &order) {
                let mut rot_max = 0.0_f64;
                let mut trans_max = 0.0_f64;
                for d in &dx {
                    let rn = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                    let tn = (d[3] * d[3] + d[4] * d[4] + d[5] * d[5]).sqrt();
                    rot_max = rot_max.max(rn);
                    trans_max = trans_max.max(tn);
                }
                // Reject excessively large steps that could jump across local basins or wrap SO(3).
                if rot_max.is_finite()
                    && trans_max.is_finite()
                    && rot_max <= 0.5
                    && trans_max <= 5.0
                {
                    candidate.copy_from_slice(states);
                    for i in free_offset..n {
                        let d = &dx[i - free_offset];
                        let dr = so3_exp([d[0], d[1], d[2]]);
                        let (ref r_i, t_i) = states[i];
                        candidate[i] = (
                            mat3_mul(r_i, &dr),
                            [t_i[0] + d[3], t_i[1] + d[4], t_i[2] + d[5]],
                        );
                    }
                    let new_cost =
                        eval_total_cost(voxels, odom_edges, grav_refs, init_pose0, &candidate, cfg);
                    if new_cost.is_finite() && new_cost < prev_cost {
                        states.copy_from_slice(&candidate);
                        current_cost = new_cost;
                        lambda = (lambda / cfg.lambda_factor).max(1e-12);
                        max_step = rot_max.max(trans_max);
                        accepted = true;
                        break;
                    }
                }
            }
            lambda *= cfg.lambda_factor;
            if lambda > max_lambda {
                break;
            }
        }

        if !accepted {
            // Stationary point where no further damped step strictly lowers the objective.
            converged = iterations > 0 || sys.grad_inf_norm() <= 1e-6;
            break;
        }
        iterations += 1;
        let decrease = prev_cost - current_cost;
        let rel = if prev_cost > 1e-12 {
            decrease / prev_cost
        } else {
            decrease
        };
        if rel <= cfg.relative_cost_tol || max_step <= 1e-7 {
            converged = true;
            break;
        }
    }

    (converged, iterations)
}

/// Runs BALM2 multi-scale voxel LiDAR bundle adjustment over `keyframes` and their
/// corresponding body-frame point clouds `clouds_local`.
pub fn run_lidar_ba(
    keyframes: &[Keyframe],
    clouds_local: &[Vec<LtMapOptPoint>],
    cfg: &LidarBaConfig,
) -> Result<(Vec<Keyframe>, LidarBaReport), String> {
    validate_inputs(keyframes, clouds_local, cfg)?;

    let n = keyframes.len();
    if n < 2 {
        let out = keyframes
            .iter()
            .map(|kf| Keyframe {
                patch_name: kf.patch_name.clone(),
                pose: normalize_pose(kf.pose),
            })
            .collect();
        return Ok((
            out,
            LidarBaReport {
                converged: true,
                ..LidarBaReport::default()
            },
        ));
    }

    let initial_states: Vec<(Mat3, [f64; 3])> = keyframes
        .iter()
        .map(|kf| {
            let tf = RigidTransform::from_pose(kf.pose);
            (tf.r, tf.t)
        })
        .collect();
    let init_pose0 = initial_states[0];

    let mut odom_edges = Vec::with_capacity(n - 1);
    for i in 0..(n - 1) {
        let rel = between_poses(keyframes[i].pose, keyframes[i + 1].pose);
        let tf = RigidTransform::from_pose(rel);
        odom_edges.push(OdomEdge {
            from: i,
            to: i + 1,
            rel_r: tf.r,
            rel_t: tf.t,
        });
    }

    let grav_refs: Vec<GravityRef> = initial_states
        .iter()
        .enumerate()
        .map(|(i, (r, _))| GravityRef {
            frame: i,
            body_up: [r[2][0], r[2][1], r[2][2]],
        })
        .collect();

    let mut states = initial_states.clone();
    let mut final_voxels: Vec<PlanarVoxel> = Vec::new();
    let mut total_iterations = 0usize;
    let mut last_converged = false;

    for round in 0..cfg.outer_rounds {
        // On coarse outer rounds, gently relax root planarity ratio to capture larger initial
        // revisit offsets (e.g., 15 cm Z-ramps) before tightening on the final round.
        let is_final_round = round + 1 == cfg.outer_rounds;
        let root_ratio = if !is_final_round {
            (cfg.eigen_ratio_thresh * 2.0).min(0.15)
        } else {
            cfg.eigen_ratio_thresh
        };
        let voxels = build_planar_voxels(&states, clouds_local, cfg, root_ratio);
        if voxels.is_empty() {
            if round == 0 {
                let out = keyframes
                    .iter()
                    .map(|kf| Keyframe {
                        patch_name: kf.patch_name.clone(),
                        pose: normalize_pose(kf.pose),
                    })
                    .collect();
                return Ok((
                    out,
                    LidarBaReport {
                        converged: true,
                        ..LidarBaReport::default()
                    },
                ));
            }
            break;
        }

        let prev_states = states.clone();
        let (round_conv, round_iters) = solve_lm_round(
            &voxels,
            &odom_edges,
            &grav_refs,
            &init_pose0,
            &mut states,
            cfg,
        );
        total_iterations += round_iters;
        last_converged = round_conv;
        final_voxels = voxels;

        // Skip redundant re-voxelization when poses have already stabilized.
        if !is_final_round {
            let mut max_delta = 0.0_f64;
            for (a, b) in prev_states.iter().zip(states.iter()) {
                let dt = sub3(a.1, b.1);
                let dn = dot3(dt, dt).sqrt();
                max_delta = max_delta.max(dn);
            }
            if max_delta < 1e-4 && round_conv {
                // Rebuild once at exact `cfg.eigen_ratio_thresh` for canonical reporting.
                let fine_voxels =
                    build_planar_voxels(&states, clouds_local, cfg, cfg.eigen_ratio_thresh);
                if !fine_voxels.is_empty() {
                    final_voxels = fine_voxels;
                }
                break;
            }
        }
    }

    let delta_sq = if cfg.cauchy_delta_m > 0.0 {
        cfg.cauchy_delta_m * cfg.cauchy_delta_m
    } else {
        0.0
    };
    let (initial_plane_cost, mean_plane_rmse_before_m) =
        eval_plane_metrics(&final_voxels, &initial_states, delta_sq);
    let (final_plane_cost, mean_plane_rmse_after_m) =
        eval_plane_metrics(&final_voxels, &states, delta_sq);
    let ground_voxel_count = final_voxels.iter().filter(|v| v.is_ground).count();

    let mut out_keyframes = Vec::with_capacity(n);
    for (kf, (r, t)) in keyframes.iter().zip(states.iter()) {
        let pose = pose_from_rt(r, *t);
        if !is_valid_pose(pose) {
            return Err("lidar_ba produced non-finite pose".to_string());
        }
        out_keyframes.push(Keyframe {
            patch_name: kf.patch_name.clone(),
            pose,
        });
    }

    Ok((
        out_keyframes,
        LidarBaReport {
            converged: last_converged,
            iterations: total_iterations,
            initial_plane_cost,
            final_plane_cost,
            voxel_count: final_voxels.len(),
            ground_voxel_count,
            mean_plane_rmse_before_m,
            mean_plane_rmse_after_m,
        },
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::se3::{norm3, pose_with_rpy, rot_from_pose, LtMapOptPose};

    fn boxplus_state(state: (Mat3, [f64; 3]), xi: [f64; 6]) -> (Mat3, [f64; 3]) {
        let dr = so3_exp([xi[0], xi[1], xi[2]]);
        (
            mat3_mul(&state.0, &dr),
            [
                state.1[0] + xi[3],
                state.1[1] + xi[4],
                state.1[2] + xi[5],
            ],
        )
    }

    fn make_cluster(frame: usize, local_pts: &[[f64; 3]]) -> VoxelCluster {
        let count = local_pts.len();
        let inv_c = 1.0 / (count as f64);
        let mut mean = [0.0_f64; 3];
        for &p in local_pts {
            mean = add3(mean, p);
        }
        mean = scale3(mean, inv_c);
        let mut scatter = [[0.0_f64; 3]; 3];
        for &p in local_pts {
            let d = sub3(p, mean);
            for r in 0..3 {
                for c in 0..3 {
                    scatter[r][c] += d[r] * d[c];
                }
            }
        }
        VoxelCluster {
            frame,
            count,
            mean_local: mean,
            scatter_local: scatter,
        }
    }

    // Verifies exact analytical BALM2 gradient, exact second-order eigen-Hessian,
    // and full assembled objective gradient against central finite differences.
    #[test]
    fn finite_diff_grad_and_hess() {
        // Non-axis-aligned tilted world plane with arbitrary 3D frame poses and large offset.
        let n_raw = [0.25_f64, -0.35, 0.90];
        let n_unit = scale3(n_raw, 1.0 / norm3(n_raw));
        let t1_raw = cross3(n_unit, [1.0, 0.0, 0.0]);
        let t1 = scale3(t1_raw, 1.0 / norm3(t1_raw));
        let t2 = cross3(n_unit, t1);
        let plane_origin = [12.3, -7.8, 4.2];

        let raw_poses = [
            pose_with_rpy(
                LtMapOptPose {
                    x: 11.4,
                    y: -8.3,
                    z: 5.1,
                    ..Default::default()
                },
                0.18,
                -0.27,
                0.65,
            ),
            pose_with_rpy(
                LtMapOptPose {
                    x: 12.9,
                    y: -7.1,
                    z: 4.9,
                    ..Default::default()
                },
                -0.22,
                0.31,
                -0.85,
            ),
            pose_with_rpy(
                LtMapOptPose {
                    x: 12.1,
                    y: -6.9,
                    z: 5.4,
                    ..Default::default()
                },
                0.35,
                0.14,
                1.40,
            ),
            pose_with_rpy(
                LtMapOptPose {
                    x: 13.2,
                    y: -8.5,
                    z: 4.7,
                    ..Default::default()
                },
                -0.11,
                -0.38,
                2.15,
            ),
        ];

        // Perturb frames slightly off truth so lambda_0 > 0 and all curvature terms are non-zero.
        let perturbs: [[f64; 6]; 4] = [
            [0.015, -0.010, 0.020, 0.018, -0.012, 0.014],
            [-0.012, 0.018, -0.015, -0.015, 0.010, -0.020],
            [0.008, 0.014, -0.011, 0.012, 0.017, -0.009],
            [-0.016, -0.009, 0.013, -0.011, -0.014, 0.016],
        ];

        let mut true_states = Vec::new();
        let mut states = Vec::new();
        let mut clusters = Vec::new();
        let mut total_count = 0usize;

        for (k, &pose) in raw_poses.iter().enumerate() {
            let tf = RigidTransform::from_pose(pose);
            true_states.push((tf.r, tf.t));
            states.push(boxplus_state((tf.r, tf.t), perturbs[k]));

            let mut local_pts = Vec::new();
            for a in -2..=2 {
                for b in -2..=2 {
                    let u = (a as f64) * 0.18 + 0.03 * (k as f64);
                    let v = (b as f64) * 0.16 - 0.025 * (k as f64);
                    let ripple = 0.004 * ((a * 3 + b * 5 + k as i32) as f64).sin();
                    let pw = add3(
                        add3(plane_origin, add3(scale3(t1, u), scale3(t2, v))),
                        scale3(n_unit, ripple),
                    );
                    let pl = mat3_t_vec(&tf.r, sub3(pw, tf.t));
                    local_pts.push(pl);
                }
            }
            total_count += local_pts.len();
            clusters.push(make_cluster(k, &local_pts));
        }

        let voxel = PlanarVoxel {
            clusters,
            total_count: total_count as f64,
            is_ground: false,
            weight: 1.0,
        };

        let deriv = eval_voxel_derivatives(&voxel, &states).expect("voxel derivatives");
        let k_len = states.len();
        let dim = 6 * k_len;
        let eps = 1e-6_f64;

        // 1a. Verify exact analytical gradient of lambda_0 against central finite differences.
        let mut g_ana = vec![0.0_f64; dim];
        let mut g_fd = vec![0.0_f64; dim];
        for f in 0..k_len {
            for d in 0..6 {
                let idx = 6 * f + d;
                g_ana[idx] = deriv.grad[f][d];
                let mut xi_p = [0.0; 6];
                let mut xi_m = [0.0; 6];
                xi_p[d] = eps;
                xi_m[d] = -eps;
                let mut st_p = states.clone();
                let mut st_m = states.clone();
                st_p[f] = boxplus_state(states[f], xi_p);
                st_m[f] = boxplus_state(states[f], xi_m);
                let lp = eval_voxel_eigen(&voxel, &st_p).unwrap().lam0;
                let lm = eval_voxel_eigen(&voxel, &st_m).unwrap().lam0;
                g_fd[idx] = (lp - lm) / (2.0 * eps);
            }
        }
        let g_diff_norm = g_ana
            .iter()
            .zip(g_fd.iter())
            .map(|(a, b)| (a - b) * (a - b))
            .sum::<f64>()
            .sqrt();
        let g_fd_norm = g_fd.iter().map(|v| v * v).sum::<f64>().sqrt();
        assert!(g_fd_norm > 1e-4, "expected non-trivial voxel gradient");
        let grad_rel_err = g_diff_norm / g_fd_norm;
        assert!(
            grad_rel_err < 1e-6,
            "BALM2 gradient finite-diff rel_err={grad_rel_err:.3e} >= 1e-6"
        );

        // 1b. Verify exact second-order analytical Hessian of lambda_0 against FD of gradient.
        let mut h_ana = vec![vec![0.0_f64; dim]; dim];
        for a in 0..k_len {
            for b in a..k_len {
                for r in 0..6 {
                    for c in 0..6 {
                        let diag_val = if a == b { deriv.h_diag[a][r][c] } else { 0.0 };
                        let val = diag_val
                            - 2.0 * deriv.a_vec[a][r] * deriv.a_vec[b][c]
                            + deriv.c1 * deriv.b1_vec[a][r] * deriv.b1_vec[b][c]
                            + deriv.c2 * deriv.b2_vec[a][r] * deriv.b2_vec[b][c];
                        h_ana[6 * a + r][6 * b + c] = val;
                        h_ana[6 * b + c][6 * a + r] = val;
                    }
                }
            }
        }

        let mut h_fd = vec![vec![0.0_f64; dim]; dim];
        for col_f in 0..k_len {
            for col_d in 0..6 {
                let col = 6 * col_f + col_d;
                let mut xi_p = [0.0; 6];
                let mut xi_m = [0.0; 6];
                xi_p[col_d] = eps;
                xi_m[col_d] = -eps;
                let mut st_p = states.clone();
                let mut st_m = states.clone();
                st_p[col_f] = boxplus_state(states[col_f], xi_p);
                st_m[col_f] = boxplus_state(states[col_f], xi_m);
                let dp = eval_voxel_derivatives(&voxel, &st_p).unwrap();
                let dm = eval_voxel_derivatives(&voxel, &st_m).unwrap();
                for row_f in 0..k_len {
                    for row_d in 0..6 {
                        h_fd[6 * row_f + row_d][col] =
                            (dp.grad[row_f][row_d] - dm.grad[row_f][row_d]) / (2.0 * eps);
                    }
                }
            }
        }

        // Note: differentiating the right-trivialized body-frame gradient `g(R * Exp(eps))`
        // introduces a skew-symmetric Lie commutator `-0.5 * [g_rot]_x`; the symmetric part
        // `0.5 * (h_fd + h_fd^T)` is the exact Hessian `d^2(lambda_0) / dxi^2` at `xi = 0`.
        let mut h_diff_sq = 0.0_f64;
        let mut h_fd_sq = 0.0_f64;
        for r in 0..dim {
            for c in 0..dim {
                let h_fd_sym = 0.5 * (h_fd[r][c] + h_fd[c][r]);
                let d = h_ana[r][c] - h_fd_sym;
                h_diff_sq += d * d;
                h_fd_sq += h_fd_sym * h_fd_sym;
            }
        }
        let hess_rel_err = h_diff_sq.sqrt() / h_fd_sq.sqrt();
        assert!(
            hess_rel_err < 1e-5,
            "BALM2 Hessian finite-diff rel_err={hess_rel_err:.3e} >= 1e-5"
        );

        // 1c. Verify full assembled system (Cauchy voxel + odom + gravity + pose-0 anchor)
        // produces a strict descent step matching exact total-cost directional derivative.
        let mut cfg = LidarBaConfig::default();
        cfg.fix_first_pose = false;
        let odom_edges: Vec<OdomEdge> = (0..(k_len - 1))
            .map(|i| {
                let rel = between_poses(raw_poses[i], raw_poses[i + 1]);
                let tf = RigidTransform::from_pose(rel);
                OdomEdge {
                    from: i,
                    to: i + 1,
                    rel_r: tf.r,
                    rel_t: tf.t,
                }
            })
            .collect();
        let grav_refs: Vec<GravityRef> = true_states
            .iter()
            .enumerate()
            .map(|(i, (r, _))| GravityRef {
                frame: i,
                body_up: [r[2][0], r[2][1], r[2][2]],
            })
            .collect();
        let voxels = vec![voxel];
        let mut sys = BlockSparseSystem::<6>::new(k_len);
        assemble_normal_system(
            &mut sys,
            &voxels,
            &odom_edges,
            &grav_refs,
            &true_states[0],
            &states,
            &cfg,
        );
        // Solve with large damping so dx ~= -g / lambda and check directional derivative vs FD.
        let order: Vec<usize> = (0..k_len).collect();
        let big_lam = 1e10_f64;
        let dx = sys
            .solve_sparse_cholesky(big_lam, &order)
            .expect("damped solve");
        let mut g_sys = vec![0.0_f64; dim];
        let mut g_tot_fd = vec![0.0_f64; dim];
        for f in 0..k_len {
            for d in 0..6 {
                g_sys[6 * f + d] = -dx[f][d] * big_lam;
                let mut xi_p = [0.0; 6];
                let mut xi_m = [0.0; 6];
                xi_p[d] = eps;
                xi_m[d] = -eps;
                let mut st_p = states.clone();
                let mut st_m = states.clone();
                st_p[f] = boxplus_state(states[f], xi_p);
                st_m[f] = boxplus_state(states[f], xi_m);
                let cp =
                    eval_total_cost(&voxels, &odom_edges, &grav_refs, &true_states[0], &st_p, &cfg);
                let cm =
                    eval_total_cost(&voxels, &odom_edges, &grav_refs, &true_states[0], &st_m, &cfg);
                g_tot_fd[6 * f + d] = (cp - cm) / (2.0 * eps);
            }
        }
        let tot_diff = g_sys
            .iter()
            .zip(g_tot_fd.iter())
            .map(|(a, b)| (a - b) * (a - b))
            .sum::<f64>()
            .sqrt();
        let tot_norm = g_tot_fd.iter().map(|v| v * v).sum::<f64>().sqrt();
        let tot_rel_err = tot_diff / tot_norm;
        assert!(
            tot_rel_err < 1e-5,
            "full objective assembled gradient rel_err={tot_rel_err:.3e} >= 1e-5"
        );
    }

    fn sample_hall_cloud(
        pose: LtMapOptPose,
        frame_seed: usize,
        x_min: f64,
        x_max: f64,
        y_min: f64,
        y_max: f64,
        z_floor: f64,
        z_ceil: f64,
        baffles: &[f64],
    ) -> Vec<LtMapOptPoint> {
        let tf = RigidTransform::from_pose(pose);
        let mut pts = Vec::new();
        let max_range = 6.5_f64;

        let mut push_world = |wx: f64, wy: f64, wz: f64, tag: usize| {
            let dx = wx - tf.t[0];
            let dy = wy - tf.t[1];
            let dz = wz - tf.t[2];
            let r2 = dx * dx + dy * dy + dz * dz;
            if r2 < 0.25 || r2 > max_range * max_range {
                return;
            }
            let pl = mat3_t_vec(&tf.r, [dx, dy, dz]);
            let noise = 0.0012 * ((tag as f64) * 1.37 + (frame_seed as f64) * 0.71).sin();
            pts.push(LtMapOptPoint {
                x: (pl[0] + noise) as f32,
                y: (pl[1] - 0.8 * noise) as f32,
                z: (pl[2] + 0.6 * noise) as f32,
                intensity: 1.0,
            });
        };

        let step = 0.30_f64;
        let nx = ((x_max - x_min) / step).ceil() as usize;
        let ny = ((y_max - y_min) / step).ceil() as usize;
        let nz = ((z_ceil - z_floor) / step).ceil() as usize;
        let mut tag = 0usize;

        // Floor and ceiling.
        for ix in 0..=nx {
            let x = x_min + (ix as f64) * step;
            if (x - tf.t[0]).abs() > max_range {
                continue;
            }
            for iy in 0..=ny {
                let y = y_min + (iy as f64) * step;
                tag += 1;
                push_world(x, y, z_floor, tag);
                push_world(x, y, z_ceil, tag + 17);
            }
        }
        // Left and right side walls.
        for ix in 0..=nx {
            let x = x_min + (ix as f64) * step;
            if (x - tf.t[0]).abs() > max_range {
                continue;
            }
            for iz in 0..=nz {
                let z = z_floor + (iz as f64) * step;
                tag += 1;
                push_world(x, y_min, z, tag);
                push_world(x, y_max, z, tag + 31);
            }
        }
        // End walls and transverse wall baffles giving strong X-axis observability.
        let mut x_planes = vec![(x_min, y_min, y_max), (x_max, y_min, y_max)];
        for &bx in baffles {
            x_planes.push((bx, y_min, y_min + 2.0));
            x_planes.push((bx, y_max - 2.0, y_max));
        }
        for (px, ya, yb) in x_planes {
            if (px - tf.t[0]).abs() > max_range {
                continue;
            }
            let local_ny = ((yb - ya) / step).ceil() as usize;
            for iy in 0..=local_ny {
                let y = ya + (iy as f64) * step;
                for iz in 0..=nz {
                    let z = z_floor + (iz as f64) * step;
                    tag += 1;
                    push_world(px, y, z, tag);
                }
            }
        }
        pts
    }

    // Synthetic 3D corridor/hall with 15 cm Z-ramp and 8 cm XY drift (mimicking
    // ISPRS Construction Hall / Hilti exp04): BA must recover both drifts to < 5 mm
    // and cut mean plane RMSE by > 5x.
    #[test]
    fn corridor_recovers_z_ramp_and_xy_drift() {
        let x_min = -1.7;
        let x_max = 17.7;
        let y_min = -2.8;
        let y_max = 3.1;
        let z_floor = -0.35;
        let z_ceil = 2.85;
        let baffles = [4.3, 9.8, 14.2];

        // 24-keyframe out-and-back loop down the hall.
        let mut true_poses = Vec::with_capacity(24);
        for i in 0..12 {
            let x = (i as f64) * 1.4;
            true_poses.push(pose_with_rpy(
                LtMapOptPose {
                    x,
                    y: -0.75,
                    z: 0.45,
                    ..Default::default()
                },
                0.0,
                0.0,
                0.0,
            ));
        }
        for i in 0..12 {
            let x = ((11 - i) as f64) * 1.4;
            true_poses.push(pose_with_rpy(
                LtMapOptPose {
                    x,
                    y: 0.85,
                    z: 0.45,
                    ..Default::default()
                },
                0.0,
                0.0,
                std::f64::consts::PI,
            ));
        }

        let n = true_poses.len();
        let mut clouds_local = Vec::with_capacity(n);
        let mut drifted_kfs = Vec::with_capacity(n);

        for (i, &tp) in true_poses.iter().enumerate() {
            clouds_local.push(sample_hall_cloud(
                tp, i, x_min, x_max, y_min, y_max, z_floor, z_ceil, &baffles,
            ));
            let s = (i as f64) / ((n - 1) as f64);
            let dz = 0.15 * s;
            let dx = 0.06 * s;
            let dy = 0.053 * s; // hypot(0.06, 0.053) ~= 0.080 m (8 cm XY drift)
            let dpitch = 0.009 * s; // ~0.5 deg pitch ramp
            let dyaw = 0.012 * s;
            let r_true = rot_from_pose(tp);
            let r_err = so3_exp([0.0, dpitch, dyaw]);
            let r_drifted = mat3_mul(&r_err, &r_true);
            let drifted = pose_from_rt(&r_drifted, [tp.x + dx, tp.y + dy, tp.z + dz]);
            drifted_kfs.push(Keyframe {
                patch_name: format!("{i}.pcd"),
                pose: drifted,
            });
        }

        let cfg = LidarBaConfig::default();
        let (opt_kfs, report) = run_lidar_ba(&drifted_kfs, &clouds_local, &cfg).expect("run BA");

        assert!(report.converged, "expected BALM2 convergence");
        assert!(
            report.voxel_count >= 20,
            "expected >= 20 planar voxels, got {}",
            report.voxel_count
        );
        assert!(
            report.ground_voxel_count >= 5,
            "expected >= 5 ground voxels, got {}",
            report.ground_voxel_count
        );
        assert!(
            report.final_plane_cost < report.initial_plane_cost,
            "expected plane cost decrease: before={} after={}",
            report.initial_plane_cost,
            report.final_plane_cost
        );
        let rmse_ratio = report.mean_plane_rmse_before_m / report.mean_plane_rmse_after_m.max(1e-9);
        assert!(
            rmse_ratio > 5.0,
            "expected > 5x plane RMSE reduction, got {:.2}x (before={:.5} m, after={:.5} m)",
            rmse_ratio,
            report.mean_plane_rmse_before_m,
            report.mean_plane_rmse_after_m
        );

        let mut max_z_err = 0.0_f64;
        let mut max_xy_err = 0.0_f64;
        for (opt, truth) in opt_kfs.iter().zip(true_poses.iter()) {
            let ez = (opt.pose.z - truth.z).abs();
            let exy = (opt.pose.x - truth.x).hypot(opt.pose.y - truth.y);
            max_z_err = max_z_err.max(ez);
            max_xy_err = max_xy_err.max(exy);
        }
        assert!(
            max_z_err < 0.005,
            "expected Z drift recovery < 5 mm, got {:.2} mm",
            max_z_err * 1e3
        );
        assert!(
            max_xy_err < 0.008,
            "expected XY drift recovery < 8 mm (>10x reduction from 80 mm), got {:.2} mm",
            max_xy_err * 1e3
        );
    }

    // Dynamic moving clutter and a shifted outlier panel inside a static room must not
    // corrupt static geometry recovery.
    #[test]
    fn outlier_voxel_does_not_corrupt_static_room() {
        let x_min = -3.2;
        let x_max = 3.3;
        let y_min = -2.7;
        let y_max = 2.8;
        let z_floor = -0.35;
        let z_ceil = 2.65;

        let n = 10usize;
        let mut true_poses = Vec::with_capacity(n);
        let mut drifted_kfs = Vec::with_capacity(n);
        let mut clouds_local = Vec::with_capacity(n);

        for i in 0..n {
            let ang = (i as f64) * 0.45;
            let tp = pose_with_rpy(
                LtMapOptPose {
                    x: 0.7 * ang.cos(),
                    y: 0.7 * ang.sin(),
                    z: 0.45,
                    ..Default::default()
                },
                0.0,
                0.0,
                ang,
            );
            true_poses.push(tp);

            let mut cloud = sample_hall_cloud(
                tp, i, x_min, x_max, y_min, y_max, z_floor, z_ceil, &[],
            );

            // Inject two kinds of dynamic outliers in the middle of the room:
            // 1) A moving 3D pedestrian/cart cloud (rejected by multi-scale PCA).
            // 2) A moving flat panel whose position shifts by 0.14 m on frames 6..=7
            //    (downweighted by Cauchy loss on coarse round, then rejected on fine round).
            let tf_true = RigidTransform::from_pose(tp);
            let cart_x = -0.5 + 0.18 * (i as f64);
            for a in -2..=2 {
                for b in -2..=2 {
                    let wx = cart_x + 0.09 * (a as f64);
                    let wy = 0.12 * (b as f64);
                    let wz = 0.65 + 0.08 * ((a + b) as f64);
                    let pl = mat3_t_vec(&tf_true.r, sub3([wx, wy, wz], tf_true.t));
                    cloud.push(LtMapOptPoint {
                        x: pl[0] as f32,
                        y: pl[1] as f32,
                        z: pl[2] as f32,
                        intensity: 1.0,
                    });
                }
            }
            let panel_y = if (6..=7).contains(&i) { 1.44 } else { 1.30 };
            for a in -4..=4 {
                for b in -4..=4 {
                    let wx = 0.0 + 0.09 * (a as f64);
                    let wy = panel_y;
                    let wz = 0.96 + 0.09 * (b as f64);
                    let pl = mat3_t_vec(&tf_true.r, sub3([wx, wy, wz], tf_true.t));
                    cloud.push(LtMapOptPoint {
                        x: pl[0] as f32,
                        y: pl[1] as f32,
                        z: pl[2] as f32,
                        intensity: 1.0,
                    });
                }
            }
            clouds_local.push(cloud);

            let s = (i as f64) / ((n - 1) as f64);
            let drifted = pose_with_rpy(
                LtMapOptPose {
                    x: tp.x + 0.03 * s,
                    y: tp.y - 0.03 * s,
                    z: tp.z + 0.04 * s,
                    ..Default::default()
                },
                0.005 * s,
                -0.005 * s,
                ang + 0.008 * s,
            );
            drifted_kfs.push(Keyframe {
                patch_name: format!("{i}.pcd"),
                pose: drifted,
            });
        }

        let cfg = LidarBaConfig::default();
        let (opt_kfs, report) = run_lidar_ba(&drifted_kfs, &clouds_local, &cfg).expect("run BA");
        assert!(report.converged, "expected convergence with dynamic outliers");
        assert!(report.voxel_count >= 10);

        let mut max_pos_err = 0.0_f64;
        for (opt, truth) in opt_kfs.iter().zip(true_poses.iter()) {
            let err = norm3([
                opt.pose.x - truth.x,
                opt.pose.y - truth.y,
                opt.pose.z - truth.z,
            ]);
            max_pos_err = max_pos_err.max(err);
        }
        assert!(
            max_pos_err < 0.004,
            "dynamic outlier corrupted static room geometry: max_pos_err={:.2} mm",
            max_pos_err * 1e3
        );
    }
}
