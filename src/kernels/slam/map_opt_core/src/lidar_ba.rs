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

use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use crate::cloud_io::Keyframe;
use crate::loop_icp::voxel_downsample;
use crate::pgo::{evaluate_gravity_prior, LtMapOptEdge};
use crate::se3::{
    add3, between_poses, compose_pose, cross3, dot3, fast_map_with_capacity, inverse_pose,
    is_valid_pose, mat3_mul, mat3_t_vec, mat3_transpose, mat3_vec, normalize_pose, pose_from_rt,
    scale3, se3_between_residual_and_jacobians, se3_exp, se3_log, skew3, so3_exp, so3_log,
    so3_right_jacobian_inv, sub3, sym_eigen, FastHashMap, LtMapOptPoint, Mat3, Mat6,
    RigidTransform,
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
    /// Weak sequential odometry translation sigma in meters (`<= 0` disables; default `0.05`).
    pub odom_trans_sigma_m: f64,
    /// Weak sequential odometry rotation sigma in radians (`<= 0` disables; default `0.015`).
    pub odom_rot_sigma_rad: f64,
    /// Optional soft gravity prior sigma in radians (`<= 0` disables; default `0.025`).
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
    /// Optional wall-clock budget in seconds (`<= 0` disables; default `30.0`).
    pub max_wall_time_s: f64,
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
            max_wall_time_s: 30.0,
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

/// Reusable per-thread scratch workspace eliminating heap allocations inside the LM inner loop.
struct VoxelScratch {
    centroids: Vec<[f64; 3]>,
    offsets: Vec<[f64; 3]>,
    grad: Vec<[f64; 6]>,
    h_diag: Vec<Mat6>,
    a_vec: Vec<[f64; 6]>,
    b1_vec: Vec<[f64; 6]>,
    b2_vec: Vec<[f64; 6]>,
}

impl VoxelScratch {
    fn new(cap: usize) -> Self {
        Self {
            centroids: Vec::with_capacity(cap),
            offsets: Vec::with_capacity(cap),
            grad: Vec::with_capacity(cap),
            h_diag: Vec::with_capacity(cap),
            a_vec: Vec::with_capacity(cap),
            b1_vec: Vec::with_capacity(cap),
            b2_vec: Vec::with_capacity(cap),
        }
    }
}

struct VoxelEigenMeta {
    lam0: f64,
    lam1: f64,
    lam2: f64,
    u0: [f64; 3],
    u1: [f64; 3],
    u2: [f64; 3],
}

struct VoxelDerivMeta {
    lam0: f64,
    c1: f64,
    c2: f64,
}

fn ba_worker_threads(work_items: usize, parallel: bool) -> usize {
    if !parallel || work_items < 512 {
        return 1;
    }
    let cap = crate::map_opt_worker_threads(8, 8);
    cap.min((work_items / 128).max(1))
}

fn validate_keyframes_and_config(
    keyframes: &[Keyframe],
    cfg: &LidarBaConfig,
) -> Result<(), String> {
    if keyframes.is_empty() {
        return Err("lidar_ba requires at least one keyframe".to_string());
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

fn validate_inputs(
    keyframes: &[Keyframe],
    clouds_local: &[Vec<LtMapOptPoint>],
    cfg: &LidarBaConfig,
) -> Result<(), String> {
    validate_keyframes_and_config(keyframes, cfg)?;
    if keyframes.len() != clouds_local.len() {
        return Err(format!(
            "keyframe count ({}) does not match cloud count ({})",
            keyframes.len(),
            clouds_local.len()
        ));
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
/// parallel-axis centered cluster statistics without heap allocations.
fn eval_voxel_eigen_into(
    voxel: &PlanarVoxel,
    states: &[(Mat3, [f64; 3])],
    scratch: &mut VoxelScratch,
) -> Option<VoxelEigenMeta> {
    let k_len = voxel.clusters.len();
    if k_len < 2 || voxel.total_count <= 0.0 {
        return None;
    }

    scratch.centroids.clear();
    let mut mean_w = [0.0_f64; 3];
    for cl in &voxel.clusters {
        let (ref r_k, t_k) = states[cl.frame];
        let c_k = add3(mat3_vec(r_k, cl.mean_local), t_k);
        let nk = cl.count as f64;
        mean_w[0] += nk * c_k[0];
        mean_w[1] += nk * c_k[1];
        mean_w[2] += nk * c_k[2];
        scratch.centroids.push(c_k);
    }
    let inv_n = 1.0 / voxel.total_count;
    mean_w = scale3(mean_w, inv_n);

    scratch.offsets.clear();
    let mut cov = [[0.0_f64; 3]; 3];
    for (cl, &c_k) in voxel.clusters.iter().zip(scratch.centroids.iter()) {
        let (ref r_k, _) = states[cl.frame];
        let d_k = sub3(c_k, mean_w);
        scratch.offsets.push(d_k);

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
    Some(VoxelEigenMeta {
        lam0: evals[0].max(0.0),
        lam1: evals[1].max(0.0),
        lam2: evals[2].max(0.0),
        u0: [evecs[0][0], evecs[1][0], evecs[2][0]],
        u1: [evecs[0][1], evecs[1][1], evecs[2][1]],
        u2: [evecs[0][2], evecs[1][2], evecs[2][2]],
    })
}

/// Computes exact BALM2 analytical gradient and second-order Hessian factors of
/// `lambda_0` w.r.t. `[dtheta_k; dt_k]` into `scratch` with zero heap allocations.
fn eval_voxel_deriv_into(
    voxel: &PlanarVoxel,
    states: &[(Mat3, [f64; 3])],
    scratch: &mut VoxelScratch,
) -> Option<VoxelDerivMeta> {
    let eig = eval_voxel_eigen_into(voxel, states, scratch)?;
    let inv_n = 1.0 / voxel.total_count;

    let gap_tol = 1e-5 * eig.lam2.max(1e-4);
    let gap1 = eig.lam1 - eig.lam0;
    let gap2 = eig.lam2 - eig.lam0;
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

    scratch.grad.clear();
    scratch.h_diag.clear();
    scratch.a_vec.clear();
    scratch.b1_vec.clear();
    scratch.b2_vec.clear();

    for (cl, &d_k) in voxel.clusters.iter().zip(scratch.offsets.iter()) {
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
        scratch
            .grad
            .push([g_rot[0], g_rot[1], g_rot[2], g_tr[0], g_tr[1], g_tr[2]]);

        let mu_x_u0 = cross3(mu, u0_k);
        scratch.a_vec.push([
            frac * mu_x_u0[0],
            frac * mu_x_u0[1],
            frac * mu_x_u0[2],
            frac * eig.u0[0],
            frac * eig.u0[1],
            frac * eig.u0[2],
        ]);

        let b1_rot = scale3(add3(cross3(w0, u1_k), cross3(w1, u0_k)), inv_n);
        let b1_tr = scale3(add3(scale3(eig.u1, eta0), scale3(eig.u0, eta1)), frac);
        scratch.b1_vec.push([
            b1_rot[0], b1_rot[1], b1_rot[2], b1_tr[0], b1_tr[1], b1_tr[2],
        ]);

        let b2_rot = scale3(add3(cross3(w0, u2_k), cross3(w2, u0_k)), inv_n);
        let b2_tr = scale3(add3(scale3(eig.u2, eta0), scale3(eig.u0, eta2)), frac);
        scratch.b2_vec.push([
            b2_rot[0], b2_rot[1], b2_rot[2], b2_tr[0], b2_tr[1], b2_tr[2],
        ]);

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
        scratch.h_diag.push(hd);
    }

    Some(VoxelDerivMeta {
        lam0: eig.lam0,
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
    parallel: bool,
) -> Vec<PlanarVoxel> {
    let root_size = cfg.root_voxel_size_m;
    let inv_root = 1.0 / root_size;
    let min_r2 = cfg.min_range_m * cfg.min_range_m;
    let max_r2 = cfg.max_range_m * cfg.max_range_m;
    let n_frames = clouds_local.len();
    let total_pts: usize = clouds_local.iter().map(Vec::len).sum();
    let threads = ba_worker_threads(total_pts / 256, parallel);

    if threads <= 1 {
        let mut grid: FastHashMap<(i32, i32, i32), Vec<IndexedPoint>> =
            fast_map_with_capacity((total_pts / 32).clamp(256, 8192));
        for (frame_idx, (cloud, &(ref r_i, t_i))) in clouds_local.iter().zip(states.iter()).enumerate()
        {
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
        let mut entries: Vec<((i32, i32, i32), Vec<IndexedPoint>)> = grid.drain().collect();
        entries.sort_unstable_by_key(|&(k, _)| k);
        let mut voxels = Vec::with_capacity(entries.len());
        for (key, pts) in entries {
            let origin = [
                (key.0 as f64 - 0.5) * root_size,
                (key.1 as f64 - 0.5) * root_size,
                (key.2 as f64 - 0.5) * root_size,
            ];
            subdivide_voxel(pts, origin, root_size, 0, cfg, root_ratio_thresh, &mut voxels);
        }
        return voxels;
    }

    // Zero-serial-merge 2-phase bucketed parallel voxelizer:
    // Phase 1: T workers project contiguous frame slices into T disjoint spatial buckets.
    // Phase 2: T workers independently hash, sort, and octree-subdivide their own bucket
    // in frame-increasing thread order (100% deterministic, zero serial HashMap merge).
    let n_buckets = threads;
    let chunk = (n_frames + threads - 1) / threads;
    let scattered: Vec<Vec<Vec<((i32, i32, i32), IndexedPoint)>>> = std::thread::scope(|s| {
        let mut handles = Vec::with_capacity(threads);
        for t in 0..threads {
            let lo = t * chunk;
            let hi = (lo + chunk).min(n_frames);
            if lo >= hi {
                break;
            }
            handles.push(s.spawn(move || {
                let mut buckets: Vec<Vec<((i32, i32, i32), IndexedPoint)>> = (0..n_buckets)
                    .map(|_| Vec::with_capacity((total_pts / (threads * n_buckets)).max(256)))
                    .collect();
                for frame_idx in lo..hi {
                    let (ref r_i, t_i) = states[frame_idx];
                    let frame = frame_idx as u32;
                    for &p in &clouds_local[frame_idx] {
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
                        let ix = ((pw[0] + 0.5 * root_size) * inv_root).floor() as i32;
                        let iy = ((pw[1] + 0.5 * root_size) * inv_root).floor() as i32;
                        let iz = ((pw[2] + 0.5 * root_size) * inv_root).floor() as i32;
                        let b = ((ix.wrapping_mul(73856093)
                            ^ iy.wrapping_mul(19349663)
                            ^ iz.wrapping_mul(83492791)) as u32 as usize)
                            % n_buckets;
                        buckets[b].push((
                            (ix, iy, iz),
                            IndexedPoint {
                                frame,
                                local: [p.x, p.y, p.z],
                                world: [pw[0] as f32, pw[1] as f32, pw[2] as f32],
                            },
                        ));
                    }
                }
                buckets
            }));
        }
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });

    // Transpose `scattered[worker][bucket]` into `by_bucket[bucket][worker]` in O(T^2) moves.
    let mut by_bucket: Vec<Vec<Vec<((i32, i32, i32), IndexedPoint)>>> =
        (0..n_buckets).map(|_| Vec::with_capacity(scattered.len())).collect();
    for mut worker_buckets in scattered {
        for (b, vec_pts) in worker_buckets.drain(..).enumerate() {
            by_bucket[b].push(vec_pts);
        }
    }

    let voxel_parts: Vec<Vec<PlanarVoxel>> = std::thread::scope(|s| {
        let handles: Vec<_> = by_bucket
            .into_iter()
            .map(|worker_slices| {
                s.spawn(move || {
                    let mut grid: FastHashMap<(i32, i32, i32), Vec<IndexedPoint>> =
                        fast_map_with_capacity(1024);
                    // Appending in worker order preserves strictly non-decreasing `frame` indices.
                    for slice in worker_slices {
                        for (k, pt) in slice {
                            grid.entry(k).or_default().push(pt);
                        }
                    }
                    let mut entries: Vec<((i32, i32, i32), Vec<IndexedPoint>)> =
                        grid.drain().collect();
                    entries.sort_unstable_by_key(|&(k, _)| k);
                    let mut out = Vec::with_capacity(entries.len());
                    for (key, pts) in entries {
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
                            &mut out,
                        );
                    }
                    out
                })
            })
            .collect();
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });
    let total_v: usize = voxel_parts.iter().map(Vec::len).sum();
    let mut voxels = Vec::with_capacity(total_v);
    for mut part in voxel_parts {
        voxels.append(&mut part);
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
    parallel: bool,
) -> (f64, f64) {
    if voxels.is_empty() {
        return (0.0, 0.0);
    }
    let threads = ba_worker_threads(voxels.len(), parallel);
    let (cost_sum, rmse_sum, valid) = if threads <= 1 {
        let mut scratch = VoxelScratch::new(32);
        let (mut c, mut r, mut v) = (0.0, 0.0, 0usize);
        for voxel in voxels {
            if let Some(eig) = eval_voxel_eigen_into(voxel, states, &mut scratch) {
                let (rho, _) = cauchy_cost_and_weight(eig.lam0, cauchy_delta_sq);
                c += voxel.weight * rho;
                r += eig.lam0.sqrt();
                v += 1;
            }
        }
        (c, r, v)
    } else {
        let chunk = (voxels.len() + threads - 1) / threads;
        let parts: Vec<(f64, f64, usize)> = std::thread::scope(|s| {
            let handles: Vec<_> = voxels
                .chunks(chunk)
                .map(|slice| {
                    s.spawn(move || {
                        let mut scratch = VoxelScratch::new(32);
                        let (mut c, mut r, mut v) = (0.0, 0.0, 0usize);
                        for voxel in slice {
                            if let Some(eig) = eval_voxel_eigen_into(voxel, states, &mut scratch) {
                                let (rho, _) = cauchy_cost_and_weight(eig.lam0, cauchy_delta_sq);
                                c += voxel.weight * rho;
                                r += eig.lam0.sqrt();
                                v += 1;
                            }
                        }
                        (c, r, v)
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });
        parts
            .into_iter()
            .fold((0.0, 0.0, 0usize), |a, b| (a.0 + b.0, a.1 + b.1, a.2 + b.2))
    };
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
    parallel: bool,
) -> f64 {
    let delta_sq = if cfg.cauchy_delta_m > 0.0 {
        cfg.cauchy_delta_m * cfg.cauchy_delta_m
    } else {
        0.0
    };
    let threads = ba_worker_threads(voxels.len(), parallel);
    let mut total = if threads <= 1 {
        let mut scratch = VoxelScratch::new(32);
        let mut sum = 0.0;
        for voxel in voxels {
            if let Some(eig) = eval_voxel_eigen_into(voxel, states, &mut scratch) {
                let (rho, _) = cauchy_cost_and_weight(eig.lam0, delta_sq);
                sum += voxel.weight * rho;
            }
        }
        sum
    } else {
        let chunk = (voxels.len() + threads - 1) / threads;
        let parts: Vec<f64> = std::thread::scope(|s| {
            let handles: Vec<_> = voxels
                .chunks(chunk)
                .map(|slice| {
                    s.spawn(move || {
                        let mut scratch = VoxelScratch::new(32);
                        let mut sum = 0.0;
                        for voxel in slice {
                            if let Some(eig) = eval_voxel_eigen_into(voxel, states, &mut scratch) {
                                let (rho, _) = cauchy_cost_and_weight(eig.lam0, delta_sq);
                                sum += voxel.weight * rho;
                            }
                        }
                        sum
                    })
                })
                .collect();
            handles.into_iter().map(|h| h.join().unwrap()).collect()
        });
        parts.into_iter().sum()
    };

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

// ============================================================================
// Static-Sparsity Symmetric 6x6 Block CSR & Hardware-Limit Solvers
// ============================================================================

#[inline]
fn mat6_chol(a: &Mat6) -> Option<Mat6> {
    let mut l = [[0.0_f64; 6]; 6];
    for i in 0..6 {
        for j in 0..=i {
            let mut sum = a[i][j];
            for k in 0..j {
                sum -= l[i][k] * l[j][k];
            }
            if i == j {
                if !(sum > 0.0) || !sum.is_finite() {
                    return None;
                }
                l[i][j] = sum.sqrt();
            } else {
                l[i][j] = sum / l[j][j];
            }
        }
    }
    Some(l)
}

#[inline]
fn mat6_solve_lower(l: &Mat6, m: &Mat6) -> Mat6 {
    let mut x = [[0.0_f64; 6]; 6];
    for c in 0..6 {
        for r in 0..6 {
            let mut sum = m[r][c];
            for k in 0..r {
                sum -= l[r][k] * x[k][c];
            }
            x[r][c] = sum / l[r][r];
        }
    }
    x
}

#[inline]
fn mat6_solve_lower_vec(l: &Mat6, b: &[f64; 6]) -> [f64; 6] {
    let mut x = [0.0_f64; 6];
    for r in 0..6 {
        let mut sum = b[r];
        for k in 0..r {
            sum -= l[r][k] * x[k];
        }
        x[r] = sum / l[r][r];
    }
    x
}

#[inline]
fn mat6_solve_upper_t_vec(l: &Mat6, b: &[f64; 6]) -> [f64; 6] {
    let mut x = [0.0_f64; 6];
    for r in (0..6).rev() {
        let mut sum = b[r];
        for k in (r + 1)..6 {
            sum -= l[k][r] * x[k];
        }
        x[r] = sum / l[r][r];
    }
    x
}

#[inline]
fn mat6_add_assign(dst: &mut Mat6, src: &Mat6) {
    for r in 0..6 {
        for c in 0..6 {
            dst[r][c] += src[r][c];
        }
    }
}

#[inline]
fn mat6_sub_at_b(dst: &mut Mat6, a: &Mat6, b: &Mat6) {
    for r in 0..6 {
        for c in 0..6 {
            let mut sum = 0.0;
            for k in 0..6 {
                sum += a[k][r] * b[k][c];
            }
            dst[r][c] -= sum;
        }
    }
}

#[inline]
fn mat6_mul_vec_add(m: &Mat6, v: &[f64; 6], dst: &mut [f64; 6]) {
    for r in 0..6 {
        dst[r] += m[r][0] * v[0]
            + m[r][1] * v[1]
            + m[r][2] * v[2]
            + m[r][3] * v[3]
            + m[r][4] * v[4]
            + m[r][5] * v[5];
    }
}

#[inline]
fn mat6_t_mul_vec_add(m: &Mat6, v: &[f64; 6], dst: &mut [f64; 6]) {
    for r in 0..6 {
        dst[r] += m[0][r] * v[0]
            + m[1][r] * v[1]
            + m[2][r] * v[2]
            + m[3][r] * v[3]
            + m[4][r] * v[4]
            + m[5][r] * v[5];
    }
}

#[inline]
fn vec6_dot(a: &[[f64; 6]], b: &[[f64; 6]]) -> f64 {
    let mut sum = 0.0;
    for (u, v) in a.iter().zip(b.iter()) {
        sum += u[0] * v[0]
            + u[1] * v[1]
            + u[2] * v[2]
            + u[3] * v[3]
            + u[4] * v[4]
            + u[5] * v[5];
    }
    sum
}

/// Static symmetric 6x6 block CSR matrix with pre-indexed lower & upper sweeps for
/// zero-allocation parallel assembly and Eisenstat Block-SSOR Preconditioned CG.
struct BlockCsr6 {
    n: usize,
    row_ptr: Vec<usize>,
    col_idx: Vec<usize>,
    vals: Vec<Mat6>,
    grad: Vec<[f64; 6]>,
    /// Contiguous strict-lower CSR (`col < row`) storing `H_{row, col} = H_{col, row}^T`
    /// directly in row-major streaming order for cache-optimal forward SSOR sweeps.
    l_row_ptr: Vec<usize>,
    l_col_idx: Vec<usize>,
    l_upper_slot: Vec<usize>,
    l_vals: Vec<Mat6>,
}

struct ChunkAssemblyPlan {
    voxel_lo: usize,
    voxel_hi: usize,
    local_to_global: Vec<u32>,
    pair_local_slots: Vec<u32>,
    local_vals: Vec<Mat6>,
    local_grad: Vec<[f64; 6]>,
    scratch: VoxelScratch,
}

struct PcgScratch {
    x: Vec<[f64; 6]>,
    r: Vec<[f64; 6]>,
    p: Vec<[f64; 6]>,
    q: Vec<[f64; 6]>,
    t: Vec<[f64; 6]>,
    w: Vec<[f64; 6]>,
    rhs_d: Vec<[f64; 6]>,
    diag_l: Vec<Mat6>,
}

impl PcgScratch {
    fn new(n: usize) -> Self {
        Self {
            x: vec![[0.0; 6]; n],
            r: vec![[0.0; 6]; n],
            p: vec![[0.0; 6]; n],
            q: vec![[0.0; 6]; n],
            t: vec![[0.0; 6]; n],
            w: vec![[0.0; 6]; n],
            rhs_d: vec![[0.0; 6]; n],
            diag_l: vec![[[0.0; 6]; 6]; n],
        }
    }
}

impl BlockCsr6 {
    fn build(
        n: usize,
        odom_edges: &[OdomEdge],
        voxels: &[PlanarVoxel],
        free_offset: usize,
        parallel: bool,
    ) -> (Self, Vec<ChunkAssemblyPlan>) {
        let mut adj: Vec<Vec<usize>> = (0..n).map(|i| vec![i]).collect();
        for edge in odom_edges {
            if edge.from >= free_offset && edge.to >= free_offset {
                let a = edge.from - free_offset;
                let b = edge.to - free_offset;
                if a <= b {
                    adj[a].push(b);
                } else {
                    adj[b].push(a);
                }
            }
        }
        for voxel in voxels {
            let k_len = voxel.clusters.len();
            for a in 0..k_len {
                let fa_raw = voxel.clusters[a].frame;
                if fa_raw < free_offset {
                    continue;
                }
                let fa = fa_raw - free_offset;
                for b in (a + 1)..k_len {
                    let fb_raw = voxel.clusters[b].frame;
                    if fb_raw < free_offset {
                        continue;
                    }
                    let fb = fb_raw - free_offset;
                    if fa <= fb {
                        adj[fa].push(fb);
                    } else {
                        adj[fb].push(fa);
                    }
                }
            }
        }

        let mut row_ptr = Vec::with_capacity(n + 1);
        row_ptr.push(0);
        let mut col_idx = Vec::new();
        for cols in &mut adj {
            cols.sort_unstable();
            cols.dedup();
            col_idx.extend_from_slice(cols);
            row_ptr.push(col_idx.len());
        }
        let nnz = col_idx.len();

        let mut lower_counts = vec![0usize; n];
        for i in 0..n {
            let start = row_ptr[i];
            let end = row_ptr[i + 1];
            for &j in &col_idx[(start + 1)..end] {
                lower_counts[j] += 1;
            }
        }
        let mut l_row_ptr = Vec::with_capacity(n + 1);
        l_row_ptr.push(0);
        for &c in &lower_counts {
            l_row_ptr.push(l_row_ptr.last().unwrap() + c);
        }
        let l_nnz = *l_row_ptr.last().unwrap();
        let mut l_col_idx = vec![0usize; l_nnz];
        let mut l_upper_slot = vec![0usize; l_nnz];
        let mut cursor = l_row_ptr[..n].to_vec();
        for i in 0..n {
            let start = row_ptr[i];
            let end = row_ptr[i + 1];
            for s in (start + 1)..end {
                let j = col_idx[s];
                let pos = cursor[j];
                l_col_idx[pos] = i;
                l_upper_slot[pos] = s;
                cursor[j] += 1;
            }
        }

        let csr = Self {
            n,
            row_ptr,
            col_idx,
            vals: vec![[[0.0; 6]; 6]; nnz],
            grad: vec![[0.0; 6]; n],
            l_row_ptr,
            l_col_idx,
            l_upper_slot,
            l_vals: vec![[[0.0; 6]; 6]; l_nnz],
        };

        // Pre-resolve CSR slot indices in parallel per thread chunk.
        let threads = ba_worker_threads(voxels.len(), parallel);
        let chunk_sz = (voxels.len() + threads - 1).max(1) / threads.max(1);
        let mut ranges = Vec::with_capacity(threads);
        let mut lo = 0usize;
        while lo < voxels.len() {
            let hi = (lo + chunk_sz).min(voxels.len());
            ranges.push((lo, hi));
            lo = hi;
        }
        let build_plan = |lo: usize, hi: usize| -> ChunkAssemblyPlan {
            let mut global_to_local: FastHashMap<u32, u32> = fast_map_with_capacity(1024);
            let mut local_to_global: Vec<u32> = Vec::with_capacity(1024);
            let mut pair_local_slots: Vec<u32> = Vec::new();
            for voxel in &voxels[lo..hi] {
                let k_len = voxel.clusters.len();
                for a in 0..k_len {
                    let fa_raw = voxel.clusters[a].frame;
                    if fa_raw < free_offset {
                        continue;
                    }
                    let fa = fa_raw - free_offset;
                    for b in a..k_len {
                        let fb_raw = voxel.clusters[b].frame;
                        if fb_raw < free_offset {
                            continue;
                        }
                        let fb = fb_raw - free_offset;
                        let gslot = csr.slot(fa, fb) as u32;
                        let lslot = match global_to_local.entry(gslot) {
                            std::collections::hash_map::Entry::Occupied(e) => *e.get(),
                            std::collections::hash_map::Entry::Vacant(e) => {
                                let id = local_to_global.len() as u32;
                                e.insert(id);
                                local_to_global.push(gslot);
                                id
                            }
                        };
                        pair_local_slots.push(lslot);
                    }
                }
            }
            let local_nnz = local_to_global.len();
            ChunkAssemblyPlan {
                voxel_lo: lo,
                voxel_hi: hi,
                local_to_global,
                pair_local_slots,
                local_vals: vec![[[0.0; 6]; 6]; local_nnz],
                local_grad: vec![[0.0; 6]; n],
                scratch: VoxelScratch::new(32),
            }
        };
        let plans = if ranges.len() <= 1 {
            ranges.into_iter().map(|(lo, hi)| build_plan(lo, hi)).collect()
        } else {
            let csr_ref = &csr;
            let _ = csr_ref;
            std::thread::scope(|s| {
                let handles: Vec<_> = ranges
                    .into_iter()
                    .map(|(lo, hi)| s.spawn(move || build_plan(lo, hi)))
                    .collect();
                handles.into_iter().map(|h| h.join().unwrap()).collect()
            })
        };
        (csr, plans)
    }

    /// Materialize transposed lower-triangle blocks contiguously once per LM assembly so
    /// forward SSOR sweeps stream sequentially with zero scattered gathers.
    fn sync_lower_vals(&mut self) {
        let vals = &self.vals;
        let upper_slots = &self.l_upper_slot;
        let threads = ba_worker_threads(upper_slots.len() / 8, true);
        if threads <= 1 {
            for (dst, &s) in self.l_vals.iter_mut().zip(upper_slots.iter()) {
                let src = &vals[s];
                for r in 0..6 {
                    for c in 0..6 {
                        dst[r][c] = src[c][r];
                    }
                }
            }
        } else {
            let chunk = (upper_slots.len() + threads - 1) / threads;
            std::thread::scope(|sc| {
                for (dst_chunk, slot_chunk) in
                    self.l_vals.chunks_mut(chunk).zip(upper_slots.chunks(chunk))
                {
                    sc.spawn(move || {
                        for (dst, &s) in dst_chunk.iter_mut().zip(slot_chunk.iter()) {
                            let src = &vals[s];
                            for r in 0..6 {
                                for c in 0..6 {
                                    dst[r][c] = src[c][r];
                                }
                            }
                        }
                    });
                }
            });
        }
    }

    #[inline]
    fn slot(&self, i: usize, j: usize) -> usize {
        debug_assert!(i <= j);
        let start = self.row_ptr[i];
        if i == j {
            return start;
        }
        let end = self.row_ptr[i + 1];
        start + self.col_idx[start..end].binary_search(&j).unwrap()
    }

    #[inline]
    fn add_upper(&mut self, i: usize, j: usize, blk: &Mat6) {
        let s = self.slot(i, j);
        mat6_add_assign(&mut self.vals[s], blk);
    }

    #[inline]
    fn add_block(&mut self, i: usize, j: usize, blk: &Mat6) {
        if i <= j {
            self.add_upper(i, j, blk);
        } else {
            let mut bt = [[0.0; 6]; 6];
            for r in 0..6 {
                for c in 0..6 {
                    bt[r][c] = blk[c][r];
                }
            }
            self.add_upper(j, i, &bt);
        }
    }

    #[inline]
    fn add_grad(&mut self, i: usize, g: &[f64; 6]) {
        for k in 0..6 {
            self.grad[i][k] += g[k];
        }
    }

    fn zero_values(&mut self) {
        for blk in &mut self.vals {
            *blk = [[0.0; 6]; 6];
        }
        for g in &mut self.grad {
            *g = [0.0; 6];
        }
    }

    fn grad_inf_norm(&self) -> f64 {
        let mut max_g = 0.0_f64;
        for g in &self.grad {
            for &v in g {
                let a = v.abs();
                if a > max_g {
                    max_g = a;
                }
            }
        }
        max_g
    }

    /// Flat contiguous dense-triangle block Cholesky for small systems (`n <= 96`),
    /// eliminating all `binary_search` and `Vec::insert` overhead.
    fn solve_dense_chol(&self, lambda: f64) -> Option<Vec<[f64; 6]>> {
        let n = self.n;
        if n == 0 {
            return Some(Vec::new());
        }
        #[inline]
        fn tri_idx(n: usize, r: usize, c: usize) -> usize {
            r * n - (r * (r.wrapping_sub(1))) / 2 + (c - r)
        }
        let mut tri = vec![[[0.0_f64; 6]; 6]; n * (n + 1) / 2];
        for i in 0..n {
            let start = self.row_ptr[i];
            let end = self.row_ptr[i + 1];
            let mut d = self.vals[start];
            for k in 0..6 {
                d[k][k] += lambda;
            }
            tri[tri_idx(n, i, i)] = d;
            for s in (start + 1)..end {
                tri[tri_idx(n, i, self.col_idx[s])] = self.vals[s];
            }
        }

        let mut diag_l = Vec::with_capacity(n);
        let mut nz_cols: Vec<usize> = Vec::with_capacity(n);
        let mut u_blocks: Vec<Mat6> = Vec::with_capacity(n);
        for i in 0..n {
            let l_ii = mat6_chol(&tri[tri_idx(n, i, i)])?;
            nz_cols.clear();
            u_blocks.clear();
            let row_base = tri_idx(n, i, i);
            for j in (i + 1)..n {
                let blk = &tri[row_base + (j - i)];
                let nonzero = blk.iter().any(|row| row.iter().any(|&v| v != 0.0));
                if nonzero {
                    let u_ij = mat6_solve_lower(&l_ii, blk);
                    tri[row_base + (j - i)] = u_ij;
                    nz_cols.push(j);
                    u_blocks.push(u_ij);
                }
            }
            for a in 0..nz_cols.len() {
                let ja = nz_cols[a];
                let u_ia = &u_blocks[a];
                let ja_base = tri_idx(n, ja, ja);
                for b in a..nz_cols.len() {
                    let jb = nz_cols[b];
                    mat6_sub_at_b(&mut tri[ja_base + (jb - ja)], u_ia, &u_blocks[b]);
                }
            }
            diag_l.push(l_ii);
        }

        let mut y = vec![[0.0_f64; 6]; n];
        for i in 0..n {
            for k in 0..6 {
                y[i][k] -= self.grad[i][k];
            }
            let yi = mat6_solve_lower_vec(&diag_l[i], &y[i]);
            y[i] = yi;
            let row_base = tri_idx(n, i, i);
            for j in (i + 1)..n {
                let u_ij = &tri[row_base + (j - i)];
                let mut contrib = [0.0; 6];
                mat6_t_mul_vec_add(u_ij, &yi, &mut contrib);
                for k in 0..6 {
                    y[j][k] -= contrib[k];
                }
            }
        }

        let mut dx = vec![[0.0_f64; 6]; n];
        for i in (0..n).rev() {
            let mut rhs = y[i];
            let row_base = tri_idx(n, i, i);
            for j in (i + 1)..n {
                let u_ij = &tri[row_base + (j - i)];
                let mut contrib = [0.0; 6];
                mat6_mul_vec_add(u_ij, &dx[j], &mut contrib);
                for k in 0..6 {
                    rhs[k] -= contrib[k];
                }
            }
            let xi = mat6_solve_upper_t_vec(&diag_l[i], &rhs);
            if !xi.iter().all(|v| v.is_finite()) {
                return None;
            }
            dx[i] = xi;
        }
        Some(dx)
    }

    /// Eisenstat-trick Block-SSOR Preconditioned Conjugate Gradient (`M = (D+L) D^-1 (D+U)`).
    ///
    /// Preconditions ALL sequential neighbors and cross-corridor loop couplings in `H` while
    /// performing only ONE contiguous forward + backward triangular sweep per CG iteration
    /// (zero separate SpMV, zero OS thread spawns, Steihaug-Toint negative-curvature guard).
    fn solve_pcg_ssor(
        &self,
        lambda: f64,
        rel_tol: f64,
        scratch: &mut PcgScratch,
    ) -> Option<(Vec<[f64; 6]>, usize)> {
        let n = self.n;
        if n == 0 {
            return Some((Vec::new(), 0));
        }

        // Factorize each 6x6 damped diagonal block D_i = L_i L_i^T (~0.05 ms total).
        for i in 0..n {
            let mut di = self.vals[self.row_ptr[i]];
            for k in 0..6 {
                di[k][k] += lambda;
            }
            scratch.diag_l[i] = mat6_chol(&di)?;
        }

        // Helper: apply D_i * v_i = (H_ii + lambda I) v_i.
        let apply_d = |i: usize, v: &[f64; 6]| -> [f64; 6] {
            let mut out = [0.0; 6];
            mat6_mul_vec_add(&self.vals[self.row_ptr[i]], v, &mut out);
            for k in 0..6 {
                out[k] += lambda * v[k];
            }
            out
        };

        // Helper: forward solve (D + L) out = rhs using contiguous l_vals.
        let solve_lower_sys = |rhs: &[[f64; 6]], out: &mut [[f64; 6]], diag_l: &[Mat6]| {
            for i in 0..n {
                let mut acc = [0.0_f64; 6];
                let start = self.l_row_ptr[i];
                let end = self.l_row_ptr[i + 1];
                for p in start..end {
                    mat6_mul_vec_add(&self.l_vals[p], &out[self.l_col_idx[p]], &mut acc);
                }
                let mut b = [0.0; 6];
                for k in 0..6 {
                    b[k] = rhs[i][k] - acc[k];
                }
                let y = mat6_solve_lower_vec(&diag_l[i], &b);
                out[i] = mat6_solve_upper_t_vec(&diag_l[i], &y);
            }
        };

        // Helper: backward solve (D + U) out = rhs using contiguous upper vals.
        let solve_upper_sys = |rhs: &[[f64; 6]], out: &mut [[f64; 6]], diag_l: &[Mat6]| {
            for i in (0..n).rev() {
                let mut acc = [0.0_f64; 6];
                let start = self.row_ptr[i] + 1;
                let end = self.row_ptr[i + 1];
                for s in start..end {
                    mat6_mul_vec_add(&self.vals[s], &out[self.col_idx[s]], &mut acc);
                }
                let mut b = [0.0; 6];
                for k in 0..6 {
                    b[k] = rhs[i][k] - acc[k];
                }
                let y = mat6_solve_lower_vec(&diag_l[i], &b);
                out[i] = mat6_solve_upper_t_vec(&diag_l[i], &y);
            }
        };

        // Initial right-hand side in Eisenstat D-inner-product space:
        // Solve A_tilde y = r0 with r0 = (D + L)^{-1} (-g), inner product <a, b>_D = a^T D b.
        for i in 0..n {
            scratch.x[i] = [0.0; 6];
            for k in 0..6 {
                scratch.rhs_d[i][k] = -self.grad[i][k];
            }
        }
        solve_lower_sys(&scratch.rhs_d, &mut scratch.r, &scratch.diag_l);
        scratch.p.copy_from_slice(&scratch.r);

        // Compute rz_old = r^T D r.
        let mut rz_old = 0.0_f64;
        for i in 0..n {
            let dr = apply_d(i, &scratch.r[i]);
            for k in 0..6 {
                rz_old += scratch.r[i][k] * dr[k];
            }
        }
        if rz_old <= 1e-30 {
            return Some((vec![[0.0; 6]; n], 0));
        }
        if !rz_old.is_finite() {
            return None;
        }

        let tol_sq = rel_tol * rel_tol * rz_old;
        let max_cg = (n / 2).clamp(40, 400);
        let mut cg_iters = 0usize;

        for iter in 0..max_cg {
            // Eisenstat action: q = (D+L)^{-1} H_d (D+U)^{-1} D p = t + w
            // where (D+U) t = D p  and  (D+L) w = D (p - t).
            for i in 0..n {
                scratch.rhs_d[i] = apply_d(i, &scratch.p[i]);
            }
            solve_upper_sys(&scratch.rhs_d, &mut scratch.t, &scratch.diag_l);

            for i in 0..n {
                let mut diff = [0.0; 6];
                for k in 0..6 {
                    diff[k] = scratch.p[i][k] - scratch.t[i][k];
                }
                scratch.rhs_d[i] = apply_d(i, &diff);
            }
            solve_lower_sys(&scratch.rhs_d, &mut scratch.w, &scratch.diag_l);

            let mut pap = 0.0_f64;
            let mut pdp = 0.0_f64;
            for i in 0..n {
                let mut qi = [0.0; 6];
                for k in 0..6 {
                    qi[k] = scratch.t[i][k] + scratch.w[i][k];
                }
                scratch.q[i] = qi;
                let dp = apply_d(i, &scratch.p[i]);
                for k in 0..6 {
                    pap += dp[k] * qi[k];
                    pdp += dp[k] * scratch.p[i][k];
                }
            }
            if !pap.is_finite() || pap <= 1e-30 * pdp {
                if iter == 0 {
                    return None;
                }
                break;
            }

            let alpha = rz_old / pap;
            let mut rz_new = 0.0_f64;
            for i in 0..n {
                for k in 0..6 {
                    scratch.x[i][k] += alpha * scratch.p[i][k];
                    scratch.r[i][k] -= alpha * scratch.q[i][k];
                }
                let dr = apply_d(i, &scratch.r[i]);
                for k in 0..6 {
                    rz_new += scratch.r[i][k] * dr[k];
                }
            }
            cg_iters = iter + 1;
            if !rz_new.is_finite() {
                return None;
            }
            if rz_new <= tol_sq {
                break;
            }
            let beta = rz_new / rz_old;
            for i in 0..n {
                for k in 0..6 {
                    scratch.p[i][k] = scratch.r[i][k] + beta * scratch.p[i][k];
                }
            }
            rz_old = rz_new;
        }

        // Recover dx via (D + U) dx = D x_tilde.
        for i in 0..n {
            scratch.rhs_d[i] = apply_d(i, &scratch.x[i]);
        }
        solve_upper_sys(&scratch.rhs_d, &mut scratch.t, &scratch.diag_l);

        let g_dot_x = vec6_dot(&self.grad, &scratch.t);
        if !g_dot_x.is_finite() || g_dot_x >= 0.0 {
            return None;
        }
        for v in &scratch.t {
            if !v.iter().all(|c| c.is_finite()) {
                return None;
            }
        }
        Some((scratch.t.clone(), cg_iters))
    }

    fn solve(
        &self,
        lambda: f64,
        rel_tol: f64,
        pcg_scratch: &mut PcgScratch,
    ) -> Option<(Vec<[f64; 6]>, usize)> {
        if self.n <= 96 {
            self.solve_dense_chol(lambda).map(|dx| (dx, 0))
        } else {
            self.solve_pcg_ssor(lambda, rel_tol, pcg_scratch)
        }
    }
}

fn assemble_normal_system_csr(
    sys: &mut BlockCsr6,
    plans: &mut [ChunkAssemblyPlan],
    voxels: &[PlanarVoxel],
    odom_edges: &[OdomEdge],
    grav_refs: &[GravityRef],
    init_pose0: &(Mat3, [f64; 3]),
    states: &[(Mat3, [f64; 3])],
    cfg: &LidarBaConfig,
) {
    sys.zero_values();
    let free_offset = usize::from(cfg.fix_first_pose);
    let delta_sq = if cfg.cauchy_delta_m > 0.0 {
        cfg.cauchy_delta_m * cfg.cauchy_delta_m
    } else {
        0.0
    };

    // 1. Parallel BALM2 multi-frame planar eigen-factors using pre-resolved O(1) CSR slots.
    let run_chunk = |plan: &mut ChunkAssemblyPlan| {
        for blk in &mut plan.local_vals {
            *blk = [[0.0; 6]; 6];
        }
        for g in &mut plan.local_grad {
            *g = [0.0; 6];
        }
        let mut cursor = 0usize;
        for voxel in &voxels[plan.voxel_lo..plan.voxel_hi] {
            let k_len = voxel.clusters.len();
            // Count free pairs to keep cursor synchronized even if a voxel is skipped.
            let mut free_count = 0usize;
            for cl in &voxel.clusters {
                if cl.frame >= free_offset {
                    free_count += 1;
                }
            }
            let pair_advance = free_count * (free_count + 1) / 2;
            let Some(meta) = eval_voxel_deriv_into(voxel, states, &mut plan.scratch) else {
                cursor += pair_advance;
                continue;
            };
            let (_, w_cauchy) = cauchy_cost_and_weight(meta.lam0, delta_sq);
            let w_eff = voxel.weight * w_cauchy;
            if !(w_eff > 0.0) || !w_eff.is_finite() {
                cursor += pair_advance;
                continue;
            }
            let c1 = meta.c1;
            let c2 = meta.c2;
            for a in 0..k_len {
                let fa_raw = voxel.clusters[a].frame;
                if fa_raw < free_offset {
                    continue;
                }
                let fa = fa_raw - free_offset;
                let ga = &plan.scratch.grad[a];
                let dst_g = &mut plan.local_grad[fa];
                for r in 0..6 {
                    dst_g[r] += w_eff * ga[r];
                }
                let mut av_a_w = [0.0_f64; 6];
                let mut b1_a_w = [0.0_f64; 6];
                let mut b2_a_w = [0.0_f64; 6];
                let w_a = -2.0 * w_eff;
                let w_c1 = w_eff * c1;
                let w_c2 = w_eff * c2;
                for r in 0..6 {
                    av_a_w[r] = w_a * plan.scratch.a_vec[a][r];
                    b1_a_w[r] = w_c1 * plan.scratch.b1_vec[a][r];
                    b2_a_w[r] = w_c2 * plan.scratch.b2_vec[a][r];
                }
                let hd_a = &plan.scratch.h_diag[a];
                for b in a..k_len {
                    let fb_raw = voxel.clusters[b].frame;
                    if fb_raw < free_offset {
                        continue;
                    }
                    let lslot = plan.pair_local_slots[cursor] as usize;
                    cursor += 1;
                    let dst_b = &mut plan.local_vals[lslot];
                    let av_b = &plan.scratch.a_vec[b];
                    let b1_b = &plan.scratch.b1_vec[b];
                    let b2_b = &plan.scratch.b2_vec[b];
                    if a == b {
                        for r in 0..6 {
                            let ar = av_a_w[r];
                            let b1r = b1_a_w[r];
                            let b2r = b2_a_w[r];
                            for c in r..6 {
                                let v = w_eff * hd_a[r][c]
                                    + ar * av_b[c]
                                    + b1r * b1_b[c]
                                    + b2r * b2_b[c];
                                dst_b[r][c] += v;
                                if c != r {
                                    dst_b[c][r] += v;
                                }
                            }
                        }
                    } else {
                        for r in 0..6 {
                            let ar = av_a_w[r];
                            let b1r = b1_a_w[r];
                            let b2r = b2_a_w[r];
                            for c in 0..6 {
                                dst_b[r][c] += ar * av_b[c] + b1r * b1_b[c] + b2r * b2_b[c];
                            }
                        }
                    }
                }
            }
        }
    };

    if plans.len() <= 1 {
        if let Some(p) = plans.first_mut() {
            run_chunk(p);
        }
    } else {
        std::thread::scope(|s| {
            for plan in plans.iter_mut() {
                s.spawn(move || run_chunk(plan));
            }
        });
    }

    for plan in plans.iter() {
        for (&gslot, blk) in plan.local_to_global.iter().zip(plan.local_vals.iter()) {
            mat6_add_assign(&mut sys.vals[gslot as usize], blk);
        }
        for (dst, src) in sys.grad.iter_mut().zip(plan.local_grad.iter()) {
            for k in 0..6 {
                dst[k] += src[k];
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

    if sys.n > 96 {
        sys.sync_lower_vals();
    }
}

fn ba_stop_requested(cancel: Option<&AtomicBool>, deadline: Option<Instant>) -> bool {
    cancel.is_some_and(|c| c.load(Ordering::Relaxed))
        || deadline.is_some_and(|d| Instant::now() >= d)
}

fn solve_lm_round(
    voxels: &[PlanarVoxel],
    odom_edges: &[OdomEdge],
    grav_refs: &[GravityRef],
    init_pose0: &(Mat3, [f64; 3]),
    states: &mut [(Mat3, [f64; 3])],
    cfg: &LidarBaConfig,
    parallel: bool,
    cancel: Option<&AtomicBool>,
    deadline: Option<Instant>,
) -> (bool, usize) {
    let n = states.len();
    let free_offset = usize::from(cfg.fix_first_pose);
    let free_n = n.saturating_sub(free_offset);
    if free_n == 0 || voxels.is_empty() {
        return (true, 0);
    }

    let (mut sys, mut plans) = BlockCsr6::build(free_n, odom_edges, voxels, free_offset, parallel);
    let mut pcg_scratch = PcgScratch::new(free_n);

    let mut current_cost =
        eval_total_cost(voxels, odom_edges, grav_refs, init_pose0, states, cfg, parallel);
    let mut lambda = cfg.lambda_initial;
    let mut nu = 2.0_f64;
    let max_lambda = 1e14;
    let mut iterations = 0usize;
    let mut converged = false;
    let mut candidate = states.to_vec();
    let mut g0_norm = 0.0_f64;

    for iter in 0..cfg.max_iterations {
        if ba_stop_requested(cancel, deadline) {
            return (false, iterations);
        }
        assemble_normal_system_csr(
            &mut sys,
            &mut plans,
            voxels,
            odom_edges,
            grav_refs,
            init_pose0,
            states,
            cfg,
        );
        let g_norm = sys.grad_inf_norm();
        if g_norm <= 1e-9 {
            converged = true;
            break;
        }
        if iter == 0 {
            g0_norm = g_norm.max(1e-9);
        }
        // Eisenstat-Walker forcing sequence: loose CG on early large nonlinear steps,
        // tightening smoothly toward exact Newton as the gradient shrinks.
        let rel_tol = (0.05 * (g_norm / g0_norm).sqrt()).clamp(1e-3, 2e-2);

        let prev_cost = current_cost;
        let mut accepted = false;
        let mut max_step = 0.0_f64;
        for _try in 0..24 {
            if let Some((dx, _)) = sys.solve(lambda, rel_tol, &mut pcg_scratch) {
                let mut rot_max = 0.0_f64;
                let mut trans_max = 0.0_f64;
                for d in &dx {
                    let rn = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                    let tn = (d[3] * d[3] + d[4] * d[4] + d[5] * d[5]).sqrt();
                    rot_max = rot_max.max(rn);
                    trans_max = trans_max.max(tn);
                }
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
                    let new_cost = eval_total_cost(
                        voxels, odom_edges, grav_refs, init_pose0, &candidate, cfg, parallel,
                    );
                    if new_cost.is_finite() && new_cost < prev_cost {
                        // Nielsen LM gain ratio: smooth damping decay avoids oscillating
                        // into failed trials on the next iteration.
                        let mut pred = 0.0_f64;
                        for (di, gi) in dx.iter().zip(sys.grad.iter()) {
                            for k in 0..6 {
                                pred += 0.5 * di[k] * (lambda * di[k] - gi[k]);
                            }
                        }
                        let rho = if pred > 1e-12 {
                            (prev_cost - new_cost) / pred
                        } else {
                            1.0
                        };
                        let scale = (1.0 - (2.0 * rho - 1.0).powi(3)).max(1.0 / 3.0);
                        states.copy_from_slice(&candidate);
                        current_cost = new_cost;
                        lambda = (lambda * scale).max(1e-12);
                        nu = 2.0;
                        max_step = rot_max.max(trans_max);
                        accepted = true;
                        break;
                    }
                }
            }
            lambda *= nu.max(cfg.lambda_factor.sqrt());
            nu = (nu * 2.0).min(64.0);
            if lambda > max_lambda {
                break;
            }
        }

        if !accepted {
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
    let deadline = (cfg.max_wall_time_s > 0.0)
        .then(|| Instant::now() + Duration::from_secs_f64(cfg.max_wall_time_s));
    run_lidar_ba_impl(keyframes, clouds_local, cfg, true, None, deadline)
}

fn run_lidar_ba_impl(
    keyframes: &[Keyframe],
    clouds_local: &[Vec<LtMapOptPoint>],
    cfg: &LidarBaConfig,
    parallel: bool,
    cancel: Option<&AtomicBool>,
    deadline: Option<Instant>,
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
        if ba_stop_requested(cancel, deadline) {
            last_converged = false;
            break;
        }
        // On coarse outer rounds, gently relax root planarity ratio to capture larger initial
        // revisit offsets (e.g., 15 cm Z-ramps) before tightening on the final round.
        let is_final_round = round + 1 == cfg.outer_rounds;
        let root_ratio = if !is_final_round {
            (cfg.eigen_ratio_thresh * 2.0).min(0.15)
        } else {
            cfg.eigen_ratio_thresh
        };
        let voxels = build_planar_voxels(&states, clouds_local, cfg, root_ratio, parallel);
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
            parallel,
            cancel,
            deadline,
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
                let fine_voxels = build_planar_voxels(
                    &states,
                    clouds_local,
                    cfg,
                    cfg.eigen_ratio_thresh,
                    parallel,
                );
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
        eval_plane_metrics(&final_voxels, &initial_states, delta_sq, parallel);
    let (final_plane_cost, mean_plane_rmse_after_m) =
        eval_plane_metrics(&final_voxels, &states, delta_sq, parallel);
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

/// Configuration for real-time online sliding-window BALM2 local voxel BA (Voxel-SLAM).
#[derive(Clone, Debug)]
pub struct OnlineWindowBaConfig {
    /// Number of trailing keyframes included in each local BA window (default `12`).
    pub window_size: usize,
    /// Keyframe interval between online sliding-window BA runs (default `6`).
    pub stride: usize,
    /// Maximum LM iterations per online window (default `6`).
    pub max_iterations: usize,
    /// Real-time wall-clock cap per window in seconds (default `0.045`).
    pub max_wall_time_s: f64,
    /// Sequential odometry translation prior sigma in meters (default `0.03`).
    pub odom_trans_sigma_m: f64,
    /// Sequential odometry rotation prior sigma in radians (default `0.005`).
    pub odom_rot_sigma_rad: f64,
    /// Soft gravity prior sigma in radians holding roll/pitch stable (default `0.002`).
    pub gravity_prior_sigma_rad: f64,
    /// Minimum non-ground vertical wall planar voxels required to accept local BA (default `15`).
    pub min_wall_voxels: usize,
    /// Maximum accepted per-keyframe translation correction in meters (default `0.08`).
    pub max_pose_shift_m: f64,
    /// Maximum accepted per-keyframe rotation correction in radians (default `0.5 deg`).
    pub max_rot_shift_rad: f64,
}

impl Default for OnlineWindowBaConfig {
    fn default() -> Self {
        Self {
            window_size: 12,
            stride: 6,
            max_iterations: 6,
            max_wall_time_s: 0.045,
            odom_trans_sigma_m: 0.03,
            odom_rot_sigma_rad: 0.005,
            gravity_prior_sigma_rad: 0.002,
            min_wall_voxels: 15,
            max_pose_shift_m: 0.08,
            max_rot_shift_rad: 0.5_f64.to_radians(),
        }
    }
}

/// Runs fast online sliding-window BALM2 planar voxel BA over `poses` (holding `poses[0]`
/// fixed as exact marginalization anchor) with strict cost-reduction and bounded-shift gates.
pub fn run_sliding_window_ba(
    poses: &[crate::se3::LtMapOptPose],
    body_clouds: &[Vec<LtMapOptPoint>],
    cfg: &OnlineWindowBaConfig,
) -> Option<(Vec<crate::se3::LtMapOptPose>, LidarBaReport)> {
    let n = poses.len();
    if n < 4 || body_clouds.len() != n {
        return None;
    }
    let kfs: Vec<Keyframe> = poses
        .iter()
        .enumerate()
        .map(|(i, &pose)| Keyframe {
            patch_name: format!("w_{i}"),
            pose,
        })
        .collect();
    let mut ba_cfg = LidarBaConfig::default();
    ba_cfg.root_voxel_size_m = 1.0;
    ba_cfg.max_depth = 1; // 1.0 m -> 0.5 m planar voxels for <30 ms real-time budget
    ba_cfg.min_points_per_voxel = 16;
    ba_cfg.min_frames_per_voxel = 2;
    ba_cfg.max_frames_per_voxel = n.min(16);
    ba_cfg.outer_rounds = 1;
    ba_cfg.max_iterations = cfg.max_iterations.max(2);
    ba_cfg.odom_trans_sigma_m = cfg.odom_trans_sigma_m;
    ba_cfg.odom_rot_sigma_rad = cfg.odom_rot_sigma_rad;
    ba_cfg.gravity_prior_sigma_rad = cfg.gravity_prior_sigma_rad;
    ba_cfg.fix_first_pose = true;
    ba_cfg.max_wall_time_s = cfg.max_wall_time_s;

    let deadline = (ba_cfg.max_wall_time_s > 0.0)
        .then(|| Instant::now() + Duration::from_secs_f64(ba_cfg.max_wall_time_s));
    let (opt_kfs, rep) = run_lidar_ba_impl(&kfs, body_clouds, &ba_cfg, false, None, deadline).ok()?;
    let wall_voxels = rep.voxel_count.saturating_sub(rep.ground_voxel_count);
    if rep.voxel_count < 24
        || wall_voxels < cfg.min_wall_voxels
        || !rep.initial_plane_cost.is_finite()
        || !rep.final_plane_cost.is_finite()
        || rep.final_plane_cost >= rep.initial_plane_cost * 0.995
    {
        return None;
    }
    let mut out = Vec::with_capacity(n);
    for (pre, post) in poses.iter().zip(opt_kfs.iter()) {
        if !is_valid_pose(post.pose) {
            return None;
        }
        let dt = ((post.pose.x - pre.x).powi(2)
            + (post.pose.y - pre.y).powi(2)
            + (post.pose.z - pre.z).powi(2))
        .sqrt();
        let rel = between_poses(*pre, post.pose);
        let rv = so3_log(&RigidTransform::from_pose(rel).r);
        let dr = (rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2]).sqrt();
        if dt > cfg.max_pose_shift_m || dr > cfg.max_rot_shift_rad {
            return None;
        }
        out.push(post.pose);
    }
    Some((out, rep))
}

/// Configuration for 2-Level Hierarchical Bundle Adjustment (HBA, Liu & Zhang IEEE RA-L 2023).
#[derive(Clone, Debug)]
pub struct HbaConfig {
    /// Keyframes per bottom-up local BALM2 window (default `10`).
    pub window_size: usize,
    /// Voxel leaf size (m) when merging local window clouds into a super-keyframe (default `0.06`).
    pub super_voxel_m: f64,
    /// Max LM iterations per bottom-up local window (default `10`).
    pub local_max_iterations: usize,
    /// Outer re-voxelization rounds for top-down global super-keyframe BALM2 (default `2`).
    pub global_outer_rounds: usize,
    /// Max LM iterations per global super-keyframe round (default `15`).
    pub global_max_iterations: usize,
    /// Fine global BALM2 polish iterations over all keyframes after top-down propagation (`0` disables; default `4`).
    pub fine_polish_iterations: usize,
    /// Underlying BALM2 physical parameters.
    pub ba: LidarBaConfig,
}

impl Default for HbaConfig {
    fn default() -> Self {
        Self {
            window_size: 10,
            super_voxel_m: 0.08,
            local_max_iterations: 10,
            global_outer_rounds: 2,
            global_max_iterations: 15,
            fine_polish_iterations: 6,
            ba: LidarBaConfig::default(),
        }
    }
}

/// Runs 2-Level Hierarchical LiDAR Bundle Adjustment (HBA):
/// 1. Bottom-up parallel local-window BALM2 (`W = window_size` keyframes, L1-cache Cholesky).
/// 2. Top-down global super-keyframe BALM2 (`M = ceil(N / W)` rigid super-keyframes, L2-cache Cholesky).
/// 3. Smooth SE(3) geodesic boundary propagation from super-keyframes back to every keyframe.
/// 4. Optional short global fine BALM2 polish with Eisenstat Block-SSOR PCG.
pub fn run_hba(
    keyframes: &[Keyframe],
    clouds_local: &[Vec<LtMapOptPoint>],
    cfg: &HbaConfig,
) -> Result<(Vec<Keyframe>, LidarBaReport), String> {
    run_hba_with_cancel(keyframes, clouds_local, cfg, None)
}

/// Runs 2-level hierarchical BALM2 with cooperative cancellation and `cfg.ba.max_wall_time_s` budget.
pub fn run_hba_with_cancel(
    keyframes: &[Keyframe],
    clouds_local: &[Vec<LtMapOptPoint>],
    cfg: &HbaConfig,
    cancel: Option<&AtomicBool>,
) -> Result<(Vec<Keyframe>, LidarBaReport), String> {
    validate_inputs(keyframes, clouds_local, &cfg.ba)?;
    if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
        return Err("cancelled".to_string());
    }
    let deadline = (cfg.ba.max_wall_time_s > 0.0)
        .then(|| Instant::now() + Duration::from_secs_f64(cfg.ba.max_wall_time_s));
    let n = keyframes.len();
    let win = cfg.window_size.max((n / 80).clamp(10, 64));
    if n <= win * 2 {
        return run_lidar_ba_impl(keyframes, clouds_local, &cfg.ba, true, cancel, deadline);
    }

    // Partition into contiguous windows, folding a tiny tail (< 4 frames) into the last window.
    let mut windows: Vec<(usize, usize)> = Vec::with_capacity((n + win - 1) / win);
    let mut start = 0usize;
    while start < n {
        let mut end = (start + win).min(n);
        if n - end > 0 && n - end < 4 {
            end = n;
        }
        windows.push((start, end));
        start = end;
    }
    let m = windows.len();

    // Stage 1: Bottom-up parallel local-window BALM2 + merged super-cloud construction.
    let mut local_cfg = cfg.ba.clone();
    local_cfg.outer_rounds = 1;
    local_cfg.max_iterations = cfg.local_max_iterations.max(1);
    local_cfg.fix_first_pose = true;
    local_cfg.max_frames_per_voxel = win.min(cfg.ba.max_frames_per_voxel);

    let threads = ba_worker_threads(m.saturating_mul(16), true);
    let w_chunk = (m + threads - 1) / threads;
    let l1_results: Vec<(Vec<Keyframe>, Keyframe, Vec<LtMapOptPoint>, usize)> =
        std::thread::scope(|s| {
            let mut handles = Vec::with_capacity(threads);
            for t in 0..threads {
                let w_lo = t * w_chunk;
                let w_hi = (w_lo + w_chunk).min(m);
                if w_lo >= w_hi {
                    break;
                }
                let local_cfg_ref = &local_cfg;
                let windows_ref = &windows;
                handles.push(s.spawn(move || {
                    let mut out = Vec::with_capacity(w_hi - w_lo);
                    for &(lo, hi) in &windows_ref[w_lo..w_hi] {
                        let sub_kfs = &keyframes[lo..hi];
                        let sub_clouds = &clouds_local[lo..hi];
                        // Run each local window strictly single-threaded inside the outer
                        // window worker pool to eliminate nested OS thread oversubscription.
                        let (opt_sub, rep) = match run_lidar_ba_impl(
                            sub_kfs,
                            sub_clouds,
                            local_cfg_ref,
                            false,
                            cancel,
                            deadline,
                        ) {
                            Ok((kfs, r)) if r.final_plane_cost <= r.initial_plane_cost => (kfs, r),
                            _ => (sub_kfs.to_vec(), LidarBaReport::default()),
                        };
                        let anchor_pose = opt_sub[0].pose;
                        let mut merged_pts: Vec<LtMapOptPoint> = Vec::new();
                        for (kf, pts) in opt_sub.iter().zip(sub_clouds.iter()) {
                            let rel = between_poses(anchor_pose, kf.pose);
                            let tf = RigidTransform::from_pose(rel);
                            merged_pts.reserve(pts.len());
                            for &p in pts {
                                if p.is_finite() {
                                    merged_pts.push(tf.apply_point(p));
                                }
                            }
                        }
                        let super_cloud = if cfg.super_voxel_m > 0.0 {
                            voxel_downsample(&merged_pts, cfg.super_voxel_m, usize::MAX)
                        } else {
                            merged_pts
                        };
                        let super_kf = Keyframe {
                            patch_name: opt_sub[0].patch_name.clone(),
                            pose: anchor_pose,
                        };
                        out.push((opt_sub, super_kf, super_cloud, rep.iterations));
                    }
                    out
                }));
            }
            handles
                .into_iter()
                .flat_map(|h| h.join().unwrap())
                .collect()
        });

    let mut local_kfs = Vec::with_capacity(n);
    let mut super_kfs = Vec::with_capacity(m);
    let mut super_clouds = Vec::with_capacity(m);
    for (mut sub, skf, scloud, _) in l1_results {
        local_kfs.append(&mut sub);
        super_kfs.push(skf);
        super_clouds.push(scloud);
    }

    // Stage 2: Top-down global super-keyframe BALM2 (L2-cache flat Cholesky when M <= 96).
    let mut global_cfg = cfg.ba.clone();
    global_cfg.outer_rounds = cfg.global_outer_rounds.max(1);
    global_cfg.max_iterations = cfg.global_max_iterations.max(1);
    // Random-walk odometry drift over `win` frames scales by `sqrt(win)`, while `win`
    // merged frames carry `win` gravity priors and `win` plane observations, so both
    // gravity and plane sigmas scale by `1 / sqrt(win)` to keep their stiffness ratio invariant.
    let step_scale = (win as f64).sqrt();
    if global_cfg.odom_trans_sigma_m > 0.0 {
        global_cfg.odom_trans_sigma_m *= step_scale;
    }
    if global_cfg.odom_rot_sigma_rad > 0.0 {
        global_cfg.odom_rot_sigma_rad *= step_scale;
    }
    if global_cfg.gravity_prior_sigma_rad > 0.0 {
        global_cfg.gravity_prior_sigma_rad /= step_scale;
    }
    if global_cfg.plane_sigma_m > 0.0 {
        global_cfg.plane_sigma_m /= step_scale;
    }
    if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
        return Err("cancelled".to_string());
    }
    let (opt_super, global_rep) =
        run_lidar_ba_impl(&super_kfs, &super_clouds, &global_cfg, true, cancel, deadline)?;
    drop(super_clouds);

    // Stage 3: Smooth geodesic SE(3) propagation from M super-keyframes back to all N keyframes.
    let deltas: Vec<crate::se3::LtMapOptPose> = opt_super
        .iter()
        .zip(super_kfs.iter())
        .map(|(new_kf, old_kf)| compose_pose(new_kf.pose, inverse_pose(old_kf.pose)))
        .collect();
    drop(super_kfs);
    drop(opt_super);

    let mut states: Vec<(Mat3, [f64; 3])> = Vec::with_capacity(n);
    for (w, &(lo, hi)) in windows.iter().enumerate() {
        let d_start = deltas[w];
        let step_log = if w + 1 < m {
            let step = compose_pose(deltas[w + 1], inverse_pose(d_start));
            let tf = RigidTransform::from_pose(step);
            Some(se3_log(&tf.r, tf.t))
        } else {
            None
        };
        let span = (hi - lo) as f64;
        for i in lo..hi {
            let delta = if let Some(xi) = step_log {
                let alpha = (i - lo) as f64 / span;
                let mut scaled = [0.0_f64; 6];
                for k in 0..6 {
                    scaled[k] = alpha * xi[k];
                }
                let (dr, dt) = se3_exp(&scaled);
                compose_pose(pose_from_rt(&dr, dt), d_start)
            } else {
                d_start
            };
            let propagated = compose_pose(delta, local_kfs[i].pose);
            let tf = RigidTransform::from_pose(propagated);
            states.push((tf.r, tf.t));
        }
    }
    drop(deltas);
    drop(local_kfs);

    // Stage 4: Optional short fine global BALM2 polish anchored to original sequential odometry.
    let initial_states: Vec<(Mat3, [f64; 3])> = keyframes
        .iter()
        .map(|kf| {
            let tf = RigidTransform::from_pose(kf.pose);
            (tf.r, tf.t)
        })
        .collect();
    let init_pose0 = initial_states[0];
    let odom_edges: Vec<OdomEdge> = (0..(n - 1))
        .map(|i| {
            let rel = between_poses(keyframes[i].pose, keyframes[i + 1].pose);
            let tf = RigidTransform::from_pose(rel);
            OdomEdge {
                from: i,
                to: i + 1,
                rel_r: tf.r,
                rel_t: tf.t,
            }
        })
        .collect();
    let grav_refs: Vec<GravityRef> = initial_states
        .iter()
        .enumerate()
        .map(|(i, (r, _))| GravityRef {
            frame: i,
            body_up: [r[2][0], r[2][1], r[2][2]],
        })
        .collect();

    // Bound Stage 4 voxelizer RAM on large maps (>5M pts) by parallel 0.12 m downsampling.
    let total_pts: usize = clouds_local.iter().map(Vec::len).sum();
    let downsampled_clouds: Option<Vec<Vec<LtMapOptPoint>>> = if total_pts > 5_000_000 {
        let ds_threads = ba_worker_threads(total_pts / 256, true).min(n.max(1));
        if ds_threads <= 1 {
            Some(
                clouds_local
                    .iter()
                    .map(|c| voxel_downsample(c, 0.12, usize::MAX))
                    .collect(),
            )
        } else {
            let chunk = (n + ds_threads - 1) / ds_threads;
            Some(std::thread::scope(|s| {
                let handles: Vec<_> = clouds_local
                    .chunks(chunk)
                    .map(|slice| {
                        s.spawn(move || {
                            slice
                                .iter()
                                .map(|c| voxel_downsample(c, 0.12, usize::MAX))
                                .collect::<Vec<_>>()
                        })
                    })
                    .collect();
                handles
                    .into_iter()
                    .flat_map(|h| h.join().unwrap())
                    .collect()
            }))
        }
    } else {
        None
    };
    if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
        return Err("cancelled".to_string());
    }
    let (pre_voxels, final_voxels) = {
        let stage4_clouds: &[Vec<LtMapOptPoint>] =
            downsampled_clouds.as_deref().unwrap_or(clouds_local);
        let pre = build_planar_voxels(
            &initial_states,
            stage4_clouds,
            &cfg.ba,
            cfg.ba.eigen_ratio_thresh,
            true,
        );
        let post = build_planar_voxels(
            &states,
            stage4_clouds,
            &cfg.ba,
            cfg.ba.eigen_ratio_thresh,
            true,
        );
        (pre, post)
    };
    drop(downsampled_clouds);
    let mut polish_iters = 0usize;
    let mut converged = global_rep.converged;
    if cfg.fine_polish_iterations > 0
        && !final_voxels.is_empty()
        && !ba_stop_requested(cancel, deadline)
    {
        let mut fine_cfg = cfg.ba.clone();
        fine_cfg.max_iterations = cfg.fine_polish_iterations;
        // Start slightly damped near the HBA basin so iter 0 succeeds without wasted trials.
        fine_cfg.lambda_initial = fine_cfg.lambda_initial.max(1e-1);
        let (p_conv, p_iters) = solve_lm_round(
            &final_voxels,
            &odom_edges,
            &grav_refs,
            &init_pose0,
            &mut states,
            &fine_cfg,
            true,
            cancel,
            deadline,
        );
        polish_iters = p_iters;
        converged = converged || p_conv;
    }

    let delta_sq = if cfg.ba.cauchy_delta_m > 0.0 {
        cfg.ba.cauchy_delta_m * cfg.ba.cauchy_delta_m
    } else {
        0.0
    };
    let (initial_plane_cost, mean_plane_rmse_before_m) =
        eval_plane_metrics(&final_voxels, &initial_states, delta_sq, true);
    let (final_plane_cost, mean_plane_rmse_after_m) =
        eval_plane_metrics(&final_voxels, &states, delta_sq, true);
    // Reject pose warps that worsen planes built on the pre-HBA voxel partition.
    if !pre_voxels.is_empty() {
        let (init_on_pre, _) = eval_plane_metrics(&pre_voxels, &initial_states, delta_sq, true);
        let (final_on_pre, _) = eval_plane_metrics(&pre_voxels, &states, delta_sq, true);
        if !final_on_pre.is_finite() || final_on_pre > init_on_pre * 1.05 + 1e-6 {
            converged = false;
        }
    }
    if ba_stop_requested(cancel, deadline) {
        converged = false;
    }
    let ground_voxel_count = final_voxels.iter().filter(|v| v.is_ground).count();

    let mut out_keyframes = Vec::with_capacity(n);
    for (kf, (r, t)) in keyframes.iter().zip(states.iter()) {
        let pose = pose_from_rt(r, *t);
        if !is_valid_pose(pose) {
            return Err("hba produced non-finite pose".to_string());
        }
        out_keyframes.push(Keyframe {
            patch_name: kf.patch_name.clone(),
            pose,
        });
    }

    Ok((
        out_keyframes,
        LidarBaReport {
            converged,
            iterations: global_rep.iterations + polish_iters,
            initial_plane_cost,
            final_plane_cost,
            voxel_count: final_voxels.len(),
            ground_voxel_count,
            mean_plane_rmse_before_m,
            mean_plane_rmse_after_m,
        },
    ))
}

/// Memory-bounded streaming 2-level HBA that reads only one local window (`W` patches)
/// per worker at a time, immediately drops raw patches after building each merged 0.08 m
/// super-keyframe, and skips Stage-4 full-cloud allocation above 1,000 keyframes to avoid
/// multi-GB OOM spikes on embedded hosts (Orin NX).
pub fn run_hba_streaming<F>(
    keyframes: &[Keyframe],
    load_cloud: F,
    cfg: &HbaConfig,
    cancel: Option<&AtomicBool>,
) -> Result<(Vec<Keyframe>, LidarBaReport), String>
where
    F: Fn(usize) -> Result<Vec<LtMapOptPoint>, String> + Sync,
{
    const STREAM_STAGE4_MAX_FRAMES: usize = 1_000;
    const STAGE4_PER_FRAME_DS_THRESHOLD: usize = 4_000;
    const STAGE4_VOXEL_M: f64 = 0.12;

    validate_keyframes_and_config(keyframes, &cfg.ba)?;
    if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
        return Err("cancelled".to_string());
    }
    let deadline = (cfg.ba.max_wall_time_s > 0.0)
        .then(|| Instant::now() + Duration::from_secs_f64(cfg.ba.max_wall_time_s));
    let n = keyframes.len();
    let win = cfg.window_size.max((n / 80).clamp(10, 64));
    if n <= win * 2 {
        let mut clouds_local = Vec::with_capacity(n);
        for i in 0..n {
            if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
                return Err("cancelled".to_string());
            }
            clouds_local.push(load_cloud(i)?);
        }
        return run_lidar_ba_impl(keyframes, &clouds_local, &cfg.ba, true, cancel, deadline);
    }

    let mut windows: Vec<(usize, usize)> = Vec::with_capacity((n + win - 1) / win);
    let mut start = 0usize;
    while start < n {
        let mut end = (start + win).min(n);
        if n - end > 0 && n - end < 4 {
            end = n;
        }
        windows.push((start, end));
        start = end;
    }
    let m = windows.len();
    let keep_stage4 = n <= STREAM_STAGE4_MAX_FRAMES && cfg.fine_polish_iterations > 0;

    let mut local_cfg = cfg.ba.clone();
    local_cfg.outer_rounds = 1;
    local_cfg.max_iterations = cfg.local_max_iterations.max(1);
    local_cfg.fix_first_pose = true;
    local_cfg.max_frames_per_voxel = win.min(cfg.ba.max_frames_per_voxel);

    let threads = ba_worker_threads(m.saturating_mul(16), true);
    let w_chunk = (m + threads - 1) / threads;
    let load_ref = &load_cloud;
    let l1_chunks: Vec<
        Result<Vec<(Vec<Keyframe>, Keyframe, Vec<LtMapOptPoint>, Vec<Vec<LtMapOptPoint>>)>, String>,
    > = std::thread::scope(|s| {
        let mut handles = Vec::with_capacity(threads);
        for t in 0..threads {
            let w_lo = t * w_chunk;
            let w_hi = (w_lo + w_chunk).min(m);
            if w_lo >= w_hi {
                break;
            }
            let local_cfg_ref = &local_cfg;
            let windows_ref = &windows;
            handles.push(s.spawn(move || {
                let mut out = Vec::with_capacity(w_hi - w_lo);
                for &(lo, hi) in &windows_ref[w_lo..w_hi] {
                    if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
                        return Err("cancelled".to_string());
                    }
                    let mut sub_clouds = Vec::with_capacity(hi - lo);
                    for i in lo..hi {
                        sub_clouds.push(load_ref(i)?);
                    }
                    let sub_kfs = &keyframes[lo..hi];
                    let (opt_sub, _rep) = match run_lidar_ba_impl(
                        sub_kfs,
                        &sub_clouds,
                        local_cfg_ref,
                        false,
                        cancel,
                        deadline,
                    ) {
                        Ok((kfs, r)) if r.final_plane_cost <= r.initial_plane_cost => (kfs, r),
                        _ => (sub_kfs.to_vec(), LidarBaReport::default()),
                    };
                    let anchor_pose = opt_sub[0].pose;
                    let mut merged_pts: Vec<LtMapOptPoint> = Vec::new();
                    for (kf, pts) in opt_sub.iter().zip(sub_clouds.iter()) {
                        let rel = between_poses(anchor_pose, kf.pose);
                        let tf = RigidTransform::from_pose(rel);
                        merged_pts.reserve(pts.len());
                        for &p in pts {
                            if p.is_finite() {
                                merged_pts.push(tf.apply_point(p));
                            }
                        }
                    }
                    let super_cloud = if cfg.super_voxel_m > 0.0 {
                        voxel_downsample(&merged_pts, cfg.super_voxel_m, usize::MAX)
                    } else {
                        merged_pts
                    };
                    let stage4_sub: Vec<Vec<LtMapOptPoint>> = if keep_stage4 {
                        sub_clouds
                            .into_iter()
                            .map(|c| {
                                if c.len() > STAGE4_PER_FRAME_DS_THRESHOLD {
                                    voxel_downsample(&c, STAGE4_VOXEL_M, usize::MAX)
                                } else {
                                    c
                                }
                            })
                            .collect()
                    } else {
                        drop(sub_clouds);
                        Vec::new()
                    };
                    let super_kf = Keyframe {
                        patch_name: opt_sub[0].patch_name.clone(),
                        pose: anchor_pose,
                    };
                    out.push((opt_sub, super_kf, super_cloud, stage4_sub));
                }
                Ok(out)
            }));
        }
        handles.into_iter().map(|h| h.join().unwrap()).collect()
    });

    let mut local_kfs = Vec::with_capacity(n);
    let mut super_kfs = Vec::with_capacity(m);
    let mut super_clouds = Vec::with_capacity(m);
    let mut stage4_clouds = if keep_stage4 {
        Vec::with_capacity(n)
    } else {
        Vec::new()
    };
    for chunk in l1_chunks {
        for (mut sub, skf, scloud, mut s4) in chunk? {
            local_kfs.append(&mut sub);
            super_kfs.push(skf);
            super_clouds.push(scloud);
            if keep_stage4 {
                stage4_clouds.append(&mut s4);
            }
        }
    }

    let mut global_cfg = cfg.ba.clone();
    global_cfg.outer_rounds = cfg.global_outer_rounds.max(1);
    global_cfg.max_iterations = cfg.global_max_iterations.max(1);
    let step_scale = (win as f64).sqrt();
    if global_cfg.odom_trans_sigma_m > 0.0 {
        global_cfg.odom_trans_sigma_m *= step_scale;
    }
    if global_cfg.odom_rot_sigma_rad > 0.0 {
        global_cfg.odom_rot_sigma_rad *= step_scale;
    }
    if global_cfg.gravity_prior_sigma_rad > 0.0 {
        global_cfg.gravity_prior_sigma_rad /= step_scale;
    }
    if global_cfg.plane_sigma_m > 0.0 {
        global_cfg.plane_sigma_m /= step_scale;
    }
    if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
        return Err("cancelled".to_string());
    }
    let (opt_super, global_rep) =
        run_lidar_ba_impl(&super_kfs, &super_clouds, &global_cfg, true, cancel, deadline)?;
    drop(super_clouds);

    let deltas: Vec<crate::se3::LtMapOptPose> = opt_super
        .iter()
        .zip(super_kfs.iter())
        .map(|(new_kf, old_kf)| compose_pose(new_kf.pose, inverse_pose(old_kf.pose)))
        .collect();
    drop(super_kfs);
    drop(opt_super);

    let mut states: Vec<(Mat3, [f64; 3])> = Vec::with_capacity(n);
    for (w, &(lo, hi)) in windows.iter().enumerate() {
        let d_start = deltas[w];
        let step_log = if w + 1 < m {
            let step = compose_pose(deltas[w + 1], inverse_pose(d_start));
            let tf = RigidTransform::from_pose(step);
            Some(se3_log(&tf.r, tf.t))
        } else {
            None
        };
        let span = (hi - lo) as f64;
        for i in lo..hi {
            let delta = if let Some(xi) = step_log {
                let alpha = (i - lo) as f64 / span;
                let mut scaled = [0.0_f64; 6];
                for k in 0..6 {
                    scaled[k] = alpha * xi[k];
                }
                let (dr, dt) = se3_exp(&scaled);
                compose_pose(pose_from_rt(&dr, dt), d_start)
            } else {
                d_start
            };
            let propagated = compose_pose(delta, local_kfs[i].pose);
            let tf = RigidTransform::from_pose(propagated);
            states.push((tf.r, tf.t));
        }
    }
    drop(deltas);
    drop(local_kfs);

    if !keep_stage4 {
        let mut out_keyframes = Vec::with_capacity(n);
        for (kf, (r, t)) in keyframes.iter().zip(states.iter()) {
            let pose = pose_from_rt(r, *t);
            if !is_valid_pose(pose) {
                return Err("hba produced non-finite pose".to_string());
            }
            out_keyframes.push(Keyframe {
                patch_name: kf.patch_name.clone(),
                pose,
            });
        }
        let mut rep = global_rep;
        if ba_stop_requested(cancel, deadline) {
            rep.converged = false;
        }
        return Ok((out_keyframes, rep));
    }

    let initial_states: Vec<(Mat3, [f64; 3])> = keyframes
        .iter()
        .map(|kf| {
            let tf = RigidTransform::from_pose(kf.pose);
            (tf.r, tf.t)
        })
        .collect();
    let init_pose0 = initial_states[0];
    let odom_edges: Vec<OdomEdge> = (0..(n - 1))
        .map(|i| {
            let rel = between_poses(keyframes[i].pose, keyframes[i + 1].pose);
            let tf = RigidTransform::from_pose(rel);
            OdomEdge {
                from: i,
                to: i + 1,
                rel_r: tf.r,
                rel_t: tf.t,
            }
        })
        .collect();
    let grav_refs: Vec<GravityRef> = initial_states
        .iter()
        .enumerate()
        .map(|(i, (r, _))| GravityRef {
            frame: i,
            body_up: [r[2][0], r[2][1], r[2][2]],
        })
        .collect();

    if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
        return Err("cancelled".to_string());
    }
    let pre_voxels = build_planar_voxels(
        &initial_states,
        &stage4_clouds,
        &cfg.ba,
        cfg.ba.eigen_ratio_thresh,
        true,
    );
    let final_voxels = build_planar_voxels(
        &states,
        &stage4_clouds,
        &cfg.ba,
        cfg.ba.eigen_ratio_thresh,
        true,
    );
    drop(stage4_clouds);

    let mut polish_iters = 0usize;
    let mut converged = global_rep.converged;
    if !final_voxels.is_empty() && !ba_stop_requested(cancel, deadline) {
        let mut fine_cfg = cfg.ba.clone();
        fine_cfg.max_iterations = cfg.fine_polish_iterations;
        fine_cfg.lambda_initial = fine_cfg.lambda_initial.max(1e-1);
        let (p_conv, p_iters) = solve_lm_round(
            &final_voxels,
            &odom_edges,
            &grav_refs,
            &init_pose0,
            &mut states,
            &fine_cfg,
            true,
            cancel,
            deadline,
        );
        polish_iters = p_iters;
        converged = converged || p_conv;
    }

    let delta_sq = if cfg.ba.cauchy_delta_m > 0.0 {
        cfg.ba.cauchy_delta_m * cfg.ba.cauchy_delta_m
    } else {
        0.0
    };
    let (initial_plane_cost, mean_plane_rmse_before_m) =
        eval_plane_metrics(&final_voxels, &initial_states, delta_sq, true);
    let (final_plane_cost, mean_plane_rmse_after_m) =
        eval_plane_metrics(&final_voxels, &states, delta_sq, true);
    if !pre_voxels.is_empty() {
        let (init_on_pre, _) = eval_plane_metrics(&pre_voxels, &initial_states, delta_sq, true);
        let (final_on_pre, _) = eval_plane_metrics(&pre_voxels, &states, delta_sq, true);
        if !final_on_pre.is_finite() || final_on_pre > init_on_pre * 1.05 + 1e-6 {
            converged = false;
        }
    }
    if ba_stop_requested(cancel, deadline) {
        converged = false;
    }
    let ground_voxel_count = final_voxels.iter().filter(|v| v.is_ground).count();

    let mut out_keyframes = Vec::with_capacity(n);
    for (kf, (r, t)) in keyframes.iter().zip(states.iter()) {
        let pose = pose_from_rt(r, *t);
        if !is_valid_pose(pose) {
            return Err("hba produced non-finite pose".to_string());
        }
        out_keyframes.push(Keyframe {
            patch_name: kf.patch_name.clone(),
            pose,
        });
    }

    Ok((
        out_keyframes,
        LidarBaReport {
            converged,
            iterations: global_rep.iterations + polish_iters,
            initial_plane_cost,
            final_plane_cost,
            voxel_count: final_voxels.len(),
            ground_voxel_count,
            mean_plane_rmse_before_m,
            mean_plane_rmse_after_m,
        },
    ))
}

/// Validates HBA pose refinement against physical odometry strain, verified loop-closure
/// preservation, and bounded global drift so open-loop / stair warps fall back to PGO.
pub fn hba_passes_safety_gate(
    initial: &[Keyframe],
    refined: &[Keyframe],
    constraints: &[LtMapOptEdge],
    report: &LidarBaReport,
) -> Result<(), &'static str> {
    if initial.len() != refined.len() || initial.is_empty() {
        return Err("length_mismatch");
    }
    if !report.converged
        || !report.initial_plane_cost.is_finite()
        || !report.final_plane_cost.is_finite()
        || report.final_plane_cost > report.initial_plane_cost
    {
        return Err("not_converged_or_cost_increased");
    }

    const MAX_STEP_TRANS_STRAIN_M: f64 = 0.15;
    const MAX_STEP_ROT_STRAIN_RAD: f64 = 3.5 * std::f64::consts::PI / 180.0;

    let mut traj_len_m = 0.0_f64;
    for i in 0..initial.len().saturating_sub(1) {
        let pre_rel = between_poses(initial[i].pose, initial[i + 1].pose);
        let post_rel = between_poses(refined[i].pose, refined[i + 1].pose);
        let step_len = (pre_rel.x * pre_rel.x + pre_rel.y * pre_rel.y + pre_rel.z * pre_rel.z).sqrt();
        traj_len_m += step_len;
        let diff = between_poses(pre_rel, post_rel);
        let dt = (diff.x * diff.x + diff.y * diff.y + diff.z * diff.z).sqrt();
        let dr = {
            let v = so3_log(&RigidTransform::from_pose(diff).r);
            (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
        };
        if !dt.is_finite() || !dr.is_finite() || dt > MAX_STEP_TRANS_STRAIN_M || dr > MAX_STEP_ROT_STRAIN_RAD {
            return Err("odom_strain_exceeded");
        }
    }

    // Verified non-sequential loop edges must not reopen under planar-only BA.
    for edge in constraints {
        if edge.from_index.abs_diff(edge.to_index) <= 1
            || edge.from_index >= initial.len()
            || edge.to_index >= initial.len()
        {
            continue;
        }
        let pre_rel = between_poses(initial[edge.from_index].pose, initial[edge.to_index].pose);
        let post_rel = between_poses(refined[edge.from_index].pose, refined[edge.to_index].pose);
        let pre_err = between_poses(edge.pose_from_to, pre_rel);
        let post_err = between_poses(edge.pose_from_to, post_rel);
        let pre_m = (pre_err.x * pre_err.x + pre_err.y * pre_err.y + pre_err.z * pre_err.z).sqrt();
        let post_m = (post_err.x * post_err.x + post_err.y * post_err.y + post_err.z * post_err.z).sqrt();
        let allowed = (pre_m * 1.35 + 0.03).max(0.10);
        if !post_m.is_finite() || post_m > allowed {
            return Err("loop_residual_regressed");
        }
    }

    // Align refined trajectory at pose 0 and bound global drift relative to PGO baseline.
    let align0 = compose_pose(initial[0].pose, inverse_pose(refined[0].pose));
    let mut max_shift_m = 0.0_f64;
    for (pre, post) in initial.iter().zip(refined.iter()) {
        let aligned = compose_pose(align0, post.pose);
        let dx = aligned.x - pre.pose.x;
        let dy = aligned.y - pre.pose.y;
        let dz = aligned.z - pre.pose.z;
        let shift = (dx * dx + dy * dy + dz * dz).sqrt();
        if !shift.is_finite() {
            return Err("nonfinite_shift");
        }
        max_shift_m = max_shift_m.max(shift);
    }
    let max_allowed_shift = (0.50 + 0.025 * traj_len_m).min(2.50);
    if max_shift_m > max_allowed_shift {
        return Err("excessive_global_shift");
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::se3::{norm3, pose_with_rpy, rot_from_pose, LtMapOptPose};

    struct TestDeriv {
        grad: Vec<[f64; 6]>,
        h_diag: Vec<Mat6>,
        a_vec: Vec<[f64; 6]>,
        b1_vec: Vec<[f64; 6]>,
        b2_vec: Vec<[f64; 6]>,
        c1: f64,
        c2: f64,
    }

    fn eval_voxel_eigen(voxel: &PlanarVoxel, states: &[(Mat3, [f64; 3])]) -> Option<VoxelEigenMeta> {
        let mut sc = VoxelScratch::new(voxel.clusters.len());
        eval_voxel_eigen_into(voxel, states, &mut sc)
    }

    fn eval_voxel_derivatives(voxel: &PlanarVoxel, states: &[(Mat3, [f64; 3])]) -> Option<TestDeriv> {
        let mut sc = VoxelScratch::new(voxel.clusters.len());
        let meta = eval_voxel_deriv_into(voxel, states, &mut sc)?;
        Some(TestDeriv {
            grad: sc.grad,
            h_diag: sc.h_diag,
            a_vec: sc.a_vec,
            b1_vec: sc.b1_vec,
            b2_vec: sc.b2_vec,
            c1: meta.c1,
            c2: meta.c2,
        })
    }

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
        let (mut sys, mut plans) = BlockCsr6::build(k_len, &odom_edges, &voxels, 0, false);
        assemble_normal_system_csr(
            &mut sys,
            &mut plans,
            &voxels,
            &odom_edges,
            &grav_refs,
            &true_states[0],
            &states,
            &cfg,
        );
        // Solve with large damping so dx ~= -g / lambda and check directional derivative vs FD.
        let big_lam = 1e10_f64;
        let dx = sys.solve_dense_chol(big_lam).expect("damped solve");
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
                let cp = eval_total_cost(
                    &voxels,
                    &odom_edges,
                    &grav_refs,
                    &true_states[0],
                    &st_p,
                    &cfg,
                    false,
                );
                let cm = eval_total_cost(
                    &voxels,
                    &odom_edges,
                    &grav_refs,
                    &true_states[0],
                    &st_m,
                    &cfg,
                    false,
                );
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

    // Verifies Eisenstat Block-SSOR PCG matches flat dense Cholesky on a coupled multi-loop system.
    #[test]
    fn pcg_ssor_matches_chol() {
        let n = 48usize;
        let mut odom = Vec::with_capacity(n - 1);
        for i in 0..(n - 1) {
            odom.push(OdomEdge {
                from: i,
                to: i + 1,
                rel_r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                rel_t: [0.5, 0.0, 0.0],
            });
        }
        // Build a synthetic coupled multi-frame voxel linking distant revisit frames.
        let mut clusters = Vec::new();
        for f in [0usize, 5, 12, 23, 35, 42, 47] {
            clusters.push(VoxelCluster {
                frame: f,
                count: 10,
                mean_local: [0.1, 0.2, 0.0],
                scatter_local: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 0.01]],
            });
        }
        let voxels = vec![PlanarVoxel {
            clusters,
            total_count: 70.0,
            is_ground: true,
            weight: 1.0,
        }];
        let (mut csr, _) = BlockCsr6::build(n, &odom, &voxels, 0, false);
        // Populate an SPD diagonally-dominant symmetric 6x6 block matrix with loop couplings.
        for i in 0..n {
            let mut d = [[0.0_f64; 6]; 6];
            for k in 0..6 {
                d[k][k] = 12.0 + (i % 5) as f64;
                if k + 1 < 6 {
                    d[k][k + 1] = 0.5;
                    d[k + 1][k] = 0.5;
                }
            }
            csr.add_block(i, i, &d);
            csr.add_grad(
                i,
                &[
                    (i as f64 * 0.3).sin(),
                    (i as f64 * 0.7).cos(),
                    0.5,
                    -1.0 + 0.05 * i as f64,
                    0.25,
                    -0.4,
                ],
            );
            if i + 1 < n {
                let mut e = [[0.0_f64; 6]; 6];
                for k in 0..6 {
                    e[k][k] = -2.0;
                }
                csr.add_block(i, i + 1, &e);
            }
        }
        for &(a, b) in &[(0usize, 47), (5, 35), (12, 42)] {
            let mut c = [[0.0_f64; 6]; 6];
            for k in 0..6 {
                c[k][k] = -1.2;
            }
            csr.add_block(a, b, &c);
        }
        csr.sync_lower_vals();

        let dx_chol = csr.solve_dense_chol(1e-2).expect("dense chol");
        let mut scratch = PcgScratch::new(n);
        let (dx_pcg, iters) = csr.solve_pcg_ssor(1e-2, 1e-6, &mut scratch).expect("pcg ssor");
        assert!(iters > 0 && iters < 60, "unexpected SSOR CG iters={iters}");

        let mut diff_sq = 0.0;
        let mut ref_sq = 0.0;
        for (a, b) in dx_chol.iter().zip(dx_pcg.iter()) {
            for k in 0..6 {
                let d = a[k] - b[k];
                diff_sq += d * d;
                ref_sq += a[k] * a[k];
            }
        }
        let rel = (diff_sq / ref_sq).sqrt();
        assert!(rel < 1e-4, "Eisenstat SSOR PCG mismatch vs Cholesky: rel={rel:.3e}");
    }

    // Verifies 2-level HBA converges across multiple windows and reduces drifted corridor cost.
    #[test]
    fn hba_reduces_drift() {
        let (x_min, x_max, y_min, y_max, z_floor, z_ceil) = (-1.5, 10.5, -2.0, 2.0, 0.0, 2.6);
        let n = 28usize;
        let mut true_poses = Vec::with_capacity(n);
        let mut drifted_kfs = Vec::with_capacity(n);
        let mut clouds_local = Vec::with_capacity(n);
        for i in 0..n {
            let frac = (i as f64) / ((n - 1) as f64);
            let x = if i < n / 2 {
                (i as f64) * 0.65
            } else {
                ((n - 1 - i) as f64) * 0.65
            };
            let yaw = if i < n / 2 { 0.0 } else { std::f64::consts::PI };
            let tp = pose_with_rpy(
                LtMapOptPose {
                    x,
                    y: 0.0,
                    z: 0.5,
                    ..Default::default()
                },
                0.0,
                0.0,
                yaw,
            );
            true_poses.push(tp);
            clouds_local.push(sample_hall_cloud(
                tp, i, x_min, x_max, y_min, y_max, z_floor, z_ceil, &[],
            ));
            let drifted = pose_with_rpy(
                LtMapOptPose {
                    x: tp.x + 0.06 * frac,
                    y: tp.y - 0.04 * frac,
                    z: tp.z + 0.08 * frac,
                    ..Default::default()
                },
                0.0,
                0.0,
                yaw + 0.02 * frac,
            );
            drifted_kfs.push(Keyframe {
                patch_name: format!("{i}.pcd"),
                pose: drifted,
            });
        }
        let mut cfg = HbaConfig::default();
        cfg.window_size = 7;
        cfg.fine_polish_iterations = 4;
        let (opt_kfs, rep) = run_hba(&drifted_kfs, &clouds_local, &cfg).expect("run HBA");
        assert!(rep.converged, "expected HBA convergence");
        assert!(rep.voxel_count >= 10);
        assert!(
            rep.final_plane_cost < rep.initial_plane_cost * 0.35,
            "expected HBA cost drop: {:.2} -> {:.2}",
            rep.initial_plane_cost,
            rep.final_plane_cost
        );
        let end_z_err = (opt_kfs[n - 1].pose.z - true_poses[n - 1].z).abs();
        assert!(end_z_err < 0.02, "expected HBA to close Z drift, got {end_z_err:.4} m");
        assert!(hba_passes_safety_gate(&drifted_kfs, &opt_kfs, &[], &rep).is_ok());
    }

    // Safety gate must reject unconstrained stair/open-loop warps and reopened loop edges.
    #[test]
    fn hba_gate_rejects_warp() {
        let kfs: Vec<Keyframe> = (0..10)
            .map(|i| Keyframe {
                patch_name: format!("{i}.pcd"),
                pose: LtMapOptPose {
                    x: i as f64 * 0.5,
                    ..Default::default()
                },
            })
            .collect();
        let good_rep = LidarBaReport {
            converged: true,
            iterations: 4,
            initial_plane_cost: 10.0,
            final_plane_cost: 5.0,
            voxel_count: 50,
            ground_voxel_count: 20,
            mean_plane_rmse_before_m: 0.04,
            mean_plane_rmse_after_m: 0.02,
        };
        assert!(hba_passes_safety_gate(&kfs, &kfs, &[], &good_rep).is_ok());

        // Single-step odometry tear > 0.15 m.
        let mut torn = kfs.clone();
        torn[5].pose.z += 0.25;
        assert_eq!(
            hba_passes_safety_gate(&kfs, &torn, &[], &good_rep),
            Err("odom_strain_exceeded")
        );

        // Verified loop closure reopened beyond tolerance.
        let loop_edge = LtMapOptEdge {
            from_index: 0,
            to_index: 9,
            pose_from_to: between_poses(kfs[0].pose, kfs[9].pose),
            ..Default::default()
        };
        let mut warped = kfs.clone();
        for (i, kf) in warped.iter_mut().enumerate() {
            kf.pose.z += 0.04 * i as f64; // smooth 4 cm/step (<15cm), 36 cm total loop tear
        }
        assert_eq!(
            hba_passes_safety_gate(&kfs, &warped, &[loop_edge], &good_rep),
            Err("loop_residual_regressed")
        );

        // Pre-set cancel flag aborts HBA immediately.
        let cancel = AtomicBool::new(true);
        let clouds = vec![vec![LtMapOptPoint::default(); 25]; kfs.len()];
        assert_eq!(
            run_hba_with_cancel(&kfs, &clouds, &HbaConfig::default(), Some(&cancel)).unwrap_err(),
            "cancelled"
        );
    }

    // Streaming HBA must read each patch once per solve and match in-memory HBA poses.
    #[test]
    fn streaming_hba_matches_in_memory() {
        use std::sync::atomic::AtomicUsize;

        let n = 24usize;
        let mut world_pts = Vec::new();
        for ix in -6..=18 {
            for iy in -4..=4 {
                world_pts.push([ix as f64 * 0.5, iy as f64 * 0.5, 0.0]);
            }
        }
        for ix in -6..=18 {
            for iz in 1..=5 {
                world_pts.push([ix as f64 * 0.5, 2.5, iz as f64 * 0.4]);
                world_pts.push([ix as f64 * 0.5, -2.5, iz as f64 * 0.4]);
            }
        }
        let mut kfs = Vec::with_capacity(n);
        let mut clouds = Vec::with_capacity(n);
        for i in 0..n {
            let true_pose = LtMapOptPose {
                x: i as f64 * 0.35,
                y: 0.0,
                z: 0.0,
                ..Default::default()
            };
            let inv = RigidTransform::from_pose(inverse_pose(true_pose));
            let local: Vec<LtMapOptPoint> = world_pts
                .iter()
                .map(|&p| {
                    let q = inv.apply(p[0], p[1], p[2]);
                    LtMapOptPoint {
                        x: q[0] as f32,
                        y: q[1] as f32,
                        z: q[2] as f32,
                        intensity: 1.0,
                    }
                })
                .collect();
            let pert = LtMapOptPose {
                x: true_pose.x,
                y: if i == 0 { 0.0 } else { 0.03 * ((i as f64) * 0.4).sin() },
                z: if i == 0 { 0.0 } else { 0.02 * ((i as f64) * 0.3).cos() },
                ..Default::default()
            };
            kfs.push(Keyframe {
                patch_name: format!("patch_{i:06}.pcd"),
                pose: pert,
            });
            clouds.push(local);
        }

        let cfg = HbaConfig {
            window_size: 8,
            ..HbaConfig::default()
        };
        let (mem_kfs, mem_rep) = run_hba_with_cancel(&kfs, &clouds, &cfg, None).unwrap();
        let reads = AtomicUsize::new(0);
        let (str_kfs, str_rep) = run_hba_streaming(
            &kfs,
            |idx| {
                reads.fetch_add(1, Ordering::Relaxed);
                Ok(clouds[idx].clone())
            },
            &cfg,
            None,
        )
        .unwrap();
        assert_eq!(reads.load(Ordering::Relaxed), n, "each patch must be read exactly once");
        assert_eq!(mem_kfs.len(), str_kfs.len());
        assert_eq!(mem_rep.converged, str_rep.converged);
        for (a, b) in mem_kfs.iter().zip(str_kfs.iter()) {
            let d = ((a.pose.x - b.pose.x).powi(2)
                + (a.pose.y - b.pose.y).powi(2)
                + (a.pose.z - b.pose.z).powi(2))
            .sqrt();
            assert!(d < 1e-4, "streaming vs in-memory pose drift {d:.6} m");
        }
    }

    // Online sliding-window BALM2 must sharpen planar corridor drift while holding pose 0 fixed.
    #[test]
    fn online_window_ba_sharpens_corridor() {
        let mut world_pts = Vec::new();
        for ix in 0..48 {
            let x = -1.0 + ix as f64 * 0.20;
            for iy in 0..10 {
                let y = -2.0 + iy as f64 * 0.45;
                world_pts.push([x, y, 0.0]);
            }
            for iz in 0..10 {
                let z = iz as f64 * 0.25;
                world_pts.push([x, -2.0, z]);
                world_pts.push([x, 2.0, z]);
            }
        }
        let n = 12usize;
        let mut truth = Vec::with_capacity(n);
        let mut drifted = Vec::with_capacity(n);
        let mut clouds = Vec::with_capacity(n);
        for i in 0..n {
            let tp = LtMapOptPose {
                x: i as f64 * 0.55,
                y: 0.0,
                z: 0.0,
                ..Default::default()
            };
            let inv = RigidTransform::from_pose(inverse_pose(tp));
            let local: Vec<LtMapOptPoint> = world_pts
                .iter()
                .map(|&p| {
                    let q = inv.apply(p[0], p[1], p[2]);
                    LtMapOptPoint {
                        x: q[0] as f32,
                        y: q[1] as f32,
                        z: q[2] as f32,
                        intensity: 1.0,
                    }
                })
                .collect();
            let frac = (i as f64) / ((n - 1) as f64);
            let dp = LtMapOptPose {
                x: tp.x,
                y: 0.05 * frac,
                z: -0.04 * frac,
                ..Default::default()
            };
            truth.push(tp);
            drifted.push(dp);
            clouds.push(local);
        }

        let cfg = OnlineWindowBaConfig {
            max_wall_time_s: 2.0, // generous for unoptimized debug test binary
            ..OnlineWindowBaConfig::default()
        };
        let (opt, rep) = run_sliding_window_ba(&drifted, &clouds, &cfg)
            .expect("online sliding-window BA should sharpen drifted corridor");
        assert!(rep.final_plane_cost < rep.initial_plane_cost * 0.5);
        assert!(
            ((opt[0].x - drifted[0].x).hypot(opt[0].y - drifted[0].y) + (opt[0].z - drifted[0].z).abs())
                < 1e-9,
            "window anchor pose 0 must remain fixed"
        );
        let err_before = ((drifted[n - 1].y - truth[n - 1].y).powi(2)
            + (drifted[n - 1].z - truth[n - 1].z).powi(2))
        .sqrt();
        let err_after = ((opt[n - 1].y - truth[n - 1].y).powi(2)
            + (opt[n - 1].z - truth[n - 1].z).powi(2))
        .sqrt();
        assert!(
            err_after < err_before * 0.45,
            "online window BA did not reduce corridor drift: before={err_before:.4} after={err_after:.4}"
        );
    }
}
