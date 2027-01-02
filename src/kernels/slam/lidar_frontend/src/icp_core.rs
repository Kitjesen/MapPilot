//! Flat KD-tree nearest-neighbor lookup, probabilistic plane normal &
//! covariance estimation, and bounded planar Gauss-Newton ICP refinement.

use std::cmp::Ordering;
use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering as AtomicOrdering};
use std::sync::Mutex;

#[cfg(test)]
thread_local! {
    static LAST_SEED_OFFSETS_EVALUATED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

use crate::math::{
    add3, cross3, dot3, is_finite3, mat3_mul, mat3_vec, norm3, norm_sq3, scale3, solve_spd_3x3,
    sym_eigen, sym_eigen_3x3,
};

const MIN_GICP_POINTS: usize = 20;
/// Sentinel large covariance trace returned for geometrically degenerate alignments
/// (e.g. flat ground or featureless corridor where `lambda_min(H_pos) / lambda_max(H_pos) < 1e-4`).
pub const DEGENERATE_POS_COV_TRACE: f64 = 1.0e6;
const MIN_POS_HESSIAN_COND_RATIO: f64 = 1.0e-4;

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
// 1. Probabilistic Plane Fitting
// ============================================================================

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
        let (evals, evecs) = sym_eigen_3x3(&scatter)?;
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

// ============================================================================
// 2. Flat Immutable 3D KD-Tree & Relocalization Planar ICP
// ============================================================================

#[derive(Clone, Copy)]
struct IndexedPoint {
    x: f32,
    y: f32,
    z: f32,
    index: u32,
}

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

    /// Deterministic k-nearest neighbor lookup within `max_distance_sq` (no heap allocation).
    pub(crate) fn k_nearest_within<const K: usize>(
        &self,
        qx_f: f32,
        qy_f: f32,
        qz_f: f32,
        max_distance_sq: f64,
    ) -> ([usize; K], usize) {
        let mut out_idx = [0usize; K];
        if K == 0
            || self.nodes.is_empty()
            || !(max_distance_sq >= 0.0)
            || !qx_f.is_finite()
            || !qy_f.is_finite()
            || !qz_f.is_finite()
        {
            return (out_idx, 0);
        }
        let qx = qx_f as f64;
        let qy = qy_f as f64;
        let qz = qz_f as f64;
        let q = [qx, qy, qz];

        let mut best_d2 = [f64::INFINITY; K];
        let mut count = 0usize;
        let mut worst_d2 = max_distance_sq;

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
                    if d2 > worst_d2 {
                        continue;
                    }
                    let p_idx = p.index as usize;
                    if count < K {
                        let mut pos = count;
                        while pos > 0
                            && (d2 < best_d2[pos - 1]
                                || (d2 == best_d2[pos - 1] && p_idx < out_idx[pos - 1]))
                        {
                            best_d2[pos] = best_d2[pos - 1];
                            out_idx[pos] = out_idx[pos - 1];
                            pos -= 1;
                        }
                        best_d2[pos] = d2;
                        out_idx[pos] = p_idx;
                        count += 1;
                        if count == K {
                            worst_d2 = best_d2[K - 1];
                        }
                    } else if d2 < best_d2[K - 1]
                        || (d2 == best_d2[K - 1] && p_idx < out_idx[K - 1])
                    {
                        let mut pos = K - 1;
                        while pos > 0
                            && (d2 < best_d2[pos - 1]
                                || (d2 == best_d2[pos - 1] && p_idx < out_idx[pos - 1]))
                        {
                            best_d2[pos] = best_d2[pos - 1];
                            out_idx[pos] = out_idx[pos - 1];
                            pos -= 1;
                        }
                        best_d2[pos] = d2;
                        out_idx[pos] = p_idx;
                        worst_d2 = best_d2[K - 1];
                    }
                }
                let mut has_next = false;
                while sp > 0 {
                    sp -= 1;
                    let f = stack[sp];
                    if f.min_d2 <= worst_d2 {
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
                if plane_d2 <= worst_d2 && sp < stack.len() {
                    stack[sp] = Frame {
                        node: far_child,
                        min_d2: plane_d2,
                    };
                    sp += 1;
                }
                curr = near_child as usize;
            }
        }
        (out_idx, count)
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

/// Compute translation covariance trace from a 6x6 point-to-plane Fisher/Hessian matrix
/// ordered `[rot(0..3), trans(3..6)]`, rejecting degenerate flat-ground/corridor geometry
/// where `lambda_min(H_pos) / lambda_max(H_pos) < 1e-4`.
pub fn pos_cov_trace_from_p2plane_hessian(
    hessian6: &[[f64; 6]; 6],
    residual_variance: f64,
    already_scaled: bool,
) -> f64 {
    let scale = if already_scaled {
        1.0
    } else if residual_variance.is_finite() && residual_variance > 0.0 {
        residual_variance
    } else {
        return -1.0;
    };

    let h_pos = [
        [hessian6[3][3], hessian6[3][4], hessian6[3][5]],
        [hessian6[4][3], hessian6[4][4], hessian6[4][5]],
        [hessian6[5][3], hessian6[5][4], hessian6[5][5]],
    ];
    let Some((ev_pos, _)) = sym_eigen(&h_pos) else {
        return DEGENERATE_POS_COV_TRACE;
    };
    if !ev_pos[0].is_finite()
        || !ev_pos[2].is_finite()
        || ev_pos[2] <= 0.0
        || ev_pos[0] <= 0.0
        || ev_pos[0] / ev_pos[2] < MIN_POS_HESSIAN_COND_RATIO
    {
        return DEGENERATE_POS_COV_TRACE;
    }

    // Marginalize observable rotational DoF via Schur complement `H_tt - H_tr H_rr^+ H_rt`
    // so roto-translational nullspaces (e.g. smooth cylinders) are also flagged degenerate
    // without falsely penalizing purely unobservable spin around a constrained point.
    let h_rr = [
        [hessian6[0][0], hessian6[0][1], hessian6[0][2]],
        [hessian6[1][0], hessian6[1][1], hessian6[1][2]],
        [hessian6[2][0], hessian6[2][1], hessian6[2][2]],
    ];
    let mut h_eff = h_pos;
    if let Some((ev_r, vec_r)) = sym_eigen(&h_rr) {
        let r_tol = ev_r[2].max(0.0) * 1.0e-9;
        let mut h_rr_pinv = [[0.0_f64; 3]; 3];
        for k in 0..3 {
            if ev_r[k] > r_tol && ev_r[k].is_finite() {
                let inv_ev = 1.0 / ev_r[k];
                for r in 0..3 {
                    for c in 0..3 {
                        h_rr_pinv[r][c] += vec_r[r][k] * vec_r[c][k] * inv_ev;
                    }
                }
            }
        }
        // tmp = H_tr * H_rr^+  (3x3),  H_eff = H_tt - tmp * H_rt
        let mut tmp = [[0.0_f64; 3]; 3];
        for r in 0..3 {
            for c in 0..3 {
                tmp[r][c] = hessian6[r + 3][0] * h_rr_pinv[0][c]
                    + hessian6[r + 3][1] * h_rr_pinv[1][c]
                    + hessian6[r + 3][2] * h_rr_pinv[2][c];
            }
        }
        for r in 0..3 {
            for c in 0..3 {
                h_eff[r][c] -= tmp[r][0] * hessian6[0][c + 3]
                    + tmp[r][1] * hessian6[1][c + 3]
                    + tmp[r][2] * hessian6[2][c + 3];
            }
        }
    }

    let Some((ev_eff, _)) = sym_eigen(&h_eff) else {
        return DEGENERATE_POS_COV_TRACE;
    };
    if !ev_eff[0].is_finite()
        || ev_eff[0] <= 0.0
        || ev_eff[0] / ev_pos[2] < MIN_POS_HESSIAN_COND_RATIO
    {
        return DEGENERATE_POS_COV_TRACE;
    }

    let trace = scale * (1.0 / ev_eff[0] + 1.0 / ev_eff[1] + 1.0 / ev_eff[2]);
    if trace.is_finite() && trace >= 0.0 {
        trace.min(DEGENERATE_POS_COV_TRACE)
    } else {
        DEGENERATE_POS_COV_TRACE
    }
}

/// Unpack a 21-element row-major upper-triangular 6x6 Fisher information matrix
/// (`[rot(0..3), trans(3..6)]`, already scaled by `1 / sigma^2`) and compute `pos_cov_trace`.
pub fn pos_cov_trace_from_information_upper(info_upper: &[f64; 21], inliers: usize) -> f64 {
    if inliers < 6 {
        return -1.0;
    }
    let mut info = [[0.0_f64; 6]; 6];
    let mut k = 0usize;
    for r in 0..6 {
        for c in r..6 {
            let v = info_upper[k];
            if !v.is_finite() {
                return DEGENERATE_POS_COV_TRACE;
            }
            info[r][c] = v;
            info[c][r] = v;
            k += 1;
        }
    }
    pos_cov_trace_from_p2plane_hessian(&info, 1.0, true)
}

fn estimate_target_normal_knn(
    tree: &FlatKdTree,
    target_xyz: &[f32],
    tgt_idx: usize,
) -> Option<[f64; 3]> {
    let base = tgt_idx * 3;
    if base + 2 >= target_xyz.len() {
        return None;
    }
    let (nbrs, n_found) = tree.k_nearest_within::<8>(
        target_xyz[base],
        target_xyz[base + 1],
        target_xyz[base + 2],
        1.0,
    );
    if n_found < 4 {
        return None;
    }
    let inv_n = 1.0 / (n_found as f64);
    let mut mean = [0.0_f64; 3];
    for &idx in &nbrs[..n_found] {
        let b = idx * 3;
        mean[0] += target_xyz[b] as f64;
        mean[1] += target_xyz[b + 1] as f64;
        mean[2] += target_xyz[b + 2] as f64;
    }
    mean = scale3(mean, inv_n);
    let mut scatter = [[0.0_f64; 3]; 3];
    for &idx in &nbrs[..n_found] {
        let b = idx * 3;
        let dx = target_xyz[b] as f64 - mean[0];
        let dy = target_xyz[b + 1] as f64 - mean[1];
        let dz = target_xyz[b + 2] as f64 - mean[2];
        scatter[0][0] += dx * dx;
        scatter[0][1] += dx * dy;
        scatter[0][2] += dx * dz;
        scatter[1][1] += dy * dy;
        scatter[1][2] += dy * dz;
        scatter[2][2] += dz * dz;
    }
    scatter[1][0] = scatter[0][1];
    scatter[2][0] = scatter[0][2];
    scatter[2][1] = scatter[1][2];
    let (evals, evecs) = sym_eigen(&scatter)?;
    // Reject coincident or 1D collinear neighborhoods; allow flat planes (`evals[0] == 0`).
    if !evals[2].is_finite() || evals[2] <= 1.0e-12 || evals[1] <= 1.0e-6 * evals[2] {
        return None;
    }
    Some([evecs[0][0], evecs[1][0], evecs[2][0]])
}

fn compute_fixed_transform_covariance(
    eval: &CorrespondenceEval,
    tree: &FlatKdTree,
    target_xyz: &[f32],
    target_normals: Option<&[[f32; 3]]>,
) -> f64 {
    if eval.inliers < 6 || eval.matches.is_empty() {
        return -1.0;
    }
    // Center the point-to-plane Jacobian at the matched scan centroid so translation
    // covariance stays invariant under large map offsets.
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

    // When precomputed surface normals are absent, stride k-NN PCA estimation to <= 512
    // samples and scale the Fisher sum back to full match count.
    let stride = if target_normals.is_some() || eval.matches.len() <= 512 {
        1usize
    } else {
        eval.matches.len() / 512
    };

    let mut hessian = [[0.0_f64; 6]; 6];
    let mut p2plane_sq_err = 0.0_f64;
    let mut valid_normals = 0usize;
    let mut sampled_count = 0usize;

    for (idx, m) in eval.matches.iter().enumerate() {
        if stride > 1 && (idx % stride) != 0 {
            continue;
        }
        sampled_count += 1;
        let t_idx = m.target_index as usize;
        let normal = match target_normals {
            Some(normals) => {
                let Some(&nf) = normals.get(t_idx) else {
                    continue;
                };
                let n = [nf[0] as f64, nf[1] as f64, nf[2] as f64];
                let n2 = norm_sq3(n);
                if !n2.is_finite() || n2 < 0.25 {
                    continue;
                }
                scale3(n, 1.0 / n2.sqrt())
            }
            None => match estimate_target_normal_knn(tree, target_xyz, t_idx) {
                Some(n) => n,
                None => continue,
            },
        };

        let qc = [
            m.query[0] as f64 - cx,
            m.query[1] as f64 - cy,
            m.query[2] as f64 - cz,
        ];
        let qxn = cross3(qc, normal);
        let j = [qxn[0], qxn[1], qxn[2], normal[0], normal[1], normal[2]];
        for r in 0..6 {
            for c in r..6 {
                hessian[r][c] += j[r] * j[c];
            }
        }
        let t_base = t_idx * 3;
        if t_base + 2 < target_xyz.len() {
            let diff = [
                m.query[0] as f64 - target_xyz[t_base] as f64,
                m.query[1] as f64 - target_xyz[t_base + 1] as f64,
                m.query[2] as f64 - target_xyz[t_base + 2] as f64,
            ];
            let p2p_res = dot3(diff, normal);
            p2plane_sq_err += p2p_res * p2p_res;
        }
        valid_normals += 1;
    }

    if valid_normals < 6 {
        return DEGENERATE_POS_COV_TRACE;
    }

    let sample_scale = if stride > 1 && sampled_count > 0 {
        (eval.matches.len() as f64) / (sampled_count as f64)
    } else {
        1.0
    };
    for r in 0..6 {
        for c in r..6 {
            hessian[r][c] *= sample_scale;
            hessian[c][r] = hessian[r][c];
        }
    }

    let eff_n = ((valid_normals as f64) * sample_scale).round() as i64;
    let dof = (eff_n - 6).max(1) as f64;
    let residual_variance = ((p2plane_sq_err * sample_scale) / dof).max(1.0e-6);
    pos_cov_trace_from_p2plane_hessian(&hessian, residual_variance, false)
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
    evaluate_fixed_transform_with_normals(
        tree,
        source_xyz,
        source_count,
        target_xyz,
        target_count,
        None,
        source_to_target_col_major,
        max_correspondence_distance_m,
        target_min_bound,
        target_max_bound,
        compute_covariance,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn evaluate_fixed_transform_with_normals(
    tree: &FlatKdTree,
    source_xyz: &[f32],
    source_count: usize,
    target_xyz: &[f32],
    target_count: usize,
    target_normals: Option<&[[f32; 3]]>,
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
        compute_fixed_transform_covariance(&eval, tree, target_xyz, target_normals)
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
    align_planar_with_normals(
        tree,
        source_xyz,
        source_count,
        target_xyz,
        target_count,
        None,
        guess_col_major,
        target_min_bound,
        target_max_bound,
        cfg,
    )
}

#[allow(clippy::too_many_arguments)]
fn align_planar_with_normals(
    tree: &FlatKdTree,
    source_xyz: &[f32],
    source_count: usize,
    target_xyz: &[f32],
    target_count: usize,
    target_normals: Option<&[[f32; 3]]>,
    guess_col_major: &[f32; 16],
    target_min_bound: [f32; 3],
    target_max_bound: [f32; 3],
    cfg: &LtSlamIcpPlanarConfig,
) -> Result<LtSlamIcpPlanarResult, &'static str> {
    align_planar_detailed(
        tree,
        source_xyz,
        source_count,
        target_xyz,
        target_count,
        target_normals,
        guess_col_major,
        target_min_bound,
        target_max_bound,
        cfg,
    )
    .map(|(out, _, _)| out)
}

#[allow(clippy::too_many_arguments)]
fn align_planar_detailed(
    tree: &FlatKdTree,
    source_xyz: &[f32],
    source_count: usize,
    target_xyz: &[f32],
    target_count: usize,
    target_normals: Option<&[[f32; 3]]>,
    guess_col_major: &[f32; 16],
    target_min_bound: [f32; 3],
    target_max_bound: [f32; 3],
    cfg: &LtSlamIcpPlanarConfig,
) -> Result<(LtSlamIcpPlanarResult, bool, bool), &'static str> {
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
        return Ok((out, false, false));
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
            out.pos_cov_trace =
                compute_fixed_transform_covariance(&seed_eval, tree, target_xyz, target_normals);
        }
        return Ok((out, false, false));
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
    let mut hit_bound = false;
    let mut stopped_early = false;
    let mut last_step_small = false;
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
        let yaw_observable = yaw_variance.is_finite()
            && yaw_variance >= 0.0
            && yaw_variance.sqrt() <= MAX_YAW_STDDEV_RAD;

        // When yaw is weakly observed on an unaligned coarse iteration (e.g. tight stairwells
        // with large iter-0 residual variance), freeze only the yaw step so translation still
        // converges cleanly and yaw can unlock on subsequent iterations.
        let mut delta = [0.0_f64; 4];
        let mut solved_4dof = false;
        if yaw_observable {
            if let Some((evals, evecs)) = sym_eigen(&hessian) {
                let min_ev = evals[0];
                let max_ev = evals[3];
                if min_ev.is_finite()
                    && max_ev.is_finite()
                    && min_ev > 0.0
                    && max_ev > 0.0
                    && min_ev / max_ev >= 1.0e-9
                {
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
                    solved_4dof = true;
                }
            }
        }
        if !solved_4dof {
            let Some(dt) = solve_spd_3x3(&trans_hess, [gradient[1], gradient[2], gradient[3]])
            else {
                break;
            };
            delta = [0.0, dt[0], dt[1], dt[2]];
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

        // Stop before another full-scan KD-tree pass once the pose increment is sub-0.1 mm / 0.1 mrad.
        let tail_norm = (delta[1] * delta[1] + delta[2] * delta[2] + delta[3] * delta[3]).sqrt();
        if delta[0].abs() < 1.0e-4 && tail_norm < 1.0e-4 {
            stopped_early = true;
            break;
        }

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

        if !col_major_is_finite(&candidate) {
            break;
        }
        if (total_dx * total_dx + total_dy * total_dy).sqrt() > cfg.max_xy_m
            || total_dz.abs() > cfg.max_z_m
            || corr_yaw > cfg.max_yaw_rad
        {
            hit_bound = true;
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
            last_step_small = delta[0].abs() < 5.0e-4 && tail_norm < 1.0e-3;
        } else {
            stopped_early = true;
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
        compute_fixed_transform_covariance(final_eval, tree, target_xyz, target_normals)
    } else {
        -1.0
    };
    let settled = !hit_bound && (stopped_early || last_step_small);
    Ok((out, hit_bound, settled))
}

#[derive(Clone, Copy)]
struct SeedOutcome {
    fine_ok: bool,
    hit_bound: bool,
    fine_settled: bool,
    res: LtSlamIcpPlanarResult,
    support_ratio: f64,
    overlap_ratio: f64,
}

impl Default for SeedOutcome {
    fn default() -> Self {
        Self {
            fine_ok: false,
            hit_bound: false,
            fine_settled: false,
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
    verify_seed_planar_with_normals(
        tree,
        source_xyz,
        source_count,
        target_xyz,
        target_count,
        None,
        guess_col_major,
        target_min_bound,
        target_max_bound,
        cfg,
        is_cancelled,
    )
}

/// Bounded planar seed verification using precomputed target surface normals for exact
/// point-to-plane Fisher degeneracy covariance (`pos_cov_trace`).
#[allow(clippy::too_many_arguments)]
pub fn verify_seed_planar_with_normals<F>(
    tree: &FlatKdTree,
    source_xyz: &[f32],
    source_count: usize,
    target_xyz: &[f32],
    target_count: usize,
    target_normals: Option<&[[f32; 3]]>,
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
        let (coarse, coarse_hit_bound, _) = align_planar_detailed(
            tree,
            source_xyz,
            source_count,
            target_xyz,
            target_count,
            target_normals,
            &seed,
            target_min_bound,
            target_max_bound,
            &coarse_cfg,
        )
        .unwrap_or((LtSlamIcpPlanarResult::default(), false, false));
        if is_cancelled() {
            return SeedOutcome::default();
        }
        let (fine_ok, final_res, fine_hit_bound, fine_settled) = if coarse.ok != 0 {
            let (fine, f_hit, f_settled) = align_planar_detailed(
                tree,
                source_xyz,
                source_count,
                target_xyz,
                target_count,
                target_normals,
                &coarse.transform_col_major,
                target_min_bound,
                target_max_bound,
                &fine_cfg,
            )
            .unwrap_or((LtSlamIcpPlanarResult::default(), false, false));
            (fine.ok != 0, fine, f_hit, f_settled)
        } else {
            (false, coarse, false, false)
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
            hit_bound: coarse_hit_bound || fine_hit_bound,
            fine_settled,
            res: final_res,
            support_ratio,
            overlap_ratio,
        }
    };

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

    let pose_delta_from_guess = |mat: &[f32; 16]| -> (f64, f64, f64) {
        let dx = mat[12] - guess_col_major[12];
        let dy = mat[13] - guess_col_major[13];
        let dz = mat[14] - guess_col_major[14];
        let r00 = mat[0] * guess_col_major[0]
            + mat[4] * guess_col_major[4]
            + mat[8] * guess_col_major[8];
        let r10 = mat[1] * guess_col_major[0]
            + mat[5] * guess_col_major[4]
            + mat[9] * guess_col_major[8];
        let xy_norm = ((dx * dx + dy * dy).sqrt()) as f64;
        let z_abs = (dz.abs()) as f64;
        let yaw = (r10.atan2(r00).abs()) as f64;
        (xy_norm, z_abs, yaw)
    };

    let within_capture_range = |mat: &[f32; 16]| -> bool {
        let (xy_norm, z_abs, yaw) = pose_delta_from_guess(mat);
        xy_norm <= cfg.max_xy_m && z_abs <= cfg.max_z_m && yaw <= cfg.max_yaw_rad
    };

    let is_non_degenerate = |o: &SeedOutcome| -> bool {
        o.res.pos_cov_trace.is_finite()
            && o.res.pos_cov_trace >= 0.0
            && o.res.pos_cov_trace < DEGENERATE_POS_COV_TRACE * 0.5
    };

    if is_cancelled() {
        out.status = LT_SLAM_SEED_CANCELLED;
        return Ok(out);
    }

    // Evaluate offset[0] = [0, 0, 0] first; when the seed already converges cleanly
    // within offset[0]'s own basin (<= 0.30 m XY, <= yaw_step) and capture range,
    // skip offsets 1..6.
    let mut outcomes = [SeedOutcome::default(); 7];
    let offset0 = eval_offset(0);
    if is_cancelled() {
        out.status = LT_SLAM_SEED_CANCELLED;
        return Ok(out);
    }
    outcomes[0] = offset0;

    let (xy0, z0, yaw0) = pose_delta_from_guess(&offset0.res.transform_col_major);
    let yaw_basin = (yaw_step as f64).max(3.0_f64.to_radians());
    let offset0_in_basin = xy0 <= 0.30
        && yaw0 <= yaw_basin
        && xy0 <= cfg.max_xy_m
        && z0 <= cfg.max_z_m
        && yaw0 <= cfg.max_yaw_rad;
    let offset0_clear = offset0.fine_ok
        && !offset0.hit_bound
        && offset0.fine_settled
        && offset0.res.converged != 0
        && offset0.res.fitness_score.is_finite()
        && offset0.res.fitness_score >= 0.0
        && offset0.res.fitness_score <= cfg.max_seed_mse * 0.85
        && offset0.overlap_ratio >= cfg.min_overlap_ratio
        && is_non_degenerate(&offset0)
        && offset0_in_basin;
    if offset0_clear {
        #[cfg(test)]
        LAST_SEED_OFFSETS_EVALUATED.with(|c| c.set(1));
        fill_from(&mut out, &offset0);
        out.transform_col_major = offset0.res.transform_col_major;
        out.status = LT_SLAM_SEED_OK;
        return Ok(out);
    }

    let offset0_passes = offset0.fine_ok
        && offset0.res.converged != 0
        && offset0.res.fitness_score.is_finite()
        && offset0.res.fitness_score >= 0.0
        && offset0.res.fitness_score <= cfg.max_seed_mse
        && offset0.overlap_ratio >= cfg.min_overlap_ratio;
    let high_conf_mse = if offset0_passes {
        (cfg.max_seed_mse * 0.5).min(offset0.res.fitness_score * 0.25)
    } else {
        cfg.max_seed_mse * 0.5
    };
    let high_conf_overlap = (cfg.min_overlap_ratio + 0.08).min(0.95);
    let is_high_confidence = |o: &SeedOutcome| -> bool {
        o.fine_ok
            && !o.hit_bound
            && o.fine_settled
            && o.res.converged != 0
            && o.res.fitness_score.is_finite()
            && o.res.fitness_score >= 0.0
            && o.res.fitness_score <= high_conf_mse
            && o.overlap_ratio >= high_conf_overlap
            && is_non_degenerate(o)
            && within_capture_range(&o.res.transform_col_major)
    };

    #[cfg(test)]
    let eval_count = AtomicUsize::new(1);

    let workers = (offsets.len() - 1).min(cfg.num_threads.max(1) as usize);
    if workers <= 1 {
        for i in 1..offsets.len() {
            if is_cancelled() {
                out.status = LT_SLAM_SEED_CANCELLED;
                return Ok(out);
            }
            let outcome = eval_offset(i);
            #[cfg(test)]
            eval_count.fetch_add(1, AtomicOrdering::Relaxed);
            outcomes[i] = outcome;
            if is_high_confidence(&outcome) {
                break;
            }
        }
    } else {
        let slots: [Mutex<SeedOutcome>; 7] =
            std::array::from_fn(|_| Mutex::new(SeedOutcome::default()));
        let next = AtomicUsize::new(1);
        let early_stop = AtomicBool::new(false);
        std::thread::scope(|scope| {
            let run_worker = || {
                while !is_cancelled() && !early_stop.load(AtomicOrdering::Acquire) {
                    let i = next.fetch_add(1, AtomicOrdering::Relaxed);
                    if i >= offsets.len() {
                        break;
                    }
                    let outcome = eval_offset(i);
                    #[cfg(test)]
                    eval_count.fetch_add(1, AtomicOrdering::Relaxed);
                    let hit = is_high_confidence(&outcome);
                    if let Ok(mut guard) = slots[i].lock() {
                        *guard = outcome;
                    }
                    if hit {
                        early_stop.store(true, AtomicOrdering::Release);
                        break;
                    }
                }
            };
            for _ in 1..workers {
                scope.spawn(run_worker);
            }
            run_worker();
        });
        for i in 1..offsets.len() {
            if let Ok(guard) = slots[i].lock() {
                outcomes[i] = *guard;
            }
        }
    }
    #[cfg(test)]
    LAST_SEED_OFFSETS_EVALUATED.with(|c| c.set(eval_count.load(AtomicOrdering::Relaxed)));

    if is_cancelled() {
        out.status = LT_SLAM_SEED_CANCELLED;
        return Ok(out);
    }

    // Deterministic prefix bound: if any offset in 1..7 triggered high-confidence early
    // stop, all indices <= first_hi were guaranteed to finish regardless of worker count.
    let scan_end = (1..offsets.len())
        .find(|&i| is_high_confidence(&outcomes[i]))
        .map_or(offsets.len(), |i| i + 1);

    let corr_sq = cfg.correspondence_distance_m * cfg.correspondence_distance_m;
    let mut best_error = f64::INFINITY;
    let mut best_idx: Option<usize> = None;
    for (i, outcome) in outcomes[..scan_end].iter().enumerate() {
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

    let Some(idx) = best_idx else {
        fill_from(&mut out, &outcomes[outcomes.len() - 1]);
        out.status = LT_SLAM_SEED_QUALITY_REJECTED;
        return Ok(out);
    };

    let best = &outcomes[idx];
    fill_from(&mut out, best);
    out.transform_col_major = best.res.transform_col_major;

    // A better match outside the hint's capture range or pinned against the search bound
    // invalidates the hint rather than silently accepting a clamped/unconverged iterate.
    let (dxy, dz, dyaw) = pose_delta_from_guess(&best.res.transform_col_major);
    let in_range = dxy <= cfg.max_xy_m && dz <= cfg.max_z_m && dyaw <= cfg.max_yaw_rad;
    let pinned_at_bound = best.hit_bound
        || (!best.fine_settled
            && (dxy >= cfg.max_xy_m * 0.90
                || dz >= cfg.max_z_m * 0.90
                || dyaw >= cfg.max_yaw_rad * 0.90));
    out.status = if !in_range || pinned_at_bound {
        LT_SLAM_SEED_OUTSIDE_SEARCH
    } else if !best.fine_settled {
        LT_SLAM_SEED_QUALITY_REJECTED
    } else {
        LT_SLAM_SEED_OK
    };
    Ok(out)
}

// ============================================================================
// 3. Persistent Prepared Target Cloud & 6-DoF Point-to-Plane Registration
// ============================================================================

/// Deterministic voxel centroid downsampling on flat `[x, y, z, ...]` coordinates.
/// When `voxel_size_m <= 0.0`, copies finite points directly (capped to `max_points` when `> 0`).
pub fn voxel_downsample_xyz(
    points_xyz: &[f32],
    point_count: usize,
    voxel_size_m: f64,
    max_points: usize,
) -> Vec<f32> {
    let cap = point_count.min(points_xyz.len() / 3);
    if cap == 0 {
        return Vec::new();
    }
    if !voxel_size_m.is_finite() || voxel_size_m <= 0.0 {
        let mut finite = Vec::with_capacity(cap);
        for i in 0..cap {
            let (x, y, z) = (points_xyz[i * 3], points_xyz[i * 3 + 1], points_xyz[i * 3 + 2]);
            if x.is_finite() && y.is_finite() && z.is_finite() {
                finite.push([x, y, z]);
            }
        }
        let limit = if max_points > 0 { max_points } else { finite.len() };
        let stride = if finite.len() <= limit || limit == 0 {
            1
        } else {
            ((finite.len() as f64) / (limit as f64)).ceil() as usize
        };
        let mut out = Vec::with_capacity(finite.len().min(limit) * 3);
        let mut idx = 0usize;
        while idx < finite.len() && (out.len() / 3) < limit {
            out.extend_from_slice(&finite[idx]);
            idx += stride;
        }
        return out;
    }

    #[derive(Clone, Copy, Default)]
    struct VoxelAccum {
        x: f64,
        y: f64,
        z: f64,
        count: u32,
    }

    let safe_res = voxel_size_m.max(1.0e-6);
    let inv_res = 1.0 / safe_res;
    let init_cap = if max_points > 0 {
        (cap / 2).min(max_points.saturating_mul(2).max(64)).max(64)
    } else {
        (cap / 2).max(64)
    };
    let mut voxel_ids: HashMap<(i32, i32, i32), u32> = HashMap::with_capacity(init_cap);
    let mut accums: Vec<VoxelAccum> = Vec::with_capacity(init_cap);
    let mut ordered: Vec<((i32, i32, i32), u32)> = Vec::with_capacity(init_cap);

    for i in 0..cap {
        let (x, y, z) = (points_xyz[i * 3], points_xyz[i * 3 + 1], points_xyz[i * 3 + 2]);
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            continue;
        }
        let key = (
            ((x as f64) * inv_res).floor() as i32,
            ((y as f64) * inv_res).floor() as i32,
            ((z as f64) * inv_res).floor() as i32,
        );
        let slot = match voxel_ids.entry(key) {
            std::collections::hash_map::Entry::Occupied(e) => *e.get() as usize,
            std::collections::hash_map::Entry::Vacant(e) => {
                let id = accums.len() as u32;
                e.insert(id);
                accums.push(VoxelAccum::default());
                ordered.push((key, id));
                id as usize
            }
        };
        let acc = &mut accums[slot];
        acc.x += x as f64;
        acc.y += y as f64;
        acc.z += z as f64;
        acc.count += 1;
    }

    ordered.sort_unstable_by(|a, b| a.0.cmp(&b.0));

    let limit = if max_points > 0 { max_points } else { ordered.len() };
    let stride = if ordered.len() <= limit || limit == 0 {
        1
    } else {
        ((ordered.len() as f64) / (limit as f64)).ceil() as usize
    };
    let mut out = Vec::with_capacity(ordered.len().min(limit) * 3);
    let mut idx = 0usize;
    while idx < ordered.len() && (out.len() / 3) < limit {
        let acc = accums[ordered[idx].1 as usize];
        let inv_n = 1.0 / (acc.count as f64);
        out.push((acc.x * inv_n) as f32);
        out.push((acc.y * inv_n) as f32);
        out.push((acc.z * inv_n) as f32);
        idx += stride;
    }
    out
}

#[derive(Clone, Copy, Default)]
struct RadiusCellSlot {
    key: (i32, i32, i32),
    start: u32,
    end: u32,
}

struct VoxelRadiusGrid {
    inv_cell: f64,
    indices: Vec<u32>,
    slots: Vec<RadiusCellSlot>,
    mask: usize,
}

#[inline]
fn hash_radius_cell(key: (i32, i32, i32)) -> usize {
    let mut h = (key.0 as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
        ^ (key.1 as u64).wrapping_mul(0xBF58_476D_1CE4_E5B9)
        ^ (key.2 as u64).wrapping_mul(0x94D0_49BB_1331_11EB);
    h ^= h >> 30;
    h = h.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    h ^= h >> 27;
    h as usize
}

impl VoxelRadiusGrid {
    fn build(xyz: &[f32], count: usize, radius_m: f64) -> Option<Self> {
        if count == 0 || !radius_m.is_finite() || radius_m <= 0.0 {
            return None;
        }
        let inv_cell = 1.0 / (radius_m * (1.0 + 1.0e-6));
        const MAX_COORD: f64 = 1.0e8;
        let mut entries: Vec<((i32, i32, i32), u32)> = Vec::with_capacity(count);
        for i in 0..count {
            let cx = (xyz[i * 3] as f64) * inv_cell;
            let cy = (xyz[i * 3 + 1] as f64) * inv_cell;
            let cz = (xyz[i * 3 + 2] as f64) * inv_cell;
            if !cx.is_finite()
                || !cy.is_finite()
                || !cz.is_finite()
                || cx.abs() > MAX_COORD
                || cy.abs() > MAX_COORD
                || cz.abs() > MAX_COORD
            {
                return None;
            }
            entries.push(((cx.floor() as i32, cy.floor() as i32, cz.floor() as i32), i as u32));
        }
        if entries.is_empty() {
            return None;
        }
        entries.sort_unstable_by_key(|e| e.0);

        let mut unique_cells = 1usize;
        for w in entries.windows(2) {
            if w[0].0 != w[1].0 {
                unique_cells += 1;
            }
        }
        let cap = (unique_cells * 2).next_power_of_two().max(16);
        let mask = cap - 1;
        let mut slots = vec![RadiusCellSlot::default(); cap];
        let mut indices = Vec::with_capacity(entries.len());

        let mut run_start = 0usize;
        while run_start < entries.len() {
            let key = entries[run_start].0;
            let mut run_end = run_start + 1;
            while run_end < entries.len() && entries[run_end].0 == key {
                run_end += 1;
            }
            for e in &entries[run_start..run_end] {
                indices.push(e.1);
            }
            let mut pos = hash_radius_cell(key) & mask;
            while slots[pos].end != 0 {
                pos = (pos + 1) & mask;
            }
            slots[pos] = RadiusCellSlot {
                key,
                start: run_start as u32,
                end: run_end as u32,
            };
            run_start = run_end;
        }

        Some(Self {
            inv_cell,
            indices,
            slots,
            mask,
        })
    }

    #[inline]
    fn cell_slice(&self, key: (i32, i32, i32)) -> &[u32] {
        let mut pos = hash_radius_cell(key) & self.mask;
        loop {
            let slot = self.slots[pos];
            if slot.end == 0 {
                return &[];
            }
            if slot.key == key {
                return &self.indices[slot.start as usize..slot.end as usize];
            }
            pos = (pos + 1) & self.mask;
        }
    }

    fn radius_search(&self, xyz: &[f32], q: [f32; 3], radius_sq: f64, out: &mut Vec<usize>) {
        out.clear();
        let cx = ((q[0] as f64) * self.inv_cell).floor() as i32;
        let cy = ((q[1] as f64) * self.inv_cell).floor() as i32;
        let cz = ((q[2] as f64) * self.inv_cell).floor() as i32;
        let qx = q[0] as f64;
        let qy = q[1] as f64;
        let qz = q[2] as f64;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    for &idx in self.cell_slice((cx + dx, cy + dy, cz + dz)) {
                        let base = (idx as usize) * 3;
                        let ddx = (xyz[base] as f64) - qx;
                        let ddy = (xyz[base + 1] as f64) - qy;
                        let ddz = (xyz[base + 2] as f64) - qz;
                        if ddx * ddx + ddy * ddy + ddz * ddz <= radius_sq {
                            out.push(idx as usize);
                        }
                    }
                }
            }
        }
    }
}

fn pca_normal_from_neighbors(xyz: &[f32], neighbors: &[usize]) -> [f32; 3] {
    const MIN_NEIGHBORS: usize = 6;
    const MIN_MID_VAR: f64 = 1.0e-4;
    const MAX_SMALL_MID_RATIO: f64 = 0.20;
    const MIN_MID_LARGE_RATIO: f64 = 0.05;

    if neighbors.len() < MIN_NEIGHBORS {
        return [0.0; 3];
    }
    let inv_n = 1.0 / (neighbors.len() as f64);
    let mut centroid = [0.0_f64; 3];
    for &ni in neighbors {
        let b = ni * 3;
        centroid[0] += xyz[b] as f64;
        centroid[1] += xyz[b + 1] as f64;
        centroid[2] += xyz[b + 2] as f64;
    }
    centroid[0] *= inv_n;
    centroid[1] *= inv_n;
    centroid[2] *= inv_n;

    let mut cov = [[0.0_f64; 3]; 3];
    for &ni in neighbors {
        let b = ni * 3;
        let dx = (xyz[b] as f64) - centroid[0];
        let dy = (xyz[b + 1] as f64) - centroid[1];
        let dz = (xyz[b + 2] as f64) - centroid[2];
        cov[0][0] += dx * dx;
        cov[0][1] += dx * dy;
        cov[0][2] += dx * dz;
        cov[1][1] += dy * dy;
        cov[1][2] += dy * dz;
        cov[2][2] += dz * dz;
    }
    cov[0][0] *= inv_n;
    cov[0][1] *= inv_n;
    cov[0][2] *= inv_n;
    cov[1][1] *= inv_n;
    cov[1][2] *= inv_n;
    cov[2][2] *= inv_n;
    cov[1][0] = cov[0][1];
    cov[2][0] = cov[0][2];
    cov[2][1] = cov[1][2];

    let Some((evals, evecs)) = sym_eigen(&cov) else {
        return [0.0; 3];
    };
    let middle = evals[1];
    let largest = evals[2];
    if middle < MIN_MID_VAR
        || largest <= 1.0e-12
        || evals[0] / middle > MAX_SMALL_MID_RATIO
        || middle / largest < MIN_MID_LARGE_RATIO
    {
        return [0.0; 3];
    }
    [evecs[0][0] as f32, evecs[1][0] as f32, evecs[2][0] as f32]
}

fn compute_target_normals_parallel(
    xyz: &[f32],
    count: usize,
    grid: &VoxelRadiusGrid,
    radius_m: f64,
) -> Vec<[f32; 3]> {
    let mut normals = vec![[0.0_f32; 3]; count];
    let radius_sq = radius_m * radius_m;
    let threads = if count >= 2048 {
        std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .clamp(1, 6)
    } else {
        1
    };
    if threads <= 1 {
        let mut neighbors = Vec::with_capacity(64);
        for (i, dst) in normals.iter_mut().enumerate() {
            let q = [xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2]];
            grid.radius_search(xyz, q, radius_sq, &mut neighbors);
            *dst = pca_normal_from_neighbors(xyz, &neighbors);
        }
        return normals;
    }

    let chunk_size = count.div_ceil(threads);
    std::thread::scope(|s| {
        for (chunk_idx, out_chunk) in normals.chunks_mut(chunk_size).enumerate() {
            let start = chunk_idx * chunk_size;
            s.spawn(move || {
                let mut neighbors = Vec::with_capacity(64);
                for (offset, dst) in out_chunk.iter_mut().enumerate() {
                    let i = start + offset;
                    let q = [xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2]];
                    grid.radius_search(xyz, q, radius_sq, &mut neighbors);
                    *dst = pca_normal_from_neighbors(xyz, &neighbors);
                }
            });
        }
    });
    normals
}

/// Prebuilt voxelized target cloud owning flat XYZ coordinates, bounding box,
/// PCA surface normals, and a single shared `FlatKdTree` to eliminate per-query
/// KD-tree rebuilds across seed verification and 6-DoF point-to-plane ICP.
pub struct PreparedTargetCloud {
    xyz: Vec<f32>,
    count: usize,
    min_bound: [f32; 3],
    max_bound: [f32; 3],
    kd: FlatKdTree,
    normals: Vec<[f32; 3]>,
}

impl PreparedTargetCloud {
    /// Voxel-downsample `points_xyz` (when `voxel_size_m > 0.0`) and build one shared
    /// `FlatKdTree` plus PCA surface normals (in parallel for clouds >= 2048 points).
    pub fn build(
        points_xyz: &[f32],
        point_count: usize,
        voxel_size_m: f64,
        max_points: usize,
        normal_radius_m: f64,
    ) -> Self {
        let xyz = voxel_downsample_xyz(points_xyz, point_count, voxel_size_m, max_points);
        Self::from_flat_xyz(xyz, normal_radius_m)
    }

    /// Crop flat `[x, y, z, ...]` map coordinates to `center +/- half_extents` and build a
    /// compact local-tile `PreparedTargetCloud`.
    pub fn build_cropped(
        points_xyz: &[f32],
        point_count: usize,
        center: [f32; 3],
        half_extents: [f32; 3],
        voxel_size_m: f64,
        max_points: usize,
        normal_radius_m: f64,
    ) -> Self {
        let cap = point_count.min(points_xyz.len() / 3);
        if cap == 0
            || !center.iter().all(|v| v.is_finite())
            || !half_extents.iter().all(|v| v.is_finite() && *v > 0.0)
        {
            return Self::from_flat_xyz(Vec::new(), normal_radius_m);
        }
        let min_x = center[0] - half_extents[0];
        let max_x = center[0] + half_extents[0];
        let min_y = center[1] - half_extents[1];
        let max_y = center[1] + half_extents[1];
        let min_z = center[2] - half_extents[2];
        let max_z = center[2] + half_extents[2];

        let mut cropped = Vec::with_capacity(cap.min(65_536) * 3);
        for i in 0..cap {
            let x = points_xyz[i * 3];
            let y = points_xyz[i * 3 + 1];
            let z = points_xyz[i * 3 + 2];
            if x >= min_x && x <= max_x && y >= min_y && y <= max_y && z >= min_z && z <= max_z {
                cropped.push(x);
                cropped.push(y);
                cropped.push(z);
            }
        }
        let cropped_count = cropped.len() / 3;
        if cropped_count == 0 {
            return Self::from_flat_xyz(Vec::new(), normal_radius_m);
        }
        let vox = if voxel_size_m.is_finite() && voxel_size_m > 0.0 {
            voxel_size_m
        } else {
            0.0
        };
        let xyz = if vox <= 0.0 && (max_points == 0 || cropped_count <= max_points) {
            cropped
        } else {
            voxel_downsample_xyz(&cropped, cropped_count, vox, max_points)
        };
        Self::from_flat_xyz(xyz, normal_radius_m)
    }

    /// Crop `[x, y, z]` map points to `center +/- half_extents` and build a compact local-tile
    /// `PreparedTargetCloud` (e.g. `+/- [28, 28, 12] m` tile in `<20 ms` vs full-map build).
    pub fn from_xyz_cropped(
        points: &[[f32; 3]],
        center: [f32; 3],
        half_extents: [f32; 3],
        voxel_size_m: f32,
        max_points: usize,
    ) -> Self {
        let vox = if voxel_size_m.is_finite() && voxel_size_m > 0.0 {
            voxel_size_m as f64
        } else {
            0.0
        };
        let normal_radius_m = (vox * 5.0).max(0.50);
        if points.is_empty()
            || !center.iter().all(|v| v.is_finite())
            || !half_extents.iter().all(|v| v.is_finite() && *v > 0.0)
        {
            return Self::from_flat_xyz(Vec::new(), normal_radius_m);
        }
        let min_x = center[0] - half_extents[0];
        let max_x = center[0] + half_extents[0];
        let min_y = center[1] - half_extents[1];
        let max_y = center[1] + half_extents[1];
        let min_z = center[2] - half_extents[2];
        let max_z = center[2] + half_extents[2];

        let mut cropped = Vec::with_capacity(points.len().min(65_536) * 3);
        for p in points {
            let (x, y, z) = (p[0], p[1], p[2]);
            if x >= min_x && x <= max_x && y >= min_y && y <= max_y && z >= min_z && z <= max_z {
                cropped.push(x);
                cropped.push(y);
                cropped.push(z);
            }
        }
        let cropped_count = cropped.len() / 3;
        if cropped_count == 0 {
            return Self::from_flat_xyz(Vec::new(), normal_radius_m);
        }
        let xyz = if vox <= 0.0 && (max_points == 0 || cropped_count <= max_points) {
            cropped
        } else {
            voxel_downsample_xyz(&cropped, cropped_count, vox, max_points)
        };
        Self::from_flat_xyz(xyz, normal_radius_m)
    }

    /// Build a `PreparedTargetCloud` directly from an already-filtered/voxelized flat XYZ buffer.
    pub fn from_flat_xyz(xyz: Vec<f32>, normal_radius_m: f64) -> Self {
        let count = xyz.len() / 3;
        if count == 0 {
            return Self {
                xyz: Vec::new(),
                count: 0,
                min_bound: [0.0; 3],
                max_bound: [0.0; 3],
                kd: FlatKdTree::build(&[], 0),
                normals: Vec::new(),
            };
        }
        let mut min_bound = [f32::INFINITY; 3];
        let mut max_bound = [f32::NEG_INFINITY; 3];
        for i in 0..count {
            let (x, y, z) = (xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2]);
            if x.is_finite() && y.is_finite() && z.is_finite() {
                min_bound[0] = min_bound[0].min(x);
                min_bound[1] = min_bound[1].min(y);
                min_bound[2] = min_bound[2].min(z);
                max_bound[0] = max_bound[0].max(x);
                max_bound[1] = max_bound[1].max(y);
                max_bound[2] = max_bound[2].max(z);
            }
        }
        if !min_bound[0].is_finite() {
            min_bound = [0.0; 3];
            max_bound = [0.0; 3];
        }

        let eff_radius = if normal_radius_m.is_finite() && normal_radius_m > 0.0 {
            normal_radius_m.max(0.35)
        } else {
            0.50
        };
        let (kd, normals) = if let Some(grid) = VoxelRadiusGrid::build(&xyz, count, eff_radius) {
            if count >= 2048 {
                std::thread::scope(|s| {
                    let kd_h = s.spawn(|| FlatKdTree::build(&xyz, count));
                    let norms = compute_target_normals_parallel(&xyz, count, &grid, eff_radius);
                    (kd_h.join().expect("kd-tree builder panicked"), norms)
                })
            } else {
                let kd = FlatKdTree::build(&xyz, count);
                let norms = compute_target_normals_parallel(&xyz, count, &grid, eff_radius);
                (kd, norms)
            }
        } else {
            let kd = FlatKdTree::build(&xyz, count);
            let r2 = eff_radius * eff_radius;
            let mut norms = vec![[0.0_f32; 3]; count];
            for (i, dst) in norms.iter_mut().enumerate() {
                let (nbrs, n) = kd.k_nearest_within::<16>(
                    xyz[i * 3],
                    xyz[i * 3 + 1],
                    xyz[i * 3 + 2],
                    r2,
                );
                *dst = pca_normal_from_neighbors(&xyz, &nbrs[..n]);
            }
            (kd, norms)
        };

        Self {
            xyz,
            count,
            min_bound,
            max_bound,
            kd,
            normals,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    pub fn len(&self) -> usize {
        self.count
    }

    pub fn xyz(&self) -> &[f32] {
        &self.xyz
    }

    pub fn normals(&self) -> &[[f32; 3]] {
        &self.normals
    }

    pub fn kd_tree(&self) -> &FlatKdTree {
        &self.kd
    }

    pub fn bounds(&self) -> ([f32; 3], [f32; 3]) {
        (self.min_bound, self.max_bound)
    }
}

/// Zero-rebuild 7-offset bounded planar seed verification against a [`PreparedTargetCloud`].
pub fn verify_seed_planar_prepared<F>(
    target: &PreparedTargetCloud,
    source_xyz: &[f32],
    source_count: usize,
    guess_col_major: &[f32; 16],
    cfg: &LtSlamIcpSeedConfig,
    is_cancelled: &F,
) -> Result<LtSlamIcpSeedResult, &'static str>
where
    F: Fn() -> bool + Sync,
{
    verify_seed_planar_with_normals(
        &target.kd,
        source_xyz,
        source_count,
        &target.xyz,
        target.count,
        Some(&target.normals),
        guess_col_major,
        target.min_bound,
        target.max_bound,
        cfg,
        is_cancelled,
    )
}

/// Zero-rebuild fixed-transform correspondence and covariance evaluation against a
/// [`PreparedTargetCloud`].
pub fn evaluate_fixed_transform_prepared(
    target: &PreparedTargetCloud,
    source_xyz: &[f32],
    source_count: usize,
    source_to_target_col_major: &[f32; 16],
    max_correspondence_distance_m: f64,
    compute_covariance: bool,
) -> Result<LtSlamIcpEvalResult, &'static str> {
    evaluate_fixed_transform_with_normals(
        &target.kd,
        source_xyz,
        source_count,
        &target.xyz,
        target.count,
        Some(&target.normals),
        source_to_target_col_major,
        max_correspondence_distance_m,
        target.min_bound,
        target.max_bound,
        compute_covariance,
    )
}

/// Zero-rebuild gravity-preserving 4-DoF planar ICP against a [`PreparedTargetCloud`].
pub fn align_planar_prepared(
    target: &PreparedTargetCloud,
    source_xyz: &[f32],
    source_count: usize,
    guess_col_major: &[f32; 16],
    cfg: &LtSlamIcpPlanarConfig,
) -> Result<LtSlamIcpPlanarResult, &'static str> {
    align_planar_with_normals(
        &target.kd,
        source_xyz,
        source_count,
        &target.xyz,
        target.count,
        Some(&target.normals),
        guess_col_major,
        target.min_bound,
        target.max_bound,
        cfg,
    )
}

#[derive(Clone, Copy, Debug)]
pub struct LtSlamIcp6Config {
    pub max_correspondence_distance_m: f64,
    pub max_iterations: usize,
    pub huber_delta_m: f64,
    pub convergence_translation_m: f64,
    pub convergence_rotation_rad: f64,
    pub min_inliers: usize,
}

impl Default for LtSlamIcp6Config {
    fn default() -> Self {
        Self {
            max_correspondence_distance_m: 1.0,
            max_iterations: 20,
            huber_delta_m: 0.2,
            convergence_translation_m: 1.0e-4,
            convergence_rotation_rad: 1.0e-4,
            min_inliers: 20,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct LtSlamIcp6Result {
    pub ok: u8,
    pub converged: u8,
    pub transform_col_major: [f32; 16],
    pub iterations: usize,
    pub inliers: usize,
    pub inlier_ratio: f64,
    pub rmse_m: f64,
    pub information_upper: [f64; 21],
}

impl Default for LtSlamIcp6Result {
    fn default() -> Self {
        Self {
            ok: 0,
            converged: 0,
            transform_col_major: [
                1.0, 0.0, 0.0, 0.0, //
                0.0, 1.0, 0.0, 0.0, //
                0.0, 0.0, 1.0, 0.0, //
                0.0, 0.0, 0.0, 1.0,
            ],
            iterations: 0,
            inliers: 0,
            inlier_ratio: 0.0,
            rmse_m: -1.0,
            information_upper: [0.0; 21],
        }
    }
}

fn solve_spd_6x6(a: &[[f64; 6]; 6], b: &[f64; 6]) -> Option<[f64; 6]> {
    let mut l = [[0.0_f64; 6]; 6];
    for i in 0..6 {
        for j in 0..=i {
            let mut sum = a[i][j];
            for k in 0..j {
                sum -= l[i][k] * l[j][k];
            }
            if i == j {
                if !sum.is_finite() || sum <= 1.0e-18 {
                    return None;
                }
                l[i][j] = sum.sqrt();
            } else {
                l[i][j] = sum / l[j][j];
            }
        }
    }
    let mut y = [0.0_f64; 6];
    for i in 0..6 {
        let mut sum = b[i];
        for k in 0..i {
            sum -= l[i][k] * y[k];
        }
        y[i] = sum / l[i][i];
    }
    let mut x = [0.0_f64; 6];
    for i in (0..6).rev() {
        let mut sum = y[i];
        for k in (i + 1)..6 {
            sum -= l[k][i] * x[k];
        }
        x[i] = sum / l[i][i];
        if !x[i].is_finite() {
            return None;
        }
    }
    Some(x)
}

fn so3_exp(w: [f64; 3]) -> [[f64; 3]; 3] {
    let theta2 = w[0] * w[0] + w[1] * w[1] + w[2] * w[2];
    let (a, b) = if theta2 < 1.0e-12 {
        (1.0 - theta2 / 6.0, 0.5 - theta2 / 24.0)
    } else {
        let theta = theta2.sqrt();
        (theta.sin() / theta, (1.0 - theta.cos()) / theta2)
    };
    let wx = [[0.0, -w[2], w[1]], [w[2], 0.0, -w[0]], [-w[1], w[0], 0.0]];
    let wx2 = mat3_mul(&wx, &wx);
    let mut r = [[0.0; 3]; 3];
    for row in 0..3 {
        for col in 0..3 {
            let eye = if row == col { 1.0 } else { 0.0 };
            r[row][col] = eye + a * wx[row][col] + b * wx2[row][col];
        }
    }
    r
}

fn orthonormalize_rot3(r: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut c0 = [r[0][0], r[1][0], r[2][0]];
    let mut c1 = [r[0][1], r[1][1], r[2][1]];
    let n0 = norm3(c0);
    if !n0.is_finite() || n0 <= 1.0e-12 {
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    c0 = scale3(c0, 1.0 / n0);
    let d01 = dot3(c0, c1);
    c1 = [c1[0] - d01 * c0[0], c1[1] - d01 * c0[1], c1[2] - d01 * c0[2]];
    let n1 = norm3(c1);
    if !n1.is_finite() || n1 <= 1.0e-12 {
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    c1 = scale3(c1, 1.0 / n1);
    let c2 = cross3(c0, c1);
    [
        [c0[0], c1[0], c2[0]],
        [c0[1], c1[1], c2[1]],
        [c0[2], c1[2], c2[2]],
    ]
}

fn rt_to_col_major_f32(r: &[[f64; 3]; 3], t: [f64; 3]) -> [f32; 16] {
    let ro = orthonormalize_rot3(*r);
    [
        ro[0][0] as f32,
        ro[1][0] as f32,
        ro[2][0] as f32,
        0.0,
        ro[0][1] as f32,
        ro[1][1] as f32,
        ro[2][1] as f32,
        0.0,
        ro[0][2] as f32,
        ro[1][2] as f32,
        ro[2][2] as f32,
        0.0,
        t[0] as f32,
        t[1] as f32,
        t[2] as f32,
        1.0,
    ]
}

/// Huber-weighted 6-DoF SE(3) point-to-plane Levenberg-Marquardt registration directly
/// against a [`PreparedTargetCloud`], sharing the same `FlatKdTree` and normals used by
/// planar seed verification and covariance evaluation.
pub fn align_p2plane_6dof_prepared(
    target: &PreparedTargetCloud,
    source_xyz: &[f32],
    source_count: usize,
    guess_col_major: &[f32; 16],
    cfg: &LtSlamIcp6Config,
) -> LtSlamIcp6Result {
    let mut out = LtSlamIcp6Result {
        transform_col_major: *guess_col_major,
        ..Default::default()
    };
    let src_cap = source_count.min(source_xyz.len() / 3);
    if src_cap < cfg.min_inliers
        || target.count < cfg.min_inliers
        || target.kd.is_empty()
        || !col_major_is_finite(guess_col_major)
        || !cfg.max_correspondence_distance_m.is_finite()
        || cfg.max_correspondence_distance_m <= 0.0
        || cfg.max_iterations == 0
    {
        return out;
    }

    let mut finite_src = Vec::with_capacity(src_cap);
    for i in 0..src_cap {
        let p = [
            source_xyz[i * 3] as f64,
            source_xyz[i * 3 + 1] as f64,
            source_xyz[i * 3 + 2] as f64,
        ];
        if is_finite3(p) {
            finite_src.push(p);
        }
    }
    if finite_src.len() < cfg.min_inliers {
        return out;
    }

    let mut cur_r = orthonormalize_rot3([
        [
            guess_col_major[0] as f64,
            guess_col_major[4] as f64,
            guess_col_major[8] as f64,
        ],
        [
            guess_col_major[1] as f64,
            guess_col_major[5] as f64,
            guess_col_major[9] as f64,
        ],
        [
            guess_col_major[2] as f64,
            guess_col_major[6] as f64,
            guess_col_major[10] as f64,
        ],
    ]);
    let mut cur_t = [
        guess_col_major[12] as f64,
        guess_col_major[13] as f64,
        guess_col_major[14] as f64,
    ];
    let max_d2 = cfg.max_correspondence_distance_m * cfg.max_correspondence_distance_m;
    let huber = cfg.huber_delta_m.max(1.0e-4);

    let mut best_r = cur_r;
    let mut best_t = cur_t;
    let mut best_hessian = [[0.0_f64; 6]; 6];
    let mut best_inliers = 0usize;
    let mut best_rmse = -1.0_f64;
    let mut best_cost = f64::INFINITY;
    let mut prev_cost = f64::INFINITY;
    let mut lambda = 1.0e-4_f64;
    let mut aborted = false;

    for iter in 0..cfg.max_iterations {
        let mut h = [[0.0_f64; 6]; 6];
        let mut g = [0.0_f64; 6];
        let mut inliers = 0usize;
        let mut sq_sum = 0.0_f64;
        let mut huber_sum = 0.0_f64;

        for &p_src in &finite_src {
            let rp = mat3_vec(&cur_r, p_src);
            let q = [rp[0] + cur_t[0], rp[1] + cur_t[1], rp[2] + cur_t[2]];
            let Some((tgt_idx, _)) =
                target
                    .kd
                    .nearest_within(q[0] as f32, q[1] as f32, q[2] as f32, max_d2)
            else {
                continue;
            };
            let nf = target.normals[tgt_idx];
            let n_raw = [nf[0] as f64, nf[1] as f64, nf[2] as f64];
            let n2 = norm_sq3(n_raw);
            if !n2.is_finite() || n2 < 0.25 {
                continue;
            }
            let n = scale3(n_raw, 1.0 / n2.sqrt());
            let tb = tgt_idx * 3;
            let res = n[0] * (q[0] - target.xyz[tb] as f64)
                + n[1] * (q[1] - target.xyz[tb + 1] as f64)
                + n[2] * (q[2] - target.xyz[tb + 2] as f64);
            let abs_res = res.abs();
            let (w, loss) = if abs_res <= huber {
                (1.0, 0.5 * res * res)
            } else {
                (huber / abs_res, huber * (abs_res - 0.5 * huber))
            };
            // Perturb around cur_t so the Jacobian stays invariant to large map offsets.
            let rpxn = cross3(rp, n);
            let j = [rpxn[0], rpxn[1], rpxn[2], n[0], n[1], n[2]];
            for r in 0..6 {
                let wjr = w * j[r];
                g[r] += wjr * res;
                for c in r..6 {
                    h[r][c] += wjr * j[c];
                }
            }
            sq_sum += res * res;
            huber_sum += loss;
            inliers += 1;
        }
        for r in 0..6 {
            for c in (r + 1)..6 {
                h[c][r] = h[r][c];
            }
        }
        if inliers < cfg.min_inliers {
            if best_inliers < cfg.min_inliers {
                aborted = true;
            }
            break;
        }
        let cur_rmse = (sq_sum / (inliers as f64)).sqrt();
        let cur_cost = huber_sum / (inliers as f64);
        if cur_cost < best_cost {
            best_cost = cur_cost;
            best_r = cur_r;
            best_t = cur_t;
            best_hessian = h;
            best_inliers = inliers;
            best_rmse = cur_rmse;
        }
        if iter > 0 {
            if cur_cost < prev_cost {
                lambda = (lambda * 0.5).max(1.0e-6);
            } else {
                lambda = (lambda * 4.0).min(1.0e2);
            }
        }
        prev_cost = cur_cost;

        let mut damped = h;
        for k in 0..6 {
            damped[k][k] += lambda * h[k][k].max(1.0) + 1.0e-6;
        }
        let neg_g = [-g[0], -g[1], -g[2], -g[3], -g[4], -g[5]];
        let Some(delta) = solve_spd_6x6(&damped, &neg_g) else {
            if best_inliers < cfg.min_inliers {
                aborted = true;
            }
            break;
        };
        let dr = so3_exp([delta[0], delta[1], delta[2]]);
        cur_r = mat3_mul(&dr, &cur_r);
        cur_t = [cur_t[0] + delta[3], cur_t[1] + delta[4], cur_t[2] + delta[5]];
        out.iterations = iter + 1;

        let d_rot = (delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]).sqrt();
        let d_trans = (delta[3] * delta[3] + delta[4] * delta[4] + delta[5] * delta[5]).sqrt();
        if d_trans < cfg.convergence_translation_m && d_rot < cfg.convergence_rotation_rad {
            best_r = cur_r;
            best_t = cur_t;
            best_hessian = h;
            best_inliers = inliers;
            best_rmse = cur_rmse;
            out.converged = 1;
            break;
        }
    }

    if aborted || best_inliers < cfg.min_inliers {
        return out;
    }

    let sigma2 = (best_rmse * best_rmse).max(1.0e-6);
    let mut info_upper = [0.0_f64; 21];
    let mut k = 0usize;
    for r in 0..6 {
        for c in r..6 {
            info_upper[k] = best_hessian[r][c] / sigma2;
            k += 1;
        }
    }
    out.ok = 1;
    out.transform_col_major = rt_to_col_major_f32(&best_r, best_t);
    out.inliers = best_inliers;
    out.inlier_ratio = (best_inliers as f64) / (src_cap as f64);
    out.rmse_m = best_rmse;
    out.information_upper = info_upper;
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const IDENT: [f32; 16] = [
        1.0, 0.0, 0.0, 0.0, //
        0.0, 1.0, 0.0, 0.0, //
        0.0, 0.0, 1.0, 0.0, //
        0.0, 0.0, 0.0, 1.0,
    ];

    // Flat-ground-only alignment must report huge degenerate pos_cov_trace (not N * I_3),
    // while a 3-axis corner room yields small well-conditioned pos_cov_trace.
    #[test]
    fn flat_ground_degenerate_cov() {
        let mut ground = Vec::new();
        let mut normals = Vec::new();
        for ix in -12..=12 {
            for iy in -12..=12 {
                ground.extend_from_slice(&[ix as f32 * 0.2, iy as f32 * 0.2, 0.0]);
                normals.push([0.0_f32, 0.0, 1.0]);
            }
        }
        let n = ground.len() / 3;
        let tree = FlatKdTree::build(&ground, n);
        let bmin = [-2.5_f32, -2.5, -0.1];
        let bmax = [2.5_f32, 2.5, 0.1];

        let eval_knn = evaluate_fixed_transform(
            &tree, &ground, n, &ground, n, &IDENT, 0.25, bmin, bmax, true,
        )
        .unwrap();
        assert_eq!(eval_knn.converged, 1);
        assert!(
            eval_knn.pos_cov_trace >= 1.0e5,
            "flat ground kNN cov must be degenerate, got {}",
            eval_knn.pos_cov_trace
        );

        let eval_norm = evaluate_fixed_transform_with_normals(
            &tree,
            &ground,
            n,
            &ground,
            n,
            Some(&normals),
            &IDENT,
            0.25,
            bmin,
            bmax,
            true,
        )
        .unwrap();
        assert!(
            eval_norm.pos_cov_trace >= 1.0e5,
            "flat ground normal cov must be degenerate, got {}",
            eval_norm.pos_cov_trace
        );

        // Information matrix with only Z normal constraint must also flag degeneracy.
        let mut info_z = [0.0_f64; 21];
        info_z[20] = 1.0e5; // (5,5) = Z translation only
        assert!(pos_cov_trace_from_information_upper(&info_z, 200) >= 1.0e5);

        // 3-orthogonal-plane corner has full 3D normal rank -> small finite pos_cov_trace.
        let mut corner = Vec::new();
        let mut corner_n = Vec::new();
        for a in 0..15 {
            for b in 0..15 {
                let u = a as f32 * 0.2;
                let v = b as f32 * 0.2;
                corner.extend_from_slice(&[u, v, 0.0]);
                corner_n.push([0.0_f32, 0.0, 1.0]);
                corner.extend_from_slice(&[0.0, u, v]);
                corner_n.push([1.0_f32, 0.0, 0.0]);
                corner.extend_from_slice(&[u, 0.0, v]);
                corner_n.push([0.0_f32, 1.0, 0.0]);
            }
        }
        let cn = corner.len() / 3;
        let ctree = FlatKdTree::build(&corner, cn);
        let ceval = evaluate_fixed_transform_with_normals(
            &ctree,
            &corner,
            cn,
            &corner,
            cn,
            Some(&corner_n),
            &IDENT,
            0.25,
            [-0.1, -0.1, -0.1],
            [3.0, 3.0, 3.0],
            true,
        )
        .unwrap();
        assert!(
            ceval.pos_cov_trace > 0.0 && ceval.pos_cov_trace < 0.05,
            "well-constrained corner should have small pos_cov_trace, got {}",
            ceval.pos_cov_trace
        );
    }

    // Tight stairwell (~1.2 m diameter, sparse ~70-pt scan) with 0.25 m initial offset
    // yields iter-0 yaw_stddev > 1.5 deg (> MAX_YAW_STDDEV_RAD = 1 deg); align_planar must
    // gate only yaw on coarse iterations so XYZ converges cleanly instead of aborting at iter 0.
    #[test]
    fn stairwell_translation_converges() {
        // Dense target map surfaces (~4 cm) + stair treads so tangential grid snapping vanishes.
        let mut target = Vec::new();
        // Tight 1.2 m x 1.2 m stairwell: 4 walls + floor + ceiling + horizontal stair treads.
        for iz in 0..40 {
            let z = iz as f32 * 0.05;
            for k in -15..=15 {
                let s = k as f32 * 0.04;
                target.extend_from_slice(&[0.6, s, z]);
                target.extend_from_slice(&[-0.6, s, z]);
                target.extend_from_slice(&[s, 0.6, z]);
                target.extend_from_slice(&[s, -0.6, z]);
            }
        }
        for &z_plane in &[0.0_f32, 2.0_f32] {
            for ix in -14..=14 {
                for iy in -14..=14 {
                    target.extend_from_slice(&[ix as f32 * 0.04, iy as f32 * 0.04, z_plane]);
                }
            }
        }
        for step in 1..=6 {
            let z_tread = step as f32 * 0.25;
            let y_lo = -0.56 + (step as f32 - 1.0) * 0.18;
            for ix in -12..=12 {
                for iy in 0..5 {
                    target.extend_from_slice(&[
                        ix as f32 * 0.045,
                        y_lo + iy as f32 * 0.04,
                        z_tread,
                    ]);
                }
            }
        }
        let n_tgt = target.len() / 3;
        let tree = FlatKdTree::build(&target, n_tgt);
        let bmin = [-0.7_f32, -0.7, -0.1];
        let bmax = [0.7_f32, 0.7, 2.2];

        let tx = 0.25_f32;
        let ty = -0.22_f32;
        let tz = 0.08_f32;
        // Sparse ~50-point stairwell scan so iter-0 residual_variance / yaw_info > (1 deg)^2.
        let stride = (n_tgt / 50).max(1);
        let mut source = Vec::new();
        for (i, c) in target.chunks_exact(3).enumerate() {
            if i % stride != 0 {
                continue;
            }
            source.extend_from_slice(&[c[0] - tx, c[1] - ty, c[2] - tz]);
        }
        let n_src = source.len() / 3;
        assert!(n_src >= 35 && n_src <= 75, "unexpected sparse stairwell size {n_src}");

        // Verify iter-0 yaw stddev indeed exceeds 1 deg (old code aborted at iter 0 here).
        let mut eval0 = CorrespondenceEval::new();
        evaluate_correspondences(&source, n_src, n_tgt, &tree, &IDENT, 0.45, bmin, bmax, &mut eval0);
        let mut h_yy = 0.0_f64;
        let mut sq = 0.0_f64;
        for m in &eval0.matches {
            let sb = m.source_index as usize * 3;
            let tb = m.target_index as usize * 3;
            let rx = source[sb] as f64;
            let ry = source[sb + 1] as f64;
            h_yy += rx * rx + ry * ry;
            let dx = (target[tb] - m.query[0]) as f64;
            let dy = (target[tb + 1] - m.query[1]) as f64;
            let dz = (target[tb + 2] - m.query[2]) as f64;
            sq += dx * dx + dy * dy + dz * dz;
        }
        let iter0_yaw_std = ((sq / ((3 * eval0.inliers - 4).max(1) as f64)) / h_yy.max(1e-9)).sqrt();
        assert!(
            iter0_yaw_std > 1.0_f64.to_radians(),
            "test must trigger iter-0 yaw gating (> 1 deg), got {:.2} deg",
            iter0_yaw_std.to_degrees()
        );

        let cfg = LtSlamIcpPlanarConfig {
            max_correspondence_distance_m: 0.45,
            max_xy_m: 0.50,
            max_z_m: 0.30,
            max_yaw_rad: 0.25,
            max_iterations: 40,
            compute_covariance: 1,
            _pad: [0; 3],
        };
        let res = align_planar(&tree, &source, n_src, &target, n_tgt, &IDENT, bmin, bmax, &cfg)
            .unwrap();
        assert_eq!(res.ok, 1);
        assert!(
            res.iterations >= 3,
            "must not abort at iter 0, iters={}",
            res.iterations
        );
        let err = ((res.transform_col_major[12] - tx).powi(2)
            + (res.transform_col_major[13] - ty).powi(2)
            + (res.transform_col_major[14] - tz).powi(2))
        .sqrt();
        // Initial error is 0.34 m; verify translation converges to ~1 target grid step (0.04 m).
        assert!(
            err < 0.05,
            "stairwell translation failed to converge: err={err:.4} m (iters={})",
            res.iterations
        );
    }

    // PreparedTargetCloud must match verify_seed_planar accuracy without per-query KD-tree
    // rebuilds, and align_p2plane_6dof_prepared must recover 6-DoF pose + Fisher covariance.
    #[test]
    fn prepared_target_seed_and_6dof_parity() {
        let mut target = Vec::new();
        for a in 0..25 {
            for b in 0..25 {
                let u = a as f32 * 0.2;
                let v = b as f32 * 0.2;
                target.extend_from_slice(&[u, v, 0.0]);
                target.extend_from_slice(&[0.0, u, v * 0.6]);
                target.extend_from_slice(&[u, 0.0, v * 0.6]);
            }
        }
        let n_tgt = target.len() / 3;
        let prepared = PreparedTargetCloud::build(&target, n_tgt, 0.15, 50_000, 0.55);
        assert!(!prepared.is_empty());
        assert!(prepared.normals().iter().any(|n| n[0] * n[0] + n[1] * n[1] + n[2] * n[2] > 0.5));

        let legacy_tree = FlatKdTree::build(prepared.xyz(), prepared.len());
        let (bmin, bmax) = prepared.bounds();

        // Perturb seed by (+0.28 m, -0.22 m, +0.10 m, +6 deg yaw).
        let yaw_err = 6.0_f32.to_radians();
        let (sy, cy) = yaw_err.sin_cos();
        let guess: [f32; 16] = [
            cy, sy, 0.0, 0.0, //
            -sy, cy, 0.0, 0.0, //
            0.0, 0.0, 1.0, 0.0, //
            0.28, -0.22, 0.10, 1.0,
        ];
        let seed_cfg = LtSlamIcpSeedConfig {
            correspondence_distance_m: 0.30,
            coarse_distance_m: 1.0,
            max_seed_mse: 0.04,
            min_overlap_ratio: 0.45,
            max_xy_m: 0.75,
            max_z_m: 0.60,
            max_yaw_rad: 15.0_f64.to_radians(),
            coarse_max_iterations: 40,
            fine_max_iterations: 20,
            num_threads: 2,
            _pad: 0,
        };
        let never_cancel = || false;
        let leg = verify_seed_planar(
            &legacy_tree,
            prepared.xyz(),
            prepared.len(),
            prepared.xyz(),
            prepared.len(),
            &guess,
            bmin,
            bmax,
            &seed_cfg,
            &never_cancel,
        )
        .unwrap();
        let prep = verify_seed_planar_prepared(
            &prepared,
            prepared.xyz(),
            prepared.len(),
            &guess,
            &seed_cfg,
            &never_cancel,
        )
        .unwrap();
        assert_eq!(leg.status, LT_SLAM_SEED_OK);
        assert_eq!(prep.status, LT_SLAM_SEED_OK);
        for k in 0..16 {
            assert!(
                (leg.transform_col_major[k] - prep.transform_col_major[k]).abs() < 1.0e-5,
                "transform mismatch at [{k}]: leg={} prep={}",
                leg.transform_col_major[k],
                prep.transform_col_major[k]
            );
        }
        assert!((leg.fitness_score - prep.fitness_score).abs() < 1.0e-6);
        assert!(prep.pos_cov_trace > 0.0 && prep.pos_cov_trace < 0.05);

        // 6-DoF point-to-plane registration against the exact same PreparedTargetCloud.
        let cfg6 = LtSlamIcp6Config {
            max_correspondence_distance_m: 1.0,
            max_iterations: 30,
            huber_delta_m: 0.20,
            convergence_translation_m: 1.0e-3,
            convergence_rotation_rad: 1.0e-3,
            min_inliers: 20,
        };
        let r6 = align_p2plane_6dof_prepared(
            &prepared,
            prepared.xyz(),
            prepared.len(),
            &guess,
            &cfg6,
        );
        assert_eq!(r6.ok, 1);
        let t_err = (r6.transform_col_major[12].powi(2)
            + r6.transform_col_major[13].powi(2)
            + r6.transform_col_major[14].powi(2))
        .sqrt();
        assert!(t_err < 0.02, "6-DoF p2plane residual error too high: {t_err:.4} m");
        let cov = pos_cov_trace_from_information_upper(&r6.information_upper, r6.inliers);
        assert!(cov > 0.0 && cov < 0.05, "unexpected 6-DoF pos_cov_trace={cov}");
    }

    fn build_corner_room_xyz(origin: [f32; 3]) -> Vec<[f32; 3]> {
        let mut pts = Vec::new();
        let [ox, oy, oz] = origin;
        // Asymmetric 4 m x 3 m x 2.4 m L-corner room + interior pillar.
        for a in 0..=26 {
            for b in 0..=20 {
                let u = a as f32 * 0.15;
                let v = b as f32 * 0.15;
                pts.push([ox + u, oy + v, oz]);
            }
        }
        for a in 0..=26 {
            for k in 0..=16 {
                let u = a as f32 * 0.15;
                let z = k as f32 * 0.15;
                pts.push([ox + u, oy, oz + z]);
            }
        }
        for b in 0..=20 {
            for k in 0..=16 {
                let v = b as f32 * 0.15;
                let z = k as f32 * 0.15;
                pts.push([ox, oy + v, oz + z]);
            }
        }
        for p in 0..=6 {
            for k in 0..=16 {
                let s = p as f32 * 0.12;
                let z = k as f32 * 0.15;
                pts.push([ox + 2.4 + s, oy + 1.5, oz + z]);
                pts.push([ox + 2.4, oy + 1.5 + s, oz + z]);
            }
        }
        pts
    }

    fn pose_yaw_deg(m: &[f32; 16]) -> f64 {
        (m[1] as f64).atan2(m[0] as f64).to_degrees()
    }

    fn make_planar_pose(dx: f32, dy: f32, dz: f32, yaw_deg: f32) -> [f32; 16] {
        let (sy, cy) = yaw_deg.to_radians().sin_cos();
        [
            cy, sy, 0.0, 0.0, //
            -sy, cy, 0.0, 0.0, //
            0.0, 0.0, 1.0, 0.0, //
            dx, dy, dz, 1.0,
        ]
    }

    // Test A: Clean seed (offset[0]) early-exits after 1 offset and matches 7-offset
    // exhaustive accuracy (< 5 mm, < 0.1 deg), while already-aligned align_planar exits immediately.
    #[test]
    fn seed_offset0_early_exit() {
        let room = build_corner_room_xyz([0.0, 0.0, 0.0]);
        let flat: Vec<f32> = room.iter().flat_map(|p| *p).collect();
        let prepared = PreparedTargetCloud::build(&flat, room.len(), 0.12, 50_000, 0.60);

        let guess = make_planar_pose(0.08, -0.06, 0.03, 1.5);
        let cfg = LtSlamIcpSeedConfig {
            correspondence_distance_m: 0.25,
            coarse_distance_m: 0.80,
            max_seed_mse: 0.04,
            min_overlap_ratio: 0.50,
            max_xy_m: 0.75,
            max_z_m: 0.50,
            max_yaw_rad: 15.0_f64.to_radians(),
            coarse_max_iterations: 40,
            fine_max_iterations: 20,
            num_threads: 4,
            _pad: 0,
        };
        let never_cancel = || false;
        let fast = verify_seed_planar_prepared(
            &prepared,
            prepared.xyz(),
            prepared.len(),
            &guess,
            &cfg,
            &never_cancel,
        )
        .unwrap();
        assert_eq!(fast.status, LT_SLAM_SEED_OK);
        let evaluated = LAST_SEED_OFFSETS_EVALUATED.with(|c| c.get());
        assert_eq!(
            evaluated, 1,
            "clean seed must early-exit on offset[0] without running offsets 1..6, got {evaluated}"
        );

        let fast_t_err = (fast.transform_col_major[12].powi(2)
            + fast.transform_col_major[13].powi(2)
            + fast.transform_col_major[14].powi(2))
        .sqrt();
        let fast_yaw_err = pose_yaw_deg(&fast.transform_col_major).abs();
        assert!(
            fast_t_err < 0.005,
            "early-exit translation error too large: {fast_t_err:.5} m"
        );
        assert!(
            fast_yaw_err < 0.1,
            "early-exit yaw error too large: {fast_yaw_err:.4} deg"
        );

        // Compare directly against exhaustive 7-offset coarse->fine evaluation.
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
        let corr_sq = cfg.correspondence_distance_m * cfg.correspondence_distance_m;
        let mut best_exh = IDENT;
        let mut best_err = f64::INFINITY;
        for off in offsets {
            let mut seed = guess;
            seed[12] += off[0];
            seed[13] += off[1];
            let (s, c) = off[2].sin_cos();
            for col in 0..3 {
                let r0 = guess[col * 4];
                let r1 = guess[col * 4 + 1];
                seed[col * 4] = c * r0 - s * r1;
                seed[col * 4 + 1] = s * r0 + c * r1;
            }
            let co = align_planar_prepared(&prepared, prepared.xyz(), prepared.len(), &seed, &coarse_cfg)
                .unwrap();
            if co.ok == 0 {
                continue;
            }
            let fi = align_planar_prepared(
                &prepared,
                prepared.xyz(),
                prepared.len(),
                &co.transform_col_major,
                &fine_cfg,
            )
            .unwrap();
            if fi.ok == 0 || fi.evaluated_points <= 0 {
                continue;
            }
            let ov = (fi.inliers as f64) / (fi.evaluated_points as f64);
            let err = ov * fi.fitness_score + (1.0 - ov) * corr_sq;
            if err < best_err {
                best_err = err;
                best_exh = fi.transform_col_major;
            }
        }
        let diff_t = ((fast.transform_col_major[12] - best_exh[12]).powi(2)
            + (fast.transform_col_major[13] - best_exh[13]).powi(2)
            + (fast.transform_col_major[14] - best_exh[14]).powi(2))
        .sqrt();
        let diff_yaw = (pose_yaw_deg(&fast.transform_col_major) - pose_yaw_deg(&best_exh)).abs();
        assert!(diff_t < 0.005, "early-exit vs exhaustive delta_t={diff_t:.5} m");
        assert!(diff_yaw < 0.1, "early-exit vs exhaustive delta_yaw={diff_yaw:.4} deg");

        // Exact identity guess must break out immediately on < 1e-4 m / 1e-4 rad convergence check.
        let exact = align_planar_prepared(&prepared, prepared.xyz(), prepared.len(), &IDENT, &fine_cfg)
            .unwrap();
        assert_eq!(exact.ok, 1);
        assert_eq!(exact.iterations, 0, "exact seed must not spin unnecessary iterations");
    }

    // Test B: Perturbed seed (0.35 m XY + 10 deg yaw) in a columned hall where offset[0]
    // misses the columns at r = 4..5 m (only flat floor matches -> degenerate/low overlap)
    // must fall through to offsets 1..6 and converge accurately.
    #[test]
    fn seed_perturbed_falls_through() {
        // Columned hall: sparse floor + 8 asymmetric vertical columns at r ~ 3.5..5.0 m.
        let mut pts = Vec::new();
        for ix in -6..=6 {
            for iy in -6..=6 {
                pts.push([ix as f32 * 0.8, iy as f32 * 0.8, 0.0]);
            }
        }
        let columns: &[(f32, f32)] = &[
            (4.5, 0.0),
            (-4.2, 0.5),
            (0.3, 4.5),
            (-0.5, -4.3),
            (3.2, 3.4),
            (-3.4, 3.1),
            (3.5, -3.0),
            (-3.0, -3.5),
        ];
        for &(cx, cy) in columns {
            for s in -2..=2 {
                let d = s as f32 * 0.10;
                for iz in 0..=16 {
                    let z = iz as f32 * 0.15;
                    pts.push([cx + 0.20, cy + d, z]);
                    pts.push([cx - 0.20, cy + d, z]);
                    pts.push([cx + d, cy + 0.20, z]);
                    pts.push([cx + d, cy - 0.20, z]);
                }
            }
        }
        let flat: Vec<f32> = pts.iter().flat_map(|p| *p).collect();
        let prepared = PreparedTargetCloud::build(&flat, pts.len(), 0.125, 50_000, 0.625);

        let guess = make_planar_pose(0.35, 0.0, 0.0, 10.0);
        let cfg = LtSlamIcpSeedConfig {
            correspondence_distance_m: 0.25,
            coarse_distance_m: 0.55,
            max_seed_mse: 0.02,
            min_overlap_ratio: 0.70,
            max_xy_m: 0.75,
            max_z_m: 0.50,
            max_yaw_rad: 18.0_f64.to_radians(),
            coarse_max_iterations: 40,
            fine_max_iterations: 20,
            num_threads: 1,
            _pad: 0,
        };
        let never_cancel = || false;
        let res = verify_seed_planar_prepared(
            &prepared,
            prepared.xyz(),
            prepared.len(),
            &guess,
            &cfg,
            &never_cancel,
        )
        .unwrap();
        let evaluated = LAST_SEED_OFFSETS_EVALUATED.with(|c| c.get());
        assert!(
            evaluated > 1,
            "perturbed seed (0.35 m + 10 deg) should fall through to offsets 1..6, got {evaluated}"
        );
        assert_eq!(
            res.status, LT_SLAM_SEED_OK,
            "perturbed seed must converge via fallback offsets, status={}",
            res.status
        );
        let t_err = (res.transform_col_major[12].powi(2)
            + res.transform_col_major[13].powi(2)
            + res.transform_col_major[14].powi(2))
        .sqrt();
        let yaw_err = pose_yaw_deg(&res.transform_col_major).abs();
        assert!(t_err < 0.005, "fallback translation error too high: {t_err:.5} m");
        assert!(yaw_err < 0.1, "fallback yaw error too high: {yaw_err:.4} deg");
    }

    // Test C: PreparedTargetCloud::from_xyz_cropped builds a compact local-tile tree
    // excluding distant/other-floor geometry and matches full-cloud registration accuracy.
    #[test]
    fn prepared_cropped_matches_full() {
        let target_origin = [40.0_f32, -30.0, 2.0];
        let mut local_room = Vec::new();
        let [ox, oy, oz] = target_origin;
        // Dense 4 m x 3 m x 2.4 m closed room + asymmetric pillar (0.08 m surface step).
        for a in 0..=50 {
            let u = a as f32 * 0.08;
            for b in 0..=37 {
                let v = b as f32 * 0.08;
                local_room.push([ox + u, oy + v, oz]);
            }
            for k in 0..=30 {
                let z = k as f32 * 0.08;
                local_room.push([ox + u, oy, oz + z]);
                local_room.push([ox + u, oy + 3.0, oz + z]);
            }
        }
        for b in 0..=37 {
            let v = b as f32 * 0.08;
            for k in 0..=30 {
                let z = k as f32 * 0.08;
                local_room.push([ox, oy + v, oz + z]);
                local_room.push([ox + 4.0, oy + v, oz + z]);
            }
        }
        for p in 0..=10 {
            let s = p as f32 * 0.08;
            for k in 0..=30 {
                let z = k as f32 * 0.08;
                local_room.push([ox + 2.6 + s, oy + 1.8, oz + z]);
                local_room.push([ox + 2.6, oy + 1.8 + s, oz + z]);
            }
        }
        let mut all_pts = local_room.clone();
        // Add distant rooms and an upper floor (z + 20 m) outside the +- [28, 28, 12] m tile.
        all_pts.extend(build_corner_room_xyz([0.0, 0.0, 0.0]));
        all_pts.extend(build_corner_room_xyz([100.0, 80.0, 0.0]));
        all_pts.extend(build_corner_room_xyz([40.0, -30.0, 22.0]));
        all_pts.extend(build_corner_room_xyz([-60.0, 40.0, 0.0]));
        all_pts.extend(build_corner_room_xyz([80.0, -70.0, 0.0]));
        all_pts.extend(build_corner_room_xyz([40.0, -30.0, -22.0]));

        let all_flat: Vec<f32> = all_pts.iter().flat_map(|p| *p).collect();
        // Use exact binary voxel size (0.125 m) so f32 and f64 voxel boundaries match identically.
        let vox = 0.125_f32;
        let full = PreparedTargetCloud::build(&all_flat, all_pts.len(), vox as f64, 0, 0.625);
        let center = [42.0_f32, -28.5, 3.0];
        let half = [28.0_f32, 28.0, 12.0];
        let cropped = PreparedTargetCloud::from_xyz_cropped(&all_pts, center, half, vox, 100_000);

        assert!(!cropped.is_empty());
        assert!(
            cropped.len() < full.len() / 2,
            "cropped tile should exclude distant/other-floor rooms: cropped={} full={}",
            cropped.len(),
            full.len()
        );
        for p in cropped.xyz().chunks_exact(3) {
            assert!((p[0] - center[0]).abs() <= half[0] + 1e-3);
            assert!((p[1] - center[1]).abs() <= half[1] + 1e-3);
            assert!((p[2] - center[2]).abs() <= half[2] + 1e-3);
        }

        // Scan expressed in robot body frame centered inside the room at `center`.
        let scan_flat: Vec<f32> = cropped
            .xyz()
            .chunks_exact(3)
            .flat_map(|p| [p[0] - center[0], p[1] - center[1], p[2] - center[2]])
            .collect();
        let scan_count = scan_flat.len() / 3;
        let guess = make_planar_pose(
            center[0] + 0.12,
            center[1] - 0.10,
            center[2] + 0.04,
            2.5,
        );
        let cfg = LtSlamIcpSeedConfig {
            correspondence_distance_m: 0.30,
            coarse_distance_m: 0.90,
            max_seed_mse: 0.04,
            min_overlap_ratio: 0.50,
            max_xy_m: 0.75,
            max_z_m: 0.50,
            max_yaw_rad: 15.0_f64.to_radians(),
            coarse_max_iterations: 40,
            fine_max_iterations: 20,
            num_threads: 2,
            _pad: 0,
        };
        let never_cancel = || false;
        let r_full = verify_seed_planar_prepared(
            &full,
            &scan_flat,
            scan_count,
            &guess,
            &cfg,
            &never_cancel,
        )
        .unwrap();
        let r_crop = verify_seed_planar_prepared(
            &cropped,
            &scan_flat,
            scan_count,
            &guess,
            &cfg,
            &never_cancel,
        )
        .unwrap();
        assert_eq!(r_full.status, LT_SLAM_SEED_OK);
        assert_eq!(r_crop.status, LT_SLAM_SEED_OK);

        let diff_t = ((r_full.transform_col_major[12] - r_crop.transform_col_major[12]).powi(2)
            + (r_full.transform_col_major[13] - r_crop.transform_col_major[13]).powi(2)
            + (r_full.transform_col_major[14] - r_crop.transform_col_major[14]).powi(2))
        .sqrt();
        let diff_yaw =
            (pose_yaw_deg(&r_full.transform_col_major) - pose_yaw_deg(&r_crop.transform_col_major))
                .abs();
        assert!(diff_t < 0.005, "cropped vs full delta_t={diff_t:.5} m");
        assert!(diff_yaw < 0.1, "cropped vs full delta_yaw={diff_yaw:.4} deg");

        let truth_err = ((r_crop.transform_col_major[12] - center[0]).powi(2)
            + (r_crop.transform_col_major[13] - center[1]).powi(2)
            + (r_crop.transform_col_major[14] - center[2]).powi(2))
        .sqrt();
        let truth_yaw = pose_yaw_deg(&r_crop.transform_col_major).abs();
        assert!(truth_err < 0.005, "cropped pose error vs truth={truth_err:.5} m");
        assert!(truth_yaw < 0.1, "cropped yaw error vs truth={truth_yaw:.4} deg");

        // Degenerate/empty crop inputs return an empty cloud cleanly.
        assert!(PreparedTargetCloud::from_xyz_cropped(&all_pts, [500.0, 500.0, 0.0], half, vox, 0).is_empty());
        assert!(PreparedTargetCloud::from_xyz_cropped(&all_pts, [f32::NAN, 0.0, 0.0], half, vox, 0).is_empty());
    }

    // A 25-deg yaw perturbation with a 15-deg capture limit must report OUTSIDE_SEARCH
    // instead of silently returning OK when planar ICP clamps against the yaw boundary.
    #[test]
    fn verify_seed_clamped_yaw_returns_outside_search() {
        let room = build_corner_room_xyz([-2.0, -1.5, 0.0]);
        let flat: Vec<f32> = room.iter().flat_map(|p| *p).collect();
        let prepared = PreparedTargetCloud::build(&flat, room.len(), 0.12, 50_000, 0.60);

        let guess = make_planar_pose(0.0, 0.0, 0.0, 25.0);
        let cfg = LtSlamIcpSeedConfig {
            correspondence_distance_m: 0.30,
            coarse_distance_m: 1.0,
            max_seed_mse: 0.04,
            min_overlap_ratio: 0.45,
            max_xy_m: 0.75,
            max_z_m: 0.60,
            max_yaw_rad: 15.0_f64.to_radians(),
            coarse_max_iterations: 40,
            fine_max_iterations: 20,
            num_threads: 2,
            _pad: 0,
        };
        let never_cancel = || false;
        let res = verify_seed_planar_prepared(
            &prepared,
            prepared.xyz(),
            prepared.len(),
            &guess,
            &cfg,
            &never_cancel,
        )
        .unwrap();
        assert_eq!(
            res.status, LT_SLAM_SEED_OUTSIDE_SEARCH,
            "clamped 25-deg yaw seed must return OUTSIDE_SEARCH, got status={} yaw={:.2} deg",
            res.status,
            pose_yaw_deg(&res.transform_col_major)
        );
    }
}
