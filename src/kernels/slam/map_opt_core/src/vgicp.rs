//! Pure-Rust Voxelized Generalized ICP (VGICP) for fast, distribution-to-distribution
//! 6-DoF loop-closure fine registration (`#![forbid(unsafe_code)]`, `std` only).
//!
//! Reference: Koide et al., "Voxelized GICP for Fast and Accurate 3D Point Cloud Registration"
//! (ICRA 2021). Each target and source voxel stores a regularized 3D Gaussian `(mean, cov)`
//! whose smallest eigenvalue is clamped to `plane_eps * lambda_max`, unifying point-to-plane,
//! point-to-line, and point-to-point geometry in O(1) hash lookups with no KD-tree build.

use crate::se3::{
    add3, fast_map_with_capacity, mat3_mul, mat3_vec, so3_exp, sym_eigen, FastHashMap,
    LtMapOptPoint, Mat3, Mat6,
};

#[derive(Clone, Copy, Debug)]
pub struct VgicpConfig {
    pub coarse_voxel_m: f64,
    pub fine_voxel_m: f64,
    pub max_correspondence_m: f64,
    pub max_coarse_iterations: usize,
    pub max_fine_iterations: usize,
    pub huber_delta_sigma: f64,
    pub trans_eps_m: f64,
    pub rot_eps_rad: f64,
    pub min_correspondences: usize,
}

impl Default for VgicpConfig {
    fn default() -> Self {
        Self {
            coarse_voxel_m: 1.0,
            fine_voxel_m: 0.45,
            max_correspondence_m: 2.0,
            max_coarse_iterations: 8,
            max_fine_iterations: 20,
            huber_delta_sigma: 3.0,
            trans_eps_m: 1e-4,
            rot_eps_rad: 2e-4,
            min_correspondences: 24,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct VgicpResult {
    pub converged: bool,
    pub r: Mat3,
    pub t: [f64; 3],
    pub hessian: Mat6,
    pub iterations: usize,
    pub matched: usize,
    pub final_cost: f64,
}

#[derive(Clone, Copy)]
struct VoxelAccum {
    sum: [f64; 3],
    outer: [f64; 6], // [xx, xy, xz, yy, yz, zz]
    count: u32,
}

impl Default for VoxelAccum {
    fn default() -> Self {
        Self {
            sum: [0.0; 3],
            outer: [0.0; 6],
            count: 0,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct VoxelGaussian {
    pub mean: [f64; 3],
    /// Symmetric regularized 3x3 covariance stored as upper triangle `[c00, c01, c02, c11, c12, c22]`.
    pub cov: [f64; 6],
    pub count: u32,
}

pub struct VoxelGaussianMap {
    inv_res: f64,
    res_m: f64,
    cells: FastHashMap<(i32, i32, i32), VoxelGaussian>,
}

const FACE_OFFSETS: [(i32, i32, i32); 7] = [
    (0, 0, 0),
    (1, 0, 0),
    (-1, 0, 0),
    (0, 1, 0),
    (0, -1, 0),
    (0, 0, 1),
    (0, 0, -1),
];

impl VoxelGaussianMap {
    pub fn build(points: &[LtMapOptPoint], res_m: f64) -> Self {
        let res = res_m.max(0.05);
        let inv_res = 1.0 / res;
        let est_cap = (points.len() / 2).max(64);
        let mut accums: FastHashMap<(i32, i32, i32), VoxelAccum> = fast_map_with_capacity(est_cap);
        for &p in points {
            if !p.is_finite() {
                continue;
            }
            let x = p.x as f64;
            let y = p.y as f64;
            let z = p.z as f64;
            let key = (
                (x * inv_res).floor() as i32,
                (y * inv_res).floor() as i32,
                (z * inv_res).floor() as i32,
            );
            let a = accums.entry(key).or_default();
            a.sum[0] += x;
            a.sum[1] += y;
            a.sum[2] += z;
            a.outer[0] += x * x;
            a.outer[1] += x * y;
            a.outer[2] += x * z;
            a.outer[3] += y * y;
            a.outer[4] += y * z;
            a.outer[5] += z * z;
            a.count = a.count.saturating_add(1);
        }

        let iso_var = (0.30 * res).powi(2).max(1e-3);
        let mut cells = fast_map_with_capacity(accums.len());
        for (key, a) in accums {
            if a.count == 0 {
                continue;
            }
            let inv_n = 1.0 / (a.count as f64);
            let mean = [a.sum[0] * inv_n, a.sum[1] * inv_n, a.sum[2] * inv_n];
            let cov = if a.count >= 4 {
                let c00 = (a.outer[0] * inv_n - mean[0] * mean[0]).max(0.0);
                let c01 = a.outer[1] * inv_n - mean[0] * mean[1];
                let c02 = a.outer[2] * inv_n - mean[0] * mean[2];
                let c11 = (a.outer[3] * inv_n - mean[1] * mean[1]).max(0.0);
                let c12 = a.outer[4] * inv_n - mean[1] * mean[2];
                let c22 = (a.outer[5] * inv_n - mean[2] * mean[2]).max(0.0);
                regularize_plane_cov([[c00, c01, c02], [c01, c11, c12], [c02, c12, c22]], iso_var)
            } else {
                [iso_var, 0.0, 0.0, iso_var, 0.0, iso_var]
            };
            cells.insert(
                key,
                VoxelGaussian {
                    mean,
                    cov,
                    count: a.count,
                },
            );
        }

        Self {
            inv_res,
            res_m: res,
            cells,
        }
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.cells.len()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    #[inline]
    fn key_of(&self, p: [f64; 3]) -> (i32, i32, i32) {
        (
            (p[0] * self.inv_res).floor() as i32,
            (p[1] * self.inv_res).floor() as i32,
            (p[2] * self.inv_res).floor() as i32,
        )
    }

    #[inline]
    pub fn cov_for_point(&self, p: [f64; 3]) -> [f64; 6] {
        if let Some(v) = self.cells.get(&self.key_of(p)) {
            v.cov
        } else {
            let iso = (0.30 * self.res_m).powi(2).max(1e-3);
            [iso, 0.0, 0.0, iso, 0.0, iso]
        }
    }

    /// O(1) voxel correspondence lookup: checks center + 6 face neighbors, optionally
    /// expanding to the full 3x3x3 neighborhood when `wide_search` is enabled.
    #[inline]
    fn lookup(&self, q: [f64; 3], max_dist_sq: f64, wide_search: bool) -> Option<&VoxelGaussian> {
        let (gx, gy, gz) = self.key_of(q);
        let mut best: Option<&VoxelGaussian> = None;
        let mut best_d2 = max_dist_sq;
        for &(dx, dy, dz) in &FACE_OFFSETS {
            if let Some(v) = self.cells.get(&(gx + dx, gy + dy, gz + dz)) {
                let ex = q[0] - v.mean[0];
                let ey = q[1] - v.mean[1];
                let ez = q[2] - v.mean[2];
                let d2 = ex * ex + ey * ey + ez * ez;
                if d2 <= best_d2 {
                    best_d2 = d2;
                    best = Some(v);
                }
            }
        }
        if best.is_some() || !wide_search {
            return best;
        }
        for dx in -1i32..=1 {
            for dy in -1i32..=1 {
                for dz in -1i32..=1 {
                    if dx.abs() + dy.abs() + dz.abs() <= 1 {
                        continue;
                    }
                    if let Some(v) = self.cells.get(&(gx + dx, gy + dy, gz + dz)) {
                        let ex = q[0] - v.mean[0];
                        let ey = q[1] - v.mean[1];
                        let ez = q[2] - v.mean[2];
                        let d2 = ex * ex + ey * ey + ez * ez;
                        if d2 <= best_d2 {
                            best_d2 = d2;
                            best = Some(v);
                        }
                    }
                }
            }
        }
        best
    }
}

/// Plane-regularized covariance (`small_gicp` `MIN_EIG` / `PLANE` formulation):
/// normal axis gets `1e-3 * lambda_max`, tangent axes retain true spread.
#[inline]
fn regularize_plane_cov(cov: Mat3, iso_fallback: f64) -> [f64; 6] {
    let Some((evals, evecs)) = sym_eigen(&cov) else {
        return [iso_fallback, 0.0, 0.0, iso_fallback, 0.0, iso_fallback];
    };
    let e2 = evals[2].max(1e-4);
    let e1 = evals[1].max(0.05 * e2);
    let e0 = evals[0].max(1e-3 * e2);
    let d = [e0, e1, e2];
    let mut out = [0.0_f64; 6];
    let mut idx = 0usize;
    for r in 0..3 {
        for c in r..3 {
            out[idx] =
                evecs[r][0] * evecs[c][0] * d[0]
                    + evecs[r][1] * evecs[c][1] * d[1]
                    + evecs[r][2] * evecs[c][2] * d[2];
            idx += 1;
        }
    }
    out
}

/// Compute symmetric `R * C * R^T` where `C` is stored as upper triangle `[00,01,02,11,12,22]`.
#[inline]
fn rotate_sym3(r: &Mat3, c: &[f64; 6]) -> [f64; 6] {
    // rc = R * C
    let mut rc = [[0.0_f64; 3]; 3];
    for i in 0..3 {
        let r0 = r[i][0];
        let r1 = r[i][1];
        let r2 = r[i][2];
        rc[i][0] = r0 * c[0] + r1 * c[1] + r2 * c[2];
        rc[i][1] = r0 * c[1] + r1 * c[3] + r2 * c[4];
        rc[i][2] = r0 * c[2] + r1 * c[4] + r2 * c[5];
    }
    // (R * C) * R^T upper triangle
    let dot_row = |i: usize, j: usize| -> f64 {
        rc[i][0] * r[j][0] + rc[i][1] * r[j][1] + rc[i][2] * r[j][2]
    };
    [
        dot_row(0, 0),
        dot_row(0, 1),
        dot_row(0, 2),
        dot_row(1, 1),
        dot_row(1, 2),
        dot_row(2, 2),
    ]
}

/// Closed-form symmetric positive-definite 3x3 inverse (`[00,01,02,11,12,22]`).
#[inline]
fn inv_sym3(m: &[f64; 6]) -> Option<[f64; 6]> {
    let c00 = m[3] * m[5] - m[4] * m[4];
    let c01 = m[2] * m[4] - m[1] * m[5];
    let c02 = m[1] * m[4] - m[2] * m[3];
    let c11 = m[0] * m[5] - m[2] * m[2];
    let c12 = m[1] * m[2] - m[0] * m[4];
    let c22 = m[0] * m[3] - m[1] * m[1];
    let det = m[0] * c00 + m[1] * c01 + m[2] * c02;
    if !det.is_finite() || det <= 1e-18 {
        return None;
    }
    let inv_det = 1.0 / det;
    Some([
        c00 * inv_det,
        c01 * inv_det,
        c02 * inv_det,
        c11 * inv_det,
        c12 * inv_det,
        c22 * inv_det,
    ])
}

/// Solve symmetric positive-definite 6x6 system `(H + lambda * I) x = -b` via Cholesky.
fn solve_spd_6x6(h: &Mat6, b: &[f64; 6], lambda: f64) -> Option<[f64; 6]> {
    let mut l = [[0.0_f64; 6]; 6];
    for i in 0..6 {
        for j in 0..=i {
            let mut sum = h[i][j];
            if i == j {
                sum += lambda * h[i][i].abs().max(1.0);
            }
            for k in 0..j {
                sum -= l[i][k] * l[j][k];
            }
            if i == j {
                if !sum.is_finite() || sum <= 1e-18 {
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
        let mut sum = -b[i];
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

fn evaluate_vgicp_system(
    source_pts: &[([f64; 3], [f64; 6])],
    target_map: &VoxelGaussianMap,
    r: &Mat3,
    t: [f64; 3],
    max_corr_sq: f64,
    huber_delta: f64,
    wide_search: bool,
    need_hessian: bool,
) -> (f64, usize, Mat6, [f64; 6]) {
    let mut cost = 0.0_f64;
    let mut matched = 0usize;
    let mut h = [[0.0_f64; 6]; 6];
    let mut b = [0.0_f64; 6];

    for &(pt, ref cov_a) in source_pts {
        let q = add3(mat3_vec(r, pt), t);
        let Some(vg_b) = target_map.lookup(q, max_corr_sq, wide_search) else {
            continue;
        };
        let rc = rotate_sym3(r, cov_a);
        let m = [
            vg_b.cov[0] + rc[0],
            vg_b.cov[1] + rc[1],
            vg_b.cov[2] + rc[2],
            vg_b.cov[3] + rc[3],
            vg_b.cov[4] + rc[4],
            vg_b.cov[5] + rc[5],
        ];
        let Some(om) = inv_sym3(&m) else {
            continue;
        };
        // Residual r = mu_B - (R * a + t)
        let res = [
            vg_b.mean[0] - q[0],
            vg_b.mean[1] - q[1],
            vg_b.mean[2] - q[2],
        ];
        let om_r = [
            om[0] * res[0] + om[1] * res[1] + om[2] * res[2],
            om[1] * res[0] + om[3] * res[1] + om[4] * res[2],
            om[2] * res[0] + om[4] * res[1] + om[5] * res[2],
        ];
        let d2 = (res[0] * om_r[0] + res[1] * om_r[1] + res[2] * om_r[2]).max(0.0);
        if !d2.is_finite() {
            continue;
        }
        let dm = d2.sqrt();
        let (rho, w) = if dm <= huber_delta {
            (0.5 * d2, 1.0)
        } else {
            (huber_delta * (dm - 0.5 * huber_delta), huber_delta / dm)
        };
        cost += rho;
        matched += 1;

        if !need_hessian {
            continue;
        }
        // Left-perturbation Jacobian: J = [[q]_x, -I_3]
        let j: [[f64; 6]; 3] = [
            [0.0, -q[2], q[1], -1.0, 0.0, 0.0],
            [q[2], 0.0, -q[0], 0.0, -1.0, 0.0],
            [-q[1], q[0], 0.0, 0.0, 0.0, -1.0],
        ];
        // w_om_j = w * Omega * J (3x6)
        let mut w_om_j = [[0.0_f64; 6]; 3];
        for c in 0..6 {
            let j0 = j[0][c];
            let j1 = j[1][c];
            let j2 = j[2][c];
            w_om_j[0][c] = w * (om[0] * j0 + om[1] * j1 + om[2] * j2);
            w_om_j[1][c] = w * (om[1] * j0 + om[3] * j1 + om[4] * j2);
            w_om_j[2][c] = w * (om[2] * j0 + om[4] * j1 + om[5] * j2);
        }
        for row in 0..6 {
            b[row] += w * (j[0][row] * om_r[0] + j[1][row] * om_r[1] + j[2][row] * om_r[2]);
            for col in row..6 {
                let val = j[0][row] * w_om_j[0][col]
                    + j[1][row] * w_om_j[1][col]
                    + j[2][row] * w_om_j[2][col];
                h[row][col] += val;
            }
        }
    }
    if need_hessian {
        for r_idx in 0..6 {
            for c_idx in 0..r_idx {
                h[r_idx][c_idx] = h[c_idx][r_idx];
            }
        }
    }
    (cost, matched, h, b)
}

fn run_vgicp_stage(
    source_pts: &[([f64; 3], [f64; 6])],
    target_map: &VoxelGaussianMap,
    init_r: Mat3,
    init_t: [f64; 3],
    max_corr_sq: f64,
    huber_delta: f64,
    max_iters: usize,
    trans_eps: f64,
    rot_eps: f64,
    min_corrs: usize,
    wide_initial: bool,
) -> (bool, Mat3, [f64; 3], Mat6, usize, usize, f64) {
    let mut cur_r = init_r;
    let mut cur_t = init_t;
    let mut lambda = 1e-3_f64;
    let mut last_h = [[0.0_f64; 6]; 6];
    let mut last_matched = 0usize;
    let mut last_cost = f64::INFINITY;
    let mut total_iters = 0usize;
    let mut converged = false;

    for iter in 0..max_iters {
        let wide = wide_initial && iter < 3;
        let (cost, matched, h, b) = evaluate_vgicp_system(
            source_pts,
            target_map,
            &cur_r,
            cur_t,
            max_corr_sq,
            huber_delta,
            wide,
            true,
        );
        last_h = h;
        last_matched = matched;
        last_cost = cost;
        if matched < min_corrs {
            return (false, cur_r, cur_t, last_h, total_iters, matched, cost);
        }

        let mut accepted = false;
        let mut step_small = false;
        for _try in 0..8 {
            if let Some(xi) = solve_spd_6x6(&h, &b, lambda) {
                let d_rot = (xi[0] * xi[0] + xi[1] * xi[1] + xi[2] * xi[2]).sqrt();
                let d_trans = (xi[3] * xi[3] + xi[4] * xi[4] + xi[5] * xi[5]).sqrt();
                let dr = so3_exp([xi[0], xi[1], xi[2]]);
                let cand_r = mat3_mul(&dr, &cur_r);
                let cand_t = add3(mat3_vec(&dr, cur_t), [xi[3], xi[4], xi[5]]);
                let (cand_cost, cand_matched, _, _) = evaluate_vgicp_system(
                    source_pts,
                    target_map,
                    &cand_r,
                    cand_t,
                    max_corr_sq,
                    huber_delta,
                    wide,
                    false,
                );
                // Accept when average per-correspondence cost decreases (or matches stay healthy
                // with total cost non-increasing).
                let cur_avg = cost / (matched as f64);
                let cand_avg = if cand_matched >= min_corrs {
                    cand_cost / (cand_matched as f64)
                } else {
                    f64::INFINITY
                };
                if cand_matched >= min_corrs
                    && (cand_cost <= cost + 1e-9 || cand_avg <= cur_avg + 1e-9)
                {
                    cur_r = cand_r;
                    cur_t = cand_t;
                    last_cost = cand_cost;
                    last_matched = cand_matched;
                    lambda = (lambda * 0.5).max(1e-6);
                    accepted = true;
                    step_small = d_trans <= trans_eps && d_rot <= rot_eps;
                    break;
                }
            }
            lambda = (lambda * 10.0).min(1e6);
        }
        total_iters = iter + 1;
        if step_small {
            converged = true;
            break;
        }
        if !accepted {
            // Reached local minimum where no LM step improves cost further.
            converged = total_iters >= 2;
            break;
        }
    }
    (
        converged,
        cur_r,
        cur_t,
        last_h,
        total_iters,
        last_matched,
        last_cost,
    )
}

/// Two-stage coarse-to-fine pure-Rust VGICP 6-DoF registration.
pub fn register_vgicp(
    source: &[LtMapOptPoint],
    target: &[LtMapOptPoint],
    init_r: Mat3,
    init_t: [f64; 3],
    cfg: &VgicpConfig,
) -> VgicpResult {
    let mut cur_r = init_r;
    let mut cur_t = init_t;
    let mut total_iters = 0usize;
    let max_corr_sq = cfg.max_correspondence_m * cfg.max_correspondence_m;

    // Stage 1: coarse voxel pass pulls meter-scale drift cleanly into the fine basin.
    if cfg.max_coarse_iterations > 0 && cfg.coarse_voxel_m > cfg.fine_voxel_m * 1.15 {
        let tgt_coarse = VoxelGaussianMap::build(target, cfg.coarse_voxel_m);
        let src_coarse_map = VoxelGaussianMap::build(source, cfg.coarse_voxel_m);
        // Subsample dense source scans slightly for coarse pull-in to keep Stage 1 < 1 ms.
        let stride = (source.len() / 600).max(1);
        let src_coarse: Vec<([f64; 3], [f64; 6])> = source
            .iter()
            .step_by(stride)
            .filter(|p| p.is_finite())
            .map(|&p| {
                let pt = [p.x as f64, p.y as f64, p.z as f64];
                (pt, src_coarse_map.cov_for_point(pt))
            })
            .collect();
        let (_, r1, t1, _, it1, m1, _) = run_vgicp_stage(
            &src_coarse,
            &tgt_coarse,
            cur_r,
            cur_t,
            max_corr_sq,
            cfg.huber_delta_sigma,
            cfg.max_coarse_iterations,
            cfg.trans_eps_m * 5.0,
            cfg.rot_eps_rad * 5.0,
            cfg.min_correspondences.min(src_coarse.len()),
            true,
        );
        if m1 >= cfg.min_correspondences.min(src_coarse.len()) {
            cur_r = r1;
            cur_t = t1;
        }
        total_iters += it1;
    }

    // Stage 2: fine voxel pass snaps onto planar surfaces/corners to sub-cm precision.
    let tgt_fine = VoxelGaussianMap::build(target, cfg.fine_voxel_m);
    let src_fine_map = VoxelGaussianMap::build(source, cfg.fine_voxel_m);
    let src_fine: Vec<([f64; 3], [f64; 6])> = source
        .iter()
        .filter(|p| p.is_finite())
        .map(|&p| {
            let pt = [p.x as f64, p.y as f64, p.z as f64];
            (pt, src_fine_map.cov_for_point(pt))
        })
        .collect();
    let (converged, r2, t2, hessian, it2, matched, final_cost) = run_vgicp_stage(
        &src_fine,
        &tgt_fine,
        cur_r,
        cur_t,
        max_corr_sq,
        cfg.huber_delta_sigma,
        cfg.max_fine_iterations,
        cfg.trans_eps_m,
        cfg.rot_eps_rad,
        cfg.min_correspondences,
        false,
    );
    VgicpResult {
        converged,
        r: r2,
        t: t2,
        hessian,
        iterations: total_iters + it2,
        matched,
        final_cost,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::se3::{mat3_identity, pose_from_rt, pose_with_rpy, rot_from_pose, so3_log, LtMapOptPose};

    fn make_room_cloud() -> Vec<LtMapOptPoint> {
        let mut pts = Vec::with_capacity(2400);
        let step = 0.30_f64;
        for ix in 0..30 {
            let x = -4.0 + ix as f64 * step;
            for iy in 0..24 {
                let y = -3.5 + iy as f64 * step;
                pts.push(LtMapOptPoint {
                    x: x as f32,
                    y: y as f32,
                    z: 0.0,
                    intensity: 1.0,
                });
            }
        }
        for iz in 1..=10 {
            let z = iz as f64 * step;
            for ix in 0..30 {
                let x = -4.0 + ix as f64 * step;
                pts.push(LtMapOptPoint {
                    x: x as f32,
                    y: -3.5,
                    z: z as f32,
                    intensity: 1.0,
                });
            }
            for iy in 0..24 {
                let y = -3.5 + iy as f64 * step;
                pts.push(LtMapOptPoint {
                    x: 4.7,
                    y: y as f32,
                    z: z as f32,
                    intensity: 1.0,
                });
            }
            for ix in 0..16 {
                let x = -4.0 + ix as f64 * step;
                pts.push(LtMapOptPoint {
                    x: x as f32,
                    y: 3.4,
                    z: z as f32,
                    intensity: 1.0,
                });
            }
        }
        pts
    }

    // Analytic 6-DoF VGICP gradient must match central finite differences, and coarse-to-fine
    // VGICP must recover meter-scale + 12 deg 6-DoF offset to sub-centimeter accuracy.
    #[test]
    fn vgicp_grad_and_6dof_accuracy() {
        let target = make_room_cloud();
        let target_map = VoxelGaussianMap::build(&target, 0.5);
        // Check analytic gradient against central finite differences using fixed isotropic
        // source covariance (so d(R Sigma_A R^T)/d(omega) == 0, verifying exact J=[[q]_x,-I]).
        let iso_cov = [0.02, 0.0, 0.0, 0.02, 0.0, 0.02];
        let src_pts: Vec<([f64; 3], [f64; 6])> = target
            .iter()
            .step_by(4)
            .map(|&p| ([p.x as f64, p.y as f64, p.z as f64], iso_cov))
            .collect();
        let r0 = so3_exp([0.005, -0.004, 0.012]);
        let t0 = [0.04, -0.03, 0.02];
        let (_, matched, _, b_analytic) =
            evaluate_vgicp_system(&src_pts, &target_map, &r0, t0, 4.0, 50.0, false, true);
        assert!(matched > 100);
        let eps = 1e-6;
        for axis in 0..6 {
            let mut d = [0.0_f64; 6];
            d[axis] = eps;
            let dr_p = so3_exp([d[0], d[1], d[2]]);
            let r_p = mat3_mul(&dr_p, &r0);
            let t_p = add3(mat3_vec(&dr_p, t0), [d[3], d[4], d[5]]);
            let (c_p, _, _, _) =
                evaluate_vgicp_system(&src_pts, &target_map, &r_p, t_p, 4.0, 50.0, false, false);

            let dr_m = so3_exp([-d[0], -d[1], -d[2]]);
            let r_m = mat3_mul(&dr_m, &r0);
            let t_m = add3(mat3_vec(&dr_m, t0), [-d[3], -d[4], -d[5]]);
            let (c_m, _, _, _) =
                evaluate_vgicp_system(&src_pts, &target_map, &r_m, t_m, 4.0, 50.0, false, false);

            let fd = (c_p - c_m) / (2.0 * eps);
            let scale = b_analytic[axis].abs().max(fd.abs()).max(1.0);
            assert!(
                (b_analytic[axis] - fd).abs() / scale < 1e-5,
                "axis={axis} analytic={} fd={fd}",
                b_analytic[axis]
            );
        }

        // Full 6-DoF recovery from 0.9 m + 12 deg yaw + 2 deg tilt offset.
        let true_pose = pose_with_rpy(
            LtMapOptPose {
                x: 0.90,
                y: -0.60,
                z: 0.35,
                ..LtMapOptPose::identity()
            },
            -1.5_f64.to_radians(),
            2.0_f64.to_radians(),
            12.0_f64.to_radians(),
        );
        let true_r = rot_from_pose(true_pose);
        let true_t = [true_pose.x, true_pose.y, true_pose.z];
        // Source points are in inverse-shifted frame so applying `true_pose` aligns source -> target.
        let inv_r = [
            [true_r[0][0], true_r[1][0], true_r[2][0]],
            [true_r[0][1], true_r[1][1], true_r[2][1]],
            [true_r[0][2], true_r[1][2], true_r[2][2]],
        ];
        let source: Vec<LtMapOptPoint> = target
            .iter()
            .step_by(2)
            .map(|&p| {
                let d = [
                    p.x as f64 - true_t[0],
                    p.y as f64 - true_t[1],
                    p.z as f64 - true_t[2],
                ];
                let l = mat3_vec(&inv_r, d);
                LtMapOptPoint {
                    x: l[0] as f32,
                    y: l[1] as f32,
                    z: l[2] as f32,
                    intensity: p.intensity,
                }
            })
            .collect();

        let t_start = std::time::Instant::now();
        let res = register_vgicp(
            &source,
            &target,
            mat3_identity(),
            [0.0, 0.0, 0.0],
            &VgicpConfig::default(),
        );
        let ms = t_start.elapsed().as_secs_f64() * 1000.0;
        assert!(res.converged, "VGICP did not converge: {res:?}");
        let est_pose = pose_from_rt(&res.r, res.t);
        let err_t = ((est_pose.x - true_t[0]).powi(2)
            + (est_pose.y - true_t[1]).powi(2)
            + (est_pose.z - true_t[2]).powi(2))
        .sqrt();
        let err_r_mat = mat3_mul(&inv_r, &res.r);
        let err_rot_deg = {
            let w = so3_log(&err_r_mat);
            (w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt().to_degrees()
        };
        eprintln!(
            "[bench] vgicp 6-DoF recovery (1200->2400 pts): {ms:.2} ms ({} iters, err_t={err_t:.5} m, err_r={err_rot_deg:.4} deg)",
            res.iterations
        );
        assert!(err_t < 0.015, "err_t={err_t:.5} m");
        assert!(err_rot_deg < 0.25, "err_rot_deg={err_rot_deg:.4} deg");
    }
}
