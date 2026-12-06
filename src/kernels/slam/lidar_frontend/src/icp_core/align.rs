use std::sync::atomic::{AtomicUsize, Ordering as AtomicOrdering};
use std::sync::Mutex;

use crate::math::{dot3, norm3, norm_sq3, solve_spd_3x3, sym_eigen};

use super::spatial_index::FlatKdTree;
use super::types::*;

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
