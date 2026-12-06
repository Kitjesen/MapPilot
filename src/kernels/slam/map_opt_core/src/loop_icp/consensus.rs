use std::sync::atomic::{AtomicUsize, Ordering as AtomicOrdering};
use std::sync::OnceLock;

use crate::pgo::LtMapOptEdge;
use crate::se3::{
    cross3, mat3_mul, mat3_vec, pack_upper_21, pose_from_rt, pose_rpy, pose_translation_distance,
    so3_exp, wrap_angle, LtMapOptPoint, LtMapOptPose, Mat6, RigidTransform,
};

use super::candidates::{
    collect_needed_indices, collect_spatial_queries, make_descriptor, parallel_fill,
    score_spatial_queries, Descriptor,
};
use super::registration::{verify_candidate_inner, VerifiedCandidate};
use super::spatial::{build_submap_cached, gravity_aligned_cloud, PreparedCloud};
use super::types::*;

// ============================================================================
// Consensus & Full Cached Loop Verification Pipeline
// ============================================================================

pub(super) fn correction_consistent(
    lhs: &VerifiedCandidate,
    rhs: &VerifiedCandidate,
    options: &LtMapOptLoopOptions,
) -> bool {
    let lhs_rpy = pose_rpy(lhs.correction);
    let rhs_rpy = pose_rpy(rhs.correction);
    pose_translation_distance(lhs.correction, rhs.correction) <= options.consensus_translation_m
        && wrap_angle(lhs_rpy[2] - rhs_rpy[2]).abs() <= options.consensus_yaw_rad
}

pub struct LoopBatchOutput {
    pub constraints: Vec<LtMapOptEdge>,
    pub diagnostics: Vec<LtMapOptCandidateDiag>,
    pub candidate_count: usize,
    pub geometrically_verified_count: usize,
    pub accepted_constraint_count: usize,
    pub consensus_support_count: usize,
    pub rejected_count: usize,
}

pub(super) fn apply_consensus(
    verified: &[VerifiedCandidate],
    diagnostics: &mut [LtMapOptCandidateDiag],
    options: &LtMapOptLoopOptions,
) -> Vec<LtMapOptEdge> {
    let mut accepted_edges = Vec::new();
    if verified.is_empty() {
        return accepted_edges;
    }
    let mut assigned = vec![false; verified.len()];
    for index in 0..verified.len() {
        if assigned[index] {
            continue;
        }
        let mut cluster = vec![index];
        for other in (index + 1)..verified.len() {
            if assigned[other] {
                continue;
            }
            let lhs = &verified[index].constraint;
            let rhs = &verified[other].constraint;
            let from_gap = lhs.from_index.abs_diff(rhs.from_index);
            let to_gap = lhs.to_index.abs_diff(rhs.to_index);
            let from_step = (rhs.from_index as i64) - (lhs.from_index as i64);
            let to_step = (rhs.to_index as i64) - (lhs.to_index as i64);
            let step_gap = from_gap.abs_diff(to_gap);
            if from_gap > 0
                && to_gap > 0
                && ((from_step > 0 && to_step > 0) || (from_step < 0 && to_step < 0))
                && from_gap <= options.consensus_anchor_tolerance
                && to_gap <= options.consensus_anchor_tolerance
                && step_gap <= options.consensus_step_tolerance
                && correction_consistent(&verified[index], &verified[other], options)
            {
                cluster.push(other);
            }
        }
        let accepted =
            options.require_consensus == 0 || cluster.len() >= options.min_consistent_matches;
        if !accepted {
            for &member in &cluster {
                assigned[member] = true;
                let d = &mut diagnostics[verified[member].diagnostic_index];
                d.accepted = 0;
                d.reason_code = REASON_CONSENSUS_GATE;
            }
            continue;
        }

        let mut best_member = cluster[0];
        for &member in &cluster {
            assigned[member] = true;
            let cand_rmse = diagnostics[verified[member].diagnostic_index].rmse_m;
            let best_rmse = diagnostics[verified[best_member].diagnostic_index].rmse_m;
            if cand_rmse < best_rmse {
                best_member = member;
            }
        }
        let best_diag = &mut diagnostics[verified[best_member].diagnostic_index];
        best_diag.accepted = 1;
        best_diag.reason_code = REASON_ACCEPTED;
        accepted_edges.push(verified[best_member].constraint);
        for &member in &cluster {
            if member == best_member {
                continue;
            }
            let sup = &mut diagnostics[verified[member].diagnostic_index];
            sup.accepted = 0;
            sup.reason_code = REASON_CONSENSUS_SUPPORT;
        }
    }
    accepted_edges
}

/// Complete cached loop-closure verification pipeline (parallel & bit-deterministic).
pub fn verify_loop_constraints_cached(
    body_clouds: &[&[LtMapOptPoint]],
    poses: &[LtMapOptPose],
    options: &LtMapOptLoopOptions,
) -> Result<LoopBatchOutput, String> {
    if body_clouds.len() != poses.len() {
        return Err("body_clouds count must match pose count".to_string());
    }
    validate_loop_options(options).map_err(|s| s.to_string())?;
    validate_keyframes(poses)?;

    let queries = collect_spatial_queries(poses, options);
    if queries.is_empty() {
        return Ok(LoopBatchOutput {
            constraints: Vec::new(),
            diagnostics: Vec::new(),
            candidate_count: 0,
            geometrically_verified_count: 0,
            accepted_constraint_count: 0,
            consensus_support_count: 0,
            rejected_count: 0,
        });
    }
    let (needed_anchors, _) = collect_needed_indices(&queries, poses.len(), options.submap_half_window);

    let anchor_data = parallel_fill(needed_anchors.len(), |k| {
        let index = needed_anchors[k];
        let submap = gravity_aligned_cloud(
            &build_submap_cached(body_clouds, poses, index, options),
            poses[index],
        );
        let desc = make_descriptor(&submap, options);
        (index, submap, desc)
    });

    let mut gravity_submaps: Vec<Vec<LtMapOptPoint>> = vec![Vec::new(); poses.len()];
    let mut descriptors: Vec<Descriptor> = vec![Descriptor::default(); poses.len()];
    for (idx, submap, desc) in anchor_data {
        gravity_submaps[idx] = submap;
        descriptors[idx] = desc;
    }

    let candidates = score_spatial_queries(&queries, options, &descriptors);
    let candidate_count = candidates.len();

    let prepared_submaps: Vec<OnceLock<PreparedCloud>> =
        (0..poses.len()).map(|_| OnceLock::new()).collect();
    let get_prepared = |index: usize| -> &PreparedCloud {
        prepared_submaps[index]
            .get_or_init(|| PreparedCloud::build(gravity_submaps[index].clone(), options))
    };

    // Work-stealing parallel verification across candidates.
    let mut diagnostics = vec![LtMapOptCandidateDiag::default(); candidate_count];
    let mut verified_slots: Vec<Option<VerifiedCandidate>> =
        (0..candidate_count).map(|_| None).collect();

    if candidate_count > 0 {
        let hw = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .clamp(1, 8)
            .min(candidate_count);
        if hw <= 1 {
            for k in 0..candidate_count {
                let c = &candidates[k];
                let tgt = get_prepared(c.from_index);
                let src = &gravity_submaps[c.to_index];
                verified_slots[k] = verify_candidate_inner(
                    c,
                    poses,
                    tgt,
                    src,
                    || get_prepared(c.to_index),
                    options,
                    &mut diagnostics[k],
                );
            }
        } else {
            let next_idx = AtomicUsize::new(0);
            let cand_ref = &candidates;
            let grav_ref = &gravity_submaps;
            let get_prep_ref = &get_prepared;
            let results: Vec<(usize, LtMapOptCandidateDiag, Option<VerifiedCandidate>)> =
                std::thread::scope(|scope| {
                    let mut handles = Vec::with_capacity(hw);
                    for _ in 0..hw {
                        handles.push(scope.spawn(|| {
                            let mut local = Vec::new();
                            loop {
                                let k = next_idx.fetch_add(1, AtomicOrdering::Relaxed);
                                if k >= candidate_count {
                                    break;
                                }
                                let c = &cand_ref[k];
                                let mut d = LtMapOptCandidateDiag::default();
                                let tgt = get_prep_ref(c.from_index);
                                let src = &grav_ref[c.to_index];
                                let v = verify_candidate_inner(
                                    c,
                                    poses,
                                    tgt,
                                    src,
                                    || get_prep_ref(c.to_index),
                                    options,
                                    &mut d,
                                );
                                local.push((k, d, v));
                            }
                            local
                        }));
                    }
                    let mut all = Vec::with_capacity(candidate_count);
                    for h in handles {
                        if let Ok(local) = h.join() {
                            all.extend(local);
                        }
                    }
                    all
                });
            for (k, d, v) in results {
                diagnostics[k] = d;
                verified_slots[k] = v;
            }
        }
    }

    let mut verified = Vec::with_capacity(candidate_count);
    for (k, slot) in verified_slots.into_iter().enumerate() {
        if let Some(mut v) = slot {
            v.diagnostic_index = k;
            verified.push(v);
        }
    }
    let geometrically_verified_count = verified.len();
    let constraints = apply_consensus(&verified, &mut diagnostics, options);
    let accepted_constraint_count = constraints.len();
    let consensus_support_count = diagnostics
        .iter()
        .filter(|d| d.reason_code == REASON_CONSENSUS_SUPPORT)
        .count();
    let non_rejected = accepted_constraint_count + consensus_support_count;
    let rejected_count = candidate_count.saturating_sub(non_rejected);

    Ok(LoopBatchOutput {
        constraints,
        diagnostics,
        candidate_count,
        geometrically_verified_count,
        accepted_constraint_count,
        consensus_support_count,
        rejected_count,
    })
}

// ============================================================================
// Full 6-DoF Huber Point-to-Plane Registration (General SE(3) Alignment)
// ============================================================================

pub(super) fn solve_spd_6x6(a: &Mat6, b: &[f64; 6]) -> Option<[f64; 6]> {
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
    let mut y = [0.0; 6];
    for i in 0..6 {
        let mut sum = b[i];
        for k in 0..i {
            sum -= l[i][k] * y[k];
        }
        y[i] = sum / l[i][i];
    }
    let mut x = [0.0; 6];
    for i in (0..6).rev() {
        let mut sum = y[i];
        for k in (i + 1)..6 {
            sum -= l[k][i] * x[k];
        }
        x[i] = sum / l[i][i];
    }
    if x.iter().all(|v| v.is_finite()) {
        Some(x)
    } else {
        None
    }
}

/// 6-DoF Huber-weighted point-to-plane SE(3) registration against a `PreparedCloud`.
pub fn register_6dof_p2plane(
    source: &[LtMapOptPoint],
    prepared_target: &PreparedCloud,
    initial: LtMapOptPose,
    config: &LtMapOptIcp6Config,
) -> LtMapOptIcp6Result {
    let mut out = LtMapOptIcp6Result {
        transform: initial,
        ..Default::default()
    };
    if source.len() < config.min_inliers
        || prepared_target.points.len() < config.min_inliers
        || !config.max_correspondence_distance_m.is_finite()
        || config.max_correspondence_distance_m <= 0.0
        || config.max_iterations == 0
    {
        return out;
    }

    let tf0 = RigidTransform::from_pose(initial);
    let mut cur_r = tf0.r;
    let mut cur_t = tf0.t;
    let max_d2 = config.max_correspondence_distance_m * config.max_correspondence_distance_m;
    let huber = config.huber_delta_m.max(1e-4);
    let mut best_r = cur_r;
    let mut best_t = cur_t;
    let mut best_hessian = [[0.0; 6]; 6];
    let mut best_inliers = 0usize;
    let mut best_rmse = -1.0;
    let mut best_cost = f64::INFINITY;
    let mut prev_cost = f64::INFINITY;
    let mut lambda = 1e-4_f64;

    for iter in 0..config.max_iterations {
        let mut h = [[0.0; 6]; 6];
        let mut g = [0.0; 6];
        let mut inliers = 0usize;
        let mut sq_sum = 0.0;
        let mut huber_sum = 0.0;

        for &sp in source {
            if !sp.is_finite() {
                continue;
            }
            let p_src = [sp.x as f64, sp.y as f64, sp.z as f64];
            let rp = mat3_vec(&cur_r, p_src);
            let q = [rp[0] + cur_t[0], rp[1] + cur_t[1], rp[2] + cur_t[2]];
            let q_pt = LtMapOptPoint {
                x: q[0] as f32,
                y: q[1] as f32,
                z: q[2] as f32,
                intensity: sp.intensity,
            };
            let Some((tgt_idx, _)) = prepared_target.match_index.nearest_within_strict(q_pt, max_d2)
            else {
                continue;
            };
            let normal = prepared_target.normals[tgt_idx];
            if !normal.valid {
                continue;
            }
            let tp = prepared_target.points[tgt_idx];
            let n = normal.unit;
            let res = n[0] * (q[0] - tp.x as f64)
                + n[1] * (q[1] - tp.y as f64)
                + n[2] * (q[2] - tp.z as f64);
            let abs_res = res.abs();
            let (w, loss) = if abs_res <= huber {
                (1.0, 0.5 * res * res)
            } else {
                (huber / abs_res, huber * (abs_res - 0.5 * huber))
            };
            // Perturb around cur_t: q' = (cur_t + dt) + exp([dw]_x) * rp, keeping J and dt
            // invariant to distance from the map origin.
            let rpxn = cross3(rp, n);
            let j = [rpxn[0], rpxn[1], rpxn[2], n[0], n[1], n[2]];
            for r in 0..6 {
                g[r] += w * j[r] * res;
                for c in r..6 {
                    h[r][c] += w * j[r] * j[c];
                    h[c][r] = h[r][c];
                }
            }
            sq_sum += res * res;
            huber_sum += loss;
            inliers += 1;
        }

        if inliers < config.min_inliers {
            if best_inliers >= config.min_inliers {
                break;
            }
            return out;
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
                lambda = (lambda * 0.5).max(1e-6);
            } else {
                // Damp out correspondence-flip oscillations near the minimum.
                lambda = (lambda * 4.0).min(1e2);
            }
        }
        prev_cost = cur_cost;

        let mut damped = h;
        for k in 0..6 {
            damped[k][k] += lambda * h[k][k].max(1.0) + 1e-6;
        }
        let neg_g = [-g[0], -g[1], -g[2], -g[3], -g[4], -g[5]];
        let Some(delta) = solve_spd_6x6(&damped, &neg_g) else {
            if best_inliers >= config.min_inliers {
                break;
            }
            return out;
        };
        let dr = so3_exp([delta[0], delta[1], delta[2]]);
        cur_r = mat3_mul(&dr, &cur_r);
        cur_t = [cur_t[0] + delta[3], cur_t[1] + delta[4], cur_t[2] + delta[5]];

        out.iterations = iter + 1;
        let d_rot = (delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]).sqrt();
        let d_trans = (delta[3] * delta[3] + delta[4] * delta[4] + delta[5] * delta[5]).sqrt();
        if d_trans < config.convergence_translation_m && d_rot < config.convergence_rotation_rad {
            best_r = cur_r;
            best_t = cur_t;
            best_hessian = h;
            best_inliers = inliers;
            best_rmse = cur_rmse;
            out.converged = 1;
            break;
        }
    }

    let sigma2 = (best_rmse * best_rmse).max(1e-6);
    let mut info = [[0.0; 6]; 6];
    for r in 0..6 {
        for c in 0..6 {
            info[r][c] = best_hessian[r][c] / sigma2;
        }
    }
    out.ok = 1;
    out.transform = pose_from_rt(&best_r, best_t);
    out.inliers = best_inliers;
    out.inlier_ratio = (best_inliers as f64) / (source.len() as f64);
    out.rmse_m = best_rmse;
    out.information_upper = pack_upper_21(&info);
    out
}
