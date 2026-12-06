use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::sync::OnceLock;

use crate::pgo::{valid_information_upper, LtMapOptEdge, LT_MAP_OPT_KERNEL_L2};
use crate::se3::{
    between_poses, compose_pose, gravity_body_pose, gravity_measurement_to_body, inverse_pose,
    map_gravity_pose, pose_rpy, pose_translation_distance, pose_with_rpy, pose_yaw_difference,
    sym_eigen, LtMapOptPoint, LtMapOptPose, Mat4, RigidTransform,
};

use super::candidates::{Candidate, YawHypothesis};
use super::plane_info::{
    body_right_information_upper, measure_plane_information, refine_plane_information,
    unflatten_mat4,
};
use super::spatial::PreparedCloud;
use super::types::*;

// ============================================================================
// Trimmed 4-DoF Registration + Point-to-Plane Observability
// ============================================================================

#[derive(Clone, Copy)]
pub(super) struct Correspondence {
    pub(super) source: [f64; 3],
    pub(super) source_transformed: [f64; 3],
    pub(super) target: [f64; 3],
    pub(super) target_index: usize,
    pub(super) distance_sq: f64,
}

#[derive(Clone)]
pub(super) struct RegistrationResult {
    pub(super) ok: bool,
    pub(super) reason_code: u32,
    pub(super) transform: LtMapOptPose,
    pub(super) iterations: usize,
    pub(super) source_points: usize,
    pub(super) target_points: usize,
    pub(super) inliers: usize,
    pub(super) inlier_ratio: f64,
    pub(super) rmse_m: f64,
    pub(super) p50_m: f64,
    pub(super) p95_m: f64,
    pub(super) xy_span_m: f64,
    pub(super) z_span_m: f64,
    pub(super) planar_inliers: usize,
    pub(super) planar_inlier_ratio: f64,
    pub(super) point_to_plane_eigenvalues: [f64; 4],
    pub(super) point_to_plane_weak_mode: [f64; 4],
    pub(super) point_to_plane_condition: f64,
    pub(super) information_hessian: Mat4,
    pub(super) information_sigma: f64,
    pub(super) information_valid: bool,
}

impl Default for RegistrationResult {
    fn default() -> Self {
        Self {
            ok: false,
            reason_code: REASON_NONE,
            transform: LtMapOptPose::identity(),
            iterations: 0,
            source_points: 0,
            target_points: 0,
            inliers: 0,
            inlier_ratio: 0.0,
            rmse_m: -1.0,
            p50_m: -1.0,
            p95_m: -1.0,
            xy_span_m: 0.0,
            z_span_m: 0.0,
            planar_inliers: 0,
            planar_inlier_ratio: 0.0,
            point_to_plane_eigenvalues: [0.0; 4],
            point_to_plane_weak_mode: [0.0; 4],
            point_to_plane_condition: -1.0,
            information_hessian: [[0.0; 4]; 4],
            information_sigma: 0.0,
            information_valid: false,
        }
    }
}

#[inline]
pub(super) fn corr_cmp(lhs: &Correspondence, rhs: &Correspondence) -> Ordering {
    if lhs.distance_sq != rhs.distance_sq {
        lhs.distance_sq.total_cmp(&rhs.distance_sq)
    } else {
        lhs.target_index.cmp(&rhs.target_index)
    }
}

pub(super) fn find_correspondences(
    source: &[LtMapOptPoint],
    prepared_target: &PreparedCloud,
    source_to_target: LtMapOptPose,
    max_distance: f64,
    out: &mut Vec<Correspondence>,
) {
    out.clear();
    out.reserve(source.len());
    let tf = RigidTransform::from_pose(source_to_target);
    let max_d2 = max_distance * max_distance;
    for &p in source {
        let tr = tf.apply_point(p);
        if let Some((best_idx, best_d2)) = prepared_target.match_index.nearest_within_strict(tr, max_d2) {
            let best = prepared_target.points[best_idx];
            out.push(Correspondence {
                source: [p.x as f64, p.y as f64, p.z as f64],
                source_transformed: [tr.x as f64, tr.y as f64, tr.z as f64],
                target: [best.x as f64, best.y as f64, best.z as f64],
                target_index: best_idx,
                distance_sq: best_d2,
            });
        }
    }
}

pub(super) fn trim_correspondences(
    corrs: &mut Vec<Correspondence>,
    options: &LtMapOptLoopOptions,
    sort_kept: bool,
) {
    let frac = options.trim_fraction.clamp(0.1, 1.0);
    let keep = options
        .min_inliers
        .min(corrs.len())
        .max((frac * (corrs.len() as f64)).floor() as usize);
    if corrs.len() > keep {
        corrs.select_nth_unstable_by(keep, corr_cmp);
        corrs.truncate(keep);
    }
    if sort_kept {
        corrs.sort_by(corr_cmp);
    }
}

pub(super) fn register_4dof(
    source: &[LtMapOptPoint],
    prepared_target: &PreparedCloud,
    initial: LtMapOptPose,
    options: &LtMapOptLoopOptions,
) -> RegistrationResult {
    let target = &prepared_target.points;
    let mut result = RegistrationResult {
        transform: initial,
        source_points: source.len(),
        target_points: target.len(),
        ..Default::default()
    };
    if source.len() < options.min_inliers || target.len() < options.min_inliers {
        result.reason_code = REASON_INSUFFICIENT_POINTS;
        return result;
    }

    let seed_rpy = pose_rpy(initial);
    let mut current = initial;
    let mut corrs = Vec::with_capacity(source.len());

    for iter in 0..options.max_icp_iterations {
        find_correspondences(
            source,
            prepared_target,
            current,
            options.max_correspondence_distance_m,
            &mut corrs,
        );
        if corrs.len() < options.min_inliers {
            result.reason_code = REASON_INSUFFICIENT_CORRESPONDENCES;
            return result;
        }
        trim_correspondences(&mut corrs, options, false);
        if corrs.len() < options.min_inliers {
            result.reason_code = REASON_INSUFFICIENT_TRIMMED_CORRESPONDENCES;
            return result;
        }

        let mut src_c = [0.0; 3];
        let mut tgt_c = [0.0; 3];
        for c in &corrs {
            for a in 0..3 {
                src_c[a] += c.source_transformed[a];
                tgt_c[a] += c.target[a];
            }
        }
        let inv_n = 1.0 / (corrs.len() as f64);
        for a in 0..3 {
            src_c[a] *= inv_n;
            tgt_c[a] *= inv_n;
        }

        let mut cross = 0.0;
        let mut dot = 0.0;
        for c in &corrs {
            let sx = c.source_transformed[0] - src_c[0];
            let sy = c.source_transformed[1] - src_c[1];
            let tx = c.target[0] - tgt_c[0];
            let ty = c.target[1] - tgt_c[1];
            cross += sx * ty - sy * tx;
            dot += sx * tx + sy * ty;
        }
        let delta_yaw = cross.atan2(dot);
        let (sine, cosine) = delta_yaw.sin_cos();
        let mut delta = pose_with_rpy(LtMapOptPose::identity(), 0.0, 0.0, delta_yaw);
        delta.x = tgt_c[0] - (cosine * src_c[0] - sine * src_c[1]);
        delta.y = tgt_c[1] - (sine * src_c[0] + cosine * src_c[1]);
        delta.z = tgt_c[2] - src_c[2];

        let mut updated = compose_pose(delta, current);
        let updated_yaw = pose_rpy(updated)[2];
        updated = pose_with_rpy(updated, seed_rpy[0], seed_rpy[1], updated_yaw);
        current = updated;
        result.iterations = iter + 1;
        if delta.x.hypot(delta.y) < 1.0e-4 && delta.z.abs() < 1.0e-4 && delta_yaw.abs() < 1.0e-5 {
            break;
        }
    }

    find_correspondences(
        source,
        prepared_target,
        current,
        options.max_correspondence_distance_m,
        &mut corrs,
    );
    let untrimmed_inliers = corrs.len();
    result.inlier_ratio = if source.is_empty() {
        0.0
    } else {
        (untrimmed_inliers as f64) / (source.len() as f64)
    };
    trim_correspondences(&mut corrs, options, true);
    result.inliers = corrs.len();
    if corrs.len() < options.min_inliers {
        result.reason_code = REASON_INSUFFICIENT_FINAL_INLIERS;
        return result;
    }

    // Refine with the same signed point-to-plane objective used for factor information.
    let mut ref_samples = Vec::with_capacity(corrs.len());
    let mut ref_used = vec![0u8; target.len()];
    for c in &corrs {
        if c.target_index >= prepared_target.normals.len()
            || ref_used[c.target_index] != 0
            || !prepared_target.normals[c.target_index].valid
        {
            continue;
        }
        ref_used[c.target_index] = 1;
        ref_samples.push(LtMapOptPlaneSample {
            source: c.source,
            target: c.target,
            normal: prepared_target.normals[c.target_index].unit,
        });
    }
    if !ref_samples.is_empty() {
        let (refinement, _) = refine_plane_information(&ref_samples, current, 3);
        if refinement.valid != 0 {
            current = refinement.transform;
            find_correspondences(
                source,
                prepared_target,
                current,
                options.max_correspondence_distance_m,
                &mut corrs,
            );
            result.inlier_ratio = (corrs.len() as f64) / (source.len() as f64);
            trim_correspondences(&mut corrs, options, true);
            result.inliers = corrs.len();
            if corrs.len() < options.min_inliers {
                result.reason_code = REASON_INSUFFICIENT_REFINED_INLIERS;
                return result;
            }
        }
    }

    let mut sq_err = 0.0;
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    for c in &corrs {
        sq_err += c.distance_sq;
        min_x = min_x.min(c.target[0]);
        max_x = max_x.max(c.target[0]);
        min_y = min_y.min(c.target[1]);
        max_y = max_y.max(c.target[1]);
        min_z = min_z.min(c.target[2]);
        max_z = max_z.max(c.target[2]);
    }
    let percentile = |frac: f64| -> f64 {
        if corrs.is_empty() {
            return -1.0;
        }
        let idx = ((frac * ((corrs.len() - 1) as f64)).floor() as usize).min(corrs.len() - 1);
        corrs[idx].distance_sq.sqrt()
    };
    result.rmse_m = (sq_err / (corrs.len() as f64)).sqrt();
    result.p50_m = percentile(0.50);
    result.p95_m = percentile(0.95);
    result.xy_span_m = (max_x - min_x).hypot(max_y - min_y);
    result.z_span_m = max_z - min_z;

    let mut planar_corrs: Vec<&Correspondence> = Vec::with_capacity(corrs.len());
    let mut used_target = vec![0u8; target.len()];
    let mut planar_centroid = [0.0; 2];
    for c in &corrs {
        if c.target_index >= prepared_target.normals.len()
            || used_target[c.target_index] != 0
            || !prepared_target.normals[c.target_index].valid
        {
            continue;
        }
        used_target[c.target_index] = 1;
        planar_corrs.push(c);
        planar_centroid[0] += c.source_transformed[0];
        planar_centroid[1] += c.source_transformed[1];
    }
    result.planar_inliers = planar_corrs.len();
    result.planar_inlier_ratio = if corrs.is_empty() {
        0.0
    } else {
        (result.planar_inliers as f64) / (corrs.len() as f64)
    };
    if !planar_corrs.is_empty() {
        let inv_p = 1.0 / (planar_corrs.len() as f64);
        planar_centroid[0] *= inv_p;
        planar_centroid[1] *= inv_p;
        let mut lever_sq = 0.0;
        for c in &planar_corrs {
            let dx = c.source_transformed[0] - planar_centroid[0];
            let dy = c.source_transformed[1] - planar_centroid[1];
            lever_sq += dx * dx + dy * dy;
        }
        let lever = (lever_sq * inv_p).sqrt().max(0.5);
        let mut plane_hessian = [[0.0; 4]; 4];
        for c in &planar_corrs {
            let n = prepared_target.normals[c.target_index].unit;
            let cx = c.source_transformed[0] - planar_centroid[0];
            let cy = c.source_transformed[1] - planar_centroid[1];
            let j = [(-n[0] * cy + n[1] * cx) / lever, n[0], n[1], n[2]];
            for row in 0..4 {
                for col in row..4 {
                    plane_hessian[row][col] += j[row] * j[col] * inv_p;
                    plane_hessian[col][row] = plane_hessian[row][col];
                }
            }
        }
        if let Some((evals, evecs)) = sym_eigen(&plane_hessian) {
            result.point_to_plane_eigenvalues = evals;
            for axis in 0..4 {
                result.point_to_plane_weak_mode[axis] = evecs[axis][0];
            }
            let min_e = evals[0];
            let max_e = evals[3];
            result.point_to_plane_condition = if min_e > 1.0e-12 {
                max_e / min_e
            } else {
                f64::INFINITY
            };
        } else {
            result.point_to_plane_condition = f64::INFINITY;
        }

        let info_samples: Vec<LtMapOptPlaneSample> = planar_corrs
            .iter()
            .map(|c| LtMapOptPlaneSample {
                source: c.source,
                target: c.target,
                normal: prepared_target.normals[c.target_index].unit,
            })
            .collect();
        let (info, _) = measure_plane_information(&info_samples, current);
        if info.valid != 0 {
            result.information_hessian = unflatten_mat4(&info.hessian);
            result.information_sigma = info.sigma;
            result.information_valid = true;
        }
    } else {
        result.point_to_plane_condition = f64::INFINITY;
    }

    result.transform = current;
    result.ok = true;
    result.reason_code = REASON_VERIFIED;
    result
}

pub(super) fn registration_passes(
    reg: &RegistrationResult,
    options: &LtMapOptLoopOptions,
    require_information: bool,
) -> Result<(), u32> {
    if !reg.ok {
        return Err(reg.reason_code);
    }
    if reg.inliers < options.min_inliers || reg.inlier_ratio < options.min_inlier_ratio {
        return Err(REASON_OVERLAP_GATE);
    }
    if !reg.rmse_m.is_finite()
        || reg.rmse_m > options.max_rmse_m
        || !reg.p95_m.is_finite()
        || reg.p95_m > options.max_p95_m
    {
        return Err(REASON_RESIDUAL_GATE);
    }
    if reg.xy_span_m < options.min_xy_span_m || reg.z_span_m < options.min_z_span_m {
        return Err(REASON_GEOMETRY_SPAN_GATE);
    }
    if reg.planar_inliers < options.min_planar_inliers
        || reg.planar_inlier_ratio < options.min_planar_inlier_ratio
    {
        return Err(REASON_INSUFFICIENT_PLANAR_CORRESPONDENCES);
    }
    if !reg.point_to_plane_eigenvalues[0].is_finite()
        || reg.point_to_plane_eigenvalues[0] < options.min_point_to_plane_eigenvalue
    {
        return Err(REASON_POINT_TO_PLANE_RANK_GATE);
    }
    if !reg.point_to_plane_condition.is_finite()
        || reg.point_to_plane_condition > options.max_point_to_plane_condition
    {
        return Err(REASON_POINT_TO_PLANE_CONDITION_GATE);
    }
    if require_information && !reg.information_valid {
        return Err(REASON_INFORMATION_NOISE_OR_RANK_GATE);
    }
    Ok(())
}

pub(super) fn registration_is_better(cand: &RegistrationResult, inc: &RegistrationResult) -> bool {
    if cand.inlier_ratio != inc.inlier_ratio {
        return cand.inlier_ratio > inc.inlier_ratio;
    }
    if cand.inliers != inc.inliers {
        return cand.inliers > inc.inliers;
    }
    if cand.p95_m != inc.p95_m {
        return cand.p95_m < inc.p95_m;
    }
    if cand.rmse_m != inc.rmse_m {
        return cand.rmse_m < inc.rmse_m;
    }
    if cand.point_to_plane_eigenvalues[0] != inc.point_to_plane_eigenvalues[0] {
        return cand.point_to_plane_eigenvalues[0] > inc.point_to_plane_eigenvalues[0];
    }
    if cand.point_to_plane_condition != inc.point_to_plane_condition {
        return cand.point_to_plane_condition < inc.point_to_plane_condition;
    }
    cand.iterations < inc.iterations
}

pub(super) fn copy_reg_diag(reg: &RegistrationResult, diag: &mut LtMapOptCandidateDiag) {
    diag.source_points = reg.source_points;
    diag.target_points = reg.target_points;
    diag.inliers = reg.inliers;
    diag.inlier_ratio = reg.inlier_ratio;
    diag.rmse_m = reg.rmse_m;
    diag.p50_m = reg.p50_m;
    diag.p95_m = reg.p95_m;
    diag.planar_inliers = reg.planar_inliers;
    diag.planar_inlier_ratio = reg.planar_inlier_ratio;
    diag.point_to_plane_eigenvalues = reg.point_to_plane_eigenvalues;
    diag.point_to_plane_weak_mode = reg.point_to_plane_weak_mode;
    diag.point_to_plane_condition = reg.point_to_plane_condition;
    diag.iterations = reg.iterations;
}

pub(super) struct VerifiedCandidate {
    pub(super) constraint: LtMapOptEdge,
    pub(super) diagnostic_index: usize,
    pub(super) correction: LtMapOptPose,
}

pub(super) fn verify_candidate_inner<'a, F: Fn() -> &'a PreparedCloud>(
    candidate: &Candidate,
    poses: &[LtMapOptPose],
    prepared_target: &PreparedCloud,
    source: &[LtMapOptPoint],
    prepare_source: F,
    options: &LtMapOptLoopOptions,
    diag: &mut LtMapOptCandidateDiag,
) -> Option<VerifiedCandidate> {
    diag.from_index = candidate.from_index;
    diag.to_index = candidate.to_index;
    diag.descriptor_score = candidate.descriptor_score;
    diag.descriptor_margin = candidate.descriptor_margin;
    diag.descriptor_yaw_margin = candidate.descriptor_yaw_margin;

    let map_body_from = poses[candidate.from_index];
    let map_body_to = poses[candidate.to_index];
    let gravity_seed = between_poses(map_gravity_pose(map_body_from), map_gravity_pose(map_body_to));
    let seed_gravity_yaw = pose_rpy(gravity_seed)[2];

    let mut hypotheses = candidate.yaw_hypotheses.clone();
    hypotheses.push(YawHypothesis {
        score: candidate.descriptor_score,
        yaw_rad: seed_gravity_yaw,
        shift: 0,
    });
    hypotheses.sort_by(|lhs, rhs| {
        if lhs.score != rhs.score {
            rhs.score.total_cmp(&lhs.score)
        } else {
            lhs.yaw_rad.total_cmp(&rhs.yaw_rad)
        }
    });

    let mut best: Option<(RegistrationResult, f64)> = None;
    let mut best_rej: Option<(RegistrationResult, f64, u32)> = None;
    let mut used_yaw_bins: BTreeSet<i32> = BTreeSet::new();
    for hyp in &hypotheses {
        let yaw_key = (hyp.yaw_rad * 1000.0).round() as i32;
        if !used_yaw_bins.insert(yaw_key) {
            continue;
        }
        let initial = pose_with_rpy(gravity_seed, 0.0, 0.0, hyp.yaw_rad);
        let reg = register_4dof(source, prepared_target, initial, options);
        if !reg.ok {
            continue;
        }
        match registration_passes(&reg, options, true) {
            Err(rej_code) => {
                if best_rej
                    .as_ref()
                    .map_or(true, |(inc, _, _)| registration_is_better(&reg, inc))
                {
                    best_rej = Some((reg, hyp.yaw_rad, rej_code));
                }
            }
            Ok(()) => {
                if best
                    .as_ref()
                    .map_or(true, |(inc, _)| registration_is_better(&reg, inc))
                {
                    best = Some((reg, hyp.yaw_rad));
                }
            }
        }
    }

    let Some((best_reg, best_yaw)) = best else {
        if let Some((rej, rej_yaw, rej_code)) = best_rej {
            diag.yaw_hypothesis_rad = rej_yaw;
            copy_reg_diag(&rej, diag);
            diag.reason_code = rej_code;
        } else {
            diag.reason_code = REASON_REGISTRATION_FAILED;
        }
        return None;
    };

    diag.yaw_hypothesis_rad = best_yaw;
    copy_reg_diag(&best_reg, diag);

    let body_meas = gravity_measurement_to_body(best_reg.transform, map_body_from, map_body_to);
    let corrected_to = compose_pose(map_body_from, body_meas);
    let corr_xy = (corrected_to.x - map_body_to.x).hypot(corrected_to.y - map_body_to.y);
    let corr_z = (corrected_to.z - map_body_to.z).abs();
    let corr_yaw = pose_yaw_difference(corrected_to, map_body_to);
    diag.correction_xy_m = corr_xy;
    diag.correction_z_m = corr_z;
    diag.correction_yaw_rad = corr_yaw;
    if corr_xy > options.max_correction_xy_m
        || corr_z > options.max_correction_z_m
        || corr_yaw > options.max_correction_yaw_rad
    {
        diag.reason_code = REASON_CORRECTION_GATE;
        return None;
    }

    let prepared_source = prepare_source();
    let target_points = &prepared_target.points;
    let mut rev_best: Option<RegistrationResult> = None;
    let mut rev_rej: Option<(RegistrationResult, u32)> = None;
    let mut used_rev_bins: BTreeSet<i32> = BTreeSet::new();
    for hyp in &hypotheses {
        let fwd_init = pose_with_rpy(gravity_seed, 0.0, 0.0, hyp.yaw_rad);
        let rev_init = inverse_pose(fwd_init);
        let rev_yaw = pose_rpy(rev_init)[2];
        let yaw_key = (rev_yaw * 1000.0).round() as i32;
        if !used_rev_bins.insert(yaw_key) {
            continue;
        }
        let reg = register_4dof(target_points, prepared_source, rev_init, options);
        if !reg.ok {
            continue;
        }
        match registration_passes(&reg, options, false) {
            Err(rej_code) => {
                if rev_rej
                    .as_ref()
                    .map_or(true, |(inc, _)| registration_is_better(&reg, inc))
                {
                    rev_rej = Some((reg, rej_code));
                }
            }
            Ok(()) => {
                if rev_best
                    .as_ref()
                    .map_or(true, |inc| registration_is_better(&reg, inc))
                {
                    rev_best = Some(reg);
                }
            }
        }
    }

    let Some(reverse_reg) = rev_best else {
        diag.reason_code = rev_rej
            .map(|(_, code)| to_reverse_reason(code))
            .unwrap_or(REASON_REVERSE_REGISTRATION_FAILED);
        return None;
    };

    let round_trip = compose_pose(best_reg.transform, reverse_reg.transform);
    let identity = LtMapOptPose::identity();
    diag.inverse_translation_error_m = pose_translation_distance(round_trip, identity);
    diag.inverse_yaw_error_rad = pose_yaw_difference(round_trip, identity);
    if diag.inverse_translation_error_m > options.max_inverse_translation_m
        || diag.inverse_yaw_error_rad > options.max_inverse_yaw_rad
    {
        diag.reason_code = REASON_INVERSE_CONSISTENCY_GATE;
        return None;
    }

    let info_upper = body_right_information_upper(
        &best_reg.information_hessian,
        best_reg.information_sigma,
        best_reg.transform,
        gravity_body_pose(map_body_to),
    );
    if !valid_information_upper(&info_upper) {
        diag.reason_code = REASON_INVALID_GRAPH_INFORMATION;
        return None;
    }

    let constraint = LtMapOptEdge {
        from_index: candidate.from_index,
        to_index: candidate.to_index,
        pose_from_to: body_meas,
        information_upper: info_upper,
        robust_kernel: LT_MAP_OPT_KERNEL_L2,
        _pad: 0,
        robust_delta: 0.0,
    };
    let correction = compose_pose(corrected_to, inverse_pose(map_body_to));
    Some(VerifiedCandidate {
        constraint,
        diagnostic_index: 0,
        correction,
    })
}

/// Verify a single sequential (or bridge) edge using pre-built target and lazily built source.
pub fn verify_sequential_prepared(
    from_index: usize,
    to_index: usize,
    poses: &[LtMapOptPose],
    prepared_target: &PreparedCloud,
    prepared_source: &PreparedCloud,
    options: &LtMapOptLoopOptions,
) -> (Option<LtMapOptEdge>, LtMapOptCandidateDiag) {
    let mut diag = LtMapOptCandidateDiag::default();
    let cand = Candidate {
        from_index,
        to_index,
        descriptor_score: 0.0,
        descriptor_margin: 0.0,
        descriptor_yaw_margin: 0.0,
        yaw_hypotheses: Vec::new(),
    };
    let verified = verify_candidate_inner(
        &cand,
        poses,
        prepared_target,
        &prepared_source.points,
        || prepared_source,
        options,
        &mut diag,
    );
    (verified.map(|v| v.constraint), diag)
}

/// Verify a single sequential edge where source `PreparedCloud` is built lazily ONLY if forward passes.
pub fn verify_sequential_lazy(
    from_index: usize,
    to_index: usize,
    poses: &[LtMapOptPose],
    prepared_target: &PreparedCloud,
    source_gravity_points: &[LtMapOptPoint],
    options: &LtMapOptLoopOptions,
) -> (Option<LtMapOptEdge>, LtMapOptCandidateDiag) {
    let mut diag = LtMapOptCandidateDiag::default();
    let cand = Candidate {
        from_index,
        to_index,
        descriptor_score: 0.0,
        descriptor_margin: 0.0,
        descriptor_yaw_margin: 0.0,
        yaw_hypotheses: Vec::new(),
    };
    let lazy_source: OnceLock<PreparedCloud> = OnceLock::new();
    let verified = verify_candidate_inner(
        &cand,
        poses,
        prepared_target,
        source_gravity_points,
        || lazy_source.get_or_init(|| PreparedCloud::build(source_gravity_points.to_vec(), options)),
        options,
        &mut diag,
    );
    (verified.map(|v| v.constraint), diag)
}
