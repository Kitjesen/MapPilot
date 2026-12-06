use nalgebra::{Matrix3, Matrix6, Vector3};

use crate::ffi::optimizer_config_is_valid;
use crate::math::{
    build_ct_gicp_target_voxel_index, ct_gicp_mahalanobis, ct_gicp_voxel_coord,
    empty_two_pose_linearization, normalized_normal, CachedTimeEvaluation, CtGicpVoxelCoord,
    EndpointPerturbations, FxHashMap,
};
use crate::types::{
    CalibrationKernelError, CtGicpCorrespondence, CtGicpSourcePoint, CtGicpTargetPoint,
    CtIcpCorrespondence, CtIcpLinearization, Pose3, TwoPoseOptimizationResult,
    TwoPoseOptimizerConfig,
};
use crate::{Matrix12, Matrix3x6, Vector12, Vector6, DEFAULT_DERIVATIVE_EPS};

pub fn ct_icp_residual(pose: Pose3, correspondence: CtIcpCorrespondence) -> f64 {
    let source = Vector3::from_row_slice(&correspondence.source_xyz);
    let target = Vector3::from_row_slice(&correspondence.target_xyz);
    let normal = normalized_normal(correspondence);
    normal.dot(&(pose.transform_point(&source) - target))
}

pub fn ct_gicp_residual_vector(pose: Pose3, correspondence: CtGicpCorrespondence) -> Vector3<f64> {
    let source = Vector3::from_row_slice(&correspondence.source_xyz);
    let target = Vector3::from_row_slice(&correspondence.target_xyz);
    pose.transform_point(&source) - target
}

pub fn build_ct_gicp_nearest_neighbor_correspondences(
    pose0: Pose3,
    pose1: Pose3,
    sources: &[CtGicpSourcePoint],
    targets: &[CtGicpTargetPoint],
    max_correspondence_distance: f64,
) -> Result<Vec<CtGicpCorrespondence>, CalibrationKernelError> {
    if !max_correspondence_distance.is_finite() || max_correspondence_distance <= 0.0 {
        return Err(CalibrationKernelError::InvalidCorrespondence(0));
    }
    if sources.is_empty() || targets.is_empty() {
        return Err(CalibrationKernelError::EmptyCorrespondences);
    }

    let target_index = build_ct_gicp_target_voxel_index(targets, max_correspondence_distance)?;
    let mut correspondences = Vec::with_capacity(sources.len());
    build_ct_gicp_correspondences_with_index(
        pose0,
        pose1,
        sources,
        targets,
        &target_index,
        max_correspondence_distance,
        &mut correspondences,
    )?;
    Ok(correspondences)
}

pub(crate) fn build_ct_gicp_correspondences_with_index(
    pose0: Pose3,
    pose1: Pose3,
    sources: &[CtGicpSourcePoint],
    targets: &[CtGicpTargetPoint],
    target_index: &FxHashMap<CtGicpVoxelCoord, Vec<usize>>,
    max_correspondence_distance: f64,
    correspondences: &mut Vec<CtGicpCorrespondence>,
) -> Result<(), CalibrationKernelError> {
    correspondences.clear();
    let max_distance_sq = max_correspondence_distance * max_correspondence_distance;
    let delta01 = pose0.between(pose1).log();
    let mut pose_cache: FxHashMap<u64, Pose3> = FxHashMap::default();

    for (source_index, source) in sources.iter().copied().enumerate() {
        if !source.is_valid() {
            return Err(CalibrationKernelError::InvalidCorrespondence(source_index));
        }

        let source_point = Vector3::from_row_slice(&source.xyz);
        let time = source.time.clamp(0.0, 1.0);
        let pose = *pose_cache
            .entry(time.to_bits())
            .or_insert_with(|| pose0.compose(Pose3::exp(&(delta01 * time))));
        let transformed_source = pose.transform_point(&source_point);
        let Some(center_coord) =
            ct_gicp_voxel_coord(&transformed_source, max_correspondence_distance)
        else {
            return Err(CalibrationKernelError::InvalidCorrespondence(source_index));
        };

        let mut best_target_index: Option<usize> = None;
        let mut best_distance_sq = f64::INFINITY;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    let coord = (
                        center_coord.0 + dx,
                        center_coord.1 + dy,
                        center_coord.2 + dz,
                    );
                    let Some(candidate_indices) = target_index.get(&coord) else {
                        continue;
                    };
                    for &target_idx in candidate_indices {
                        let target = Vector3::from_row_slice(&targets[target_idx].xyz);
                        let distance_sq = (transformed_source - target).norm_squared();
                        if distance_sq <= max_distance_sq && distance_sq < best_distance_sq {
                            best_distance_sq = distance_sq;
                            best_target_index = Some(target_idx);
                        }
                    }
                }
            }
        }

        if let Some(target_idx) = best_target_index {
            let target = targets[target_idx];
            let Some(correspondence) = CtGicpCorrespondence::try_new(
                source.time,
                source.xyz,
                target.xyz,
                source.cov_row_major,
                target.cov_row_major,
            ) else {
                return Err(CalibrationKernelError::InvalidCorrespondence(source_index));
            };
            correspondences.push(correspondence);
        }
    }

    Ok(())
}

pub fn linearize_ct_icp_fixed_correspondences(
    pose0: Pose3,
    pose1: Pose3,
    correspondences: &[CtIcpCorrespondence],
) -> Result<CtIcpLinearization, CalibrationKernelError> {
    linearize_ct_icp_fixed_correspondences_with_step(
        pose0,
        pose1,
        correspondences,
        DEFAULT_DERIVATIVE_EPS,
    )
}

pub fn linearize_ct_icp_fixed_correspondences_with_step(
    pose0: Pose3,
    pose1: Pose3,
    correspondences: &[CtIcpCorrespondence],
    derivative_eps: f64,
) -> Result<CtIcpLinearization, CalibrationKernelError> {
    if !pose0.t_xyz.iter().all(|value| value.is_finite())
        || !pose0.q_wxyz.iter().all(|value| value.is_finite())
        || !pose1.t_xyz.iter().all(|value| value.is_finite())
        || !pose1.q_wxyz.iter().all(|value| value.is_finite())
    {
        return Err(CalibrationKernelError::InvalidPose);
    }
    if correspondences.is_empty() {
        return Err(CalibrationKernelError::EmptyCorrespondences);
    }
    if !derivative_eps.is_finite() || derivative_eps <= 0.0 {
        return Err(CalibrationKernelError::InvalidDerivativeStep);
    }

    let mut output = empty_two_pose_linearization();
    let delta01 = pose0.between(pose1).log();
    let perturbations = EndpointPerturbations::new(pose0, pose1, derivative_eps);
    let mut sample_cache: FxHashMap<u64, CachedTimeEvaluation> = FxHashMap::default();

    for (index, correspondence) in correspondences.iter().copied().enumerate() {
        if !correspondence.is_valid() {
            return Err(CalibrationKernelError::InvalidCorrespondence(index));
        }
        let source = Vector3::from_row_slice(&correspondence.source_xyz);
        let target = Vector3::from_row_slice(&correspondence.target_xyz);
        let normal = normalized_normal(correspondence);
        let time = correspondence.time.clamp(0.0, 1.0);
        let sample = *sample_cache.entry(time.to_bits()).or_insert_with(|| {
            let pose = pose0.compose(Pose3::exp(&(delta01 * time)));
            CachedTimeEvaluation {
                pose,
                rotation: pose.rotation_matrix(),
                derivatives: perturbations.derivatives_at(time),
            }
        });
        let transformed = sample.pose.transform_point(&source);
        let residual = normal.dot(&(transformed - target));

        let mut j0 = Vector6::zeros();
        let mut j1 = Vector6::zeros();
        for dim in 0..6 {
            let d0 = sample.derivatives.pose0[dim].transform_direction(&source);
            let d1 = sample.derivatives.pose1[dim].transform_direction(&source);
            j0[dim] = normal.dot(&d0);
            j1[dim] = normal.dot(&d1);
        }

        output.cost += 0.5 * residual * residual;
        output.h00 += j0 * j0.transpose();
        output.h01 += j0 * j1.transpose();
        output.h11 += j1 * j1.transpose();
        output.gradient0 += j0 * residual;
        output.gradient1 += j1 * residual;
        output.used_correspondences += 1;
    }

    output.rhs0 = -output.gradient0;
    output.rhs1 = -output.gradient1;
    Ok(output)
}

pub fn linearize_ct_gicp_fixed_correspondences(
    pose0: Pose3,
    pose1: Pose3,
    correspondences: &[CtGicpCorrespondence],
) -> Result<CtIcpLinearization, CalibrationKernelError> {
    linearize_ct_gicp_fixed_correspondences_with_step(
        pose0,
        pose1,
        correspondences,
        DEFAULT_DERIVATIVE_EPS,
    )
}

pub fn linearize_ct_gicp_fixed_correspondences_with_step(
    pose0: Pose3,
    pose1: Pose3,
    correspondences: &[CtGicpCorrespondence],
    derivative_eps: f64,
) -> Result<CtIcpLinearization, CalibrationKernelError> {
    if !pose0.t_xyz.iter().all(|value| value.is_finite())
        || !pose0.q_wxyz.iter().all(|value| value.is_finite())
        || !pose1.t_xyz.iter().all(|value| value.is_finite())
        || !pose1.q_wxyz.iter().all(|value| value.is_finite())
    {
        return Err(CalibrationKernelError::InvalidPose);
    }
    if correspondences.is_empty() {
        return Err(CalibrationKernelError::EmptyCorrespondences);
    }
    if !derivative_eps.is_finite() || derivative_eps <= 0.0 {
        return Err(CalibrationKernelError::InvalidDerivativeStep);
    }

    let mut output = empty_two_pose_linearization();
    let delta01 = pose0.between(pose1).log();
    let perturbations = EndpointPerturbations::new(pose0, pose1, derivative_eps);
    let mut sample_cache: FxHashMap<u64, CachedTimeEvaluation> = FxHashMap::default();

    for (index, correspondence) in correspondences.iter().copied().enumerate() {
        if !correspondence.is_valid() {
            return Err(CalibrationKernelError::InvalidCorrespondence(index));
        }
        let source = Vector3::from_row_slice(&correspondence.source_xyz);
        let target = Vector3::from_row_slice(&correspondence.target_xyz);
        let time = correspondence.time.clamp(0.0, 1.0);
        let sample = *sample_cache.entry(time.to_bits()).or_insert_with(|| {
            let pose = pose0.compose(Pose3::exp(&(delta01 * time)));
            CachedTimeEvaluation {
                pose,
                rotation: pose.rotation_matrix(),
                derivatives: perturbations.derivatives_at(time),
            }
        });
        let transformed = sample.pose.transform_point(&source);
        let residual = transformed - target;
        let mahalanobis = ct_gicp_mahalanobis(sample.rotation, correspondence)
            .ok_or(CalibrationKernelError::InvalidCovariance(index))?;
        let mahalanobis_residual = mahalanobis * residual;

        let mut j0 = Matrix3x6::zeros();
        let mut j1 = Matrix3x6::zeros();
        for dim in 0..6 {
            let d0 = sample.derivatives.pose0[dim].transform_direction(&source);
            let d1 = sample.derivatives.pose1[dim].transform_direction(&source);
            j0.column_mut(dim).copy_from(&d0);
            j1.column_mut(dim).copy_from(&d1);
        }

        let mh_j0 = mahalanobis * j0;
        let mh_j1 = mahalanobis * j1;
        output.cost += 0.5 * residual.dot(&mahalanobis_residual);
        output.h00 += j0.transpose() * mh_j0;
        output.h01 += j0.transpose() * mh_j1;
        output.h11 += j1.transpose() * mh_j1;
        output.gradient0 += j0.transpose() * mahalanobis_residual;
        output.gradient1 += j1.transpose() * mahalanobis_residual;
        output.used_correspondences += 1;
    }

    output.rhs0 = -output.gradient0;
    output.rhs1 = -output.gradient1;
    Ok(output)
}

pub(crate) fn ct_gicp_data_cost(
    pose0: Pose3,
    pose1: Pose3,
    correspondences: &[CtGicpCorrespondence],
) -> Result<f64, CalibrationKernelError> {
    if !pose0.t_xyz.iter().all(|value| value.is_finite())
        || !pose0.q_wxyz.iter().all(|value| value.is_finite())
        || !pose1.t_xyz.iter().all(|value| value.is_finite())
        || !pose1.q_wxyz.iter().all(|value| value.is_finite())
    {
        return Err(CalibrationKernelError::InvalidPose);
    }
    if correspondences.is_empty() {
        return Err(CalibrationKernelError::EmptyCorrespondences);
    }

    let delta01 = pose0.between(pose1).log();
    let mut pose_cache: FxHashMap<u64, (Pose3, Matrix3<f64>)> = FxHashMap::default();
    let mut cost = 0.0;

    for (index, correspondence) in correspondences.iter().copied().enumerate() {
        if !correspondence.is_valid() {
            return Err(CalibrationKernelError::InvalidCorrespondence(index));
        }
        let source = Vector3::from_row_slice(&correspondence.source_xyz);
        let target = Vector3::from_row_slice(&correspondence.target_xyz);
        let time = correspondence.time.clamp(0.0, 1.0);
        let (pose, rotation) = *pose_cache.entry(time.to_bits()).or_insert_with(|| {
            let interpolated = pose0.compose(Pose3::exp(&(delta01 * time)));
            (interpolated, interpolated.rotation_matrix())
        });
        let transformed = pose.transform_point(&source);
        let residual = transformed - target;
        let mahalanobis = ct_gicp_mahalanobis(rotation, correspondence)
            .ok_or(CalibrationKernelError::InvalidCovariance(index))?;
        let mahalanobis_residual = mahalanobis * residual;
        cost += 0.5 * residual.dot(&mahalanobis_residual);
    }

    Ok(cost)
}

pub fn optimize_ct_gicp_two_pose(
    initial_pose0: Pose3,
    initial_pose1: Pose3,
    prior_pose0: Pose3,
    between_measurement: Pose3,
    correspondences: &[CtGicpCorrespondence],
    config: TwoPoseOptimizerConfig,
) -> Result<TwoPoseOptimizationResult, CalibrationKernelError> {
    if correspondences.is_empty() {
        return Err(CalibrationKernelError::EmptyCorrespondences);
    }
    if !optimizer_config_is_valid(config) {
        return Err(CalibrationKernelError::InvalidDerivativeStep);
    }

    let mut pose0 = initial_pose0;
    let mut pose1 = initial_pose1;
    let mut lambda = config.initial_lambda;
    let mut iterations = 0;
    let mut accepted_steps = 0;

    let initial_linearization = linearize_ct_gicp_two_pose_problem(
        pose0,
        pose1,
        prior_pose0,
        between_measurement,
        correspondences,
        config,
    )?;
    let initial_cost = initial_linearization.cost;
    let mut current_cost = initial_cost;
    let mut cached_system: Option<(Matrix12, Vector12)> = Some((
        initial_linearization.hessian_12x12(),
        initial_linearization.rhs_12(),
    ));

    for _ in 0..config.max_iterations {
        iterations += 1;
        let (base_hessian, rhs) = match cached_system {
            Some(system) => system,
            None => {
                let linearization = linearize_ct_gicp_two_pose_problem(
                    pose0,
                    pose1,
                    prior_pose0,
                    between_measurement,
                    correspondences,
                    config,
                )?;
                let system = (linearization.hessian_12x12(), linearization.rhs_12());
                cached_system = Some(system);
                system
            }
        };

        let mut hessian = base_hessian;
        for idx in 0..12 {
            hessian[(idx, idx)] += lambda * hessian[(idx, idx)].abs().max(1.0);
        }
        let Some(step) = hessian.lu().solve(&rhs) else {
            return Err(CalibrationKernelError::LinearSolveFailed);
        };
        if !step.iter().all(|value| value.is_finite()) {
            return Err(CalibrationKernelError::LinearSolveFailed);
        }
        if step.norm() <= config.step_tolerance {
            break;
        }

        let step0 = Vector6::from_iterator(step.fixed_rows::<6>(0).iter().copied());
        let step1 = Vector6::from_iterator(step.fixed_rows::<6>(6).iter().copied());
        let candidate0 = pose0.retract(&step0);
        let candidate1 = pose1.retract(&step1);
        let candidate_cost = two_pose_problem_cost(
            candidate0,
            candidate1,
            prior_pose0,
            between_measurement,
            correspondences,
            config,
        )?;

        if candidate_cost.is_finite() && candidate_cost < current_cost {
            let decrease = current_cost - candidate_cost;
            pose0 = candidate0;
            pose1 = candidate1;
            current_cost = candidate_cost;
            accepted_steps += 1;
            cached_system = None;
            lambda = (lambda / config.lambda_factor).max(1e-12);
            let scale = initial_cost.abs().max(1.0);
            if decrease / scale <= config.relative_cost_tolerance {
                break;
            }
        } else {
            lambda = (lambda * config.lambda_factor).min(1e12);
        }
    }

    Ok(TwoPoseOptimizationResult {
        pose0,
        pose1,
        initial_cost,
        final_cost: current_cost,
        iterations,
        accepted_steps,
        last_lambda: lambda,
        used_correspondences: correspondences.len(),
    })
}

pub fn optimize_ct_gicp_dynamic_two_pose(
    initial_pose0: Pose3,
    initial_pose1: Pose3,
    prior_pose0: Pose3,
    between_measurement: Pose3,
    sources: &[CtGicpSourcePoint],
    targets: &[CtGicpTargetPoint],
    max_correspondence_distance: f64,
    outer_iterations: usize,
    config: TwoPoseOptimizerConfig,
) -> Result<TwoPoseOptimizationResult, CalibrationKernelError> {
    if outer_iterations == 0 {
        return Err(CalibrationKernelError::InvalidDerivativeStep);
    }
    if !max_correspondence_distance.is_finite() || max_correspondence_distance <= 0.0 {
        return Err(CalibrationKernelError::InvalidCorrespondence(0));
    }
    if sources.is_empty() || targets.is_empty() {
        return Err(CalibrationKernelError::EmptyCorrespondences);
    }

    // Targets are immutable across outer iterations; build the spatial index once.
    let target_index = build_ct_gicp_target_voxel_index(targets, max_correspondence_distance)?;
    let mut correspondences = Vec::with_capacity(sources.len());

    let mut pose0 = initial_pose0;
    let mut pose1 = initial_pose1;
    let mut first_initial_cost: Option<f64> = None;
    let mut last_result: Option<TwoPoseOptimizationResult> = None;
    let mut total_iterations = 0usize;
    let mut total_accepted_steps = 0usize;

    for _ in 0..outer_iterations {
        build_ct_gicp_correspondences_with_index(
            pose0,
            pose1,
            sources,
            targets,
            &target_index,
            max_correspondence_distance,
            &mut correspondences,
        )?;
        if correspondences.is_empty() {
            return Err(CalibrationKernelError::EmptyCorrespondences);
        }

        let result = optimize_ct_gicp_two_pose(
            pose0,
            pose1,
            prior_pose0,
            between_measurement,
            &correspondences,
            config,
        )?;
        first_initial_cost.get_or_insert(result.initial_cost);
        total_iterations += result.iterations;
        total_accepted_steps += result.accepted_steps;
        pose0 = result.pose0;
        pose1 = result.pose1;
        last_result = Some(result);
    }

    let Some(last_result) = last_result else {
        return Err(CalibrationKernelError::InvalidDerivativeStep);
    };
    Ok(TwoPoseOptimizationResult {
        pose0,
        pose1,
        initial_cost: first_initial_cost.unwrap_or(last_result.initial_cost),
        final_cost: last_result.final_cost,
        iterations: total_iterations,
        accepted_steps: total_accepted_steps,
        last_lambda: last_result.last_lambda,
        used_correspondences: last_result.used_correspondences,
    })
}

pub(crate) fn linearize_ct_gicp_two_pose_problem(
    pose0: Pose3,
    pose1: Pose3,
    prior_pose0: Pose3,
    between_measurement: Pose3,
    correspondences: &[CtGicpCorrespondence],
    config: TwoPoseOptimizerConfig,
) -> Result<CtIcpLinearization, CalibrationKernelError> {
    let mut output = linearize_ct_gicp_fixed_correspondences_with_step(
        pose0,
        pose1,
        correspondences,
        config.derivative_eps,
    )?;
    add_pose0_prior_factor(
        &mut output,
        pose0,
        prior_pose0,
        config.prior_precision,
        config.derivative_eps,
    );
    add_between_factor(
        &mut output,
        pose0,
        pose1,
        between_measurement,
        config.between_precision,
        config.derivative_eps,
    );
    output.rhs0 = -output.gradient0;
    output.rhs1 = -output.gradient1;
    Ok(output)
}

pub(crate) fn two_pose_problem_cost(
    pose0: Pose3,
    pose1: Pose3,
    prior_pose0: Pose3,
    between_measurement: Pose3,
    correspondences: &[CtGicpCorrespondence],
    config: TwoPoseOptimizerConfig,
) -> Result<f64, CalibrationKernelError> {
    let mut cost = ct_gicp_data_cost(pose0, pose1, correspondences)?;
    if config.prior_precision != 0.0 {
        let prior_residual = prior_pose0.between(pose0).log();
        cost += 0.5 * config.prior_precision * prior_residual.norm_squared();
    }
    if config.between_precision != 0.0 {
        let between_residual = between_measurement.between(pose0.between(pose1)).log();
        cost += 0.5 * config.between_precision * between_residual.norm_squared();
    }
    Ok(cost)
}

pub(crate) fn add_pose0_prior_factor(
    output: &mut CtIcpLinearization,
    pose0: Pose3,
    prior_pose0: Pose3,
    precision: f64,
    eps: f64,
) {
    if precision == 0.0 {
        return;
    }
    let residual = prior_pose0.between(pose0).log();
    let mut j0 = Matrix6::zeros();
    for dim in 0..6 {
        let mut plus = Vector6::zeros();
        plus[dim] = eps;
        let mut minus = Vector6::zeros();
        minus[dim] = -eps;
        let residual_plus = prior_pose0.between(pose0.retract(&plus)).log();
        let residual_minus = prior_pose0.between(pose0.retract(&minus)).log();
        j0.column_mut(dim)
            .copy_from(&((residual_plus - residual_minus) / (2.0 * eps)));
    }
    output.cost += 0.5 * precision * residual.norm_squared();
    output.h00 += precision * j0.transpose() * j0;
    output.gradient0 += precision * j0.transpose() * residual;
}

pub(crate) fn add_between_factor(
    output: &mut CtIcpLinearization,
    pose0: Pose3,
    pose1: Pose3,
    between_measurement: Pose3,
    precision: f64,
    eps: f64,
) {
    if precision == 0.0 {
        return;
    }
    let residual = between_measurement.between(pose0.between(pose1)).log();
    let mut j0 = Matrix6::zeros();
    let mut j1 = Matrix6::zeros();
    for dim in 0..6 {
        let mut plus = Vector6::zeros();
        plus[dim] = eps;
        let mut minus = Vector6::zeros();
        minus[dim] = -eps;

        let residual0_plus = between_measurement
            .between(pose0.retract(&plus).between(pose1))
            .log();
        let residual0_minus = between_measurement
            .between(pose0.retract(&minus).between(pose1))
            .log();
        j0.column_mut(dim)
            .copy_from(&((residual0_plus - residual0_minus) / (2.0 * eps)));

        let residual1_plus = between_measurement
            .between(pose0.between(pose1.retract(&plus)))
            .log();
        let residual1_minus = between_measurement
            .between(pose0.between(pose1.retract(&minus)))
            .log();
        j1.column_mut(dim)
            .copy_from(&((residual1_plus - residual1_minus) / (2.0 * eps)));
    }
    output.cost += 0.5 * precision * residual.norm_squared();
    output.h00 += precision * j0.transpose() * j0;
    output.h01 += precision * j0.transpose() * j1;
    output.h11 += precision * j1.transpose() * j1;
    output.gradient0 += precision * j0.transpose() * residual;
    output.gradient1 += precision * j1.transpose() * residual;
}
