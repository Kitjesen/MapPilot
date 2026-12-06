use crate::ffi::*;
use crate::math::*;
use crate::solver::*;
use crate::types::*;
use crate::*;
use nalgebra::{Matrix3, UnitQuaternion, Vector3};

fn assert_close(actual: f64, expected: f64, tol: f64) {
    assert!(
        (actual - expected).abs() <= tol,
        "actual={actual} expected={expected} tol={tol}"
    );
}

fn assert_vec6_close(actual: &Vector6, expected: &Vector6, tol: f64) {
    for idx in 0..6 {
        assert_close(actual[idx], expected[idx], tol);
    }
}

fn sample_correspondence(time: f64) -> CtIcpCorrespondence {
    CtIcpCorrespondence::try_new(time, [1.0, 0.2, -0.1], [0.4, 0.1, 0.0], [0.3, -0.4, 0.5])
        .unwrap()
}

fn sample_gicp_correspondence(time: f64) -> CtGicpCorrespondence {
    CtGicpCorrespondence::try_new(
        time,
        [1.0, 0.2, -0.1],
        [0.4, 0.1, 0.0],
        diagonal_covariance([0.05, 0.08, 0.11]),
        diagonal_covariance([0.25, 0.5, 1.5]),
    )
    .unwrap()
}

fn diagonal_covariance(diagonal: [f64; 3]) -> [f64; 9] {
    [
        diagonal[0],
        0.0,
        0.0,
        0.0,
        diagonal[1],
        0.0,
        0.0,
        0.0,
        diagonal[2],
    ]
}

fn sample_source_point(time: f64, xyz: [f64; 3]) -> CtGicpSourcePoint {
    CtGicpSourcePoint::try_new(time, xyz, diagonal_covariance([0.05, 0.08, 0.11])).unwrap()
}

fn sample_target_point(xyz: [f64; 3]) -> CtGicpTargetPoint {
    CtGicpTargetPoint::try_new(xyz, diagonal_covariance([0.25, 0.5, 1.5])).unwrap()
}

fn identity_pose_ffi() -> CameraLidarPose3Ffi {
    CameraLidarPose3Ffi {
        t_xyz: [0.0, 0.0, 0.0],
        q_wxyz: [1.0, 0.0, 0.0, 0.0],
    }
}

fn empty_ffi_output() -> CameraLidarTwoPoseLinearizationFfi {
    CameraLidarTwoPoseLinearizationFfi {
        cost: 0.0,
        used_correspondences: 0,
        hessian_12x12_row_major: [0.0; 144],
        gradient_12: [0.0; 12],
        rhs_12: [0.0; 12],
    }
}

fn empty_optimizer_output() -> CameraLidarTwoPoseOptimizationResultFfi {
    CameraLidarTwoPoseOptimizationResultFfi {
        pose0: identity_pose_ffi(),
        pose1: identity_pose_ffi(),
        initial_cost: 0.0,
        final_cost: 0.0,
        iterations: 0,
        accepted_steps: 0,
        last_lambda: 0.0,
        used_correspondences: 0,
    }
}

fn empty_gicp_correspondence_ffi() -> CameraLidarCtGicpCorrespondenceFfi {
    CameraLidarCtGicpCorrespondenceFfi {
        time: 0.0,
        source_xyz: [0.0, 0.0, 0.0],
        target_xyz: [0.0, 0.0, 0.0],
        source_cov_row_major: diagonal_covariance([1.0, 1.0, 1.0]),
        target_cov_row_major: diagonal_covariance([1.0, 1.0, 1.0]),
    }
}

fn unconstrained_optimizer_config() -> TwoPoseOptimizerConfig {
    TwoPoseOptimizerConfig {
        max_iterations: 20,
        derivative_eps: DEFAULT_DERIVATIVE_EPS,
        initial_lambda: 1e-3,
        lambda_factor: 10.0,
        step_tolerance: 1e-9,
        relative_cost_tolerance: 1e-10,
        prior_precision: 0.0,
        between_precision: 0.0,
    }
}

fn unconstrained_optimizer_config_ffi() -> CameraLidarTwoPoseOptimizerConfigFfi {
    CameraLidarTwoPoseOptimizerConfigFfi {
        max_iterations: 20,
        derivative_eps: DEFAULT_DERIVATIVE_EPS,
        initial_lambda: 1e-3,
        lambda_factor: 10.0,
        step_tolerance: 1e-9,
        relative_cost_tolerance: 1e-10,
        prior_precision: 0.0,
        between_precision: 0.0,
    }
}

fn residual_for_perturb(
    pose0: Pose3,
    pose1: Pose3,
    correspondence: CtIcpCorrespondence,
    delta: &Vector6,
    first: bool,
) -> f64 {
    let next0 = if first { pose0.retract(delta) } else { pose0 };
    let next1 = if first { pose1 } else { pose1.retract(delta) };
    let pose = next0.interpolate_rt(next1, correspondence.time);
    ct_icp_residual(pose, correspondence)
}

fn gicp_cost_for_perturb(
    pose0: Pose3,
    pose1: Pose3,
    correspondence: CtGicpCorrespondence,
    delta: &Vector6,
    first: bool,
) -> f64 {
    let next0 = if first { pose0.retract(delta) } else { pose0 };
    let next1 = if first { pose1 } else { pose1.retract(delta) };
    let pose = next0.interpolate_rt(next1, correspondence.time);
    let residual = ct_gicp_residual_vector(pose, correspondence);
    let mahalanobis = ct_gicp_mahalanobis(pose.rotation_matrix(), correspondence).unwrap();
    0.5 * residual.dot(&(mahalanobis * residual))
}

#[test]
fn se3_exp_log_roundtrip() {
    let delta = Vector6::from_row_slice(&[0.12, -0.08, 0.04, 0.5, -0.2, 0.1]);
    let pose = Pose3::exp(&delta);
    assert_vec6_close(&pose.log(), &delta, 1e-9);
}

// Verify Jl * Jl_inv == I across zero, sub-threshold, threshold, and near-pi angles.
#[test]
fn so3_left_jacobian_inverse_identity() {
    let axis = Vector3::new(0.3, -0.5, 0.8).normalize();
    let angles = [
        0.0,
        1e-12,
        1.05e-8,
        1.2e-8,
        1e-6,
        1e-4,
        1e-2,
        1.0,
        std::f64::consts::PI - 1e-3,
    ];
    for theta in angles {
        let omega = axis * theta;
        let jl = left_jacobian_so3(&omega);
        let jl_inv = left_jacobian_so3_inverse(&omega);
        assert!(matrix3_is_finite(&jl), "non-finite Jl at theta={theta}");
        assert!(
            matrix3_is_finite(&jl_inv),
            "non-finite Jl_inv at theta={theta}"
        );
        assert_close((jl * jl_inv - Matrix3::identity()).norm(), 0.0, 1e-12);
        assert_close((jl_inv * jl - Matrix3::identity()).norm(), 0.0, 1e-12);
    }
}

// Verify Taylor and closed-form branches meet smoothly across SMALL_ANGLE_THRESHOLD (1e-4).
#[test]
fn so3_left_jacobian_threshold_smooth() {
    let axis = Vector3::new(-0.4, 0.7, 0.2).normalize();
    let below = axis * (SMALL_ANGLE_THRESHOLD - 1e-12);
    let above = axis * (SMALL_ANGLE_THRESHOLD + 1e-12);
    assert_close(
        (left_jacobian_so3(&below) - left_jacobian_so3(&above)).norm(),
        0.0,
        1e-11,
    );
    assert_close(
        (left_jacobian_so3_inverse(&below) - left_jacobian_so3_inverse(&above)).norm(),
        0.0,
        1e-11,
    );
}

// Verify Pose3::exp(Pose3::log(p)) == p across small, threshold, and near-pi rotations.
#[test]
fn se3_exp_log_small_and_large_angles() {
    let axis = Vector3::new(0.2, 0.6, -0.7).normalize();
    let trans = Vector3::new(1.5, -0.8, 2.3);
    let angles = [
        0.0,
        1e-12,
        1.05e-8,
        1.2e-8,
        1e-6,
        1e-4,
        1e-2,
        1.0,
        std::f64::consts::PI - 1e-3,
    ];
    for theta in angles {
        let omega = axis * theta;
        let pose = Pose3::from_parts(trans, UnitQuaternion::from_scaled_axis(omega));
        let logged = pose.log();
        assert!(
            logged.iter().all(|v| v.is_finite()),
            "non-finite Pose3::log at theta={theta}"
        );
        let recovered = Pose3::exp(&logged);
        assert_close((recovered.translation() - pose.translation()).norm(), 0.0, 1e-11);
        assert_close(
            (recovered.rotation_matrix() - pose.rotation_matrix()).norm(),
            0.0,
            1e-11,
        );
        assert_vec6_close(&recovered.log(), &logged, 1e-11);
    }
}

// Regression for central FD blowup/NaN when |theta - eps| hits ~1e-8 (eps = 1e-6).
#[test]
fn endpoint_fd_small_angle_stability() {
    let trans = Vector3::new(1.0, 2.0, -0.5);
    let t = 0.5;
    let coeff = 0.5 * t * (t - 1.0);
    for theta in [5e-7, 9.88e-7, 9.895e-7] {
        let pose0 = Pose3::identity();
        let pose1 = Pose3::from_parts(
            trans,
            UnitQuaternion::from_scaled_axis(Vector3::new(0.0, 0.0, theta)),
        );
        for dim in 0..6 {
            let d0 = finite_difference_endpoint_derivative(
                pose0,
                pose1,
                t,
                DEFAULT_DERIVATIVE_EPS,
                dim,
                true,
            );
            let d1 = finite_difference_endpoint_derivative(
                pose0,
                pose1,
                t,
                DEFAULT_DERIVATIVE_EPS,
                dim,
                false,
            );
            assert!(
                matrix3_is_finite(&d0.d_rotation)
                    && d0.d_translation.iter().all(|v| v.is_finite()),
                "non-finite pose0 FD at theta={theta} dim={dim}"
            );
            assert!(
                matrix3_is_finite(&d1.d_rotation)
                    && d1.d_translation.iter().all(|v| v.is_finite()),
                "non-finite pose1 FD at theta={theta} dim={dim}"
            );
            if dim < 3 {
                let mut basis = Vector3::zeros();
                basis[dim] = 1.0;
                let expected_dt = basis.cross(&trans) * coeff;
                let expected_dr = skew(&basis) * t;
                assert_close((d1.d_translation - expected_dt).norm(), 0.0, 1e-5);
                assert_close((d1.d_rotation - expected_dr).norm(), 0.0, 1e-5);
            }
        }
    }
}

#[test]
fn ct_icp_zero_residual_has_zero_cost_and_gradient() {
    let correspondence =
        CtIcpCorrespondence::try_new(0.0, [1.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0])
            .unwrap();

    let result = linearize_ct_icp_fixed_correspondences(
        Pose3::identity(),
        Pose3::identity(),
        &[correspondence],
    )
    .unwrap();

    assert_close(result.cost, 0.0, 1e-12);
    assert_close(result.gradient0.norm(), 0.0, 1e-12);
    assert_close(result.gradient1.norm(), 0.0, 1e-12);
}

#[test]
fn ct_icp_t0_translation_gradient_matches_point_to_plane_error() {
    let correspondence =
        CtIcpCorrespondence::try_new(0.0, [1.0, 0.0, 0.0], [0.0, 0.0, 0.0], [1.0, 0.0, 0.0])
            .unwrap();

    let result = linearize_ct_icp_fixed_correspondences(
        Pose3::identity(),
        Pose3::identity(),
        &[correspondence],
    )
    .unwrap();

    assert_close(result.cost, 0.5, 1e-10);
    assert_close(result.gradient0[3], 1.0, 1e-8);
    assert_close(result.rhs0[3], -1.0, 1e-8);
    assert_close(result.gradient1.norm(), 0.0, 1e-8);
    assert_close(result.h00[(3, 3)], 1.0, 1e-8);
}

#[test]
fn ct_interpolation_midpoint_reaches_translated_target() {
    let pose1 = Pose3::exp(&Vector6::from_row_slice(&[0.0, 0.0, 0.0, 2.0, 0.0, 0.0]));
    let correspondence =
        CtIcpCorrespondence::try_new(0.5, [0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0])
            .unwrap();
    let pose = Pose3::identity().interpolate_rt(pose1, 0.5);

    assert_close(ct_icp_residual(pose, correspondence), 0.0, 1e-12);
}

#[test]
fn ct_icp_jacobians_match_residual_finite_difference() {
    let pose0 = Pose3::exp(&Vector6::from_row_slice(&[
        0.05, -0.1, 0.02, 0.3, -0.2, 0.1,
    ]));
    let pose1 = Pose3::exp(&Vector6::from_row_slice(&[
        0.1, 0.04, -0.08, 0.7, 0.2, -0.1,
    ]));
    let correspondence = sample_correspondence(0.35);
    let result =
        linearize_ct_icp_fixed_correspondences(pose0, pose1, &[correspondence]).unwrap();
    let eps = 1e-6;

    for dim in 0..6 {
        let mut delta_plus = Vector6::zeros();
        delta_plus[dim] = eps;
        let mut delta_minus = Vector6::zeros();
        delta_minus[dim] = -eps;
        let fd0 = (residual_for_perturb(pose0, pose1, correspondence, &delta_plus, true)
            - residual_for_perturb(pose0, pose1, correspondence, &delta_minus, true))
            / (2.0 * eps);
        let fd1 = (residual_for_perturb(pose0, pose1, correspondence, &delta_plus, false)
            - residual_for_perturb(pose0, pose1, correspondence, &delta_minus, false))
            / (2.0 * eps);
        let residual =
            residual_for_perturb(pose0, pose1, correspondence, &Vector6::zeros(), true);
        assert_close(result.gradient0[dim], fd0 * residual, 1e-7);
        assert_close(result.gradient1[dim], fd1 * residual, 1e-7);
    }
}

#[test]
fn ct_icp_accumulates_symmetric_psd_hessian() {
    let pose0 = Pose3::exp(&Vector6::from_row_slice(&[
        0.01, 0.02, -0.03, 0.1, 0.0, 0.0,
    ]));
    let pose1 = Pose3::exp(&Vector6::from_row_slice(&[
        -0.02, 0.01, 0.04, 0.4, 0.1, -0.1,
    ]));
    let correspondences = [
        sample_correspondence(0.0),
        sample_correspondence(0.4),
        sample_correspondence(1.0),
    ];
    let result =
        linearize_ct_icp_fixed_correspondences(pose0, pose1, &correspondences).unwrap();
    let h = result.hessian_12x12();

    assert_eq!(result.used_correspondences, 3);
    assert_close((h - h.transpose()).norm(), 0.0, 1e-9);
    for idx in 0..12 {
        assert!(
            h[(idx, idx)] >= -1e-10,
            "negative diagonal {idx}: {}",
            h[(idx, idx)]
        );
    }
}

#[test]
fn ct_gicp_zero_residual_has_zero_cost_and_gradient() {
    let correspondence = CtGicpCorrespondence::try_new(
        0.0,
        [1.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        diagonal_covariance([0.1, 0.1, 0.1]),
        diagonal_covariance([0.2, 0.2, 0.2]),
    )
    .unwrap();

    let result = linearize_ct_gicp_fixed_correspondences(
        Pose3::identity(),
        Pose3::identity(),
        &[correspondence],
    )
    .unwrap();

    assert_close(result.cost, 0.0, 1e-12);
    assert_close(result.gradient0.norm(), 0.0, 1e-12);
    assert_close(result.gradient1.norm(), 0.0, 1e-12);
}

#[test]
fn ct_gicp_covariance_weighting_matches_mahalanobis_error() {
    let correspondence = CtGicpCorrespondence::try_new(
        0.0,
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        diagonal_covariance([0.0, 0.0, 0.0]),
        diagonal_covariance([0.25, 1.0, 1.0]),
    )
    .unwrap();

    let result = linearize_ct_gicp_fixed_correspondences(
        Pose3::identity(),
        Pose3::identity(),
        &[correspondence],
    )
    .unwrap();

    assert_close(result.cost, 2.0, 1e-10);
    assert_close(result.gradient0[3], 4.0, 1e-8);
    assert_close(result.rhs0[3], -4.0, 1e-8);
    assert_close(result.gradient1.norm(), 0.0, 1e-8);
    assert_close(result.h00[(3, 3)], 4.0, 1e-8);
}

#[test]
fn ct_gicp_nearest_neighbor_correspondences_selects_closest_target() {
    let sources = [sample_source_point(0.0, [0.0, 0.0, 0.0])];
    let targets = [
        sample_target_point([10.0, 0.0, 0.0]),
        sample_target_point([1.0, 0.0, 0.0]),
    ];

    let correspondences = build_ct_gicp_nearest_neighbor_correspondences(
        Pose3::identity(),
        Pose3::identity(),
        &sources,
        &targets,
        2.0,
    )
    .unwrap();

    assert_eq!(correspondences.len(), 1);
    assert_eq!(correspondences[0].source_xyz, [0.0, 0.0, 0.0]);
    assert_eq!(correspondences[0].target_xyz, [1.0, 0.0, 0.0]);
}

#[test]
fn ct_gicp_nearest_neighbor_correspondences_apply_interpolated_pose() {
    let pose1 = Pose3::exp(&Vector6::from_row_slice(&[0.0, 0.0, 0.0, 2.0, 0.0, 0.0]));
    let sources = [sample_source_point(0.5, [0.0, 0.0, 0.0])];
    let targets = [sample_target_point([1.0, 0.0, 0.0])];

    let correspondences = build_ct_gicp_nearest_neighbor_correspondences(
        Pose3::identity(),
        pose1,
        &sources,
        &targets,
        1e-6,
    )
    .unwrap();

    assert_eq!(correspondences.len(), 1);
    assert_eq!(correspondences[0].time, 0.5);
    assert_eq!(correspondences[0].target_xyz, [1.0, 0.0, 0.0]);
}

#[test]
fn ct_gicp_nearest_neighbor_correspondences_rejects_by_max_distance() {
    let sources = [sample_source_point(0.0, [0.0, 0.0, 0.0])];
    let targets = [sample_target_point([2.0, 0.0, 0.0])];

    let correspondences = build_ct_gicp_nearest_neighbor_correspondences(
        Pose3::identity(),
        Pose3::identity(),
        &sources,
        &targets,
        0.5,
    )
    .unwrap();

    assert!(correspondences.is_empty());
}

#[test]
fn ct_gicp_jacobians_match_cost_finite_difference_with_fixed_information() {
    let pose0 = Pose3::exp(&Vector6::from_row_slice(&[
        0.05, -0.1, 0.02, 0.3, -0.2, 0.1,
    ]));
    let pose1 = Pose3::exp(&Vector6::from_row_slice(&[
        0.1, 0.04, -0.08, 0.7, 0.2, -0.1,
    ]));
    let correspondence = CtGicpCorrespondence::try_new(
        0.35,
        [1.0, 0.2, -0.1],
        [0.4, 0.1, 0.0],
        diagonal_covariance([0.0, 0.0, 0.0]),
        diagonal_covariance([0.25, 0.5, 1.5]),
    )
    .unwrap();
    let result =
        linearize_ct_gicp_fixed_correspondences(pose0, pose1, &[correspondence]).unwrap();
    let eps = 1e-6;

    for dim in 0..6 {
        let mut delta_plus = Vector6::zeros();
        delta_plus[dim] = eps;
        let mut delta_minus = Vector6::zeros();
        delta_minus[dim] = -eps;
        let fd0 = (gicp_cost_for_perturb(pose0, pose1, correspondence, &delta_plus, true)
            - gicp_cost_for_perturb(pose0, pose1, correspondence, &delta_minus, true))
            / (2.0 * eps);
        let fd1 = (gicp_cost_for_perturb(pose0, pose1, correspondence, &delta_plus, false)
            - gicp_cost_for_perturb(pose0, pose1, correspondence, &delta_minus, false))
            / (2.0 * eps);
        assert_close(result.gradient0[dim], fd0, 1e-6);
        assert_close(result.gradient1[dim], fd1, 1e-6);
    }
}

#[test]
fn ct_gicp_accumulates_symmetric_psd_hessian() {
    let pose0 = Pose3::exp(&Vector6::from_row_slice(&[
        0.01, 0.02, -0.03, 0.1, 0.0, 0.0,
    ]));
    let pose1 = Pose3::exp(&Vector6::from_row_slice(&[
        -0.02, 0.01, 0.04, 0.4, 0.1, -0.1,
    ]));
    let correspondences = [
        sample_gicp_correspondence(0.0),
        sample_gicp_correspondence(0.4),
        sample_gicp_correspondence(1.0),
    ];
    let result =
        linearize_ct_gicp_fixed_correspondences(pose0, pose1, &correspondences).unwrap();
    let h = result.hessian_12x12();

    assert_eq!(result.used_correspondences, 3);
    assert_close((h - h.transpose()).norm(), 0.0, 1e-9);
    for idx in 0..12 {
        assert!(
            h[(idx, idx)] >= -1e-10,
            "negative diagonal {idx}: {}",
            h[(idx, idx)]
        );
    }
}

#[test]
fn ct_gicp_rejects_singular_fused_covariance() {
    let correspondence = CtGicpCorrespondence::try_new(
        0.0,
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        diagonal_covariance([0.0, 0.0, 0.0]),
        diagonal_covariance([1.0, 0.0, 0.0]),
    )
    .unwrap();

    let result = linearize_ct_gicp_fixed_correspondences(
        Pose3::identity(),
        Pose3::identity(),
        &[correspondence],
    );

    assert!(matches!(
        result,
        Err(CalibrationKernelError::InvalidCovariance(0))
    ));
}

#[test]
fn abi_reports_version_and_struct_sizes() {
    assert_eq!(lingtu_camera_lidar_optimizer_abi_version(), 2);
    assert_eq!(
        lingtu_camera_lidar_optimizer_sizeof_pose3(),
        std::mem::size_of::<CameraLidarPose3Ffi>()
    );
    assert_eq!(
        lingtu_camera_lidar_optimizer_sizeof_ct_icp_correspondence(),
        std::mem::size_of::<CameraLidarCtIcpCorrespondenceFfi>()
    );
    assert_eq!(
        lingtu_camera_lidar_optimizer_sizeof_ct_gicp_correspondence(),
        std::mem::size_of::<CameraLidarCtGicpCorrespondenceFfi>()
    );
    assert_eq!(
        lingtu_camera_lidar_optimizer_sizeof_ct_gicp_source_point(),
        std::mem::size_of::<CameraLidarCtGicpSourcePointFfi>()
    );
    assert_eq!(
        lingtu_camera_lidar_optimizer_sizeof_ct_gicp_target_point(),
        std::mem::size_of::<CameraLidarCtGicpTargetPointFfi>()
    );
    assert_eq!(
        lingtu_camera_lidar_optimizer_sizeof_two_pose_linearization(),
        std::mem::size_of::<CameraLidarTwoPoseLinearizationFfi>()
    );
    assert_eq!(
        lingtu_camera_lidar_optimizer_sizeof_two_pose_optimizer_config(),
        std::mem::size_of::<CameraLidarTwoPoseOptimizerConfigFfi>()
    );
    assert_eq!(
        lingtu_camera_lidar_optimizer_sizeof_two_pose_optimization_result(),
        std::mem::size_of::<CameraLidarTwoPoseOptimizationResultFfi>()
    );
}

#[test]
fn abi_linearizes_ct_icp() {
    let pose0 = identity_pose_ffi();
    let pose1 = identity_pose_ffi();
    let correspondence = CameraLidarCtIcpCorrespondenceFfi {
        time: 0.0,
        source_xyz: [1.0, 0.0, 0.0],
        target_xyz: [0.0, 0.0, 0.0],
        target_normal: [1.0, 0.0, 0.0],
    };
    let mut output = empty_ffi_output();

    let code = lingtu_camera_lidar_optimizer_linearize_ct_icp(
        &pose0,
        &pose1,
        &correspondence,
        1,
        DEFAULT_DERIVATIVE_EPS,
        &mut output,
    );

    assert_eq!(code, LINGTU_CAMERA_LIDAR_OPT_OK);
    assert_close(output.cost, 0.5, 1e-10);
    assert_eq!(output.used_correspondences, 1);
    assert_close(output.gradient_12[3], 1.0, 1e-8);
    assert_close(output.rhs_12[3], -1.0, 1e-8);
    assert_close(output.hessian_12x12_row_major[3 * 12 + 3], 1.0, 1e-8);
}

#[test]
fn abi_linearizes_ct_gicp() {
    let pose0 = identity_pose_ffi();
    let pose1 = identity_pose_ffi();
    let correspondence = CameraLidarCtGicpCorrespondenceFfi {
        time: 0.0,
        source_xyz: [1.0, 0.0, 0.0],
        target_xyz: [0.0, 0.0, 0.0],
        source_cov_row_major: diagonal_covariance([0.0, 0.0, 0.0]),
        target_cov_row_major: diagonal_covariance([0.25, 1.0, 1.0]),
    };
    let mut output = empty_ffi_output();

    let code = lingtu_camera_lidar_optimizer_linearize_ct_gicp(
        &pose0,
        &pose1,
        &correspondence,
        1,
        DEFAULT_DERIVATIVE_EPS,
        &mut output,
    );

    assert_eq!(code, LINGTU_CAMERA_LIDAR_OPT_OK);
    assert_close(output.cost, 2.0, 1e-10);
    assert_eq!(output.used_correspondences, 1);
    assert_close(output.gradient_12[3], 4.0, 1e-8);
    assert_close(output.rhs_12[3], -4.0, 1e-8);
    assert_close(output.hessian_12x12_row_major[3 * 12 + 3], 4.0, 1e-8);
}

#[test]
fn abi_builds_ct_gicp_correspondences() {
    let pose0 = identity_pose_ffi();
    let pose1 = CameraLidarPose3Ffi {
        t_xyz: [2.0, 0.0, 0.0],
        q_wxyz: [1.0, 0.0, 0.0, 0.0],
    };
    let sources = [CameraLidarCtGicpSourcePointFfi {
        time: 0.5,
        xyz: [0.0, 0.0, 0.0],
        cov_row_major: diagonal_covariance([0.05, 0.08, 0.11]),
    }];
    let targets = [
        CameraLidarCtGicpTargetPointFfi {
            xyz: [3.0, 0.0, 0.0],
            cov_row_major: diagonal_covariance([0.25, 0.5, 1.5]),
        },
        CameraLidarCtGicpTargetPointFfi {
            xyz: [1.0, 0.0, 0.0],
            cov_row_major: diagonal_covariance([0.3, 0.6, 1.6]),
        },
    ];
    let mut output = [empty_gicp_correspondence_ffi(); 2];
    let mut output_count = 0usize;

    let code = lingtu_camera_lidar_optimizer_build_ct_gicp_correspondences(
        &pose0,
        &pose1,
        sources.as_ptr(),
        sources.len(),
        targets.as_ptr(),
        targets.len(),
        0.25,
        output.as_mut_ptr(),
        output.len(),
        &mut output_count,
    );

    assert_eq!(code, LINGTU_CAMERA_LIDAR_OPT_OK);
    assert_eq!(output_count, 1);
    assert_eq!(output[0].time, 0.5);
    assert_eq!(output[0].source_xyz, [0.0, 0.0, 0.0]);
    assert_eq!(output[0].target_xyz, [1.0, 0.0, 0.0]);
    assert_eq!(output[0].target_cov_row_major, targets[1].cov_row_major);
}

#[test]
fn abi_build_ct_gicp_correspondences_reports_required_capacity() {
    let pose = identity_pose_ffi();
    let sources = [CameraLidarCtGicpSourcePointFfi {
        time: 0.0,
        xyz: [0.0, 0.0, 0.0],
        cov_row_major: diagonal_covariance([0.05, 0.08, 0.11]),
    }];
    let targets = [CameraLidarCtGicpTargetPointFfi {
        xyz: [0.0, 0.0, 0.0],
        cov_row_major: diagonal_covariance([0.25, 0.5, 1.5]),
    }];
    let mut output_count = 0usize;

    let code = lingtu_camera_lidar_optimizer_build_ct_gicp_correspondences(
        &pose,
        &pose,
        sources.as_ptr(),
        sources.len(),
        targets.as_ptr(),
        targets.len(),
        1.0,
        std::ptr::null_mut(),
        0,
        &mut output_count,
    );

    assert_eq!(code, LINGTU_CAMERA_LIDAR_OPT_INSUFFICIENT_OUTPUT_CAPACITY);
    assert_eq!(output_count, 1);
}

#[test]
fn abi_rejects_null_output_pointer() {
    let pose0 = identity_pose_ffi();
    let pose1 = identity_pose_ffi();
    let correspondence = CameraLidarCtIcpCorrespondenceFfi {
        time: 0.0,
        source_xyz: [1.0, 0.0, 0.0],
        target_xyz: [0.0, 0.0, 0.0],
        target_normal: [1.0, 0.0, 0.0],
    };

    let code = lingtu_camera_lidar_optimizer_linearize_ct_icp(
        &pose0,
        &pose1,
        &correspondence,
        1,
        DEFAULT_DERIVATIVE_EPS,
        std::ptr::null_mut(),
    );

    assert_eq!(code, LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER);
}

#[test]
fn abi_separates_null_pose_from_invalid_pose() {
    let pose1 = identity_pose_ffi();
    let correspondence = CameraLidarCtIcpCorrespondenceFfi {
        time: 0.0,
        source_xyz: [1.0, 0.0, 0.0],
        target_xyz: [0.0, 0.0, 0.0],
        target_normal: [1.0, 0.0, 0.0],
    };
    let mut output = empty_ffi_output();

    let null_code = lingtu_camera_lidar_optimizer_linearize_ct_icp(
        std::ptr::null(),
        &pose1,
        &correspondence,
        1,
        DEFAULT_DERIVATIVE_EPS,
        &mut output,
    );

    let invalid_pose0 = CameraLidarPose3Ffi {
        t_xyz: [0.0, 0.0, 0.0],
        q_wxyz: [0.0, 0.0, 0.0, 0.0],
    };
    let invalid_code = lingtu_camera_lidar_optimizer_linearize_ct_icp(
        &invalid_pose0,
        &pose1,
        &correspondence,
        1,
        DEFAULT_DERIVATIVE_EPS,
        &mut output,
    );

    assert_eq!(null_code, LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER);
    assert_eq!(invalid_code, LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE);
}

#[test]
fn ct_gicp_two_pose_optimizer_reduces_cost_and_recovers_translation() {
    let correspondence = CtGicpCorrespondence::try_new(
        0.0,
        [0.0, 0.0, 0.0],
        [1.0, 2.0, 3.0],
        diagonal_covariance([0.0, 0.0, 0.0]),
        diagonal_covariance([1.0, 1.0, 1.0]),
    )
    .unwrap();

    let result = optimize_ct_gicp_two_pose(
        Pose3::identity(),
        Pose3::identity(),
        Pose3::identity(),
        Pose3::identity(),
        &[correspondence],
        unconstrained_optimizer_config(),
    )
    .unwrap();

    assert!(result.final_cost < result.initial_cost);
    assert!(result.accepted_steps > 0);
    assert_close(result.pose0.t_xyz[0], 1.0, 1e-5);
    assert_close(result.pose0.t_xyz[1], 2.0, 1e-5);
    assert_close(result.pose0.t_xyz[2], 3.0, 1e-5);
    assert_close(result.pose1.translation().norm(), 0.0, 1e-8);
}

#[test]
fn ct_gicp_dynamic_two_pose_optimizer_rebuilds_correspondences_and_recovers_translation() {
    let sources = [sample_source_point(0.0, [0.0, 0.0, 0.0])];
    let targets =
        [
            CtGicpTargetPoint::try_new([1.0, 2.0, 3.0], diagonal_covariance([1.0, 1.0, 1.0]))
                .unwrap(),
        ];

    let result = optimize_ct_gicp_dynamic_two_pose(
        Pose3::identity(),
        Pose3::identity(),
        Pose3::identity(),
        Pose3::identity(),
        &sources,
        &targets,
        5.0,
        3,
        unconstrained_optimizer_config(),
    )
    .unwrap();

    assert!(result.final_cost < result.initial_cost);
    assert!(result.iterations >= 1);
    assert!(result.accepted_steps > 0);
    assert_eq!(result.used_correspondences, 1);
    assert_close(result.pose0.t_xyz[0], 1.0, 1e-5);
    assert_close(result.pose0.t_xyz[1], 2.0, 1e-5);
    assert_close(result.pose0.t_xyz[2], 3.0, 1e-5);
    assert_close(result.pose1.translation().norm(), 0.0, 1e-8);
}

#[test]
fn abi_optimizes_ct_gicp_two_pose() {
    let initial_pose0 = identity_pose_ffi();
    let initial_pose1 = identity_pose_ffi();
    let prior_pose0 = identity_pose_ffi();
    let between_measurement = identity_pose_ffi();
    let correspondence = CameraLidarCtGicpCorrespondenceFfi {
        time: 0.0,
        source_xyz: [0.0, 0.0, 0.0],
        target_xyz: [1.0, 2.0, 3.0],
        source_cov_row_major: diagonal_covariance([0.0, 0.0, 0.0]),
        target_cov_row_major: diagonal_covariance([1.0, 1.0, 1.0]),
    };
    let config = unconstrained_optimizer_config_ffi();
    let mut output = empty_optimizer_output();

    let code = lingtu_camera_lidar_optimizer_optimize_ct_gicp_two_pose(
        &initial_pose0,
        &initial_pose1,
        &prior_pose0,
        &between_measurement,
        &correspondence,
        1,
        &config,
        &mut output,
    );

    assert_eq!(code, LINGTU_CAMERA_LIDAR_OPT_OK);
    assert!(output.final_cost < output.initial_cost);
    assert!(output.accepted_steps > 0);
    assert_eq!(output.used_correspondences, 1);
    assert_close(output.pose0.t_xyz[0], 1.0, 1e-5);
    assert_close(output.pose0.t_xyz[1], 2.0, 1e-5);
    assert_close(output.pose0.t_xyz[2], 3.0, 1e-5);
}

#[test]
fn abi_optimizes_ct_gicp_dynamic_two_pose() {
    let initial_pose0 = identity_pose_ffi();
    let initial_pose1 = identity_pose_ffi();
    let prior_pose0 = identity_pose_ffi();
    let between_measurement = identity_pose_ffi();
    let sources = [CameraLidarCtGicpSourcePointFfi {
        time: 0.0,
        xyz: [0.0, 0.0, 0.0],
        cov_row_major: diagonal_covariance([0.0, 0.0, 0.0]),
    }];
    let targets = [CameraLidarCtGicpTargetPointFfi {
        xyz: [1.0, 2.0, 3.0],
        cov_row_major: diagonal_covariance([1.0, 1.0, 1.0]),
    }];
    let config = unconstrained_optimizer_config_ffi();
    let mut output = empty_optimizer_output();

    let code = lingtu_camera_lidar_optimizer_optimize_ct_gicp_dynamic_two_pose(
        &initial_pose0,
        &initial_pose1,
        &prior_pose0,
        &between_measurement,
        sources.as_ptr(),
        sources.len(),
        targets.as_ptr(),
        targets.len(),
        5.0,
        3,
        &config,
        &mut output,
    );

    assert_eq!(code, LINGTU_CAMERA_LIDAR_OPT_OK);
    assert!(output.final_cost < output.initial_cost);
    assert!(output.accepted_steps > 0);
    assert_eq!(output.used_correspondences, 1);
    assert_close(output.pose0.t_xyz[0], 1.0, 1e-5);
    assert_close(output.pose0.t_xyz[1], 2.0, 1e-5);
    assert_close(output.pose0.t_xyz[2], 3.0, 1e-5);
}

// Verifies residual-only ct_gicp_data_cost matches full linearization cost to < 1e-12.
#[test]
fn ct_gicp_data_cost_matches_linearization_cost() {
    let pose0 = Pose3::exp(&Vector6::from_row_slice(&[
        0.09, -0.07, 0.11, 0.42, -0.31, 0.19,
    ]));
    let pose1 = Pose3::exp(&Vector6::from_row_slice(&[
        -0.06, 0.12, -0.04, 1.25, 0.18, -0.22,
    ]));
    let correspondences: Vec<CtGicpCorrespondence> = (0..64usize)
        .map(|idx| {
            let t = (idx % 16) as f64 / 15.0;
            let fi = idx as f64;
            CtGicpCorrespondence::try_new(
                t,
                [0.3 * fi.sin(), 0.5 * fi.cos(), -0.2 + 0.1 * (fi * 0.3).sin()],
                [0.4 * fi.cos(), -0.2 * fi.sin(), 0.3 * (fi * 0.2).cos()],
                diagonal_covariance([0.05 + 0.01 * (idx % 5) as f64, 0.08, 0.11]),
                diagonal_covariance([0.25, 0.5, 1.5]),
            )
            .unwrap()
        })
        .collect();

    let direct_cost = ct_gicp_data_cost(pose0, pose1, &correspondences).unwrap();
    let linearized =
        linearize_ct_gicp_fixed_correspondences(pose0, pose1, &correspondences).unwrap();
    assert_close(direct_cost, linearized.cost, 1e-12);
}

// Measures realistic dynamic two-pose CT-GICP solve and checks convergence accuracy.
#[test]
fn ct_gicp_dynamic_two_pose_converges_and_benchmarks() {
    let true_pose0 = Pose3::exp(&Vector6::from_row_slice(&[
        0.08, -0.05, 0.12, 0.35, -0.25, 0.18,
    ]));
    let true_pose1 = Pose3::exp(&Vector6::from_row_slice(&[
        0.14, -0.02, 0.19, 1.15, 0.15, 0.08,
    ]));
    let between_measurement = true_pose0.between(true_pose1);

    let mut sources = Vec::with_capacity(400);
    let mut targets = Vec::with_capacity(1200);
    for idx in 0..400usize {
        let time = (idx % 80) as f64 / 79.0;
        let fi = idx as f64;
        let sx = ((idx % 10) as f64 - 4.5) * 0.7 + 0.13 * (fi * 0.17).sin();
        let sy = (((idx / 10) % 10) as f64 - 4.5) * 0.7 + 0.11 * (fi * 0.23).cos();
        let sz = ((idx / 100) as f64 - 1.5) * 0.8 + 0.09 * (fi * 0.31).sin();
        let src_cov = diagonal_covariance([0.04, 0.09, 0.16]);
        let tgt_cov = diagonal_covariance([0.12, 0.06, 0.20]);
        sources.push(CtGicpSourcePoint::try_new(time, [sx, sy, sz], src_cov).unwrap());
        let pose = true_pose0.interpolate_rt(true_pose1, time);
        let world = pose.transform_point(&Vector3::new(sx, sy, sz));
        targets.push(CtGicpTargetPoint::try_new([world.x, world.y, world.z], tgt_cov).unwrap());
    }
    // Background distractor points in nearby voxels.
    for idx in 0..800usize {
        let fi = idx as f64;
        let bx = 12.0 + (idx % 20) as f64 * 0.5;
        let by = -8.0 + ((idx / 20) % 20) as f64 * 0.5;
        let bz = -2.0 + (idx / 400) as f64 * 1.5 + 0.05 * fi.sin();
        let cov = diagonal_covariance([0.2, 0.2, 0.2]);
        targets.push(CtGicpTargetPoint::try_new([bx, by, bz], cov).unwrap());
    }

    let init_pose0 = true_pose0.retract(&Vector6::from_row_slice(&[
        -0.05, 0.04, -0.06, 0.18, -0.14, 0.11,
    ]));
    let init_pose1 = true_pose1.retract(&Vector6::from_row_slice(&[
        0.04, -0.05, 0.03, -0.12, 0.16, -0.09,
    ]));
    let config = TwoPoseOptimizerConfig {
        max_iterations: 15,
        derivative_eps: DEFAULT_DERIVATIVE_EPS,
        initial_lambda: 1e-4,
        lambda_factor: 10.0,
        step_tolerance: 1e-9,
        relative_cost_tolerance: 1e-12,
        prior_precision: 0.0,
        between_precision: 10.0,
    };

    let _warmup = optimize_ct_gicp_dynamic_two_pose(
        init_pose0,
        init_pose1,
        true_pose0,
        between_measurement,
        &sources,
        &targets,
        1.5,
        4,
        config,
    )
    .unwrap();

    let runs = 3usize;
    let started = std::time::Instant::now();
    let mut last = _warmup;
    for _ in 0..runs {
        last = optimize_ct_gicp_dynamic_two_pose(
            init_pose0,
            init_pose1,
            true_pose0,
            between_measurement,
            &sources,
            &targets,
            1.5,
            4,
            config,
        )
        .unwrap();
    }
    let avg_ms = started.elapsed().as_secs_f64() * 1000.0 / runs as f64;
    println!(
        "ct_gicp_dynamic_two_pose_bench avg_ms={avg_ms:.3} initial_cost={:.6e} final_cost={:.6e} iters={} accepted={} used={} pose0_err={:.3e} pose1_err={:.3e}",
        last.initial_cost,
        last.final_cost,
        last.iterations,
        last.accepted_steps,
        last.used_correspondences,
        true_pose0.between(last.pose0).log().norm(),
        true_pose1.between(last.pose1).log().norm(),
    );
    assert_eq!(last.used_correspondences, 400);
    assert!(last.final_cost < 1e-10);
    assert_close(true_pose0.between(last.pose0).log().norm(), 0.0, 1e-7);
    assert_close(true_pose1.between(last.pose1).log().norm(), 0.0, 1e-7);
}
