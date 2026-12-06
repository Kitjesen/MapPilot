use std::slice;

use crate::solver::{
    build_ct_gicp_nearest_neighbor_correspondences, linearize_ct_gicp_fixed_correspondences_with_step,
    linearize_ct_icp_fixed_correspondences_with_step, optimize_ct_gicp_dynamic_two_pose,
    optimize_ct_gicp_two_pose,
};
use crate::types::{
    CalibrationKernelError, CameraLidarCtGicpCorrespondenceFfi, CameraLidarCtGicpSourcePointFfi,
    CameraLidarCtGicpTargetPointFfi, CameraLidarCtIcpCorrespondenceFfi, CameraLidarPose3Ffi,
    CameraLidarTwoPoseLinearizationFfi, CameraLidarTwoPoseOptimizationResultFfi,
    CameraLidarTwoPoseOptimizerConfigFfi, TwoPoseOptimizerConfig,
};
use crate::{
    ABI_VERSION, LINGTU_CAMERA_LIDAR_OPT_EMPTY_CORRESPONDENCES,
    LINGTU_CAMERA_LIDAR_OPT_INSUFFICIENT_OUTPUT_CAPACITY,
    LINGTU_CAMERA_LIDAR_OPT_INVALID_CORRESPONDENCE, LINGTU_CAMERA_LIDAR_OPT_INVALID_COVARIANCE,
    LINGTU_CAMERA_LIDAR_OPT_INVALID_DERIVATIVE_STEP, LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE,
    LINGTU_CAMERA_LIDAR_OPT_LINEAR_SOLVE_FAILED, LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER,
    LINGTU_CAMERA_LIDAR_OPT_OK, LINGTU_CAMERA_LIDAR_OPT_PANIC,
};

#[no_mangle]
pub extern "C" fn lingtu_camera_lidar_optimizer_abi_version() -> u32 {
    ABI_VERSION
}

#[no_mangle]
pub extern "C" fn lingtu_camera_lidar_optimizer_sizeof_pose3() -> usize {
    std::mem::size_of::<CameraLidarPose3Ffi>()
}

#[no_mangle]
pub extern "C" fn lingtu_camera_lidar_optimizer_sizeof_ct_icp_correspondence() -> usize {
    std::mem::size_of::<CameraLidarCtIcpCorrespondenceFfi>()
}

#[no_mangle]
pub extern "C" fn lingtu_camera_lidar_optimizer_sizeof_ct_gicp_correspondence() -> usize {
    std::mem::size_of::<CameraLidarCtGicpCorrespondenceFfi>()
}

#[no_mangle]
pub extern "C" fn lingtu_camera_lidar_optimizer_sizeof_ct_gicp_source_point() -> usize {
    std::mem::size_of::<CameraLidarCtGicpSourcePointFfi>()
}

#[no_mangle]
pub extern "C" fn lingtu_camera_lidar_optimizer_sizeof_ct_gicp_target_point() -> usize {
    std::mem::size_of::<CameraLidarCtGicpTargetPointFfi>()
}

#[no_mangle]
pub extern "C" fn lingtu_camera_lidar_optimizer_sizeof_two_pose_linearization() -> usize {
    std::mem::size_of::<CameraLidarTwoPoseLinearizationFfi>()
}

#[no_mangle]
pub extern "C" fn lingtu_camera_lidar_optimizer_sizeof_two_pose_optimizer_config() -> usize {
    std::mem::size_of::<CameraLidarTwoPoseOptimizerConfigFfi>()
}

#[no_mangle]
pub extern "C" fn lingtu_camera_lidar_optimizer_sizeof_two_pose_optimization_result() -> usize {
    std::mem::size_of::<CameraLidarTwoPoseOptimizationResultFfi>()
}

#[no_mangle]
pub extern "C" fn lingtu_camera_lidar_optimizer_build_ct_gicp_correspondences(
    pose0: *const CameraLidarPose3Ffi,
    pose1: *const CameraLidarPose3Ffi,
    sources: *const CameraLidarCtGicpSourcePointFfi,
    source_count: usize,
    targets: *const CameraLidarCtGicpTargetPointFfi,
    target_count: usize,
    max_correspondence_distance: f64,
    output: *mut CameraLidarCtGicpCorrespondenceFfi,
    output_capacity: usize,
    output_count: *mut usize,
) -> i32 {
    let result = std::panic::catch_unwind(|| unsafe {
        let Some(pose0_ffi) = pose0.as_ref() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(pose1_ffi) = pose1.as_ref() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(pose0) = pose0_ffi.to_pose3() else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE;
        };
        let Some(pose1) = pose1_ffi.to_pose3() else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE;
        };
        let Some(output_count) = output_count.as_mut() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        *output_count = 0;
        let Some(sources) = ffi_slice(sources, source_count) else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(targets) = ffi_slice(targets, target_count) else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        if output_capacity > 0 && output.is_null() {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        }

        let mut kernel_sources = Vec::with_capacity(sources.len());
        for source in sources.iter().copied() {
            let Some(kernel) = source.to_kernel() else {
                return LINGTU_CAMERA_LIDAR_OPT_INVALID_CORRESPONDENCE;
            };
            kernel_sources.push(kernel);
        }
        let mut kernel_targets = Vec::with_capacity(targets.len());
        for target in targets.iter().copied() {
            let Some(kernel) = target.to_kernel() else {
                return LINGTU_CAMERA_LIDAR_OPT_INVALID_CORRESPONDENCE;
            };
            kernel_targets.push(kernel);
        }

        match build_ct_gicp_nearest_neighbor_correspondences(
            pose0,
            pose1,
            &kernel_sources,
            &kernel_targets,
            max_correspondence_distance,
        ) {
            Ok(correspondences) => {
                *output_count = correspondences.len();
                if output_capacity < correspondences.len() {
                    return LINGTU_CAMERA_LIDAR_OPT_INSUFFICIENT_OUTPUT_CAPACITY;
                }
                if !correspondences.is_empty() {
                    let output = slice::from_raw_parts_mut(output, output_capacity);
                    for (index, correspondence) in correspondences.iter().copied().enumerate() {
                        output[index] =
                            CameraLidarCtGicpCorrespondenceFfi::from_kernel(correspondence);
                    }
                }
                LINGTU_CAMERA_LIDAR_OPT_OK
            }
            Err(error) => calibration_error_code(error),
        }
    });
    result.unwrap_or(LINGTU_CAMERA_LIDAR_OPT_PANIC)
}

#[no_mangle]
pub extern "C" fn lingtu_camera_lidar_optimizer_linearize_ct_icp(
    pose0: *const CameraLidarPose3Ffi,
    pose1: *const CameraLidarPose3Ffi,
    correspondences: *const CameraLidarCtIcpCorrespondenceFfi,
    correspondence_count: usize,
    derivative_eps: f64,
    output: *mut CameraLidarTwoPoseLinearizationFfi,
) -> i32 {
    let result = std::panic::catch_unwind(|| unsafe {
        let Some(pose0_ffi) = pose0.as_ref() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(pose1_ffi) = pose1.as_ref() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(pose0) = pose0_ffi.to_pose3() else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE;
        };
        let Some(pose1) = pose1_ffi.to_pose3() else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE;
        };
        let Some(output) = output.as_mut() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(correspondences) = ffi_slice(correspondences, correspondence_count) else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let mut kernel_correspondences = Vec::with_capacity(correspondences.len());
        for correspondence in correspondences.iter().copied() {
            let Some(kernel) = correspondence.to_kernel() else {
                return LINGTU_CAMERA_LIDAR_OPT_INVALID_CORRESPONDENCE;
            };
            kernel_correspondences.push(kernel);
        }

        match linearize_ct_icp_fixed_correspondences_with_step(
            pose0,
            pose1,
            &kernel_correspondences,
            derivative_eps,
        ) {
            Ok(linearization) => {
                *output = CameraLidarTwoPoseLinearizationFfi::from_kernel(&linearization);
                LINGTU_CAMERA_LIDAR_OPT_OK
            }
            Err(error) => calibration_error_code(error),
        }
    });
    result.unwrap_or(LINGTU_CAMERA_LIDAR_OPT_PANIC)
}

#[no_mangle]
pub extern "C" fn lingtu_camera_lidar_optimizer_linearize_ct_gicp(
    pose0: *const CameraLidarPose3Ffi,
    pose1: *const CameraLidarPose3Ffi,
    correspondences: *const CameraLidarCtGicpCorrespondenceFfi,
    correspondence_count: usize,
    derivative_eps: f64,
    output: *mut CameraLidarTwoPoseLinearizationFfi,
) -> i32 {
    let result = std::panic::catch_unwind(|| unsafe {
        let Some(pose0_ffi) = pose0.as_ref() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(pose1_ffi) = pose1.as_ref() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(pose0) = pose0_ffi.to_pose3() else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE;
        };
        let Some(pose1) = pose1_ffi.to_pose3() else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE;
        };
        let Some(output) = output.as_mut() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(correspondences) = ffi_slice(correspondences, correspondence_count) else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let mut kernel_correspondences = Vec::with_capacity(correspondences.len());
        for correspondence in correspondences.iter().copied() {
            let Some(kernel) = correspondence.to_kernel() else {
                return LINGTU_CAMERA_LIDAR_OPT_INVALID_CORRESPONDENCE;
            };
            kernel_correspondences.push(kernel);
        }

        match linearize_ct_gicp_fixed_correspondences_with_step(
            pose0,
            pose1,
            &kernel_correspondences,
            derivative_eps,
        ) {
            Ok(linearization) => {
                *output = CameraLidarTwoPoseLinearizationFfi::from_kernel(&linearization);
                LINGTU_CAMERA_LIDAR_OPT_OK
            }
            Err(error) => calibration_error_code(error),
        }
    });
    result.unwrap_or(LINGTU_CAMERA_LIDAR_OPT_PANIC)
}

#[no_mangle]
pub extern "C" fn lingtu_camera_lidar_optimizer_optimize_ct_gicp_two_pose(
    initial_pose0: *const CameraLidarPose3Ffi,
    initial_pose1: *const CameraLidarPose3Ffi,
    prior_pose0: *const CameraLidarPose3Ffi,
    between_measurement: *const CameraLidarPose3Ffi,
    correspondences: *const CameraLidarCtGicpCorrespondenceFfi,
    correspondence_count: usize,
    config: *const CameraLidarTwoPoseOptimizerConfigFfi,
    output: *mut CameraLidarTwoPoseOptimizationResultFfi,
) -> i32 {
    let result = std::panic::catch_unwind(|| unsafe {
        let Some(initial_pose0_ffi) = initial_pose0.as_ref() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(initial_pose1_ffi) = initial_pose1.as_ref() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(prior_pose0_ffi) = prior_pose0.as_ref() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(between_measurement_ffi) = between_measurement.as_ref() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(output) = output.as_mut() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(config) = config.as_ref().and_then(|config| config.to_config()) else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_DERIVATIVE_STEP;
        };
        let Some(initial_pose0) = initial_pose0_ffi.to_pose3() else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE;
        };
        let Some(initial_pose1) = initial_pose1_ffi.to_pose3() else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE;
        };
        let Some(prior_pose0) = prior_pose0_ffi.to_pose3() else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE;
        };
        let Some(between_measurement) = between_measurement_ffi.to_pose3() else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE;
        };
        let Some(correspondences) = ffi_slice(correspondences, correspondence_count) else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let mut kernel_correspondences = Vec::with_capacity(correspondences.len());
        for correspondence in correspondences.iter().copied() {
            let Some(kernel) = correspondence.to_kernel() else {
                return LINGTU_CAMERA_LIDAR_OPT_INVALID_CORRESPONDENCE;
            };
            kernel_correspondences.push(kernel);
        }

        match optimize_ct_gicp_two_pose(
            initial_pose0,
            initial_pose1,
            prior_pose0,
            between_measurement,
            &kernel_correspondences,
            config,
        ) {
            Ok(result) => {
                *output = CameraLidarTwoPoseOptimizationResultFfi::from_kernel(&result);
                LINGTU_CAMERA_LIDAR_OPT_OK
            }
            Err(error) => calibration_error_code(error),
        }
    });
    result.unwrap_or(LINGTU_CAMERA_LIDAR_OPT_PANIC)
}

#[no_mangle]
pub extern "C" fn lingtu_camera_lidar_optimizer_optimize_ct_gicp_dynamic_two_pose(
    initial_pose0: *const CameraLidarPose3Ffi,
    initial_pose1: *const CameraLidarPose3Ffi,
    prior_pose0: *const CameraLidarPose3Ffi,
    between_measurement: *const CameraLidarPose3Ffi,
    sources: *const CameraLidarCtGicpSourcePointFfi,
    source_count: usize,
    targets: *const CameraLidarCtGicpTargetPointFfi,
    target_count: usize,
    max_correspondence_distance: f64,
    outer_iterations: u32,
    config: *const CameraLidarTwoPoseOptimizerConfigFfi,
    output: *mut CameraLidarTwoPoseOptimizationResultFfi,
) -> i32 {
    let result = std::panic::catch_unwind(|| unsafe {
        let Some(initial_pose0_ffi) = initial_pose0.as_ref() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(initial_pose1_ffi) = initial_pose1.as_ref() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(prior_pose0_ffi) = prior_pose0.as_ref() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(between_measurement_ffi) = between_measurement.as_ref() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(output) = output.as_mut() else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(config) = config.as_ref().and_then(|config| config.to_config()) else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_DERIVATIVE_STEP;
        };
        let Some(initial_pose0) = initial_pose0_ffi.to_pose3() else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE;
        };
        let Some(initial_pose1) = initial_pose1_ffi.to_pose3() else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE;
        };
        let Some(prior_pose0) = prior_pose0_ffi.to_pose3() else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE;
        };
        let Some(between_measurement) = between_measurement_ffi.to_pose3() else {
            return LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE;
        };
        let Some(sources) = ffi_slice(sources, source_count) else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let Some(targets) = ffi_slice(targets, target_count) else {
            return LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER;
        };
        let mut kernel_sources = Vec::with_capacity(sources.len());
        for source in sources.iter().copied() {
            let Some(kernel) = source.to_kernel() else {
                return LINGTU_CAMERA_LIDAR_OPT_INVALID_CORRESPONDENCE;
            };
            kernel_sources.push(kernel);
        }
        let mut kernel_targets = Vec::with_capacity(targets.len());
        for target in targets.iter().copied() {
            let Some(kernel) = target.to_kernel() else {
                return LINGTU_CAMERA_LIDAR_OPT_INVALID_CORRESPONDENCE;
            };
            kernel_targets.push(kernel);
        }

        match optimize_ct_gicp_dynamic_two_pose(
            initial_pose0,
            initial_pose1,
            prior_pose0,
            between_measurement,
            &kernel_sources,
            &kernel_targets,
            max_correspondence_distance,
            outer_iterations as usize,
            config,
        ) {
            Ok(result) => {
                *output = CameraLidarTwoPoseOptimizationResultFfi::from_kernel(&result);
                LINGTU_CAMERA_LIDAR_OPT_OK
            }
            Err(error) => calibration_error_code(error),
        }
    });
    result.unwrap_or(LINGTU_CAMERA_LIDAR_OPT_PANIC)
}

pub(crate) unsafe fn ffi_slice<'a, T>(ptr: *const T, len: usize) -> Option<&'a [T]> {
    if len == 0 {
        return Some(&[]);
    }
    if ptr.is_null() {
        return None;
    }
    Some(slice::from_raw_parts(ptr, len))
}

pub(crate) fn calibration_error_code(error: CalibrationKernelError) -> i32 {
    match error {
        CalibrationKernelError::InvalidPose => LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE,
        CalibrationKernelError::InvalidCorrespondence(_) => {
            LINGTU_CAMERA_LIDAR_OPT_INVALID_CORRESPONDENCE
        }
        CalibrationKernelError::InvalidCovariance(_) => LINGTU_CAMERA_LIDAR_OPT_INVALID_COVARIANCE,
        CalibrationKernelError::EmptyCorrespondences => {
            LINGTU_CAMERA_LIDAR_OPT_EMPTY_CORRESPONDENCES
        }
        CalibrationKernelError::InvalidDerivativeStep => {
            LINGTU_CAMERA_LIDAR_OPT_INVALID_DERIVATIVE_STEP
        }
        CalibrationKernelError::LinearSolveFailed => LINGTU_CAMERA_LIDAR_OPT_LINEAR_SOLVE_FAILED,
        CalibrationKernelError::InsufficientOutputCapacity => {
            LINGTU_CAMERA_LIDAR_OPT_INSUFFICIENT_OUTPUT_CAPACITY
        }
    }
}

pub(crate) fn positive_or_default(value: f64, default: f64) -> Option<f64> {
    if value == 0.0 {
        Some(default)
    } else if value.is_finite() && value > 0.0 {
        Some(value)
    } else {
        None
    }
}

pub(crate) fn optimizer_config_is_valid(config: TwoPoseOptimizerConfig) -> bool {
    config.max_iterations > 0
        && config.derivative_eps.is_finite()
        && config.derivative_eps > 0.0
        && config.initial_lambda.is_finite()
        && config.initial_lambda > 0.0
        && config.lambda_factor.is_finite()
        && config.lambda_factor > 1.0
        && config.step_tolerance.is_finite()
        && config.step_tolerance > 0.0
        && config.relative_cost_tolerance.is_finite()
        && config.relative_cost_tolerance > 0.0
        && config.prior_precision.is_finite()
        && config.prior_precision >= 0.0
        && config.between_precision.is_finite()
        && config.between_precision >= 0.0
}
