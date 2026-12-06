use nalgebra::{Matrix3, Matrix3x4, Matrix6, Vector3};
use std::collections::HashMap;
use std::hash::{BuildHasherDefault, Hasher};

use crate::types::{
    CalibrationKernelError, CtGicpCorrespondence, CtGicpTargetPoint, CtIcpCorrespondence,
    CtIcpLinearization, Pose3,
};
use crate::Vector6;

#[derive(Default)]
pub(crate) struct FxHasher {
    pub(crate) hash: u64,
}

impl Hasher for FxHasher {
    #[inline]
    fn finish(&self) -> u64 {
        self.hash
    }

    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            self.hash =
                (self.hash.rotate_left(5) ^ u64::from(byte)).wrapping_mul(0x517cc1b727220a95);
        }
    }

    #[inline]
    fn write_u64(&mut self, value: u64) {
        self.hash = (self.hash.rotate_left(5) ^ value).wrapping_mul(0x517cc1b727220a95);
    }

    #[inline]
    fn write_i64(&mut self, value: i64) {
        self.write_u64(value as u64);
    }
}

pub(crate) type FxHashMap<K, V> = HashMap<K, V, BuildHasherDefault<FxHasher>>;
pub(crate) type CtGicpVoxelCoord = (i64, i64, i64);

pub(crate) fn build_ct_gicp_target_voxel_index(
    targets: &[CtGicpTargetPoint],
    voxel_size: f64,
) -> Result<FxHashMap<CtGicpVoxelCoord, Vec<usize>>, CalibrationKernelError> {
    let mut index: FxHashMap<CtGicpVoxelCoord, Vec<usize>> =
        FxHashMap::with_capacity_and_hasher(targets.len(), Default::default());
    for (target_index, target) in targets.iter().copied().enumerate() {
        if !target.is_valid() {
            return Err(CalibrationKernelError::InvalidCorrespondence(target_index));
        }
        let target_point = Vector3::from_row_slice(&target.xyz);
        let Some(coord) = ct_gicp_voxel_coord(&target_point, voxel_size) else {
            return Err(CalibrationKernelError::InvalidCorrespondence(target_index));
        };
        index.entry(coord).or_default().push(target_index);
    }
    Ok(index)
}

pub(crate) fn ct_gicp_voxel_coord(point: &Vector3<f64>, voxel_size: f64) -> Option<CtGicpVoxelCoord> {
    Some((
        floor_to_i64(point.x / voxel_size)?,
        floor_to_i64(point.y / voxel_size)?,
        floor_to_i64(point.z / voxel_size)?,
    ))
}

pub(crate) fn floor_to_i64(value: f64) -> Option<i64> {
    if !value.is_finite() {
        return None;
    }
    let floored = value.floor();
    if floored < i64::MIN as f64 || floored > i64::MAX as f64 {
        return None;
    }
    Some(floored as i64)
}

pub(crate) fn empty_two_pose_linearization() -> CtIcpLinearization {
    CtIcpLinearization {
        cost: 0.0,
        used_correspondences: 0,
        h00: Matrix6::zeros(),
        h01: Matrix6::zeros(),
        h11: Matrix6::zeros(),
        gradient0: Vector6::zeros(),
        gradient1: Vector6::zeros(),
        rhs0: Vector6::zeros(),
        rhs1: Vector6::zeros(),
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct AffineDerivative {
    pub(crate) d_rotation: Matrix3<f64>,
    pub(crate) d_translation: Vector3<f64>,
}

impl AffineDerivative {
    pub(crate) fn transform_direction(self, point: &Vector3<f64>) -> Vector3<f64> {
        self.d_rotation * point + self.d_translation
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct EndpointTransformDerivatives {
    pub(crate) pose0: [AffineDerivative; 6],
    pub(crate) pose1: [AffineDerivative; 6],
}

#[derive(Clone, Copy)]
pub(crate) struct CachedTimeEvaluation {
    pub(crate) pose: Pose3,
    pub(crate) rotation: Matrix3<f64>,
    pub(crate) derivatives: EndpointTransformDerivatives,
}

#[derive(Clone, Copy)]
pub(crate) struct PerturbedPair {
    pub(crate) plus_base: Pose3,
    pub(crate) plus_delta: Vector6,
    pub(crate) minus_base: Pose3,
    pub(crate) minus_delta: Vector6,
}

impl PerturbedPair {
    pub(crate) fn from_endpoints(plus0: Pose3, plus1: Pose3, minus0: Pose3, minus1: Pose3) -> Self {
        Self {
            plus_base: plus0,
            plus_delta: plus0.between(plus1).log(),
            minus_base: minus0,
            minus_delta: minus0.between(minus1).log(),
        }
    }

    pub(crate) fn derivative_at(self, time: f64, two_eps: f64) -> AffineDerivative {
        let plus = self.plus_base.compose(Pose3::exp(&(self.plus_delta * time)));
        let minus = self
            .minus_base
            .compose(Pose3::exp(&(self.minus_delta * time)));
        AffineDerivative {
            d_rotation: (plus.rotation_matrix() - minus.rotation_matrix()) / two_eps,
            d_translation: (plus.translation() - minus.translation()) / two_eps,
        }
    }
}

pub(crate) struct EndpointPerturbations {
    pub(crate) pose0: [PerturbedPair; 6],
    pub(crate) pose1: [PerturbedPair; 6],
    pub(crate) two_eps: f64,
}

impl EndpointPerturbations {
    pub(crate) fn new(pose0: Pose3, pose1: Pose3, eps: f64) -> Self {
        let mut p0 = [PerturbedPair {
            plus_base: pose0,
            plus_delta: Vector6::zeros(),
            minus_base: pose0,
            minus_delta: Vector6::zeros(),
        }; 6];
        let mut p1 = p0;
        for dim in 0..6 {
            let mut plus_delta = Vector6::zeros();
            plus_delta[dim] = eps;
            let mut minus_delta = Vector6::zeros();
            minus_delta[dim] = -eps;
            p0[dim] = PerturbedPair::from_endpoints(
                pose0.retract(&plus_delta),
                pose1,
                pose0.retract(&minus_delta),
                pose1,
            );
            p1[dim] = PerturbedPair::from_endpoints(
                pose0,
                pose1.retract(&plus_delta),
                pose0,
                pose1.retract(&minus_delta),
            );
        }
        Self {
            pose0: p0,
            pose1: p1,
            two_eps: 2.0 * eps,
        }
    }

    pub(crate) fn derivatives_at(&self, time: f64) -> EndpointTransformDerivatives {
        let zero = AffineDerivative {
            d_rotation: Matrix3::zeros(),
            d_translation: Vector3::zeros(),
        };
        let mut derivatives = EndpointTransformDerivatives {
            pose0: [zero; 6],
            pose1: [zero; 6],
        };
        for dim in 0..6 {
            derivatives.pose0[dim] = self.pose0[dim].derivative_at(time, self.two_eps);
            derivatives.pose1[dim] = self.pose1[dim].derivative_at(time, self.two_eps);
        }
        derivatives
    }
}

#[cfg(test)]
pub(crate) fn finite_difference_endpoint_derivative(
    pose0: Pose3,
    pose1: Pose3,
    time: f64,
    eps: f64,
    dim: usize,
    perturb_first: bool,
) -> AffineDerivative {
    let mut plus_delta = Vector6::zeros();
    plus_delta[dim] = eps;
    let mut minus_delta = Vector6::zeros();
    minus_delta[dim] = -eps;

    let (plus0, plus1) = if perturb_first {
        (pose0.retract(&plus_delta), pose1)
    } else {
        (pose0, pose1.retract(&plus_delta))
    };
    let (minus0, minus1) = if perturb_first {
        (pose0.retract(&minus_delta), pose1)
    } else {
        (pose0, pose1.retract(&minus_delta))
    };
    let plus = plus0.interpolate_rt(plus1, time);
    let minus = minus0.interpolate_rt(minus1, time);
    AffineDerivative {
        d_rotation: (plus.rotation_matrix() - minus.rotation_matrix()) / (2.0 * eps),
        d_translation: (plus.translation() - minus.translation()) / (2.0 * eps),
    }
}

pub(crate) fn normalized_normal(correspondence: CtIcpCorrespondence) -> Vector3<f64> {
    let normal = Vector3::from_row_slice(&correspondence.target_normal);
    normal / normal.norm()
}

pub(crate) fn ct_gicp_mahalanobis(
    rotation: Matrix3<f64>,
    correspondence: CtGicpCorrespondence,
) -> Option<Matrix3<f64>> {
    let source_cov = symmetric_matrix3(correspondence.source_cov_row_major);
    let target_cov = symmetric_matrix3(correspondence.target_cov_row_major);
    let fused_cov = target_cov + rotation * source_cov * rotation.transpose();
    if !matrix3_is_finite(&fused_cov) {
        return None;
    }
    let inverse = fused_cov.try_inverse()?;
    if matrix3_is_finite(&inverse) {
        Some(inverse)
    } else {
        None
    }
}

pub(crate) fn symmetric_matrix3(row_major: [f64; 9]) -> Matrix3<f64> {
    let matrix = Matrix3::from_row_slice(&row_major);
    0.5 * (matrix + matrix.transpose())
}

pub(crate) fn matrix3_is_finite(matrix: &Matrix3<f64>) -> bool {
    matrix.iter().all(|value| value.is_finite())
}

pub(crate) fn skew(vector: &Vector3<f64>) -> Matrix3<f64> {
    Matrix3::new(
        0.0, -vector.z, vector.y, vector.z, 0.0, -vector.x, -vector.y, vector.x, 0.0,
    )
}

pub(crate) const SMALL_ANGLE_THRESHOLD: f64 = 1e-4;

pub(crate) fn left_jacobian_so3(omega: &Vector3<f64>) -> Matrix3<f64> {
    let theta = omega.norm();
    let omega_hat = skew(omega);
    let omega_hat2 = omega_hat * omega_hat;
    let theta2 = theta * theta;
    let (c1, c2) = if theta < SMALL_ANGLE_THRESHOLD {
        // 4th-order Taylor series avoids 1 - cos(theta) and theta - sin(theta) cancellation.
        let theta4 = theta2 * theta2;
        (
            0.5 - theta2 / 24.0 + theta4 / 720.0,
            1.0 / 6.0 - theta2 / 120.0 + theta4 / 5040.0,
        )
    } else {
        // Half-angle form avoids 1 - cos(theta) cancellation.
        let sin_half = (0.5 * theta).sin();
        (
            (2.0 * sin_half * sin_half) / theta2,
            (theta - theta.sin()) / (theta2 * theta),
        )
    };
    Matrix3::identity() + c1 * omega_hat + c2 * omega_hat2
}

pub(crate) fn left_jacobian_so3_inverse(omega: &Vector3<f64>) -> Matrix3<f64> {
    let theta = omega.norm();
    let omega_hat = skew(omega);
    let omega_hat2 = omega_hat * omega_hat;
    let theta2 = theta * theta;
    let coeff = if theta < SMALL_ANGLE_THRESHOLD {
        let theta4 = theta2 * theta2;
        1.0 / 12.0 + theta2 / 720.0 + theta4 / 30240.0
    } else {
        // cos(theta/2)/sin(theta/2) = cot(theta/2) avoids both 1 - cos(theta)
        // cancellation near 0 and tan(theta/2) overflow near pi.
        let half = 0.5 * theta;
        (1.0 - half * (half.cos() / half.sin())) / theta2
    };
    Matrix3::identity() - 0.5 * omega_hat + coeff * omega_hat2
}

#[allow(dead_code)]
pub(crate) fn transform_matrix_3x4(pose: Pose3) -> Matrix3x4<f64> {
    let mut matrix = Matrix3x4::zeros();
    matrix
        .fixed_view_mut::<3, 3>(0, 0)
        .copy_from(&pose.rotation_matrix());
    matrix
        .fixed_view_mut::<3, 1>(0, 3)
        .copy_from(&pose.translation());
    matrix
}
