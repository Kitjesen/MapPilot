use nalgebra::{Matrix3, Matrix6, Quaternion, UnitQuaternion, Vector3};

use crate::ffi::positive_or_default;
use crate::math::{left_jacobian_so3, left_jacobian_so3_inverse};
use crate::{Matrix12, Vector12, Vector6, DEFAULT_DERIVATIVE_EPS};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose3 {
    pub t_xyz: [f64; 3],
    pub q_wxyz: [f64; 4],
}

impl Pose3 {
    pub fn identity() -> Self {
        Self {
            t_xyz: [0.0, 0.0, 0.0],
            q_wxyz: [1.0, 0.0, 0.0, 0.0],
        }
    }

    pub fn try_new(t_xyz: [f64; 3], q_wxyz: [f64; 4]) -> Option<Self> {
        if !t_xyz.iter().all(|value| value.is_finite())
            || !q_wxyz.iter().all(|value| value.is_finite())
        {
            return None;
        }
        let norm = q_wxyz.iter().map(|value| value * value).sum::<f64>().sqrt();
        if norm <= 1e-12 {
            return None;
        }
        let mut q = [
            q_wxyz[0] / norm,
            q_wxyz[1] / norm,
            q_wxyz[2] / norm,
            q_wxyz[3] / norm,
        ];
        if q[0] < 0.0 {
            for value in &mut q {
                *value = -*value;
            }
        }
        Some(Self { t_xyz, q_wxyz: q })
    }

    pub fn from_parts(translation: Vector3<f64>, rotation: UnitQuaternion<f64>) -> Self {
        let q = rotation.into_inner();
        Self::try_new(
            [translation.x, translation.y, translation.z],
            [q.w, q.i, q.j, q.k],
        )
        .expect("unit quaternion must produce a valid pose")
    }

    pub fn translation(self) -> Vector3<f64> {
        Vector3::new(self.t_xyz[0], self.t_xyz[1], self.t_xyz[2])
    }

    pub fn rotation(self) -> UnitQuaternion<f64> {
        UnitQuaternion::new_normalize(Quaternion::new(
            self.q_wxyz[0],
            self.q_wxyz[1],
            self.q_wxyz[2],
            self.q_wxyz[3],
        ))
    }

    pub fn rotation_matrix(self) -> Matrix3<f64> {
        self.rotation().to_rotation_matrix().into_inner()
    }

    pub fn compose(self, rhs: Self) -> Self {
        let rotation = self.rotation();
        Self::from_parts(
            self.translation() + rotation.transform_vector(&rhs.translation()),
            rotation * rhs.rotation(),
        )
    }

    pub fn inverse(self) -> Self {
        let rotation_inv = self.rotation().inverse();
        Self::from_parts(
            rotation_inv.transform_vector(&(-self.translation())),
            rotation_inv,
        )
    }

    pub fn between(self, rhs: Self) -> Self {
        self.inverse().compose(rhs)
    }

    pub fn exp(delta: &Vector6) -> Self {
        let omega = Vector3::new(delta[0], delta[1], delta[2]);
        let upsilon = Vector3::new(delta[3], delta[4], delta[5]);
        let rotation = UnitQuaternion::from_scaled_axis(omega);
        let translation = left_jacobian_so3(&omega) * upsilon;
        Self::from_parts(translation, rotation)
    }

    pub fn log(self) -> Vector6 {
        let omega = self.rotation().scaled_axis();
        let upsilon = left_jacobian_so3_inverse(&omega) * self.translation();
        Vector6::from_row_slice(&[omega.x, omega.y, omega.z, upsilon.x, upsilon.y, upsilon.z])
    }

    pub fn retract(self, delta: &Vector6) -> Self {
        self.compose(Self::exp(delta))
    }

    pub fn transform_point(self, point: &Vector3<f64>) -> Vector3<f64> {
        self.rotation().transform_vector(point) + self.translation()
    }

    pub fn interpolate_rt(self, rhs: Self, t: f64) -> Self {
        let clamped = t.clamp(0.0, 1.0);
        let delta = self.between(rhs).log() * clamped;
        self.compose(Self::exp(&delta))
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CtIcpCorrespondence {
    pub time: f64,
    pub source_xyz: [f64; 3],
    pub target_xyz: [f64; 3],
    pub target_normal: [f64; 3],
}

impl CtIcpCorrespondence {
    pub fn try_new(
        time: f64,
        source_xyz: [f64; 3],
        target_xyz: [f64; 3],
        target_normal: [f64; 3],
    ) -> Option<Self> {
        let item = Self {
            time,
            source_xyz,
            target_xyz,
            target_normal,
        };
        if item.is_valid() {
            Some(item)
        } else {
            None
        }
    }

    pub(crate) fn is_valid(self) -> bool {
        self.time.is_finite()
            && self.source_xyz.iter().all(|value| value.is_finite())
            && self.target_xyz.iter().all(|value| value.is_finite())
            && self.target_normal.iter().all(|value| value.is_finite())
            && Vector3::from_row_slice(&self.target_normal).norm() > 1e-12
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CtGicpCorrespondence {
    pub time: f64,
    pub source_xyz: [f64; 3],
    pub target_xyz: [f64; 3],
    pub source_cov_row_major: [f64; 9],
    pub target_cov_row_major: [f64; 9],
}

impl CtGicpCorrespondence {
    pub fn try_new(
        time: f64,
        source_xyz: [f64; 3],
        target_xyz: [f64; 3],
        source_cov_row_major: [f64; 9],
        target_cov_row_major: [f64; 9],
    ) -> Option<Self> {
        let item = Self {
            time,
            source_xyz,
            target_xyz,
            source_cov_row_major,
            target_cov_row_major,
        };
        if item.is_valid() {
            Some(item)
        } else {
            None
        }
    }

    pub(crate) fn is_valid(self) -> bool {
        self.time.is_finite()
            && self.source_xyz.iter().all(|value| value.is_finite())
            && self.target_xyz.iter().all(|value| value.is_finite())
            && self
                .source_cov_row_major
                .iter()
                .all(|value| value.is_finite())
            && self
                .target_cov_row_major
                .iter()
                .all(|value| value.is_finite())
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CtGicpSourcePoint {
    pub time: f64,
    pub xyz: [f64; 3],
    pub cov_row_major: [f64; 9],
}

impl CtGicpSourcePoint {
    pub fn try_new(time: f64, xyz: [f64; 3], cov_row_major: [f64; 9]) -> Option<Self> {
        let item = Self {
            time,
            xyz,
            cov_row_major,
        };
        if item.is_valid() {
            Some(item)
        } else {
            None
        }
    }

    pub(crate) fn is_valid(self) -> bool {
        self.time.is_finite()
            && self.xyz.iter().all(|value| value.is_finite())
            && self.cov_row_major.iter().all(|value| value.is_finite())
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CtGicpTargetPoint {
    pub xyz: [f64; 3],
    pub cov_row_major: [f64; 9],
}

impl CtGicpTargetPoint {
    pub fn try_new(xyz: [f64; 3], cov_row_major: [f64; 9]) -> Option<Self> {
        let item = Self { xyz, cov_row_major };
        if item.is_valid() {
            Some(item)
        } else {
            None
        }
    }

    pub(crate) fn is_valid(self) -> bool {
        self.xyz.iter().all(|value| value.is_finite())
            && self.cov_row_major.iter().all(|value| value.is_finite())
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CameraLidarPose3Ffi {
    pub t_xyz: [f64; 3],
    pub q_wxyz: [f64; 4],
}

impl CameraLidarPose3Ffi {
    pub(crate) fn to_pose3(self) -> Option<Pose3> {
        Pose3::try_new(self.t_xyz, self.q_wxyz)
    }

    pub(crate) fn from_pose3(pose: Pose3) -> Self {
        Self {
            t_xyz: pose.t_xyz,
            q_wxyz: pose.q_wxyz,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CameraLidarCtIcpCorrespondenceFfi {
    pub time: f64,
    pub source_xyz: [f64; 3],
    pub target_xyz: [f64; 3],
    pub target_normal: [f64; 3],
}

impl CameraLidarCtIcpCorrespondenceFfi {
    pub(crate) fn to_kernel(self) -> Option<CtIcpCorrespondence> {
        CtIcpCorrespondence::try_new(
            self.time,
            self.source_xyz,
            self.target_xyz,
            self.target_normal,
        )
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CameraLidarCtGicpCorrespondenceFfi {
    pub time: f64,
    pub source_xyz: [f64; 3],
    pub target_xyz: [f64; 3],
    pub source_cov_row_major: [f64; 9],
    pub target_cov_row_major: [f64; 9],
}

impl CameraLidarCtGicpCorrespondenceFfi {
    pub(crate) fn to_kernel(self) -> Option<CtGicpCorrespondence> {
        CtGicpCorrespondence::try_new(
            self.time,
            self.source_xyz,
            self.target_xyz,
            self.source_cov_row_major,
            self.target_cov_row_major,
        )
    }

    pub(crate) fn from_kernel(correspondence: CtGicpCorrespondence) -> Self {
        Self {
            time: correspondence.time,
            source_xyz: correspondence.source_xyz,
            target_xyz: correspondence.target_xyz,
            source_cov_row_major: correspondence.source_cov_row_major,
            target_cov_row_major: correspondence.target_cov_row_major,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CameraLidarCtGicpSourcePointFfi {
    pub time: f64,
    pub xyz: [f64; 3],
    pub cov_row_major: [f64; 9],
}

impl CameraLidarCtGicpSourcePointFfi {
    pub(crate) fn to_kernel(self) -> Option<CtGicpSourcePoint> {
        CtGicpSourcePoint::try_new(self.time, self.xyz, self.cov_row_major)
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CameraLidarCtGicpTargetPointFfi {
    pub xyz: [f64; 3],
    pub cov_row_major: [f64; 9],
}

impl CameraLidarCtGicpTargetPointFfi {
    pub(crate) fn to_kernel(self) -> Option<CtGicpTargetPoint> {
        CtGicpTargetPoint::try_new(self.xyz, self.cov_row_major)
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CameraLidarTwoPoseLinearizationFfi {
    pub cost: f64,
    pub used_correspondences: u64,
    pub hessian_12x12_row_major: [f64; 144],
    pub gradient_12: [f64; 12],
    pub rhs_12: [f64; 12],
}

impl CameraLidarTwoPoseLinearizationFfi {
    pub(crate) fn from_kernel(linearization: &CtIcpLinearization) -> Self {
        let hessian = linearization.hessian_12x12();
        let mut hessian_12x12_row_major = [0.0; 144];
        for row in 0..12 {
            for col in 0..12 {
                hessian_12x12_row_major[row * 12 + col] = hessian[(row, col)];
            }
        }

        let mut gradient_12 = [0.0; 12];
        let mut rhs_12 = [0.0; 12];
        for idx in 0..6 {
            gradient_12[idx] = linearization.gradient0[idx];
            gradient_12[6 + idx] = linearization.gradient1[idx];
            rhs_12[idx] = linearization.rhs0[idx];
            rhs_12[6 + idx] = linearization.rhs1[idx];
        }

        Self {
            cost: linearization.cost,
            used_correspondences: linearization.used_correspondences as u64,
            hessian_12x12_row_major,
            gradient_12,
            rhs_12,
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CameraLidarTwoPoseOptimizerConfigFfi {
    pub max_iterations: u32,
    pub derivative_eps: f64,
    pub initial_lambda: f64,
    pub lambda_factor: f64,
    pub step_tolerance: f64,
    pub relative_cost_tolerance: f64,
    pub prior_precision: f64,
    pub between_precision: f64,
}

impl CameraLidarTwoPoseOptimizerConfigFfi {
    pub(crate) fn to_config(self) -> Option<TwoPoseOptimizerConfig> {
        let max_iterations = if self.max_iterations == 0 {
            10
        } else {
            self.max_iterations as usize
        };
        let derivative_eps = positive_or_default(self.derivative_eps, DEFAULT_DERIVATIVE_EPS)?;
        let initial_lambda = positive_or_default(self.initial_lambda, 1e-3)?;
        let lambda_factor = positive_or_default(self.lambda_factor, 10.0)?;
        let step_tolerance = positive_or_default(self.step_tolerance, 1e-7)?;
        let relative_cost_tolerance = positive_or_default(self.relative_cost_tolerance, 1e-8)?;
        if !self.prior_precision.is_finite()
            || !self.between_precision.is_finite()
            || self.prior_precision < 0.0
            || self.between_precision < 0.0
        {
            return None;
        }
        Some(TwoPoseOptimizerConfig {
            max_iterations,
            derivative_eps,
            initial_lambda,
            lambda_factor,
            step_tolerance,
            relative_cost_tolerance,
            prior_precision: self.prior_precision,
            between_precision: self.between_precision,
        })
    }
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct CameraLidarTwoPoseOptimizationResultFfi {
    pub pose0: CameraLidarPose3Ffi,
    pub pose1: CameraLidarPose3Ffi,
    pub initial_cost: f64,
    pub final_cost: f64,
    pub iterations: u32,
    pub accepted_steps: u32,
    pub last_lambda: f64,
    pub used_correspondences: u64,
}

impl CameraLidarTwoPoseOptimizationResultFfi {
    pub(crate) fn from_kernel(result: &TwoPoseOptimizationResult) -> Self {
        Self {
            pose0: CameraLidarPose3Ffi::from_pose3(result.pose0),
            pose1: CameraLidarPose3Ffi::from_pose3(result.pose1),
            initial_cost: result.initial_cost,
            final_cost: result.final_cost,
            iterations: result.iterations as u32,
            accepted_steps: result.accepted_steps as u32,
            last_lambda: result.last_lambda,
            used_correspondences: result.used_correspondences as u64,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct TwoPoseOptimizerConfig {
    pub max_iterations: usize,
    pub derivative_eps: f64,
    pub initial_lambda: f64,
    pub lambda_factor: f64,
    pub step_tolerance: f64,
    pub relative_cost_tolerance: f64,
    pub prior_precision: f64,
    pub between_precision: f64,
}

impl Default for TwoPoseOptimizerConfig {
    fn default() -> Self {
        Self {
            max_iterations: 10,
            derivative_eps: DEFAULT_DERIVATIVE_EPS,
            initial_lambda: 1e-3,
            lambda_factor: 10.0,
            step_tolerance: 1e-7,
            relative_cost_tolerance: 1e-8,
            prior_precision: 1e3,
            between_precision: 1e5,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct TwoPoseOptimizationResult {
    pub pose0: Pose3,
    pub pose1: Pose3,
    pub initial_cost: f64,
    pub final_cost: f64,
    pub iterations: usize,
    pub accepted_steps: usize,
    pub last_lambda: f64,
    pub used_correspondences: usize,
}

#[derive(Clone, Debug)]
pub struct CtIcpLinearization {
    pub cost: f64,
    pub used_correspondences: usize,
    pub h00: Matrix6<f64>,
    pub h01: Matrix6<f64>,
    pub h11: Matrix6<f64>,
    pub gradient0: Vector6,
    pub gradient1: Vector6,
    pub rhs0: Vector6,
    pub rhs1: Vector6,
}

impl CtIcpLinearization {
    pub fn hessian_12x12(&self) -> Matrix12 {
        let mut h = Matrix12::zeros();
        h.fixed_view_mut::<6, 6>(0, 0).copy_from(&self.h00);
        h.fixed_view_mut::<6, 6>(0, 6).copy_from(&self.h01);
        h.fixed_view_mut::<6, 6>(6, 0)
            .copy_from(&self.h01.transpose());
        h.fixed_view_mut::<6, 6>(6, 6).copy_from(&self.h11);
        h
    }

    pub fn gradient_12(self) -> Vector12 {
        let mut gradient = Vector12::zeros();
        gradient.fixed_rows_mut::<6>(0).copy_from(&self.gradient0);
        gradient.fixed_rows_mut::<6>(6).copy_from(&self.gradient1);
        gradient
    }

    pub fn rhs_12(self) -> Vector12 {
        let mut rhs = Vector12::zeros();
        rhs.fixed_rows_mut::<6>(0).copy_from(&self.rhs0);
        rhs.fixed_rows_mut::<6>(6).copy_from(&self.rhs1);
        rhs
    }
}

#[derive(Clone, Debug)]
pub enum CalibrationKernelError {
    InvalidPose,
    InvalidCorrespondence(usize),
    InvalidCovariance(usize),
    EmptyCorrespondences,
    InvalidDerivativeStep,
    LinearSolveFailed,
    InsufficientOutputCapacity,
}
