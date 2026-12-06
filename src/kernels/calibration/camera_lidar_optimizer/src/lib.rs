use nalgebra::{SMatrix, SVector};

mod ffi;
mod math;
mod solver;
mod types;

#[cfg(test)]
mod tests;

pub type Vector6 = SVector<f64, 6>;
pub type Matrix3x6 = SMatrix<f64, 3, 6>;
pub type Matrix6x12 = SMatrix<f64, 6, 12>;
pub type Matrix12 = SMatrix<f64, 12, 12>;
pub type Vector12 = SVector<f64, 12>;

pub(crate) const DEFAULT_DERIVATIVE_EPS: f64 = 1e-6;
pub(crate) const ABI_VERSION: u32 = 2;

pub const LINGTU_CAMERA_LIDAR_OPT_OK: i32 = 0;
pub const LINGTU_CAMERA_LIDAR_OPT_NULL_POINTER: i32 = -1;
pub const LINGTU_CAMERA_LIDAR_OPT_INVALID_POSE: i32 = -2;
pub const LINGTU_CAMERA_LIDAR_OPT_INVALID_CORRESPONDENCE: i32 = -3;
pub const LINGTU_CAMERA_LIDAR_OPT_EMPTY_CORRESPONDENCES: i32 = -4;
pub const LINGTU_CAMERA_LIDAR_OPT_INVALID_DERIVATIVE_STEP: i32 = -5;
pub const LINGTU_CAMERA_LIDAR_OPT_INVALID_COVARIANCE: i32 = -6;
pub const LINGTU_CAMERA_LIDAR_OPT_LINEAR_SOLVE_FAILED: i32 = -7;
pub const LINGTU_CAMERA_LIDAR_OPT_INSUFFICIENT_OUTPUT_CAPACITY: i32 = -8;
pub const LINGTU_CAMERA_LIDAR_OPT_PANIC: i32 = -255;

pub use ffi::*;
pub use solver::{
    build_ct_gicp_nearest_neighbor_correspondences, ct_gicp_residual_vector, ct_icp_residual,
    linearize_ct_gicp_fixed_correspondences, linearize_ct_gicp_fixed_correspondences_with_step,
    linearize_ct_icp_fixed_correspondences, linearize_ct_icp_fixed_correspondences_with_step,
    optimize_ct_gicp_dynamic_two_pose, optimize_ct_gicp_two_pose,
};
pub use types::*;
