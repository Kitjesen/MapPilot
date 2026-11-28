//! Pose algebra helpers matching `src/localization/map_optimization/pose_math.hpp`.
//!
//! Pure safe Rust (`0 unsafe`, `std` only), re-exporting canonical implementations
//! from [`crate::se3`] to avoid duplicating math.

pub use crate::se3::{
    between_poses, compose_pose, gravity_preserving_alignment, inverse_pose, is_valid_pose,
    normalize_pose, pose_rpy, pose_translation_distance, pose_with_rpy, pose_xy_distance,
    pose_yaw_difference, rotate_vector, wrap_angle, LtMapOptPose, RigidTransform,
};

#[inline]
pub fn square(value: f64) -> f64 {
    value * value
}
