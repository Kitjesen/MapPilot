//! Loop-closure candidate filtering, submap voxel downsampling, directional
//! descriptors, flat KD-tree, PCA normal estimation, trimmed 4-DoF / 6-DoF
//! point-to-plane registration, Fisher/Hessian observability, inverse-consistency
//! verification, and temporal/spatial consensus.
//!
//! Pure safe Rust (`0 unsafe`, `std` only).

mod candidates;
mod consensus;
mod plane_info;
mod registration;
mod spatial;
mod types;

pub use candidates::{collect_needed_indices, collect_spatial_queries, SpatialQuery};
pub use consensus::{register_6dof_p2plane, verify_loop_constraints_cached, LoopBatchOutput};
pub use plane_info::{
    body_right_information_upper, gravity_left_to_body_right_jacobian, measure_plane_information,
    point_to_plane_jacobian, refine_plane_information, unflatten_mat4,
};
pub use registration::{verify_sequential_lazy, verify_sequential_prepared};
pub use spatial::{
    build_submap_cached, gravity_aligned_cloud, voxel_downsample, voxel_key, FlatKdTree,
    NormalEstimate, PreparedCloud, VoxelKey,
};
pub use types::*;
