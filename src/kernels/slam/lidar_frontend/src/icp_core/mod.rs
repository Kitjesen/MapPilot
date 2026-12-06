//! Spatial-voxel & flat KD-tree nearest-neighbor lookup, 5-point / probabilistic
//! plane normal & covariance estimation, SE(3) 6x6 normal-equation accumulation,
//! and bounded planar Gauss-Newton ICP refinement.

mod align;
mod plane_fit;
mod spatial_index;
mod types;

pub use align::{align_planar, evaluate_fixed_transform, verify_seed_planar};
pub use plane_fit::{
    accumulate_p2plane_6x6, accumulate_p2point_6x6, fit_plane_5pt, fit_plane_pca,
    fit_probability_plane, ieskf_pack_and_accumulate_pose6, plane_residual_variance,
    scaled_plane_information,
};
pub use spatial_index::{FlatKdTree, VoxelNearestIndex};
pub use types::*;
