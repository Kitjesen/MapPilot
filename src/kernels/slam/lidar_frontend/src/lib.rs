//! LingTu zero-dependency Rust LiDAR SLAM & ICP front-end kernel (`lingtu_slam_core`).

pub mod bbs3d;
pub mod chunk_store;
pub mod correspondence;
pub mod deskew;
pub mod elevator;
pub mod esekf;
pub mod icp_core;
pub mod ikd_map;
pub mod math;
pub mod reloc_core;
pub mod spatial_point_grid;
pub mod voxel_map;
pub mod voxelizer;
pub(crate) mod worker_pool;

pub use bbs3d::{Bbs3dConfig, Bbs3dLocalizer, Bbs3dResult};
pub use chunk_store::{ChunkStore, LtSlamChunkPoint, LtSlamMapMetadata};
pub use correspondence::{
    LtSlamHybridPointMatch, LtSlamLocalizabilityResult, LtSlamMatchEvalResult, LtSlamMatchParams,
    ScanMatchCache, LT_SLAM_LOCALIZABILITY_OBSERVABLE, LT_SLAM_LOCALIZABILITY_PARTIAL,
    LT_SLAM_LOCALIZABILITY_UNOBSERVABLE,
};
pub use deskew::{
    LtSlamDeskewConfig, LtSlamEndState, LtSlamExtrinsic, LtSlamImuPose, LtSlamPoint,
    LtSlamRawTimedPoint,
};
pub use elevator::{
    DoorDetector, LtSlamDoorConfig, LtSlamDoorOutput, LtSlamSelfExitConfig, LtSlamSelfExitFrame,
    LtSlamSelfExitOutput, SelfExitMachine, LT_SLAM_ELEV_PHASE_ACCELERATING,
    LT_SLAM_ELEV_PHASE_CONSTANT_SPEED, LT_SLAM_ELEV_PHASE_DECELERATING, LT_SLAM_ELEV_PHASE_IDLE,
    LT_SLAM_ELEV_PHASE_STOP_CHECK,
};
pub use esekf::{LtSlamEskfNoise, LtSlamEskfState};
pub use icp_core::{
    FlatKdTree, LtSlamIcpEvalResult, LtSlamIcpPlanarConfig, LtSlamIcpPlanarResult,
    LtSlamIcpSeedConfig, LtSlamIcpSeedResult, LtSlamPlaneFit, LtSlamProbabilityPlane,
    VoxelNearestIndex, LT_SLAM_SEED_CANCELLED, LT_SLAM_SEED_INVALID, LT_SLAM_SEED_OK,
    LT_SLAM_SEED_OUTSIDE_SEARCH, LT_SLAM_SEED_QUALITY_REJECTED,
};
pub use ikd_map::{
    IkdMap, LtSlamHybridMapPoint, LtSlamHybridPointBucketSpan, LtSlamIkdMapAddResult,
    LtSlamIkdMapConfig, LtSlamPlaneBatchCounts, PlaneBatch,
};
pub use reloc_core::{
    LtSlamPose3d, LtSlamSavedCandidateEval, LtSlamSavedSelectResult, LT_SLAM_CANDIDATE_CANCELLED,
    LT_SLAM_CANDIDATE_FAILED, LT_SLAM_CANDIDATE_GEN_MISMATCH, LT_SLAM_CANDIDATE_OK,
    LT_SLAM_SAVED_SELECT_AMBIGUOUS, LT_SLAM_SAVED_SELECT_CANCELLED,
    LT_SLAM_SAVED_SELECT_GEN_MISMATCH, LT_SLAM_SAVED_SELECT_NONE, LT_SLAM_SAVED_SELECT_OK,
};
pub use spatial_point_grid::{LtSlamIkdBox, SpatialPointGrid};
pub use voxel_map::{VoxelMap, VoxelMapConfig};
pub use voxelizer::{
    LtSlamAdaptiveVoxelConfig, LtSlamScaleVoxelConfig, LtSlamScaleVoxelStats, ScaleAwareVoxelizer,
};

#[cfg(test)]
mod tests;
