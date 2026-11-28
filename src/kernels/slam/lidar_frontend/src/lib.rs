//! LingTu zero-dependency Rust LiDAR SLAM & ICP front-end kernel (`lingtu_slam_core`).
//!
//! Exposes a non-unwinding `extern "C"` ABI following `src/kernels/CONTRACT.md`:
//! - `std` only (zero external crates)
//! - `catch_unwind` + entry null/capacity validation on every FFI boundary
//! - ABI version, struct-size probes, opaque lifecycle handles, and `lt_slam_last_error`

pub mod bbs3d;
pub mod chunk_store;
pub mod correspondence;
pub mod deskew;
pub mod elevator;
pub mod esekf;
pub mod icp_core;
pub mod ikd_map;
pub mod ikd_tree;
pub mod math;
pub mod reloc_core;
pub mod voxel_map;
pub mod voxelizer;
pub(crate) mod worker_pool;

mod ffi;
pub use ffi::*;

use std::cell::RefCell;
use std::ffi::c_char;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::{Mutex, RwLock};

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
pub use ikd_tree::{IkdTree, LtSlamIkdBox, LtSlamIkdTreeConfig, LtSlamIkdTreeStats};
pub use reloc_core::{
    LtSlamPose3d, LtSlamSavedCandidateEval, LtSlamSavedSelectResult, LT_SLAM_CANDIDATE_CANCELLED,
    LT_SLAM_CANDIDATE_FAILED, LT_SLAM_CANDIDATE_GEN_MISMATCH, LT_SLAM_CANDIDATE_OK,
    LT_SLAM_SAVED_SELECT_AMBIGUOUS, LT_SLAM_SAVED_SELECT_CANCELLED,
    LT_SLAM_SAVED_SELECT_GEN_MISMATCH, LT_SLAM_SAVED_SELECT_NONE, LT_SLAM_SAVED_SELECT_OK,
};
pub use voxel_map::{VoxelMap, VoxelMapConfig};
pub use voxelizer::{
    LtSlamAdaptiveVoxelConfig, LtSlamScaleVoxelConfig, LtSlamScaleVoxelStats, ScaleAwareVoxelizer,
};

pub const LT_SLAM_CORE_ABI_VERSION: u32 = 6;

pub const LT_SLAM_OK: i32 = 0;
pub const LT_SLAM_ERR_NULL_PTR: i32 = -1;
pub const LT_SLAM_ERR_INVALID_ARG: i32 = -2;
pub const LT_SLAM_ERR_CAPACITY: i32 = -3;
pub const LT_SLAM_ERR_DEGENERATE: i32 = -4;
pub const LT_SLAM_ERR_PANIC: i32 = -255;

pub struct LtSlamScaleVoxelizerHandle {
    pub(crate) inner: ScaleAwareVoxelizer,
}

pub struct LtSlamVoxelIndexHandle {
    pub(crate) inner: VoxelNearestIndex,
}

pub struct LtSlamKdTreeHandle {
    pub(crate) inner: FlatKdTree,
}

pub struct LtSlamIkdTreeHandle {
    pub(crate) inner: RwLock<IkdTree>,
}

pub struct LtSlamIkdMapHandle {
    pub(crate) inner: Mutex<IkdMap>,
}

pub struct LtSlamPlaneBatchHandle {
    pub(crate) inner: PlaneBatch,
}

pub struct LtSlamMatchCacheHandle {
    pub(crate) inner: ScanMatchCache,
}

pub struct LtSlamChunkStoreHandle {
    pub(crate) inner: ChunkStore,
}

pub struct LtSlamDoorDetectorHandle {
    pub(crate) inner: DoorDetector,
}

pub struct LtSlamSelfExitHandle {
    pub(crate) inner: SelfExitMachine,
}

thread_local! {
    static LAST_ERROR: RefCell<[u8; 256]> = const { RefCell::new([0u8; 256]) };
}

pub(crate) fn set_last_error(msg: &str) {
    LAST_ERROR.with(|buf| {
        let mut arr = buf.borrow_mut();
        let bytes = msg.as_bytes();
        let n = bytes.len().min(arr.len() - 1);
        arr[..n].copy_from_slice(&bytes[..n]);
        arr[n] = 0;
    });
}

pub(crate) fn clear_last_error() {
    LAST_ERROR.with(|buf| {
        buf.borrow_mut()[0] = 0;
    });
}

#[inline]
pub(crate) fn ffi_guard<F: FnOnce() -> i32>(f: F) -> i32 {
    match catch_unwind(AssertUnwindSafe(f)) {
        Ok(rc) => rc,
        Err(_) => {
            set_last_error("panic caught at lingtu_slam_core C ABI boundary");
            LT_SLAM_ERR_PANIC
        }
    }
}

// ============================================================================
// ABI Version, Error Diagnostic & Struct Size Probes
// ============================================================================

#[no_mangle]
pub extern "C" fn lt_slam_core_abi_version() -> u32 {
    LT_SLAM_CORE_ABI_VERSION
}

#[no_mangle]
pub extern "C" fn lt_slam_last_error() -> *const c_char {
    LAST_ERROR.with(|buf| buf.borrow().as_ptr() as *const c_char)
}

#[no_mangle]
pub extern "C" fn lt_slam_clear_error() {
    let _ = catch_unwind(clear_last_error);
}

#[no_mangle]
pub extern "C" fn lt_slam_raw_timed_point_size() -> usize {
    std::mem::size_of::<LtSlamRawTimedPoint>()
}

#[no_mangle]
pub extern "C" fn lt_slam_point_size() -> usize {
    std::mem::size_of::<LtSlamPoint>()
}

#[no_mangle]
pub extern "C" fn lt_slam_extrinsic_size() -> usize {
    std::mem::size_of::<LtSlamExtrinsic>()
}

#[no_mangle]
pub extern "C" fn lt_slam_imu_pose_size() -> usize {
    std::mem::size_of::<LtSlamImuPose>()
}

#[no_mangle]
pub extern "C" fn lt_slam_end_state_size() -> usize {
    std::mem::size_of::<LtSlamEndState>()
}

#[no_mangle]
pub extern "C" fn lt_slam_deskew_config_size() -> usize {
    std::mem::size_of::<LtSlamDeskewConfig>()
}

#[no_mangle]
pub extern "C" fn lt_slam_scale_voxel_config_size() -> usize {
    std::mem::size_of::<LtSlamScaleVoxelConfig>()
}

#[no_mangle]
pub extern "C" fn lt_slam_scale_voxel_stats_size() -> usize {
    std::mem::size_of::<LtSlamScaleVoxelStats>()
}

#[no_mangle]
pub extern "C" fn lt_slam_adaptive_voxel_config_size() -> usize {
    std::mem::size_of::<LtSlamAdaptiveVoxelConfig>()
}

#[no_mangle]
pub extern "C" fn lt_slam_plane_fit_size() -> usize {
    std::mem::size_of::<LtSlamPlaneFit>()
}

#[no_mangle]
pub extern "C" fn lt_slam_probability_plane_size() -> usize {
    std::mem::size_of::<LtSlamProbabilityPlane>()
}

#[no_mangle]
pub extern "C" fn lt_slam_icp_eval_result_size() -> usize {
    std::mem::size_of::<LtSlamIcpEvalResult>()
}

#[no_mangle]
pub extern "C" fn lt_slam_icp_planar_config_size() -> usize {
    std::mem::size_of::<LtSlamIcpPlanarConfig>()
}

#[no_mangle]
pub extern "C" fn lt_slam_icp_planar_result_size() -> usize {
    std::mem::size_of::<LtSlamIcpPlanarResult>()
}

#[no_mangle]
pub extern "C" fn lt_slam_icp_seed_config_size() -> usize {
    std::mem::size_of::<LtSlamIcpSeedConfig>()
}

#[no_mangle]
pub extern "C" fn lt_slam_icp_seed_result_size() -> usize {
    std::mem::size_of::<LtSlamIcpSeedResult>()
}

#[no_mangle]
pub extern "C" fn lt_slam_ikd_box_size() -> usize {
    std::mem::size_of::<LtSlamIkdBox>()
}

#[no_mangle]
pub extern "C" fn lt_slam_ikdtree_config_size() -> usize {
    std::mem::size_of::<LtSlamIkdTreeConfig>()
}

#[no_mangle]
pub extern "C" fn lt_slam_ikdtree_stats_size() -> usize {
    std::mem::size_of::<LtSlamIkdTreeStats>()
}

#[no_mangle]
pub extern "C" fn lt_slam_eskf_state_size() -> usize {
    std::mem::size_of::<LtSlamEskfState>()
}

#[no_mangle]
pub extern "C" fn lt_slam_eskf_noise_size() -> usize {
    std::mem::size_of::<LtSlamEskfNoise>()
}

#[no_mangle]
pub extern "C" fn lt_slam_ikdmap_config_size() -> usize {
    std::mem::size_of::<LtSlamIkdMapConfig>()
}

#[no_mangle]
pub extern "C" fn lt_slam_ikdmap_add_result_size() -> usize {
    std::mem::size_of::<LtSlamIkdMapAddResult>()
}

#[no_mangle]
pub extern "C" fn lt_slam_hybrid_map_point_size() -> usize {
    std::mem::size_of::<LtSlamHybridMapPoint>()
}

#[no_mangle]
pub extern "C" fn lt_slam_hybrid_point_bucket_span_size() -> usize {
    std::mem::size_of::<LtSlamHybridPointBucketSpan>()
}

#[no_mangle]
pub extern "C" fn lt_slam_hybrid_point_match_size() -> usize {
    std::mem::size_of::<LtSlamHybridPointMatch>()
}

#[no_mangle]
pub extern "C" fn lt_slam_plane_batch_counts_size() -> usize {
    std::mem::size_of::<LtSlamPlaneBatchCounts>()
}

#[no_mangle]
pub extern "C" fn lt_slam_localizability_result_size() -> usize {
    std::mem::size_of::<LtSlamLocalizabilityResult>()
}

#[no_mangle]
pub extern "C" fn lt_slam_match_params_size() -> usize {
    std::mem::size_of::<LtSlamMatchParams>()
}

#[no_mangle]
pub extern "C" fn lt_slam_match_eval_result_size() -> usize {
    std::mem::size_of::<LtSlamMatchEvalResult>()
}

#[no_mangle]
pub extern "C" fn lt_slam_chunk_point_size() -> usize {
    std::mem::size_of::<LtSlamChunkPoint>()
}

#[no_mangle]
pub extern "C" fn lt_slam_map_metadata_size() -> usize {
    std::mem::size_of::<LtSlamMapMetadata>()
}

#[no_mangle]
pub extern "C" fn lt_slam_pose3d_size() -> usize {
    std::mem::size_of::<LtSlamPose3d>()
}

#[no_mangle]
pub extern "C" fn lt_slam_saved_candidate_eval_size() -> usize {
    std::mem::size_of::<LtSlamSavedCandidateEval>()
}

#[no_mangle]
pub extern "C" fn lt_slam_saved_select_result_size() -> usize {
    std::mem::size_of::<LtSlamSavedSelectResult>()
}

#[no_mangle]
pub extern "C" fn lt_slam_door_config_size() -> usize {
    std::mem::size_of::<LtSlamDoorConfig>()
}

#[no_mangle]
pub extern "C" fn lt_slam_door_output_size() -> usize {
    std::mem::size_of::<LtSlamDoorOutput>()
}

#[no_mangle]
pub extern "C" fn lt_slam_self_exit_config_size() -> usize {
    std::mem::size_of::<LtSlamSelfExitConfig>()
}

#[no_mangle]
pub extern "C" fn lt_slam_self_exit_frame_size() -> usize {
    std::mem::size_of::<LtSlamSelfExitFrame>()
}

#[no_mangle]
pub extern "C" fn lt_slam_self_exit_output_size() -> usize {
    std::mem::size_of::<LtSlamSelfExitOutput>()
}


#[cfg(test)]
mod tests;
