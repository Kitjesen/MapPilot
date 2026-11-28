//! Portable Gateway PCLD v1/v2 wire codec, stateful voxel scene cache,
//! viewer raster/semantic ops, and sim binary packers/unpacker kernel.
//!
//! Zero external dependencies (`std` only). Pure algorithm submodules enforce
//! `#![forbid(unsafe_code)]`; panic-free `extern "C"` symbols live in `ffi`
//! matching `include/lingtu/pointcloud_codec.h` and `src/kernels/CONTRACT.md`.

pub const LT_POINTCLOUD_CODEC_ABI_VERSION: u32 = 3;

pub mod codec;
pub mod ffi;
pub mod scene_cache;
pub mod sim_pack;
pub mod viewer_ops;

pub use codec::{
    LtPointCloudHeader, PCLD_FLAG_HAS_COLOR, PCLD_MAGIC, PCLD_MAX_STREAM_CODE,
    PCLD_V1_HEADER_SIZE, PCLD_V2_HEADER_BASE_SIZE, PCLD_VERSION_V1, PCLD_VERSION_V2,
};
pub use ffi::*;
pub use scene_cache::{
    pack_voxel_key_f32, pack_voxel_key_f64, quantize_axis_f32, quantize_axis_f64,
    voxel_downsample_f32, voxel_downsample_f64, LtCloudSceneCache, LtSceneCacheConfig,
    LT_SCENE_INGEST_MERGE, LT_SCENE_INGEST_MERGE_REPLACE_XY, LT_SCENE_INGEST_PROMOTE_HITS,
    LT_SCENE_INGEST_PROMOTE_HITS_REPLACE_XY, LT_SCENE_INGEST_RECORD_HITS,
    LT_SCENE_INGEST_REPLACE, LT_SCENE_INGEST_UPDATE_CLEAN, VOXEL_KEY_BIAS,
};
pub use sim_pack::{
    pack_livox_custom_points, pack_pointcloud2_xyzitr, unpack_pointcloud2_xyz_strided,
    LT_LIVOX_CUSTOM_POINT_BYTES, LT_POINTCLOUD2_XYZITR_STEP,
};
pub use viewer_ops::{
    downsample_min_observed_z_f32, downsample_occupancy_grid, fallback_label_color,
    grid_downsample_factor, map_semantic_colors_i32, LtMinZDownsampleStats,
    LtOccupancyGridSummary,
};
