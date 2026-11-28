#pragma once

#include <cstddef>
#include <cstdint>

#if defined(_WIN32)
#  if defined(LINGTU_POINTCLOUD_CODEC_BUILD)
#    define LINGTU_POINTCLOUD_CODEC_API __declspec(dllexport)
#  else
#    define LINGTU_POINTCLOUD_CODEC_API __declspec(dllimport)
#  endif
#else
#  define LINGTU_POINTCLOUD_CODEC_API __attribute__((visibility("default")))
#endif

extern "C" {

// Opaque handle for the stateful Rust voxel scene cache.
struct LtCloudSceneCache;

// Decoded PCLD v1/v2 frame metadata (296 bytes, zero implicit padding).
struct LtPointCloudHeader {
  std::uint8_t version;
  std::uint8_t flags;
  std::uint8_t stream_code;
  std::uint8_t frame_id_len;
  std::uint32_t count;
  float scale;
  float origin_x;
  float origin_y;
  float origin_z;
  std::uint32_t epoch;
  std::uint32_t sequence;
  double stamp_s;
  std::uint8_t frame_id[256];
};

// Scene cache configuration struct for ABI size verification (24 bytes).
struct LtSceneCacheConfig {
  double voxel_size;
  std::uint32_t max_points;
  std::int32_t min_hits;
  std::int32_t stale_grace;
  std::uint32_t max_stale_drops;
};

// Output statistics for lt_downsample_min_observed_z_f32 (24 bytes, zero padding).
struct LtMinZDownsampleStats {
  std::uint32_t out_rows;
  std::uint32_t out_cols;
  std::uint32_t valid_count;
  std::uint32_t has_valid;
  float min_z;
  float max_z;
};

// Output summary for occupancy grid validation and coarsening (24 bytes, zero padding).
struct LtOccupancyGridSummary {
  std::uint32_t out_rows;
  std::uint32_t out_cols;
  std::uint32_t factor;
  std::uint32_t unknown_count;
  std::uint32_t free_count;
  std::uint32_t occupied_count;
};

// Scene cache ingest modes for lt_scene_cache_ingest.
enum LtSceneIngestMode : std::uint32_t {
  LT_SCENE_INGEST_REPLACE = 0,
  LT_SCENE_INGEST_MERGE = 1,
  LT_SCENE_INGEST_MERGE_REPLACE_XY = 2,
  LT_SCENE_INGEST_UPDATE_CLEAN = 3,
  LT_SCENE_INGEST_RECORD_HITS = 4,
  LT_SCENE_INGEST_PROMOTE_HITS = 5,
  LT_SCENE_INGEST_PROMOTE_HITS_REPLACE_XY = 6,
};

// ABI version (3) and struct-size / record-stride probes (src/kernels/CONTRACT.md).
LINGTU_POINTCLOUD_CODEC_API std::uint32_t lt_pointcloud_codec_abi_version();
LINGTU_POINTCLOUD_CODEC_API std::uint32_t lt_pointcloud_codec_sizeof_header();
LINGTU_POINTCLOUD_CODEC_API std::uint32_t lt_scene_cache_sizeof_config();
LINGTU_POINTCLOUD_CODEC_API std::uint32_t lt_viewer_ops_sizeof_min_z_stats();
LINGTU_POINTCLOUD_CODEC_API std::uint32_t lt_viewer_ops_sizeof_occupancy_summary();
LINGTU_POINTCLOUD_CODEC_API std::uint32_t lt_sim_pack_pointcloud2_step();
LINGTU_POINTCLOUD_CODEC_API std::uint32_t lt_sim_pack_livox_point_bytes();

// Encodes contiguous float32 XYZ points into LingTu PCLD v1.
//
// Uses float64 bounding-box center origin and adaptive wire scale matching
// runtime.utils.binary_codec.encode_pointcloud. Returns 0 on success, -5 on
// non-finite coordinates, -6 on int16 overflow, or other negative codes on
// invalid arguments / allocation failure. Release `*out` with lingtu_free_buffer.
LINGTU_POINTCLOUD_CODEC_API int lingtu_encode_pointcloud_v1(
    const float* xyz,
    std::uint32_t count,
    float scale,
    const std::uint8_t* colors,
    std::uint8_t has_colors,
    std::uint8_t** out,
    std::size_t* out_len);

LINGTU_POINTCLOUD_CODEC_API int lingtu_encode_pointcloud_v1_f64(
    const float* xyz,
    std::uint32_t count,
    double scale,
    const std::uint8_t* colors,
    std::uint8_t has_colors,
    std::uint8_t** out,
    std::size_t* out_len);

// Encodes contiguous float32 XYZ points into LingTu PCLD v2.
//
// frame_id holds frame_id_len UTF-8 bytes (0..255); stream_code is 0=cloud,
// 1=map, 2=scan, 3=reset. Returns 0 on success, -5 on non-finite coordinates,
// -6 on int16 overflow, or other negative codes on invalid arguments.
LINGTU_POINTCLOUD_CODEC_API int lingtu_encode_pointcloud_v2(
    const float* xyz,
    std::uint32_t count,
    double scale,
    const std::uint8_t* colors,
    std::uint8_t has_colors,
    const char* frame_id,
    std::uint8_t frame_id_len,
    std::uint32_t epoch,
    std::uint32_t sequence,
    double stamp_s,
    std::uint8_t stream_code,
    std::uint8_t** out,
    std::size_t* out_len);

// Decodes a PCLD v1 or v2 binary frame into caller-allocated buffers.
//
// Pass out_xyz == nullptr && out_rgb == nullptr && capacities == 0 to validate
// and populate out_header only. Returns 0 on success or a negative error code.
LINGTU_POINTCLOUD_CODEC_API int lingtu_decode_pointcloud(
    const std::uint8_t* data,
    std::size_t data_len,
    LtPointCloudHeader* out_header,
    float* out_xyz,
    std::size_t out_xyz_cap_points,
    std::uint8_t* out_rgb,
    std::size_t out_rgb_cap_points);

LINGTU_POINTCLOUD_CODEC_API void lingtu_free_buffer(std::uint8_t* ptr);

// Stateful voxel scene cache lifecycle & operations.
LINGTU_POINTCLOUD_CODEC_API LtCloudSceneCache* lt_scene_cache_create(
    double voxel_size,
    std::uint32_t max_points,
    std::int32_t min_hits,
    std::int32_t stale_grace,
    std::uint32_t max_stale_drops);

LINGTU_POINTCLOUD_CODEC_API void lt_scene_cache_destroy(LtCloudSceneCache* cache);
LINGTU_POINTCLOUD_CODEC_API int lt_scene_cache_clear(LtCloudSceneCache* cache);

LINGTU_POINTCLOUD_CODEC_API int lt_scene_cache_configure(
    LtCloudSceneCache* cache,
    double voxel_size,
    std::uint32_t max_points,
    std::int32_t min_hits,
    std::int32_t stale_grace,
    std::uint32_t max_stale_drops);

LINGTU_POINTCLOUD_CODEC_API int lt_scene_cache_last_error(const LtCloudSceneCache* cache);
LINGTU_POINTCLOUD_CODEC_API std::uint32_t lt_scene_cache_point_count(const LtCloudSceneCache* cache);

LINGTU_POINTCLOUD_CODEC_API int lt_scene_cache_ingest(
    LtCloudSceneCache* cache,
    const float* xyz,
    std::uint32_t count,
    std::uint32_t mode,
    std::uint32_t* out_point_count);

LINGTU_POINTCLOUD_CODEC_API int lt_scene_cache_points(
    const LtCloudSceneCache* cache,
    float* out_xyz,
    std::uint32_t cap_points,
    std::uint32_t* out_count);

LINGTU_POINTCLOUD_CODEC_API int lt_scene_cache_keys_and_stale(
    const LtCloudSceneCache* cache,
    std::int64_t* out_keys,
    std::int32_t* out_stale,
    std::uint32_t cap_points,
    std::uint32_t* out_count);

LINGTU_POINTCLOUD_CODEC_API int lt_scene_cache_hits_snapshot(
    const LtCloudSceneCache* cache,
    std::int64_t* out_keys,
    std::int32_t* out_counts,
    std::uint32_t cap_entries,
    std::uint32_t* out_count);

// Stateless O(N) voxel downsampling and 63-bit biased key packing helpers.
LINGTU_POINTCLOUD_CODEC_API int lt_voxel_downsample_f32(
    const float* xyz,
    std::uint32_t count,
    double voxel,
    float* out_xyz,
    std::int64_t* out_indices,
    std::uint32_t cap_points,
    std::uint32_t* out_count);

LINGTU_POINTCLOUD_CODEC_API int lt_voxel_downsample_f64(
    const double* xyz,
    std::uint32_t count,
    double voxel,
    double* out_xyz,
    std::int64_t* out_indices,
    std::uint32_t cap_points,
    std::uint32_t* out_count);

LINGTU_POINTCLOUD_CODEC_API int lt_pack_voxel_keys_f32(
    const float* coords,
    std::uint32_t count,
    double inv_voxel,
    std::uint8_t xy_only,
    std::int64_t* out_keys);

LINGTU_POINTCLOUD_CODEC_API int lt_pack_voxel_keys_f64(
    const double* coords,
    std::uint32_t count,
    double inv_voxel,
    std::uint8_t xy_only,
    std::int64_t* out_keys);

// Gateway cloud viewer raster coarsening and semantic RGB LUT helpers (ABI v3).
LINGTU_POINTCLOUD_CODEC_API std::uint32_t lt_grid_downsample_factor(
    std::uint32_t rows,
    std::uint32_t cols,
    std::uint32_t max_cells);

// Pass out_z == nullptr && cap_cells == 0 with non-null out_stats to probe output dimensions.
LINGTU_POINTCLOUD_CODEC_API int lt_downsample_min_observed_z_f32(
    const float* src,
    std::uint32_t rows,
    std::uint32_t cols,
    std::uint32_t factor,
    float* out_z,
    std::size_t cap_cells,
    LtMinZDownsampleStats* out_stats);

// Validates cells in {-1, 0, 100} (returns -5 on invalid cell), coarsens without freeing
// unknown or partial edge blocks, and reports cell counts. Pass out_cells == nullptr &&
// cap_cells == 0 with non-null out_summary to probe output dimensions and factor.
LINGTU_POINTCLOUD_CODEC_API int lt_occupancy_grid_downsample_f32(
    const float* src,
    std::uint32_t rows,
    std::uint32_t cols,
    std::uint32_t max_cells,
    std::int8_t* out_cells,
    std::size_t cap_cells,
    LtOccupancyGridSummary* out_summary);

LINGTU_POINTCLOUD_CODEC_API int lt_occupancy_grid_downsample_i8(
    const std::int8_t* src,
    std::uint32_t rows,
    std::uint32_t cols,
    std::uint32_t max_cells,
    std::int8_t* out_cells,
    std::size_t cap_cells,
    LtOccupancyGridSummary* out_summary);

LINGTU_POINTCLOUD_CODEC_API int lt_occupancy_grid_downsample_f64(
    const double* src,
    std::uint32_t rows,
    std::uint32_t cols,
    std::uint32_t max_cells,
    std::int8_t* out_cells,
    std::size_t cap_cells,
    LtOccupancyGridSummary* out_summary);

LINGTU_POINTCLOUD_CODEC_API int lt_semantic_colors_rgb_i32(
    const std::int32_t* labels,
    std::uint32_t count,
    const std::int32_t* palette_labels,
    const std::uint8_t* palette_rgb,
    std::uint32_t palette_count,
    std::uint8_t* out_rgb,
    std::uint32_t out_cap_points);

// MuJoCo / Sim binary PointCloud2 and Livox packers and strided XYZ unpacker (ABI v3).

// Packs count float32 XYZI points plus optional float32 relative_times and uint16 rings into
// 24-byte little-endian PointCloud2 records (<fffffH + 2 zero pad bytes).
LINGTU_POINTCLOUD_CODEC_API int lt_pack_pointcloud2_xyzitr(
    const float* xyzi,
    const float* relative_times,
    const std::uint16_t* rings,
    std::uint32_t count,
    std::uint8_t* out_bytes,
    std::size_t out_cap_bytes);

// Packs count float32 XYZI points, float64 relative_times_s, and optional uint16 rings into
// 19-byte little-endian Livox CustomPoint records (<IfffBBB).
// Returns -5 on non-finite time/intensity, -6 on u32 ns or u8 line overflow.
LINGTU_POINTCLOUD_CODEC_API int lt_pack_livox_custom_points(
    const float* xyzi,
    const double* relative_times_s,
    const std::uint16_t* rings,
    std::uint32_t count,
    std::uint8_t* out_bytes,
    std::size_t out_cap_bytes);

// Unpacks count little-endian float32 XYZ triplets from a strided PointCloud2 buffer.
// When filter_finite != 0, drops non-finite rows in-place and writes kept count to *out_count.
LINGTU_POINTCLOUD_CODEC_API int lt_unpack_pointcloud2_xyz_strided(
    const std::uint8_t* raw,
    std::size_t raw_len,
    std::uint32_t count,
    std::uint32_t point_step,
    std::uint32_t offset_x,
    std::uint32_t offset_y,
    std::uint32_t offset_z,
    std::uint8_t filter_finite,
    float* out_xyz,
    std::uint32_t cap_points,
    std::uint32_t* out_count);

}  // extern "C"
