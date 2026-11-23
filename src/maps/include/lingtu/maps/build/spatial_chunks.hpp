#pragma once

#include <cstddef>
#include <filesystem>
#include <string>

namespace lingtu::maps {

// Matches lingtu::slam::SpatialChunkStore defaults (LTCHNK01 v1 binary layout).
struct SpatialChunkOptions {
  float chunk_size_m{20.0F};
  std::size_t min_points_for_chunking{120000U};
};

struct SpatialChunkBuildResult {
  bool ok{false};
  bool written{false};
  std::size_t point_count{0U};
  std::size_t tile_count{0U};
  std::filesystem::path chunks_dir;
  std::string message;
};

// Reads default chunking thresholds, honoring LINGTU_SLAM_CHUNK_SIZE_M and
// LINGTU_SLAM_CHUNK_MIN_POINTS when set so mapd pre-warming matches slamd.
SpatialChunkOptions DefaultSpatialChunkOptions();

// Pre-warms <pcd_dir>/.chunks/ (c_<cx>_<cy>.bin + manifest.bin) for a finalized
// map.pcd when it contains at least options.min_points_for_chunking finite
// points. Leaves small maps untouched (ok=true, written=false).
SpatialChunkBuildResult BuildSpatialChunksForPcd(
    const std::filesystem::path& pcd_path,
    const SpatialChunkOptions& options = DefaultSpatialChunkOptions());

}  // namespace lingtu::maps
