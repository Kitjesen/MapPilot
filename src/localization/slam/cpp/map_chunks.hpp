#pragma once

#include "native_relocalizer.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <list>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace lingtu::slam {

struct ChunkPoint {
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
  float intensity = 0.0F;
};

struct ChunkOpenResult {
  bool ok = false;
  bool chunked = false;
  bool built_fresh = false;
  std::string error;
  LoadedMapMetadata metadata;
  // Populated only when chunked == false (small map kept directly in memory).
  pcl::PointCloud<pcl::PointXYZI>::Ptr direct_cloud;
};

// Game-engine spatial tile store for large saved point-cloud maps.
// Partitions map.pcd once into <map_dir>/.chunks/manifest.bin + c_<cx>_<cy>.bin
// and streams only the robot-centered local neighborhood into RAM via an LRU cache.
class SpatialChunkStore {
 public:
  static constexpr float kDefaultChunkSizeM = 20.0F;
  static constexpr float kDefaultLoadRadiusM = 45.0F;
  static constexpr std::size_t kDefaultMinPointsForChunking = 120000U;
  static constexpr std::size_t kDefaultMaxCachedTiles = 64U;

  explicit SpatialChunkStore(std::size_t max_cached_tiles = kDefaultMaxCachedTiles);

  ChunkOpenResult openOrBuild(
      const std::filesystem::path& pcd_path,
      float chunk_size_m = kDefaultChunkSizeM,
      std::size_t min_points_for_chunking = kDefaultMinPointsForChunking);

  pcl::PointCloud<pcl::PointXYZI>::Ptr loadRadius(
      double center_x, double center_y, double radius_m) const;
  std::optional<std::pair<double, double>> nearestTileCenter(double x, double y) const;

  bool isOpen() const noexcept { return open_; }
  float chunkSizeM() const noexcept { return chunk_size_m_; }
  const LoadedMapMetadata& metadata() const noexcept { return metadata_; }
  std::size_t totalTileCount() const noexcept { return tile_counts_.size(); }
  std::size_t cachedTileCount() const;
  const std::filesystem::path& chunksDir() const noexcept { return chunks_dir_; }

 private:
  struct TileKey {
    std::int32_t cx = 0;
    std::int32_t cy = 0;
    bool operator==(const TileKey& other) const noexcept {
      return cx == other.cx && cy == other.cy;
    }
  };

  struct TileKeyHash {
    std::size_t operator()(const TileKey& key) const noexcept {
      const auto a = static_cast<std::uint64_t>(static_cast<std::uint32_t>(key.cx));
      const auto b = static_cast<std::uint64_t>(static_cast<std::uint32_t>(key.cy));
      return static_cast<std::size_t>((a << 32U) ^ b);
    }
  };

  using TileData = std::shared_ptr<const std::vector<ChunkPoint>>;
  using LruList = std::list<TileKey>;

  bool tryLoadManifest(
      const std::filesystem::path& manifest_path,
      std::uint64_t pcd_size_bytes,
      std::int64_t pcd_mtime_ns,
      float expected_chunk_size_m);
  bool writeChunks(
      const pcl::PointCloud<pcl::PointXYZI>& cloud,
      std::uint64_t pcd_size_bytes,
      std::int64_t pcd_mtime_ns,
      float chunk_size_m);
  TileData loadTileCached(TileKey key) const;
  std::filesystem::path tilePath(TileKey key) const;

  bool open_ = false;
  float chunk_size_m_ = kDefaultChunkSizeM;
  std::size_t max_cached_tiles_ = kDefaultMaxCachedTiles;
  std::filesystem::path chunks_dir_;
  LoadedMapMetadata metadata_;
  std::unordered_map<TileKey, std::uint32_t, TileKeyHash> tile_counts_;

  mutable std::mutex cache_mutex_;
  mutable LruList lru_order_;
  mutable std::unordered_map<TileKey, std::pair<TileData, LruList::iterator>, TileKeyHash> tile_cache_;
};

}  // namespace lingtu::slam
