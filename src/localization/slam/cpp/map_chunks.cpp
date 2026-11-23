#include "map_chunks.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <system_error>

#include <pcl/io/pcd_io.h>

namespace lingtu::slam {
namespace {

constexpr char kManifestMagic[8] = {'L', 'T', 'C', 'H', 'N', 'K', '0', '1'};
constexpr std::uint32_t kManifestVersion = 1U;

struct ManifestHeader {
  char magic[8];
  std::uint32_t version = 0U;
  std::uint32_t tile_count = 0U;
  std::uint64_t pcd_size_bytes = 0U;
  std::int64_t pcd_mtime_ns = 0;
  std::uint64_t total_points = 0U;
  float chunk_size_m = 0.0F;
  float min_x = 0.0F;
  float min_y = 0.0F;
  float min_z = 0.0F;
  float max_x = 0.0F;
  float max_y = 0.0F;
  float max_z = 0.0F;
  std::uint32_t reserved = 0U;
};

struct ManifestTile {
  std::int32_t cx = 0;
  std::int32_t cy = 0;
  std::uint32_t point_count = 0U;
  std::uint32_t reserved = 0U;
};

static_assert(sizeof(ManifestHeader) == 72U, "ManifestHeader must stay 72 bytes without implicit padding");
static_assert(sizeof(ManifestTile) == 16U, "ManifestTile must stay 16 bytes");
static_assert(sizeof(ChunkPoint) == 16U, "ChunkPoint must stay tightly packed at 16 bytes");

std::int32_t tileIndex(double coord, float chunk_size_m) {
  return static_cast<std::int32_t>(std::floor(coord / static_cast<double>(chunk_size_m)));
}

bool readFileStamp(
    const std::filesystem::path& path,
    std::uint64_t* size_bytes,
    std::int64_t* mtime_ns) {
  std::error_code ec;
  const auto sz = std::filesystem::file_size(path, ec);
  if (ec) return false;
  const auto wt = std::filesystem::last_write_time(path, ec);
  if (ec) return false;
  *size_bytes = static_cast<std::uint64_t>(sz);
  *mtime_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(wt.time_since_epoch()).count();
  return true;
}

LoadedMapMetadata computeCloudMetadata(const pcl::PointCloud<pcl::PointXYZI>& cloud) {
  LoadedMapMetadata meta;
  double min_x = std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double min_z = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  double max_z = -std::numeric_limits<double>::infinity();
  std::size_t finite_count = 0U;
  for (const auto& pt : cloud.points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue;
    }
    min_x = std::min(min_x, static_cast<double>(pt.x));
    min_y = std::min(min_y, static_cast<double>(pt.y));
    min_z = std::min(min_z, static_cast<double>(pt.z));
    max_x = std::max(max_x, static_cast<double>(pt.x));
    max_y = std::max(max_y, static_cast<double>(pt.y));
    max_z = std::max(max_z, static_cast<double>(pt.z));
    ++finite_count;
  }
  meta.point_count = finite_count;
  if (finite_count > 0U) {
    meta.bounds_valid = true;
    meta.min_x = min_x;
    meta.min_y = min_y;
    meta.min_z = min_z;
    meta.max_x = max_x;
    meta.max_y = max_y;
    meta.max_z = max_z;
  }
  return meta;
}

}  // namespace

SpatialChunkStore::SpatialChunkStore(std::size_t max_cached_tiles)
    : max_cached_tiles_(std::max<std::size_t>(4U, max_cached_tiles)) {}

std::filesystem::path SpatialChunkStore::tilePath(TileKey key) const {
  return chunks_dir_ / ("c_" + std::to_string(key.cx) + "_" + std::to_string(key.cy) + ".bin");
}

bool SpatialChunkStore::tryLoadManifest(
    const std::filesystem::path& manifest_path,
    std::uint64_t pcd_size_bytes,
    std::int64_t pcd_mtime_ns,
    float expected_chunk_size_m) {
  std::ifstream in(manifest_path, std::ios::binary);
  if (!in) return false;

  ManifestHeader header{};
  in.read(reinterpret_cast<char*>(&header), sizeof(header));
  if (!in || std::memcmp(header.magic, kManifestMagic, sizeof(kManifestMagic)) != 0 ||
      header.version != kManifestVersion ||
      header.pcd_size_bytes != pcd_size_bytes ||
      header.pcd_mtime_ns != pcd_mtime_ns ||
      std::abs(header.chunk_size_m - expected_chunk_size_m) > 1e-4F ||
      header.tile_count == 0U ||
      header.total_points == 0U) {
    return false;
  }

  std::vector<ManifestTile> tiles(header.tile_count);
  in.read(reinterpret_cast<char*>(tiles.data()),
          static_cast<std::streamsize>(tiles.size() * sizeof(ManifestTile)));
  if (!in) return false;

  tile_counts_.clear();
  tile_counts_.reserve(tiles.size());
  for (const auto& tile : tiles) {
    if (tile.point_count == 0U) continue;
    tile_counts_[{tile.cx, tile.cy}] = tile.point_count;
  }
  if (tile_counts_.empty()) return false;

  chunk_size_m_ = header.chunk_size_m;
  metadata_.bounds_valid = true;
  metadata_.min_x = header.min_x;
  metadata_.min_y = header.min_y;
  metadata_.min_z = header.min_z;
  metadata_.max_x = header.max_x;
  metadata_.max_y = header.max_y;
  metadata_.max_z = header.max_z;
  metadata_.point_count = static_cast<std::size_t>(header.total_points);
  open_ = true;
  return true;
}

bool SpatialChunkStore::writeChunks(
    const pcl::PointCloud<pcl::PointXYZI>& cloud,
    std::uint64_t pcd_size_bytes,
    std::int64_t pcd_mtime_ns,
    float chunk_size_m) {
  std::error_code ec;
  std::filesystem::create_directories(chunks_dir_, ec);
  if (ec) return false;

  std::unordered_map<TileKey, std::vector<ChunkPoint>, TileKeyHash> buckets;
  for (const auto& pt : cloud.points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue;
    }
    const TileKey key{tileIndex(pt.x, chunk_size_m), tileIndex(pt.y, chunk_size_m)};
    buckets[key].push_back(ChunkPoint{pt.x, pt.y, pt.z, pt.intensity});
  }
  if (buckets.empty()) return false;

  std::vector<ManifestTile> manifest_tiles;
  manifest_tiles.reserve(buckets.size());
  tile_counts_.clear();
  tile_counts_.reserve(buckets.size());

  for (const auto& entry : buckets) {
    const TileKey& key = entry.first;
    const auto& pts = entry.second;
    const auto final_path = tilePath(key);
    const auto tmp_path = final_path.string() + ".tmp";
    std::ofstream out(tmp_path, std::ios::binary | std::ios::trunc);
    if (!out) return false;
    out.write(reinterpret_cast<const char*>(pts.data()),
              static_cast<std::streamsize>(pts.size() * sizeof(ChunkPoint)));
    out.close();
    if (!out) {
      std::filesystem::remove(tmp_path, ec);
      return false;
    }
    std::filesystem::rename(tmp_path, final_path, ec);
    if (ec) {
      std::filesystem::remove(tmp_path, ec);
      return false;
    }
    const auto count = static_cast<std::uint32_t>(pts.size());
    tile_counts_[key] = count;
    manifest_tiles.push_back(ManifestTile{key.cx, key.cy, count, 0U});
  }

  ManifestHeader header{};
  std::memcpy(header.magic, kManifestMagic, sizeof(kManifestMagic));
  header.version = kManifestVersion;
  header.tile_count = static_cast<std::uint32_t>(manifest_tiles.size());
  header.pcd_size_bytes = pcd_size_bytes;
  header.pcd_mtime_ns = pcd_mtime_ns;
  header.total_points = static_cast<std::uint64_t>(metadata_.point_count);
  header.chunk_size_m = chunk_size_m;
  header.min_x = static_cast<float>(metadata_.min_x);
  header.min_y = static_cast<float>(metadata_.min_y);
  header.min_z = static_cast<float>(metadata_.min_z);
  header.max_x = static_cast<float>(metadata_.max_x);
  header.max_y = static_cast<float>(metadata_.max_y);
  header.max_z = static_cast<float>(metadata_.max_z);

  const auto manifest_path = chunks_dir_ / "manifest.bin";
  const auto manifest_tmp = manifest_path.string() + ".tmp";
  std::ofstream out(manifest_tmp, std::ios::binary | std::ios::trunc);
  if (!out) return false;
  out.write(reinterpret_cast<const char*>(&header), sizeof(header));
  out.write(reinterpret_cast<const char*>(manifest_tiles.data()),
            static_cast<std::streamsize>(manifest_tiles.size() * sizeof(ManifestTile)));
  out.close();
  if (!out) {
    std::filesystem::remove(manifest_tmp, ec);
    return false;
  }
  std::filesystem::rename(manifest_tmp, manifest_path, ec);
  if (ec) {
    std::filesystem::remove(manifest_tmp, ec);
    return false;
  }

  chunk_size_m_ = chunk_size_m;
  open_ = true;
  return true;
}

ChunkOpenResult SpatialChunkStore::openOrBuild(
    const std::filesystem::path& pcd_path,
    float chunk_size_m,
    std::size_t min_points_for_chunking) {
  ChunkOpenResult result;
  chunk_size_m = std::clamp(chunk_size_m, 5.0F, 100.0F);
  chunks_dir_ = pcd_path.parent_path() / ".chunks";
  open_ = false;
  {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    tile_cache_.clear();
    lru_order_.clear();
  }

  std::uint64_t pcd_size = 0U;
  std::int64_t pcd_mtime_ns = 0;
  if (!readFileStamp(pcd_path, &pcd_size, &pcd_mtime_ns)) {
    result.error = "map_pcd_stat_failed";
    return result;
  }

  // Fast warm path: valid manifest avoids reading map.pcd altogether.
  const auto manifest_path = chunks_dir_ / "manifest.bin";
  if (tryLoadManifest(manifest_path, pcd_size, pcd_mtime_ns, chunk_size_m) &&
      metadata_.point_count >= min_points_for_chunking) {
    result.ok = true;
    result.chunked = true;
    result.built_fresh = false;
    result.metadata = metadata_;
    return result;
  }

  pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
  if (pcl::io::loadPCDFile<pcl::PointXYZI>(pcd_path.string(), *cloud) < 0) {
    result.error = "map_icp_pcd_load_failed";
    return result;
  }
  metadata_ = computeCloudMetadata(*cloud);
  result.metadata = metadata_;
  if (metadata_.point_count == 0U) {
    result.error = "map_pcd_empty";
    return result;
  }

  // Keep small maps directly in memory without creating .chunks/ files.
  if (metadata_.point_count < min_points_for_chunking) {
    result.ok = true;
    result.chunked = false;
    result.direct_cloud = std::move(cloud);
    return result;
  }

  if (writeChunks(*cloud, pcd_size, pcd_mtime_ns, chunk_size_m)) {
    result.ok = true;
    result.chunked = true;
    result.built_fresh = true;
    return result;
  }

  // Fall back gracefully to direct cloud if map directory is read-only.
  open_ = false;
  tile_counts_.clear();
  result.ok = true;
  result.chunked = false;
  result.direct_cloud = std::move(cloud);
  return result;
}

SpatialChunkStore::TileData SpatialChunkStore::loadTileCached(TileKey key) const {
  {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    auto it = tile_cache_.find(key);
    if (it != tile_cache_.end()) {
      lru_order_.splice(lru_order_.begin(), lru_order_, it->second.second);
      return it->second.first;
    }
  }

  const auto count_it = tile_counts_.find(key);
  if (count_it == tile_counts_.end() || count_it->second == 0U) {
    return nullptr;
  }

  auto points = std::make_shared<std::vector<ChunkPoint>>(count_it->second);
  std::ifstream in(tilePath(key), std::ios::binary);
  if (!in) return nullptr;
  in.read(reinterpret_cast<char*>(points->data()),
          static_cast<std::streamsize>(points->size() * sizeof(ChunkPoint)));
  if (!in) return nullptr;

  std::lock_guard<std::mutex> lock(cache_mutex_);
  auto it = tile_cache_.find(key);
  if (it != tile_cache_.end()) {
    lru_order_.splice(lru_order_.begin(), lru_order_, it->second.second);
    return it->second.first;
  }
  lru_order_.push_front(key);
  tile_cache_.emplace(key, std::make_pair(points, lru_order_.begin()));
  while (tile_cache_.size() > max_cached_tiles_ && !lru_order_.empty()) {
    const TileKey victim = lru_order_.back();
    lru_order_.pop_back();
    tile_cache_.erase(victim);
  }
  return points;
}

pcl::PointCloud<pcl::PointXYZI>::Ptr SpatialChunkStore::loadRadius(
    double center_x, double center_y, double radius_m) const {
  pcl::PointCloud<pcl::PointXYZI>::Ptr out(new pcl::PointCloud<pcl::PointXYZI>);
  if (!open_ || !std::isfinite(center_x) || !std::isfinite(center_y)) {
    return out;
  }
  const double effective_radius = std::max(5.0, radius_m);
  const double padded_radius = effective_radius + 2.0;
  const double padded_radius_sq = padded_radius * padded_radius;

  const std::int32_t min_cx = tileIndex(center_x - effective_radius, chunk_size_m_);
  const std::int32_t max_cx = tileIndex(center_x + effective_radius, chunk_size_m_);
  const std::int32_t min_cy = tileIndex(center_y - effective_radius, chunk_size_m_);
  const std::int32_t max_cy = tileIndex(center_y + effective_radius, chunk_size_m_);

  std::size_t estimated_points = 0U;
  std::vector<TileKey> matching_keys;
  for (std::int32_t cx = min_cx; cx <= max_cx; ++cx) {
    for (std::int32_t cy = min_cy; cy <= max_cy; ++cy) {
      const TileKey key{cx, cy};
      const auto it = tile_counts_.find(key);
      if (it != tile_counts_.end()) {
        matching_keys.push_back(key);
        estimated_points += it->second;
      }
    }
  }
  out->reserve(estimated_points);

  for (const TileKey& key : matching_keys) {
    const TileData tile = loadTileCached(key);
    if (!tile) continue;
    for (const ChunkPoint& src : *tile) {
      const double dx = static_cast<double>(src.x) - center_x;
      const double dy = static_cast<double>(src.y) - center_y;
      if (dx * dx + dy * dy > padded_radius_sq) continue;
      pcl::PointXYZI pt;
      pt.x = src.x;
      pt.y = src.y;
      pt.z = src.z;
      pt.intensity = src.intensity;
      out->push_back(pt);
    }
  }
  out->width = static_cast<std::uint32_t>(out->points.size());
  out->height = 1U;
  out->is_dense = false;
  return out;
}

std::optional<std::pair<double, double>> SpatialChunkStore::nearestTileCenter(
    double x, double y) const {
  if (!open_ || tile_counts_.empty() || !std::isfinite(x) || !std::isfinite(y)) {
    return std::nullopt;
  }
  double best_dist_sq = std::numeric_limits<double>::infinity();
  std::pair<double, double> best{0.0, 0.0};
  const double half = 0.5 * static_cast<double>(chunk_size_m_);
  for (const auto& entry : tile_counts_) {
    const double tx = static_cast<double>(entry.first.cx) * static_cast<double>(chunk_size_m_) + half;
    const double ty = static_cast<double>(entry.first.cy) * static_cast<double>(chunk_size_m_) + half;
    const double dx = tx - x;
    const double dy = ty - y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_dist_sq) {
      best_dist_sq = d2;
      best = {tx, ty};
    }
  }
  return best;
}

std::size_t SpatialChunkStore::cachedTileCount() const {
  std::lock_guard<std::mutex> lock(cache_mutex_);
  return tile_cache_.size();
}

}  // namespace lingtu::slam
