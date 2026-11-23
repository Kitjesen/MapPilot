#include "lingtu/maps/build/spatial_chunks.hpp"

#include "lingtu/maps/io/pcd.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <system_error>
#include <unordered_map>
#include <vector>

namespace lingtu::maps {
namespace {

constexpr char kManifestMagic[8] = {'L', 'T', 'C', 'H', 'N', 'K', '0', '1'};
constexpr std::uint32_t kManifestVersion = 1U;
constexpr float kDefaultChunkSizeM = 20.0F;
constexpr std::size_t kDefaultMinPointsForChunking = 120000U;

struct ChunkPoint {
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
  float intensity = 0.0F;
};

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

static_assert(sizeof(ManifestHeader) == 72U,
              "ManifestHeader must stay 72 bytes without implicit padding");
static_assert(sizeof(ManifestTile) == 16U, "ManifestTile must stay 16 bytes");
static_assert(sizeof(ChunkPoint) == 16U,
              "ChunkPoint must stay tightly packed at 16 bytes");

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

std::int32_t TileIndex(double coord, float chunk_size_m) {
  return static_cast<std::int32_t>(
      std::floor(coord / static_cast<double>(chunk_size_m)));
}

double EnvDouble(const char* name, double fallback) {
  const char* raw = std::getenv(name);
  if (raw == nullptr || raw[0] == '\0') {
    return fallback;
  }
  char* end = nullptr;
  const double parsed = std::strtod(raw, &end);
  if (end == raw || !std::isfinite(parsed)) {
    return fallback;
  }
  return parsed;
}

std::size_t EnvSize(const char* name, std::size_t fallback) {
  const char* raw = std::getenv(name);
  if (raw == nullptr || raw[0] == '\0') {
    return fallback;
  }
  char* end = nullptr;
  const unsigned long long parsed = std::strtoull(raw, &end, 10);
  if (end == raw) {
    return fallback;
  }
  return static_cast<std::size_t>(parsed);
}

bool ReadFileStamp(
    const std::filesystem::path& path,
    std::uint64_t* size_bytes,
    std::int64_t* mtime_ns) {
  std::error_code ec;
  const auto sz = std::filesystem::file_size(path, ec);
  if (ec) {
    return false;
  }
  const auto wt = std::filesystem::last_write_time(path, ec);
  if (ec) {
    return false;
  }
  *size_bytes = static_cast<std::uint64_t>(sz);
  *mtime_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(wt.time_since_epoch())
          .count();
  return true;
}

bool WriteAtomicBinary(
    const std::filesystem::path& final_path,
    const char* data,
    std::size_t bytes) {
  const auto tmp_path = std::filesystem::path(final_path.string() + ".tmp");
  std::error_code ec;
  {
    std::ofstream out(tmp_path, std::ios::binary | std::ios::trunc);
    if (!out) {
      return false;
    }
    if (bytes > 0U) {
      out.write(data, static_cast<std::streamsize>(bytes));
    }
    out.close();
    if (!out) {
      std::filesystem::remove(tmp_path, ec);
      return false;
    }
  }
  std::filesystem::rename(tmp_path, final_path, ec);
  if (ec) {
    std::error_code ignore;
    std::filesystem::remove(tmp_path, ignore);
    return false;
  }
  return true;
}

}  // namespace

SpatialChunkOptions DefaultSpatialChunkOptions() {
  SpatialChunkOptions options;
  options.chunk_size_m = std::clamp(
      static_cast<float>(EnvDouble("LINGTU_SLAM_CHUNK_SIZE_M", kDefaultChunkSizeM)),
      5.0F, 100.0F);
  options.min_points_for_chunking =
      EnvSize("LINGTU_SLAM_CHUNK_MIN_POINTS", kDefaultMinPointsForChunking);
  return options;
}

SpatialChunkBuildResult BuildSpatialChunksForPcd(
    const std::filesystem::path& pcd_path,
    const SpatialChunkOptions& options) {
  SpatialChunkBuildResult result;
  const float chunk_size_m = std::isfinite(options.chunk_size_m)
      ? std::clamp(options.chunk_size_m, 5.0F, 100.0F)
      : kDefaultChunkSizeM;

  std::uint64_t pcd_size_bytes = 0U;
  std::int64_t pcd_mtime_ns = 0;
  if (!ReadFileStamp(pcd_path, &pcd_size_bytes, &pcd_mtime_ns)) {
    result.message = "failed to stat source map.pcd";
    return result;
  }

  // Header-only fast skip avoids parsing small maps that stay direct-loaded in slamd.
  std::uint64_t declared_points = 0U;
  if (options.min_points_for_chunking > 0U &&
      ReadPcdDeclaredPointCount(pcd_path, &declared_points) &&
      declared_points < options.min_points_for_chunking) {
    result.ok = true;
    result.written = false;
    result.point_count = static_cast<std::size_t>(declared_points);
    return result;
  }

  const auto loaded = LoadPcdXyz(pcd_path);
  if (!loaded.ok) {
    result.message = loaded.message.empty() ? "failed to load map.pcd" : loaded.message;
    return result;
  }

  double min_x = std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double min_z = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  double max_z = -std::numeric_limits<double>::infinity();

  std::unordered_map<TileKey, std::vector<ChunkPoint>, TileKeyHash> buckets;
  std::size_t finite_count = 0U;
  for (const auto& pt : loaded.points) {
    if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
      continue;
    }
    min_x = std::min(min_x, static_cast<double>(pt.x));
    min_y = std::min(min_y, static_cast<double>(pt.y));
    min_z = std::min(min_z, static_cast<double>(pt.z));
    max_x = std::max(max_x, static_cast<double>(pt.x));
    max_y = std::max(max_y, static_cast<double>(pt.y));
    max_z = std::max(max_z, static_cast<double>(pt.z));
    const TileKey key{TileIndex(pt.x, chunk_size_m), TileIndex(pt.y, chunk_size_m)};
    buckets[key].push_back(ChunkPoint{pt.x, pt.y, pt.z, 0.0F});
    ++finite_count;
  }

  result.point_count = finite_count;
  if (finite_count == 0U || finite_count < options.min_points_for_chunking) {
    result.ok = true;
    result.written = false;
    return result;
  }

  const auto chunks_dir = pcd_path.parent_path() / ".chunks";
  std::error_code ec;
  const bool existed_before = std::filesystem::exists(chunks_dir, ec);
  std::filesystem::create_directories(chunks_dir, ec);
  if (ec) {
    result.message = "failed to create .chunks directory: " + ec.message();
    return result;
  }

  auto cleanup_on_failure = [&]() {
    if (!existed_before) {
      std::error_code ignore;
      std::filesystem::remove_all(chunks_dir, ignore);
    }
  };

  std::vector<ManifestTile> manifest_tiles;
  manifest_tiles.reserve(buckets.size());
  for (const auto& entry : buckets) {
    const TileKey& key = entry.first;
    const auto& pts = entry.second;
    const auto tile_path =
        chunks_dir / ("c_" + std::to_string(key.cx) + "_" + std::to_string(key.cy) + ".bin");
    if (!WriteAtomicBinary(
            tile_path,
            reinterpret_cast<const char*>(pts.data()),
            pts.size() * sizeof(ChunkPoint))) {
      cleanup_on_failure();
      result.message = "failed to write spatial chunk tile";
      return result;
    }
    manifest_tiles.push_back(
        ManifestTile{key.cx, key.cy, static_cast<std::uint32_t>(pts.size()), 0U});
  }

  std::sort(manifest_tiles.begin(), manifest_tiles.end(),
            [](const ManifestTile& lhs, const ManifestTile& rhs) {
              return lhs.cx != rhs.cx ? lhs.cx < rhs.cx : lhs.cy < rhs.cy;
            });

  ManifestHeader header{};
  std::memcpy(header.magic, kManifestMagic, sizeof(kManifestMagic));
  header.version = kManifestVersion;
  header.tile_count = static_cast<std::uint32_t>(manifest_tiles.size());
  header.pcd_size_bytes = pcd_size_bytes;
  header.pcd_mtime_ns = pcd_mtime_ns;
  header.total_points = static_cast<std::uint64_t>(finite_count);
  header.chunk_size_m = chunk_size_m;
  header.min_x = static_cast<float>(min_x);
  header.min_y = static_cast<float>(min_y);
  header.min_z = static_cast<float>(min_z);
  header.max_x = static_cast<float>(max_x);
  header.max_y = static_cast<float>(max_y);
  header.max_z = static_cast<float>(max_z);
  header.reserved = 0U;

  std::vector<char> manifest_bytes(
      sizeof(ManifestHeader) + manifest_tiles.size() * sizeof(ManifestTile));
  std::memcpy(manifest_bytes.data(), &header, sizeof(ManifestHeader));
  std::memcpy(
      manifest_bytes.data() + sizeof(ManifestHeader),
      manifest_tiles.data(),
      manifest_tiles.size() * sizeof(ManifestTile));

  if (!WriteAtomicBinary(
          chunks_dir / "manifest.bin",
          manifest_bytes.data(),
          manifest_bytes.size())) {
    cleanup_on_failure();
    result.message = "failed to write spatial chunk manifest";
    return result;
  }

  result.ok = true;
  result.written = true;
  result.tile_count = manifest_tiles.size();
  result.chunks_dir = chunks_dir;
  return result;
}

}  // namespace lingtu::maps
