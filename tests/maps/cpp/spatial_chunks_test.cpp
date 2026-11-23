#include "lingtu/maps/build/spatial_chunks.hpp"
#include "lingtu/maps/io/pcd.hpp"
#include "lingtu/maps/save.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

using lingtu::maps::BuildSpatialChunksForPcd;
using lingtu::maps::MapSnapshot;
using lingtu::maps::MapStore;
using lingtu::maps::MapStoreConfig;
using lingtu::maps::PointXyz;
using lingtu::maps::SaveJobState;
using lingtu::maps::SaveMapEngine;
using lingtu::maps::SaveMapRequest;
using lingtu::maps::SpatialChunkOptions;
using lingtu::maps::WriteBinaryXyzPcd;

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

struct ChunkPoint {
  float x = 0.0F;
  float y = 0.0F;
  float z = 0.0F;
  float intensity = 0.0F;
};

static_assert(sizeof(ManifestHeader) == 72U);
static_assert(sizeof(ManifestTile) == 16U);
static_assert(sizeof(ChunkPoint) == 16U);

[[noreturn]] void Fail(const std::string& message) {
  std::cerr << "spatial_chunks_test FAIL: " << message << '\n';
  std::exit(1);
}

void Require(bool condition, const std::string& message) {
  if (!condition) {
    Fail(message);
  }
}

std::filesystem::path TempRoot() {
  const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
  auto root = std::filesystem::temp_directory_path() /
      ("lingtu_maps_spatial_chunks_test_" + std::to_string(stamp));
  std::filesystem::remove_all(root);
  std::filesystem::create_directories(root);
  return root;
}

std::vector<PointXyz> MakeMultiTileCloud(std::size_t count) {
  std::vector<PointXyz> points;
  points.reserve(count);
  // Span negative and positive coordinates across multiple 20m tiles even for
  // 500-point clouds: x in [-25, +50), y in [-22, +38), z in [-0.5, +2.5).
  for (std::size_t i = 0U; i < count; ++i) {
    const float jitter = static_cast<float>((i / 500U) % 250U) * 0.01F;
    const float fx = -25.0F + static_cast<float>(i % 25U) * 3.0F + jitter;
    const float fy = -22.0F + static_cast<float>((i / 25U) % 20U) * 3.0F + jitter;
    const float fz = -0.5F + static_cast<float>(i % 30U) * 0.1F;
    points.push_back(PointXyz{fx, fy, fz});
  }
  return points;
}

void VerifyChunksMatchPcd(
    const std::filesystem::path& pcd_path,
    std::size_t expected_points,
    float expected_chunk_size_m) {
  const auto chunks_dir = pcd_path.parent_path() / ".chunks";
  const auto manifest_path = chunks_dir / "manifest.bin";
  Require(std::filesystem::is_regular_file(manifest_path),
          "manifest.bin missing in .chunks/");

  for (const auto& entry : std::filesystem::directory_iterator(chunks_dir)) {
    Require(entry.path().extension() != ".tmp",
            "stray .tmp file left in .chunks/: " + entry.path().string());
  }

  std::ifstream in(manifest_path, std::ios::binary);
  Require(static_cast<bool>(in), "failed to open manifest.bin");
  ManifestHeader header{};
  in.read(reinterpret_cast<char*>(&header), sizeof(header));
  Require(static_cast<bool>(in), "failed to read ManifestHeader");

  Require(std::memcmp(header.magic, "LTCHNK01", 8) == 0, "manifest magic mismatch");
  Require(header.version == 1U, "manifest version mismatch");
  Require(header.reserved == 0U, "manifest reserved field must be 0");
  Require(header.tile_count > 1U, "expected multiple spatial tiles");
  Require(header.total_points == expected_points, "manifest total_points mismatch");
  Require(std::abs(header.chunk_size_m - expected_chunk_size_m) <= 1e-4F,
          "manifest chunk_size_m mismatch");

  const auto disk_size = static_cast<std::uint64_t>(std::filesystem::file_size(pcd_path));
  const auto disk_mtime_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 std::filesystem::last_write_time(pcd_path).time_since_epoch())
                                 .count();
  Require(header.pcd_size_bytes == disk_size, "manifest pcd_size_bytes does not match map.pcd");
  Require(header.pcd_mtime_ns == disk_mtime_ns, "manifest pcd_mtime_ns does not match map.pcd");
  Require(header.min_x < header.max_x && header.min_y < header.max_y &&
              header.min_z < header.max_z,
          "manifest bounds are invalid");

  const auto expected_manifest_bytes =
      sizeof(ManifestHeader) + static_cast<std::size_t>(header.tile_count) * sizeof(ManifestTile);
  Require(std::filesystem::file_size(manifest_path) == expected_manifest_bytes,
          "manifest.bin byte size mismatch");

  std::vector<ManifestTile> tiles(header.tile_count);
  in.read(reinterpret_cast<char*>(tiles.data()),
          static_cast<std::streamsize>(tiles.size() * sizeof(ManifestTile)));
  Require(static_cast<bool>(in), "failed to read ManifestTile array");

  std::uint64_t tile_point_sum = 0U;
  float min_x = std::numeric_limits<float>::infinity();
  float min_y = std::numeric_limits<float>::infinity();
  float min_z = std::numeric_limits<float>::infinity();
  float max_x = -std::numeric_limits<float>::infinity();
  float max_y = -std::numeric_limits<float>::infinity();
  float max_z = -std::numeric_limits<float>::infinity();

  for (const auto& tile : tiles) {
    Require(tile.point_count > 0U && tile.reserved == 0U, "invalid tile entry");
    tile_point_sum += tile.point_count;
    const auto tile_path =
        chunks_dir / ("c_" + std::to_string(tile.cx) + "_" + std::to_string(tile.cy) + ".bin");
    Require(std::filesystem::is_regular_file(tile_path),
            "missing tile file: " + tile_path.string());
    const auto expected_tile_bytes =
        static_cast<std::size_t>(tile.point_count) * sizeof(ChunkPoint);
    Require(std::filesystem::file_size(tile_path) == expected_tile_bytes,
            "tile file byte size mismatch");

    std::vector<ChunkPoint> pts(tile.point_count);
    std::ifstream tile_in(tile_path, std::ios::binary);
    tile_in.read(reinterpret_cast<char*>(pts.data()),
                 static_cast<std::streamsize>(expected_tile_bytes));
    Require(static_cast<bool>(tile_in), "failed to read tile payload");
    for (const auto& pt : pts) {
      const auto cx = static_cast<std::int32_t>(
          std::floor(static_cast<double>(pt.x) / static_cast<double>(expected_chunk_size_m)));
      const auto cy = static_cast<std::int32_t>(
          std::floor(static_cast<double>(pt.y) / static_cast<double>(expected_chunk_size_m)));
      Require(cx == tile.cx && cy == tile.cy, "point binned into wrong tile");
      Require(pt.intensity == 0.0F, "expected zero intensity for XYZ map.pcd");
      min_x = std::min(min_x, pt.x);
      min_y = std::min(min_y, pt.y);
      min_z = std::min(min_z, pt.z);
      max_x = std::max(max_x, pt.x);
      max_y = std::max(max_y, pt.y);
      max_z = std::max(max_z, pt.z);
    }
  }

  Require(tile_point_sum == expected_points, "sum of tile point counts mismatch");
  Require(std::abs(header.min_x - min_x) < 1e-5F && std::abs(header.max_x - max_x) < 1e-5F &&
              std::abs(header.min_y - min_y) < 1e-5F && std::abs(header.max_y - max_y) < 1e-5F &&
              std::abs(header.min_z - min_z) < 1e-5F && std::abs(header.max_z - max_z) < 1e-5F,
          "manifest bounds do not match point extrema");
}

void TestHelperSmallAndLargeClouds(const std::filesystem::path& root) {
  std::string error;

  // Small cloud (< 120,000 default threshold) must skip .chunks/ creation.
  const auto small_dir = root / "helper_small";
  const auto small_pcd = small_dir / "map.pcd";
  Require(WriteBinaryXyzPcd(small_pcd, MakeMultiTileCloud(500U), &error),
          "failed to write small PCD: " + error);
  const auto small_res = BuildSpatialChunksForPcd(small_pcd, SpatialChunkOptions{});
  Require(small_res.ok && !small_res.written, "small cloud should skip chunk generation");
  Require(!std::filesystem::exists(small_dir / ".chunks"),
          "small cloud must not create .chunks/ directory");

  // Configurable threshold writes valid LTCHNK01 chunks for smaller clouds when requested.
  const auto custom_res =
      BuildSpatialChunksForPcd(small_pcd, SpatialChunkOptions{10.0F, 100U});
  Require(custom_res.ok && custom_res.written && custom_res.point_count == 500U,
          "custom threshold failed to generate chunks");
  VerifyChunksMatchPcd(small_pcd, 500U, 10.0F);

  // Large cloud (>= 120,000 default threshold) creates valid LTCHNK01 chunks with default options.
  const auto large_dir = root / "helper_large";
  const auto large_pcd = large_dir / "map.pcd";
  constexpr std::size_t kLargeCount = 125000U;
  Require(WriteBinaryXyzPcd(large_pcd, MakeMultiTileCloud(kLargeCount), &error),
          "failed to write large PCD: " + error);
  const auto large_res = BuildSpatialChunksForPcd(large_pcd, SpatialChunkOptions{});
  Require(large_res.ok && large_res.written && large_res.point_count == kLargeCount &&
              large_res.tile_count >= 12U,
          "large cloud failed to generate default spatial chunks");
  VerifyChunksMatchPcd(large_pcd, kLargeCount, 20.0F);
}

void TestSaveMapPrewarm(const std::filesystem::path& root) {
  MapStore store(MapStoreConfig{root / "store"});
  SaveMapEngine engine(store);
  std::string error;

  auto run_save = [&](const std::string& job_id, const std::string& map_id,
                      std::size_t point_count) {
    const auto src_dir = root / ("src_" + job_id);
    Require(WriteBinaryXyzPcd(src_dir / "map.pcd", MakeMultiTileCloud(point_count), &error),
            "failed to write source PCD: " + error);

    SaveMapRequest req;
    req.request_id = job_id;
    req.map_id = map_id;
    req.require.octomap = false;
    req.require.occupancy = false;
    req.require.esdf = false;
    req.require.traversability = false;
    req.require.semantic = false;
    req.source.dynamic_filter_enabled = false;

    MapSnapshot snap;
    snap.snapshot_id = "snap_" + job_id;
    snap.source_dir = src_dir;
    snap.frame_id = "map";
    snap.captured_at_ns = 1;
    snap.first_sequence = 1U;
    snap.last_sequence = 1U;
    snap.slam_boot_id = "boot-prewarm";
    snap.product_session_id = "session-prewarm";
    snap.reset_epoch = 1U;
    snap.observation_sequence = 1U;
    snap.source_point_count = point_count;
    snap.slam_healthy = true;

    Require(engine.Begin(req).accepted, "SaveMap Begin rejected for " + job_id);
    Require(engine.ProvideSnapshot(job_id, snap).accepted,
            "SaveMap ProvideSnapshot rejected for " + job_id);
    const auto status = engine.Wait(job_id, std::chrono::seconds(30));
    Require(status.has_value() && status->state == SaveJobState::kSucceeded,
            "SaveMap failed for " + job_id + ": " +
                (status.has_value() ? status->message : "missing"));
    return status->map_dir;
  };

  // Small SaveMap skips .chunks/.
  const auto small_map_dir = run_save("save_small", "small_map", 500U);
  Require(std::filesystem::is_regular_file(small_map_dir / "map.pcd"),
          "small SaveMap missing map.pcd");
  Require(!std::filesystem::exists(small_map_dir / ".chunks"),
          "small SaveMap should not pre-warm .chunks/");

  // Large SaveMap (>= 120,000 finite points) pre-warms .chunks/ matching committed map.pcd stamp.
  constexpr std::size_t kLargeCount = 125000U;
  const auto large_map_dir = run_save("save_large", "large_map", kLargeCount);
  Require(std::filesystem::is_regular_file(large_map_dir / "map.pcd"),
          "large SaveMap missing map.pcd");
  VerifyChunksMatchPcd(large_map_dir / "map.pcd", kLargeCount, 20.0F);
}

}  // namespace

int main() {
  const auto root = TempRoot();
  TestHelperSmallAndLargeClouds(root);
  TestSaveMapPrewarm(root);
  std::error_code ec;
  std::filesystem::remove_all(root, ec);
  std::cout << "spatial_chunks_test PASS\n";
  return 0;
}
