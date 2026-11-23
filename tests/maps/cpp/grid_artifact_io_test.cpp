#include "lingtu/maps/build/grids.hpp"
#include "lingtu/maps/build/occupancy_snapshot.hpp"
#include "lingtu/maps/io/pcd.hpp"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

namespace {

std::filesystem::path TempRoot() {
  const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
  auto root = std::filesystem::temp_directory_path() /
      ("lingtu_grid_artifact_io_test_" + std::to_string(stamp));
  std::filesystem::remove_all(root);
  std::filesystem::create_directories(root);
  return root;
}

std::vector<std::uint8_t> ReadBytes(const std::filesystem::path& path) {
  std::ifstream file(path, std::ios::binary);
  return std::vector<std::uint8_t>(
      std::istreambuf_iterator<char>(file),
      std::istreambuf_iterator<char>());
}

void WriteBytes(const std::filesystem::path& path, const std::vector<std::uint8_t>& bytes) {
  std::ofstream file(path, std::ios::binary | std::ios::trunc);
  file.write(
      reinterpret_cast<const char*>(bytes.data()),
      static_cast<std::streamsize>(bytes.size()));
  assert(file.good());
}

std::uint16_t ReadU16(const std::vector<std::uint8_t>& bytes, std::size_t offset) {
  assert(offset + 2U <= bytes.size());
  return static_cast<std::uint16_t>(bytes[offset]) |
      (static_cast<std::uint16_t>(bytes[offset + 1U]) << 8U);
}

void RequireRejected(const std::filesystem::path& path) {
  bool rejected = false;
  try {
    static_cast<void>(lingtu::maps::LoadOccupancyArtifact(path));
  } catch (const std::exception&) {
    rejected = true;
  }
  assert(rejected);
}

std::uint32_t BitwiseCrc32(const std::uint8_t* data, std::size_t size) {
  std::uint32_t crc = 0xffffffffU;
  for (std::size_t i = 0U; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      const std::uint32_t mask = 0U - (crc & 1U);
      crc = (crc >> 1U) ^ (0xedb88320U & mask);
    }
  }
  return ~crc;
}

// Verify slicing-by-8 CRC32 against IEEE 802.3 standard vectors, unaligned
// slices, and a bitwise reference across small and large buffers.
void TestCrc32Parity() {
  assert(lingtu::maps::Crc32(nullptr, 0U) == 0U);
  const std::string check = "123456789";
  assert(lingtu::maps::Crc32(check.data(), 0U) == 0U);
  assert(lingtu::maps::Crc32(check.data(), check.size()) == 0xcbf43926U);

  std::vector<std::uint8_t> buf(65537U);
  for (std::size_t i = 0U; i < buf.size(); ++i) {
    buf[i] = static_cast<std::uint8_t>((i * 131U + 17U) & 0xffU);
  }
  for (std::size_t len = 0U; len <= 64U; ++len) {
    for (std::size_t offset = 0U; offset < 8U; ++offset) {
      const auto actual = lingtu::maps::Crc32(buf.data() + offset, len);
      const auto expected = BitwiseCrc32(buf.data() + offset, len);
      assert(actual == expected);
    }
  }
  assert(lingtu::maps::Crc32(buf.data(), buf.size()) == BitwiseCrc32(buf.data(), buf.size()));
  assert(lingtu::maps::Crc32(buf.data() + 3U, buf.size() - 3U) ==
         BitwiseCrc32(buf.data() + 3U, buf.size() - 3U));
}

// Verify row-buffered WritePgm matches pixel-by-pixel PGM output byte-for-byte.
void TestPgmByteParity(const std::filesystem::path& root) {
  const auto loaded = lingtu::maps::LoadOccupancyArtifact(root / "occupancy.npz");
  const auto pgm = ReadBytes(root / "map.pgm");
  const std::string header =
      "P5\n" + std::to_string(loaded.cols) + " " + std::to_string(loaded.rows) + "\n255\n";
  std::vector<std::uint8_t> expected(header.begin(), header.end());
  expected.reserve(header.size() + static_cast<std::size_t>(loaded.rows) * loaded.cols);
  for (int row = loaded.rows - 1; row >= 0; --row) {
    for (int col = 0; col < loaded.cols; ++col) {
      const auto value = loaded.grid[static_cast<std::size_t>(row) * loaded.cols + col];
      std::uint8_t out = 205U;
      if (value == 0) out = 254U;
      else if (value == 100) out = 0U;
      expected.push_back(out);
    }
  }
  assert(pgm == expected);
}

// Verify in-memory ESDF/occupancy handoff produces bit-identical esdf.npz and
// traversability.npz archives compared to full disk round-trip.
void TestTraversabilityHandoff(const std::filesystem::path& root) {
  std::vector<lingtu::maps::PointXyz> points;
  for (int y = 0; y < 20; ++y) {
    for (int x = 0; x < 24; ++x) {
      points.push_back({.05F + x * .2F, .05F + y * .2F, 0.F});
    }
  }
  points.push_back({.65F, .65F, .5F});
  points.push_back({2.45F, 1.85F, .7F});
  points.push_back({3.65F, 2.85F, .4F});

  const auto dir_disk = root / "handoff_disk";
  const auto dir_auto = root / "handoff_auto";
  const auto dir_mem = root / "handoff_mem";
  std::string write_error;
  for (const auto& dir : {dir_disk, dir_auto, dir_mem}) {
    std::filesystem::create_directories(dir);
    assert(lingtu::maps::WriteBinaryXyzPcd(dir / "map.pcd", points, &write_error));
    assert(lingtu::maps::BuildOccupancyProjectionSnapshot(dir, true).ok);
  }

  // Reference path: separate disk-backed ESDF build followed by disk-backed traversability.
  TestPgmByteParity(dir_disk);
  assert(lingtu::maps::BuildEsdfArtifact(dir_disk, true).ok);
  assert(lingtu::maps::BuildTraversabilityArtifact(dir_disk, true).ok);

  // Auto-handoff path: traversability builds prerequisite ESDF and reuses it in memory.
  assert(lingtu::maps::BuildTraversabilityArtifact(dir_auto, true).ok);

  // Explicit in-memory handoff path: caller passes ESDF + occupancy directly.
  lingtu::maps::EsdfArtifactData esdf_data;
  lingtu::maps::OccupancyArtifactData occ_data;
  assert(lingtu::maps::BuildEsdfArtifact(dir_mem, true, &esdf_data, &occ_data).ok);
  assert(lingtu::maps::BuildTraversabilityArtifact(dir_mem, true, &esdf_data, &occ_data).ok);

  const auto disk_esdf = ReadBytes(dir_disk / "esdf.npz");
  const auto disk_trav = ReadBytes(dir_disk / "traversability.npz");
  assert(!disk_esdf.empty() && !disk_trav.empty());
  assert(ReadBytes(dir_auto / "esdf.npz") == disk_esdf);
  assert(ReadBytes(dir_mem / "esdf.npz") == disk_esdf);
  assert(ReadBytes(dir_auto / "traversability.npz") == disk_trav);
  assert(ReadBytes(dir_mem / "traversability.npz") == disk_trav);

  // Geometry mismatch in precomputed inputs must still be rejected.
  auto bad_esdf = esdf_data;
  bad_esdf.origin_x += 1.0;
  assert(!lingtu::maps::BuildTraversabilityArtifact(dir_mem, true, &bad_esdf, &occ_data).ok);
}

}  // namespace

int main() {
  const auto root = TempRoot();
  std::vector<lingtu::maps::PointXyz> points;
  for (int y = 0; y < 6; ++y)
    for (int x = 0; x < 6; ++x)
      points.push_back({.05F + x * .2F, .05F + y * .2F, 0.F});
  points.push_back({.25F, .25F, .5F});
  std::string write_error;
  assert(lingtu::maps::WriteBinaryXyzPcd(root / "map.pcd", points, &write_error));
  const auto built = lingtu::maps::BuildOccupancyProjectionSnapshot(root, true);
  assert(built.ok);
  const auto original = ReadBytes(root / "occupancy.npz");
  assert(!original.empty());
  const auto loaded = lingtu::maps::LoadOccupancyArtifact(root / "occupancy.npz");
  assert(loaded.rows > 0);
  assert(loaded.cols > 0);
  assert(built.occupied_count == 1);
  assert(built.free_count == 0);
  assert(built.unknown_count == built.rows * built.cols - 1);
  assert(std::count(loaded.grid.begin(), loaded.grid.end(), static_cast<std::int8_t>(100)) == 1);
  assert(std::count(loaded.grid.begin(), loaded.grid.end(), static_cast<std::int8_t>(0)) == 0);
  assert(std::count(loaded.grid.begin(), loaded.grid.end(), static_cast<std::int8_t>(-1)) ==
      built.rows * built.cols - 1);

  auto malformed_shape = original;
  const std::string shape_marker = "'shape': (";
  const auto marker = std::search(
      malformed_shape.begin(),
      malformed_shape.end(),
      shape_marker.begin(),
      shape_marker.end());
  assert(marker != malformed_shape.end());
  const auto marker_offset = static_cast<std::size_t>(marker - malformed_shape.begin());
  const auto comma = std::find(
      malformed_shape.begin() + static_cast<std::ptrdiff_t>(marker_offset + shape_marker.size()),
      malformed_shape.end(),
      static_cast<std::uint8_t>(','));
  assert(comma != malformed_shape.end());
  assert(comma + 1 != malformed_shape.end());
  assert(*(comma + 1) == static_cast<std::uint8_t>(' '));
  *comma = static_cast<std::uint8_t>('x');
  *(comma + 1) = static_cast<std::uint8_t>(',');
  const auto malformed_shape_path = root / "malformed_shape.npz";
  WriteBytes(malformed_shape_path, malformed_shape);
  RequireRejected(malformed_shape_path);

  auto bad_crc = original;
  assert(bad_crc.size() >= 30U);
  const auto name_length = static_cast<std::size_t>(ReadU16(bad_crc, 26U));
  const auto extra_length = static_cast<std::size_t>(ReadU16(bad_crc, 28U));
  const auto npy_offset = 30U + name_length + extra_length;
  assert(npy_offset + 10U <= bad_crc.size());
  const auto npy_header_length = static_cast<std::size_t>(ReadU16(bad_crc, npy_offset + 8U));
  const auto grid_payload = npy_offset + 10U + npy_header_length;
  assert(grid_payload < bad_crc.size());
  bad_crc[grid_payload] = bad_crc[grid_payload] == 0U ? 1U : 0U;
  const auto bad_crc_path = root / "bad_crc.npz";
  WriteBytes(bad_crc_path, bad_crc);
  RequireRejected(bad_crc_path);

  // A distant lower floor and a sparse low outlier must not make this ramp
  // an obstacle. Preserve actual returns above it and never invent free space.
  points.clear();
  for (int y = 0; y < 9; ++y) {
    for (int x = 0; x < 12; ++x) {
      const float px = .05F + x * .2F, py = .05F + y * .2F;
      points.push_back({px, py, .3F * px});
      points.push_back({px + 4.2F, py, -.8F});
    }
  }
  points.push_back({.25F, .25F, .575F});
  points.push_back({.25F, .25F, 1.075F});
  points.push_back({1.25F, 1.25F, -4.F});
  assert(lingtu::maps::WriteBinaryXyzPcd(root / "map.pcd", points, &write_error));
  const auto terrain = lingtu::maps::BuildOccupancyProjectionSnapshot(root, true);
  assert(terrain.ok);
  assert(terrain.occupied_count == 1);
  assert(terrain.free_count == 0);

  // Vertical-only returns cannot establish a ground plane.
  points = {{.25F, .25F, 0.F}, {.25F, .25F, .5F}, {.25F, .25F, 1.F}};
  assert(lingtu::maps::WriteBinaryXyzPcd(root / "map.pcd", points, &write_error));
  const auto unsupported = lingtu::maps::BuildOccupancyProjectionSnapshot(root, true);
  assert(unsupported.ok);
  assert(unsupported.occupied_count == 0);
  assert(unsupported.free_count == 0);
  assert(unsupported.unknown_count == unsupported.rows * unsupported.cols);

  TestCrc32Parity();
  TestPgmByteParity(root);
  TestTraversabilityHandoff(root);

  std::filesystem::remove_all(root);
  return 0;
}
