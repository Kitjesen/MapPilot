#include "core/io.hpp"
#include "core/save.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using namespace lingtu::map_cleaning;

namespace {

void require(bool condition, const char *message) {
  if (!condition) throw std::runtime_error(message);
}

std::string contents(const fs::path &path) {
  std::ifstream in(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

struct Fixture {
  fs::path root = fs::temp_directory_path() / ("lingtu_prune_io_" +
      std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  SaveOptions options;
  Fixture() {
    fs::create_directories(root);
    options = {root / "map.pcd", root / "map.clean.pcd", root / "map.removed.pcd",
               root / "map.before_clean.pcd", root / "map.pcd.tmpclean", true, false};
  }
  ~Fixture() { std::error_code ec; fs::remove_all(root, ec); }
};

template <typename Action>
void mustThrow(Action action) {
  bool threw = false;
  try { action(); } catch (const std::exception &) { threw = true; }
  require(threw, "invalid partition input was accepted");
}

std::string payload(const fs::path &path) {
  const auto data = contents(path);
  const auto offset = data.find("DATA binary\n");
  require(offset != std::string::npos, "binary format was changed");
  return data.substr(offset + std::string("DATA binary\n").size());
}

void binaryFields() {
  Fixture fixture;
  const std::array<std::array<float, 8>, 3> rows{{
      {{1, 2, 3, 4, .1F, .2F, .3F, .4F}},
      {{5, 6, 7, 8, .5F, .6F, .7F, .8F}},
      {{9, 10, 11, 12, .9F, 1.0F, 1.1F, 1.2F}}}};
  {
    std::ofstream out(fixture.options.map_pcd, std::ios::binary);
    out << "# preserved comment\nVERSION 0.7\nFIELDS x y z intensity normal_x normal_y normal_z curvature\n"
        << "SIZE 4 4 4 4 4 4 4 4\nTYPE F F F F F F F F\nCOUNT 1 1 1 1 1 1 1 1\n"
        << "WIDTH 3\nHEIGHT 1\nVIEWPOINT 1 2 3 1 0 0 0\nPOINTS 3\nDATA binary\n";
    out.write(reinterpret_cast<const char *>(rows.data()), sizeof(rows));
  }
  const auto original = contents(fixture.options.map_pcd);
  const auto saved = writeCleanedMap(fixture.options, {0, 1, 0});
  require(saved.success, "binary partition failed");
  const auto clean = payload(fixture.options.clean_pcd);
  const auto removed = payload(fixture.options.removed_pcd);
  const std::string first(reinterpret_cast<const char *>(rows[0].data()), sizeof(rows[0]));
  const std::string middle(reinterpret_cast<const char *>(rows[1].data()), sizeof(rows[1]));
  const std::string last(reinterpret_cast<const char *>(rows[2].data()), sizeof(rows[2]));
  require(clean == first + last && removed == middle, "original fields or record order changed");
  const auto header = contents(fixture.options.clean_pcd);
  require(header.find("FIELDS x y z intensity normal_x normal_y normal_z curvature") != std::string::npos &&
          header.find("VIEWPOINT 1 2 3 1 0 0 0") != std::string::npos &&
          header.find("# preserved comment") != std::string::npos &&
          header.find("POINTS 2\n") != std::string::npos, "source header metadata lost");
  require(contents(fixture.options.map_pcd) == original, "preview changed source");
  mustThrow([&] { partitionPcd(fixture.options.map_pcd, fixture.options.clean_pcd,
                             fixture.options.removed_pcd, {0, 1}); });
  mustThrow([&] { partitionPcd(fixture.options.map_pcd, fixture.options.clean_pcd,
                             fixture.options.removed_pcd, {0, 2, 0}); });
  fs::resize_file(fixture.options.map_pcd, fs::file_size(fixture.options.map_pcd) - 1);
  mustThrow([&] { readPcd(fixture.options.map_pcd); });
  mustThrow([&] { partitionPcd(fixture.options.map_pcd, fixture.options.clean_pcd,
                             fixture.options.removed_pcd, {0, 1, 0}); });
}

void asciiCounts() {
  Fixture fixture;
  const std::string row1 = "1 2 3 10 20 30 4";
  const std::string row2 = "5 6 7 40 50 60 8";
  std::ofstream(fixture.options.map_pcd)
      << "VERSION 0.7\nFIELDS x y z descriptor intensity\nSIZE 4 4 4 4 4\n"
      << "TYPE F F F F F\nCOUNT 1 1 1 3 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n"
      << row1 << '\n' << row2 << '\n';
  const auto points = readPcd(fixture.options.map_pcd);
  require(points.size() == 2 && points[0].intensity == 4 && points[1].intensity == 8,
          "ASCII COUNT offsets were ignored");
  const auto saved = writeCleanedMap(fixture.options, {1, 0});
  require(saved.success, "ASCII partition failed");
  require(contents(fixture.options.clean_pcd).find(row2) != std::string::npos &&
          contents(fixture.options.removed_pcd).find(row1) != std::string::npos &&
          contents(fixture.options.clean_pcd).find("COUNT 1 1 1 3 1") != std::string::npos,
          "ASCII values or COUNT metadata changed");
  std::ofstream(fixture.options.map_pcd, std::ios::app) << row1 << '\n';
  mustThrow([&] { readPcd(fixture.options.map_pcd); });
  mustThrow([&] { partitionPcd(fixture.options.map_pcd, fixture.options.clean_pcd,
                             fixture.options.removed_pcd, {1, 0}); });
}

void applyAndBackup() {
  Fixture fixture;
  writePcd(fixture.options.map_pcd, {{1, 2, 3, 4}, {5, 6, 7, 8}, {9, 10, 11, 12}});
  const auto original = contents(fixture.options.map_pcd);
  fixture.options.apply_to_map = true;
  const auto empty = writeCleanedMap(fixture.options, {1, 1, 1});
  require(!empty.success && empty.reason_code == "empty_clean_map", "empty apply was accepted");
  require(contents(fixture.options.map_pcd) == original && !fs::exists(fixture.options.backup_pcd) &&
          !fs::exists(fixture.options.clean_pcd), "empty apply changed source artifacts");
  const auto first = writeCleanedMap(fixture.options, {0, 1, 0});
  require(first.success && contents(fixture.options.backup_pcd) == original, "first backup missing");
  const auto second = writeCleanedMap(fixture.options, {0, 1});
  require(second.success && contents(fixture.options.backup_pcd) == original &&
          readPcd(fixture.options.map_pcd).size() == 1, "repeat apply replaced the first backup");
}

// Verify bulk float32-XYZI fast path, XYZ-only/reordered float32 path, mixed
// scalar fallback path, and contiguous-run binary partitioning.
void bulkBinaryParity() {
  Fixture fixture;
  constexpr std::size_t kCount = 50000U;
  std::vector<PointXYZI> cloud;
  cloud.reserve(kCount);
  std::vector<std::uint8_t> mask;
  mask.reserve(kCount);
  for (std::size_t i = 0U; i < kCount; ++i) {
    cloud.push_back({static_cast<float>(i) * 0.01F - 100.0F,
                     static_cast<float>(i % 97U) * 0.25F,
                     static_cast<float>(i % 13U) * -0.1F,
                     static_cast<float>(i % 256U)});
    // Mix long contiguous runs with alternating single-point toggles.
    const bool rem = (i < 5000U) ? false : ((i < 6000U) ? (i % 2U == 1U) : (i % 17U == 0U));
    mask.push_back(rem ? 1U : 0U);
  }
  writePcd(fixture.options.map_pcd, cloud);
  const auto raw_payload = payload(fixture.options.map_pcd);
  require(raw_payload.size() == kCount * sizeof(PointXYZI) &&
              std::memcmp(raw_payload.data(), cloud.data(), raw_payload.size()) == 0,
          "bulk writePcd payload bytes mismatched");
  const auto loaded = readPcd(fixture.options.map_pcd);
  require(loaded.size() == cloud.size() &&
              std::memcmp(loaded.data(), cloud.data(), cloud.size() * sizeof(PointXYZI)) == 0,
          "bulk float32-XYZI readPcd mismatched");

  partitionPcd(fixture.options.map_pcd, fixture.options.clean_pcd,
               fixture.options.removed_pcd, mask);
  const auto clean = readPcd(fixture.options.clean_pcd);
  const auto removed = readPcd(fixture.options.removed_pcd);
  std::size_t ci = 0U, ri = 0U;
  for (std::size_t i = 0U; i < kCount; ++i) {
    const auto &got = mask[i] ? removed[ri++] : clean[ci++];
    require(got.x == cloud[i].x && got.y == cloud[i].y &&
                got.z == cloud[i].z && got.intensity == cloud[i].intensity,
            "bulk partitionPcd changed point values or order");
  }
  require(ci == clean.size() && ri == removed.size(), "bulk partitionPcd point count mismatch");

  // XYZ-only float32 binary PCD (fast path 2, default intensity 1.0F).
  const auto xyz_path = fixture.root / "xyz_only.pcd";
  {
    std::ofstream out(xyz_path, std::ios::binary);
    out << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        << "WIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA binary\n";
    const float raw[6] = {1.5F, -2.5F, 3.25F, -4.0F, 5.5F, 6.75F};
    out.write(reinterpret_cast<const char *>(raw), sizeof(raw));
  }
  const auto xyz_pts = readPcd(xyz_path);
  require(xyz_pts.size() == 2U && xyz_pts[0].x == 1.5F && xyz_pts[0].intensity == 1.0F &&
              xyz_pts[1].z == 6.75F && xyz_pts[1].intensity == 1.0F,
          "XYZ-only binary readPcd mismatched");

  // Mixed float64/uint16 binary PCD (scalar fallback path).
  const auto mixed_path = fixture.root / "mixed.pcd";
  {
    std::ofstream out(mixed_path, std::ios::binary);
    out << "VERSION 0.7\nFIELDS intensity z y x\nSIZE 2 8 8 8\nTYPE U F F F\nCOUNT 1 1 1 1\n"
        << "WIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n";
    const std::uint16_t inten = 42U;
    const double z = 3.5, y = -2.25, x = 1.75;
    out.write(reinterpret_cast<const char *>(&inten), sizeof(inten));
    out.write(reinterpret_cast<const char *>(&z), sizeof(z));
    out.write(reinterpret_cast<const char *>(&y), sizeof(y));
    out.write(reinterpret_cast<const char *>(&x), sizeof(x));
  }
  const auto mixed_pts = readPcd(mixed_path);
  require(mixed_pts.size() == 1U && mixed_pts[0].x == 1.75F && mixed_pts[0].y == -2.25F &&
              mixed_pts[0].z == 3.5F && mixed_pts[0].intensity == 42.0F,
          "mixed scalar binary readPcd mismatched");
}

}  // namespace

int main() {
  try {
    binaryFields();
    asciiCounts();
    applyAndBackup();
    bulkBinaryParity();
    std::cout << "prune PCD partition tests passed\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
