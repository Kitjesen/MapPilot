#include "lingtu/maps/io/pcd.hpp"

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

using lingtu::maps::PointXyz;

namespace {

void Append(std::string& out, const void* data, std::size_t size) {
  out.append(static_cast<const char*>(data), size);
}

// LZF literal runs (at most 32 bytes each) for `bytes`.
void AppendLiterals(std::string& lzf, const std::string& bytes) {
  for (std::size_t i = 0; i < bytes.size(); i += 32U) {
    const std::size_t n = std::min<std::size_t>(32U, bytes.size() - i);
    lzf.push_back(static_cast<char>(n - 1U));
    lzf.append(bytes, i, n);
  }
}

void TestBinaryCompressedPcd() {
  // Five points; x is constant so it is encoded as one literal float plus a
  // back reference, y and z as literals. The intensity field sits between.
  const float xs[5] = {1.5F, 1.5F, 1.5F, 1.5F, 1.5F};
  const float ys[5] = {0.0F, 1.0F, 2.0F, 3.0F, 4.0F};
  const float intensity[5] = {9.0F, 9.0F, 9.0F, 9.0F, 9.0F};
  const float zs[5] = {-1.0F, -0.5F, 0.0F, 0.5F, 1.0F};
  std::string lzf;
  lzf.push_back(3);                                   // literal: 4 bytes
  Append(lzf, &xs[0], sizeof(float));
  lzf += std::string{static_cast<char>(224), 7, 3};  // copy 16 bytes from 4 back
  AppendLiterals(lzf, std::string(reinterpret_cast<const char*>(ys), sizeof(ys)));
  AppendLiterals(lzf, std::string(reinterpret_cast<const char*>(intensity), sizeof(intensity)));
  AppendLiterals(lzf, std::string(reinterpret_cast<const char*>(zs), sizeof(zs)));

  const auto path = std::filesystem::temp_directory_path() /
      ("lingtu_compressed_" +
       std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".pcd");
  const auto write = [&](const std::string& payload) {
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    file << "VERSION 0.7\nFIELDS x y intensity z\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
            "WIDTH 5\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 5\nDATA binary_compressed\n";
    const std::uint32_t sizes[2] = {static_cast<std::uint32_t>(payload.size()), 80U};
    file.write(reinterpret_cast<const char*>(sizes), sizeof(sizes));
    file.write(payload.data(), static_cast<std::streamsize>(payload.size()));
  };
  write(lzf);
  const auto loaded = lingtu::maps::LoadPcdXyz(path);
  assert(loaded.ok);
  assert(loaded.points.size() == 5U);
  for (std::size_t i = 0; i < 5U; ++i) {
    assert(loaded.points[i].x == xs[i]);
    assert(loaded.points[i].y == ys[i]);
    assert(loaded.points[i].z == zs[i]);
  }

  std::string reaching_back = lzf;
  reaching_back[7] = 40;  // back reference before the start of the output
  write(reaching_back);
  assert(!lingtu::maps::LoadPcdXyz(path).ok);
  write(lzf.substr(0, lzf.size() - 3U));
  assert(!lingtu::maps::LoadPcdXyz(path).ok);
  std::filesystem::remove(path);
}

void TestPagePaddedBinaryPcd() {
  // PCL pads binary files to a page boundary after the declared points.
  const float points[2][4] = {{1.0F, 2.0F, 3.0F, 0.0F}, {4.0F, 5.0F, 6.0F, 0.0F}};
  const auto path = std::filesystem::temp_directory_path() /
      ("lingtu_padded_" +
       std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".pcd");
  const auto write = [&](int declared, std::size_t padding) {
    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    file << "VERSION 0.7\nFIELDS x y z _\nSIZE 4 4 4 1\nTYPE F F F U\nCOUNT 1 1 1 4\n"
            "WIDTH " << declared << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS " << declared
         << "\nDATA binary\n";
    file.write(reinterpret_cast<const char*>(points), sizeof(points));
    file << std::string(padding, '\0');
  };
  write(2, 20U);
  const auto loaded = lingtu::maps::LoadPcdXyz(path);
  assert(loaded.ok);
  assert(loaded.points.size() == 2U);
  assert(loaded.points[1].x == 4.0F && loaded.points[1].z == 6.0F);
  assert(lingtu::maps::ValidatePcdHeaderAndSize(path));
  write(3, 0U);  // fewer bytes than the declared points
  assert(!lingtu::maps::LoadPcdXyz(path).ok);
  assert(!lingtu::maps::ValidatePcdHeaderAndSize(path));
  std::filesystem::remove(path);
}

void TestValidatePcdHeaderAndSize() {
  const auto base = std::filesystem::temp_directory_path() /
      ("lingtu_validate_pcd_" +
       std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::create_directories(base);

  const auto valid_bin = base / "valid.pcd";
  const std::vector<PointXyz> pts = {{1.0F, 2.0F, 3.0F}, {-4.5F, 0.25F, 9.0F}, {7.0F, 8.0F, 0.5F}};
  std::string error;
  assert(lingtu::maps::WriteBinaryXyzPcd(valid_bin, pts, &error));
  assert(lingtu::maps::ValidatePcdHeaderAndSize(valid_bin, &error));
  const auto roundtrip = lingtu::maps::LoadPcdXyz(valid_bin);
  assert(roundtrip.ok && roundtrip.points.size() == pts.size());
  for (std::size_t i = 0; i < pts.size(); ++i) {
    assert(roundtrip.points[i].x == pts[i].x &&
           roundtrip.points[i].y == pts[i].y &&
           roundtrip.points[i].z == pts[i].z);
  }

  // Truncated binary payload must be rejected without loading the full file.
  const auto truncated = base / "truncated.pcd";
  {
    std::ofstream file(truncated, std::ios::binary | std::ios::trunc);
    file << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            "WIDTH 100\nHEIGHT 1\nPOINTS 100\nDATA binary\n";
    file.write(reinterpret_cast<const char*>(pts.data()),
               static_cast<std::streamsize>(pts.size() * sizeof(PointXyz)));
  }
  assert(!lingtu::maps::ValidatePcdHeaderAndSize(truncated, &error));

  // Zero declared points must be rejected.
  const auto empty_bin = base / "empty.pcd";
  assert(lingtu::maps::WriteBinaryXyzPcd(empty_bin, {}, &error));
  assert(!lingtu::maps::ValidatePcdHeaderAndSize(empty_bin, &error));

  // Non-finite first or last endpoint must be rejected.
  const auto nan_last = base / "nan_last.pcd";
  assert(lingtu::maps::WriteBinaryXyzPcd(
      nan_last, {{0.0F, 0.0F, 0.0F}, {std::numeric_limits<float>::quiet_NaN(), 1.0F, 2.0F}}, &error));
  assert(!lingtu::maps::ValidatePcdHeaderAndSize(nan_last, &error));

  const auto inf_first = base / "inf_first.pcd";
  assert(lingtu::maps::WriteBinaryXyzPcd(
      inf_first, {{std::numeric_limits<float>::infinity(), 0.0F, 0.0F}, {1.0F, 2.0F, 3.0F}}, &error));
  assert(!lingtu::maps::ValidatePcdHeaderAndSize(inf_first, &error));

  // Valid and invalid ASCII PCDs.
  const auto valid_ascii = base / "valid_ascii.pcd";
  {
    std::ofstream file(valid_ascii, std::ios::binary | std::ios::trunc);
    file << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            "WIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n1 2 3\n4 5 6\n";
  }
  assert(lingtu::maps::ValidatePcdHeaderAndSize(valid_ascii, &error));

  const auto garbage_ascii = base / "garbage_ascii.pcd";
  {
    std::ofstream file(garbage_ascii, std::ios::binary | std::ios::trunc);
    file << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
            "WIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\nnot_a_number\n";
  }
  assert(!lingtu::maps::ValidatePcdHeaderAndSize(garbage_ascii, &error));

  std::filesystem::remove_all(base);
}

void TestLoadPcdXyzSampled() {
  const auto path = std::filesystem::temp_directory_path() /
      ("lingtu_sampled_" +
       std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".pcd");
  constexpr std::size_t kTotal = 10'000U;
  std::vector<PointXyz> pts;
  pts.reserve(kTotal);
  for (std::size_t i = 0U; i < kTotal; ++i) {
    pts.push_back({static_cast<float>(i) * 0.01F, 1.0F, 2.0F});
  }
  std::string error;
  assert(lingtu::maps::WriteBinaryXyzPcd(path, pts, &error));

  // Sparse seek path: stride = 1000 -> step = 12000 bytes >= 8192.
  const auto sparse = lingtu::maps::LoadPcdXyzSampled(path, 10U);
  assert(sparse.ok);
  assert(sparse.total_points == kTotal);
  assert(sparse.stride == 1000U);
  assert(sparse.points.size() == 10U);
  for (std::size_t i = 0U; i < sparse.points.size(); ++i) {
    assert(std::abs(sparse.points[i].x - static_cast<float>(i * 1000U) * 0.01F) < 1e-5F);
  }

  // Dense chunked path: stride = 4 -> step = 48 bytes < 8192.
  const auto dense = lingtu::maps::LoadPcdXyzSampled(path, 2500U);
  assert(dense.ok);
  assert(dense.total_points == kTotal);
  assert(dense.stride == 4U);
  assert(dense.points.size() == 2500U);
  assert(std::abs(dense.points[100].x - 400.0F * 0.01F) < 1e-5F);

  // Full path when max_points == 0.
  const auto all = lingtu::maps::LoadPcdXyzSampled(path, 0U);
  assert(all.ok && all.points.size() == kTotal && all.stride == 1U);

  std::filesystem::remove(path);
}

}  // namespace

int main() {
  TestBinaryCompressedPcd();
  TestPagePaddedBinaryPcd();
  TestValidatePcdHeaderAndSize();
  TestLoadPcdXyzSampled();
  return 0;
}
