#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace lingtu::maps {

struct GridArtifactResult {
  bool ok{false};
  std::string message;
  std::filesystem::path path;
  int rows{0};
  int cols{0};
  double resolution{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
};

struct OccupancyArtifactData {
  std::vector<std::int8_t> grid;
  int rows{0};
  int cols{0};
  double resolution{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
};

struct EsdfArtifactData {
  std::vector<float> distance;
  int rows{0};
  int cols{0};
  double resolution{0.0};
  double origin_x{0.0};
  double origin_y{0.0};
};

// Table-driven slicing-by-8 IEEE 802.3 CRC32 shared by stored NPZ archives.
std::uint32_t Crc32(const void* data, std::size_t size) noexcept;

// Reads the uncompressed NPZ product emitted by the native maps pipeline.
// Compressed or malformed archives fail explicitly instead of taking a
// Python/numpy fallback path.
OccupancyArtifactData LoadOccupancyArtifact(
    const std::filesystem::path& path);

GridArtifactResult BuildEsdfArtifact(
    const std::filesystem::path& map_dir,
    bool output_is_staged = false,
    EsdfArtifactData* out_esdf = nullptr,
    OccupancyArtifactData* out_occupancy = nullptr);
GridArtifactResult BuildTraversabilityArtifact(
    const std::filesystem::path& map_dir,
    bool output_is_staged = false,
    const EsdfArtifactData* precomputed_esdf = nullptr,
    const OccupancyArtifactData* precomputed_occupancy = nullptr);

}  // namespace lingtu::maps
