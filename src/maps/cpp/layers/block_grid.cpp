#include "lingtu/maps/layers/block_grid.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <unordered_set>

#if defined(_WIN32)
#define NOMINMAX
#include <Windows.h>
#endif

namespace lingtu::maps {
namespace {

constexpr std::array<std::uint8_t, 8U> kMagic{'L', 'T', 'B', 'G', 'R', 'I', 'D', '\0'};
constexpr std::uint32_t kSchemaVersion = 1U;
constexpr std::uint32_t kEndianMarker = 0x01020304U;
constexpr std::uint32_t kHeaderSize = 96U;
constexpr std::uint64_t kFnvOffset = 14695981039346656037ULL;
constexpr std::uint64_t kFnvPrime = 1099511628211ULL;

struct Header {
  std::array<std::uint8_t, 8U> magic{};
  std::uint32_t schema_version{0U};
  std::uint32_t endian_marker{0U};
  std::uint32_t header_size{0U};
  std::uint32_t frame_id_size{0U};
  float cell_size_m{0.0F};
  std::int32_t block_size{0};
  float hit_log_odds{0.0F};
  float miss_log_odds{0.0F};
  float min_log_odds{0.0F};
  float max_log_odds{0.0F};
  float occupied_threshold{0.0F};
  float prune_abs_log_odds_below{0.0F};
  std::uint64_t generation{0U};
  std::int64_t stamp_ns{0};
  std::uint64_t cell_count{0U};
  std::uint64_t body_size{0U};
  std::uint64_t checksum{0U};
};

struct PersistedCell {
  std::int32_t ix{0};
  std::int32_t iy{0};
  std::int32_t iz{0};
  float log_odds{0.0F};
  std::uint16_t hits{0};
  std::uint16_t misses{0};
};

std::uint64_t Mix(std::uint64_t value) {
  value ^= value >> 33U;
  value *= 0xff51afd7ed558ccdULL;
  value ^= value >> 33U;
  value *= 0xc4ceb9fe1a85ec53ULL;
  value ^= value >> 33U;
  return value;
}

bool IsFinite(float value) {
  return std::isfinite(static_cast<double>(value));
}

std::int32_t FloorDiv(std::int32_t value, std::int32_t divisor) {
  std::int32_t q = value / divisor;
  const std::int32_t r = value % divisor;
  if (r != 0 && ((r < 0) != (divisor < 0))) {
    --q;
  }
  return q;
}

std::uint16_t SaturatingIncrement(std::uint16_t value) {
  return value == std::numeric_limits<std::uint16_t>::max()
             ? value
             : static_cast<std::uint16_t>(value + 1U);
}

std::uint64_t Fnv1a(const std::vector<std::uint8_t> &bytes) {
  std::uint64_t hash = kFnvOffset;
  for (const auto byte : bytes) {
    hash ^= byte;
    hash *= kFnvPrime;
  }
  return hash;
}

template <typename T>
void AppendPod(std::vector<std::uint8_t> &out, const T &value) {
  const auto *bytes = reinterpret_cast<const std::uint8_t *>(&value);
  out.insert(out.end(), bytes, bytes + sizeof(T));
}

template <typename T>
void ReadPod(const std::vector<std::uint8_t> &body, std::size_t *cursor, T *out) {
  if (*cursor > body.size() || sizeof(T) > body.size() - *cursor) {
    throw std::runtime_error("block grid binary payload is truncated");
  }
  std::memcpy(out, body.data() + *cursor, sizeof(T));
  *cursor += sizeof(T);
}

void ValidateConfig(const BlockGridConfig &config) {
  if (!(config.cell_size_m > 0.0F) || !IsFinite(config.cell_size_m)) {
    throw std::invalid_argument("BlockGridConfig.cell_size_m must be finite and > 0");
  }
  if (config.block_size <= 0 || config.block_size > 128) {
    throw std::invalid_argument("BlockGridConfig.block_size must be in [1, 128]");
  }
  if (!IsFinite(config.hit_log_odds) || !(config.hit_log_odds > 0.0F) ||
      !IsFinite(config.miss_log_odds) || !(config.miss_log_odds > 0.0F)) {
    throw std::invalid_argument("BlockGridConfig hit/miss log odds must be finite and > 0");
  }
  if (!IsFinite(config.min_log_odds) || !IsFinite(config.max_log_odds) ||
      !(config.min_log_odds < config.max_log_odds)) {
    throw std::invalid_argument("BlockGridConfig log odds clamp is invalid");
  }
  if (!IsFinite(config.occupied_threshold) || config.occupied_threshold <= 0.0F ||
      config.occupied_threshold >= 1.0F) {
    throw std::invalid_argument("BlockGridConfig.occupied_threshold must be in (0, 1)");
  }
  if (!IsFinite(config.prune_abs_log_odds_below) || config.prune_abs_log_odds_below < 0.0F) {
    throw std::invalid_argument("BlockGridConfig.prune_abs_log_odds_below is invalid");
  }
  if (config.max_runtime_cells == 0U || config.max_runtime_blocks == 0U ||
      config.max_persisted_cells == 0U) {
    throw std::invalid_argument("BlockGridConfig capacity limits must be non-zero");
  }
}

void WriteHeader(std::ofstream &file, const Header &header) {
  file.write(reinterpret_cast<const char *>(header.magic.data()), header.magic.size());
  file.write(reinterpret_cast<const char *>(&header.schema_version), sizeof(header.schema_version));
  file.write(reinterpret_cast<const char *>(&header.endian_marker), sizeof(header.endian_marker));
  file.write(reinterpret_cast<const char *>(&header.header_size), sizeof(header.header_size));
  file.write(reinterpret_cast<const char *>(&header.frame_id_size), sizeof(header.frame_id_size));
  file.write(reinterpret_cast<const char *>(&header.cell_size_m), sizeof(header.cell_size_m));
  file.write(reinterpret_cast<const char *>(&header.block_size), sizeof(header.block_size));
  file.write(reinterpret_cast<const char *>(&header.hit_log_odds), sizeof(header.hit_log_odds));
  file.write(reinterpret_cast<const char *>(&header.miss_log_odds), sizeof(header.miss_log_odds));
  file.write(reinterpret_cast<const char *>(&header.min_log_odds), sizeof(header.min_log_odds));
  file.write(reinterpret_cast<const char *>(&header.max_log_odds), sizeof(header.max_log_odds));
  file.write(reinterpret_cast<const char *>(&header.occupied_threshold),
             sizeof(header.occupied_threshold));
  file.write(reinterpret_cast<const char *>(&header.prune_abs_log_odds_below),
             sizeof(header.prune_abs_log_odds_below));
  file.write(reinterpret_cast<const char *>(&header.generation), sizeof(header.generation));
  file.write(reinterpret_cast<const char *>(&header.stamp_ns), sizeof(header.stamp_ns));
  file.write(reinterpret_cast<const char *>(&header.cell_count), sizeof(header.cell_count));
  file.write(reinterpret_cast<const char *>(&header.body_size), sizeof(header.body_size));
  file.write(reinterpret_cast<const char *>(&header.checksum), sizeof(header.checksum));
}

Header ReadHeader(std::ifstream &file) {
  Header header;
  file.read(reinterpret_cast<char *>(header.magic.data()), header.magic.size());
  file.read(reinterpret_cast<char *>(&header.schema_version), sizeof(header.schema_version));
  file.read(reinterpret_cast<char *>(&header.endian_marker), sizeof(header.endian_marker));
  file.read(reinterpret_cast<char *>(&header.header_size), sizeof(header.header_size));
  file.read(reinterpret_cast<char *>(&header.frame_id_size), sizeof(header.frame_id_size));
  file.read(reinterpret_cast<char *>(&header.cell_size_m), sizeof(header.cell_size_m));
  file.read(reinterpret_cast<char *>(&header.block_size), sizeof(header.block_size));
  file.read(reinterpret_cast<char *>(&header.hit_log_odds), sizeof(header.hit_log_odds));
  file.read(reinterpret_cast<char *>(&header.miss_log_odds), sizeof(header.miss_log_odds));
  file.read(reinterpret_cast<char *>(&header.min_log_odds), sizeof(header.min_log_odds));
  file.read(reinterpret_cast<char *>(&header.max_log_odds), sizeof(header.max_log_odds));
  file.read(reinterpret_cast<char *>(&header.occupied_threshold),
            sizeof(header.occupied_threshold));
  file.read(reinterpret_cast<char *>(&header.prune_abs_log_odds_below),
            sizeof(header.prune_abs_log_odds_below));
  file.read(reinterpret_cast<char *>(&header.generation), sizeof(header.generation));
  file.read(reinterpret_cast<char *>(&header.stamp_ns), sizeof(header.stamp_ns));
  file.read(reinterpret_cast<char *>(&header.cell_count), sizeof(header.cell_count));
  file.read(reinterpret_cast<char *>(&header.body_size), sizeof(header.body_size));
  file.read(reinterpret_cast<char *>(&header.checksum), sizeof(header.checksum));
  if (!file) {
    throw std::runtime_error("block grid binary header is truncated");
  }
  return header;
}

std::filesystem::path TempPathFor(const std::filesystem::path &path) {
  const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
  return path.parent_path() / (path.filename().string() + ".tmp." + std::to_string(stamp));
}

void AtomicReplace(const std::filesystem::path &temp, const std::filesystem::path &target) {
#if defined(_WIN32)
  if (!MoveFileExW(temp.c_str(), target.c_str(),
                   MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH)) {
    throw std::filesystem::filesystem_error(
        "failed to atomically replace block grid", temp, target,
        std::error_code(static_cast<int>(GetLastError()), std::system_category()));
  }
#else
  std::filesystem::rename(temp, target);
#endif
}

}  // namespace

std::size_t PersistentBlockGrid::BlockKeyHash::operator()(const BlockKey &key) const {
  const auto x = static_cast<std::uint64_t>(static_cast<std::int64_t>(key.x));
  const auto y = static_cast<std::uint64_t>(static_cast<std::int64_t>(key.y));
  const auto z = static_cast<std::uint64_t>(static_cast<std::int64_t>(key.z));
  return static_cast<std::size_t>(Mix(x) ^ (Mix(y) << 1U) ^ (Mix(z) << 2U));
}

PersistentBlockGrid::PersistentBlockGrid(BlockGridConfig config) : config_(config) {
  ValidateConfig(config_);
}

void PersistentBlockGrid::Reset() {
  blocks_.clear();
  live_cell_count_ = 0U;
  ++generation_;
  last_stats_ = {};
}

void PersistentBlockGrid::SetFrame(std::string frame_id) {
  frame_id_ = frame_id.empty() ? "map" : std::move(frame_id);
}

void PersistentBlockGrid::SetStampNs(std::int64_t stamp_ns) {
  stamp_ns_ = stamp_ns;
}

void PersistentBlockGrid::InsertHit(float x_m, float y_m, float z_m) {
  if (!IsFinite(x_m) || !IsFinite(y_m) || !IsFinite(z_m)) {
    return;
  }
  const bool applied =
      ApplyHit(ToCellKey(x_m, y_m, z_m, config_.cell_size_m));
  if (applied) {
    ++generation_;
  }
  last_stats_ = {};
  last_stats_.hit_updates = applied ? 1U : 0U;
  last_stats_.capacity_rejections = applied ? 0U : 1U;
  last_stats_.total_cells = CellCount();
}

void PersistentBlockGrid::InsertRay(float origin_x_m, float origin_y_m, float origin_z_m,
                                    float hit_x_m, float hit_y_m, float hit_z_m,
                                    float max_range_m) {
  const float hits[3] = {hit_x_m, hit_y_m, hit_z_m};
  static_cast<void>(InsertRays(origin_x_m, origin_y_m, origin_z_m, hits, 1U, max_range_m));
}

BlockGridUpdateStats PersistentBlockGrid::InsertRays(const float *origins_xyz,
                                                     const float *hits_xyz, std::size_t ray_count,
                                                     float max_range_m) {
  if (ray_count == 0U) {
    BlockGridUpdateStats stats;
    last_stats_ = stats;
    return stats;
  }
  if (origins_xyz == nullptr || hits_xyz == nullptr) {
    throw std::invalid_argument("InsertRays requires origin and hit arrays");
  }
  return InsertRaysImpl(origins_xyz, nullptr, hits_xyz, ray_count, max_range_m);
}

BlockGridUpdateStats PersistentBlockGrid::InsertRays(float origin_x_m, float origin_y_m,
                                                     float origin_z_m, const float *hits_xyz,
                                                     std::size_t ray_count, float max_range_m) {
  if (ray_count == 0U) {
    BlockGridUpdateStats stats;
    last_stats_ = stats;
    return stats;
  }
  if (hits_xyz == nullptr) {
    throw std::invalid_argument("InsertRays requires hit array");
  }
  const float single_origin[3] = {origin_x_m, origin_y_m, origin_z_m};
  return InsertRaysImpl(nullptr, single_origin, hits_xyz, ray_count, max_range_m);
}

BlockGridUpdateStats PersistentBlockGrid::InsertRaysImpl(const float *origins_xyz,
                                                         const float *single_origin_xyz,
                                                         const float *hits_xyz,
                                                         std::size_t ray_count,
                                                         float max_range_m) {
  BlockGridUpdateStats stats;
  if (max_range_m < 0.0F || !IsFinite(max_range_m)) {
    throw std::invalid_argument("InsertRays max_range_m must be finite and >= 0");
  }
  if (single_origin_xyz != nullptr &&
      (!IsFinite(single_origin_xyz[0]) || !IsFinite(single_origin_xyz[1]) ||
       !IsFinite(single_origin_xyz[2]))) {
    stats.total_cells = CellCount();
    last_stats_ = stats;
    return stats;
  }

  const std::int32_t block_size = config_.block_size;
  const std::size_t block_size_u = static_cast<std::size_t>(block_size);
  const std::size_t block_plane = block_size_u * block_size_u;
  const std::size_t block_cell_count = block_plane * block_size_u;
  const float cell_size = config_.cell_size_m;
  const double cell_size_d = static_cast<double>(cell_size);
  const CellKey single_start_key =
      single_origin_xyz != nullptr
          ? ToCellKey(single_origin_xyz[0], single_origin_xyz[1], single_origin_xyz[2], cell_size)
          : CellKey{};

  bool has_cached_block = false;
  Block *cached_block = nullptr;
  std::int64_t cached_min_x = 0;
  std::int64_t cached_max_x = 0;
  std::int64_t cached_min_y = 0;
  std::int64_t cached_max_y = 0;
  std::int64_t cached_min_z = 0;
  std::int64_t cached_max_z = 0;

  const auto ensure_cell_cached = [&](const CellKey &key) -> Cell * {
    Block *block = nullptr;
    std::size_t offset = 0U;
    if (has_cached_block &&
        key.x >= cached_min_x && key.x < cached_max_x &&
        key.y >= cached_min_y && key.y < cached_max_y &&
        key.z >= cached_min_z && key.z < cached_max_z) {
      block = cached_block;
      offset = static_cast<std::size_t>(
          (static_cast<std::int64_t>(key.x) - cached_min_x) +
          (static_cast<std::int64_t>(key.y) - cached_min_y) * block_size +
          (static_cast<std::int64_t>(key.z) - cached_min_z) *
              static_cast<std::int64_t>(block_plane));
    } else {
      const BlockKey block_key = ToBlockKey(key, block_size);
      auto block_it = blocks_.find(block_key);
      if (block_it == blocks_.end()) {
        if (blocks_.size() >= config_.max_runtime_blocks ||
            live_cell_count_ >= config_.max_runtime_cells) {
          return nullptr;
        }
        block_it = blocks_.emplace(block_key, Block{}).first;
        block_it->second.cells.resize(block_cell_count);
        block_it->second.occupied.assign(block_cell_count, 0U);
      }
      cached_block = &block_it->second;
      cached_min_x = static_cast<std::int64_t>(block_key.x) * block_size;
      cached_max_x = cached_min_x + block_size;
      cached_min_y = static_cast<std::int64_t>(block_key.y) * block_size;
      cached_max_y = cached_min_y + block_size;
      cached_min_z = static_cast<std::int64_t>(block_key.z) * block_size;
      cached_max_z = cached_min_z + block_size;
      has_cached_block = true;
      block = cached_block;
      offset = CellOffset(key, block_key, block_size);
    }
    if (block->occupied[offset] == 0U) {
      if (live_cell_count_ >= config_.max_runtime_cells) {
        return nullptr;
      }
      block->occupied[offset] = 1U;
      ++block->live_count;
      ++live_cell_count_;
    }
    return &block->cells[offset];
  };

  const auto apply_miss_cached = [&](const CellKey &key) -> bool {
    Cell *cell = ensure_cell_cached(key);
    if (cell == nullptr) {
      return false;
    }
    cell->log_odds = std::max(config_.min_log_odds, cell->log_odds - config_.miss_log_odds);
    cell->misses = SaturatingIncrement(cell->misses);
    return true;
  };

  const auto apply_hit_cached = [&](const CellKey &key) -> bool {
    Cell *cell = ensure_cell_cached(key);
    if (cell == nullptr) {
      return false;
    }
    cell->log_odds = std::min(config_.max_log_odds, cell->log_odds + config_.hit_log_odds);
    cell->hits = SaturatingIncrement(cell->hits);
    return true;
  };

  const auto trace_free_cells = [&](float ox, float oy, float oz,
                                    float hx, float hy, float hz,
                                    const CellKey &start_key,
                                    const CellKey &hit_key,
                                    std::size_t max_steps,
                                    auto &&visitor) -> bool {
    if (start_key == hit_key) {
      return true;
    }
    constexpr double kInf = std::numeric_limits<double>::infinity();
    const double sx = static_cast<double>(ox) / cell_size_d;
    const double sy = static_cast<double>(oy) / cell_size_d;
    const double sz = static_cast<double>(oz) / cell_size_d;
    const double rdx = static_cast<double>(hx) / cell_size_d - sx;
    const double rdy = static_cast<double>(hy) / cell_size_d - sy;
    const double rdz = static_cast<double>(hz) / cell_size_d - sz;
    const auto init_axis = [](std::int32_t start_c, std::int32_t hit_c,
                              double s_coord, double delta,
                              std::int32_t *step_out, double *t_max_out,
                              double *t_delta_out) {
      if (hit_c == start_c) {
        *step_out = 0;
        *t_max_out = kInf;
        *t_delta_out = kInf;
        return;
      }
      if (hit_c > start_c) {
        *step_out = 1;
        if (delta > 0.0) {
          *t_max_out = std::max(0.0, (static_cast<double>(start_c + 1) - s_coord) / delta);
          *t_delta_out = 1.0 / delta;
        } else {
          *t_max_out = 0.0;
          *t_delta_out = 0.0;
        }
      } else {
        *step_out = -1;
        if (delta < 0.0) {
          *t_max_out = std::max(0.0, (static_cast<double>(start_c) - s_coord) / delta);
          *t_delta_out = -1.0 / delta;
        } else {
          *t_max_out = 0.0;
          *t_delta_out = 0.0;
        }
      }
    };
    std::int32_t step_x = 0;
    std::int32_t step_y = 0;
    std::int32_t step_z = 0;
    double t_max_x = kInf;
    double t_max_y = kInf;
    double t_max_z = kInf;
    double t_delta_x = kInf;
    double t_delta_y = kInf;
    double t_delta_z = kInf;
    init_axis(start_key.x, hit_key.x, sx, rdx, &step_x, &t_max_x, &t_delta_x);
    init_axis(start_key.y, hit_key.y, sy, rdy, &step_y, &t_max_y, &t_delta_y);
    init_axis(start_key.z, hit_key.z, sz, rdz, &step_z, &t_max_z, &t_delta_z);

    CellKey current = start_key;
    for (std::size_t step = 0U; !(current == hit_key) && step < max_steps; ++step) {
      if (!visitor(current)) {
        return false;
      }
      if (current.x == hit_key.x) t_max_x = kInf;
      if (current.y == hit_key.y) t_max_y = kInf;
      if (current.z == hit_key.z) t_max_z = kInf;
      const double crossing = std::min({t_max_x, t_max_y, t_max_z});
      if (!std::isfinite(crossing)) {
        break;
      }
      const double tolerance =
          4.0 * std::numeric_limits<double>::epsilon() * std::max(1.0, std::abs(crossing));
      if (t_max_x - crossing <= tolerance) {
        current.x += step_x;
        t_max_x += t_delta_x;
      }
      if (t_max_y - crossing <= tolerance) {
        current.y += step_y;
        t_max_y += t_delta_y;
      }
      if (t_max_z - crossing <= tolerance) {
        current.z += step_z;
        t_max_z += t_delta_z;
      }
    }
    return true;
  };

  for (std::size_t ray = 0U; ray < ray_count; ++ray) {
    const float ox = single_origin_xyz != nullptr ? single_origin_xyz[0] : origins_xyz[ray * 3U];
    const float oy =
        single_origin_xyz != nullptr ? single_origin_xyz[1] : origins_xyz[ray * 3U + 1U];
    const float oz =
        single_origin_xyz != nullptr ? single_origin_xyz[2] : origins_xyz[ray * 3U + 2U];
    float hx = hits_xyz[ray * 3U];
    float hy = hits_xyz[ray * 3U + 1U];
    float hz = hits_xyz[ray * 3U + 2U];
    if (!IsFinite(ox) || !IsFinite(oy) || !IsFinite(oz) || !IsFinite(hx) || !IsFinite(hy) ||
        !IsFinite(hz)) {
      continue;
    }

    float dx = hx - ox;
    float dy = hy - oy;
    float dz = hz - oz;
    float length = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (!(length > 0.0F)) {
      continue;
    }
    if (max_range_m > 0.0F && length > max_range_m) {
      const float scale = max_range_m / length;
      hx = ox + dx * scale;
      hy = oy + dy * scale;
      hz = oz + dz * scale;
    }

    const CellKey start_key =
        single_origin_xyz != nullptr ? single_start_key : ToCellKey(ox, oy, oz, cell_size);
    const CellKey hit_key = ToCellKey(hx, hy, hz, cell_size);
    const std::uint64_t max_steps_u64 =
        static_cast<std::uint64_t>(
            std::abs(static_cast<std::int64_t>(hit_key.x) - static_cast<std::int64_t>(start_key.x))) +
        static_cast<std::uint64_t>(
            std::abs(static_cast<std::int64_t>(hit_key.y) - static_cast<std::int64_t>(start_key.y))) +
        static_cast<std::uint64_t>(
            std::abs(static_cast<std::int64_t>(hit_key.z) - static_cast<std::int64_t>(start_key.z)));
    const std::size_t max_steps = static_cast<std::size_t>(
        std::min<std::uint64_t>(max_steps_u64, std::numeric_limits<std::size_t>::max() - 1U));
    const std::uint64_t max_ray_cells = max_steps_u64 + 1U;
    const std::uint64_t available_cells = config_.max_runtime_cells - live_cell_count_;
    const std::uint64_t available_blocks = config_.max_runtime_blocks - blocks_.size();

    if (available_cells >= max_ray_cells && available_blocks >= max_ray_cells) {
      // Capacity headroom guarantees this ray cannot overflow cells or blocks.
      static_cast<void>(trace_free_cells(
          ox, oy, oz, hx, hy, hz, start_key, hit_key, max_steps,
          [&](const CellKey &free_key) -> bool {
            if (!apply_miss_cached(free_key)) {
              throw std::logic_error("block grid ray fast-path capacity invariant failed");
            }
            ++stats.free_updates;
            return true;
          }));
      if (!apply_hit_cached(hit_key)) {
        throw std::logic_error("block grid ray hit fast-path capacity invariant failed");
      }
      ++stats.hit_updates;
      ++stats.rays;
      continue;
    }

    scratch_free_keys_.clear();
    scratch_new_blocks_.clear();
    std::size_t new_cells = 0U;
    const auto register_new_cell = [&](const CellKey &key) -> bool {
      if (FindCell(key) != nullptr) {
        return true;
      }
      ++new_cells;
      const BlockKey block_key = ToBlockKey(key, block_size);
      if (blocks_.find(block_key) == blocks_.end()) {
        scratch_new_blocks_.insert(block_key);
      }
      return new_cells <= available_cells && scratch_new_blocks_.size() <= available_blocks;
    };

    bool capacity_rejected = !trace_free_cells(
        ox, oy, oz, hx, hy, hz, start_key, hit_key, max_steps,
        [&](const CellKey &free_key) -> bool {
          scratch_free_keys_.push_back(free_key);
          return register_new_cell(free_key);
        });
    if (!capacity_rejected && !register_new_cell(hit_key)) {
      capacity_rejected = true;
    }
    if (capacity_rejected) {
      stats.capacity_rejections += std::max<std::size_t>(1U, new_cells);
      ++stats.rays;
      continue;
    }

    for (const CellKey &free_key : scratch_free_keys_) {
      if (!apply_miss_cached(free_key)) {
        throw std::logic_error("block grid ray capacity preflight invariant failed");
      }
      ++stats.free_updates;
    }
    if (!apply_hit_cached(hit_key)) {
      throw std::logic_error("block grid ray hit capacity preflight invariant failed");
    }
    ++stats.hit_updates;
    ++stats.rays;
  }
  if (stats.free_updates > 0U || stats.hit_updates > 0U) {
    ++generation_;
  }
  stats.total_cells = CellCount();
  last_stats_ = stats;
  return stats;
}

std::size_t PersistentBlockGrid::ClearColumn(float x_m, float y_m) {
  if (!IsFinite(x_m) || !IsFinite(y_m)) {
    return 0U;
  }
  const float column[2] = {x_m, y_m};
  return ClearColumns(
      column,
      1U,
      -std::numeric_limits<float>::max(),
      std::numeric_limits<float>::max());
}

std::size_t PersistentBlockGrid::ClearColumns(
    const float *columns_xy,
    std::size_t column_count,
    float min_z_m,
    float max_z_m) {
  if (column_count == 0U) {
    return 0U;
  }
  if (columns_xy == nullptr || !IsFinite(min_z_m) || !IsFinite(max_z_m) ||
      min_z_m > max_z_m) {
    throw std::invalid_argument("ClearColumns arguments are invalid");
  }
  std::unordered_set<std::uint64_t> columns;
  columns.reserve(column_count);
  for (std::size_t index = 0U; index < column_count; ++index) {
    const float x_m = columns_xy[index * 2U];
    const float y_m = columns_xy[index * 2U + 1U];
    if (!IsFinite(x_m) || !IsFinite(y_m)) {
      continue;
    }
    const auto key = ToCellKey(x_m, y_m, 0.0F, config_.cell_size_m);
    columns.insert(
        (static_cast<std::uint64_t>(static_cast<std::uint32_t>(key.x)) << 32U) |
        static_cast<std::uint32_t>(key.y));
  }
  if (columns.empty()) {
    return 0U;
  }

  std::size_t cleared = 0U;
  for (auto &item : blocks_) {
    Block &block = item.second;
    for (std::size_t offset = 0U; offset < block.occupied.size(); ++offset) {
      if (block.occupied[offset] == 0U) {
        continue;
      }
      const std::int32_t local_x = static_cast<std::int32_t>(offset % config_.block_size);
      const std::int32_t local_y =
          static_cast<std::int32_t>((offset / config_.block_size) % config_.block_size);
      const std::int32_t global_x = item.first.x * config_.block_size + local_x;
      const std::int32_t global_y = item.first.y * config_.block_size + local_y;
      const std::int32_t local_z =
          static_cast<std::int32_t>(
              offset / (config_.block_size * config_.block_size));
      const std::int32_t global_z =
          item.first.z * config_.block_size + local_z;
      const float center_z =
          (static_cast<float>(global_z) + 0.5F) * config_.cell_size_m;
      const std::uint64_t column =
          (static_cast<std::uint64_t>(
               static_cast<std::uint32_t>(global_x))
           << 32U) |
          static_cast<std::uint32_t>(global_y);
      if (center_z >= min_z_m && center_z <= max_z_m &&
          columns.find(column) != columns.end()) {
        block.occupied[offset] = 0U;
        block.cells[offset] = {};
        --block.live_count;
        --live_cell_count_;
        ++cleared;
      }
    }
  }
  if (cleared > 0U) {
    PruneEmptyBlocks();
    ++generation_;
  }
  last_stats_ = {};
  last_stats_.cleared_cells = cleared;
  last_stats_.total_cells = CellCount();
  return cleared;
}

std::size_t PersistentBlockGrid::Decay(float factor) {
  if (!IsFinite(factor) || factor < 0.0F || factor > 1.0F) {
    throw std::invalid_argument("Decay factor must be in [0, 1]");
  }
  std::size_t pruned = 0U;
  bool changed = false;
  for (auto &item : blocks_) {
    Block &block = item.second;
    for (std::size_t i = 0U; i < block.occupied.size(); ++i) {
      if (block.occupied[i] == 0U) {
        continue;
      }
      const float previous = block.cells[i].log_odds;
      block.cells[i].log_odds *= factor;
      changed = changed || block.cells[i].log_odds != previous;
      if (std::fabs(block.cells[i].log_odds) < config_.prune_abs_log_odds_below) {
        block.occupied[i] = 0U;
        block.cells[i] = {};
        --block.live_count;
        --live_cell_count_;
        ++pruned;
      }
    }
  }
  if (pruned > 0U) {
    PruneEmptyBlocks();
  }
  if (changed) {
    ++generation_;
  }
  last_stats_ = {};
  last_stats_.pruned_cells = pruned;
  last_stats_.total_cells = CellCount();
  return pruned;
}

bool PersistentBlockGrid::Contains(float x_m, float y_m, float z_m) const {
  return OccupancyProbability(x_m, y_m, z_m) >= config_.occupied_threshold;
}

float PersistentBlockGrid::OccupancyProbability(float x_m, float y_m, float z_m) const {
  if (!IsFinite(x_m) || !IsFinite(y_m) || !IsFinite(z_m)) {
    return 0.5F;
  }
  const Cell *cell = FindCell(ToCellKey(x_m, y_m, z_m, config_.cell_size_m));
  return cell == nullptr ? 0.5F : ProbabilityFromLogOdds(cell->log_odds);
}

std::size_t PersistentBlockGrid::CellCount() const {
  return live_cell_count_;
}

std::uint64_t PersistentBlockGrid::Generation() const {
  return generation_;
}

BlockGridUpdateStats PersistentBlockGrid::LastStats() const {
  return last_stats_;
}

BlockGridSnapshot PersistentBlockGrid::Snapshot(const BlockGridRoi &roi) const {
  if (roi.enabled &&
      (!IsFinite(roi.min_x_m) || !IsFinite(roi.min_y_m) ||
       !IsFinite(roi.min_z_m) || !IsFinite(roi.max_x_m) ||
       !IsFinite(roi.max_y_m) || !IsFinite(roi.max_z_m) ||
       roi.min_x_m > roi.max_x_m || roi.min_y_m > roi.max_y_m ||
       roi.min_z_m > roi.max_z_m)) {
    throw std::invalid_argument("block grid snapshot ROI is invalid");
  }
  BlockGridSnapshot snapshot;
  snapshot.frame_id = frame_id_;
  snapshot.stamp_ns = stamp_ns_;
  snapshot.cell_size_m = config_.cell_size_m;
  snapshot.generation = generation_;

  struct SnapshotEntry {
    double dist2{0.0};
    std::int32_t x{0};
    std::int32_t y{0};
    std::int32_t z{0};
    float log_odds{0.0F};
    std::uint16_t hits{0U};
    std::uint16_t misses{0U};
  };

  std::vector<SnapshotEntry> entries;
  entries.reserve(roi.max_cells > 0U ? std::min(CellCount(), roi.max_cells) : CellCount());
  const double center_x = roi.enabled ? 0.5 * (roi.min_x_m + roi.max_x_m) : 0.0;
  const double center_y = roi.enabled ? 0.5 * (roi.min_y_m + roi.max_y_m) : 0.0;
  const double center_z = roi.enabled ? 0.5 * (roi.min_z_m + roi.max_z_m) : 0.0;
  const std::int32_t block_size = config_.block_size;
  const std::size_t block_size_u = static_cast<std::size_t>(block_size);
  const std::size_t block_plane = block_size_u * block_size_u;
  const float cell_size = config_.cell_size_m;

  for (const auto &item : blocks_) {
    const BlockKey &block_key = item.first;
    const Block &block = item.second;
    if (block.live_count == 0U) {
      continue;
    }
    const std::int32_t base_x = block_key.x * block_size;
    const std::int32_t base_y = block_key.y * block_size;
    const std::int32_t base_z = block_key.z * block_size;
    if (roi.enabled) {
      const float min_cx = (static_cast<float>(base_x) + 0.5F) * cell_size;
      const float max_cx = (static_cast<float>(base_x + block_size - 1) + 0.5F) * cell_size;
      const float min_cy = (static_cast<float>(base_y) + 0.5F) * cell_size;
      const float max_cy = (static_cast<float>(base_y + block_size - 1) + 0.5F) * cell_size;
      const float min_cz = (static_cast<float>(base_z) + 0.5F) * cell_size;
      const float max_cz = (static_cast<float>(base_z + block_size - 1) + 0.5F) * cell_size;
      if (max_cx < roi.min_x_m || min_cx > roi.max_x_m ||
          max_cy < roi.min_y_m || min_cy > roi.max_y_m ||
          max_cz < roi.min_z_m || min_cz > roi.max_z_m) {
        continue;
      }
    }
    for (std::int32_t lz = 0; lz < block_size; ++lz) {
      const std::int32_t gz = base_z + lz;
      const float cz = (static_cast<float>(gz) + 0.5F) * cell_size;
      if (roi.enabled && (cz < roi.min_z_m || cz > roi.max_z_m)) {
        continue;
      }
      const std::size_t z_off = static_cast<std::size_t>(lz) * block_plane;
      for (std::int32_t ly = 0; ly < block_size; ++ly) {
        const std::int32_t gy = base_y + ly;
        const float cy = (static_cast<float>(gy) + 0.5F) * cell_size;
        if (roi.enabled && (cy < roi.min_y_m || cy > roi.max_y_m)) {
          continue;
        }
        const std::size_t row_off = z_off + static_cast<std::size_t>(ly) * block_size_u;
        for (std::int32_t lx = 0; lx < block_size; ++lx) {
          const std::size_t offset = row_off + static_cast<std::size_t>(lx);
          if (block.occupied[offset] == 0U) {
            continue;
          }
          const std::int32_t gx = base_x + lx;
          const float cx = (static_cast<float>(gx) + 0.5F) * cell_size;
          if (roi.enabled && (cx < roi.min_x_m || cx > roi.max_x_m)) {
            continue;
          }
          const Cell &cell = block.cells[offset];
          double dist2 = 0.0;
          if (roi.max_cells > 0U) {
            const double dx = static_cast<double>(cx) - center_x;
            const double dy = static_cast<double>(cy) - center_y;
            const double dz = static_cast<double>(cz) - center_z;
            dist2 = dx * dx + dy * dy + dz * dz;
          }
          entries.push_back({dist2, gx, gy, gz, cell.log_odds, cell.hits, cell.misses});
        }
      }
    }
  }

  if (roi.max_cells > 0U && entries.size() > roi.max_cells) {
    std::nth_element(
        entries.begin(),
        entries.begin() + static_cast<std::ptrdiff_t>(roi.max_cells),
        entries.end(),
        [](const SnapshotEntry &lhs, const SnapshotEntry &rhs) {
          return std::tie(lhs.dist2, lhs.x, lhs.y, lhs.z) <
                 std::tie(rhs.dist2, rhs.x, rhs.y, rhs.z);
        });
    entries.resize(roi.max_cells);
  }
  std::sort(entries.begin(), entries.end(), [](const SnapshotEntry &lhs, const SnapshotEntry &rhs) {
    return std::tie(lhs.x, lhs.y, lhs.z) < std::tie(rhs.x, rhs.y, rhs.z);
  });

  const std::size_t count = entries.size();
  snapshot.ix.reserve(count);
  snapshot.iy.reserve(count);
  snapshot.iz.reserve(count);
  snapshot.center_x_m.reserve(count);
  snapshot.center_y_m.reserve(count);
  snapshot.center_z_m.reserve(count);
  snapshot.occupancy_probability.reserve(count);
  snapshot.hit_count.reserve(count);
  snapshot.miss_count.reserve(count);

  for (const SnapshotEntry &entry : entries) {
    snapshot.ix.push_back(entry.x);
    snapshot.iy.push_back(entry.y);
    snapshot.iz.push_back(entry.z);
    snapshot.center_x_m.push_back((static_cast<float>(entry.x) + 0.5F) * cell_size);
    snapshot.center_y_m.push_back((static_cast<float>(entry.y) + 0.5F) * cell_size);
    snapshot.center_z_m.push_back((static_cast<float>(entry.z) + 0.5F) * cell_size);
    snapshot.occupancy_probability.push_back(ProbabilityFromLogOdds(entry.log_odds));
    snapshot.hit_count.push_back(entry.hits);
    snapshot.miss_count.push_back(entry.misses);
  }
  return snapshot;
}

void PersistentBlockGrid::SaveBinary(const std::filesystem::path &path) const {
  if (CellCount() > config_.max_persisted_cells) {
    throw std::runtime_error("block grid cell count exceeds persisted artifact limit");
  }
  std::vector<std::uint8_t> body;
  const auto snapshot = Snapshot();
  body.reserve(frame_id_.size() + snapshot.Size() * sizeof(PersistedCell));
  body.insert(body.end(), frame_id_.begin(), frame_id_.end());
  for (std::size_t i = 0U; i < snapshot.Size(); ++i) {
    const Cell *cell = FindCell({snapshot.ix[i], snapshot.iy[i], snapshot.iz[i]});
    if (cell == nullptr) {
      continue;
    }
    PersistedCell stored;
    stored.ix = snapshot.ix[i];
    stored.iy = snapshot.iy[i];
    stored.iz = snapshot.iz[i];
    stored.log_odds = cell->log_odds;
    stored.hits = cell->hits;
    stored.misses = cell->misses;
    AppendPod(body, stored);
  }

  Header header;
  header.magic = kMagic;
  header.schema_version = kSchemaVersion;
  header.endian_marker = kEndianMarker;
  header.header_size = kHeaderSize;
  header.frame_id_size = static_cast<std::uint32_t>(frame_id_.size());
  header.cell_size_m = config_.cell_size_m;
  header.block_size = config_.block_size;
  header.hit_log_odds = config_.hit_log_odds;
  header.miss_log_odds = config_.miss_log_odds;
  header.min_log_odds = config_.min_log_odds;
  header.max_log_odds = config_.max_log_odds;
  header.occupied_threshold = config_.occupied_threshold;
  header.prune_abs_log_odds_below = config_.prune_abs_log_odds_below;
  header.generation = generation_;
  header.stamp_ns = stamp_ns_;
  header.cell_count = snapshot.Size();
  header.body_size = body.size();
  header.checksum = Fnv1a(body);

  if (!path.parent_path().empty()) {
    std::filesystem::create_directories(path.parent_path());
  }
  const auto temp = TempPathFor(path);
  try {
    {
      std::ofstream file(temp, std::ios::binary | std::ios::trunc);
      if (!file) {
        throw std::runtime_error("failed to create block grid temp file: " + temp.string());
      }
      WriteHeader(file, header);
      if (!body.empty()) {
        file.write(reinterpret_cast<const char *>(body.data()),
                   static_cast<std::streamsize>(body.size()));
      }
      file.flush();
      if (!file) {
        throw std::runtime_error("failed to write block grid temp file: " + temp.string());
      }
    }
    AtomicReplace(temp, path);
  } catch (...) {
    std::error_code cleanup_error;
    std::filesystem::remove(temp, cleanup_error);
    throw;
  }
}

PersistentBlockGrid PersistentBlockGrid::LoadBinary(const std::filesystem::path &path,
                                                    const BlockGridConfig &limits) {
  const auto file_size = std::filesystem::file_size(path);
  if (file_size < kHeaderSize) {
    throw std::runtime_error("block grid binary is smaller than its header");
  }
  std::ifstream file(path, std::ios::binary);
  if (!file) {
    throw std::runtime_error("failed to open block grid binary: " + path.string());
  }
  const Header header = ReadHeader(file);
  if (header.magic != kMagic) {
    throw std::runtime_error("block grid binary magic mismatch");
  }
  if (header.schema_version != kSchemaVersion) {
    throw std::runtime_error("unsupported block grid binary schema version");
  }
  if (header.endian_marker != kEndianMarker || header.header_size != kHeaderSize) {
    throw std::runtime_error("unsupported block grid binary layout");
  }
  if (header.cell_count > limits.max_persisted_cells) {
    throw std::runtime_error("block grid binary cell count exceeds limit");
  }
  if (header.cell_count > limits.max_runtime_cells) {
    throw std::runtime_error("block grid binary exceeds runtime cell capacity");
  }
  const std::uint64_t expected_body =
      static_cast<std::uint64_t>(header.frame_id_size) +
      header.cell_count * static_cast<std::uint64_t>(sizeof(PersistedCell));
  if (header.body_size != expected_body) {
    throw std::runtime_error("block grid binary body size does not match header fields");
  }
  if (file_size != static_cast<std::uint64_t>(header.header_size) + header.body_size) {
    throw std::runtime_error("block grid binary file size does not match header");
  }
  std::vector<std::uint8_t> body(static_cast<std::size_t>(header.body_size));
  if (!body.empty()) {
    file.read(reinterpret_cast<char *>(body.data()), static_cast<std::streamsize>(body.size()));
  }
  if (!file && !body.empty()) {
    throw std::runtime_error("block grid binary payload is truncated");
  }
  if (Fnv1a(body) != header.checksum) {
    throw std::runtime_error("block grid binary checksum mismatch");
  }

  BlockGridConfig config = limits;
  config.cell_size_m = header.cell_size_m;
  config.block_size = header.block_size;
  config.hit_log_odds = header.hit_log_odds;
  config.miss_log_odds = header.miss_log_odds;
  config.min_log_odds = header.min_log_odds;
  config.max_log_odds = header.max_log_odds;
  config.occupied_threshold = header.occupied_threshold;
  config.prune_abs_log_odds_below = header.prune_abs_log_odds_below;
  ValidateConfig(config);

  PersistentBlockGrid grid(config);
  std::size_t cursor = 0U;
  grid.frame_id_ =
      std::string(reinterpret_cast<const char *>(body.data() + cursor), header.frame_id_size);
  cursor += header.frame_id_size;
  grid.stamp_ns_ = header.stamp_ns;
  grid.generation_ = header.generation;
  for (std::uint64_t i = 0U; i < header.cell_count; ++i) {
    PersistedCell stored;
    ReadPod(body, &cursor, &stored);
    if (!IsFinite(stored.log_odds)) {
      throw std::runtime_error("block grid binary contains non-finite log odds");
    }
    auto *cell = grid.EnsureCell({stored.ix, stored.iy, stored.iz});
    if (cell == nullptr) {
      throw std::runtime_error("block grid binary exceeds runtime block capacity");
    }
    cell->log_odds = std::max(config.min_log_odds, std::min(config.max_log_odds, stored.log_odds));
    cell->hits = stored.hits;
    cell->misses = stored.misses;
  }
  if (cursor != body.size()) {
    throw std::runtime_error("block grid binary has trailing payload bytes");
  }
  grid.last_stats_.total_cells = grid.CellCount();
  return grid;
}

bool PersistentBlockGrid::ValidateBinary(const std::filesystem::path &path, std::string *error,
                                         const BlockGridConfig &limits) {
  try {
    static_cast<void>(LoadBinary(path, limits));
    if (error != nullptr) {
      error->clear();
    }
    return true;
  } catch (const std::exception &exc) {
    if (error != nullptr) {
      *error = exc.what();
    }
    return false;
  }
}

PersistentBlockGrid::CellKey PersistentBlockGrid::ToCellKey(float x_m, float y_m, float z_m,
                                                            float cell_size_m) {
  return {
      static_cast<std::int32_t>(std::floor(x_m / cell_size_m)),
      static_cast<std::int32_t>(std::floor(y_m / cell_size_m)),
      static_cast<std::int32_t>(std::floor(z_m / cell_size_m)),
  };
}

PersistentBlockGrid::BlockKey PersistentBlockGrid::ToBlockKey(const CellKey &cell_key,
                                                              std::int32_t block_size) {
  return {
      FloorDiv(cell_key.x, block_size),
      FloorDiv(cell_key.y, block_size),
      FloorDiv(cell_key.z, block_size),
  };
}

std::size_t PersistentBlockGrid::CellOffset(const CellKey &cell_key, const BlockKey &block_key,
                                            std::int32_t block_size) {
  const std::int32_t lx = cell_key.x - block_key.x * block_size;
  const std::int32_t ly = cell_key.y - block_key.y * block_size;
  const std::int32_t lz = cell_key.z - block_key.z * block_size;
  return static_cast<std::size_t>(lx + ly * block_size + lz * block_size * block_size);
}

float PersistentBlockGrid::ProbabilityFromLogOdds(float log_odds) {
  return 1.0F / (1.0F + std::exp(-log_odds));
}

PersistentBlockGrid::Block &PersistentBlockGrid::EnsureBlock(const BlockKey &key) {
  auto &block = blocks_[key];
  if (block.cells.empty()) {
    const auto count = static_cast<std::size_t>(config_.block_size) *
                       static_cast<std::size_t>(config_.block_size) *
                       static_cast<std::size_t>(config_.block_size);
    block.cells.resize(count);
    block.occupied.assign(count, 0U);
  }
  return block;
}

const PersistentBlockGrid::Cell *PersistentBlockGrid::FindCell(const CellKey &key) const {
  const BlockKey block_key = ToBlockKey(key, config_.block_size);
  const auto block_it = blocks_.find(block_key);
  if (block_it == blocks_.end()) {
    return nullptr;
  }
  const std::size_t offset = CellOffset(key, block_key, config_.block_size);
  if (block_it->second.occupied[offset] == 0U) {
    return nullptr;
  }
  return &block_it->second.cells[offset];
}

PersistentBlockGrid::Cell *PersistentBlockGrid::EnsureCell(const CellKey &key) {
  const BlockKey block_key = ToBlockKey(key, config_.block_size);
  auto block_it = blocks_.find(block_key);
  if (block_it == blocks_.end()) {
    if (blocks_.size() >= config_.max_runtime_blocks ||
        live_cell_count_ >= config_.max_runtime_cells) {
      return nullptr;
    }
    block_it = blocks_.emplace(block_key, Block{}).first;
    const auto count = static_cast<std::size_t>(config_.block_size) *
        static_cast<std::size_t>(config_.block_size) *
        static_cast<std::size_t>(config_.block_size);
    block_it->second.cells.resize(count);
    block_it->second.occupied.assign(count, 0U);
  }
  Block &block = block_it->second;
  const std::size_t offset = CellOffset(key, block_key, config_.block_size);
  if (block.occupied[offset] == 0U) {
    if (live_cell_count_ >= config_.max_runtime_cells) {
      return nullptr;
    }
    block.occupied[offset] = 1U;
    ++block.live_count;
    ++live_cell_count_;
  }
  return &block.cells[offset];
}

bool PersistentBlockGrid::ApplyMiss(const CellKey &key) {
  Cell *cell = EnsureCell(key);
  if (cell == nullptr) {
    return false;
  }
  cell->log_odds = std::max(config_.min_log_odds, cell->log_odds - config_.miss_log_odds);
  cell->misses = SaturatingIncrement(cell->misses);
  return true;
}

bool PersistentBlockGrid::ApplyHit(const CellKey &key) {
  Cell *cell = EnsureCell(key);
  if (cell == nullptr) {
    return false;
  }
  cell->log_odds = std::min(config_.max_log_odds, cell->log_odds + config_.hit_log_odds);
  cell->hits = SaturatingIncrement(cell->hits);
  return true;
}

void PersistentBlockGrid::PruneEmptyBlocks() {
  for (auto it = blocks_.begin(); it != blocks_.end();) {
    if (it->second.live_count == 0U) {
      it = blocks_.erase(it);
    } else {
      ++it;
    }
  }
}

}  // namespace lingtu::maps
