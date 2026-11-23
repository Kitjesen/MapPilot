#include "input/obstacle.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#if defined(_MSC_VER)
#include <intrin.h>
#endif

namespace lingtu::nav::endpoint {
namespace {

constexpr double kPredictionStepS = 0.25;
constexpr std::size_t kMaxPredictedClusters = 32;
constexpr double kPi = 3.14159265358979323846;
constexpr int kMaxRayWindowHalfXY = 80;
constexpr int kMaxRayWindowHalfZ = 40;
constexpr int kMaxCandGridXY = 160;
constexpr int kMaxCandGridZ = 80;
constexpr int kSafeWindowCoordLimit = 1000000;

inline unsigned countTrailingZeros32(std::uint32_t value) noexcept {
#if defined(_MSC_VER)
  unsigned long index = 0;
  _BitScanForward(&index, value);
  return static_cast<unsigned>(index);
#elif defined(__GNUC__) || defined(__clang__)
  return static_cast<unsigned>(__builtin_ctz(value));
#else
  unsigned count = 0;
  while ((value & 1U) == 0U) {
    value >>= 1U;
    ++count;
  }
  return count;
#endif
}

const std::array<std::array<double, 2>, 16> &supportDirections() {
  static const auto kDirs = []() {
    std::array<std::array<double, 2>, 16> dirs{};
    for (std::size_t k = 0; k < dirs.size(); ++k) {
      const double angle = static_cast<double>(k) * (kPi / 8.0);
      dirs[k] = {std::cos(angle), std::sin(angle)};
    }
    return dirs;
  }();
  return kDirs;
}

double positiveOr(double value, double fallback) {
  return std::isfinite(value) && value > 0.0 ? value : fallback;
}

bool sameFrame(double a, double b) {
  return std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= 1e-9;
}

}  // namespace

std::size_t appendPredictedObstacleCloud(std::vector<float> &out,
                                         const std::vector<float> &predicted_xyzh,
                                         std::size_t max_prediction_points) {
  const std::size_t prediction_points =
      std::min(max_prediction_points, predicted_xyzh.size() / 4U);
  out.reserve(out.size() + prediction_points * 4U);
  std::size_t appended = 0U;
  for (std::size_t index = 0U; index < prediction_points; ++index) {
    const std::size_t base = index * 4U;
    if (!std::isfinite(predicted_xyzh[base]) ||
        !std::isfinite(predicted_xyzh[base + 1U]) ||
        !std::isfinite(predicted_xyzh[base + 2U]) ||
        !std::isfinite(predicted_xyzh[base + 3U])) {
      continue;
    }
    out.insert(out.end(), predicted_xyzh.begin() + static_cast<std::ptrdiff_t>(base),
               predicted_xyzh.begin() + static_cast<std::ptrdiff_t>(base + 4U));
    ++appended;
  }
  return appended;
}

std::size_t MotionLayer::VoxelKeyHash::operator()(const VoxelKey &key) const noexcept {
  std::size_t h = 1469598103934665603ull;
  auto mix = [&](int value) {
    h ^= static_cast<std::size_t>(value) + 0x9e3779b97f4a7c15ull + (h << 6) + (h >> 2);
  };
  mix(key.x);
  mix(key.y);
  mix(key.z);
  return h;
}

MotionLayer::MotionLayer(MotionLayerConfig config) {
  configure(config);
}

void MotionLayer::configure(MotionLayerConfig config) {
  config.voxel_size_m = positiveOr(config.voxel_size_m, 0.08);
  config.decay_s = std::max(0.0, config.decay_s);
  config.inflation_radius_m = std::max(0.0, config.inflation_radius_m);
  config.ray_clear_max_range_m = std::max(0.0, config.ray_clear_max_range_m);
  config.ray_clearing_interval_s = std::max(0.0, config.ray_clearing_interval_s);
  config.max_clearing_rays = std::max<std::size_t>(1, config.max_clearing_rays);
  config.min_hits = std::max(1, config.min_hits);
  config.static_min_frames = std::max<std::uint32_t>(1, config.static_min_frames);
  config.free_min_frames = std::max<std::uint32_t>(1, config.free_min_frames);
  config.static_free_min_frames = std::max(config.free_min_frames, config.static_free_min_frames);
  config.dynamic_min_cells = std::max<std::size_t>(1, config.dynamic_min_cells);
  config.dynamic_free_min_frames = std::max<std::uint32_t>(1, config.dynamic_free_min_frames);
  config.dynamic_min_speed_mps = std::max(0.0, config.dynamic_min_speed_mps);
  config.dynamic_max_speed_mps =
      std::max(config.dynamic_min_speed_mps, config.dynamic_max_speed_mps);
  config.dynamic_max_z_speed_mps = std::max(0.0, config.dynamic_max_z_speed_mps);
  config.dynamic_min_dir_cos = std::clamp(config.dynamic_min_dir_cos, -1.0, 1.0);
  config.dynamic_min_height_m = std::max(0.0, config.dynamic_min_height_m);
  config.dynamic_max_height_m = std::max(config.dynamic_min_height_m, config.dynamic_max_height_m);
  config.dynamic_confirm_frames = std::max<std::uint32_t>(2, config.dynamic_confirm_frames);
  config.dynamic_track_ttl_s = std::max(0.0, config.dynamic_track_ttl_s);
  config.dynamic_match_distance_m = positiveOr(config.dynamic_match_distance_m, 0.75);
  config_ = config;

  // Precompute 2D inflation disk offsets once so snapshot() runs zero std::hypot calls.
  inflation_offsets_.clear();
  inflation_steps_ =
      static_cast<int>(std::ceil(config_.inflation_radius_m / config_.voxel_size_m));
  if (inflation_steps_ > 0) {
    for (int ix = -inflation_steps_; ix <= inflation_steps_; ++ix) {
      for (int iy = -inflation_steps_; iy <= inflation_steps_; ++iy) {
        const double dx_m = static_cast<double>(ix) * config_.voxel_size_m;
        const double dy_m = static_cast<double>(iy) * config_.voxel_size_m;
        if (std::hypot(dx_m, dy_m) <= config_.inflation_radius_m + 1e-9) {
          inflation_offsets_.push_back({ix, iy, dx_m, dy_m});
        }
      }
    }
  }
  refreshStats();
}

MotionLayer::VoxelKey MotionLayer::makeKey(float x, float y, float z) const {
  return makeKeyForSize(x, y, z, config_.voxel_size_m);
}

MotionLayer::VoxelKey MotionLayer::makeKeyForSize(float x, float y, float z,
                                                  double voxel_size_m) const {
  return {
      static_cast<int>(std::floor(static_cast<double>(x) / voxel_size_m)),
      static_cast<int>(std::floor(static_cast<double>(y) / voxel_size_m)),
      static_cast<int>(std::floor(static_cast<double>(z) / voxel_size_m)),
  };
}

bool MotionLayer::isObstacle(CellState state) {
  return state == CellState::Occupied || state == CellState::Static;
}

bool MotionLayer::hasRigidShift(const SupportProfile &start, const SupportProfile &end,
                                double voxel_size_m) {
  const double dx = end.cx - start.cx;
  const double dy = end.cy - start.cy;
  const double disp = std::hypot(dx, dy);
  if (!std::isfinite(disp) || disp <= 1e-6) {
    return false;
  }
  const int raw = static_cast<int>(std::lround(std::atan2(dy, dx) / (kPi / 8.0)));
  const std::size_t dir = static_cast<std::size_t>(((raw % 16) + 16) % 16);
  const std::size_t opp = (dir + 8U) % 16U;
  const auto &dirs = supportDirections();
  const double ek_disp = dx * dirs[dir][0] + dy * dirs[dir][1];
  if (!std::isfinite(ek_disp) || ek_disp <= 1e-6) {
    return false;
  }
  const double dmax = end.max_proj[dir] - start.max_proj[dir];
  const double dmin = start.max_proj[opp] - end.max_proj[opp];
  const double span_delta = std::abs(dmax - dmin);
  // Rigid translation advances both leading and trailing boundaries with bounded
  // span change; occlusion-edge wall growth/shrinkage pins one edge.
  constexpr double kMinBoundaryAdvanceRatio = 0.45;
  constexpr double kMaxSpanChangeRatio = 0.75;
  return std::min(dmin, dmax) >= kMinBoundaryAdvanceRatio * ek_disp &&
         span_delta <= kMaxSpanChangeRatio * ek_disp + voxel_size_m;
}

bool MotionLayer::isStale(const Cell &cell, double now_s) const {
  if (config_.decay_s <= 0.0) {
    return false;
  }
  const double age_source = cell.state == CellState::Free || cell.state == CellState::Cleared
                                ? cell.last_free_s
                                : cell.last_hit_s;
  return age_source >= 0.0 && now_s - age_source > config_.decay_s;
}

void MotionLayer::markHit(const VoxelKey &key, const Cell &sample, double stamp_s) {
  Cell *existing = hit_cells_.find(key);
  if (existing == nullptr) {
    Cell fresh{};
    FreeCell prior{};
    if (free_cells_.takeIfPresent(key, prior)) {
      fresh.last_free_s = prior.last_free_s;
      fresh.free_frames = prior.free_frames;
      fresh.free_observations = prior.free_frames;
      fresh.state = CellState::Free;
    }
    existing = hit_cells_.emplace(key, fresh).first;
  }
  Cell &cell = *existing;
  const bool new_hit_frame = !sameFrame(cell.last_hit_s, stamp_s);
  if (new_hit_frame && cell.free_observations > 0U && !isObstacle(cell.state)) {
    cell.entered_free_space_s = stamp_s;
  }
  if (cell.hits <= 0 || sample.height > cell.height || cell.state == CellState::Free ||
      cell.state == CellState::Cleared) {
    cell.x = sample.x;
    cell.y = sample.y;
    cell.z = sample.z;
    cell.height = sample.height;
  }
  cell.last_hit_s = stamp_s;
  cell.dynamic_height = sample.dynamic_height;
  cell.last_update_s = stamp_s;
  cell.hits = std::min(cell.hits + 1, 1000000);
  if (new_hit_frame) {
    cell.hit_frames = std::min<std::uint32_t>(cell.hit_frames + 1, 1000000);
  }
  cell.free_frames = 0;
  cell.state =
      cell.hit_frames >= config_.static_min_frames ? CellState::Static : CellState::Occupied;
}

void MotionLayer::markFree(const VoxelKey &key, double stamp_s) {
  Cell *existing = hit_cells_.find(key);
  if (existing == nullptr) {
    free_cells_.markFree(key, stamp_s);
    return;
  }
  Cell &cell = *existing;
  const bool had_obstacle = isObstacle(cell.state);
  if (!sameFrame(cell.last_free_s, stamp_s)) {
    cell.free_frames = std::min<std::uint32_t>(cell.free_frames + 1, 1000000);
    cell.free_observations = std::min<std::uint32_t>(cell.free_observations + 1, 1000000);
  }
  cell.last_free_s = stamp_s;
  cell.last_update_s = stamp_s;
  if (cell.hits <= 0) {
    cell.state = CellState::Free;
    return;
  }
  if (sameFrame(cell.last_hit_s, stamp_s)) {
    return;
  }
  const std::uint32_t required_free =
      cell.state == CellState::Static ? config_.static_free_min_frames : config_.free_min_frames;
  if (cell.free_frames >= required_free && cell.last_free_s >= cell.last_hit_s) {
    cell.state = CellState::Cleared;
    if (had_obstacle) {
      ++stats_.ray_cleared_cells;
    }
  }
}

bool MotionLayer::hasNeighborHit(const VoxelKey &key) const {
  for (int dx = -1; dx <= 1; ++dx) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dz = -1; dz <= 1; ++dz) {
        if (current_hit_keys_.contains({key.x + dx, key.y + dy, key.z + dz})) {
          return true;
        }
      }
    }
  }
  return false;
}

void MotionLayer::update(const std::vector<float> &xyzh, double stamp_s) {
  const std::size_t count = xyzh.size() / 4;
  current_hit_keys_.clear();
  current_hit_keys_.reserve(count);
  current_dynamic_keys_.clear();
  current_stamp_s_ = stamp_s;
  hit_cells_.reserve(hit_cells_.size() + count);
  for (std::size_t i = 0; i < count; ++i) {
    const std::size_t base = i * 4;
    Cell sample{
        xyzh[base + 0],
        xyzh[base + 1],
        xyzh[base + 2],
        xyzh[base + 3],
        stamp_s,
        -1.0,
        stamp_s,
        1,
        1,
        0,
        CellState::Occupied,
    };
    sample.dynamic_height = sample.height;
    if (!std::isfinite(sample.x) || !std::isfinite(sample.y) || !std::isfinite(sample.z) ||
        !std::isfinite(sample.height)) {
      continue;
    }
    const auto key = makeKey(sample.x, sample.y, sample.z);
    current_hit_keys_.insert(key);
    markHit(key, sample, stamp_s);
  }
  prune(stamp_s);
}

void MotionLayer::updateFromScan(const SensorOrigin &origin, const std::vector<float> &xyzh,
                                 double stamp_s, const std::vector<float> *dynamic_heights) {
  if (origin.valid && std::isfinite(origin.x) && std::isfinite(origin.y) &&
      std::isfinite(origin.z)) {
    last_sensor_origin_ = origin;
  }
  const std::size_t count = xyzh.size() / 4;
  current_hit_keys_.clear();
  current_hit_keys_.reserve(count);
  current_dynamic_keys_.clear();
  current_stamp_s_ = stamp_s;
  if (count == 0) {
    prune(stamp_s);
    return;
  }

  hit_cells_.reserve(hit_cells_.size() + count);
  for (std::size_t i = 0; i < count; ++i) {
    const std::size_t base = i * 4;
    const float x = xyzh[base + 0];
    const float y = xyzh[base + 1];
    const float z = xyzh[base + 2];
    const float height = xyzh[base + 3];
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(height)) {
      continue;
    }
    const auto key = makeKey(x, y, z);
    current_hit_keys_.insert(key);
    Cell sample{x, y, z, height, stamp_s, -1.0, stamp_s, 1, 1, 0, CellState::Occupied};
    sample.dynamic_height = dynamic_heights ? (*dynamic_heights)[i] : height;
    markHit(key, sample, stamp_s);
  }

  const std::size_t ray_stride =
      count > config_.max_clearing_rays
          ? static_cast<std::size_t>(std::ceil(static_cast<double>(count) /
                                               static_cast<double>(config_.max_clearing_rays)))
          : 1;
  const bool run_clearing = config_.ray_clearing_enabled && origin.valid &&
                            (last_ray_clearing_s_ < 0.0 ||
                             stamp_s - last_ray_clearing_s_ + 1e-6 >=
                                 config_.ray_clearing_interval_s);
  if (run_clearing) {
    free_keys_scratch_.clear();
    const double voxel_size = config_.voxel_size_m;
    const double max_range = config_.ray_clear_max_range_m;
    const double step = std::max(voxel_size * 0.75, 0.04);

    // Determine a tight bounded 3D window around origin for O(1) hit-dilation and
    // free-voxel deduplication; any ray voxel outside falls back to flat lookup.
    bool use_window = max_range > 0.0 && std::isfinite(origin.x) && std::isfinite(origin.y) &&
                      std::isfinite(origin.z);
    VoxelKey origin_key{};
    int win_x0 = 0, win_x1 = -1;
    int win_y0 = 0, win_y1 = -1;
    int win_z0 = 0, win_z1 = -1;
    if (use_window) {
      origin_key = makeKey(static_cast<float>(origin.x), static_cast<float>(origin.y),
                           static_cast<float>(origin.z));
      if (std::abs(origin_key.x) > kSafeWindowCoordLimit ||
          std::abs(origin_key.y) > kSafeWindowCoordLimit ||
          std::abs(origin_key.z) > kSafeWindowCoordLimit) {
        use_window = false;
      }
    }
    if (use_window) {
      const int cap_xy = static_cast<int>(
          std::min<double>(static_cast<double>(kMaxRayWindowHalfXY),
                           std::ceil(max_range / voxel_size) + 2.0));
      const int cap_z = std::min(cap_xy, kMaxRayWindowHalfZ);
      const int min_allowed_x = origin_key.x - cap_xy;
      const int max_allowed_x = origin_key.x + cap_xy;
      const int min_allowed_y = origin_key.y - cap_xy;
      const int max_allowed_y = origin_key.y + cap_xy;
      const int min_allowed_z = origin_key.z - cap_z;
      const int max_allowed_z = origin_key.z + cap_z;
      int min_rx = origin_key.x, max_rx = origin_key.x;
      int min_ry = origin_key.y, max_ry = origin_key.y;
      int min_rz = origin_key.z, max_rz = origin_key.z;
      for (std::size_t i = 0; i < count; i += ray_stride) {
        const std::size_t base = i * 4;
        const float ex = xyzh[base + 0];
        const float ey = xyzh[base + 1];
        const float ez = xyzh[base + 2];
        const float eh = xyzh[base + 3];
        if (!std::isfinite(ex) || !std::isfinite(ey) || !std::isfinite(ez) || !std::isfinite(eh)) {
          continue;
        }
        const double dx = static_cast<double>(ex) - origin.x;
        const double dy = static_cast<double>(ey) - origin.y;
        const double dz = static_cast<double>(ez) - origin.z;
        const double range = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (!std::isfinite(range) || range <= voxel_size) {
          continue;
        }
        const double clear_range = std::min(max_range, range - voxel_size);
        if (clear_range <= 0.0) {
          continue;
        }
        const double scale = clear_range / range;
        const VoxelKey far_key = makeKey(static_cast<float>(origin.x + dx * scale),
                                         static_cast<float>(origin.y + dy * scale),
                                         static_cast<float>(origin.z + dz * scale));
        min_rx = std::min(min_rx, std::clamp(far_key.x, min_allowed_x, max_allowed_x));
        max_rx = std::max(max_rx, std::clamp(far_key.x, min_allowed_x, max_allowed_x));
        min_ry = std::min(min_ry, std::clamp(far_key.y, min_allowed_y, max_allowed_y));
        max_ry = std::max(max_ry, std::clamp(far_key.y, min_allowed_y, max_allowed_y));
        min_rz = std::min(min_rz, std::clamp(far_key.z, min_allowed_z, max_allowed_z));
        max_rz = std::max(max_rz, std::clamp(far_key.z, min_allowed_z, max_allowed_z));
      }
      win_x0 = std::max(min_rx - 1, min_allowed_x);
      win_x1 = std::min(max_rx + 1, max_allowed_x);
      win_y0 = std::max(min_ry - 1, min_allowed_y);
      win_y1 = std::min(max_ry + 1, max_allowed_y);
      win_z0 = std::max(min_rz - 1, min_allowed_z);
      win_z1 = std::min(max_rz + 1, max_allowed_z);

      hit_dilated_grid_.reset(win_x0, win_x1, win_y0, win_y1, win_z0, win_z1);
      free_seen_grid_.reset(win_x0, win_x1, win_y0, win_y1, win_z0, win_z1);

      // Pre-dilate every current hit by +-1 voxel into the bounded bitgrid so each
      // ray-free voxel checks a single bit instead of 27 hash lookups.
      const auto stampHit = [&](const VoxelKey &hk) {
        const std::int64_t dx0 = std::max<std::int64_t>(win_x0, static_cast<std::int64_t>(hk.x) - 1);
        const std::int64_t dx1 = std::min<std::int64_t>(win_x1, static_cast<std::int64_t>(hk.x) + 1);
        if (dx0 > dx1) return;
        const std::int64_t dy0 = std::max<std::int64_t>(win_y0, static_cast<std::int64_t>(hk.y) - 1);
        const std::int64_t dy1 = std::min<std::int64_t>(win_y1, static_cast<std::int64_t>(hk.y) + 1);
        if (dy0 > dy1) return;
        const std::int64_t dz0 = std::max<std::int64_t>(win_z0, static_cast<std::int64_t>(hk.z) - 1);
        const std::int64_t dz1 = std::min<std::int64_t>(win_z1, static_cast<std::int64_t>(hk.z) + 1);
        if (dz0 > dz1) return;
        const std::size_t bx0 = static_cast<std::size_t>(dx0 - win_x0);
        const std::size_t bx1_end = static_cast<std::size_t>(dx1 - win_x0) + 1U;
        for (int z = static_cast<int>(dz0); z <= static_cast<int>(dz1); ++z) {
          const std::size_t z_off =
              static_cast<std::size_t>(z - win_z0) * hit_dilated_grid_.stride_z;
          for (int y = static_cast<int>(dy0); y <= static_cast<int>(dy1); ++y) {
            const std::size_t row =
                z_off + static_cast<std::size_t>(y - win_y0) * hit_dilated_grid_.stride_y;
            hit_dilated_grid_.setRange(row + bx0, row + bx1_end);
          }
        }
      };
      for (const std::uint64_t packed : current_hit_keys_.packedKeys()) {
        stampHit(unpackKey(packed));
      }
      for (const VoxelKey &overflow_key : current_hit_keys_.overflow()) {
        stampHit(overflow_key);
      }
    }

    for (std::size_t i = 0; i < count; i += ray_stride) {
      const std::size_t base = i * 4;
      const float ex = xyzh[base + 0];
      const float ey = xyzh[base + 1];
      const float ez = xyzh[base + 2];
      const float eh = xyzh[base + 3];
      if (!std::isfinite(ex) || !std::isfinite(ey) || !std::isfinite(ez) || !std::isfinite(eh)) {
        continue;
      }
      ++stats_.raycast_rays;
      if (max_range <= 0.0) {
        continue;
      }
      const double dx = static_cast<double>(ex) - origin.x;
      const double dy = static_cast<double>(ey) - origin.y;
      const double dz = static_cast<double>(ez) - origin.z;
      const double range = std::sqrt(dx * dx + dy * dy + dz * dz);
      if (!std::isfinite(range) || range <= voxel_size) {
        continue;
      }
      const double clear_range = std::min(max_range, range - voxel_size);
      if (clear_range <= 0.0) {
        continue;
      }
      const double inv_range = 1.0 / range;
      const double ux = dx * inv_range;
      const double uy = dy * inv_range;
      const double uz = dz * inv_range;
      for (double r = voxel_size; r < clear_range; r += step) {
        const float x = static_cast<float>(origin.x + ux * r);
        const float y = static_cast<float>(origin.y + uy * r);
        const float z = static_cast<float>(origin.z + uz * r);
        const VoxelKey key = makeKey(x, y, z);
        if (use_window && free_seen_grid_.contains(key.x, key.y, key.z)) {
          const std::size_t bit = free_seen_grid_.bitIndex(key.x, key.y, key.z);
          if (!free_seen_grid_.testAndSet(bit)) {
            ++stats_.raycast_voxels;
            // Grazing rays must not clear the quantization/noise band of this scan's surface.
            if (!hit_dilated_grid_.test(bit)) {
              markFree(key, stamp_s);
            }
          }
        } else {
          free_keys_scratch_.push_back(key);
        }
      }
    }

    if (!free_keys_scratch_.empty()) {
      std::sort(free_keys_scratch_.begin(), free_keys_scratch_.end(),
                [](const VoxelKey &a, const VoxelKey &b) {
                  if (a.x != b.x) return a.x < b.x;
                  if (a.y != b.y) return a.y < b.y;
                  return a.z < b.z;
                });
      free_keys_scratch_.erase(
          std::unique(free_keys_scratch_.begin(), free_keys_scratch_.end()),
          free_keys_scratch_.end());
      stats_.raycast_voxels += free_keys_scratch_.size();
      for (const auto &key : free_keys_scratch_) {
        if (hasNeighborHit(key)) {
          continue;
        }
        markFree(key, stamp_s);
      }
    }
    last_ray_clearing_s_ = stamp_s;
  }

  prune(stamp_s);
}

void MotionLayer::prune(double now_s) {
  constexpr double kPruneIntervalS = 0.05;
  if (last_prune_s_ >= 0.0 && now_s >= last_prune_s_ && now_s - last_prune_s_ < kPruneIntervalS) {
    return;
  }
  last_prune_s_ = now_s;
  ++stats_.prune_passes;
  if (config_.decay_s <= 0.0) {
    refreshStats();
    return;
  }
  hit_cells_.eraseIf([&](const Cell &cell) { return isStale(cell, now_s); });
  free_cells_.prune(now_s, config_.decay_s);
  refreshStats();
}

std::vector<float> MotionLayer::snapshot(std::size_t max_points, double now_s) {
  std::vector<float> out;
  snapshot(out, max_points, now_s);
  return out;
}

void MotionLayer::snapshot(std::vector<float> &out, std::size_t max_points, double now_s) {
  prune(now_s);
  out.clear();
  if (hit_cells_.empty()) {
    return;
  }
  const double origin_x = last_sensor_origin_.valid ? last_sensor_origin_.x : 0.0;
  const double origin_y = last_sensor_origin_.valid ? last_sensor_origin_.y : 0.0;
  const double origin_z = last_sensor_origin_.valid ? last_sensor_origin_.z : 0.0;
  const auto point_distance_sq = [origin_x, origin_y, origin_z](float px, float py, float pz) {
    const double dx = static_cast<double>(px) - origin_x;
    const double dy = static_cast<double>(py) - origin_y;
    const double dz = static_cast<double>(pz) - origin_z;
    return dx * dx + dy * dy + dz * dz;
  };
  if (inflation_steps_ == 0) {
    auto &obstacles = obstacle_scratch_;
    obstacles.clear();
    obstacles.reserve(stats_.obstacle_cells);
    for (const auto &entry : hit_cells_.entries()) {
      const Cell &cell = entry.value;
      if (isObstacle(cell.state) && cell.hits >= config_.min_hits) {
        obstacles.push_back({&cell, 0.0});
      }
    }
    for (const auto &entry : hit_cells_.overflow()) {
      const Cell &cell = entry.second;
      if (isObstacle(cell.state) && cell.hits >= config_.min_hits) {
        obstacles.push_back({&cell, 0.0});
      }
    }
    if (obstacles.empty()) {
      return;
    }
    if (max_points == 0 || obstacles.size() <= max_points) {
      out.reserve(obstacles.size() * 4);
      for (const auto &obstacle : obstacles) {
        const Cell *cell = obstacle.cell;
        out.push_back(cell->x);
        out.push_back(cell->y);
        out.push_back(cell->z);
        out.push_back(cell->height);
      }
      return;
    }

    // Each cell's distance is constant during this snapshot; avoid recomputing it per comparison.
    for (auto &obstacle : obstacles) {
      const Cell *cell = obstacle.cell;
      obstacle.distance_squared = point_distance_sq(cell->x, cell->y, cell->z);
    }
    std::partial_sort(obstacles.begin(),
                      obstacles.begin() + static_cast<std::ptrdiff_t>(max_points), obstacles.end(),
                      [](const RankedObstacle &lhs, const RankedObstacle &rhs) {
                        return lhs.distance_squared < rhs.distance_squared;
                      });
    out.reserve(max_points * 4);
    for (std::size_t i = 0; i < max_points; ++i) {
      const Cell &cell = *obstacles[i].cell;
      out.push_back(cell.x);
      out.push_back(cell.y);
      out.push_back(cell.z);
      out.push_back(cell.height);
    }
    return;
  }

  auto &output_cells = output_cells_scratch_;
  output_cells.clear();
  output_cells.reserve(hit_cells_.size());
  const auto inflateCell = [&](const Cell &cell) {
    if (!isObstacle(cell.state) || cell.hits < config_.min_hits) {
      return;
    }
    const auto base_key = makeKey(cell.x, cell.y, cell.z);
    const double base_x = static_cast<double>(cell.x);
    const double base_y = static_cast<double>(cell.y);
    for (const auto &off : inflation_offsets_) {
      const VoxelKey key{base_key.x + off.ix, base_key.y + off.iy, base_key.z};
      const OutputPoint inflated{static_cast<float>(base_x + off.dx_m),
                                 static_cast<float>(base_y + off.dy_m), cell.z, cell.height};
      auto [slot_ptr, inserted] = output_cells.emplace(key, inflated);
      if (!inserted && inflated.height > slot_ptr->height) {
        *slot_ptr = inflated;
      }
    }
  };
  for (const auto &entry : hit_cells_.entries()) {
    inflateCell(entry.value);
  }
  for (const auto &entry : hit_cells_.overflow()) {
    inflateCell(entry.second);
  }
  if (output_cells.empty()) {
    return;
  }
  if (max_points > 0 && output_cells.size() > max_points) {
    auto &reduced = reduced_cells_scratch_;
    reduced.clear();
    const double initial_ratio =
        std::cbrt(static_cast<double>(output_cells.size()) / static_cast<double>(max_points));
    double coarse_size = config_.voxel_size_m * std::max(1.0, initial_ratio);
    const auto insertReduced = [&](const OutputPoint &pt) {
      const VoxelKey key = makeKeyForSize(pt.x, pt.y, pt.z, coarse_size);
      auto [slot_ptr, inserted] = reduced.emplace(key, pt);
      if (!inserted) {
        const double candidate_distance = point_distance_sq(pt.x, pt.y, pt.z);
        const double retained_distance =
            point_distance_sq(slot_ptr->x, slot_ptr->y, slot_ptr->z);
        if (candidate_distance < retained_distance ||
            (candidate_distance == retained_distance && pt.height > slot_ptr->height)) {
          *slot_ptr = pt;
        }
      }
    };
    for (int attempt = 0; attempt < 8; ++attempt) {
      reduced.clear();
      reduced.reserve(std::min(output_cells.size(), max_points * 2));
      for (const auto &entry : output_cells.entries()) {
        insertReduced(entry.value);
      }
      for (const auto &entry : output_cells.overflow()) {
        insertReduced(entry.second);
      }
      if (reduced.size() <= max_points) {
        output_cells.swap(reduced);
        break;
      }
      coarse_size *= 1.25;
    }
  }
  const std::size_t keep =
      max_points == 0 ? output_cells.size() : std::min(max_points, output_cells.size());
  if (max_points > 0 && output_cells.size() > max_points) {
    auto &ranked = output_rank_scratch_;
    ranked.clear();
    ranked.reserve(output_cells.size());
    for (const auto &entry : output_cells.entries()) {
      const OutputPoint &pt = entry.value;
      ranked.push_back({&pt, point_distance_sq(pt.x, pt.y, pt.z)});
    }
    for (const auto &entry : output_cells.overflow()) {
      const OutputPoint &pt = entry.second;
      ranked.push_back({&pt, point_distance_sq(pt.x, pt.y, pt.z)});
    }
    std::partial_sort(ranked.begin(),
                      ranked.begin() + static_cast<std::ptrdiff_t>(keep), ranked.end(),
                      [](const RankedOutput &lhs, const RankedOutput &rhs) {
                        return lhs.distance_squared < rhs.distance_squared;
                      });
    out.reserve(keep * 4);
    for (std::size_t i = 0; i < keep; ++i) {
      const OutputPoint &pt = *ranked[i].point;
      out.push_back(pt.x);
      out.push_back(pt.y);
      out.push_back(pt.z);
      out.push_back(pt.height);
    }
    return;
  }
  out.reserve(keep * 4);
  std::size_t added = 0;
  for (const auto &entry : output_cells.entries()) {
    if (max_points > 0 && added >= keep) {
      return;
    }
    const OutputPoint &pt = entry.value;
    out.push_back(pt.x);
    out.push_back(pt.y);
    out.push_back(pt.z);
    out.push_back(pt.height);
    ++added;
  }
  for (const auto &entry : output_cells.overflow()) {
    if (max_points > 0 && added >= keep) {
      return;
    }
    const OutputPoint &pt = entry.second;
    out.push_back(pt.x);
    out.push_back(pt.y);
    out.push_back(pt.z);
    out.push_back(pt.height);
    ++added;
  }
}

std::vector<float> MotionLayer::snapshotPredictedDynamic(std::size_t max_points, double now_s) {
  std::vector<float> predicted;
  snapshotPredictedDynamic(predicted, max_points, now_s);
  return predicted;
}

std::vector<nav_kernel::PredictedObstacle> MotionLayer::predictedVolumes(double now_s) {
  std::vector<nav_kernel::PredictedObstacle> result;
  for (const auto &cluster : dynamicClusters(kMaxPredictedClusters, now_s)) {
    const double speed = std::hypot(cluster.vx, cluster.vy);
    if (!std::isfinite(speed) || speed < config_.dynamic_min_speed_mps ||
        speed > config_.dynamic_max_speed_mps) continue;
    const double dz = cluster.vz * kDynamicPredictionHorizonS;
    const double half_voxel = config_.voxel_size_m * 0.5;
    result.push_back({{cluster.x, cluster.y, cluster.z},
                      {cluster.x + cluster.vx * kDynamicPredictionHorizonS,
                       cluster.y + cluster.vy * kDynamicPredictionHorizonS, cluster.z + dz},
                      cluster.radius_xy + half_voxel,
                      cluster.min_z + std::min(0.0, dz) - half_voxel,
                      cluster.max_z + std::max(0.0, dz) + half_voxel});
  }
  stats_.prediction_clusters = result.size();
  stats_.prediction_horizon_s = kDynamicPredictionHorizonS;
  return result;
}

void MotionLayer::snapshotPredictedDynamic(std::vector<float> &predicted, std::size_t max_points,
                                           double now_s) {
  predicted.clear();
  const std::size_t prediction_budget = max_points == 0
                                            ? kMaxDynamicPredictionPoints
                                            : std::min(kMaxDynamicPredictionPoints, max_points);
  if (prediction_budget == 0) {
    stats_.predicted_points = 0;
    stats_.prediction_clusters = 0;
    stats_.prediction_horizon_s = kDynamicPredictionHorizonS;
    return;
  }

  const auto clusters = dynamicClusters(kMaxPredictedClusters, now_s);
  predicted.reserve(std::min(prediction_budget, clusters.size() * 20) * 4);
  std::size_t added = 0;
  std::size_t predicted_clusters = 0;
  bool budget_full = false;
  for (const auto &cluster : clusters) {
    const double speed = std::hypot(cluster.vx, cluster.vy);
    if (!std::isfinite(speed) || speed < config_.dynamic_min_speed_mps ||
        !std::isfinite(cluster.radius_xy) || cluster.radius_xy < 0.0 ||
        !std::isfinite(cluster.height) || cluster.height < config_.dynamic_min_height_m ||
        cluster.height > config_.dynamic_max_height_m) {
      continue;
    }
    for (double dt = kPredictionStepS; dt <= kDynamicPredictionHorizonS + 1e-9;
         dt += kPredictionStepS) {
      const float x = static_cast<float>(cluster.x + cluster.vx * dt);
      const float y = static_cast<float>(cluster.y + cluster.vy * dt);
      const float z = static_cast<float>(cluster.z + cluster.vz * dt);
      const float extent = static_cast<float>(cluster.radius_xy);
      const float points[5][2] = {
          {x, y}, {x + extent, y}, {x - extent, y}, {x, y + extent}, {x, y - extent},
      };
      bool cluster_added = false;
      for (const auto &point : points) {
        if (added >= prediction_budget) {
          budget_full = true;
          break;
        }
        predicted.push_back(point[0]);
        predicted.push_back(point[1]);
        predicted.push_back(z);
        predicted.push_back(cluster.height);
        ++added;
        cluster_added = true;
      }
      if (cluster_added && dt == kPredictionStepS) {
        ++predicted_clusters;
      }
      if (budget_full) {
        break;
      }
    }
    if (budget_full) {
      break;
    }
  }
  stats_.predicted_points = added;
  stats_.prediction_clusters = predicted_clusters;
  stats_.prediction_horizon_s = kDynamicPredictionHorizonS;
}

std::vector<float> MotionLayer::snapshotDynamic(std::size_t max_points, double now_s) {
  prune(now_s);
  dynamicClusters(0, now_s);
  std::vector<float> out;
  if (current_dynamic_keys_.empty()) {
    return out;
  }
  const std::size_t keep = max_points == 0 ? current_dynamic_keys_.size()
                                           : std::min(max_points, current_dynamic_keys_.size());
  out.reserve(keep * 4);
  std::size_t added = 0;
  for (const std::uint64_t packed : current_dynamic_keys_.packedKeys()) {
    if (max_points > 0 && added >= keep) {
      return out;
    }
    const Cell *cell = hit_cells_.findPacked(packed);
    if (cell == nullptr) {
      continue;
    }
    out.push_back(cell->x);
    out.push_back(cell->y);
    out.push_back(cell->z);
    out.push_back(cell->height);
    ++added;
  }
  for (const auto &key : current_dynamic_keys_.overflow()) {
    if (max_points > 0 && added >= keep) {
      return out;
    }
    const Cell *cell = hit_cells_.find(key);
    if (cell == nullptr) {
      continue;
    }
    out.push_back(cell->x);
    out.push_back(cell->y);
    out.push_back(cell->z);
    out.push_back(cell->height);
    ++added;
  }
  return out;
}

MotionCellQuery MotionLayer::query(float x, float y, float z, double now_s) const {
  const VoxelKey key = makeKey(x, y, z);
  if (const Cell *cell = hit_cells_.find(key)) {
    if (isStale(*cell, now_s)) {
      return MotionCellQuery{};
    }
    MotionCellQuery out;
    out.state = cell->state;
    out.x = cell->x;
    out.y = cell->y;
    out.z = cell->z;
    out.height = cell->height;
    out.hits = cell->hits;
    out.hit_frames = cell->hit_frames;
    out.free_frames = cell->free_frames;
    out.last_hit_s = cell->last_hit_s;
    out.last_free_s = cell->last_free_s;
    return out;
  }
  if (const FreeCell *free_cell = free_cells_.find(key)) {
    if (config_.decay_s > 0.0 && free_cell->last_free_s >= 0.0 &&
        now_s - free_cell->last_free_s > config_.decay_s) {
      return MotionCellQuery{};
    }
    const float voxel = static_cast<float>(config_.voxel_size_m);
    MotionCellQuery out;
    out.state = CellState::Free;
    out.x = (static_cast<float>(key.x) + 0.5f) * voxel;
    out.y = (static_cast<float>(key.y) + 0.5f) * voxel;
    out.z = (static_cast<float>(key.z) + 0.5f) * voxel;
    out.height = 0.0f;
    out.hits = 0;
    out.hit_frames = 0;
    out.free_frames = free_cell->free_frames;
    out.last_hit_s = -1.0;
    out.last_free_s = free_cell->last_free_s;
    return out;
  }
  return MotionCellQuery{};
}

std::vector<DynamicCluster> MotionLayer::dynamicClusters(std::size_t max_clusters, double now_s) {
  prune(now_s);
  if (current_stamp_s_ >= 0.0 && now_s >= current_stamp_s_ &&
      now_s - current_stamp_s_ > config_.dynamic_track_ttl_s) {
    current_dynamic_keys_.clear();
    cluster_tracks_.clear();
    last_dynamic_clusters_.clear();
    stats_.dynamic_cells = 0U;
    return {};
  }
  if (sameFrame(last_cluster_update_s_, current_stamp_s_)) {
    if (max_clusters == 0 || last_dynamic_clusters_.size() <= max_clusters) {
      return last_dynamic_clusters_;
    }
    return std::vector<DynamicCluster>(last_dynamic_clusters_.begin(),
                                       last_dynamic_clusters_.begin() +
                                           static_cast<std::ptrdiff_t>(max_clusters));
  }
  last_cluster_update_s_ = current_stamp_s_;
  current_dynamic_keys_.clear();
  last_dynamic_clusters_.clear();

  auto &nodes = candidate_nodes_scratch_;
  nodes.clear();
  nodes.reserve(current_hit_keys_.size());
  auto &cand_index = candidate_index_scratch_;
  cand_index.clear();
  cand_index.reserve(current_hit_keys_.size());

  const auto maybeAddCandidate = [&](const VoxelKey &key, const Cell *cell) {
    if (cell == nullptr) return;
    if (isObstacle(cell->state) && sameFrame(cell->last_hit_s, current_stamp_s_) &&
        cell->dynamic_height >= config_.dynamic_min_height_m &&
        cell->dynamic_height <= config_.dynamic_max_height_m) {
      const auto node_idx = static_cast<std::uint32_t>(nodes.size());
      if (cand_index.emplace(key, node_idx).second) {
        nodes.push_back({key, cell, 0U, 0U});
      }
    }
  };
  for (const std::uint64_t packed : current_hit_keys_.packedKeys()) {
    maybeAddCandidate(unpackKey(packed), hit_cells_.findPacked(packed));
  }
  for (const auto &key : current_hit_keys_.overflow()) {
    maybeAddCandidate(key, hit_cells_.find(key));
  }

  struct Candidate {
    DynamicCluster cluster;
    std::vector<std::uint32_t> members;
    std::size_t prior_free_cells{0};
    SupportProfile support;
  };
  std::vector<Candidate> candidates;

  if (!nodes.empty()) {
    // Build a bounded 3D occupancy bitgrid over candidates so 5x5x5 BFS checks
    // 5 X-neighbors per bit-word read instead of 124 hash-table lookups per node.
    int min_x = nodes.front().key.x, max_x = nodes.front().key.x;
    int min_y = nodes.front().key.y, max_y = nodes.front().key.y;
    int min_z = nodes.front().key.z, max_z = nodes.front().key.z;
    for (const auto &node : nodes) {
      min_x = std::min(min_x, node.key.x);
      max_x = std::max(max_x, node.key.x);
      min_y = std::min(min_y, node.key.y);
      max_y = std::max(max_y, node.key.y);
      min_z = std::min(min_z, node.key.z);
      max_z = std::max(max_z, node.key.z);
    }
    const std::int64_t span_x = static_cast<std::int64_t>(max_x) - static_cast<std::int64_t>(min_x) + 1;
    const std::int64_t span_y = static_cast<std::int64_t>(max_y) - static_cast<std::int64_t>(min_y) + 1;
    const std::int64_t span_z = static_cast<std::int64_t>(max_z) - static_cast<std::int64_t>(min_z) + 1;
    int gx0 = min_x, gx1 = max_x;
    int gy0 = min_y, gy1 = max_y;
    int gz0 = min_z, gz1 = max_z;
    bool use_grid = true;
    bool all_in_grid = true;
    if (std::abs(min_x) > kSafeWindowCoordLimit || std::abs(max_x) > kSafeWindowCoordLimit ||
        std::abs(min_y) > kSafeWindowCoordLimit || std::abs(max_y) > kSafeWindowCoordLimit ||
        std::abs(min_z) > kSafeWindowCoordLimit || std::abs(max_z) > kSafeWindowCoordLimit) {
      use_grid = false;
      all_in_grid = false;
    } else if (span_x > kMaxCandGridXY || span_y > kMaxCandGridXY || span_z > kMaxCandGridZ) {
      all_in_grid = false;
      const VoxelKey anchor =
          last_sensor_origin_.valid
              ? makeKey(static_cast<float>(last_sensor_origin_.x),
                        static_cast<float>(last_sensor_origin_.y),
                        static_cast<float>(last_sensor_origin_.z))
              : nodes.front().key;
      const int cx = std::clamp(anchor.x, min_x, max_x);
      const int cy = std::clamp(anchor.y, min_y, max_y);
      const int cz = std::clamp(anchor.z, min_z, max_z);
      gx0 = std::max(min_x, cx - kMaxCandGridXY / 2);
      gx1 = std::min(max_x, gx0 + kMaxCandGridXY - 1);
      gy0 = std::max(min_y, cy - kMaxCandGridXY / 2);
      gy1 = std::min(max_y, gy0 + kMaxCandGridXY - 1);
      gz0 = std::max(min_z, cz - kMaxCandGridZ / 2);
      gz1 = std::min(max_z, gz0 + kMaxCandGridZ - 1);
    }
    if (use_grid) {
      candidate_grid_.reset(gx0, gx1, gy0, gy1, gz0, gz1);
      for (auto &node : nodes) {
        if (candidate_grid_.contains(node.key.x, node.key.y, node.key.z)) {
          candidate_grid_.set(candidate_grid_.bitIndex(node.key.x, node.key.y, node.key.z));
          node.in_grid = 1U;
        }
      }
    }

    auto &queue = cluster_queue_scratch_;
    queue.clear();
    const auto &dirs = supportDirections();
    for (std::size_t start_i = 0U; start_i < nodes.size(); ++start_i) {
      if (nodes[start_i].visited) {
        continue;
      }
      nodes[start_i].visited = 1U;
      if (nodes[start_i].in_grid) {
        const auto &sk = nodes[start_i].key;
        candidate_grid_.clearBit(candidate_grid_.bitIndex(sk.x, sk.y, sk.z));
      }
      queue.clear();
      queue.push_back(static_cast<std::uint32_t>(start_i));
      std::size_t q_head = 0U;
      double sx = 0.0;
      double sy = 0.0;
      double sz = 0.0;
      Candidate candidate;
      while (q_head < queue.size()) {
        const std::uint32_t u = queue[q_head++];
        const VoxelKey key = nodes[u].key;
        const Cell &cell = *nodes[u].cell;
        sx += cell.x;
        sy += cell.y;
        sz += cell.z;
        candidate.members.push_back(u);
        // Count a free-to-hit transition once, not on every later observation.
        if (sameFrame(cell.entered_free_space_s, current_stamp_s_)) {
          ++candidate.prior_free_cells;
        }
        // Sparse scans may leave one voxel between returns on the same object.
        if (use_grid) {
          const std::int64_t nx0_i = std::max<std::int64_t>(gx0, static_cast<std::int64_t>(key.x) - 2);
          const std::int64_t nx1_i = std::min<std::int64_t>(gx1, static_cast<std::int64_t>(key.x) + 2);
          const std::int64_t ny0_i = std::max<std::int64_t>(gy0, static_cast<std::int64_t>(key.y) - 2);
          const std::int64_t ny1_i = std::min<std::int64_t>(gy1, static_cast<std::int64_t>(key.y) + 2);
          const std::int64_t nz0_i = std::max<std::int64_t>(gz0, static_cast<std::int64_t>(key.z) - 2);
          const std::int64_t nz1_i = std::min<std::int64_t>(gz1, static_cast<std::int64_t>(key.z) + 2);
          if (nx0_i <= nx1_i && ny0_i <= ny1_i && nz0_i <= nz1_i) {
            const int nx0 = static_cast<int>(nx0_i);
            const unsigned x_count = static_cast<unsigned>(nx1_i - nx0_i + 1);
            const std::size_t rel_x0 = static_cast<std::size_t>(nx0 - gx0);
            for (int nz = static_cast<int>(nz0_i); nz <= static_cast<int>(nz1_i); ++nz) {
              const std::size_t z_off =
                  static_cast<std::size_t>(nz - gz0) * candidate_grid_.stride_z;
              for (int ny = static_cast<int>(ny0_i); ny <= static_cast<int>(ny1_i); ++ny) {
                const std::size_t base_bit =
                    z_off + static_cast<std::size_t>(ny - gy0) * candidate_grid_.stride_y + rel_x0;
                std::uint32_t mask = candidate_grid_.extractSmall(base_bit, x_count);
                while (mask != 0U) {
                  const unsigned bit = countTrailingZeros32(mask);
                  mask &= mask - 1U;
                  candidate_grid_.clearBit(base_bit + bit);
                  const VoxelKey next{nx0 + static_cast<int>(bit), ny, nz};
                  if (const std::uint32_t *next_idx = cand_index.find(next)) {
                    const std::uint32_t v = *next_idx;
                    if (!nodes[v].visited) {
                      nodes[v].visited = 1U;
                      queue.push_back(v);
                    }
                  }
                }
              }
            }
          }
        }
        if (!all_in_grid) {
          for (int dx = -2; dx <= 2; ++dx) {
            for (int dy = -2; dy <= 2; ++dy) {
              for (int dz = -2; dz <= 2; ++dz) {
                if (dx == 0 && dy == 0 && dz == 0) {
                  continue;
                }
                const VoxelKey next{key.x + dx, key.y + dy, key.z + dz};
                if (use_grid && candidate_grid_.contains(next.x, next.y, next.z)) {
                  continue;
                }
                if (const std::uint32_t *next_idx = cand_index.find(next)) {
                  const std::uint32_t v = *next_idx;
                  if (!nodes[v].visited) {
                    nodes[v].visited = 1U;
                    queue.push_back(v);
                  }
                }
              }
            }
          }
        }
      }
      if (candidate.members.size() < config_.dynamic_min_cells) {
        continue;
      }
      candidate.cluster.x = sx / static_cast<double>(candidate.members.size());
      candidate.cluster.y = sy / static_cast<double>(candidate.members.size());
      candidate.cluster.z = sz / static_cast<double>(candidate.members.size());
      candidate.cluster.cells = candidate.members.size();
      candidate.cluster.min_z = std::numeric_limits<double>::infinity();
      candidate.cluster.max_z = -std::numeric_limits<double>::infinity();
      candidate.support.max_proj.fill(-std::numeric_limits<double>::infinity());
      candidate.support.cx = candidate.cluster.x;
      candidate.support.cy = candidate.cluster.y;
      for (const std::uint32_t member_idx : candidate.members) {
        const Cell &cell = *nodes[member_idx].cell;
        for (std::size_t d = 0; d < SupportProfile::kDirections; ++d) {
          const double proj = static_cast<double>(cell.x) * dirs[d][0] +
                              static_cast<double>(cell.y) * dirs[d][1];
          candidate.support.max_proj[d] = std::max(candidate.support.max_proj[d], proj);
        }
        candidate.cluster.radius_xy =
            std::max(candidate.cluster.radius_xy,
                     std::hypot(static_cast<double>(cell.x) - candidate.cluster.x,
                                static_cast<double>(cell.y) - candidate.cluster.y));
        candidate.cluster.height = std::max(candidate.cluster.height, cell.dynamic_height);
        candidate.cluster.min_z = std::min(candidate.cluster.min_z, static_cast<double>(cell.z));
        candidate.cluster.max_z = std::max(candidate.cluster.max_z, static_cast<double>(cell.z));
      }
      candidates.push_back(std::move(candidate));
    }
  }

  std::sort(candidates.begin(), candidates.end(), [](const Candidate &a, const Candidate &b) {
    return a.cluster.cells > b.cluster.cells;
  });

  std::vector<bool> matched(cluster_tracks_.size(), false);
  std::vector<ClusterTrack> next_tracks;
  next_tracks.reserve(candidates.size() + cluster_tracks_.size());
  for (auto &candidate : candidates) {
    auto &cluster = candidate.cluster;
    // Require repeated free-to-hit evidence for the tracked object, rather
    // than repeated rays through every individual 8 cm voxel. The latter is
    // not observable with sparse LiDAR and the bounded clearing-ray budget.
    const bool has_free_evidence = candidate.prior_free_cells >=
        std::max<std::size_t>(2U, static_cast<std::size_t>(std::ceil(0.05 * cluster.cells)));
    double best_distance = std::numeric_limits<double>::infinity();
    std::size_t best_index = cluster_tracks_.size();
    for (std::size_t i = 0; i < cluster_tracks_.size(); ++i) {
      if (matched[i]) {
        continue;
      }
      const auto &track = cluster_tracks_[i];
      const double predict_dt = std::max(0.0, current_stamp_s_ - track.last_seen_s);
      const double dx = cluster.x - (track.x + track.vx * predict_dt);
      const double dy = cluster.y - (track.y + track.vy * predict_dt);
      const double dz = cluster.z - (track.z + track.vz * predict_dt);
      const double distance = std::sqrt(dx * dx + dy * dy + dz * dz);
      if (distance < best_distance) {
        best_distance = distance;
        best_index = i;
      }
    }
    ClusterTrack track;
    if (best_index < cluster_tracks_.size() && best_distance <= config_.dynamic_match_distance_m) {
      const auto &previous = cluster_tracks_[best_index];
      matched[best_index] = true;
      const double dt = std::max(1e-3, current_stamp_s_ - previous.last_seen_s);
      const double raw_vx = (cluster.x - previous.x) / dt;
      const double raw_vy = (cluster.y - previous.y) / dt;
      const double raw_vz = (cluster.z - previous.z) / dt;
      const double raw_speed = std::hypot(raw_vx, raw_vy);
      const double previous_speed = std::hypot(previous.vx, previous.vy);
      cluster.vx = previous.observations > 1 ? 0.5 * previous.vx + 0.5 * raw_vx : raw_vx;
      cluster.vy = previous.observations > 1 ? 0.5 * previous.vy + 0.5 * raw_vy : raw_vy;
      cluster.vz = previous.observations > 1 ? 0.5 * previous.vz + 0.5 * raw_vz : raw_vz;
      const double direction_cos =
          previous_speed > 1e-6 && raw_speed > 1e-6
              ? (previous.vx * raw_vx + previous.vy * raw_vy) / (previous_speed * raw_speed)
              : 1.0;
      const bool plausible_xy =
          std::hypot(cluster.vx, cluster.vy) >= config_.dynamic_min_speed_mps &&
          raw_speed <= config_.dynamic_max_speed_mps &&
          (previous.moving_frames == 0 || direction_cos >= config_.dynamic_min_dir_cos);
      if (previous.confirmed && plausible_xy && raw_speed >= config_.dynamic_min_speed_mps &&
          std::abs(raw_vz) > config_.dynamic_max_z_speed_mps) {
        // A changed visible height is not a fresh velocity estimate. The
        // existing unmatched-track TTL below retains, then expires, old motion.
        matched[best_index] = false;
        continue;
      }
      const bool plausible_motion = plausible_xy &&
          std::abs(raw_vz) <= config_.dynamic_max_z_speed_mps;
      cluster.id = previous.id;
      cluster.age_s = previous.age_s + dt;
      track.id = previous.id;
      track.age_s = cluster.age_s;
      track.observations = previous.observations + 1;
      track.moving_frames = plausible_motion ? previous.moving_frames + 1 : 0;
      track.free_evidence_frames = (plausible_motion ? previous.free_evidence_frames : 0U) +
                                   (has_free_evidence ? 1U : 0U);
      if (plausible_motion) {
        track.support_history = previous.support_history;
        track.support_history.push_back(candidate.support);
        while (track.support_history.size() > config_.dynamic_confirm_frames) {
          track.support_history.pop_front();
        }
      } else {
        track.support_history.push_back(candidate.support);
      }
      const std::uint32_t required_motion_frames = config_.dynamic_confirm_frames - 1;
      const bool support_translated =
          track.support_history.size() >= config_.dynamic_confirm_frames &&
          hasRigidShift(track.support_history.front(),
                        track.support_history.back(),
                        config_.voxel_size_m);
      track.confirmed = track.observations >= config_.dynamic_confirm_frames &&
                        track.moving_frames >= required_motion_frames &&
                        track.free_evidence_frames >= config_.dynamic_free_min_frames &&
                        support_translated;
    } else {
      cluster.id = next_cluster_id_++;
      cluster.age_s = 0.0;
      track.id = cluster.id;
      track.age_s = 0.0;
      track.observations = 1;
      track.moving_frames = 0;
      track.free_evidence_frames = has_free_evidence ? 1U : 0U;
      track.confirmed = false;
      track.support_history.push_back(candidate.support);
    }
    track.x = cluster.x;
    track.y = cluster.y;
    track.z = cluster.z;
    track.vx = cluster.vx;
    track.vy = cluster.vy;
    track.vz = cluster.vz;
    track.last_seen_s = current_stamp_s_;
    if (track.confirmed) {
      cluster.confidence =
          std::min(1.0, 0.5 * static_cast<double>(cluster.cells) /
                                static_cast<double>(config_.dynamic_min_cells) +
                            0.5 * static_cast<double>(track.observations) /
                                static_cast<double>(config_.dynamic_confirm_frames));
      track.confidence = cluster.confidence;
      last_dynamic_clusters_.push_back(cluster);
      for (const std::uint32_t member_idx : candidate.members) {
        current_dynamic_keys_.insert(nodes[member_idx].key);
      }
    }
    track.cells = cluster.cells;
    track.radius_xy = cluster.radius_xy;
    track.height = cluster.height;
    track.min_z = cluster.min_z;
    track.max_z = cluster.max_z;
    next_tracks.push_back(track);
  }
  for (std::size_t i = 0; i < cluster_tracks_.size(); ++i) {
    if (i < matched.size() && matched[i]) {
      continue;
    }
    const auto &track = cluster_tracks_[i];
    const double unseen_s = std::max(0.0, current_stamp_s_ - track.last_seen_s);
    if (unseen_s <= config_.dynamic_track_ttl_s + 1e-9) {
      next_tracks.push_back(track);
      if (track.confirmed) {
        const double ttl = std::max(1e-6, config_.dynamic_track_ttl_s);
        const double confidence_scale = std::clamp(1.0 - unseen_s / ttl, 0.0, 1.0);
        last_dynamic_clusters_.push_back(DynamicCluster{
            track.id,
            track.x + track.vx * unseen_s,
            track.y + track.vy * unseen_s,
            track.z + track.vz * unseen_s,
            track.vx,
            track.vy,
            track.vz,
            track.age_s + unseen_s,
            track.confidence * confidence_scale,
            track.cells,
            track.radius_xy,
            track.height,
            track.min_z + track.vz * unseen_s,
            track.max_z + track.vz * unseen_s,
        });
      }
    }
  }
  cluster_tracks_.swap(next_tracks);
  std::sort(last_dynamic_clusters_.begin(), last_dynamic_clusters_.end(),
            [](const DynamicCluster &a, const DynamicCluster &b) { return a.cells > b.cells; });
  stats_.dynamic_cells = current_dynamic_keys_.size();
  if (max_clusters > 0 && last_dynamic_clusters_.size() > max_clusters) {
    return std::vector<DynamicCluster>(last_dynamic_clusters_.begin(),
                                       last_dynamic_clusters_.begin() +
                                           static_cast<std::ptrdiff_t>(max_clusters));
  }
  return last_dynamic_clusters_;
}

void MotionLayer::clear() {
  hit_cells_.clear();
  free_cells_.clear();
  output_cells_scratch_.clear();
  reduced_cells_scratch_.clear();
  obstacle_scratch_.clear();
  output_rank_scratch_.clear();
  current_hit_keys_.clear();
  hit_dilated_grid_.clear();
  free_seen_grid_.clear();
  free_keys_scratch_.clear();
  current_dynamic_keys_.clear();
  candidate_nodes_scratch_.clear();
  candidate_index_scratch_.clear();
  candidate_grid_.clear();
  cluster_queue_scratch_.clear();
  cluster_tracks_.clear();
  last_dynamic_clusters_.clear();
  last_ray_clearing_s_ = -1.0;
  last_prune_s_ = -1.0;
  current_stamp_s_ = -1.0;
  last_cluster_update_s_ = -1.0;
  next_cluster_id_ = 1;
  last_sensor_origin_ = SensorOrigin{};
  stats_ = MotionLayerStats{};
}

std::size_t MotionLayer::size() const {
  return stats_.obstacle_cells;
}

MotionLayerStats MotionLayer::stats() const {
  return stats_;
}

void MotionLayer::refreshStats() {
  const std::size_t raycast_rays = stats_.raycast_rays;
  const std::size_t raycast_voxels = stats_.raycast_voxels;
  const std::size_t ray_cleared_cells = stats_.ray_cleared_cells;
  const std::size_t prune_passes = stats_.prune_passes;
  stats_ = MotionLayerStats{};
  stats_.raycast_rays = raycast_rays;
  stats_.raycast_voxels = raycast_voxels;
  stats_.ray_cleared_cells = ray_cleared_cells;
  stats_.prune_passes = prune_passes;
  stats_.free_cells = free_cells_.size();
  stats_.cells = hit_cells_.size() + stats_.free_cells;
  stats_.dynamic_cells = current_dynamic_keys_.size();
  const auto tally = [&](const Cell &cell) {
    switch (cell.state) {
      case CellState::Free:
        ++stats_.free_cells;
        break;
      case CellState::Occupied:
        ++stats_.occupied_cells;
        ++stats_.obstacle_cells;
        break;
      case CellState::Static:
        ++stats_.static_cells;
        ++stats_.obstacle_cells;
        break;
      case CellState::Cleared:
        ++stats_.cleared_cells;
        break;
      case CellState::Unknown:
        ++stats_.unknown_cells;
        break;
    }
  };
  for (const auto &entry : hit_cells_.entries()) {
    tally(entry.value);
  }
  for (const auto &entry : hit_cells_.overflow()) {
    tally(entry.second);
  }
}

}  // namespace lingtu::nav::endpoint
