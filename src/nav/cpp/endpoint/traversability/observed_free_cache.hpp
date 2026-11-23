#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

#include "traversability/observed_safety_grid.hpp"

namespace lingtu::nav::endpoint {

class ObservedFreeCache {
 public:
  explicit ObservedFreeCache(double resolution_m) : resolution_m_(std::max(0.01, resolution_m)) {}

  void observeRay(double origin_x, double origin_y, double hit_x, double hit_y, double stamp_s,
                  double max_range_m) {
    if (!std::isfinite(origin_x) || !std::isfinite(origin_y) || !std::isfinite(hit_x) ||
        !std::isfinite(hit_y) || !std::isfinite(stamp_s) || stamp_s <= 0.0) {
      return;
    }
    const double dx = hit_x - origin_x;
    const double dy = hit_y - origin_y;
    const double range = std::hypot(dx, dy);
    if (!std::isfinite(range)) {
      return;
    }
    double end_x = hit_x;
    double end_y = hit_y;
    if (max_range_m > 0.0 && range > max_range_m) {
      const double scale = max_range_m / range;
      end_x = origin_x + dx * scale;
      end_y = origin_y + dy * scale;
    }
    const double u0x = snappedNormalized(origin_x);
    const double u0y = snappedNormalized(origin_y);
    const std::int64_t sx = static_cast<std::int64_t>(std::floor(u0x));
    const std::int64_t sy = static_cast<std::int64_t>(std::floor(u0y));
    if (range <= 1e-12) {
      upsert(sx, sy, stamp_s);
      return;
    }
    const double u1x = snappedNormalized(end_x);
    const double u1y = snappedNormalized(end_y);
    const std::int64_t ex = static_cast<std::int64_t>(std::floor(u1x));
    const std::int64_t ey = static_cast<std::int64_t>(std::floor(u1y));
    traceRayCells(u0x, u0y, sx, sy, u1x, u1y, ex, ey, stamp_s);
  }

  void observeCloud(double origin_x, double origin_y, const std::vector<float> &xyz, double stamp_s,
                    double max_range_m) {
    if (!std::isfinite(origin_x) || !std::isfinite(origin_y) || !std::isfinite(stamp_s) ||
        stamp_s <= 0.0) {
      return;
    }
    const std::size_t n = xyz.size() / 3U;
    if (n == 0U) {
      return;
    }
    const double u0x = snappedNormalized(origin_x);
    const double u0y = snappedNormalized(origin_y);
    const std::int64_t sx = static_cast<std::int64_t>(std::floor(u0x));
    const std::int64_t sy = static_cast<std::int64_t>(std::floor(u0y));

    const bool has_max_range = std::isfinite(max_range_m) && max_range_m > 0.0;
    const double max_range_sq = has_max_range ? max_range_m * max_range_m : 0.0;
    // Deduplicate 3D returns sharing the same clamped 2D endpoint cell in an L1 bitset.
    std::int64_t span = 0;
    std::int64_t side = 0;
    bool use_bitset = false;
    if (has_max_range) {
      const double raw_span = std::ceil(max_range_m / resolution_m_) + 2.0;
      if (std::isfinite(raw_span) && raw_span <= 512.0) {
        span = static_cast<std::int64_t>(raw_span);
        side = 2 * span + 1;
        const std::size_t words = (static_cast<std::size_t>(side * side) + 63U) / 64U;
        seen_endpoints_.assign(words, 0ULL);
        use_bitset = true;
      }
    }

    for (std::size_t i = 0; i < n; ++i) {
      const float fx = xyz[i * 3U + 0U];
      const float fy = xyz[i * 3U + 1U];
      const float fz = xyz[i * 3U + 2U];
      if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(fz)) {
        continue;
      }
      const double dx = static_cast<double>(fx) - origin_x;
      const double dy = static_cast<double>(fy) - origin_y;
      const double dist_sq = dx * dx + dy * dy;
      if (!std::isfinite(dist_sq)) {
        continue;
      }
      double end_x = static_cast<double>(fx);
      double end_y = static_cast<double>(fy);
      if (has_max_range && dist_sq > max_range_sq) {
        const double scale = max_range_m / std::sqrt(dist_sq);
        end_x = origin_x + dx * scale;
        end_y = origin_y + dy * scale;
      }
      const double u1x = snappedNormalized(end_x);
      const double u1y = snappedNormalized(end_y);
      const std::int64_t ex = static_cast<std::int64_t>(std::floor(u1x));
      const std::int64_t ey = static_cast<std::int64_t>(std::floor(u1y));
      if (use_bitset) {
        const std::int64_t rx = ex - sx + span;
        const std::int64_t ry = ey - sy + span;
        if (rx >= 0 && rx < side && ry >= 0 && ry < side) {
          const std::size_t bit = static_cast<std::size_t>(ry * side + rx);
          const std::uint64_t mask = 1ULL << (bit & 63U);
          if ((seen_endpoints_[bit >> 6U] & mask) != 0ULL) {
            continue;
          }
          seen_endpoints_[bit >> 6U] |= mask;
        }
      }
      traceRayCells(u0x, u0y, sx, sy, u1x, u1y, ex, ey, stamp_s);
    }
  }

  void prune(double now_s, double ttl_s) {
    if (!std::isfinite(now_s) || now_s <= 0.0 || size_ == 0U) {
      return;
    }
    const double cutoff = now_s - std::max(0.0, ttl_s);
    std::size_t i = 0U;
    while (i < slots_.size()) {
      const double stamp = slots_[i].stamp_s;
      if (stamp > 0.0 && (!std::isfinite(stamp) || stamp < cutoff)) {
        eraseSlot(i);
      } else {
        ++i;
      }
    }
  }

  std::size_t apply(lingtu::maps::layers::Grid2D &grid, double now_s, double ttl_s,
                    float free_cost = 0.0F, double inflation_radius_m = 0.0) {
    prune(now_s, ttl_s);
    if (size_ == 0U || grid.empty() || !std::isfinite(grid.resolution) || grid.resolution <= 0.0) {
      return 0U;
    }
    const double inflation_radius = std::max(0.0, inflation_radius_m);
    const int inflation_cells = static_cast<int>(std::ceil(inflation_radius / resolution_m_));
    const double inflation_squared = inflation_radius * inflation_radius;

    std::vector<std::pair<int, int>> offsets;
    offsets.reserve(static_cast<std::size_t>((2 * inflation_cells + 1) * (2 * inflation_cells + 1)));
    for (int dy = -inflation_cells; dy <= inflation_cells; ++dy) {
      for (int dx = -inflation_cells; dx <= inflation_cells; ++dx) {
        const double offset_x = static_cast<double>(dx) * resolution_m_;
        const double offset_y = static_cast<double>(dy) * resolution_m_;
        if (inflation_radius > 0.0 &&
            offset_x * offset_x + offset_y * offset_y > inflation_squared + 1e-12) {
          continue;
        }
        offsets.emplace_back(dx, dy);
      }
    }

    const bool lattice_aligned =
        std::isfinite(grid.originX) && std::isfinite(grid.originY) &&
        std::abs(grid.resolution - resolution_m_) <= 1e-12 * resolution_m_ &&
        safetyGridAlignmentResidual(grid.originX, resolution_m_) <= 1e-9 * resolution_m_ &&
        safetyGridAlignmentResidual(grid.originY, resolution_m_) <= 1e-9 * resolution_m_;
    const std::int64_t base_col =
        lattice_aligned ? static_cast<std::int64_t>(std::llround(grid.originX / resolution_m_)) : 0;
    const std::int64_t base_row =
        lattice_aligned ? static_cast<std::int64_t>(std::llround(grid.originY / resolution_m_)) : 0;

    std::size_t applied = 0U;
    if (lattice_aligned) {
      for (const Slot &slot : slots_) {
        if (slot.stamp_s <= 0.0) {
          continue;
        }
        for (const auto &[dx, dy] : offsets) {
          const std::int64_t col = slot.x + dx - base_col;
          const std::int64_t row = slot.y + dy - base_row;
          if (row < 0 || row >= grid.rows || col < 0 || col >= grid.cols) {
            continue;
          }
          const auto index = static_cast<std::size_t>(
              grid.index(static_cast<int>(row), static_cast<int>(col)));
          if (grid.data[index] == free_cost) {
            continue;
          }
          grid.data[index] = free_cost;
          ++applied;
        }
      }
      return applied;
    }

    for (const Slot &slot : slots_) {
      if (slot.stamp_s <= 0.0) {
        continue;
      }
      for (const auto &[dx, dy] : offsets) {
        const double x = (static_cast<double>(slot.x + dx) + 0.5) * resolution_m_;
        const double y = (static_cast<double>(slot.y + dy) + 0.5) * resolution_m_;
        int row = -1;
        int col = -1;
        if (!safetyGridCell(grid, x, y, row, col)) {
          continue;
        }
        const auto index = static_cast<std::size_t>(grid.index(row, col));
        if (grid.data[index] == free_cost) {
          continue;
        }
        grid.data[index] = free_cost;
        ++applied;
      }
    }
    return applied;
  }

  void clear() {
    for (auto &slot : slots_) {
      slot.stamp_s = 0.0;
    }
    size_ = 0U;
  }

  std::size_t size() const { return size_; }

 private:
  struct Slot {
    std::int64_t x{0};
    std::int64_t y{0};
    // Positive finite timestamps mark occupied slots; 0.0 marks empty slots.
    double stamp_s{0.0};
  };

  static std::size_t hashKey(std::int64_t x, std::int64_t y) noexcept {
    std::uint64_t h = static_cast<std::uint64_t>(x) * 0x9e3779b97f4a7c15ULL;
    h ^= static_cast<std::uint64_t>(y) * 0xbf58476d1ce4e5b9ULL;
    h ^= h >> 30U;
    h *= 0xbf58476d1ce4e5b9ULL;
    h ^= h >> 27U;
    h *= 0x94d049bb133111ebULL;
    h ^= h >> 31U;
    return static_cast<std::size_t>(h);
  }

  double snappedNormalized(double coordinate) const {
    // Registered-cloud coordinates are float32, so snap their representation noise.
    const double normalized = coordinate / resolution_m_;
    const double boundary = std::nearbyint(normalized);
    const double tolerance = 8.0 * static_cast<double>(std::numeric_limits<float>::epsilon()) *
                             std::max(1.0, std::fabs(normalized));
    return std::fabs(normalized - boundary) <= tolerance ? boundary : normalized;
  }

  void growTable(std::size_t new_capacity) {
    std::vector<Slot> next(new_capacity);
    const std::size_t mask = new_capacity - 1U;
    for (const Slot &slot : slots_) {
      if (slot.stamp_s <= 0.0) {
        continue;
      }
      std::size_t idx = hashKey(slot.x, slot.y) & mask;
      while (next[idx].stamp_s > 0.0) {
        idx = (idx + 1U) & mask;
      }
      next[idx] = slot;
    }
    slots_.swap(next);
  }

  void upsert(std::int64_t x, std::int64_t y, double stamp_s) {
    if (slots_.empty()) {
      growTable(64U);
    } else if ((size_ + 1U) * 10U >= slots_.size() * 6U) {
      growTable(slots_.size() * 2U);
    }
    const std::size_t mask = slots_.size() - 1U;
    std::size_t idx = hashKey(x, y) & mask;
    for (;;) {
      Slot &slot = slots_[idx];
      if (slot.stamp_s <= 0.0) {
        slot.x = x;
        slot.y = y;
        slot.stamp_s = stamp_s;
        ++size_;
        return;
      }
      if (slot.x == x && slot.y == y) {
        if (stamp_s > slot.stamp_s) {
          slot.stamp_s = stamp_s;
        }
        return;
      }
      idx = (idx + 1U) & mask;
    }
  }

  // Backward-shift deletion preserves linear-probing chains with zero tombstones.
  void eraseSlot(std::size_t hole) {
    const std::size_t mask = slots_.size() - 1U;
    std::size_t cur = (hole + 1U) & mask;
    while (slots_[cur].stamp_s > 0.0) {
      const std::size_t home = hashKey(slots_[cur].x, slots_[cur].y) & mask;
      if (((hole - home) & mask) < ((cur - home) & mask)) {
        slots_[hole] = slots_[cur];
        hole = cur;
      }
      cur = (cur + 1U) & mask;
    }
    slots_[hole].stamp_s = 0.0;
    --size_;
  }

  void traceRayCells(double u0x, double u0y, std::int64_t sx, std::int64_t sy, double u1x,
                     double u1y, std::int64_t ex, std::int64_t ey, double stamp_s) {
    upsert(sx, sy, stamp_s);
    if (sx == ex && sy == ey) {
      return;
    }
    constexpr double kInf = std::numeric_limits<double>::infinity();
    const std::int64_t step_x = ex > sx ? 1 : (ex < sx ? -1 : 0);
    const std::int64_t step_y = ey > sy ? 1 : (ey < sy ? -1 : 0);

    double t_delta_x = kInf;
    double t_max_x = kInf;
    if (step_x > 0) {
      const double du = u1x - u0x;
      if (du > 0.0) {
        t_delta_x = 1.0 / du;
        t_max_x = (static_cast<double>(sx + 1) - u0x) * t_delta_x;
      }
    } else if (step_x < 0) {
      const double du = u0x - u1x;
      if (du > 0.0) {
        t_delta_x = 1.0 / du;
        t_max_x = (u0x - static_cast<double>(sx)) * t_delta_x;
      }
    }

    double t_delta_y = kInf;
    double t_max_y = kInf;
    if (step_y > 0) {
      const double du = u1y - u0y;
      if (du > 0.0) {
        t_delta_y = 1.0 / du;
        t_max_y = (static_cast<double>(sy + 1) - u0y) * t_delta_y;
      }
    } else if (step_y < 0) {
      const double du = u0y - u1y;
      if (du > 0.0) {
        t_delta_y = 1.0 / du;
        t_max_y = (u0y - static_cast<double>(sy)) * t_delta_y;
      }
    }

    std::int64_t cx = sx;
    std::int64_t cy = sy;
    while (cx != ex || cy != ey) {
      if (cx == ex) {
        cy += step_y;
        t_max_y += t_delta_y;
      } else if (cy == ey) {
        cx += step_x;
        t_max_x += t_delta_x;
      } else if (t_max_x < t_max_y) {
        cx += step_x;
        t_max_x += t_delta_x;
      } else {
        cy += step_y;
        t_max_y += t_delta_y;
      }
      upsert(cx, cy, stamp_s);
    }
  }

  double resolution_m_{0.2};
  std::vector<Slot> slots_;
  std::size_t size_{0U};
  std::vector<std::uint64_t> seen_endpoints_;
};

}  // namespace lingtu::nav::endpoint
