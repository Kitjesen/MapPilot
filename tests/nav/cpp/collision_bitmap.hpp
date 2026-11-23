#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "planning/local/planner.hpp"
#include "planning/local/grid_axis.hpp"

namespace lingtu::nav::tests {

class CollisionBitmap {
 public:
  CollisionBitmap(nav_kernel::Vec3 minimum = {-5.0, -5.0, -2.0},
                  nav_kernel::Vec3 maximum = {5.0, 5.0, 2.0}, double resolution = 0.1)
      : minimum_(minimum), maximum_(maximum), resolution_(resolution),
        size_x_(dimension(maximum.x - minimum.x)),
        size_y_(dimension(maximum.y - minimum.y)),
        size_z_(dimension(maximum.z - minimum.z)),
        bits_((cellCount() + 7U) / 8U, 0U) {}

  void clear() { std::fill(bits_.begin(), bits_.end(), 0U); }

  void occupy(const nav_kernel::Vec3 &point) {
    occupyCell(nav_kernel::local::GridAxis(minimum_.x, resolution_).index(point.x),
               nav_kernel::local::GridAxis(minimum_.y, resolution_).index(point.y),
               nav_kernel::local::GridAxis(minimum_.z, resolution_).index(point.z));
  }

  void occupyPoints(const std::vector<float> &xyz) {
    for (std::size_t offset = 0U; offset + 2U < xyz.size(); offset += 3U) {
      occupy(nav_kernel::Vec3{xyz[offset], xyz[offset + 1U], xyz[offset + 2U]});
    }
  }

  void occupyInflated(const std::vector<float> &xyz, double radius,
                      double below, double above) {
    const int xy_cells = static_cast<int>(std::ceil(radius / resolution_));
    const int down_cells = static_cast<int>(std::ceil(below / resolution_));
    const int up_cells = static_cast<int>(std::ceil(above / resolution_));
    if (xy_cells < 0 || -down_cells > up_cells ||
        size_x_ <= 0 || size_y_ <= 0 || size_z_ <= 0 || xyz.size() < 3U) {
      return;
    }

    // Precompute 2D disk row intervals once so the inner loop has no float math.
    std::vector<std::pair<int, int>> disk_rows;
    disk_rows.reserve(static_cast<std::size_t>(2 * xy_cells + 1));
    const double radius_sq_tol = radius * radius + 1e-9;
    for (int y = -xy_cells; y <= xy_cells; ++y) {
      const double dy = static_cast<double>(y) * resolution_;
      const double dy_sq = dy * dy;
      int dx_max = -1;
      for (int x = 0; x <= xy_cells; ++x) {
        const double dx = static_cast<double>(x) * resolution_;
        if (dx * dx + dy_sq <= radius_sq_tol) {
          dx_max = x;
        } else {
          break;
        }
      }
      if (dx_max >= 0) {
        disk_rows.emplace_back(y, dx_max);
      }
    }
    if (disk_rows.empty()) return;

    struct CellCoord {
      std::int64_t z;
      std::int64_t y;
      std::int64_t x;
      bool operator<(const CellCoord &other) const noexcept {
        if (z != other.z) return z < other.z;
        if (y != other.y) return y < other.y;
        return x < other.x;
      }
      bool operator==(const CellCoord &other) const noexcept {
        return z == other.z && y == other.y && x == other.x;
      }
    };

    std::vector<CellCoord> sources;
    sources.reserve(xyz.size() / 3U);
    const nav_kernel::local::GridAxis x_axis(minimum_.x, resolution_);
    const nav_kernel::local::GridAxis y_axis(minimum_.y, resolution_);
    const nav_kernel::local::GridAxis z_axis(minimum_.z, resolution_);
    const std::int64_t xy_pad = static_cast<std::int64_t>(xy_cells);
    const std::int64_t down_pad = static_cast<std::int64_t>(down_cells);
    const std::int64_t up_pad = static_cast<std::int64_t>(up_cells);
    for (std::size_t offset = 0U; offset + 2U < xyz.size(); offset += 3U) {
      const float px = xyz[offset];
      const float py = xyz[offset + 1U];
      const float pz = xyz[offset + 2U];
      if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) continue;
      const auto cx = x_axis.index(px);
      const auto cy = y_axis.index(py);
      const auto cz = z_axis.index(pz);
      if (cz + up_pad < 0 || cz - down_pad >= size_z_ ||
          cx + xy_pad < 0 || cx - xy_pad >= size_x_ ||
          cy + xy_pad < 0 || cy - xy_pad >= size_y_) {
        continue;
      }
      sources.push_back({cz, cy, cx});
    }
    if (sources.empty()) return;
    std::sort(sources.begin(), sources.end());
    sources.erase(std::unique(sources.begin(), sources.end()), sources.end());

    // Stamp each unique Z layer's 2D disk into one L1-sized plane, then Z-OR into bits_.
    const std::size_t stride_x = static_cast<std::size_t>(size_x_);
    const std::size_t plane_bits = stride_x * static_cast<std::size_t>(size_y_);
    const std::size_t plane_words = (plane_bits + 63U) / 64U;
    std::vector<std::uint64_t> plane(plane_words, 0ULL);

    std::size_t idx = 0U;
    while (idx < sources.size()) {
      const std::int64_t cz = sources[idx].z;
      int min_y = size_y_;
      int max_y = -1;
      while (idx < sources.size() && sources[idx].z == cz) {
        const std::int64_t cx = sources[idx].x;
        const std::int64_t cy = sources[idx].y;
        ++idx;
        for (const auto &[dy, dx_max] : disk_rows) {
          const std::int64_t ry = cy + dy;
          if (ry < 0 || ry >= size_y_) continue;
          const std::int64_t rx0 = std::max<std::int64_t>(0, cx - dx_max);
          const std::int64_t rx1 = std::min<std::int64_t>(size_x_ - 1, cx + dx_max);
          if (rx0 > rx1) continue;
          min_y = std::min(min_y, static_cast<int>(ry));
          max_y = std::max(max_y, static_cast<int>(ry));
          const std::size_t row_base = static_cast<std::size_t>(ry) * stride_x;
          setBitRange(plane.data(), row_base + static_cast<std::size_t>(rx0),
                      row_base + static_cast<std::size_t>(rx1) + 1U);
        }
      }
      if (min_y <= max_y) {
        const std::size_t src_begin = static_cast<std::size_t>(min_y) * stride_x;
        const std::size_t bit_count =
            static_cast<std::size_t>(max_y - min_y + 1) * stride_x;
        const int z_lo = static_cast<int>(std::max<std::int64_t>(0, cz - down_pad));
        const int z_hi =
            static_cast<int>(std::min<std::int64_t>(size_z_ - 1, cz + up_pad));
        for (int z = z_lo; z <= z_hi; ++z) {
          const std::size_t dst_begin =
              static_cast<std::size_t>(z) * plane_bits + src_begin;
          orBitRangeToBytes(bits_.data(), dst_begin, plane.data(), src_begin, bit_count);
        }
        const std::size_t w0 = src_begin >> 6U;
        const std::size_t w1 = (src_begin + bit_count - 1U) >> 6U;
        std::fill(plane.begin() + static_cast<std::ptrdiff_t>(w0),
                  plane.begin() + static_cast<std::ptrdiff_t>(w1 + 1U), 0ULL);
      }
    }
  }

  [[nodiscard]] nav_kernel::LocalCollisionMapView view(
      double stamp_s = 1.0, std::uint64_t generation = 1U) const {
    nav_kernel::LocalCollisionMapView result;
    result.inflatedBits = bits_.data();
    result.inflatedBytes = bits_.size();
    result.sizeX = size_x_;
    result.sizeY = size_y_;
    result.sizeZ = size_z_;
    result.resolution = resolution_;
    result.aabbMin = minimum_;
    result.aabbMax = maximum_;
    result.resetEpoch = 1U;
    result.observationSequence = generation;
    result.generation = generation;
    result.stampS = stamp_s;
    result.receiveStampS = stamp_s;
    result.complete = true;
    result.live = true;
    return result;
  }

 private:
  [[nodiscard]] int dimension(double extent) const {
    return static_cast<int>(std::llround(extent / resolution_));
  }

  static void setBitRange(std::uint64_t *words, std::size_t begin, std::size_t end) noexcept {
    const std::size_t first_word = begin >> 6U;
    const std::size_t last_word = (end - 1U) >> 6U;
    const std::uint64_t head_mask = (~std::uint64_t{0}) << (begin & 63U);
    const unsigned tail_rem = static_cast<unsigned>(end & 63U);
    const std::uint64_t tail_mask =
        tail_rem == 0U ? ~std::uint64_t{0} : ((std::uint64_t{1} << tail_rem) - 1ULL);
    if (first_word == last_word) {
      words[first_word] |= head_mask & tail_mask;
      return;
    }
    words[first_word] |= head_mask;
    for (std::size_t w = first_word + 1U; w < last_word; ++w) {
      words[w] = ~std::uint64_t{0};
    }
    words[last_word] |= tail_mask;
  }

  static void orBitRangeToBytes(std::uint8_t *dst, std::size_t dst_begin,
                                const std::uint64_t *src, std::size_t src_begin,
                                std::size_t bit_count) noexcept {
    std::size_t src_pos = src_begin;
    std::size_t dst_pos = dst_begin;
    std::size_t remaining = bit_count;
    while (remaining > 0U) {
      const std::size_t chunk = std::min<std::size_t>(64U, remaining);
      const std::size_t sw = src_pos >> 6U;
      const unsigned sb = static_cast<unsigned>(src_pos & 63U);
      std::uint64_t val = src[sw] >> sb;
      if (sb != 0U && sb + chunk > 64U) {
        val |= src[sw + 1U] << (64U - sb);
      }
      if (chunk < 64U) {
        val &= (std::uint64_t{1} << chunk) - 1ULL;
      }
      if (val != 0ULL) {
        const std::size_t db = dst_pos >> 3U;
        const unsigned dbit = static_cast<unsigned>(dst_pos & 7U);
        const std::uint64_t lo = val << dbit;
        const std::size_t total_bytes = (dbit + chunk + 7U) >> 3U;
        const std::size_t lo_bytes = std::min<std::size_t>(8U, total_bytes);
        for (std::size_t b = 0U; b < lo_bytes; ++b) {
          dst[db + b] |= static_cast<std::uint8_t>((lo >> (8U * b)) & 0xFFU);
        }
        if (total_bytes == 9U) {
          dst[db + 8U] |= static_cast<std::uint8_t>(val >> (64U - dbit));
        }
      }
      src_pos += chunk;
      dst_pos += chunk;
      remaining -= chunk;
    }
  }

  void occupyCell(std::int64_t x, std::int64_t y, std::int64_t z) {
    if (x < 0 || x >= size_x_ || y < 0 || y >= size_y_ || z < 0 || z >= size_z_)
      return;
    const std::size_t linear =
        (static_cast<std::size_t>(z) * static_cast<std::size_t>(size_y_) +
         static_cast<std::size_t>(y)) *
            static_cast<std::size_t>(size_x_) +
        static_cast<std::size_t>(x);
    bits_[linear / 8U] |= static_cast<std::uint8_t>(1U << (linear % 8U));
  }

  [[nodiscard]] std::size_t cellCount() const {
    return static_cast<std::size_t>(size_x_) * static_cast<std::size_t>(size_y_) *
           static_cast<std::size_t>(size_z_);
  }

  nav_kernel::Vec3 minimum_{};
  nav_kernel::Vec3 maximum_{};
  double resolution_{0.1};
  int size_x_{0};
  int size_y_{0};
  int size_z_{0};
  std::vector<std::uint8_t> bits_;
};

}  // namespace lingtu::nav::tests
