#pragma once

#include <octomap/OcTree.h>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace lingtu::maps::sampled_octomap {

struct VoxelKey {
  unsigned int x = 0;
  unsigned int y = 0;
  unsigned int z = 0;

  bool operator==(const VoxelKey & other) const
  {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey & key) const
  {
    std::size_t seed = std::hash<unsigned int>{}(key.x);
    seed ^= std::hash<unsigned int>{}(key.y) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    seed ^= std::hash<unsigned int>{}(key.z) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
    return seed;
  }
};

namespace detail {

inline constexpr unsigned int kMaxPackedCoord = (1U << 21U) - 1U;
inline constexpr std::uint64_t kEmptyPacked = ~std::uint64_t{0};

inline bool FitsPacked(const VoxelKey & key) noexcept {
  return key.x <= kMaxPackedCoord && key.y <= kMaxPackedCoord && key.z <= kMaxPackedCoord;
}

inline std::uint64_t PackVoxel(unsigned int x, unsigned int y, unsigned int z) noexcept {
  return (static_cast<std::uint64_t>(x) << 42U) |
         (static_cast<std::uint64_t>(y) << 21U) |
         static_cast<std::uint64_t>(z);
}

inline std::uint64_t PackColumn(unsigned int x, unsigned int y) noexcept {
  return (static_cast<std::uint64_t>(x) << 21U) | static_cast<std::uint64_t>(y);
}

inline std::size_t HashPacked(std::uint64_t v) noexcept {
  v ^= v >> 33U;
  v *= 0xff51afd7ed558ccdULL;
  v ^= v >> 33U;
  return static_cast<std::size_t>(v);
}

inline std::size_t NextPow2(std::size_t n) noexcept {
  std::size_t cap = 16U;
  while (cap < n) cap <<= 1U;
  return cap;
}

class FlatVoxelSet {
 public:
  void reserve(std::size_t expected) {
    if (expected == 0U) return;
    const std::size_t needed = NextPow2(expected * 2U);
    if (needed > slots_.size()) rehash(needed);
  }

  bool insert(std::uint64_t key) {
    if (slots_.empty() || (size_ + 1U) * 10U >= slots_.size() * 6U) {
      rehash(slots_.empty() ? 64U : slots_.size() * 2U);
    }
    std::size_t idx = HashPacked(key) & mask_;
    for (;;) {
      const std::uint64_t cur = slots_[idx];
      if (cur == key) return false;
      if (cur == kEmptyPacked) {
        slots_[idx] = key;
        ++size_;
        return true;
      }
      idx = (idx + 1U) & mask_;
    }
  }

  bool contains(std::uint64_t key) const noexcept {
    if (size_ == 0U) return false;
    std::size_t idx = HashPacked(key) & mask_;
    for (;;) {
      const std::uint64_t cur = slots_[idx];
      if (cur == key) return true;
      if (cur == kEmptyPacked) return false;
      idx = (idx + 1U) & mask_;
    }
  }

 private:
  void rehash(std::size_t new_cap) {
    std::vector<std::uint64_t> next(new_cap, kEmptyPacked);
    const std::size_t next_mask = new_cap - 1U;
    for (const std::uint64_t key : slots_) {
      if (key == kEmptyPacked) continue;
      std::size_t idx = HashPacked(key) & next_mask;
      while (next[idx] != kEmptyPacked) idx = (idx + 1U) & next_mask;
      next[idx] = key;
    }
    slots_.swap(next);
    mask_ = next_mask;
  }

  std::vector<std::uint64_t> slots_;
  std::size_t mask_{0};
  std::size_t size_{0};
};

class FlatVoxelCountMap {
 public:
  struct Entry {
    std::uint64_t key{kEmptyPacked};
    std::uint32_t count{0};
  };

  void reserve(std::size_t expected) {
    if (expected == 0U) return;
    const std::size_t needed = NextPow2(expected * 2U);
    if (needed > slots_.size()) rehash(needed);
  }

  void increment(std::uint64_t key, std::uint32_t max_count) {
    if (slots_.empty() || (size_ + 1U) * 10U >= slots_.size() * 6U) {
      rehash(slots_.empty() ? 256U : slots_.size() * 2U);
    }
    std::size_t idx = HashPacked(key) & mask_;
    for (;;) {
      auto & slot = slots_[idx];
      if (slot.key == key) {
        if (slot.count < max_count) ++slot.count;
        return;
      }
      if (slot.key == kEmptyPacked) {
        slot.key = key;
        slot.count = 1U;
        ++size_;
        return;
      }
      idx = (idx + 1U) & mask_;
    }
  }

  const std::vector<Entry> & slots() const noexcept { return slots_; }

 private:
  void rehash(std::size_t new_cap) {
    std::vector<Entry> next(new_cap);
    const std::size_t next_mask = new_cap - 1U;
    for (const auto & slot : slots_) {
      if (slot.key == kEmptyPacked) continue;
      std::size_t idx = HashPacked(slot.key) & next_mask;
      while (next[idx].key != kEmptyPacked) idx = (idx + 1U) & next_mask;
      next[idx] = slot;
    }
    slots_.swap(next);
    mask_ = next_mask;
  }

  std::vector<Entry> slots_;
  std::size_t mask_{0};
  std::size_t size_{0};
};

class FlatColumnMinMap {
 public:
  void reserve(std::size_t expected) {
    if (expected == 0U) return;
    const std::size_t needed = NextPow2(expected * 2U);
    if (needed > slots_.size()) rehash(needed);
  }

  void updateMin(std::uint64_t col, unsigned int z) {
    if (slots_.empty() || (size_ + 1U) * 10U >= slots_.size() * 6U) {
      rehash(slots_.empty() ? 64U : slots_.size() * 2U);
    }
    std::size_t idx = HashPacked(col) & mask_;
    for (;;) {
      auto & slot = slots_[idx];
      if (slot.col == col) {
        if (z < slot.min_z) slot.min_z = z;
        return;
      }
      if (slot.col == kEmptyPacked) {
        slot.col = col;
        slot.min_z = z;
        ++size_;
        return;
      }
      idx = (idx + 1U) & mask_;
    }
  }

  bool findMin(std::uint64_t col, unsigned int & out_z) const noexcept {
    if (size_ == 0U) return false;
    std::size_t idx = HashPacked(col) & mask_;
    for (;;) {
      const auto & slot = slots_[idx];
      if (slot.col == col) {
        out_z = slot.min_z;
        return true;
      }
      if (slot.col == kEmptyPacked) return false;
      idx = (idx + 1U) & mask_;
    }
  }

 private:
  struct Slot {
    std::uint64_t col{kEmptyPacked};
    unsigned int min_z{0};
  };

  void rehash(std::size_t new_cap) {
    std::vector<Slot> next(new_cap);
    const std::size_t next_mask = new_cap - 1U;
    for (const auto & slot : slots_) {
      if (slot.col == kEmptyPacked) continue;
      std::size_t idx = HashPacked(slot.col) & next_mask;
      while (next[idx].col != kEmptyPacked) idx = (idx + 1U) & next_mask;
      next[idx] = slot;
    }
    slots_.swap(next);
    mask_ = next_mask;
  }

  std::vector<Slot> slots_;
  std::size_t mask_{0};
  std::size_t size_{0};
};

inline bool BuildFlatSet(
  const std::unordered_set<VoxelKey, VoxelKeyHash> & keys,
  FlatVoxelSet & out) {
  out.reserve(keys.size());
  for (const auto & key : keys) {
    if (!FitsPacked(key)) return false;
    out.insert(PackVoxel(key.x, key.y, key.z));
  }
  return true;
}

inline octomap::OcTreeKey ToOctoKey(unsigned int x, unsigned int y, unsigned int z) noexcept {
  octomap::OcTreeKey octo_key;
  octo_key.k[0] = static_cast<octomap::key_type>(x);
  octo_key.k[1] = static_cast<octomap::key_type>(y);
  octo_key.k[2] = static_cast<octomap::key_type>(z);
  return octo_key;
}

}  // namespace detail

inline void markFreeEnvelope(
  octomap::OcTree & tree,
  const VoxelKey & key,
  int layers,
  int dilation,
  const std::unordered_set<VoxelKey, VoxelKeyHash> & occupied_keys,
  bool lazy_eval = true)
{
  if (layers <= 0 || dilation < 0) {
    return;
  }
  const auto max_key = static_cast<long long>(std::numeric_limits<unsigned int>::max());
  for (int dx = -dilation; dx <= dilation; ++dx) {
    for (int dy = -dilation; dy <= dilation; ++dy) {
      for (int dz = 1; dz <= layers; ++dz) {
        const long long x = static_cast<long long>(key.x) + dx;
        const long long y = static_cast<long long>(key.y) + dy;
        const long long z = static_cast<long long>(key.z) + dz;
        if (x < 0 || y < 0 || z < 0 || x > max_key || y > max_key || z > max_key) {
          continue;
        }
        VoxelKey free_key{
          static_cast<unsigned int>(x),
          static_cast<unsigned int>(y),
          static_cast<unsigned int>(z)};
        if (occupied_keys.count(free_key)) {
          continue;
        }
        tree.updateNode(detail::ToOctoKey(free_key.x, free_key.y, free_key.z), false, lazy_eval);
      }
    }
  }
}

// Batched free-envelope marking across overlapping support keys. Deduplicates
// tree writes into one lazy update per unique voxel while preserving exact
// multi-hit miss log-odds, then refreshes inner occupancy and prunes once.
inline void markFreeEnvelopes(
  octomap::OcTree & tree,
  const std::unordered_set<VoxelKey, VoxelKeyHash> & support_keys,
  int layers,
  int dilation,
  const std::unordered_set<VoxelKey, VoxelKeyHash> & occupied_keys)
{
  if (layers <= 0 || dilation < 0 || support_keys.empty()) {
    return;
  }
  const float miss_log = tree.getProbMissLog();
  const float min_log = tree.getClampingThresMinLog();
  const float max_log = tree.getClampingThresMaxLog();
  const bool monotonic_miss = miss_log < 0.0F;
  std::uint32_t max_steps = 1U;
  std::vector<float> miss_deltas;
  if (monotonic_miss) {
    const double span = std::max(0.0, static_cast<double>(max_log) - static_cast<double>(min_log));
    max_steps = static_cast<std::uint32_t>(
        std::max(1.0, std::ceil(span / static_cast<double>(-miss_log)) + 1.0));
    miss_deltas.resize(static_cast<std::size_t>(max_steps) + 1U, 0.0F);
    for (std::uint32_t c = 1U; c <= max_steps; ++c) {
      miss_deltas[c] = miss_deltas[c - 1U] + miss_log;
    }
  } else {
    max_steps = std::numeric_limits<std::uint32_t>::max();
  }

  detail::FlatVoxelSet flat_occupied;
  bool use_flat = detail::BuildFlatSet(occupied_keys, flat_occupied);
  const auto max_packed = static_cast<long long>(detail::kMaxPackedCoord);
  if (use_flat) {
    for (const auto & key : support_keys) {
      if (static_cast<long long>(key.x) + dilation > max_packed ||
          static_cast<long long>(key.y) + dilation > max_packed ||
          static_cast<long long>(key.z) + layers > max_packed) {
        use_flat = false;
        break;
      }
    }
  }

  const auto apply_free = [&](const octomap::OcTreeKey & octo_key, std::uint32_t count) {
    if (monotonic_miss) {
      tree.updateNode(octo_key, miss_deltas[std::min(count, max_steps)], true);
    } else {
      for (std::uint32_t i = 0U; i < count; ++i) {
        tree.updateNode(octo_key, false, true);
      }
    }
  };

  const auto max_key = static_cast<long long>(std::numeric_limits<unsigned int>::max());
  if (use_flat) {
    detail::FlatVoxelCountMap counts;
    counts.reserve(support_keys.size() * static_cast<std::size_t>(layers));
    for (const auto & key : support_keys) {
      for (int dx = -dilation; dx <= dilation; ++dx) {
        const long long x = static_cast<long long>(key.x) + dx;
        if (x < 0 || x > max_packed) continue;
        for (int dy = -dilation; dy <= dilation; ++dy) {
          const long long y = static_cast<long long>(key.y) + dy;
          if (y < 0 || y > max_packed) continue;
          for (int dz = 1; dz <= layers; ++dz) {
            const long long z = static_cast<long long>(key.z) + dz;
            if (z < 0 || z > max_packed) continue;
            const std::uint64_t packed = detail::PackVoxel(
                static_cast<unsigned int>(x),
                static_cast<unsigned int>(y),
                static_cast<unsigned int>(z));
            if (flat_occupied.contains(packed)) continue;
            counts.increment(packed, max_steps);
          }
        }
      }
    }
    for (const auto & slot : counts.slots()) {
      if (slot.key == detail::kEmptyPacked) continue;
      const auto x = static_cast<unsigned int>((slot.key >> 42U) & detail::kMaxPackedCoord);
      const auto y = static_cast<unsigned int>((slot.key >> 21U) & detail::kMaxPackedCoord);
      const auto z = static_cast<unsigned int>(slot.key & detail::kMaxPackedCoord);
      apply_free(detail::ToOctoKey(x, y, z), slot.count);
    }
  } else {
    std::unordered_map<VoxelKey, std::uint32_t, VoxelKeyHash> counts;
    counts.reserve(support_keys.size() * static_cast<std::size_t>(layers));
    for (const auto & key : support_keys) {
      for (int dx = -dilation; dx <= dilation; ++dx) {
        for (int dy = -dilation; dy <= dilation; ++dy) {
          for (int dz = 1; dz <= layers; ++dz) {
            const long long x = static_cast<long long>(key.x) + dx;
            const long long y = static_cast<long long>(key.y) + dy;
            const long long z = static_cast<long long>(key.z) + dz;
            if (x < 0 || y < 0 || z < 0 || x > max_key || y > max_key || z > max_key) {
              continue;
            }
            const VoxelKey free_key{
              static_cast<unsigned int>(x),
              static_cast<unsigned int>(y),
              static_cast<unsigned int>(z)};
            if (occupied_keys.count(free_key)) continue;
            auto & c = counts[free_key];
            if (c < max_steps) ++c;
          }
        }
      }
    }
    for (const auto & [free_key, count] : counts) {
      apply_free(detail::ToOctoKey(free_key.x, free_key.y, free_key.z), count);
    }
  }
  tree.updateInnerOccupancy();
  tree.prune();
}

inline std::unordered_set<VoxelKey, VoxelKeyHash> horizontalSupportKeys(
  const std::unordered_set<VoxelKey, VoxelKeyHash> & occupied)
{
  std::unordered_set<VoxelKey, VoxelKeyHash> supports;
  supports.reserve(occupied.size());
  constexpr int kVerticalTolerance = 1;
  const auto max_key = static_cast<long long>(std::numeric_limits<unsigned int>::max());

  detail::FlatVoxelSet flat_occupied;
  const bool use_flat = detail::BuildFlatSet(occupied, flat_occupied);

  auto contains = [&](const VoxelKey & key, int dx, int dy, int dz) {
    const long long x = static_cast<long long>(key.x) + dx;
    const long long y = static_cast<long long>(key.y) + dy;
    const long long z = static_cast<long long>(key.z) + dz;
    if (x < 0 || y < 0 || z < 0 || x > max_key || y > max_key || z > max_key) {
      return false;
    }
    if (use_flat) {
      const auto max_packed = static_cast<long long>(detail::kMaxPackedCoord);
      if (x > max_packed || y > max_packed || z > max_packed) {
        return false;
      }
      return flat_occupied.contains(detail::PackVoxel(
          static_cast<unsigned int>(x),
          static_cast<unsigned int>(y),
          static_cast<unsigned int>(z)));
    }
    return occupied.count(VoxelKey{
      static_cast<unsigned int>(x),
      static_cast<unsigned int>(y),
      static_cast<unsigned int>(z)}) > 0;
  };

  auto hasDirection = [&](const VoxelKey & key, int axis_x, int axis_y) {
    // Support padding needs a locally connected, exposed surface. Distant
    // probes can join opposite corridor walls and inflate their interiors.
    for (int dz = -kVerticalTolerance; dz <= kVerticalTolerance; ++dz) {
      if (contains(key, axis_x, axis_y, dz) &&
          !contains(key, axis_x, axis_y, dz + 1)) {
        return true;
      }
    }
    return false;
  };

  for (const auto & key : occupied) {
    if (contains(key, 0, 0, 1)) {
      continue;
    }
    int directions = 0;
    directions += hasDirection(key, 1, 0) ? 1 : 0;
    directions += hasDirection(key, -1, 0) ? 1 : 0;
    directions += hasDirection(key, 0, 1) ? 1 : 0;
    directions += hasDirection(key, 0, -1) ? 1 : 0;
    if (directions >= 3) {
      supports.insert(key);
    }
  }
  return supports;
}

template <typename Point>
std::unordered_set<VoxelKey, VoxelKeyHash> buildOccupiedKeys(
  const std::vector<Point> & points,
  octomap::OcTree & tree,
  int support_dilation_cells,
  std::unordered_set<VoxelKey, VoxelKeyHash> & support_keys)
{
  std::unordered_set<VoxelKey, VoxelKeyHash> occupied;
  occupied.reserve(points.size());
  // Saved SLAM maps are already voxel-sampled and pruned. Point multiplicity
  // no longer measures repeated observations; filtering it erases real surfaces.
  for (const Point & point : points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    octomap::OcTreeKey raw_key;
    if (!tree.coordToKeyChecked(point.x, point.y, point.z, raw_key)) {
      continue;
    }
    occupied.insert(VoxelKey{raw_key.k[0], raw_key.k[1], raw_key.k[2]});
  }

  support_keys = horizontalSupportKeys(occupied);
  if (support_dilation_cells <= 0 || occupied.empty()) {
    return occupied;
  }

  std::unordered_set<VoxelKey, VoxelKeyHash> dilated = occupied;
  detail::FlatVoxelSet flat_occupied;
  const bool use_flat = detail::BuildFlatSet(occupied, flat_occupied);
  detail::FlatColumnMinMap column_lowest_flat;
  std::unordered_map<VoxelKey, unsigned int, VoxelKeyHash> column_lowest_map;
  if (use_flat) {
    column_lowest_flat.reserve(occupied.size());
    for (const auto & key : occupied) {
      column_lowest_flat.updateMin(detail::PackColumn(key.x, key.y), key.z);
    }
  } else {
    column_lowest_map.reserve(occupied.size());
    for (const auto & key : occupied) {
      const VoxelKey column{key.x, key.y, 0};
      const auto inserted = column_lowest_map.emplace(column, key.z);
      if (!inserted.second) inserted.first->second = std::min(inserted.first->second, key.z);
    }
  }
  const int dilation = std::max(0, support_dilation_cells);
  const auto max_key = static_cast<long long>(std::numeric_limits<unsigned int>::max());
  std::vector<VoxelKey> support_seeds(support_keys.begin(), support_keys.end());
  for (const auto & key : support_seeds) {
    for (int dx = -dilation; dx <= dilation; ++dx) {
      for (int dy = -dilation; dy <= dilation; ++dy) {
        const long long x = static_cast<long long>(key.x) + dx;
        const long long y = static_cast<long long>(key.y) + dy;
        const long long z = static_cast<long long>(key.z);
        if (x < 0 || y < 0 || z < 0 || x > max_key || y > max_key || z > max_key) {
          continue;
        }
        const VoxelKey dilated_key{
          static_cast<unsigned int>(x),
          static_cast<unsigned int>(y),
          static_cast<unsigned int>(z)};
        // Fill sampling gaps, not a second surface above observed lower ground.
        // Otherwise a table or step top grows sideways into a walkable aisle.
        // Original occupied voxels remain untouched, including upper floors.
        if (use_flat) {
          if (detail::FitsPacked(dilated_key)) {
            const std::uint64_t packed =
                detail::PackVoxel(dilated_key.x, dilated_key.y, dilated_key.z);
            unsigned int lower_z = 0U;
            if (!flat_occupied.contains(packed) &&
                column_lowest_flat.findMin(detail::PackColumn(dilated_key.x, dilated_key.y), lower_z) &&
                static_cast<long long>(lower_z) < z) {
              continue;
            }
          }
        } else {
          const auto lower = column_lowest_map.find({dilated_key.x, dilated_key.y, 0});
          if (!occupied.count(dilated_key) && lower != column_lowest_map.end() &&
              static_cast<long long>(lower->second) < z) {
            continue;
          }
        }
        dilated.insert(dilated_key);
        support_keys.insert(dilated_key);
      }
    }
  }
  return dilated;
}

}  // namespace lingtu::maps::sampled_octomap
