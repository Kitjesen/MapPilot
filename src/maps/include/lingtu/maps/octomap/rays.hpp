#pragma once
#include "lingtu/maps/io/scans.hpp"
#include "lingtu/maps/io/pcd.hpp"
#include "lingtu/maps/legacy/ground_surface.hpp"
#include <octomap/OcTree.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

namespace lingtu::maps {

inline std::size_t OccupiedVoxelCount(const octomap::OcTree& tree) {
  std::size_t count=0;
  for (auto it=tree.begin_leafs(),end=tree.end_leafs();it!=end;++it) {
    if (!tree.isNodeOccupied(*it)) continue;
    const auto side=static_cast<std::size_t>(std::llround(it.getSize()/tree.getResolution()));
    count+=side*side*side;
  }
  return count;
}

// Near its endpoint a ray grazing a floor stays within one voxel of the
// surface: from a sensor 0.4 m up, a 5 cm cell for the last metre of a ray that
// lands 8 m away. OctoMap marks those surface cells free although the ray never
// passed below the surface.
inline constexpr double kGrazingGuardM = 1.0;
// Match prune's metric endpoint confirmation across voxel boundaries.
inline constexpr double kRetainedEndpointMatchM = 0.05;

struct SavedRayOctomapStats {
  std::size_t valid_endpoints{0};
  std::size_t retained_endpoints{0};
  std::size_t dropped_endpoints{0};
  std::size_t free_updates{0};
  std::size_t hit_updates{0};
  std::size_t guarded_miss_suppressions{0};
  std::size_t surface_guarded_miss_suppressions{0};

  [[nodiscard]] std::size_t inserted_points() const noexcept {
    return retained_endpoints;
  }
};

namespace saved_ray_detail {
inline constexpr double kSurfaceRadiusM = 0.30;
inline constexpr double kSurfaceToleranceM = 0.04;
using Bucket = std::array<std::int64_t, 3>;

static_assert(sizeof(octomap::key_type) == 2U, "octomap::key_type must be 16-bit");

inline std::uint64_t PackKey(const octomap::OcTreeKey& key) noexcept {
  return (static_cast<std::uint64_t>(key[0]) << 32U) |
         (static_cast<std::uint64_t>(key[1]) << 16U) |
         static_cast<std::uint64_t>(key[2]);
}

inline octomap::OcTreeKey UnpackKey(std::uint64_t packed) noexcept {
  return octomap::OcTreeKey(
      static_cast<octomap::key_type>((packed >> 32U) & 0xFFFFU),
      static_cast<octomap::key_type>((packed >> 16U) & 0xFFFFU),
      static_cast<octomap::key_type>(packed & 0xFFFFU));
}

inline std::size_t HashU64(std::uint64_t value) noexcept {
  value ^= value >> 33U;
  value *= 0xff51afd7ed558ccdULL;
  value ^= value >> 33U;
  return static_cast<std::size_t>(value);
}

inline std::size_t HashBucket(const Bucket& bucket) noexcept {
  std::uint64_t h = static_cast<std::uint64_t>(bucket[0]) * 0x9e3779b97f4a7c15ULL;
  h ^= static_cast<std::uint64_t>(bucket[1]) * 0xbf58476d1ce4e5b9ULL;
  h ^= static_cast<std::uint64_t>(bucket[2]) * 0x94d049bb133111ebULL;
  return HashU64(h);
}

inline std::size_t NextPow2(std::size_t n) noexcept {
  std::size_t cap = 16U;
  while (cap < n) cap <<= 1U;
  return cap;
}

// Flat open-addressed set for packed 48-bit OcTreeKeys (UINT64_MAX sentinel).
class FlatKeySet {
 public:
  static constexpr std::uint64_t kEmpty = ~std::uint64_t{0};

  void reserve(std::size_t expected) {
    if (expected == 0U) return;
    const std::size_t needed = NextPow2(expected * 2U);
    if (needed > slots_.size()) rehash(needed);
  }

  bool insert(std::uint64_t key) {
    if (slots_.empty() || (size_ + 1U) * 10U >= slots_.size() * 6U) {
      rehash(slots_.empty() ? 64U : slots_.size() * 2U);
    }
    std::size_t idx = HashU64(key) & mask_;
    for (;;) {
      const std::uint64_t cur = slots_[idx];
      if (cur == key) return false;
      if (cur == kEmpty) {
        slots_[idx] = key;
        ++size_;
        return true;
      }
      idx = (idx + 1U) & mask_;
    }
  }

  bool contains(std::uint64_t key) const noexcept {
    if (size_ == 0U) return false;
    std::size_t idx = HashU64(key) & mask_;
    for (;;) {
      const std::uint64_t cur = slots_[idx];
      if (cur == key) return true;
      if (cur == kEmpty) return false;
      idx = (idx + 1U) & mask_;
    }
  }

  bool empty() const noexcept { return size_ == 0U; }
  std::size_t size() const noexcept { return size_; }

  template <class Fn>
  void forEach(Fn&& fn) const {
    for (const std::uint64_t key : slots_) {
      if (key != kEmpty) fn(key);
    }
  }

 private:
  void rehash(std::size_t new_cap) {
    std::vector<std::uint64_t> next(new_cap, kEmpty);
    const std::size_t next_mask = new_cap - 1U;
    for (const std::uint64_t key : slots_) {
      if (key == kEmpty) continue;
      std::size_t idx = HashU64(key) & next_mask;
      while (next[idx] != kEmpty) idx = (idx + 1U) & next_mask;
      next[idx] = key;
    }
    slots_.swap(next);
    mask_ = next_mask;
  }

  std::vector<std::uint64_t> slots_;
  std::size_t mask_{0};
  std::size_t size_{0};
};

// Generation-stamped flat set: O(1) clear per scan with zero reallocations.
class GenKeySet {
 public:
  void clear() noexcept {
    keys_.clear();
    if (++gen_ == 0U) {
      for (auto& slot : slots_) slot.gen = 0U;
      gen_ = 1U;
    }
  }

  bool insert(std::uint64_t key) {
    if (slots_.empty() || (keys_.size() + 1U) * 10U >= slots_.size() * 6U) {
      rehash(slots_.empty() ? 256U : slots_.size() * 2U);
    }
    std::size_t idx = HashU64(key) & mask_;
    for (;;) {
      auto& slot = slots_[idx];
      if (slot.gen != gen_) {
        slot.key = key;
        slot.gen = gen_;
        keys_.push_back(key);
        return true;
      }
      if (slot.key == key) return false;
      idx = (idx + 1U) & mask_;
    }
  }

  bool contains(std::uint64_t key) const noexcept {
    if (keys_.empty()) return false;
    std::size_t idx = HashU64(key) & mask_;
    while (slots_[idx].gen == gen_) {
      if (slots_[idx].key == key) return true;
      idx = (idx + 1U) & mask_;
    }
    return false;
  }

  const std::vector<std::uint64_t>& keys() const noexcept { return keys_; }

 private:
  struct Slot {
    std::uint64_t key{0};
    std::uint32_t gen{0};
  };

  void rehash(std::size_t new_cap) {
    std::vector<Slot> next(new_cap);
    const std::size_t next_mask = new_cap - 1U;
    for (const std::uint64_t key : keys_) {
      std::size_t idx = HashU64(key) & next_mask;
      while (next[idx].gen != 0U) idx = (idx + 1U) & next_mask;
      next[idx] = Slot{key, 1U};
    }
    slots_.swap(next);
    mask_ = next_mask;
    gen_ = 1U;
  }

  std::vector<Slot> slots_;
  std::vector<std::uint64_t> keys_;
  std::size_t mask_{0};
  std::uint32_t gen_{1};
};

// Structure-of-arrays flat map keyed by packed 48-bit OcTreeKey so ray misses
// touch only a compact 8-byte key array.
template <typename Value>
class FlatKeyMap {
 public:
  static constexpr std::uint64_t kEmpty = ~std::uint64_t{0};

  Value* find(std::uint64_t key) noexcept {
    if (values_.empty()) return nullptr;
    std::size_t idx = HashU64(key) & mask_;
    for (;;) {
      const std::uint64_t cur = slot_keys_[idx];
      if (cur == key) return &values_[slot_vals_[idx]];
      if (cur == kEmpty) return nullptr;
      idx = (idx + 1U) & mask_;
    }
  }

  void tryEmplace(std::uint64_t key, const Value& value) {
    if (slot_keys_.empty() || (values_.size() + 1U) * 10U >= slot_keys_.size() * 6U) {
      rehash(slot_keys_.empty() ? 256U : slot_keys_.size() * 2U);
    }
    std::size_t idx = HashU64(key) & mask_;
    for (;;) {
      const std::uint64_t cur = slot_keys_[idx];
      if (cur == key) return;
      if (cur == kEmpty) {
        slot_keys_[idx] = key;
        slot_vals_[idx] = static_cast<std::uint32_t>(values_.size());
        values_.push_back(value);
        return;
      }
      idx = (idx + 1U) & mask_;
    }
  }

 private:
  void rehash(std::size_t new_cap) {
    std::vector<std::uint64_t> next_keys(new_cap, kEmpty);
    std::vector<std::uint32_t> next_vals(new_cap, 0U);
    const std::size_t next_mask = new_cap - 1U;
    for (std::size_t i = 0; i < slot_keys_.size(); ++i) {
      const std::uint64_t key = slot_keys_[i];
      if (key == kEmpty) continue;
      std::size_t idx = HashU64(key) & next_mask;
      while (next_keys[idx] != kEmpty) idx = (idx + 1U) & next_mask;
      next_keys[idx] = key;
      next_vals[idx] = slot_vals_[i];
    }
    slot_keys_.swap(next_keys);
    slot_vals_.swap(next_vals);
    mask_ = next_mask;
  }

  std::vector<std::uint64_t> slot_keys_;
  std::vector<std::uint32_t> slot_vals_;
  std::vector<Value> values_;
  std::size_t mask_{0};
};

class BucketRangeMap {
 public:
  struct Slot {
    Bucket key{};
    std::uint32_t begin{0};
    std::uint32_t count{0};
  };

  void build(const std::vector<Slot>& ranges) {
    slots_.clear();
    mask_ = 0U;
    if (ranges.empty()) return;
    const std::size_t cap = NextPow2(ranges.size() * 2U);
    slots_.assign(cap, Slot{});
    mask_ = cap - 1U;
    for (const auto& range : ranges) {
      std::size_t idx = HashBucket(range.key) & mask_;
      while (slots_[idx].count != 0U) idx = (idx + 1U) & mask_;
      slots_[idx] = range;
    }
  }

  const Slot* find(const Bucket& bucket) const noexcept {
    if (slots_.empty()) return nullptr;
    std::size_t idx = HashBucket(bucket) & mask_;
    while (slots_[idx].count != 0U) {
      if (slots_[idx].key == bucket) return &slots_[idx];
      idx = (idx + 1U) & mask_;
    }
    return nullptr;
  }

 private:
  std::vector<Slot> slots_;
  std::size_t mask_{0};
};

inline Bucket MatchBucket(const PointXyz& p) {
  return {static_cast<std::int64_t>(std::floor(p.x / kRetainedEndpointMatchM)),
          static_cast<std::int64_t>(std::floor(p.y / kRetainedEndpointMatchM)),
          static_cast<std::int64_t>(std::floor(p.z / kRetainedEndpointMatchM))};
}

inline Bucket SurfaceBucket(const PointXyz& p) {
  return {static_cast<std::int64_t>(std::floor(p.x / kSurfaceRadiusM)),
          static_cast<std::int64_t>(std::floor(p.y / kSurfaceRadiusM)),
          static_cast<std::int64_t>(std::floor(p.z / kSurfaceRadiusM))};
}

class RetainedPointIndex {
 public:
  explicit RetainedPointIndex(const std::vector<PointXyz>& points,
                              const octomap::OcTree& tree) {
    struct Entry {
      Bucket bucket;
      std::size_t index;
    };
    std::vector<Entry> entries;
    entries.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
      const auto& p = points[i];
      octomap::OcTreeKey key;
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
          tree.coordToKeyChecked(p.x, p.y, p.z, key)) {
        entries.push_back({MatchBucket(p), i});
      }
    }
    std::sort(entries.begin(), entries.end(), [](const Entry& a, const Entry& b) {
      return a.bucket < b.bucket || (a.bucket == b.bucket && a.index < b.index);
    });

    match_points_.reserve(entries.size());
    std::vector<BucketRangeMap::Slot> match_ranges;
    std::vector<Entry> surface_entries;
    surface_entries.reserve(entries.size());
    for (std::size_t i = 0; i < entries.size();) {
      const Bucket bucket = entries[i].bucket;
      const auto begin = static_cast<std::uint32_t>(match_points_.size());
      // Keep the lowest source index per unique MatchBucket for surface fitting.
      surface_entries.push_back({SurfaceBucket(points[entries[i].index]), entries[i].index});
      while (i < entries.size() && entries[i].bucket == bucket) {
        match_points_.push_back(points[entries[i].index]);
        ++i;
      }
      const auto count = static_cast<std::uint32_t>(match_points_.size()) - begin;
      match_ranges.push_back({bucket, begin, count});
    }
    match_map_.build(match_ranges);

    std::sort(surface_entries.begin(), surface_entries.end(), [](const Entry& a, const Entry& b) {
      return a.bucket < b.bucket || (a.bucket == b.bucket && a.index < b.index);
    });
    surface_points_.reserve(surface_entries.size());
    std::vector<BucketRangeMap::Slot> surface_ranges;
    for (std::size_t i = 0; i < surface_entries.size();) {
      const Bucket bucket = surface_entries[i].bucket;
      const auto begin = static_cast<std::uint32_t>(surface_points_.size());
      while (i < surface_entries.size() && surface_entries[i].bucket == bucket) {
        surface_points_.push_back(points[surface_entries[i].index]);
        ++i;
      }
      const auto count = static_cast<std::uint32_t>(surface_points_.size()) - begin;
      surface_ranges.push_back({bucket, begin, count});
    }
    surface_map_.build(surface_ranges);
  }

  bool Matches(const octomap::point3d& end) const {
    const auto center = MatchBucket({end.x(), end.y(), end.z()});
    constexpr double kMatchRadiusSq = kRetainedEndpointMatchM * kRetainedEndpointMatchM;
    const auto check_bucket = [&](const Bucket& bucket) -> bool {
      const auto* slot = match_map_.find(bucket);
      if (slot == nullptr) return false;
      const std::size_t end_idx = static_cast<std::size_t>(slot->begin) + slot->count;
      for (std::size_t idx = slot->begin; idx < end_idx; ++idx) {
        const auto& p = match_points_[idx];
        const double x = static_cast<double>(p.x) - end.x();
        const double y = static_cast<double>(p.y) - end.y();
        const double z = static_cast<double>(p.z) - end.z();
        if (x * x + y * y + z * z <= kMatchRadiusSq) return true;
      }
      return false;
    };
    if (check_bucket(center)) return true;
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy)
        for (int dz = -1; dz <= 1; ++dz) {
          if (dx == 0 && dy == 0 && dz == 0) continue;
          if (check_bucket({center[0] + dx, center[1] + dy, center[2] + dz})) return true;
        }
    return false;
  }

  template <class Visitor>
  void VisitSurfaceNeighbors(const PointXyz& anchor, Visitor visit) const {
    const auto center = SurfaceBucket(anchor);
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy)
        for (int dz = -1; dz <= 1; ++dz) {
          const Bucket bucket{center[0] + dx, center[1] + dy, center[2] + dz};
          const auto* slot = surface_map_.find(bucket);
          if (slot == nullptr) continue;
          const std::size_t end_idx = static_cast<std::size_t>(slot->begin) + slot->count;
          for (std::size_t idx = slot->begin; idx < end_idx; ++idx) visit(surface_points_[idx]);
        }
  }

 private:
  std::vector<PointXyz> match_points_;
  BucketRangeMap match_map_;
  std::vector<PointXyz> surface_points_;
  BucketRangeMap surface_map_;
};

struct MeasuredSurface {
  PointXyz anchor;
  layers::ground_detail::Plane plane;
  double normal_length{0.0};
  bool checked{false};
};

struct FitScratch {
  struct ColumnSample {
    std::int64_t cx{0};
    std::int64_t cy{0};
    std::uint32_t seq{0};
    double abs_z{0.0};
    PointXyz point;
  };
  std::vector<ColumnSample> samples;
  std::vector<layers::ground_detail::Point> points;
  std::vector<layers::ground_detail::Point> inliers;
};

inline void FitSurface(MeasuredSurface& surface, const RetainedPointIndex& index,
                       FitScratch& scratch) {
  surface.checked = true;
  // One observed XY column gets one vote. Choose the height closest to this
  // measured hit so another floor at the same XY is not averaged into it.
  scratch.samples.clear();
  std::uint32_t seq = 0U;
  constexpr double kSurfaceRadiusSq = kSurfaceRadiusM * kSurfaceRadiusM;
  index.VisitSurfaceNeighbors(surface.anchor, [&](const PointXyz& p) {
    const double x = p.x - surface.anchor.x;
    const double y = p.y - surface.anchor.y;
    const double z = p.z - surface.anchor.z;
    if (x * x + y * y + z * z > kSurfaceRadiusSq) return;
    scratch.samples.push_back({
        static_cast<std::int64_t>(std::floor(p.x / kRetainedEndpointMatchM)),
        static_cast<std::int64_t>(std::floor(p.y / kRetainedEndpointMatchM)),
        seq++,
        std::abs(z),
        p});
  });
  if (scratch.samples.size() < 6U) return;
  // Sort by (cx, cy, seq) so ties preserve first-visited order and final points
  // feed Fit() in the exact same column order as std::map.
  std::sort(scratch.samples.begin(), scratch.samples.end(),
            [](const FitScratch::ColumnSample& a, const FitScratch::ColumnSample& b) {
              if (a.cx != b.cx) return a.cx < b.cx;
              if (a.cy != b.cy) return a.cy < b.cy;
              return a.seq < b.seq;
            });
  scratch.points.clear();
  for (std::size_t i = 0; i < scratch.samples.size();) {
    std::size_t best = i;
    std::size_t j = i + 1U;
    while (j < scratch.samples.size() &&
           scratch.samples[j].cx == scratch.samples[i].cx &&
           scratch.samples[j].cy == scratch.samples[i].cy) {
      if (scratch.samples[j].abs_z < scratch.samples[best].abs_z) best = j;
      ++j;
    }
    const auto& p = scratch.samples[best].point;
    const double x = p.x - surface.anchor.x;
    const double y = p.y - surface.anchor.y;
    scratch.points.push_back({x, y, p.z - surface.anchor.z, 0, 0, {}});
    i = j;
  }
  if (scratch.points.size() < 6U) return;
  // Remove returns outside the existing 4 cm surface band, then refit only
  // that height layer. Every iteration removes evidence; it cannot grow a
  // plane into a different level or turn a line into an area patch.
  layers::ground_detail::Plane plane;
  double normal_length = 1.0;
  while (scratch.points.size() >= 6U) {
    plane = layers::ground_detail::Fit(scratch.points);
    if (!plane.valid || std::abs(plane.z) > kSurfaceToleranceM) return;
    normal_length = std::sqrt(1.0 + plane.x * plane.x + plane.y * plane.y);
    scratch.inliers.clear();
    for (const auto& p : scratch.points) {
      if (std::abs(p.z - plane.At(p.x, p.y)) / normal_length <= kSurfaceToleranceM) {
        scratch.inliers.push_back(p);
      }
    }
    if (scratch.inliers.size() == scratch.points.size()) break;
    scratch.points.swap(scratch.inliers);
  }
  if (scratch.points.size() < 6U) return;
  double mx = 0.0, my = 0.0;
  for (const auto& p : scratch.points) {
    mx += p.x;
    my += p.y;
  }
  mx /= scratch.points.size();
  my /= scratch.points.size();
  double xx = 0.0, yy = 0.0, xy = 0.0;
  for (const auto& p : scratch.points) {
    xx += (p.x - mx) * (p.x - mx);
    yy += (p.y - my) * (p.y - my);
    xy += (p.x - mx) * (p.y - my);
  }
  // A line of returns cannot establish the orientation of a surface patch.
  if ((xx + yy - std::hypot(xx - yy, 2.0 * xy)) / (2.0 * scratch.points.size()) < .001) return;
  surface.plane = plane;
  surface.normal_length = normal_length;
}

inline void FitSurface(MeasuredSurface& surface, const RetainedPointIndex& index) {
  FitScratch scratch;
  FitSurface(surface, index, scratch);
}

inline bool RayMissesSurface(const octomap::OcTree& tree, const octomap::OcTreeKey& key,
                             const octomap::point3d& origin, const octomap::point3d& end,
                             const MeasuredSurface& surface) {
  if (!surface.plane.valid) return false;
  const auto center = tree.keyToCoord(key);
  const double half = .5 * tree.getResolution();
  double enter = 0.0, leave = 1.0;
  for (unsigned axis = 0; axis < 3; ++axis) {
    const double direction = static_cast<double>(end(axis)) - origin(axis);
    const double low = static_cast<double>(center(axis)) - half;
    const double high = static_cast<double>(center(axis)) + half;
    if (std::abs(direction) < 1e-12) {
      if (origin(axis) < low || origin(axis) > high) return false;
      continue;
    }
    double a = (low - origin(axis)) / direction, b = (high - origin(axis)) / direction;
    if (a > b) std::swap(a, b);
    enter = std::max(enter, a);
    leave = std::min(leave, b);
    if (enter > leave) return false;
  }
  const double normal_length = surface.normal_length > 0.0
      ? surface.normal_length
      : std::sqrt(1.0 + surface.plane.x * surface.plane.x + surface.plane.y * surface.plane.y);
  const auto distance = [&](double t) {
    const double x = origin.x() + t * (end.x() - origin.x()) - surface.anchor.x;
    const double y = origin.y() + t * (end.y() - origin.y()) - surface.anchor.y;
    const double z = origin.z() + t * (end.z() - origin.z()) - surface.anchor.z;
    return (z - surface.plane.At(x, y)) / normal_length;
  };
  const auto within_patch = [&](double t) {
    const double x = origin.x() + t * (end.x() - origin.x()) - surface.anchor.x;
    const double y = origin.y() + t * (end.y() - origin.y()) - surface.anchor.y;
    const double z = origin.z() + t * (end.z() - origin.z()) - surface.anchor.z;
    return x * x + y * y + z * z <= kSurfaceRadiusM * kSurfaceRadiusM;
  };
  if (!within_patch(enter) || !within_patch(leave)) return false;
  const double a = distance(enter), b = distance(leave);
  constexpr double margin = kSurfaceToleranceM + 1e-5;
  return (a > margin && b > margin) || (a < -margin && b < -margin);
}
}  // namespace saved_ray_detail

// Replays saved scans into `tree` from their measured sensor origins. The
// cleaned map.pcd decides which endpoints remain static. A removed endpoint
// still contributes the measured free prefix before it, but contributes no
// hit and does not infer anything at or beyond the endpoint. Near every raw
// endpoint, misses against retained same-layer surface cells are suppressed
// using a metric distance. At an already measured retained hit, a local
// surface can also distinguish a long grazing ray from a real crossing;
// ambiguous or unmeasured cells retain ordinary free updates.
// Updates are de-duplicated per scan and measured hits win over misses.
inline SavedRayOctomapStats PopulateSavedRayOctomap(
    octomap::OcTree& tree, const std::filesystem::path& directory,
    const std::vector<PointXyz>& retained_points,
    const std::function<bool()>& cancelled = {}) {
  if (retained_points.empty())
    throw std::runtime_error("saved ray build requires retained map.pcd geometry");
  saved_ray_detail::FlatKeySet retained_keys;
  retained_keys.reserve(retained_points.size());
  for (const auto& point : retained_points) {
    octomap::OcTreeKey key;
    if (std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z) &&
        tree.coordToKeyChecked(point.x, point.y, point.z, key)) {
      retained_keys.insert(saved_ray_detail::PackKey(key));
    }
  }
  if (retained_keys.empty())
    throw std::runtime_error("saved ray build retained map.pcd has no valid OctoMap keys");
  const saved_ray_detail::RetainedPointIndex retained_index(retained_points, tree);
  saved_ray_detail::FlatKeySet guarded;
  guarded.reserve(retained_keys.size() * 4U);
  retained_keys.forEach([&](std::uint64_t packed) {
    const auto key = saved_ray_detail::UnpackKey(packed);
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy) {
        const octomap::OcTreeKey neighbor(
            static_cast<octomap::key_type>(static_cast<int>(key[0]) + dx),
            static_cast<octomap::key_type>(static_cast<int>(key[1]) + dy),
            key[2]);
        guarded.insert(saved_ray_detail::PackKey(neighbor));
      }
  });

  SavedRayOctomapStats stats;
  saved_ray_detail::FlatKeyMap<saved_ray_detail::MeasuredSurface> measured_surfaces;
  saved_ray_detail::GenKeySet free_cells;
  saved_ray_detail::GenKeySet occupied_cells;
  saved_ray_detail::FitScratch fit_scratch;
  octomap::KeyRay ray;
  constexpr double kGrazingGuardSq = kGrazingGuardM * kGrazingGuardM;
  VisitSavedScans(directory, [&](const SavedScan& scan) {
    if (cancelled && cancelled()) throw std::runtime_error("saved ray build cancelled");
    const octomap::point3d origin(scan.origin[0], scan.origin[1], scan.origin[2]);
    // One scan updates each cell once, and its hits win over its misses, as in
    // OcTree::insertPointCloud.
    free_cells.clear();
    occupied_cells.clear();
    for (std::size_t i = 0; i + 2 < scan.xyz.size(); i += 3) {
      const octomap::point3d end(scan.xyz[i], scan.xyz[i + 1], scan.xyz[i + 2]);
      octomap::OcTreeKey key;
      if (!std::isfinite(end.x()) || !std::isfinite(end.y()) || !std::isfinite(end.z()) ||
          !tree.coordToKeyChecked(end, key))
        continue;
      ++stats.valid_endpoints;
      const std::uint64_t packed_key = saved_ray_detail::PackKey(key);
      bool retained_endpoint = retained_keys.contains(packed_key);
      if (!retained_endpoint) {
        // A sampled surface point may be in the adjacent voxel. Confirm the
        // measured endpoint against its position, then keep the real hit key.
        retained_endpoint = retained_index.Matches(end);
      }
      if (!retained_endpoint) {
        ++stats.dropped_endpoints;
      } else {
        ++stats.retained_endpoints;
        occupied_cells.insert(packed_key);
        measured_surfaces.tryEmplace(
            packed_key,
            saved_ray_detail::MeasuredSurface{{end.x(), end.y(), end.z()}, {}, 0.0, false});
      }
      if (!tree.computeRayKeys(origin, end, ray)) continue;
      for (const auto& cell : ray) {
        const std::uint64_t packed_cell = saved_ray_detail::PackKey(cell);
        if (guarded.contains(packed_cell)) {
          const auto delta = tree.keyToCoord(cell) - end;
          if (delta.norm_sq() <= kGrazingGuardSq) {
            ++stats.guarded_miss_suppressions;
            continue;
          }
        }
        if (auto* surface = measured_surfaces.find(packed_cell)) {
          if (!surface->checked) saved_ray_detail::FitSurface(*surface, retained_index, fit_scratch);
          if (saved_ray_detail::RayMissesSurface(tree, cell, origin, end, *surface)) {
            ++stats.surface_guarded_miss_suppressions;
            continue;
          }
        }
        free_cells.insert(packed_cell);
      }
    }
    for (const std::uint64_t packed : free_cells.keys()) {
      if (!occupied_cells.contains(packed)) {
        tree.updateNode(saved_ray_detail::UnpackKey(packed), false, true);
        ++stats.free_updates;
      }
    }
    for (const std::uint64_t packed : occupied_cells.keys()) {
      tree.updateNode(saved_ray_detail::UnpackKey(packed), true, true);
      ++stats.hit_updates;
    }
  });
  if (stats.retained_endpoints == 0U)
    throw std::runtime_error("saved ray build retained map.pcd matched no saved scan endpoints");
  tree.updateInnerOccupancy();
  return stats;
}

inline SavedRayOctomapStats PopulateSavedRayOctomap(
    octomap::OcTree& tree, const std::filesystem::path& directory,
    const std::function<bool()>& cancelled = {}) {
  const auto retained = LoadPcdXyz(directory / "map.pcd");
  if (!retained.ok)
    throw std::runtime_error("saved ray build requires retained map.pcd geometry");
  return PopulateSavedRayOctomap(tree, directory, retained.points, cancelled);
}

}  // namespace lingtu::maps
