#pragma once

#include <lingtu/settings.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include "planning/local/planner.hpp"

namespace lingtu::nav::endpoint {

inline constexpr double kDynamicPredictionHorizonS = 1.0;
inline constexpr std::size_t kMaxDynamicPredictionPoints = 800;

std::size_t appendPredictedObstacleCloud(std::vector<float> &out,
                                         const std::vector<float> &predicted_xyzh,
                                         std::size_t max_prediction_points);

struct MotionLayerConfig {
  double voxel_size_m{::lingtu::settings::local::native_nav::scan_motion_voxel_size_m};
  double decay_s{::lingtu::settings::local::native_nav::live_obstacle_decay_s};
  double inflation_radius_m{0.12};
  double ray_clear_max_range_m{::lingtu::settings::local::native_nav::live_obstacle_ray_clear_max_range_m};
  double ray_clearing_interval_s{::lingtu::settings::local::native_nav::live_obstacle_ray_clearing_interval_s};
  std::size_t max_clearing_rays{::lingtu::settings::local::native_nav::live_obstacle_max_clearing_rays};
  int min_hits{::lingtu::settings::local::native_nav::live_obstacle_min_hits};
  std::uint32_t static_min_frames{3};
  std::uint32_t free_min_frames{2};
  std::uint32_t static_free_min_frames{4};
  std::size_t dynamic_min_cells{::lingtu::settings::local::native_nav::dynamic_min_cells};
  // Frames with cluster-level evidence that occupied returns entered observed free space.
  std::uint32_t dynamic_free_min_frames{3};
  double dynamic_min_speed_mps{::lingtu::settings::local::native_nav::dynamic_min_speed_mps};
  double dynamic_max_speed_mps{2.50};
  double dynamic_max_z_speed_mps{0.75};
  double dynamic_min_dir_cos{0.30};
  double dynamic_min_height_m{0.10};
  double dynamic_max_height_m{2.20};
  std::uint32_t dynamic_confirm_frames{::lingtu::settings::local::native_nav::dynamic_confirm_frames};
  double dynamic_track_ttl_s{0.60};
  double dynamic_match_distance_m{0.50};
  bool ray_clearing_enabled{::lingtu::settings::local::native_nav::live_obstacle_ray_clearing};
};

struct MotionLayerStats {
  std::size_t cells{0};
  std::size_t unknown_cells{0};
  std::size_t free_cells{0};
  std::size_t occupied_cells{0};
  std::size_t static_cells{0};
  std::size_t dynamic_cells{0};
  std::size_t cleared_cells{0};
  std::size_t obstacle_cells{0};
  std::size_t raycast_rays{0};
  std::size_t raycast_voxels{0};
  std::size_t ray_cleared_cells{0};
  std::size_t prune_passes{0};
  std::size_t predicted_points{0};
  std::size_t prediction_clusters{0};
  double prediction_horizon_s{0.0};
};

struct SensorOrigin {
  double x{0.0};
  double y{0.0};
  double z{0.0};
  bool valid{false};
};

enum class MotionCellState {
  Unknown,
  Free,
  Occupied,
  Static,
  Cleared,
};

struct MotionCellQuery {
  MotionCellState state{MotionCellState::Unknown};
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};
  float height{0.0f};
  int hits{0};
  std::uint32_t hit_frames{0};
  std::uint32_t free_frames{0};
  double last_hit_s{-1.0};
  double last_free_s{-1.0};
};

struct DynamicCluster {
  std::uint32_t id{0};
  double x{0.0};
  double y{0.0};
  double z{0.0};
  double vx{0.0};
  double vy{0.0};
  double vz{0.0};
  double age_s{0.0};
  double confidence{0.0};
  std::size_t cells{0};
  double radius_xy{0.0};
  float height{0.0f};
  double min_z{0.0};
  double max_z{0.0};
};

class MotionLayer {
 public:
  explicit MotionLayer(MotionLayerConfig config = {});

  void configure(MotionLayerConfig config);
  void update(const std::vector<float> &xyzh, double stamp_s);
  // Optional classification heights contain one value per XYZH point; measured H stays unchanged.
  void updateFromScan(const SensorOrigin &origin, const std::vector<float> &xyzh, double stamp_s,
                      const std::vector<float> *dynamic_heights = nullptr);
  std::vector<float> snapshot(std::size_t max_points, double now_s);
  void snapshot(std::vector<float> &out, std::size_t max_points, double now_s);
  std::vector<float> snapshotDynamic(std::size_t max_points, double now_s);
  std::vector<float> snapshotPredictedDynamic(std::size_t max_points, double now_s);
  void snapshotPredictedDynamic(std::vector<float> &out, std::size_t max_points, double now_s);
  std::vector<DynamicCluster> dynamicClusters(std::size_t max_clusters, double now_s);
  std::vector<nav_kernel::PredictedObstacle> predictedVolumes(double now_s);
  MotionCellQuery query(float x, float y, float z, double now_s) const;
  void prune(double now_s);
  void clear();
  std::size_t size() const;
  MotionLayerStats stats() const;

 private:
  using CellState = MotionCellState;

  static constexpr int kPackedMin = -(1 << 20);
  static constexpr int kPackedMax = (1 << 20) - 1;
  static constexpr std::uint64_t kPackedBias = std::uint64_t{1} << 20U;
  static constexpr std::uint64_t kPackedMask21 = (std::uint64_t{1} << 21U) - 1ULL;
  // Bit 63 is always 0 for valid 3x21-bit packed voxel keys.
  static constexpr std::uint64_t kEmptyPackedKey = ~std::uint64_t{0};
  static constexpr std::uint64_t kTombstonePackedKey = ~std::uint64_t{1};

  struct VoxelKey {
    int x{0};
    int y{0};
    int z{0};

    bool operator==(const VoxelKey &other) const noexcept {
      return x == other.x && y == other.y && z == other.z;
    }
  };

  struct VoxelKeyHash {
    std::size_t operator()(const VoxelKey &key) const noexcept;
  };

  static bool canPackKey(const VoxelKey &key) noexcept {
    return key.x >= kPackedMin && key.x <= kPackedMax &&
           key.y >= kPackedMin && key.y <= kPackedMax &&
           key.z >= kPackedMin && key.z <= kPackedMax;
  }

  static std::uint64_t packKey(const VoxelKey &key) noexcept {
    const auto ux = static_cast<std::uint64_t>(
        static_cast<std::int64_t>(key.x) + static_cast<std::int64_t>(kPackedBias));
    const auto uy = static_cast<std::uint64_t>(
        static_cast<std::int64_t>(key.y) + static_cast<std::int64_t>(kPackedBias));
    const auto uz = static_cast<std::uint64_t>(
        static_cast<std::int64_t>(key.z) + static_cast<std::int64_t>(kPackedBias));
    return (ux << 42U) | (uy << 21U) | uz;
  }

  static VoxelKey unpackKey(std::uint64_t packed) noexcept {
    const int x = static_cast<int>(
        static_cast<std::int64_t>((packed >> 42U) & kPackedMask21) -
        static_cast<std::int64_t>(kPackedBias));
    const int y = static_cast<int>(
        static_cast<std::int64_t>((packed >> 21U) & kPackedMask21) -
        static_cast<std::int64_t>(kPackedBias));
    const int z = static_cast<int>(
        static_cast<std::int64_t>(packed & kPackedMask21) -
        static_cast<std::int64_t>(kPackedBias));
    return {x, y, z};
  }

  static std::size_t hashPackedKey(std::uint64_t key) noexcept {
    key ^= key >> 30U;
    key *= 0xbf58476d1ce4e5b9ULL;
    key ^= key >> 27U;
    key *= 0x94d049bb133111ebULL;
    key ^= key >> 31U;
    return static_cast<std::size_t>(key);
  }

  static bool sameStamp(double a, double b) noexcept {
    return std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= 1e-9;
  }

  // Dense-storage open-addressed voxel map with O(1) generation clear and
  // overflow fallback for coordinates outside the signed 21-bit packed range.
  template <typename V>
  class FlatVoxelMap {
   public:
    struct Entry {
      std::uint64_t packed{0ULL};
      V value{};
    };

    void clear() {
      entries_.clear();
      overflow_.clear();
      if (!slots_.empty()) {
        ++gen_;
        if (gen_ == 0U) {
          for (auto &slot : slots_) {
            slot.gen = 0U;
          }
          gen_ = 1U;
        }
      }
    }

    void reserve(std::size_t count) {
      entries_.reserve(count);
      const std::size_t needed = requiredCapacity(count);
      if (needed > slots_.size()) {
        rehash(needed);
      }
    }

    bool empty() const noexcept { return entries_.empty() && overflow_.empty(); }
    std::size_t size() const noexcept { return entries_.size() + overflow_.size(); }

    V *find(const VoxelKey &key) {
      if (!canPackKey(key)) {
        const auto it = overflow_.find(key);
        return it == overflow_.end() ? nullptr : &it->second;
      }
      return findPacked(packKey(key));
    }

    const V *find(const VoxelKey &key) const {
      if (!canPackKey(key)) {
        const auto it = overflow_.find(key);
        return it == overflow_.end() ? nullptr : &it->second;
      }
      return findPacked(packKey(key));
    }

    V *findPacked(std::uint64_t packed) {
      if (slots_.empty()) return nullptr;
      const std::size_t mask = slots_.size() - 1U;
      std::size_t idx = hashPackedKey(packed) & mask;
      for (;;) {
        const Slot &slot = slots_[idx];
        if (slot.gen != gen_) return nullptr;
        if (slot.key == packed) return &entries_[slot.index].value;
        idx = (idx + 1U) & mask;
      }
    }

    const V *findPacked(std::uint64_t packed) const {
      if (slots_.empty()) return nullptr;
      const std::size_t mask = slots_.size() - 1U;
      std::size_t idx = hashPackedKey(packed) & mask;
      for (;;) {
        const Slot &slot = slots_[idx];
        if (slot.gen != gen_) return nullptr;
        if (slot.key == packed) return &entries_[slot.index].value;
        idx = (idx + 1U) & mask;
      }
    }

    std::pair<V *, bool> emplace(const VoxelKey &key, const V &value) {
      if (!canPackKey(key)) {
        auto [it, inserted] = overflow_.emplace(key, value);
        return {&it->second, inserted};
      }
      return emplacePacked(packKey(key), value);
    }

    std::pair<V *, bool> emplacePacked(std::uint64_t packed, const V &value) {
      if (slots_.empty()) {
        rehash(64U);
      } else if ((entries_.size() + 1U) * 10U >= slots_.size() * 6U) {
        rehash(slots_.size() * 2U);
      }
      const std::size_t mask = slots_.size() - 1U;
      std::size_t idx = hashPackedKey(packed) & mask;
      for (;;) {
        Slot &slot = slots_[idx];
        if (slot.gen != gen_) {
          const auto entry_idx = static_cast<std::uint32_t>(entries_.size());
          entries_.push_back({packed, value});
          slot.key = packed;
          slot.index = entry_idx;
          slot.gen = gen_;
          return {&entries_.back().value, true};
        }
        if (slot.key == packed) {
          return {&entries_[slot.index].value, false};
        }
        idx = (idx + 1U) & mask;
      }
    }

    template <typename Pred>
    void eraseIf(Pred &&pred) {
      std::size_t write = 0U;
      for (std::size_t read = 0U; read < entries_.size(); ++read) {
        if (!pred(entries_[read].value)) {
          if (write != read) {
            entries_[write] = std::move(entries_[read]);
          }
          ++write;
        }
      }
      if (write != entries_.size()) {
        entries_.resize(write);
        if (!slots_.empty()) {
          const std::size_t target =
              (slots_.size() > 1024U && entries_.size() * 8U < slots_.size())
                  ? std::max<std::size_t>(64U, requiredCapacity(entries_.size()))
                  : slots_.size();
          rehash(target);
        }
      }
      if (!overflow_.empty()) {
        for (auto it = overflow_.begin(); it != overflow_.end();) {
          if (pred(it->second)) {
            it = overflow_.erase(it);
          } else {
            ++it;
          }
        }
      }
    }

    void swap(FlatVoxelMap &other) noexcept {
      entries_.swap(other.entries_);
      slots_.swap(other.slots_);
      std::swap(gen_, other.gen_);
      overflow_.swap(other.overflow_);
    }

    const std::vector<Entry> &entries() const noexcept { return entries_; }
    const std::unordered_map<VoxelKey, V, VoxelKeyHash> &overflow() const noexcept {
      return overflow_;
    }

   private:
    struct Slot {
      std::uint64_t key{0ULL};
      std::uint32_t index{0U};
      std::uint32_t gen{0U};
    };

    static std::size_t requiredCapacity(std::size_t count) noexcept {
      std::size_t cap = 64U;
      const std::size_t min_cap = (count * 10U) / 6U + 2U;
      const std::size_t max_shiftable = std::numeric_limits<std::size_t>::max() >> 1U;
      while (cap < min_cap && cap <= max_shiftable) {
        cap <<= 1U;
      }
      return cap;
    }

    void rehash(std::size_t new_cap) {
      if (new_cap == slots_.size()) {
        ++gen_;
        if (gen_ == 0U) {
          for (auto &slot : slots_) {
            slot.gen = 0U;
          }
          gen_ = 1U;
        }
      } else {
        slots_.assign(new_cap, Slot{});
        gen_ = 1U;
      }
      const std::size_t mask = slots_.size() - 1U;
      for (std::size_t i = 0U; i < entries_.size(); ++i) {
        const std::uint64_t packed = entries_[i].packed;
        std::size_t idx = hashPackedKey(packed) & mask;
        while (slots_[idx].gen == gen_) {
          idx = (idx + 1U) & mask;
        }
        slots_[idx].key = packed;
        slots_[idx].index = static_cast<std::uint32_t>(i);
        slots_[idx].gen = gen_;
      }
    }

    std::vector<Entry> entries_;
    std::vector<Slot> slots_;
    std::uint32_t gen_{1U};
    std::unordered_map<VoxelKey, V, VoxelKeyHash> overflow_;
  };

  class FlatVoxelSet {
   public:
    void clear() {
      keys_.clear();
      overflow_.clear();
      if (!slots_.empty()) {
        ++gen_;
        if (gen_ == 0U) {
          for (auto &slot : slots_) {
            slot.gen = 0U;
          }
          gen_ = 1U;
        }
      }
    }

    void reserve(std::size_t count) {
      keys_.reserve(count);
      const std::size_t needed = requiredCapacity(count);
      if (needed > slots_.size()) {
        rehash(needed);
      }
    }

    bool empty() const noexcept { return keys_.empty() && overflow_.empty(); }
    std::size_t size() const noexcept { return keys_.size() + overflow_.size(); }

    bool insert(const VoxelKey &key) {
      if (!canPackKey(key)) {
        return overflow_.insert(key).second;
      }
      return insertPacked(packKey(key));
    }

    bool insertPacked(std::uint64_t packed) {
      if (slots_.empty()) {
        rehash(64U);
      } else if ((keys_.size() + 1U) * 10U >= slots_.size() * 6U) {
        rehash(slots_.size() * 2U);
      }
      const std::size_t mask = slots_.size() - 1U;
      std::size_t idx = hashPackedKey(packed) & mask;
      for (;;) {
        Slot &slot = slots_[idx];
        if (slot.gen != gen_) {
          slot.key = packed;
          slot.gen = gen_;
          keys_.push_back(packed);
          return true;
        }
        if (slot.key == packed) {
          return false;
        }
        idx = (idx + 1U) & mask;
      }
    }

    bool contains(const VoxelKey &key) const {
      if (!canPackKey(key)) {
        return overflow_.find(key) != overflow_.end();
      }
      if (slots_.empty()) return false;
      const std::uint64_t packed = packKey(key);
      const std::size_t mask = slots_.size() - 1U;
      std::size_t idx = hashPackedKey(packed) & mask;
      for (;;) {
        const Slot &slot = slots_[idx];
        if (slot.gen != gen_) return false;
        if (slot.key == packed) return true;
        idx = (idx + 1U) & mask;
      }
    }

    const std::vector<std::uint64_t> &packedKeys() const noexcept { return keys_; }
    const std::unordered_set<VoxelKey, VoxelKeyHash> &overflow() const noexcept {
      return overflow_;
    }

   private:
    struct Slot {
      std::uint64_t key{0ULL};
      std::uint32_t gen{0U};
    };

    static std::size_t requiredCapacity(std::size_t count) noexcept {
      std::size_t cap = 64U;
      const std::size_t min_cap = (count * 10U) / 6U + 2U;
      const std::size_t max_shiftable = std::numeric_limits<std::size_t>::max() >> 1U;
      while (cap < min_cap && cap <= max_shiftable) {
        cap <<= 1U;
      }
      return cap;
    }

    void rehash(std::size_t new_cap) {
      slots_.assign(new_cap, Slot{});
      gen_ = 1U;
      const std::size_t mask = new_cap - 1U;
      for (const std::uint64_t packed : keys_) {
        std::size_t idx = hashPackedKey(packed) & mask;
        while (slots_[idx].gen == gen_) {
          idx = (idx + 1U) & mask;
        }
        slots_[idx].key = packed;
        slots_[idx].gen = gen_;
      }
    }

    std::vector<std::uint64_t> keys_;
    std::vector<Slot> slots_;
    std::uint32_t gen_{1U};
    std::unordered_set<VoxelKey, VoxelKeyHash> overflow_;
  };

  struct FreeCell {
    double last_free_s{-1.0};
    std::uint32_t free_frames{0U};
  };

  // Compact open-addressed storage for never-hit free voxels (invariant: keys
  // in FreeVoxelMap are strictly disjoint from hit_cells_).
  class FreeVoxelMap {
   public:
    void clear() {
      slots_.clear();
      size_ = 0U;
      tombstones_ = 0U;
      overflow_.clear();
    }

    std::size_t size() const noexcept { return size_ + overflow_.size(); }
    bool empty() const noexcept { return size_ == 0U && overflow_.empty(); }

    const FreeCell *find(const VoxelKey &key) const {
      if (!canPackKey(key)) {
        const auto it = overflow_.find(key);
        return it == overflow_.end() ? nullptr : &it->second;
      }
      if (slots_.empty() || size_ == 0U) return nullptr;
      const std::uint64_t packed = packKey(key);
      const std::size_t mask = slots_.size() - 1U;
      std::size_t idx = hashPackedKey(packed) & mask;
      for (;;) {
        const Slot &slot = slots_[idx];
        if (slot.key == kEmptyPackedKey) return nullptr;
        if (slot.key == packed) return &slot.cell;
        idx = (idx + 1U) & mask;
      }
    }

    void markFree(const VoxelKey &key, double stamp_s) {
      if (!canPackKey(key)) {
        auto [it, inserted] = overflow_.try_emplace(key, FreeCell{stamp_s, 1U});
        if (!inserted) {
          if (!sameStamp(it->second.last_free_s, stamp_s)) {
            it->second.free_frames =
                std::min<std::uint32_t>(it->second.free_frames + 1U, 1000000U);
          }
          it->second.last_free_s = stamp_s;
        }
        return;
      }
      if (slots_.empty()) {
        rehash(256U);
      } else if ((size_ + tombstones_ + 1U) * 10U >= slots_.size() * 6U) {
        const std::size_t next_cap =
            (size_ + 1U) * 10U >= slots_.size() * 5U ? slots_.size() * 2U : slots_.size();
        rehash(next_cap);
      }
      const std::uint64_t packed = packKey(key);
      const std::size_t mask = slots_.size() - 1U;
      std::size_t idx = hashPackedKey(packed) & mask;
      std::size_t first_tombstone = slots_.size();
      for (;;) {
        Slot &slot = slots_[idx];
        if (slot.key == kEmptyPackedKey) {
          const std::size_t dst = first_tombstone < slots_.size() ? first_tombstone : idx;
          if (first_tombstone < slots_.size()) {
            --tombstones_;
          }
          slots_[dst].key = packed;
          slots_[dst].cell = {stamp_s, 1U};
          ++size_;
          return;
        }
        if (slot.key == packed) {
          if (!sameStamp(slot.cell.last_free_s, stamp_s)) {
            slot.cell.free_frames =
                std::min<std::uint32_t>(slot.cell.free_frames + 1U, 1000000U);
          }
          slot.cell.last_free_s = stamp_s;
          return;
        }
        if (slot.key == kTombstonePackedKey && first_tombstone == slots_.size()) {
          first_tombstone = idx;
        }
        idx = (idx + 1U) & mask;
      }
    }

    bool takeIfPresent(const VoxelKey &key, FreeCell &out) {
      if (!canPackKey(key)) {
        const auto it = overflow_.find(key);
        if (it == overflow_.end()) return false;
        out = it->second;
        overflow_.erase(it);
        return true;
      }
      if (slots_.empty() || size_ == 0U) return false;
      const std::uint64_t packed = packKey(key);
      const std::size_t mask = slots_.size() - 1U;
      std::size_t idx = hashPackedKey(packed) & mask;
      for (;;) {
        Slot &slot = slots_[idx];
        if (slot.key == kEmptyPackedKey) return false;
        if (slot.key == packed) {
          out = slot.cell;
          slot.key = kTombstonePackedKey;
          --size_;
          ++tombstones_;
          return true;
        }
        idx = (idx + 1U) & mask;
      }
    }

    void prune(double now_s, double decay_s) {
      if (decay_s <= 0.0) return;
      for (auto &slot : slots_) {
        if (slot.key < kTombstonePackedKey &&
            slot.cell.last_free_s >= 0.0 && now_s - slot.cell.last_free_s > decay_s) {
          slot.key = kTombstonePackedKey;
          --size_;
          ++tombstones_;
        }
      }
      if (!slots_.empty()) {
        if (size_ == 0U && slots_.size() > 1024U) {
          slots_.clear();
          tombstones_ = 0U;
        } else if (tombstones_ * 3U > slots_.size() ||
                   (slots_.size() > 2048U && size_ * 8U < slots_.size())) {
          std::size_t target = 256U;
          const std::size_t min_cap = (size_ * 10U) / 5U + 2U;
          const std::size_t max_shiftable = std::numeric_limits<std::size_t>::max() >> 1U;
          while (target < min_cap && target <= max_shiftable) {
            target <<= 1U;
          }
          rehash(target);
        }
      }
      if (!overflow_.empty()) {
        for (auto it = overflow_.begin(); it != overflow_.end();) {
          if (it->second.last_free_s >= 0.0 && now_s - it->second.last_free_s > decay_s) {
            it = overflow_.erase(it);
          } else {
            ++it;
          }
        }
      }
    }

   private:
    struct Slot {
      std::uint64_t key{kEmptyPackedKey};
      FreeCell cell{};
    };

    void rehash(std::size_t new_cap) {
      std::vector<Slot> next(new_cap);
      const std::size_t mask = new_cap - 1U;
      for (const auto &slot : slots_) {
        if (slot.key >= kTombstonePackedKey) continue;
        std::size_t idx = hashPackedKey(slot.key) & mask;
        while (next[idx].key != kEmptyPackedKey) {
          idx = (idx + 1U) & mask;
        }
        next[idx] = slot;
      }
      slots_.swap(next);
      tombstones_ = 0U;
    }

    std::vector<Slot> slots_;
    std::size_t size_{0U};
    std::size_t tombstones_{0U};
    std::unordered_map<VoxelKey, FreeCell, VoxelKeyHash> overflow_;
  };

  struct LocalBitGrid3D {
    int x0{0};
    int y0{0};
    int z0{0};
    int sx{0};
    int sy{0};
    int sz{0};
    std::size_t stride_y{0U};
    std::size_t stride_z{0U};
    std::vector<std::uint64_t> words;

    void clear() {
      sx = sy = sz = 0;
      stride_y = stride_z = 0U;
      words.clear();
    }

    void reset(int min_x, int max_x, int min_y, int max_y, int min_z, int max_z) {
      x0 = min_x;
      y0 = min_y;
      z0 = min_z;
      sx = max_x >= min_x ? (max_x - min_x + 1) : 0;
      sy = max_y >= min_y ? (max_y - min_y + 1) : 0;
      sz = max_z >= min_z ? (max_z - min_z + 1) : 0;
      stride_y = static_cast<std::size_t>(sx);
      stride_z = stride_y * static_cast<std::size_t>(sy);
      const std::size_t total_bits = stride_z * static_cast<std::size_t>(sz);
      words.assign((total_bits + 63U) / 64U, 0ULL);
    }

    bool empty() const noexcept { return sx <= 0 || sy <= 0 || sz <= 0; }

    bool contains(int x, int y, int z) const noexcept {
      const std::int64_t dx = static_cast<std::int64_t>(x) - static_cast<std::int64_t>(x0);
      const std::int64_t dy = static_cast<std::int64_t>(y) - static_cast<std::int64_t>(y0);
      const std::int64_t dz = static_cast<std::int64_t>(z) - static_cast<std::int64_t>(z0);
      return dx >= 0 && dx < sx && dy >= 0 && dy < sy && dz >= 0 && dz < sz;
    }

    std::size_t bitIndex(int x, int y, int z) const noexcept {
      return static_cast<std::size_t>(z - z0) * stride_z +
             static_cast<std::size_t>(y - y0) * stride_y +
             static_cast<std::size_t>(x - x0);
    }

    bool test(std::size_t idx) const noexcept {
      return (words[idx >> 6U] & (std::uint64_t{1} << (idx & 63U))) != 0ULL;
    }

    void set(std::size_t idx) noexcept {
      words[idx >> 6U] |= (std::uint64_t{1} << (idx & 63U));
    }

    void clearBit(std::size_t idx) noexcept {
      words[idx >> 6U] &= ~(std::uint64_t{1} << (idx & 63U));
    }

    bool testAndSet(std::size_t idx) noexcept {
      const std::uint64_t mask = std::uint64_t{1} << (idx & 63U);
      std::uint64_t &word = words[idx >> 6U];
      const bool was_set = (word & mask) != 0ULL;
      word |= mask;
      return was_set;
    }

    void setRange(std::size_t begin, std::size_t end) noexcept {
      const std::size_t w0 = begin >> 6U;
      const std::size_t w1 = (end - 1U) >> 6U;
      const std::uint64_t head = (~std::uint64_t{0}) << (begin & 63U);
      const unsigned rem = static_cast<unsigned>(end & 63U);
      const std::uint64_t tail =
          rem == 0U ? ~std::uint64_t{0} : ((std::uint64_t{1} << rem) - 1ULL);
      if (w0 == w1) {
        words[w0] |= head & tail;
        return;
      }
      words[w0] |= head;
      for (std::size_t w = w0 + 1U; w < w1; ++w) {
        words[w] = ~std::uint64_t{0};
      }
      words[w1] |= tail;
    }

    // Extract 1..5 contiguous bits starting at bit_idx.
    std::uint32_t extractSmall(std::size_t bit_idx, unsigned count) const noexcept {
      const std::size_t w = bit_idx >> 6U;
      const unsigned shift = static_cast<unsigned>(bit_idx & 63U);
      std::uint64_t val = words[w] >> shift;
      if (shift + count > 64U) {
        val |= words[w + 1U] << (64U - shift);
      }
      return static_cast<std::uint32_t>(val & ((std::uint64_t{1} << count) - 1ULL));
    }
  };

  struct Cell {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
    float height{0.0f};
    double last_hit_s{-1.0};
    double last_free_s{-1.0};
    double last_update_s{0.0};
    int hits{0};
    std::uint32_t hit_frames{0};
    std::uint32_t free_frames{0};
    CellState state{CellState::Free};
    std::uint32_t free_observations{0};
    double entered_free_space_s{-1.0};
    float dynamic_height{0.0f};
  };

  struct OutputPoint {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
    float height{0.0f};
  };

  struct InflationOffset {
    int ix{0};
    int iy{0};
    double dx_m{0.0};
    double dy_m{0.0};
  };

  struct SupportProfile {
    static constexpr std::size_t kDirections = 16;
    std::array<double, kDirections> max_proj{};
    double cx{0.0};
    double cy{0.0};
  };

  struct ClusterTrack {
    std::uint32_t id{0};
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double vx{0.0};
    double vy{0.0};
    double vz{0.0};
    double last_seen_s{0.0};
    double age_s{0.0};
    std::uint32_t observations{0};
    std::uint32_t moving_frames{0};
    std::uint32_t free_evidence_frames{0};
    bool confirmed{false};
    double confidence{0.0};
    std::size_t cells{0};
    double radius_xy{0.0};
    float height{0.0f};
    double min_z{0.0};
    double max_z{0.0};
    std::deque<SupportProfile> support_history;
  };

  struct RankedObstacle {
    const Cell *cell;
    double distance_squared;
  };

  struct RankedOutput {
    const OutputPoint *point;
    double distance_squared;
  };

  struct CandidateNode {
    VoxelKey key{};
    const Cell *cell{nullptr};
    std::uint8_t visited{0U};
    std::uint8_t in_grid{0U};
  };

  VoxelKey makeKey(float x, float y, float z) const;
  VoxelKey makeKeyForSize(float x, float y, float z, double voxel_size_m) const;
  void markHit(const VoxelKey &key, const Cell &sample, double stamp_s);
  void markFree(const VoxelKey &key, double stamp_s);
  bool hasNeighborHit(const VoxelKey &key) const;
  void refreshStats();
  static bool isObstacle(CellState state);
  static bool hasRigidShift(const SupportProfile &start, const SupportProfile &end,
                            double voxel_size_m);
  bool isStale(const Cell &cell, double now_s) const;

  MotionLayerConfig config_{};
  int inflation_steps_{0};
  std::vector<InflationOffset> inflation_offsets_;
  FlatVoxelMap<Cell> hit_cells_;
  FreeVoxelMap free_cells_;
  FlatVoxelMap<OutputPoint> output_cells_scratch_;
  FlatVoxelMap<OutputPoint> reduced_cells_scratch_;
  std::vector<RankedObstacle> obstacle_scratch_;
  std::vector<RankedOutput> output_rank_scratch_;
  MotionLayerStats stats_{};
  double last_ray_clearing_s_{-1.0};
  double last_prune_s_{-1.0};
  double current_stamp_s_{-1.0};
  FlatVoxelSet current_hit_keys_;
  LocalBitGrid3D hit_dilated_grid_;
  LocalBitGrid3D free_seen_grid_;
  std::vector<VoxelKey> free_keys_scratch_;
  FlatVoxelSet current_dynamic_keys_;
  std::vector<CandidateNode> candidate_nodes_scratch_;
  FlatVoxelMap<std::uint32_t> candidate_index_scratch_;
  LocalBitGrid3D candidate_grid_;
  std::vector<std::uint32_t> cluster_queue_scratch_;
  std::vector<ClusterTrack> cluster_tracks_;
  std::vector<DynamicCluster> last_dynamic_clusters_;
  double last_cluster_update_s_{-1.0};
  std::uint32_t next_cluster_id_{1};
  SensorOrigin last_sensor_origin_{};
};

using LiveVoxelLayer = MotionLayer;

}  // namespace lingtu::nav::endpoint
