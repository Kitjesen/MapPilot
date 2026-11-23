#pragma once

#include <lingtu/settings.hpp>

#include <algorithm>
#include <cmath>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "lingtu/maps/cloud.hpp"
#include "lingtu/maps/layers/grid.hpp"

namespace lingtu::maps::layers {

namespace map_defaults = lingtu::settings::maps::maps;

enum class OccupancyState : std::uint8_t {
  kUnknown = 0U,
  kFree = 1U,
  kOccupied = 2U,
};

struct RollingOccupancyConfig {
  std::int32_t size_x{map_defaults::occupancy::size_x};
  std::int32_t size_y{map_defaults::occupancy::size_y};
  std::int32_t size_z{map_defaults::occupancy::size_z};
  double resolution_m{map_defaults::occupancy::resolution_m};
  double max_ray_range_m{map_defaults::occupancy::ray_m};
  double hit_log_odds{std::log(map_defaults::occupancy::p_hit / (1.0 - map_defaults::occupancy::p_hit))};
  double miss_log_odds{-std::log(map_defaults::occupancy::p_miss / (1.0 - map_defaults::occupancy::p_miss))};
  double min_log_odds{std::log(map_defaults::occupancy::p_min / (1.0 - map_defaults::occupancy::p_min))};
  double max_log_odds{std::log(map_defaults::occupancy::p_max / (1.0 - map_defaults::occupancy::p_max))};
  double occupied_probability{map_defaults::occupancy::p_occ};
  double inflation_radius_m{map_defaults::inflation::radius_m};
  double inflation_z_up_m{map_defaults::inflation::z_up_m};
  double inflation_z_down_m{map_defaults::inflation::z_down_m};
  double ground_height_m{0.0};
  double local_update_range_x_m{0.0};
  double local_update_range_y_m{0.0};
  double local_update_range_z_m{0.0};
  std::int32_t roll_margin_x{std::clamp(size_x / 2 - std::max(1, static_cast<int>(std::ceil(map_defaults::occupancy::slide_m / resolution_m))), 0, (size_x - 1) / 2)};
  std::int32_t roll_margin_y{std::clamp(size_y / 2 - std::max(1, static_cast<int>(std::ceil(map_defaults::occupancy::slide_m / resolution_m))), 0, (size_y - 1) / 2)};
  std::int32_t roll_margin_z{std::clamp(size_z / 2 - std::max(1, static_cast<int>(std::ceil(map_defaults::occupancy::slide_m / resolution_m))), 0, (size_z - 1) / 2)};
  std::int64_t decay_after_ns{std::llround(map_defaults::occupancy::decay_after_s * 1e9)};
  double decay_factor{0.90};
  bool auto_roll{true};
  bool reject_out_of_order{true};
};

struct RollingOccupancyCellChunk {
  std::string frame_id{"map"};
  std::int64_t stamp_ns{0};
  std::uint64_t generation{0U};
  float resolution_m{0.05F};
  std::vector<float> center_x_m;
  std::vector<float> center_y_m;
  std::vector<float> center_z_m;
  std::vector<std::int16_t> log_odds_q8;
  std::vector<std::uint16_t> hit_count;
  std::vector<std::uint16_t> miss_count;
  std::vector<std::uint8_t> state;

  std::size_t Size() const noexcept { return state.size(); }
  bool Empty() const noexcept { return state.empty(); }
  void Validate() const;
};

struct RollingOccupancySnapshot {
  std::string frame_id{"map"};
  std::int64_t stamp_ns{0};
  std::uint64_t generation{0U};
  double resolution_m{0.05};
  std::int32_t size_x{0};
  std::int32_t size_y{0};
  std::int32_t size_z{0};
  double origin_x_m{0.0};
  double origin_y_m{0.0};
  double origin_z_m{0.0};
  std::vector<std::uint8_t> state;
  std::vector<std::int16_t> log_odds_q8;

  std::size_t CellCount() const noexcept { return state.size(); }
  std::size_t Index(std::int32_t x, std::int32_t y, std::int32_t z) const;
  void Validate() const;
};

struct CollisionHitBounds {
  std::uint32_t cell_index{0U};
  double min_x{0.0}, min_y{0.0}, min_z{0.0};
  double max_x{0.0}, max_y{0.0}, max_z{0.0};
};

struct RollingInflatedSnapshot {
  std::string frame_id{"map"};
  std::int64_t stamp_ns{0};
  std::uint64_t generation{0U};
  double resolution_m{0.05};
  std::int32_t size_x{0};
  std::int32_t size_y{0};
  std::int32_t size_z{0};
  double origin_x_m{0.0};
  double origin_y_m{0.0};
  double origin_z_m{0.0};
  std::size_t occupied_cells{0U};
  std::vector<std::uint8_t> occupied_bits;
  // Measured 3D evidence, before inflation. Neither bit means unknown.
  std::vector<std::uint8_t> measured_occupied_bits;
  std::vector<std::uint8_t> known_free_bits;
  // Bounds of actual endpoints retained by the same rolling occupancy cells.
  std::vector<CollisionHitBounds> hit_bounds;

  std::size_t CellCount() const noexcept;
  bool Occupied(std::int32_t x, std::int32_t y, std::int32_t z) const;
  void Validate() const;
};

struct RollingOccupancyUpdateStats {
  std::size_t input_points{0U};
  std::size_t accepted_points{0U};
  std::size_t rejected_points{0U};
  std::size_t unique_rays{0U};
  std::size_t free_updates{0U};
  std::size_t hit_updates{0U};
  std::size_t rolled_out_cells{0U};
  std::size_t decayed_cells{0U};
  std::uint64_t generation{0U};
  bool rolled{false};
};

class RollingOccupancyGrid final {
 public:
  explicit RollingOccupancyGrid(RollingOccupancyConfig config = {});
  static void ValidateConfig(const RollingOccupancyConfig& config);

  RollingOccupancyGrid(const RollingOccupancyGrid&) = delete;
  RollingOccupancyGrid& operator=(const RollingOccupancyGrid&) = delete;

  void Reset(
      std::string frame_id = "map",
      double center_x_m = 0.0,
      double center_y_m = 0.0,
      double center_z_m = 0.0,
      std::int64_t stamp_ns = 0);

  RollingOccupancyCellChunk RollToCenter(
      double center_x_m,
      double center_y_m,
      double center_z_m,
      std::int64_t stamp_ns = 0);

  RollingOccupancyUpdateStats Update(const MapCloudFrame& frame);
  std::size_t Decay(std::int64_t now_ns);

  class ObservedFreeQuery final {
   public:
    bool ContainsKey(std::int32_t vx, std::int32_t vy, std::int32_t vz) const noexcept {
      return vx >= min_key_x_ && vx <= max_key_x_ &&
             vy >= min_key_y_ && vy <= max_key_y_ &&
             vz >= min_key_z_ && vz <= max_key_z_;
    }
    bool IsCenterFree(double x_m, double y_m, double z_m) const noexcept;

   private:
    friend class RollingOccupancyGrid;
    ObservedFreeQuery(const RollingOccupancyGrid& grid, float voxel_size_m);

    std::shared_lock<std::shared_mutex> lock_;
    const RollingOccupancyGrid* grid_{nullptr};
    double half_m_{0.0};
    double min_bound_x_{0.0};
    double min_bound_y_{0.0};
    double min_bound_z_{0.0};
    double max_bound_x_{0.0};
    double max_bound_y_{0.0};
    double max_bound_z_{0.0};
    std::int64_t map_min_x_{0};
    std::int64_t map_min_y_{0};
    std::int64_t map_min_z_{0};
    std::int32_t min_key_x_{1};
    std::int32_t max_key_x_{0};
    std::int32_t min_key_y_{1};
    std::int32_t max_key_y_{0};
    std::int32_t min_key_z_{1};
    std::int32_t max_key_z_{0};
  };

  OccupancyState StateAt(double x_m, double y_m, double z_m) const;
  // A surface voxel is removable only when its entire volume is observed free.
  ObservedFreeQuery QueryObservedFree(float voxel_size_m) const;
  std::vector<std::uint8_t> ObservedFreeVoxels(
      const PointCloudView& centers, float voxel_size_m) const;
  double OccupancyProbability(double x_m, double y_m, double z_m) const;
  bool Contains(double x_m, double y_m, double z_m) const;
  bool InflatedContains(double x_m, double y_m, double z_m) const;

  RollingOccupancySnapshot Snapshot() const;
  Grid2D Project2D(double min_z_m, double max_z_m) const;
  RollingInflatedSnapshot InflatedSnapshot() const;
  RollingOccupancyCellChunk ObservedCells() const;
  RollingOccupancyCellChunk LastRolledOut() const;
  RollingOccupancyUpdateStats LastStats() const;
  RollingOccupancyConfig Config() const;
  std::uint64_t Generation() const;

 private:
  struct Cell {
    double log_odds{0.0};
    std::uint16_t hits{0U};
    std::uint16_t misses{0U};
    bool observed{false};
    bool unresolved_hit{false};
    bool ray_free{false};
    bool has_hit_bounds{false};
  };

  struct CellCoord {
    std::int32_t x{0};
    std::int32_t y{0};
    std::int32_t z{0};

    bool operator==(const CellCoord& other) const noexcept {
      return x == other.x && y == other.y && z == other.z;
    }
  };

  struct InflationSpan {
    std::int32_t dy{0};
    std::int32_t x_min{0};
    std::int32_t x_max{0};
  };

  struct RollResult {
    RollingOccupancyCellChunk chunk;
    bool rolled{false};
  };

  static double Probability(double log_odds);
  static std::uint16_t SaturatingIncrement(std::uint16_t value);

  bool InBounds(const CellCoord& coord) const noexcept;
  bool WorldToCell(double x_m, double y_m, double z_m, CellCoord* out) const;
  std::size_t PhysicalIndex(const CellCoord& logical) const;
  OccupancyState StateFor(const Cell& cell) const;
  CellCoord PhysicalToLogical(std::size_t physical_index) const;
  void RefreshMembership(std::size_t physical_index);
  void UpdateInflation(
      const CellCoord& occupied,
      int delta);
  void InitializeOrigin(double center_x_m, double center_y_m, double center_z_m);
  RollResult RollToCenterLocked(
      double center_x_m,
      double center_y_m,
      double center_z_m,
      std::int64_t stamp_ns,
      bool commit_revision);
  RollingOccupancyCellChunk RollByLocked(
      std::int32_t shift_x,
      std::int32_t shift_y,
      std::int32_t shift_z,
      std::int64_t stamp_ns,
      bool commit_revision);
  RollingOccupancyCellChunk ChunkFromPhysicalIndices(
      const std::vector<std::size_t>& indices,
      std::int64_t stamp_ns,
      std::uint64_t generation) const;
  RollingOccupancyCellChunk ObservedCellsLocked() const;
  template <typename Callback>
  void TraceRayFree(
      double origin_x_m,
      double origin_y_m,
      double origin_z_m,
      const CellCoord& sensor,
      double end_x_m,
      double end_y_m,
      double end_z_m,
      const CellCoord& endpoint,
      Callback&& callback) const;
  std::size_t DecayLocked(std::int64_t now_ns);

  RollingOccupancyConfig config_;
  double occupied_log_odds_threshold_{0.0};
  std::vector<Cell> cells_;
  // Allocated only when decay_after_ns > 0 to avoid 8B/cell when decay is off.
  std::vector<std::int64_t> last_observed_ns_;
  std::unordered_map<std::size_t, CollisionHitBounds> hit_bounds_;
  std::vector<std::uint32_t> ray_total_counts_;
  std::vector<std::uint32_t> ray_hit_counts_;
  std::vector<std::size_t> touched_indices_;
  std::vector<std::uint64_t> ray_endpoint_bits_;
  std::vector<std::uint64_t> observed_bits_;
  std::vector<std::uint64_t> measured_occupied_bits_;
  std::vector<std::uint64_t> known_free_bits_;
  // Collision seeds: historical occupancy united with the current scan hits.
  std::vector<std::uint64_t> occupied_bits_;
  std::vector<std::uint16_t> inflation_counts_;
  std::vector<std::uint64_t> inflated_bits_;
  std::vector<InflationSpan> inflation_spans_;
  std::int32_t inflation_z_down_{0};
  std::int32_t inflation_z_up_{0};
  bool collision_dirty_{false};
  std::int32_t ring_x_{0};
  std::int32_t ring_y_{0};
  std::int32_t ring_z_{0};
  double origin_x_m_{0.0};
  double origin_y_m_{0.0};
  double origin_z_m_{0.0};
  std::string frame_id_{"map"};
  std::int64_t stamp_ns_{0};
  std::uint64_t generation_{0U};
  RollingOccupancyCellChunk last_rolled_out_;
  RollingOccupancyUpdateStats last_stats_;
  mutable std::shared_mutex mutex_;
};

}  // namespace lingtu::maps::layers
