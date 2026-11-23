#pragma once

#include <lingtu/settings.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <unordered_map>
#include <unordered_set>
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

  struct VoxelKey {
    int x{0};
    int y{0};
    int z{0};

    bool operator==(const VoxelKey &other) const {
      return x == other.x && y == other.y && z == other.z;
    }
  };

  struct VoxelKeyHash {
    std::size_t operator()(const VoxelKey &key) const;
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

  VoxelKey makeKey(float x, float y, float z) const;
  VoxelKey makeKeyForSize(float x, float y, float z, double voxel_size_m) const;
  Cell cellAtKey(const VoxelKey &key, double stamp_s) const;
  void collectRayFreeKeys(const SensorOrigin &origin, const Cell &endpoint,
                          std::vector<VoxelKey> &keys) const;
  void markHit(const VoxelKey &key, const Cell &sample, double stamp_s);
  void markFree(const VoxelKey &key, double stamp_s);
  void refreshStats();
  static bool isObstacle(CellState state);
  static bool hasRigidShift(const SupportProfile &start, const SupportProfile &end,
                            double voxel_size_m);
  bool isStale(const Cell &cell, double now_s) const;

  MotionLayerConfig config_{};
  std::unordered_map<VoxelKey, Cell, VoxelKeyHash> cells_;
  std::unordered_map<VoxelKey, Cell, VoxelKeyHash> output_cells_scratch_;
  std::unordered_map<VoxelKey, Cell, VoxelKeyHash> reduced_cells_scratch_;
  std::vector<RankedObstacle> obstacle_scratch_;
  MotionLayerStats stats_{};
  double last_ray_clearing_s_{-1.0};
  double last_prune_s_{-1.0};
  double current_stamp_s_{-1.0};
  std::unordered_set<VoxelKey, VoxelKeyHash> current_hit_keys_;
  std::vector<VoxelKey> free_keys_scratch_;
  std::unordered_set<VoxelKey, VoxelKeyHash> current_dynamic_keys_;
  std::unordered_map<VoxelKey, const Cell *, VoxelKeyHash> candidate_cells_scratch_;
  std::unordered_set<VoxelKey, VoxelKeyHash> visited_scratch_;
  std::deque<VoxelKey> cluster_queue_scratch_;
  std::vector<ClusterTrack> cluster_tracks_;
  std::vector<DynamicCluster> last_dynamic_clusters_;
  double last_cluster_update_s_{-1.0};
  std::uint32_t next_cluster_id_{1};
  SensorOrigin last_sensor_origin_{};
};

using LiveVoxelLayer = MotionLayer;

}  // namespace lingtu::nav::endpoint
