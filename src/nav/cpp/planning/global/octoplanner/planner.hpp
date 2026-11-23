#pragma once

#include <lingtu/settings.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "lingtu/maps/no_go.hpp"

namespace global_planner {

struct GridIndex {
  int x;
  int y;
  int z;

  bool operator==(const GridIndex& other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

struct PointPose {
  double x;
  double y;
  double z;
  std::optional<double> yaw{};
};

struct ExternalBlockedRegion {
  PointPose center{};
  double radius_xy_m{0.0};
  double min_z{0.0};
  double max_z{0.0};
};

struct PlannerConfig {
  double surface_closing_radius_m{::lingtu::settings::global::native_nav::global::surface_closing_radius_m};
  double search_resolution_m{::lingtu::settings::global::native_nav::global::search_resolution_m};
  double robot_radius{0.20};
  double body_offset_m{0.0};
  double body_clearance_below_m{0.0};
  double body_clearance_above_m{0.0};
  // Off: occupancy is checked at the route centre only; SCAN owns the body.
  // No-go regions and external preblocked cells still use the body extent.
  bool body_collision{::lingtu::settings::global::native_nav::global::body_collision};
  int max_iterations{::lingtu::settings::global::native_nav::global::max_iterations};
  int snap_search_radius_cells{::lingtu::settings::global::native_nav::global::snap_search_radius_cells};
  double terminal_goal_tolerance_m{::lingtu::settings::global::native_nav::global::terminal_tolerance_m};
  double terminal_goal_xy_tolerance_m{::lingtu::settings::global::native_nav::global::terminal_xy_tolerance_m};
  double terminal_goal_z_tolerance_m{::lingtu::settings::global::native_nav::global::terminal_z_tolerance_m};
  bool ground_support{::lingtu::settings::global::native_nav::global::ground_support};
  // Normal navigation consumes prepared inferred support; direct-only is diagnostic.
  bool direct_support_only{::lingtu::settings::global::native_nav::global::direct_support_only};
  int support_depth_cells{::lingtu::settings::global::native_nav::global::support_depth_cells};
  double support_height_m{::lingtu::settings::global::standalone::native_nav::global::support_height_m};
  double support_height_tolerance_m{::lingtu::settings::global::standalone::native_nav::global::support_height_tolerance_m};
  int support_patch_radius_cells{::lingtu::settings::global::native_nav::global::support_patch_radius_cells};
  int support_patch_min_samples{::lingtu::settings::global::native_nav::global::support_patch_min_samples};
  bool enable_preblocked_costmap{::lingtu::settings::global::native_nav::global::preblocked};
  int preblocked_costmap_radius_cells{::lingtu::settings::global::native_nav::global::preblocked_radius_cells};
  double preblocked_costmap_weight{::lingtu::settings::global::native_nav::global::preblocked_weight};
  bool lowest_traversable_only{::lingtu::settings::global::native_nav::global::lowest_traversable_only};
  double floor_change_penalty{::lingtu::settings::global::native_nav::global::floor_change_penalty};
  double max_step_height{::lingtu::settings::global::native_nav::global::max_step_height_m};
  double max_slope{::lingtu::settings::global::standalone::native_nav::global::max_slope};
  bool same_floor_preference{::lingtu::settings::global::native_nav::global::same_floor_preference};
  double same_floor_z_tolerance{::lingtu::settings::global::native_nav::global::same_floor_z_tolerance_m};
  int obstacle_clearance_radius_cells{::lingtu::settings::global::native_nav::global::obstacle_clearance_radius_cells};
  double obstacle_clearance_weight{::lingtu::settings::global::native_nav::global::obstacle_clearance_weight};

  std::array<double, 23> preparation() const {
    return {surface_closing_radius_m,
            search_resolution_m, robot_radius, body_offset_m, body_clearance_below_m, body_clearance_above_m,
            double(body_collision),
            double(ground_support), double(direct_support_only), double(support_depth_cells),
            support_height_m, support_height_tolerance_m, double(support_patch_radius_cells),
            double(support_patch_min_samples), double(enable_preblocked_costmap),
            double(preblocked_costmap_radius_cells), preblocked_costmap_weight,
            double(lowest_traversable_only), floor_change_penalty, max_step_height, max_slope,
            double(obstacle_clearance_radius_cells), obstacle_clearance_weight};
  }
};

namespace mls {
struct SurfaceCell {
  std::int32_t x{0};
  std::int32_t y{0};
  std::int32_t z{0};

  bool operator==(const SurfaceCell& other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};
class PreparedArtifactHandle;
}

// Map-derived state used by every route query. The surface and its sparse
// graph are one prepared artifact; they must be replaced together when the
// map or preparation geometry changes.
struct PlannerArtifact {
  std::shared_ptr<mls::PreparedArtifactHandle> rust_graph;
};

class OctoPlanner3D {
public:
  struct Cancelled {};
  enum class TraversabilityFailure {
    None,
    OutsideBounds,
    UnknownSpace,
    GroundSupport,
    ExternalPreblockedBelow,
    ExternalPreblockedBody,
    OccupiedBody,
  };

  struct EndpointResolutionInfo {
    enum class Failure {
      None,
      StartSnapExhausted,
      GoalSnapExhausted,
    };

    Failure failure{Failure::None};
    bool start_raw_outside_bounds{false};
    bool goal_raw_outside_bounds{false};
    bool start_snapped{false};
    bool goal_snapped{false};
    TraversabilityFailure start_failure{TraversabilityFailure::None};
  };

  struct SearchInfo {
    enum class Outcome { NotStarted, Found, Exhausted, IterationLimit, Cancelled };
    Outcome outcome{Outcome::NotStarted};
    int iterations{0};
    bool used_surface_graph{false};
    bool used_rust_graph{false};
    bool rust_fallback{false};
    std::string rust_failure_kind{"none"};
    std::string rust_failure{};
    std::string rust_failure_stage{"none"};
    std::int32_t rust_failure_segment{-1};
    std::int32_t rust_failure_cell_x{0};
    std::int32_t rust_failure_cell_y{0};
    std::int32_t rust_failure_cell_z{0};
    std::uint32_t rust_query_failures{0};
    std::uint32_t rust_geometry_rejections{0};
    std::uint32_t rust_other_failures{0};
  };

  OctoPlanner3D() = default;
  ~OctoPlanner3D() = default;

  void setConfig(const PlannerConfig& config);
  void setQuery(const PlannerConfig& config);

  void setCancelCheck(std::function<bool()> cancel_check);

  void setExternalPreblockedRegions(std::vector<ExternalBlockedRegion> regions);
  void setNoGoRegions(std::shared_ptr<const std::vector<lingtu::maps::NoGoRegion>> regions);

  void setPcdMap(const std::string& pcd_path, double resolution);
  void setPreparedArtifact(const std::string& pcd_path, double resolution,
                           std::shared_ptr<mls::PreparedArtifactHandle> handle);
  void setOccupiedCells(const std::vector<mls::SurfaceCell>& occupied,
                        const std::vector<mls::SurfaceCell>& known_free,
                        double resolution);
  bool hasMap() const noexcept { return !pcd_path_.empty() || !occupied_cells_.empty(); }
  double mapResolution() const;
  bool mapMetricBounds(double& min_x, double& min_y, double& min_z,
                       double& max_x, double& max_y, double& max_z) const;

  void makePlan(const PointPose start, const PointPose goal);

  void getPlannerResults(std::vector<PointPose>& plannerResults);

  EndpointResolutionInfo endpointResolution() const noexcept;
  SearchInfo searchInfo() const noexcept;
  std::shared_ptr<const PlannerArtifact> artifact() const { return artifact_; }

  struct PlanningSlice {
    bool available{false};
    std::string reason;
    double resolution{0.0};
    int rows{0};
    int cols{0};
    PointPose origin{};
    double reference_z{0.0};
    // X-fastest: 0 = unsupported/unclassified, 1 = allowed, 2 = body blocked.
    std::vector<std::uint8_t> cells;
  };
  PlanningSlice projectPlanningSlice(double reference_z, std::size_t max_cells = 250000) const;

  bool hasSurfaceSupport(const PointPose& point) const;
  // Metric translation limits only; callers establish bounds, support and policy.
  bool metricConnectionWithinLimits(const PointPose& from, const PointPose& to) const;

private:
  friend struct OctoPlannerGridQueryTest;

  void tryPlan();

  GridIndex worldToGrid(double x, double y, double z) const;
  PointPose gridToWorld(const GridIndex& idx) const;

  bool isInsideMetricBounds(const GridIndex& idx) const;
  bool isOccupiedCell(const GridIndex& idx) const;

  bool isExternalPreblockedAt(double x, double y, double z) const;
  bool noGoIntersects(const PointPose& from, const PointPose& to, double radius) const;
  bool isStepWithinLimits(double dx, double dy, double dz) const;

  void rebuildRustGraph();
  bool startPlan();

  PlannerConfig config_{};

  bool map_ready_{false};
  bool has_start_{false};
  bool has_goal_{false};
  bool planning_in_progress_{false};

  PointPose start_point_{};
  PointPose goal_point_{};

  EndpointResolutionInfo endpoint_resolution_{};
  SearchInfo search_info_{};
  std::vector<PointPose> planner_results_;

  std::function<bool()> cancel_check_;

  struct MetricBounds {
    std::array<double, 3> min{};
    std::array<double, 3> max{};
  };

  std::string pcd_path_;
  std::vector<mls::SurfaceCell> occupied_cells_;
  std::vector<mls::SurfaceCell> known_free_cells_;
  double resolution_{0.0};
  std::optional<MetricBounds> metric_bounds_;
  std::shared_ptr<PlannerArtifact> artifact_;

  std::vector<ExternalBlockedRegion> external_preblocked_regions_;
  std::shared_ptr<const std::vector<lingtu::maps::NoGoRegion>> no_go_regions_;
};

using GlobalPlanner = OctoPlanner3D;

}  // namespace global_planner
