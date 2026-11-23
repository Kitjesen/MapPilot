#include "planner.hpp"
#include "mls_backend.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <utility>

namespace global_planner {
namespace {

const char* queryStageName(std::uint32_t stage) {
  switch (stage) {
    case LT_MLS_QUERY_GOAL_ATTACH: return "goal_attach";
    case LT_MLS_QUERY_START_ATTACH: return "start_attach";
    case LT_MLS_QUERY_ENDPOINT_ATTACH: return "endpoint_attach";
    case LT_MLS_QUERY_EDGE_SEARCH: return "edge_search";
    case LT_MLS_QUERY_ROUTE_GEOMETRY: return "route_geometry";
    case LT_MLS_QUERY_BUDGET: return "budget";
    case LT_MLS_QUERY_CANCELLED: return "cancelled";
    default: return "none";
  }
}

double pcdBodyHeight(const PlannerConfig& config, double resolution) {
  if (config.support_height_m > 0.0) {
    return config.support_height_m + std::max(resolution, config.body_clearance_above_m);
  }
  if (config.body_clearance_below_m > 0.0 || config.body_clearance_above_m > 0.0) {
    return std::max(resolution, config.body_clearance_below_m + config.body_clearance_above_m);
  }
  return 0.6;
}

std::pair<std::array<double, 3>, std::array<double, 3>> snapPcdMetricBounds(
    const LtMlsMetricRegion& bounds, double r, double body_h) {
  // Match pcd.rs voxelization: floor(x/r), floor(y/r), floor(z/r - 0.5).
  const auto snap_min = [r](double v) { return std::floor(v / r) * r; };
  const auto snap_max = [r](double v) { return (std::floor(v / r) + 1.0) * r; };
  const double min_z = std::floor(bounds.min.z / r - 0.5) * r;
  const double max_z = (std::floor(bounds.max.z / r - 0.5) + 1.0) * r + body_h;
  return {
      {snap_min(bounds.min.x), snap_min(bounds.min.y), min_z},
      {snap_max(bounds.max.x), snap_max(bounds.max.y), max_z}};
}

}  // namespace

void OctoPlanner3D::setConfig(const PlannerConfig& config) {
  const bool preparation_changed = config_.preparation() != config.preparation();
  config_ = config;
  if (hasMap()) {
    if (preparation_changed || !artifact_ || !artifact_->rust_graph) {
      rebuildRustGraph();
    }
  }
}

void OctoPlanner3D::setCancelCheck(std::function<bool()> cancel_check) {
  cancel_check_ = std::move(cancel_check);
}

void OctoPlanner3D::setQuery(const PlannerConfig& config) {
  config_.max_iterations = config.max_iterations;
  config_.snap_search_radius_cells = config.snap_search_radius_cells;
  config_.terminal_goal_tolerance_m = config.terminal_goal_tolerance_m;
  config_.terminal_goal_xy_tolerance_m = config.terminal_goal_xy_tolerance_m;
  config_.terminal_goal_z_tolerance_m = config.terminal_goal_z_tolerance_m;
  config_.same_floor_preference = config.same_floor_preference;
  config_.same_floor_z_tolerance = config.same_floor_z_tolerance;
}

void OctoPlanner3D::setExternalPreblockedRegions(std::vector<ExternalBlockedRegion> regions) {
  external_preblocked_regions_ = std::move(regions);
}

void OctoPlanner3D::setNoGoRegions(
    std::shared_ptr<const std::vector<lingtu::maps::NoGoRegion>> regions) {
  if (no_go_regions_ == regions) return;
  no_go_regions_ = std::move(regions);
}

void OctoPlanner3D::setPcdMap(const std::string& pcd_path, double resolution) {
  if (pcd_path.empty() || !std::isfinite(resolution) || resolution <= 0.0) {
    throw std::invalid_argument("PCD map requires a non-empty path and positive resolution");
  }
  pcd_path_ = pcd_path;
  occupied_cells_.clear();
  known_free_cells_.clear();
  resolution_ = resolution;
  metric_bounds_.reset();
  map_ready_ = false;
  artifact_ = std::make_shared<PlannerArtifact>();
  rebuildRustGraph();
  map_ready_ = artifact_ && artifact_->rust_graph;
}

void OctoPlanner3D::setPreparedArtifact(
    const std::string& pcd_path,
    double resolution,
    std::shared_ptr<mls::PreparedArtifactHandle> handle) {
  if (pcd_path.empty() || !std::isfinite(resolution) || resolution <= 0.0 || !handle) {
    throw std::invalid_argument("prepared artifact requires path, positive resolution, and handle");
  }
  pcd_path_ = pcd_path;
  occupied_cells_.clear();
  known_free_cells_.clear();
  resolution_ = resolution;
  metric_bounds_.reset();
  artifact_ = std::make_shared<PlannerArtifact>();
  artifact_->rust_graph = std::move(handle);
  const double body_h = pcdBodyHeight(config_, resolution_);
  if (const auto bounds = artifact_->rust_graph->bounds()) {
    const auto [min_b, max_b] = snapPcdMetricBounds(*bounds, resolution_, body_h);
    metric_bounds_ = MetricBounds{min_b, max_b};
  }
  map_ready_ = artifact_ && artifact_->rust_graph;
}

void OctoPlanner3D::setOccupiedCells(const std::vector<mls::SurfaceCell>& occupied,
                                     const std::vector<mls::SurfaceCell>& known_free,
                                     double resolution) {
  if (occupied.empty() || !std::isfinite(resolution) || resolution <= 0.0) {
    throw std::invalid_argument("occupied cell map requires non-empty cells and positive resolution");
  }
  pcd_path_.clear();
  occupied_cells_ = occupied;
  known_free_cells_ = known_free;
  resolution_ = resolution;
  metric_bounds_.reset();
  map_ready_ = false;
  artifact_ = std::make_shared<PlannerArtifact>();
  rebuildRustGraph();
  map_ready_ = artifact_ && artifact_->rust_graph;
}

void OctoPlanner3D::rebuildRustGraph() {
  if (!artifact_) return;
  if (!hasMap()) {
    artifact_->rust_graph.reset();
    metric_bounds_.reset();
    return;
  }
  if (cancel_check_ && cancel_check_()) throw Cancelled{};
  const double r = resolution_;
  const double body_h = pcdBodyHeight(config_, r);
  const int clearance = std::max(0, static_cast<int>(std::ceil(body_h / r - 1e-9)));
  const double closing = !config_.direct_support_only ? config_.surface_closing_radius_m : 0.0;
  const LtMlsConfig rust_surface_config{
      clearance,
      static_cast<std::uint32_t>(std::max(0.0, std::ceil(closing / r - 1e-9))),
      static_cast<float>(closing / r)};
  const auto rust_config = mls::rustGraphConfig(config_, r);
  if (!pcd_path_.empty()) {
    artifact_->rust_graph = std::make_shared<mls::PreparedArtifactHandle>(
        mls::PreparedArtifactHandle::createFromPcd(
            pcd_path_, r, rust_surface_config, rust_config, 1));
    if (const auto bounds = artifact_->rust_graph->bounds()) {
      const auto [min_b, max_b] = snapPcdMetricBounds(*bounds, r, body_h);
      metric_bounds_ = MetricBounds{min_b, max_b};
    }
    return;
  }

  artifact_->rust_graph = std::make_shared<mls::PreparedArtifactHandle>(
      mls::PreparedArtifactHandle::create(
          occupied_cells_, known_free_cells_, rust_surface_config, rust_config, 1));
  std::int32_t min_x = std::numeric_limits<std::int32_t>::max();
  std::int32_t min_y = std::numeric_limits<std::int32_t>::max();
  std::int32_t min_z = std::numeric_limits<std::int32_t>::max();
  std::int32_t max_x = std::numeric_limits<std::int32_t>::min();
  std::int32_t max_y = std::numeric_limits<std::int32_t>::min();
  std::int32_t max_z = std::numeric_limits<std::int32_t>::min();
  for (const auto& cell : occupied_cells_) {
    min_x = std::min(min_x, cell.x); max_x = std::max(max_x, cell.x);
    min_y = std::min(min_y, cell.y); max_y = std::max(max_y, cell.y);
    min_z = std::min(min_z, cell.z); max_z = std::max(max_z, cell.z);
  }
  metric_bounds_ = MetricBounds{
      {min_x * r, min_y * r, min_z * r},
      {(max_x + 1) * r, (max_y + 1) * r, (max_z + 1) * r + body_h}};
}

void OctoPlanner3D::makePlan(const PointPose start, const PointPose goal) {
  endpoint_resolution_ = {};
  search_info_ = {};
  start_point_ = start;
  has_start_ = true;
  goal_point_ = goal;
  has_goal_ = true;
  tryPlan();
}

void OctoPlanner3D::tryPlan() {
  if (!map_ready_ || !has_start_ || !has_goal_ || planning_in_progress_) return;
  planning_in_progress_ = true;
  try {
    (void)startPlan();
  } catch (const Cancelled&) {
    planner_results_.clear();
    search_info_.outcome = SearchInfo::Outcome::Cancelled;
  } catch (...) {
    planning_in_progress_ = false;
    throw;
  }
  planning_in_progress_ = false;
}

void OctoPlanner3D::getPlannerResults(std::vector<PointPose>& plannerResults) {
  plannerResults = planner_results_;
}

OctoPlanner3D::EndpointResolutionInfo OctoPlanner3D::endpointResolution() const noexcept {
  return endpoint_resolution_;
}

OctoPlanner3D::SearchInfo OctoPlanner3D::searchInfo() const noexcept {
  return search_info_;
}

bool OctoPlanner3D::startPlan() {
  planner_results_.clear();
  endpoint_resolution_.start_raw_outside_bounds = !isInsideMetricBounds(
      worldToGrid(start_point_.x, start_point_.y, start_point_.z));
  endpoint_resolution_.goal_raw_outside_bounds = !isInsideMetricBounds(
      worldToGrid(goal_point_.x, goal_point_.y, goal_point_.z));
  if (cancel_check_ && cancel_check_()) throw Cancelled{};
  if (!artifact_ || !artifact_->rust_graph) return false;

  const auto graph_started = std::chrono::steady_clock::now();
  try {
    const double r = resolution_;
    const double lift_z = config_.support_height_m > 0.0 ? config_.support_height_m : 0.0;
    PointPose query_start = start_point_;
    PointPose query_goal = goal_point_;
    query_start.z -= lift_z;
    query_goal.z -= lift_z;

    LtMlsGroundConfig ground_cfg{};
    ground_cfg.resolution = r;
    ground_cfg.robot_radius = config_.robot_radius + config_.body_offset_m;
    ground_cfg.body_height = pcdBodyHeight(config_, r);
    ground_cfg.max_step = config_.max_step_height;
    ground_cfg.max_slope = config_.max_slope;
    ground_cfg.z_tolerance = std::max({
        config_.support_height_tolerance_m,
        config_.max_step_height,
        lift_z + r,
    });
    ground_cfg.max_snap_cells = config_.snap_search_radius_cells;
    ground_cfg.max_iterations = std::max(1, config_.max_iterations);
    ground_cfg.smooth = 1;

    std::vector<LtMlsMetricRegion> blocked_regions;
    const std::size_t nogo_count = no_go_regions_ ? no_go_regions_->size() : 0U;
    blocked_regions.reserve(nogo_count + external_preblocked_regions_.size());
    if (no_go_regions_) {
      for (const auto& region : *no_go_regions_) {
        blocked_regions.push_back({
            {region.min[0], region.min[1], region.min[2]},
            {region.max[0], region.max[1], region.max[2]}});
      }
    }
    for (const auto& region : external_preblocked_regions_) {
      if (!std::isfinite(region.center.x) || !std::isfinite(region.center.y) ||
          !std::isfinite(region.radius_xy_m) || !std::isfinite(region.min_z) ||
          !std::isfinite(region.max_z) || region.radius_xy_m <= 0.0 ||
          region.min_z > region.max_z) {
        continue;
      }
      blocked_regions.push_back({
          {region.center.x - region.radius_xy_m, region.center.y - region.radius_xy_m,
           region.min_z},
          {region.center.x + region.radius_xy_m, region.center.y + region.radius_xy_m,
           region.max_z}});
    }

    auto query = artifact_->rust_graph->groundQuery(
        query_start, query_goal, ground_cfg, blocked_regions, cancel_check_);
    using QueryStatus = mls::PreparedArtifactHandle::QueryStatus;
    search_info_.rust_failure_stage = queryStageName(query.failure_stage);
    search_info_.rust_failure_segment = query.failure_segment;
    search_info_.rust_failure_cell_x = query.failure_cell.x;
    search_info_.rust_failure_cell_y = query.failure_cell.y;
    search_info_.rust_failure_cell_z = query.failure_cell.z;
    if (query.status == QueryStatus::Cancelled) {
      search_info_.outcome = SearchInfo::Outcome::Cancelled;
      return false;
    }
    if (query.status == QueryStatus::Budget) {
      search_info_.outcome = SearchInfo::Outcome::IterationLimit;
      search_info_.rust_failure_kind = "query";
      search_info_.rust_failure = "Rust ground route budget exhausted";
      return false;
    }
    if (query.status == QueryStatus::GoalUnreachable ||
        query.status == QueryStatus::Exhausted ||
        query.status == QueryStatus::StartUnreachable) {
      const bool no_start = query.status == QueryStatus::StartUnreachable;
      const bool no_goal = query.status == QueryStatus::GoalUnreachable;
      search_info_.outcome = SearchInfo::Outcome::Exhausted;
      search_info_.rust_failure_kind = "query";
      search_info_.rust_failure = no_goal
          ? "Rust goal has no admissible surface"
          : no_start ? "Rust start has no admissible surface"
                     : std::string("Rust ground route exhausted at ") +
                           search_info_.rust_failure_stage;
      ++search_info_.rust_query_failures;
      if (no_start) {
        endpoint_resolution_.failure = EndpointResolutionInfo::Failure::StartSnapExhausted;
      }
      if (no_goal) {
        endpoint_resolution_.failure = EndpointResolutionInfo::Failure::GoalSnapExhausted;
      }
      if ((no_start || query.failure_stage == LT_MLS_QUERY_START_ATTACH) &&
          !endpoint_resolution_.start_raw_outside_bounds) {
        endpoint_resolution_.failure = EndpointResolutionInfo::Failure::StartSnapExhausted;
        if (noGoIntersects(start_point_, start_point_,
                           config_.robot_radius + config_.body_offset_m) ||
            isExternalPreblockedAt(start_point_.x, start_point_.y, start_point_.z)) {
          endpoint_resolution_.start_failure = TraversabilityFailure::ExternalPreblockedBody;
        }
      }
      return false;
    }
    auto poses = std::move(query.poses);
    if (poses.empty()) throw std::runtime_error("Rust ground route has no poses");
    if (poses.size() == 1U) poses.push_back(poses.front());
    if (lift_z > 0.0) {
      for (auto& pose : poses) pose.z += lift_z;
      const auto keepEndpointZ = [&](PointPose& end_pose, const PointPose& requested,
                                     const PointPose& neighbor, bool allow_terminal_clamp) {
        const double ground_z = end_pose.z - lift_z;
        const double dz = std::abs(end_pose.z - requested.z);
        const bool within_standing_band = dz <= config_.support_height_tolerance_m + 1e-6;
        const bool needed_for_terminal_z = allow_terminal_clamp &&
            std::isfinite(config_.terminal_goal_z_tolerance_m) &&
            dz > config_.terminal_goal_z_tolerance_m + 1e-6 &&
            requested.z - std::max(0.0, config_.body_clearance_below_m) >= ground_z - 1e-6;
        if ((within_standing_band || needed_for_terminal_z) &&
            std::hypot(end_pose.x - requested.x, end_pose.y - requested.y) <= 1e-4 &&
            hasSurfaceSupport(requested) &&
            metricConnectionWithinLimits(requested, neighbor)) {
          end_pose.z = requested.z;
        }
      };
      keepEndpointZ(poses.front(), start_point_, poses[1], false);
      keepEndpointZ(poses.back(), goal_point_, poses[poses.size() - 2U], true);
    }
    planner_results_ = std::move(poses);
    search_info_.outcome = SearchInfo::Outcome::Found;
    search_info_.used_surface_graph = true;
    search_info_.used_rust_graph = true;
    std::fprintf(stderr, "OctoPlanner3D Rust PCD ground route: waypoints=%zu graph_ms=%.3f\n",
        planner_results_.size(),
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - graph_started).count());
    return true;
  } catch (const std::exception& error) {
    search_info_.rust_failure_kind = "query";
    search_info_.rust_failure = error.what();
    ++search_info_.rust_query_failures;
    std::fprintf(stderr, "OctoPlanner3D Rust PCD ground query failed: %s\n", error.what());
    return false;
  }
}

}  // namespace global_planner
