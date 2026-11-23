#include "octoplanner3d_core.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "mls_backend.hpp"
#include "planner.hpp"
#include "lingtu/maps/no_go.hpp"

namespace octoplanner3d::runtime {
namespace {

constexpr std::size_t kMaxTemporaryBlockedRegions = 64U;
constexpr double kMaxTemporaryOverlayRasterCells = 500000.0;
constexpr double kMetricToleranceEpsilonM = 1e-6;

global_planner::PointPose toPlannerPoint(const Point & point)
{
  global_planner::PointPose out;
  out.x = point.x;
  out.y = point.y;
  out.z = point.z;
  out.yaw = point.yaw;
  if (!std::isfinite(out.x) || !std::isfinite(out.y) || !std::isfinite(out.z) ||
      (out.yaw && !std::isfinite(*out.yaw))) {
    throw std::runtime_error("point contains non-finite value");
  }
  return out;
}

Point fromPlannerPoint(const global_planner::PointPose & point)
{
  return Point{point.x, point.y, point.z, point.yaw};
}

void copyOverlayIdentity(const PlanRequest & request, PlanResult & result)
{
  result.overlay_revision = request.temporary_overlay.revision;
  result.overlay_frame_epoch = request.temporary_overlay.frame_epoch;
  result.overlay_obstacle_generation = request.temporary_overlay.obstacle_generation;
}

std::string validateTemporaryOverlay(const PlanRequest & request)
{
  const auto & overlay = request.temporary_overlay;
  if (overlay.empty()) {
    return {};
  }
  if (overlay.revision == 0U) {
    return "temporary_overlay_revision_missing";
  }
  if (overlay.frame_epoch == 0U) {
    return "temporary_overlay_frame_epoch_missing";
  }
  if (overlay.obstacle_generation == 0U) {
    return "temporary_overlay_obstacle_generation_missing";
  }
  if (overlay.blocked_regions.size() > kMaxTemporaryBlockedRegions) {
    return "temporary_overlay_region_limit_exceeded";
  }
  for (const auto & region : overlay.blocked_regions) {
    const double min_x = region.center.x - region.radius_xy_m;
    const double max_x = region.center.x + region.radius_xy_m;
    const double min_y = region.center.y - region.radius_xy_m;
    const double max_y = region.center.y + region.radius_xy_m;
    if (!std::isfinite(region.center.x) || !std::isfinite(region.center.y) ||
        !std::isfinite(region.center.z) || !std::isfinite(region.radius_xy_m) ||
        !std::isfinite(region.min_z) || !std::isfinite(region.max_z) ||
        !std::isfinite(min_x) || !std::isfinite(max_x) ||
        !std::isfinite(min_y) || !std::isfinite(max_y) ||
        region.radius_xy_m <= 0.0 || region.min_z > region.max_z) {
      return "temporary_overlay_region_invalid";
    }
  }
  return {};
}

std::vector<global_planner::ExternalBlockedRegion> toPlannerBlockedRegions(
  const lingtu::nav::plan::GlobalPlanTemporaryOverlay & overlay)
{
  std::vector<global_planner::ExternalBlockedRegion> regions;
  regions.reserve(overlay.blocked_regions.size());
  for (const auto & region : overlay.blocked_regions) {
    global_planner::ExternalBlockedRegion converted;
    converted.center = toPlannerPoint(region.center);
    converted.radius_xy_m = region.radius_xy_m;
    converted.min_z = region.min_z;
    converted.max_z = region.max_z;
    regions.push_back(converted);
  }
  return regions;
}

std::string validateTemporaryOverlayForBounds(
  double resolution,
  double map_min_x, double map_min_y, double map_min_z,
  double map_max_x, double map_max_y, double map_max_z,
  const PlanRequest & request)
{
  if (request.temporary_overlay.empty()) {
    return {};
  }
  if (!std::isfinite(resolution) || resolution <= 0.0) {
    return "temporary_overlay_map_resolution_invalid";
  }

  double total_cells = 0.0;
  for (const auto & region : request.temporary_overlay.blocked_regions) {
    const double min_x = std::max(map_min_x, region.center.x - region.radius_xy_m);
    const double max_x = std::min(map_max_x, region.center.x + region.radius_xy_m);
    const double min_y = std::max(map_min_y, region.center.y - region.radius_xy_m);
    const double max_y = std::min(map_max_y, region.center.y + region.radius_xy_m);
    const double min_z = std::max(map_min_z, region.min_z);
    const double max_z = std::min(map_max_z, region.max_z);
    if (min_x > max_x || min_y > max_y || min_z > max_z) {
      continue;
    }

    const double x_cells = std::ceil((max_x - min_x) / resolution) + 1.0;
    const double y_cells = std::ceil((max_y - min_y) / resolution) + 1.0;
    const double z_cells = std::ceil((max_z - min_z) / resolution) + 1.0;
    const double region_cells = x_cells * y_cells * z_cells;
    if (!std::isfinite(region_cells) || region_cells <= 0.0 ||
        region_cells > kMaxTemporaryOverlayRasterCells - total_cells) {
      return "temporary_overlay_raster_budget_exceeded";
    }
    total_cells += region_cells;
  }
  return {};
}

bool isPcdMapPath(const std::filesystem::path & path)
{
  const std::string extension = path.extension().string();
  return extension == ".pcd" || extension == ".PCD";
}

void requirePcdMapPath(const std::filesystem::path & path)
{
  if (!std::filesystem::exists(path)) {
    throw std::runtime_error("map_path does not exist: " + path.string());
  }
  if (!isPcdMapPath(path)) {
    throw std::runtime_error(
      "OctoPlanner3D requires a .pcd point-cloud map (OctoMap .ot/.bt is no longer supported): " +
      path.string());
  }
}

double pcdVoxelResolution(const global_planner::PlannerConfig & config)
{
  return std::isfinite(config.search_resolution_m) && config.search_resolution_m >= 0.20
    ? config.search_resolution_m
    : 0.20;
}

double distanceToGoal(const Point & point, const Point & goal)
{
  const double dx = point.x - goal.x;
  const double dy = point.y - goal.y;
  const double dz = point.z - goal.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double xyDistanceToGoal(const Point & point, const Point & goal)
{
  const double dx = point.x - goal.x;
  const double dy = point.y - goal.y;
  return std::sqrt(dx * dx + dy * dy);
}

double zDistanceToGoal(const Point & point, const Point & goal)
{
  return std::abs(point.z - goal.z);
}

double nonnegativeOrDefault(double value, double fallback)
{
  if (std::isfinite(value) && value >= 0.0) {
    return value;
  }
  return fallback;
}

global_planner::PlannerConfig plannerConfig(const PlannerOptions & options)
{
  global_planner::PlannerConfig config;
  config.search_resolution_m = nonnegativeOrDefault(options.search_resolution_m, 0.10);
  config.surface_closing_radius_m = nonnegativeOrDefault(options.surface_closing_radius_m, 0.20);
  if (std::isfinite(options.robot_radius) && options.robot_radius > 0.0) {
    config.robot_radius = options.robot_radius;
  }
  config.body_offset_m = nonnegativeOrDefault(options.body_offset_m, 0.0);
  config.body_clearance_below_m =
    std::isfinite(options.body_clearance_below_m) && options.body_clearance_below_m > 0.0
    ? options.body_clearance_below_m
    : 0.0;
  config.body_clearance_above_m =
    std::isfinite(options.body_clearance_above_m) && options.body_clearance_above_m > 0.0
    ? options.body_clearance_above_m
    : 0.0;
  if (options.max_iterations > 0) {
    config.max_iterations = options.max_iterations;
  }
  config.snap_search_radius_cells =
    std::max(0, options.snap_search_radius_cells);
  config.terminal_goal_tolerance_m = nonnegativeOrDefault(options.terminal_goal_tolerance_m, 0.5);
  config.terminal_goal_xy_tolerance_m = nonnegativeOrDefault(
    options.terminal_goal_xy_tolerance_m, config.terminal_goal_tolerance_m);
  config.terminal_goal_z_tolerance_m = nonnegativeOrDefault(options.terminal_goal_z_tolerance_m, 0.75);
  config.body_collision = options.body_collision;
  config.ground_support = options.ground_support;
  config.direct_support_only = options.direct_support_only;
  config.support_depth_cells =
    std::max(1, options.support_depth_cells);
  config.support_height_m =
    std::isfinite(options.support_height_m) && options.support_height_m > 0.0
    ? options.support_height_m
    : 0.0;
  config.support_height_tolerance_m =
    std::isfinite(options.support_height_tolerance_m) && options.support_height_tolerance_m >= 0.0
    ? options.support_height_tolerance_m
    : 0.0;
  config.support_patch_radius_cells =
    std::max(0, options.support_patch_radius_cells);
  config.support_patch_min_samples =
    std::clamp(options.support_patch_min_samples, 0, 5);
  config.enable_preblocked_costmap = options.enable_preblocked_costmap;
  config.preblocked_costmap_radius_cells =
    std::max(0, options.preblocked_costmap_radius_cells);
  if (std::isfinite(options.preblocked_costmap_weight) &&
      options.preblocked_costmap_weight >= 0.0) {
    config.preblocked_costmap_weight = options.preblocked_costmap_weight;
  }
  config.lowest_traversable_only = options.lowest_traversable_only;
  if (std::isfinite(options.floor_change_penalty) && options.floor_change_penalty >= 0.0) {
    config.floor_change_penalty = options.floor_change_penalty;
  }
  if (std::isfinite(options.max_step_height) && options.max_step_height >= 0.0) {
    config.max_step_height = options.max_step_height;
  }
  if (std::isfinite(options.max_slope) && options.max_slope >= 0.0) {
    config.max_slope = options.max_slope;
  }
  config.same_floor_preference = options.same_floor_preference;
  if (std::isfinite(options.same_floor_z_tolerance) &&
      options.same_floor_z_tolerance >= 0.0) {
    config.same_floor_z_tolerance = options.same_floor_z_tolerance;
  }
  config.obstacle_clearance_radius_cells =
    std::max(0, options.obstacle_clearance_radius_cells);
  if (std::isfinite(options.obstacle_clearance_weight) &&
      options.obstacle_clearance_weight >= 0.0) {
    config.obstacle_clearance_weight = options.obstacle_clearance_weight;
  }
  return config;
}

bool sameOverlay(
  const lingtu::nav::plan::GlobalPlanTemporaryOverlay & lhs,
  const lingtu::nav::plan::GlobalPlanTemporaryOverlay & rhs)
{
  if (lhs.revision != rhs.revision ||
      lhs.frame_epoch != rhs.frame_epoch ||
      lhs.obstacle_generation != rhs.obstacle_generation ||
      lhs.blocked_regions.size() != rhs.blocked_regions.size()) {
    return false;
  }
  for (std::size_t i = 0; i < lhs.blocked_regions.size(); ++i) {
    const auto & a = lhs.blocked_regions[i];
    const auto & b = rhs.blocked_regions[i];
    if (a.center.x != b.center.x || a.center.y != b.center.y ||
        a.center.z != b.center.z || a.radius_xy_m != b.radius_xy_m ||
        a.min_z != b.min_z || a.max_z != b.max_z) {
      return false;
    }
  }
  return true;
}

}  // namespace

bool pcdConversionEnabled()
{
  return false;
}

namespace {

PlanResult cancelledResult(
  const PlanRequest & request,
  const std::chrono::steady_clock::time_point & started)
{
  PlanResult result;
  result.options = request.options;
  copyOverlayIdentity(request, result);
  result.cancelled = true;
  result.failure_reason = "cancelled";
  result.elapsed_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - started).count();
  return result;
}

PlanResult invalidTemporaryOverlayResult(
  const PlanRequest & request,
  std::string failure_reason,
  const std::chrono::steady_clock::time_point & started)
{
  PlanResult result;
  result.options = request.options;
  result.failure_reason = std::move(failure_reason);
  copyOverlayIdentity(request, result);
  result.elapsed_ms = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - started).count();
  return result;
}

std::string endpointResolutionFailureReason(
  const global_planner::OctoPlanner3D::EndpointResolutionInfo & resolution)
{
  using Failure = global_planner::OctoPlanner3D::EndpointResolutionInfo::Failure;
  switch (resolution.failure) {
    case Failure::StartSnapExhausted:
      if (resolution.start_raw_outside_bounds) return "start_outside_static_map";
      switch (resolution.start_failure) {
        case global_planner::OctoPlanner3D::TraversabilityFailure::OccupiedBody:
          return "start_occupied";
        case global_planner::OctoPlanner3D::TraversabilityFailure::GroundSupport:
          return "start_unsupported";
        case global_planner::OctoPlanner3D::TraversabilityFailure::ExternalPreblockedBelow:
        case global_planner::OctoPlanner3D::TraversabilityFailure::ExternalPreblockedBody:
          return "start_temporary_obstacle";
        default: return "start_snap_exhausted";
      }
    case Failure::GoalSnapExhausted:
      return resolution.goal_raw_outside_bounds
        ? "goal_outside_static_map"
        : "goal_snap_exhausted";
    case Failure::None:
      return {};
  }
  return {};
}

PlanResult runPreparedPlanner(
  global_planner::OctoPlanner3D & planner,
  const PlanRequest & request,
  const CancelCheck & cancel_check,
  const std::chrono::steady_clock::time_point & started)
{
  if (cancel_check && cancel_check()) {
    return cancelledResult(request, started);
  }
  auto start = toPlannerPoint(request.start);
  const auto goal = toPlannerPoint(request.goal);
  std::vector<global_planner::PointPose> native_path;
  struct ClearRequestChecks {
    global_planner::OctoPlanner3D &planner;
    ~ClearRequestChecks() {
      planner.setCancelCheck({});
    }
  } clear_request_checks{planner};
  planner.setCancelCheck(cancel_check);
  planner.makePlan(start, goal);
  planner.getPlannerResults(native_path);
  const auto endpoint_resolution = planner.endpointResolution();
  const auto search_info = planner.searchInfo();

  PlanResult result;
  result.options = request.options;
  result.used_surface_graph = search_info.used_surface_graph;
  result.used_rust_graph = search_info.used_rust_graph;
  result.rust_fallback = search_info.rust_fallback;
  result.rust_failure_kind = search_info.rust_failure_kind;
  result.rust_failure = search_info.rust_failure;
  result.rust_failure_stage = search_info.rust_failure_stage;
  result.rust_failure_segment = search_info.rust_failure_segment;
  result.rust_failure_cell_x = search_info.rust_failure_cell_x;
  result.rust_failure_cell_y = search_info.rust_failure_cell_y;
  result.rust_failure_cell_z = search_info.rust_failure_cell_z;
  result.rust_query_failures = search_info.rust_query_failures;
  result.rust_geometry_rejections = search_info.rust_geometry_rejections;
  result.rust_other_failures = search_info.rust_other_failures;
  copyOverlayIdentity(request, result);
  result.cancelled = search_info.outcome == global_planner::OctoPlanner3D::SearchInfo::Outcome::Cancelled ||
                     (cancel_check && cancel_check());
  if (result.cancelled) {
    return cancelledResult(request, started);
  }
  result.path.reserve(native_path.size());
  for (std::size_t i = 0; i < native_path.size(); ++i) {
    result.path.push_back(fromPlannerPoint(native_path[i]));
  }
  if (native_path.empty()) {
    result.failure_reason = endpointResolutionFailureReason(endpoint_resolution);
    if (search_info.outcome == global_planner::OctoPlanner3D::SearchInfo::Outcome::IterationLimit) {
      result.failure_reason = "search_iteration_limit";
    }
  }
  result.ok = !result.path.empty();
  if (!result.ok && result.failure_reason.empty()) {
    result.failure_reason = "empty_path";
  }
  if (!result.path.empty()) {
    result.goal_error_m = distanceToGoal(result.path.back(), request.goal);
    result.goal_xy_error_m = xyDistanceToGoal(result.path.back(), request.goal);
    result.goal_z_error_m = zDistanceToGoal(result.path.back(), request.goal);
    const double terminal_xy_tolerance = nonnegativeOrDefault(
      request.options.terminal_goal_xy_tolerance_m,
      nonnegativeOrDefault(request.options.terminal_goal_tolerance_m, 0.5));
    result.reached_goal =
      result.goal_xy_error_m <= terminal_xy_tolerance + kMetricToleranceEpsilonM;
  }

  const auto finished = std::chrono::steady_clock::now();
  result.elapsed_ms =
    std::chrono::duration<double, std::milli>(finished - started).count();
  return result;
}

}  // namespace

PlanResult runPlan(
  const std::filesystem::path & map_path,
  const PlanRequest & request,
  const CancelCheck & cancel_check)
{
  if (map_path.empty()) {
    throw std::runtime_error("map_path must not be empty");
  }
  const auto started = std::chrono::steady_clock::now();
  if (cancel_check && cancel_check()) {
    return cancelledResult(request, started);
  }
  const std::string overlay_error = validateTemporaryOverlay(request);
  if (!overlay_error.empty()) {
    return invalidTemporaryOverlayResult(request, overlay_error, started);
  }
  auto constrained = request;
  if (!constrained.no_go_regions) {
    constrained.no_go_regions = std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(
        lingtu::maps::ReadNoGoRegions(map_path.parent_path()));
  }
  requirePcdMapPath(map_path);
  global_planner::OctoPlanner3D planner;
  const auto config = plannerConfig(constrained.options);
  planner.setConfig(config);
  planner.setCancelCheck(cancel_check);
  planner.setExternalPreblockedRegions(toPlannerBlockedRegions(constrained.temporary_overlay));
  planner.setNoGoRegions(constrained.no_go_regions);
  try {
    planner.setPcdMap(map_path.string(), pcdVoxelResolution(config));
  } catch (const global_planner::OctoPlanner3D::Cancelled &) {
    return cancelledResult(constrained, started);
  }
  double min_x = 0.0, min_y = 0.0, min_z = 0.0, max_x = 0.0, max_y = 0.0, max_z = 0.0;
  if (planner.mapMetricBounds(min_x, min_y, min_z, max_x, max_y, max_z)) {
    const std::string overlay_map_error = validateTemporaryOverlayForBounds(
      planner.mapResolution(), min_x, min_y, min_z, max_x, max_y, max_z, constrained);
    if (!overlay_map_error.empty()) {
      return invalidTemporaryOverlayResult(constrained, overlay_map_error, started);
    }
  }
  return runPreparedPlanner(planner, constrained, cancel_check, started);
}

namespace {

std::optional<global_planner::mls::CacheKey> makeCacheKey(
  const std::filesystem::path & map_path,
  const lingtu::nav::plan::MapIdentity & identity,
  const global_planner::PlannerConfig & config)
{
  std::error_code ec;
  const auto file_size = std::filesystem::file_size(map_path, ec);
  if (ec) {
    return std::nullopt;
  }
  const auto mtime = std::filesystem::last_write_time(map_path, ec);
  if (ec) {
    return std::nullopt;
  }
  global_planner::mls::CacheKey key;
  key.map_id = identity.map_id;
  key.content_epoch = identity.content_epoch;
  key.frame_id = identity.frame_id;
  key.source_file_size = static_cast<std::uint64_t>(file_size);
  // Raw file_time_type ticks (ns on POSIX, 100 ns on Windows) avoid int64 overflow from MSVC's 1601 epoch.
  key.source_mtime_ns = static_cast<std::int64_t>(mtime.time_since_epoch().count());
  key.profile = config.preparation();
  return key;
}

std::filesystem::path profileSlotPath(
  const std::filesystem::path & directory,
  const lingtu::nav::plan::MapIdentity & identity,
  const global_planner::PlannerConfig & config)
{
  // Deterministic slot name from (map_id, frame_id, preparation profile) so distinct
  // profiles coexist in `.nav/` while map/ABI updates atomically replace the same slot.
  std::uint64_t h = 14695981039346656037ULL;
  const auto mix_bytes = [&h](const void * data, std::size_t len) {
    const auto * bytes = static_cast<const unsigned char *>(data);
    for (std::size_t i = 0; i < len; ++i) {
      h ^= static_cast<std::uint64_t>(bytes[i]);
      h *= 1099511628211ULL;
    }
  };
  const auto mix_str = [&](const std::string & s) {
    const std::uint64_t len = s.size();
    mix_bytes(&len, sizeof(len));
    mix_bytes(s.data(), s.size());
  };
  mix_str(identity.map_id);
  mix_str(identity.frame_id);
  for (double value : config.preparation()) {
    const double normalized = (value == 0.0) ? 0.0 : value;
    std::uint64_t bits = 0;
    std::memcpy(&bits, &normalized, sizeof(bits));
    mix_bytes(&bits, sizeof(bits));
  }
  char name[32];
  std::snprintf(name, sizeof(name), "profile-%016llx.bin", static_cast<unsigned long long>(h));
  return directory / name;
}

}  // namespace

struct PlannerSession::Impl {
  mutable std::mutex mutex;
  lingtu::nav::plan::MapIdentity map_identity;
  bool map_loaded{false};
  std::unique_ptr<global_planner::OctoPlanner3D> planner;
  PlannerOptions options;
  lingtu::nav::plan::GlobalPlanTemporaryOverlay overlay;
  std::size_t map_load_count{0};
  std::size_t prepare_count{0};
  std::size_t cache_load_count{0};
  std::filesystem::path cache_directory;
  std::filesystem::path map_path;

  void loadMap(const std::filesystem::path & path,
               const lingtu::nav::plan::MapIdentity & identity)
  {
    if (map_loaded && lingtu::nav::plan::sameMapIdentity(map_identity, identity)) {
      return;
    }
    requirePcdMapPath(path);
    map_loaded = true;
    map_identity = identity;
    map_path = path;
    planner.reset();
  }

  bool preparePlanner(const PlannerOptions & requested_options,
                      const lingtu::nav::plan::GlobalPlanTemporaryOverlay & requested_overlay,
                      const CancelCheck & cancel_check = {})
  {
    const auto config = plannerConfig(requested_options);
    if (planner && plannerConfig(options).preparation() == config.preparation()) {
      planner->setQuery(config);
      options = requested_options;
      if (!sameOverlay(overlay, requested_overlay)) {
        planner->setExternalPreblockedRegions(toPlannerBlockedRegions(requested_overlay));
        overlay = requested_overlay;
      }
      return true;
    }
    if (cancel_check && cancel_check()) {
      return false;
    }
    auto prepared = std::make_unique<global_planner::OctoPlanner3D>();
    prepared->setConfig(config);
    prepared->setCancelCheck(cancel_check);
    const double resolution = pcdVoxelResolution(config);
    std::optional<global_planner::mls::CacheKey> cache_key;
    std::filesystem::path cache_slot;
    bool loaded_from_cache = false;
    if (!cache_directory.empty()) {
      cache_key = makeCacheKey(map_path, map_identity, config);
      cache_slot = profileSlotPath(cache_directory, map_identity, config);
      if (cache_key) {
        try {
          if (auto cached = global_planner::mls::PreparedArtifactHandle::loadCache(
                cache_slot.string(), *cache_key))
          {
            prepared->setPreparedArtifact(
              map_path.string(),
              resolution,
              std::make_shared<global_planner::mls::PreparedArtifactHandle>(std::move(*cached)));
            loaded_from_cache = true;
            ++cache_load_count;
            std::fprintf(
              stderr, "OctoPlanner3D restored prepared map: %s\n", cache_slot.string().c_str());
          }
        } catch (const std::exception & error) {
          std::fprintf(
            stderr, "OctoPlanner3D prepared map unavailable: %s\n", error.what());
        }
      }
    }
    if (!loaded_from_cache) {
      try {
        prepared->setPcdMap(map_path.string(), resolution);
        if (cancel_check && cancel_check()) return false;
      } catch (const global_planner::OctoPlanner3D::Cancelled &) {
        return false;
      }
      ++map_load_count;
      if (!cache_directory.empty() && cache_key &&
          prepared->artifact() && prepared->artifact()->rust_graph)
      {
        try {
          prepared->artifact()->rust_graph->saveCache(cache_slot.string(), *cache_key);
          std::fprintf(
            stderr, "OctoPlanner3D saved prepared map: %s\n", cache_slot.string().c_str());
        } catch (const std::exception & error) {
          std::fprintf(
            stderr, "OctoPlanner3D prepared map not saved: %s\n", error.what());
        }
      }
    }
    prepared->setExternalPreblockedRegions(toPlannerBlockedRegions(requested_overlay));
    planner = std::move(prepared);
    options = requested_options;
    overlay = requested_overlay;
    ++prepare_count;
    return true;
  }
};

PlannerSession::PlannerSession(std::filesystem::path cache_directory)
: impl_(std::make_unique<Impl>())
{
  impl_->cache_directory = std::move(cache_directory);
}

PlannerSession::~PlannerSession() = default;

void PlannerSession::prepare(
  const std::filesystem::path & map_path,
  const lingtu::nav::plan::MapIdentity & map_identity,
  const PlannerOptions & options)
{
  if (map_path.empty() || !map_identity.valid()) {
    throw std::runtime_error("planner preparation requires an active map identity");
  }
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->loadMap(map_path, map_identity);
  impl_->preparePlanner(options, {});
}

PlanResult PlannerSession::run(
  const std::filesystem::path & map_path,
  const lingtu::nav::plan::MapIdentity & map_identity,
  const PlanRequest & request,
  const CancelCheck & cancel_check)
{
  if (map_path.empty()) {
    throw std::runtime_error("map_path must not be empty");
  }
  if (!map_identity.valid()) {
    throw std::runtime_error("map_identity must be complete");
  }

  const auto started = std::chrono::steady_clock::now();
  if (cancel_check && cancel_check()) {
    return cancelledResult(request, started);
  }
  const std::string overlay_error = validateTemporaryOverlay(request);
  if (!overlay_error.empty()) {
    auto result = invalidTemporaryOverlayResult(request, overlay_error, started);
    result.map_identity = map_identity;
    return result;
  }

  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->loadMap(map_path, map_identity);
  if (!impl_->preparePlanner(request.options, request.temporary_overlay, cancel_check)) {
    auto result = cancelledResult(request, started);
    result.map_identity = map_identity;
    return result;
  }
  double min_x = 0.0, min_y = 0.0, min_z = 0.0, max_x = 0.0, max_y = 0.0, max_z = 0.0;
  if (impl_->planner->mapMetricBounds(min_x, min_y, min_z, max_x, max_y, max_z)) {
    const std::string overlay_map_error = validateTemporaryOverlayForBounds(
      impl_->planner->mapResolution(), min_x, min_y, min_z, max_x, max_y, max_z, request);
    if (!overlay_map_error.empty()) {
      auto result = invalidTemporaryOverlayResult(request, overlay_map_error, started);
      result.map_identity = map_identity;
      return result;
    }
  }
  auto no_go_regions = request.no_go_regions;
  if (!no_go_regions) {
    no_go_regions = std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(
        lingtu::maps::ReadNoGoRegions(map_path.parent_path()));
  }
  impl_->planner->setNoGoRegions(std::move(no_go_regions));
  auto result = runPreparedPlanner(*impl_->planner, request, cancel_check, started);
  result.map_identity = map_identity;
  return result;
}

std::size_t PlannerSession::mapLoadCount() const
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->map_load_count;
}

PlanningMapProjection PlannerSession::project(
  const std::filesystem::path & map_path,
  const lingtu::nav::plan::MapIdentity & map_identity,
  const PlannerOptions & options, double reference_z,
  const CancelCheck & cancel_check)
{
  if (map_path.empty() || !map_identity.valid()) {
    throw std::runtime_error("planning projection requires an active map identity");
  }
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->loadMap(map_path, map_identity);
  if (!impl_->preparePlanner(options, {}, cancel_check))
    return {false, "cancelled", map_identity};
  impl_->planner->setNoGoRegions(std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(
      lingtu::maps::ReadNoGoRegions(map_path.parent_path())));
  impl_->planner->setCancelCheck(cancel_check);
  auto slice = impl_->planner->projectPlanningSlice(reference_z);
  return {slice.available, std::move(slice.reason), map_identity, slice.resolution,
          slice.rows, slice.cols, {slice.origin.x, slice.origin.y, slice.origin.z},
          slice.reference_z, std::move(slice.cells)};
}

std::size_t PlannerSession::prepareCount() const
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->prepare_count;
}

std::size_t PlannerSession::cacheLoadCount() const
{
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->cache_load_count;
}

}  // namespace octoplanner3d::runtime
