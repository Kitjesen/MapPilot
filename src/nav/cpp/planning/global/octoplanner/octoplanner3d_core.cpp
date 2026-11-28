#include "octoplanner3d_core.hpp"

#include "lingtu/maps/no_go.hpp"
#include "lingtu_mls_core.h"

#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace octoplanner3d::runtime {
namespace {

LtMlsPose toRustPose(const Point& p) noexcept {
  return {{p.x, p.y, p.z}, p.yaw.value_or(0.0), static_cast<std::uint8_t>(p.yaw.has_value())};
}

LtMlsPlannerConfig toRustConfig(const PlannerOptions& o) noexcept {
  LtMlsPlannerConfig cfg{};
  cfg.surface_closing_radius_m = o.surface_closing_radius_m;
  cfg.search_resolution_m = o.search_resolution_m;
  cfg.robot_radius = o.robot_radius;
  cfg.body_offset_m = o.body_offset_m;
  cfg.body_clearance_below_m = o.body_clearance_below_m;
  cfg.body_clearance_above_m = o.body_clearance_above_m;
  cfg.terminal_goal_tolerance_m = o.terminal_goal_tolerance_m;
  cfg.terminal_goal_xy_tolerance_m = o.terminal_goal_xy_tolerance_m;
  cfg.terminal_goal_z_tolerance_m = o.terminal_goal_z_tolerance_m;
  cfg.support_height_m = o.support_height_m;
  cfg.support_height_tolerance_m = o.support_height_tolerance_m;
  cfg.preblocked_costmap_weight = o.preblocked_costmap_weight;
  cfg.floor_change_penalty = o.floor_change_penalty;
  cfg.max_step_height = o.max_step_height;
  cfg.max_slope = o.max_slope;
  cfg.same_floor_z_tolerance = o.same_floor_z_tolerance;
  cfg.obstacle_clearance_weight = o.obstacle_clearance_weight;
  cfg.max_iterations = o.max_iterations;
  cfg.snap_search_radius_cells = o.snap_search_radius_cells;
  cfg.support_depth_cells = o.support_depth_cells;
  cfg.support_patch_radius_cells = o.support_patch_radius_cells;
  cfg.support_patch_min_samples = o.support_patch_min_samples;
  cfg.preblocked_costmap_radius_cells = o.preblocked_costmap_radius_cells;
  cfg.obstacle_clearance_radius_cells = o.obstacle_clearance_radius_cells;
  cfg.body_collision = static_cast<std::uint8_t>(o.body_collision);
  cfg.ground_support = static_cast<std::uint8_t>(o.ground_support);
  cfg.direct_support_only = static_cast<std::uint8_t>(o.direct_support_only);
  cfg.enable_preblocked_costmap = static_cast<std::uint8_t>(o.enable_preblocked_costmap);
  cfg.lowest_traversable_only = static_cast<std::uint8_t>(o.lowest_traversable_only);
  cfg.same_floor_preference = static_cast<std::uint8_t>(o.same_floor_preference);
  return cfg;
}

std::vector<LtMlsExternalBlockedRegion> toRustOverlay(
    const lingtu::nav::plan::GlobalPlanTemporaryOverlay& overlay) {
  std::vector<LtMlsExternalBlockedRegion> out;
  out.reserve(overlay.blocked_regions.size());
  for (const auto& r : overlay.blocked_regions) {
    out.push_back({{r.center.x, r.center.y, r.center.z}, r.radius_xy_m, r.min_z, r.max_z});
  }
  return out;
}

std::vector<LtMlsMetricRegion> toRustNoGo(const std::vector<lingtu::maps::NoGoRegion>& regions) {
  std::vector<LtMlsMetricRegion> out;
  out.reserve(regions.size());
  for (const auto& r : regions) {
    out.push_back({{r.min[0], r.min[1], r.min[2]}, {r.max[0], r.max[1], r.max[2]}});
  }
  return out;
}

std::vector<LtMlsMetricRegion> resolveNoGoRegions(
    const std::filesystem::path& map_path,
    const std::shared_ptr<const std::vector<lingtu::maps::NoGoRegion>>& override_regions) {
  return override_regions ? toRustNoGo(*override_regions)
                          : toRustNoGo(lingtu::maps::ReadNoGoRegions(map_path.parent_path()));
}

// Stack-scoped per-call cancel bridge; never stored on PlannerSession.
struct CancelTrampoline {
  const CancelCheck* fn{nullptr};
  std::exception_ptr error{};

  static std::int32_t invoke(void* raw) noexcept {
    auto& self = *static_cast<CancelTrampoline*>(raw);
    try {
      return (self.fn && *self.fn && (*self.fn)()) ? 1 : 0;
    } catch (...) {
      self.error = std::current_exception();
      return 1;
    }
  }

  LtMlsCancelCheck callback() const noexcept {
    return (fn && *fn) ? &CancelTrampoline::invoke : nullptr;
  }

  void rethrowIfError() const {
    if (error) std::rethrow_exception(error);
  }
};

struct RustErrorGuard {
  char* ptr{nullptr};
  ~RustErrorGuard() { lt_mls_free_string(ptr); }

  std::string message(const char* fallback, std::int32_t code) const {
    return (ptr && ptr[0] != '\0') ? std::string(ptr)
                                   : std::string(fallback) + " (" + std::to_string(code) + ")";
  }
};

struct PlanResultGuard {
  LtMlsSessionPlanResult raw{};
  ~PlanResultGuard() { lt_mls_session_free_plan_result(&raw); }
};

struct ProjectionGuard {
  LtMlsSessionProjection raw{};
  ~ProjectionGuard() { lt_mls_session_free_projection(&raw); }
};

struct RunInputs {
  std::vector<LtMlsExternalBlockedRegion> overlay;
  std::vector<LtMlsMetricRegion> no_go;
  LtMlsSessionRunRequest raw{};

  RunInputs(const std::filesystem::path& map_path, const PlanRequest& req)
      : overlay(toRustOverlay(req.temporary_overlay)),
        no_go(resolveNoGoRegions(map_path, req.no_go_regions)) {
    raw.start = toRustPose(req.start);
    raw.goal = toRustPose(req.goal);
    raw.config = toRustConfig(req.options);
    raw.overlay_revision = req.temporary_overlay.revision;
    raw.overlay_frame_epoch = req.temporary_overlay.frame_epoch;
    raw.overlay_obstacle_generation = req.temporary_overlay.obstacle_generation;
    raw.overlay_regions = overlay.empty() ? nullptr : overlay.data();
    raw.overlay_regions_len = static_cast<std::uint64_t>(overlay.size());
    raw.no_go_regions = no_go.empty() ? nullptr : no_go.data();
    raw.no_go_regions_len = static_cast<std::uint64_t>(no_go.size());
  }
};

PlanResult unpackPlanResult(const LtMlsSessionPlanResult& raw, const PlanRequest& req,
                            const lingtu::nav::plan::MapIdentity& map_identity = {}) {
  PlanResult out;
  out.ok = raw.ok != 0U;
  out.reached_goal = raw.reached_goal != 0U;
  out.used_surface_graph = raw.meta.used_surface_graph != 0U;
  out.used_rust_graph = raw.meta.used_rust_graph != 0U;
  out.rust_fallback = raw.rust_fallback != 0U;
  out.rust_failure_kind = raw.rust_failure_kind ? raw.rust_failure_kind : "none";
  out.rust_failure = raw.rust_failure ? raw.rust_failure : "";
  out.rust_failure_stage = raw.rust_failure_stage ? raw.rust_failure_stage : "none";
  out.rust_failure_segment = raw.meta.failure_segment;
  out.rust_failure_cell_x = raw.meta.failure_cell.x;
  out.rust_failure_cell_y = raw.meta.failure_cell.y;
  out.rust_failure_cell_z = raw.meta.failure_cell.z;
  out.rust_query_failures = raw.rust_query_failures;
  out.rust_geometry_rejections = raw.rust_geometry_rejections;
  out.rust_other_failures = raw.rust_other_failures;
  out.cancelled = raw.cancelled != 0U;
  out.failure_reason = raw.failure_reason ? raw.failure_reason : "";
  out.goal_error_m = raw.goal_error_m;
  out.goal_xy_error_m = raw.goal_xy_error_m;
  out.goal_z_error_m = raw.goal_z_error_m;
  out.elapsed_ms = raw.elapsed_ms;
  out.options = req.options;
  out.map_identity = map_identity;
  out.overlay_revision = req.temporary_overlay.revision;
  out.overlay_frame_epoch = req.temporary_overlay.frame_epoch;
  out.overlay_obstacle_generation = req.temporary_overlay.obstacle_generation;
  if (raw.poses_ptr && raw.poses_len > 0U) {
    out.path.reserve(static_cast<std::size_t>(raw.poses_len));
    for (std::uint64_t i = 0U; i < raw.poses_len; ++i) {
      const auto& p = raw.poses_ptr[i];
      out.path.push_back({p.point.x, p.point.y, p.point.z,
                          p.has_yaw ? std::optional<double>(p.yaw) : std::nullopt});
    }
  }
  return out;
}

LtMlsSessionStats readStats(const LtMlsSession* session) {
  LtMlsSessionStats stats{};
  (void)lt_mls_session_stats(session, &stats);
  return stats;
}

}  // namespace

struct PlannerSession::Impl {
  LtMlsSession* session{nullptr};
  ~Impl() { lt_mls_session_free(session); }
};

PlannerSession::PlannerSession(std::filesystem::path cache_directory)
    : impl_(std::make_unique<Impl>()) {
  const std::string cache_str = cache_directory.string();
  impl_->session = lt_mls_session_create(cache_str.empty() ? nullptr : cache_str.c_str());
  if (!impl_->session) {
    throw std::runtime_error("failed to create Rust MLS planner session");
  }
}

PlannerSession::~PlannerSession() = default;

void PlannerSession::prepare(const std::filesystem::path& map_path,
                             const lingtu::nav::plan::MapIdentity& map_identity,
                             const PlannerOptions& options) {
  const std::string path_str = map_path.string();
  const LtMlsPlannerConfig cfg = toRustConfig(options);
  RustErrorGuard error;
  const std::int32_t rc = lt_mls_session_prepare(
      impl_->session, path_str.c_str(), map_identity.map_id.c_str(), map_identity.content_epoch,
      map_identity.frame_id.c_str(), &cfg, nullptr, nullptr, &error.ptr);
  if (rc < 0) {
    throw std::runtime_error(error.message("Rust MLS session prepare failed", rc));
  }
}

PlanResult PlannerSession::run(const std::filesystem::path& map_path,
                               const lingtu::nav::plan::MapIdentity& map_identity,
                               const PlanRequest& request, const CancelCheck& cancel_check) {
  if (map_path.empty()) throw std::runtime_error("map_path must not be empty");
  if (!map_identity.valid()) throw std::runtime_error("map_identity must be complete");
  const std::string path_str = map_path.string();
  const RunInputs inputs(map_path, request);
  CancelTrampoline cancel{&cancel_check, nullptr};
  PlanResultGuard result;
  RustErrorGuard error;
  const std::int32_t rc = lt_mls_session_run(
      impl_->session, path_str.c_str(), map_identity.map_id.c_str(), map_identity.content_epoch,
      map_identity.frame_id.c_str(), &inputs.raw, cancel.callback(), &cancel, &result.raw,
      &error.ptr);
  cancel.rethrowIfError();
  if (rc < 0) {
    throw std::runtime_error(error.message("Rust MLS session run failed", rc));
  }
  return unpackPlanResult(result.raw, request, map_identity);
}

std::size_t PlannerSession::mapLoadCount() const {
  return static_cast<std::size_t>(readStats(impl_->session).map_load_count);
}

std::size_t PlannerSession::prepareCount() const {
  return static_cast<std::size_t>(readStats(impl_->session).prepare_count);
}

std::size_t PlannerSession::cacheLoadCount() const {
  return static_cast<std::size_t>(readStats(impl_->session).cache_load_count);
}

PlanningMapProjection PlannerSession::project(const std::filesystem::path& map_path,
                                              const lingtu::nav::plan::MapIdentity& map_identity,
                                              const PlannerOptions& options, double reference_z,
                                              const CancelCheck& cancel_check) {
  if (map_path.empty() || !map_identity.valid()) {
    throw std::runtime_error("planning projection requires an active map identity");
  }
  const std::string path_str = map_path.string();
  const LtMlsPlannerConfig cfg = toRustConfig(options);
  const auto no_go = toRustNoGo(lingtu::maps::ReadNoGoRegions(map_path.parent_path()));
  CancelTrampoline cancel{&cancel_check, nullptr};
  ProjectionGuard proj;
  RustErrorGuard error;
  const std::int32_t rc = lt_mls_session_project(
      impl_->session, path_str.c_str(), map_identity.map_id.c_str(), map_identity.content_epoch,
      map_identity.frame_id.c_str(), &cfg, reference_z, 0U,
      no_go.empty() ? nullptr : no_go.data(), static_cast<std::uint64_t>(no_go.size()),
      cancel.callback(), &cancel, &proj.raw, &error.ptr);
  cancel.rethrowIfError();
  if (rc < 0) {
    throw std::runtime_error(error.message("Rust MLS session project failed", rc));
  }
  PlanningMapProjection out;
  out.available = proj.raw.available != 0U;
  out.reason = proj.raw.reason ? proj.raw.reason : "";
  out.map_identity = map_identity;
  out.resolution = proj.raw.resolution;
  out.rows = proj.raw.rows;
  out.cols = proj.raw.cols;
  out.origin = {proj.raw.origin.x, proj.raw.origin.y, proj.raw.origin.z, std::nullopt};
  out.reference_z = proj.raw.reference_z;
  if (proj.raw.cells_ptr && proj.raw.cells_len > 0U) {
    out.cells.assign(proj.raw.cells_ptr, proj.raw.cells_ptr + proj.raw.cells_len);
  }
  return out;
}

LiveClearResult PlannerSession::clearObservedObstacles(
    const lingtu::nav::plan::MapIdentity& map_identity,
    const std::vector<ObservedClearColumn>& columns) {
  LiveClearResult out;
  if (!map_identity.valid() || columns.empty()) return out;
  std::vector<LtMlsObservedClearColumn> raw_cols;
  raw_cols.reserve(columns.size());
  for (const auto& c : columns) {
    raw_cols.push_back({c.x, c.y, c.floor_z, c.clear_min_z, c.clear_max_z});
  }
  LtMlsLiveClearResult raw_result{};
  const std::int32_t rc = lt_mls_session_clear_observed(
      impl_->session, map_identity.map_id.c_str(), map_identity.content_epoch, raw_cols.data(),
      static_cast<std::uint64_t>(raw_cols.size()), &raw_result);
  if (rc == 0) {
    out.applied = raw_result.applied != 0U;
    out.cleared_cells = raw_result.cleared_cells;
    out.resolution_m = raw_result.resolution_m;
  }
  return out;
}

PlanResult runPlan(const std::filesystem::path& map_path, const PlanRequest& request,
                   const CancelCheck& cancel_check) {
  if (map_path.empty()) throw std::runtime_error("map_path must not be empty");
  const std::string path_str = map_path.string();
  const RunInputs inputs(map_path, request);
  CancelTrampoline cancel{&cancel_check, nullptr};
  PlanResultGuard result;
  RustErrorGuard error;
  const std::int32_t rc = lt_mls_run_plan_once(
      path_str.c_str(), &inputs.raw, cancel.callback(), &cancel, &result.raw, &error.ptr);
  cancel.rethrowIfError();
  if (rc < 0) {
    throw std::runtime_error(error.message("Rust MLS runPlan failed", rc));
  }
  return unpackPlanResult(result.raw, request);
}

}  // namespace octoplanner3d::runtime
