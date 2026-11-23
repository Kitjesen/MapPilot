#include "planner.hpp"
#include "mls_backend.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

namespace global_planner {
namespace {

constexpr double kMetricToleranceEpsilonM = 1e-6;

std::pair<double, double> bodyVerticalExtent(const PlannerConfig& config, double resolution) {
  if (config.support_height_m <= 0.0) {
    const double above =
        (config.body_clearance_below_m > 0.0 || config.body_clearance_above_m > 0.0)
            ? std::max(resolution, config.body_clearance_below_m + config.body_clearance_above_m)
            : 0.6;
    return {0.0, above};
  }
  const bool explicit_body = config.body_clearance_below_m > 0.0 ||
                             config.body_clearance_above_m > 0.0;
  return {
      explicit_body ? std::max(0.0, config.body_clearance_below_m) : resolution,
      explicit_body ? std::max(0.0, config.body_clearance_above_m) : resolution,
  };
}

std::pair<double, double> surfaceQueryWindow(const PlannerConfig& config, double resolution) {
  const double stand_height = config.support_height_m > 0.0
      ? config.support_height_m : 0.0;
  const double window = std::max({
      config.support_height_tolerance_m,
      resolution,
      0.5 * stand_height,
  });
  return {stand_height, window};
}

std::optional<double> queryColumnSurface(
    const PlannerConfig& config,
    const mls::PreparedArtifactHandle& graph,
    const PointPose& point,
    double resolution) {
  const auto [stand_height, window] = surfaceQueryWindow(config, resolution);
  const auto ground = graph.height(
      point.x, point.y, point.z - stand_height, window, resolution);
  if (!ground) return std::nullopt;
  if (config.support_height_m > 0.0) {
    if (*ground >= point.z - kMetricToleranceEpsilonM) return std::nullopt;
  } else if (*ground - resolution >= point.z - kMetricToleranceEpsilonM) {
    return std::nullopt;
  }
  return ground;
}

}  // namespace

double OctoPlanner3D::mapResolution() const {
  return resolution_;
}

bool OctoPlanner3D::mapMetricBounds(double& min_x, double& min_y, double& min_z,
                                    double& max_x, double& max_y, double& max_z) const {
  if (metric_bounds_) {
    min_x = metric_bounds_->min[0];
    min_y = metric_bounds_->min[1];
    min_z = metric_bounds_->min[2];
    max_x = metric_bounds_->max[0];
    max_y = metric_bounds_->max[1];
    max_z = metric_bounds_->max[2];
    return true;
  }
  return false;
}

bool OctoPlanner3D::noGoIntersects(const PointPose& from,
                                   const PointPose& to, double radius) const {
  if (!no_go_regions_ || no_go_regions_->empty() || !hasMap()) return false;
  const auto [below, above] = bodyVerticalExtent(config_, mapResolution());
  for (const auto& region : *no_go_regions_) {
    if (lingtu::maps::SweptCylinderIntersectsNoGo(
            region, {from.x, from.y, from.z}, {to.x, to.y, to.z},
            radius, below, above))
      return true;
  }
  return false;
}

bool OctoPlanner3D::isExternalPreblockedAt(double x, double y, double z) const {
  if (!hasMap() || external_preblocked_regions_.empty()) return false;
  const auto [below, above] = bodyVerticalExtent(config_, mapResolution());
  const double reach = config_.robot_radius + config_.body_offset_m;
  for (const auto& region : external_preblocked_regions_) {
    if (region.radius_xy_m <= 0.0 || region.min_z > region.max_z) continue;
    if (z + above < region.min_z || z - below > region.max_z) continue;
    const double dx = std::abs(x - region.center.x);
    const double dy = std::abs(y - region.center.y);
    const double limit = region.radius_xy_m + reach;
    if (dx <= limit && dy <= limit) return true;
  }
  return false;
}

bool OctoPlanner3D::hasSurfaceSupport(const PointPose& point) const {
  if (!hasMap() || !map_ready_ || !std::isfinite(point.x) || !std::isfinite(point.y) ||
      !std::isfinite(point.z)) {
    return false;
  }
  if (!isInsideMetricBounds(worldToGrid(point.x, point.y, point.z))) return false;
  if (!config_.ground_support) return true;
  if (!artifact_ || !artifact_->rust_graph) return false;
  return queryColumnSurface(config_, *artifact_->rust_graph, point, mapResolution())
      .has_value();
}

bool OctoPlanner3D::isStepWithinLimits(double dx, double dy, double dz) const {
  const double rise = std::abs(dz);
  const double horizontal = std::hypot(dx, dy);
  if (config_.max_step_height > 0.0 && rise > config_.max_step_height + kMetricToleranceEpsilonM)
    return false;
  if (rise <= kMetricToleranceEpsilonM) return true;
  if (horizontal <= kMetricToleranceEpsilonM) return false;
  return config_.max_slope <= 0.0 ||
      rise <= config_.max_slope * horizontal + kMetricToleranceEpsilonM;
}

bool OctoPlanner3D::metricConnectionWithinLimits(
    const PointPose& from, const PointPose& to) const {
  if (!hasMap() || !map_ready_) return false;
  const double dx = to.x - from.x, dy = to.y - from.y, dz = to.z - from.z;
  if (isStepWithinLimits(dx, dy, dz)) return true;
  if (!config_.ground_support || std::hypot(dx, dy) <= kMetricToleranceEpsilonM ||
      (config_.max_step_height > 0.0 && std::abs(dz) > config_.max_step_height + kMetricToleranceEpsilonM) ||
      !artifact_ || !artifact_->rust_graph) {
    return false;
  }
  const double r = mapResolution();
  const auto a = queryColumnSurface(config_, *artifact_->rust_graph, from, r);
  const auto b = queryColumnSurface(config_, *artifact_->rust_graph, to, r);
  return a && b && std::abs(*a - *b) <= kMetricToleranceEpsilonM;
}

bool OctoPlanner3D::isInsideMetricBounds(const GridIndex& idx) const {
  double min_x = 0.0, min_y = 0.0, min_z = 0.0, max_x = 0.0, max_y = 0.0, max_z = 0.0;
  if (!mapMetricBounds(min_x, min_y, min_z, max_x, max_y, max_z)) return false;
  const auto p = gridToWorld(idx);
  return p.x >= min_x - kMetricToleranceEpsilonM && p.x <= max_x + kMetricToleranceEpsilonM &&
         p.y >= min_y - kMetricToleranceEpsilonM && p.y <= max_y + kMetricToleranceEpsilonM &&
         p.z >= min_z - kMetricToleranceEpsilonM && p.z <= max_z + kMetricToleranceEpsilonM;
}

bool OctoPlanner3D::isOccupiedCell(const GridIndex& idx) const {
  if (!artifact_ || !artifact_->rust_graph) return false;
  return artifact_->rust_graph->occupied(idx.x, idx.y, idx.z, idx.z);
}

OctoPlanner3D::PlanningSlice OctoPlanner3D::projectPlanningSlice(
    double reference_z, std::size_t max_cells) const {
  PlanningSlice result;
  result.reference_z = reference_z;
  double min_x = 0.0, min_y = 0.0, min_z = 0.0, max_x = 0.0, max_y = 0.0, max_z = 0.0;
  if (!hasMap() || !artifact_ || !artifact_->rust_graph || !std::isfinite(reference_z) ||
      !mapMetricBounds(min_x, min_y, min_z, max_x, max_y, max_z)) {
    result.reason = "planning_map_not_ready";
    return result;
  }
  const double r = mapResolution();
  result.resolution = r;
  const GridIndex minimum{
      static_cast<int>(std::floor(min_x / r + 1e-9)),
      static_cast<int>(std::floor(min_y / r + 1e-9)),
      static_cast<int>(std::floor(reference_z / r))};
  const GridIndex maximum{
      static_cast<int>(std::ceil(max_x / r - 1e-9)) - 1,
      static_cast<int>(std::ceil(max_y / r - 1e-9)) - 1,
      minimum.z};
  const auto cols = static_cast<std::int64_t>(maximum.x) - minimum.x + 1;
  const auto rows = static_cast<std::int64_t>(maximum.y) - minimum.y + 1;
  if (cols <= 0 || rows <= 0 || static_cast<std::uint64_t>(cols) > max_cells ||
      static_cast<std::uint64_t>(rows) > max_cells / static_cast<std::uint64_t>(cols)) {
    result.reason = "planning_map_grid_limit";
    return result;
  }
  const auto first = gridToWorld(minimum);
  result.origin = {first.x - result.resolution * 0.5,
                   first.y - result.resolution * 0.5, first.z};
  result.rows = static_cast<int>(rows);
  result.cols = static_cast<int>(cols);
  result.cells.resize(static_cast<std::size_t>(rows * cols), 0U);

  const auto [below, above] = bodyVerticalExtent(config_, r);
  const int low_z = static_cast<int>(std::floor((reference_z - below) / r + 1e-9));
  const int high_z = static_cast<int>(std::floor((reference_z + above) / r + 1e-9));
  const double reach = config_.robot_radius + config_.body_offset_m;
  const double expected_ground =
      config_.support_height_m > 0.0 ? reference_z - config_.support_height_m : reference_z;
  const double support_tol =
      std::max({config_.support_height_tolerance_m, config_.max_step_height, r});

  LtMlsSliceConfig slice_cfg{};
  slice_cfg.min_x = minimum.x;
  slice_cfg.min_y = minimum.y;
  slice_cfg.ref_z_cell = minimum.z;
  slice_cfg.low_z = low_z;
  slice_cfg.high_z = high_z;
  slice_cfg.rows = result.rows;
  slice_cfg.cols = result.cols;
  slice_cfg.resolution = r;
  slice_cfg.robot_radius = config_.robot_radius;
  slice_cfg.expected_ground = expected_ground;
  slice_cfg.support_tolerance = support_tol;
  slice_cfg.ground_support = static_cast<std::uint8_t>(config_.ground_support ? 1U : 0U);
  slice_cfg.body_collision = static_cast<std::uint8_t>(config_.body_collision ? 1U : 0U);

  const auto cancelSlice = [&]() -> PlanningSlice {
    result.rows = result.cols = 0;
    result.cells.clear();
    result.reason = "planning_map_cancelled";
    return result;
  };
  if (!artifact_->rust_graph->projectSlice(slice_cfg, result.cells, cancel_check_)) {
    return cancelSlice();
  }

  const auto clampRange = [&](double lo, double hi, int origin_cell,
                              int count) -> std::pair<int, int> {
    if (!std::isfinite(lo) || !std::isfinite(hi) || lo > hi || count <= 0) return {1, 0};
    const double c0 = std::floor(lo / r) - 1.0 - static_cast<double>(origin_cell);
    const double c1 = std::ceil(hi / r) + 1.0 - static_cast<double>(origin_cell);
    const double max_idx = static_cast<double>(count - 1);
    if (c1 < 0.0 || c0 > max_idx) return {1, 0};
    return {
        std::max(0, static_cast<int>(std::max(0.0, c0))),
        std::min(count - 1, static_cast<int>(std::min(max_idx, c1)))};
  };

  if (no_go_regions_ && !no_go_regions_->empty()) {
    for (const auto& region : *no_go_regions_) {
      if (reference_z + above < region.min[2] || reference_z - below > region.max[2]) {
        continue;
      }
      const auto [col0, col1] =
          clampRange(region.min[0] - reach, region.max[0] + reach, minimum.x, result.cols);
      const auto [row0, row1] =
          clampRange(region.min[1] - reach, region.max[1] + reach, minimum.y, result.rows);
      if (col0 > col1 || row0 > row1) continue;
      for (int row = row0; row <= row1; ++row) {
        if (cancel_check_ && cancel_check_()) return cancelSlice();
        const double cy = (static_cast<double>(minimum.y + row) + 0.5) * r;
        const auto row_off =
            static_cast<std::size_t>(row) * static_cast<std::size_t>(result.cols);
        for (int col = col0; col <= col1; ++col) {
          const auto cell_idx = row_off + static_cast<std::size_t>(col);
          if (result.cells[cell_idx] == 2U) continue;
          const double cx = (static_cast<double>(minimum.x + col) + 0.5) * r;
          if (lingtu::maps::SweptCylinderIntersectsNoGo(
                  region, {cx, cy, reference_z}, {cx, cy, reference_z}, reach, below, above)) {
            result.cells[cell_idx] = 2U;
          }
        }
      }
    }
  }

  if (!external_preblocked_regions_.empty()) {
    for (const auto& region : external_preblocked_regions_) {
      if (region.radius_xy_m <= 0.0 || region.min_z > region.max_z ||
          reference_z + above < region.min_z || reference_z - below > region.max_z) {
        continue;
      }
      const double limit = region.radius_xy_m + reach;
      const auto [col0, col1] =
          clampRange(region.center.x - limit, region.center.x + limit, minimum.x, result.cols);
      const auto [row0, row1] =
          clampRange(region.center.y - limit, region.center.y + limit, minimum.y, result.rows);
      if (col0 > col1 || row0 > row1) continue;
      for (int row = row0; row <= row1; ++row) {
        if (cancel_check_ && cancel_check_()) return cancelSlice();
        const double cy = (static_cast<double>(minimum.y + row) + 0.5) * r;
        const auto row_off =
            static_cast<std::size_t>(row) * static_cast<std::size_t>(result.cols);
        for (int col = col0; col <= col1; ++col) {
          const auto cell_idx = row_off + static_cast<std::size_t>(col);
          if (result.cells[cell_idx] == 2U) continue;
          const double cx = (static_cast<double>(minimum.x + col) + 0.5) * r;
          if (std::abs(cx - region.center.x) <= limit &&
              std::abs(cy - region.center.y) <= limit) {
            result.cells[cell_idx] = 2U;
          }
        }
      }
    }
  }

  if (cancel_check_ && cancel_check_()) return cancelSlice();
  result.available = true;
  return result;
}

GridIndex OctoPlanner3D::worldToGrid(double x, double y, double z) const {
  const double r = mapResolution();
  return GridIndex{
      static_cast<int>(std::floor(x / r)),
      static_cast<int>(std::floor(y / r)),
      static_cast<int>(std::floor(z / r))};
}

PointPose OctoPlanner3D::gridToWorld(const GridIndex& idx) const {
  const double r = mapResolution();
  return PointPose{
      (static_cast<double>(idx.x) + 0.5) * r,
      (static_cast<double>(idx.y) + 0.5) * r,
      (static_cast<double>(idx.z) + 0.5) * r};
}

}  // namespace global_planner
