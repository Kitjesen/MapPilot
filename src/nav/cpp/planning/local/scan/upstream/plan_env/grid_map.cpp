#include "planning/local/scan/upstream/plan_env/grid_map.h"

#include <cstdint>

#include "lingtu_nav_core.h"
#include "planning/local/scan/grid.hpp"

namespace nav_kernel::local::scan::upstream {
namespace {

LtScanClearanceDeparture toRustDeparture(const GridMap::ClearanceDeparture &value) noexcept {
  LtScanClearanceDeparture out{};
  out.origin[0] = value.originX;
  out.origin[1] = value.originY;
  out.origin[2] = value.originZ;
  out.current_yaw = value.currentYaw;
  out.min_clearance_m = value.minClearanceM;
  out.max_distance_m = value.maxDistanceM;
  out.preview_yaw = value.previewYaw.value_or(0.0);
  out.has_preview_yaw = value.previewYaw.has_value() ? 1U : 0U;
  out.can_start = value.canStart ? 1U : 0U;
  out.started = value.started ? 1U : 0U;
  out.active = value.active ? 1U : 0U;
  return out;
}

void fromRustDeparture(const LtScanClearanceDeparture &value,
                       GridMap::ClearanceDeparture &out) noexcept {
  out.originX = value.origin[0];
  out.originY = value.origin[1];
  out.originZ = value.origin[2];
  out.currentYaw = value.current_yaw;
  out.minClearanceM = value.min_clearance_m;
  out.maxDistanceM = value.max_distance_m;
  if (value.has_preview_yaw != 0U) {
    out.previewYaw = value.preview_yaw;
  } else {
    out.previewYaw.reset();
  }
  out.canStart = value.can_start != 0U;
  out.started = value.started != 0U;
  out.active = value.active != 0U;
}

Grid::ClearanceDeparture toGridDeparture(const GridMap::ClearanceDeparture &value) noexcept {
  Grid::ClearanceDeparture out;
  out.origin = {value.originX, value.originY, value.originZ};
  out.currentYaw = value.currentYaw;
  out.minClearanceM = value.minClearanceM;
  out.maxDistanceM = value.maxDistanceM;
  out.previewYaw = value.previewYaw;
  out.canStart = value.canStart;
  out.started = value.started;
  out.active = value.active;
  return out;
}

void fromGridDeparture(const Grid::ClearanceDeparture &value,
                       GridMap::ClearanceDeparture &out) noexcept {
  out.originX = value.origin.x;
  out.originY = value.origin.y;
  out.originZ = value.origin.z;
  out.currentYaw = value.currentYaw;
  out.minClearanceM = value.minClearanceM;
  out.maxDistanceM = value.maxDistanceM;
  out.previewYaw = value.previewYaw;
  out.canStart = value.canStart;
  out.started = value.started;
  out.active = value.active;
}

}  // namespace

GridMap::GridMap(const Grid &grid) noexcept : grid_(&grid) {}

void GridMap::setGrid(const Grid *grid) noexcept {
  grid_ = grid;
}

const LtScanGridHandle *GridMap::rustGridHandle() const noexcept {
  return grid_ == nullptr ? nullptr : grid_->rustHandle();
}

double GridMap::getResolution() const noexcept {
  return grid_ == nullptr ? 0.0 : grid_->resolution();
}

bool GridMap::hasFixedBodyHeading() const noexcept {
  return grid_ != nullptr && grid_->hasFixedBodyHeading();
}

int GridMap::getMeasuredClearanceHits(
    const Eigen::Vector3d &position, double yaw, double clearanceM,
    std::array<ClearanceSample, 4> &hits) const noexcept {
  if (grid_ == nullptr) return 0;
  std::array<Grid::ClearanceSample, 4> gridHits{};
  const int count = grid_->measuredClearanceHits(
      {position.x(), position.y(), position.z()}, yaw, clearanceM, gridHits);
  for (int i = 0; i < count; ++i) {
    hits[static_cast<std::size_t>(i)] = {
        gridHits[static_cast<std::size_t>(i)].distanceM,
        gridHits[static_cast<std::size_t>(i)].normalX,
        gridHits[static_cast<std::size_t>(i)].normalY};
  }
  return count;
}

int GridMap::getInflateOccupancy(const Eigen::Vector3d &position,
                                 double yaw) const noexcept {
  if (grid_ == nullptr) return -1;
  return grid_->cylinderOccupancy({position.x(), position.y(), position.z()}, yaw);
}

int GridMap::getInflateOccupancySegment(const Eigen::Vector3d &start, double startYaw,
                                        const Eigen::Vector3d &end, double endYaw) const noexcept {
  const LtScanGridHandle *handle = rustGridHandle();
  if (handle == nullptr) return -1;
  const double s[3] = {start.x(), start.y(), start.z()};
  const double e[3] = {end.x(), end.y(), end.z()};
  return lt_scan_grid_inflate_occupancy_segment(handle, s, startYaw, e, endYaw);
}

int GridMap::getTrajectoryOccupancy(const Eigen::Vector3d &start,
    const Eigen::Vector3d &velocity, const Eigen::Vector3d &end,
    const Eigen::Vector3d &endVelocity, double startTime, double endTime,
    std::optional<double> *previousHeading,
    ClearanceDeparture *departure) const noexcept {
  const LtScanGridHandle *handle = rustGridHandle();
  if (handle == nullptr) return -1;
  const double s[3] = {start.x(), start.y(), start.z()};
  const double v[3] = {velocity.x(), velocity.y(), velocity.z()};
  const double e[3] = {end.x(), end.y(), end.z()};
  const double ev[3] = {endVelocity.x(), endVelocity.y(), endVelocity.z()};
  double prevH = previousHeading && previousHeading->has_value() ? **previousHeading : 0.0;
  std::uint8_t hasPrev = previousHeading && previousHeading->has_value() ? 1U : 0U;
  LtScanClearanceDeparture dep =
      departure != nullptr ? toRustDeparture(*departure) : LtScanClearanceDeparture{};
  const int resolved = lt_scan_grid_upstream_trajectory_occupancy(
      handle, s, v, e, ev, startTime, endTime,
      previousHeading != nullptr ? &prevH : nullptr,
      previousHeading != nullptr ? &hasPrev : nullptr,
      departure != nullptr ? &dep : nullptr);
  if (previousHeading != nullptr) {
    if (hasPrev != 0U) *previousHeading = prevH;
    else previousHeading->reset();
  }
  if (departure != nullptr) fromRustDeparture(dep, *departure);
  return resolved;
}

int GridMap::getTimedTrajectoryOccupancy(const Eigen::Vector3d &start,
    const Eigen::Vector3d &velocity, const Eigen::Vector3d &end,
    const Eigen::Vector3d &endVelocity, double startTime, double endTime,
    std::optional<double> *previousHeading,
    ClearanceDeparture *departure,
    bool checkPredictions) const noexcept {
  if (grid_ == nullptr) return -1;
  if (departure == nullptr) {
    return grid_->trajectoryOccupancy(
        {start.x(), start.y(), start.z()}, {velocity.x(), velocity.y(), velocity.z()},
        {end.x(), end.y(), end.z()}, {endVelocity.x(), endVelocity.y(), endVelocity.z()},
        startTime, endTime, checkPredictions, previousHeading);
  }
  Grid::ClearanceDeparture gridDeparture = toGridDeparture(*departure);
  const int state = grid_->trajectoryOccupancy(
      {start.x(), start.y(), start.z()}, {velocity.x(), velocity.y(), velocity.z()},
      {end.x(), end.y(), end.z()}, {endVelocity.x(), endVelocity.y(), endVelocity.z()},
      startTime, endTime, checkPredictions, previousHeading, &gridDeparture);
  fromGridDeparture(gridDeparture, *departure);
  return state;
}

}  // namespace nav_kernel::local::scan::upstream
