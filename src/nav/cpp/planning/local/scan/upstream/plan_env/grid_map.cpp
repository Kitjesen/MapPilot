#include "planning/local/scan/upstream/plan_env/grid_map.h"

#include "planning/local/scan/grid.hpp"
#include <algorithm>
#include <cmath>

namespace nav_kernel::local::scan::upstream {

GridMap::GridMap(const Grid &grid) noexcept : grid_(&grid) {}

void GridMap::setGrid(const Grid *grid) noexcept {
  grid_ = grid;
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
  if (grid_ == nullptr || !grid_->valid()) return -1;
  const int steps = std::max(1, static_cast<int>(std::ceil(
      (end - start).norm() / getResolution())));
  const double turn = std::atan2(std::sin(endYaw - startYaw), std::cos(endYaw - startYaw));
  const bool clearDeparture = grid_->allowBoundaryDeparture() &&
      std::abs(turn) <= 1e-6 &&
      grid_->atRobotPosition({start.x(), start.y(), start.z()}) &&
      grid_->boundaryDepartureFree({{start.x(), start.y(), start.z()}, startYaw},
                                   {end.x(), end.y(), end.z()});
  for (int i = 0; i <= steps; ++i) {
    if (i == 0 && clearDeparture) continue;
    const double fraction = static_cast<double>(i) / steps;
    const int occupied = getInflateOccupancy(start + fraction * (end - start),
                                             startYaw + fraction * turn);
    if (occupied != 0) return occupied;
  }
  return 0;
}

namespace {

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

int GridMap::getTrajectoryOccupancy(const Eigen::Vector3d &start,
    const Eigen::Vector3d &velocity, const Eigen::Vector3d &end,
    const Eigen::Vector3d &endVelocity, double startTime, double endTime,
    std::optional<double> *previousHeading,
    ClearanceDeparture *departure) const noexcept {
  if (grid_ == nullptr) return -1;
  const auto heading = [](const Eigen::Vector3d &value, double fallback) {
    return std::hypot(value.x(), value.y()) > 0.03
        ? std::atan2(value.y(), value.x()) : fallback;
  };
  const double startYaw = heading(
      velocity, previousHeading ? previousHeading->value_or(grid_->robotYaw())
                                : grid_->robotYaw());
  const double endYaw = heading(endVelocity, startYaw);
  if (previousHeading) *previousHeading = endYaw;
  const int state = getInflateOccupancySegment(start, startYaw, end, endYaw);
  if (departure == nullptr) return state;
  Grid::ClearanceDeparture gridDeparture = toGridDeparture(*departure);
  const int resolved = grid_->applyClearanceDeparture(
      state, gridDeparture,
      {start.x(), start.y(), start.z()}, startYaw,
      {end.x(), end.y(), end.z()}, endYaw,
      startTime, endTime, false);
  fromGridDeparture(gridDeparture, *departure);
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
