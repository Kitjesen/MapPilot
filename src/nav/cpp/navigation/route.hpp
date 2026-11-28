#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "collision/body.hpp"
#include "nav_kernel/types.hpp"
#include "navigation/stairs.hpp"

namespace lingtu::nav::navigation {

// Global-planner output activated for local execution. Geometric waypoints,
// stair segments, body model, and terminal tolerances travel together as one value.
struct Route {
  std::vector<nav_kernel::Vec3> points;
  std::optional<double> goalToleranceM;
  std::optional<double> maxSpeedMps{};
  std::vector<StairSegment> stairs;
  std::shared_ptr<const collision::Body> body{};
  std::optional<double> supportHeightM;
  std::optional<double> supportHeightToleranceM;
  // Task arrival is measured from the requested position, not an adjusted path endpoint.
  std::optional<nav_kernel::Vec3> requestedGoal;

  [[nodiscard]] bool empty() const noexcept { return points.empty(); }
};

}  // namespace lingtu::nav::navigation
