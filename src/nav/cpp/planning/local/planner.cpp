#include "planning/local/planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "lingtu_nav_core.h"
#include "planning/local/grid_axis.hpp"
#include "planning/local/scan/backend.hpp"
#include "planning/local/scan/grid.hpp"
#include "planning/local/scan/task.hpp"
#include "trajectory/spline.hpp"

namespace nav_kernel {

namespace {

bool finitePoint(const Vec3 &p) noexcept {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

bool testBit(const std::uint8_t *bits, std::size_t idx) noexcept {
  return (bits[idx / 8U] & static_cast<std::uint8_t>(1U << (idx % 8U))) != 0U;
}

Vec3 gridPoint(const LocalCollisionMapView &grid, const Vec3 &pt) noexcept {
  const double c = std::cos(grid.gridFromPlanningYaw);
  const double s = std::sin(grid.gridFromPlanningYaw);
  return {
      grid.gridFromPlanningTranslation.x + c * pt.x - s * pt.y,
      grid.gridFromPlanningTranslation.y + s * pt.x + c * pt.y,
      grid.gridFromPlanningTranslation.z + pt.z,
  };
}

}  // namespace

bool LocalCollisionMapView::present() const noexcept {
  return inflatedBits != nullptr || inflatedBytes != 0U || sizeX != 0 || sizeY != 0 ||
         sizeZ != 0 || resolution > 0.0 || resetEpoch != 0U || observationSequence != 0U ||
         generation != 0U;
}

std::size_t LocalCollisionMapView::cellCount() const noexcept {
  if (sizeX <= 0 || sizeY <= 0 || sizeZ <= 0) return 0U;
  const auto x = static_cast<std::uint64_t>(sizeX);
  const auto y = static_cast<std::uint64_t>(sizeY);
  const auto z = static_cast<std::uint64_t>(sizeZ);
  if (x > std::numeric_limits<std::uint64_t>::max() / y ||
      x * y > std::numeric_limits<std::uint64_t>::max() / z) {
    return 0U;
  }
  const std::uint64_t cells = x * y * z;
  return cells <= std::numeric_limits<std::size_t>::max() ? static_cast<std::size_t>(cells) : 0U;
}

bool LocalCollisionMapView::valid() const noexcept {
  const std::size_t cells = cellCount();
  const std::size_t expected_bytes = (cells + 7U) / 8U;
  if (cells == 0U || inflatedBits == nullptr || inflatedBytes != expected_bytes ||
      !std::isfinite(resolution) || resolution <= 0.0 || !finitePoint(aabbMin) ||
      !finitePoint(aabbMax) || !finitePoint(gridFromPlanningTranslation) ||
      !std::isfinite(gridFromPlanningYaw)) {
    return false;
  }
  const double tol = std::max(1e-6, 1e-5 * resolution);
  return std::abs((aabbMax.x - aabbMin.x) - static_cast<double>(sizeX) * resolution) <= tol &&
         std::abs((aabbMax.y - aabbMin.y) - static_cast<double>(sizeY) * resolution) <= tol &&
         std::abs((aabbMax.z - aabbMin.z) - static_cast<double>(sizeZ) * resolution) <= tol;
}

bool LocalCollisionMapView::covers(const Vec3 &planning_point, double tolerance) const noexcept {
  if (!valid() || !finitePoint(planning_point) || !std::isfinite(tolerance)) return false;
  const Vec3 p = gridPoint(*this, planning_point);
  const double allowance = std::max(0.0, tolerance);
  return p.x >= aabbMin.x - allowance && p.x <= aabbMax.x + allowance &&
         p.y >= aabbMin.y - allowance && p.y <= aabbMax.y + allowance &&
         p.z >= aabbMin.z - allowance && p.z <= aabbMax.z + allowance;
}

bool LocalCollisionMapView::coversCylinder(const Vec3 &planning_center, double radius, double below,
                                           double above) const noexcept {
  if (!valid() || !finitePoint(planning_center) || !std::isfinite(radius) ||
      !std::isfinite(below) || !std::isfinite(above) || radius < 0.0 || below < 0.0 ||
      above < 0.0) {
    return false;
  }
  const Vec3 c = gridPoint(*this, planning_center);
  return c.x - radius >= aabbMin.x - 1e-9 && c.x + radius <= aabbMax.x + 1e-9 &&
         c.y - radius >= aabbMin.y - 1e-9 && c.y + radius <= aabbMax.y + 1e-9 &&
         c.z - below >= aabbMin.z - 1e-9 && c.z + above <= aabbMax.z + 1e-9;
}

bool LocalCollisionMapView::occupiedLinear(std::size_t linear) const noexcept {
  return !valid() || linear >= cellCount() || testBit(inflatedBits, linear);
}

bool LocalCollisionMapView::observedFreeBox(const Vec3 &minimum,
                                            const Vec3 &maximum) const noexcept {
  return observedBox(minimum, maximum, true);
}

bool LocalCollisionMapView::observedClearBox(const Vec3 &minimum,
                                             const Vec3 &maximum) const noexcept {
  return observedBox(minimum, maximum, false);
}

bool LocalCollisionMapView::observedBox(const Vec3 &minimum, const Vec3 &maximum,
                                        bool requireAllFree) const noexcept {
  if (!valid() || !finitePoint(minimum) || !finitePoint(maximum) || !measuredOccupiedStorage ||
      !knownFreeStorage || measuredOccupiedStorage->size() != inflatedBytes ||
      knownFreeStorage->size() != inflatedBytes || minimum.x >= maximum.x ||
      minimum.y >= maximum.y || minimum.z >= maximum.z || minimum.x < aabbMin.x ||
      minimum.y < aabbMin.y || minimum.z < aabbMin.z || maximum.x > aabbMax.x ||
      maximum.y > aabbMax.y || maximum.z > aabbMax.z) {
    return false;
  }
  const auto range = [&](double low, double high, double origin) {
    const local::GridAxis axis(origin, resolution);
    const int first = static_cast<int>(axis.index(low));
    double upper = axis.coordinate(high);
    const double face = std::round(upper);
    const double rounding = 4.0 * std::numeric_limits<double>::epsilon() * std::max(1.0, std::abs(upper));
    if (std::abs(upper - face) <= rounding) upper = face;
    const int last = static_cast<int>(std::ceil(upper) - axis.base) - 1;
    return std::pair<int, int>{first, last};
  };
  const auto [x0, x1] = range(minimum.x, maximum.x, aabbMin.x);
  const auto [y0, y1] = range(minimum.y, maximum.y, aabbMin.y);
  const auto [z0, z1] = range(minimum.z, maximum.z, aabbMin.z);
  if (x0 < 0 || y0 < 0 || z0 < 0 || x1 >= sizeX || y1 >= sizeY || z1 >= sizeZ || x0 > x1 ||
      y0 > y1 || z0 > z1) {
    return false;
  }
  bool seen_free = false;
  for (int z = z0; z <= z1; ++z) {
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        const std::size_t linear =
            (static_cast<std::size_t>(z) * static_cast<std::size_t>(sizeY) +
             static_cast<std::size_t>(y)) *
                static_cast<std::size_t>(sizeX) +
            static_cast<std::size_t>(x);
        if (testBit(measuredOccupiedStorage->data(), linear)) return false;
        const bool free = testBit(knownFreeStorage->data(), linear);
        if (requireAllFree && !free) return false;
        seen_free |= free;
      }
    }
  }
  return seen_free;
}

bool LocalCollisionMapView::occupied(const Vec3 &planning_point) const noexcept {
  if (!valid() || !finitePoint(planning_point)) return true;
  const Vec3 p = gridPoint(*this, planning_point);
  const auto x = local::GridAxis(aabbMin.x, resolution).index(p.x);
  const auto y = local::GridAxis(aabbMin.y, resolution).index(p.y);
  const auto z = local::GridAxis(aabbMin.z, resolution).index(p.z);
  if (x < 0 || x >= sizeX || y < 0 || y >= sizeY || z < 0 || z >= sizeZ) return true;
  const std::size_t linear =
      (static_cast<std::size_t>(z) * static_cast<std::size_t>(sizeY) +
       static_cast<std::size_t>(y)) *
          static_cast<std::size_t>(sizeX) +
      static_cast<std::size_t>(x);
  return testBit(inflatedBits, linear);
}

std::size_t LocalCollisionMapView::occupiedCount() const noexcept {
  if (!valid()) return 0U;
  if (occupiedCellsKnown) return occupiedCells;
  std::size_t count = 0U;
  for (std::size_t i = 0U; i < inflatedBytes; ++i) {
    for (std::uint8_t v = inflatedBits[i]; v != 0U; v = static_cast<std::uint8_t>(v & (v - 1U))) {
      ++count;
    }
  }
  return count;
}

Vec3 LocalCollisionMapView::planningCellCenter(std::size_t linear) const noexcept {
  if (!valid() || linear >= cellCount()) return {};
  const std::size_t plane = static_cast<std::size_t>(sizeX) * static_cast<std::size_t>(sizeY);
  const int z = static_cast<int>(linear / plane);
  const std::size_t rem = linear % plane;
  const int y = static_cast<int>(rem / static_cast<std::size_t>(sizeX));
  const int x = static_cast<int>(rem % static_cast<std::size_t>(sizeX));
  const Vec3 center{
      aabbMin.x + (static_cast<double>(x) + 0.5) * resolution,
      aabbMin.y + (static_cast<double>(y) + 0.5) * resolution,
      aabbMin.z + (static_cast<double>(z) + 0.5) * resolution,
  };
  const double dx = center.x - gridFromPlanningTranslation.x;
  const double dy = center.y - gridFromPlanningTranslation.y;
  const double c = std::cos(gridFromPlanningYaw);
  const double s = std::sin(gridFromPlanningYaw);
  return {c * dx + s * dy, -s * dx + c * dy, center.z - gridFromPlanningTranslation.z};
}

const LocalRouteView *LocalPlanRequest::route() const noexcept {
  if (const auto *target = std::get_if<RouteTarget>(&objective)) return &target->route;
  if (const auto *intent = std::get_if<MotionIntentTarget>(&objective)) return &intent->guide;
  return nullptr;
}

const LocalRouteView *LocalPlanRequest::referenceRoute() const noexcept {
  return reference.valid() ? &reference : route();
}

const LocalMotionIntent *LocalPlanRequest::intent() const noexcept {
  if (const auto *target = std::get_if<MotionIntentTarget>(&objective)) return &target->intent;
  return nullptr;
}

struct LocalPlan::Payload {
  Payload() = default;

  explicit Payload(SplineTarget target) : spline(std::move(target)) {
    const SplineView view(*spline);
    if (!view.valid()) return;
    const double duration = view.duration();
    const double step = std::max(0.01, std::min(0.05, view.interval() * 0.25));
    const int segments = std::max(1, static_cast<int>(std::ceil(duration / step)));
    preview.reserve(static_cast<std::size_t>(segments) + 1U);
    for (int i = 0; i <= segments; ++i) {
      preview.push_back(view.position(duration * static_cast<double>(i) / segments));
    }
  }

  std::optional<SplineTarget> spline{};
  std::vector<Vec3> preview;
};

LocalPlan::LocalPlan() {
  static const auto empty = std::make_shared<const Payload>();
  payload_ = empty;
}

LocalPlan LocalPlan::stopped(LocalPlanStatus status, ControlHints hints) {
  LocalPlan plan;
  plan.status_ = status;
  plan.hints_ = hints;
  return plan;
}

LocalPlan LocalPlan::spline(SplineTarget target, ControlHints hints) {
  LocalPlan plan;
  plan.status_ = SplineView(target).valid() ? LocalPlanStatus::Ready : LocalPlanStatus::NoPath;
  plan.payload_ = std::make_shared<const Payload>(std::move(target));
  plan.hints_ = hints;
  return plan;
}

LocalPlanStatus LocalPlan::status() const noexcept { return status_; }
bool LocalPlan::ready() const noexcept { return status_ == LocalPlanStatus::Ready; }

const SplineTarget *LocalPlan::spline() const noexcept {
  return payload_ && payload_->spline ? &*payload_->spline : nullptr;
}

const std::vector<Vec3> &LocalPlan::previewPath() const noexcept { return payload_->preview; }
const ControlHints &LocalPlan::hints() const noexcept { return hints_; }
const char *localPlannerBackendName(LocalPlannerBackend) { return "scan"; }

const char *localPlanStatusName(LocalPlanStatus status) {
  switch (status) {
    case LocalPlanStatus::Ready: return "ready";
    case LocalPlanStatus::Pending: return "pending";
    case LocalPlanStatus::InvalidInput: return "invalid_input";
    case LocalPlanStatus::NotConfigured: return "not_configured";
    case LocalPlanStatus::NoPath: return "local_no_path";
    case LocalPlanStatus::Blocked: return "local_blocked";
    case LocalPlanStatus::NearFieldStop: return "local_near_field_stop";
    case LocalPlanStatus::Cancelled: return "cancelled";
    case LocalPlanStatus::Expired: return "expired";
  }
  return "invalid_input";
}

LocalPlanner::LocalPlanner(const LocalPlannerParams &params) : params_(params) {
  params_.backend = LocalPlannerBackend::Scan;
  task_ = std::make_unique<local::scan::Task>(params_);
}

LocalPlanner::~LocalPlanner() = default;
LocalPlanner::LocalPlanner(LocalPlanner &&) noexcept = default;
LocalPlanner &LocalPlanner::operator=(LocalPlanner &&) noexcept = default;

bool LocalPlanner::configure() {
  const bool loaded = task_ != nullptr && task_->configure();
  configured_ = configured_ || loaded;
  return loaded;
}

bool LocalPlanner::configured() const { return configured_; }

LocalPlannerDebugSnapshot LocalPlanner::debugSnapshot() const {
  LocalPlannerDebugSnapshot snap = last_debug_;
  snap.backend = LocalPlannerBackend::Scan;
  return snap;
}

LocalPlan LocalPlanner::plan(const LocalPlanRequest &request) { return plan(request, {}); }

LocalPlan LocalPlanner::plan(const LocalPlanRequest &request, const LocalPlanCancel &cancel) {
  if (!configured_) return LocalPlan::stopped(LocalPlanStatus::NotConfigured);
  const LocalRouteView *route = request.route();
  if (route == nullptr || !route->valid()) return LocalPlan::stopped(LocalPlanStatus::InvalidInput);
  if (cancel && cancel()) return LocalPlan::stopped(LocalPlanStatus::Cancelled);
  local::scan::Update update = task_->update(request);
  last_debug_ = std::move(update.debug);
  return update.plan;
}

bool LocalPlanner::turnClear(const LocalPlanRequest &request, double targetYaw) const {
  if (!std::isfinite(targetYaw)) return false;
  const local::scan::Grid grid(params_, request);
  if (!grid.valid()) return false;
  const double pos[3] = {request.robot.pose.position.x, request.robot.pose.position.y,
                         request.robot.pose.position.z};
  return lt_scan_grid_turn_clear(grid.rustHandle(), pos, request.robot.pose.yaw, targetYaw) != 0;
}

bool LocalPlanner::sweepClear(const LocalPlanRequest &request,
                              const std::vector<Pose> &poses) const {
  const local::scan::Grid grid(params_, request);
  if (!grid.valid()) return false;
  for (std::size_t i = 1; i < poses.size(); ++i) {
    if (grid.segmentInflatedOccupancy(poses[i - 1].position, poses[i - 1].yaw,
                                      poses[i].position, poses[i].yaw) != 0) {
      return false;
    }
  }
  return true;
}

bool LocalPlanner::poseClear(const LocalPlanRequest &request) const {
  const local::scan::Grid grid(params_, request);
  if (!grid.valid()) return false;
  const double pos[3] = {request.robot.pose.position.x, request.robot.pose.position.y,
                         request.robot.pose.position.z};
  return lt_scan_grid_pose_clear(grid.rustHandle(), pos, request.robot.pose.yaw) != 0;
}

bool LocalPlanner::escapeClear(const LocalPlanRequest &request, const Vec3 &targetPos) const {
  if (!finitePoint(targetPos)) return false;
  const local::scan::Grid grid(params_, request);
  if (!grid.valid()) return false;
  const double pos[3] = {request.robot.pose.position.x, request.robot.pose.position.y,
                         request.robot.pose.position.z};
  const double target[3] = {targetPos.x, targetPos.y, targetPos.z};
  return lt_scan_grid_escape_clear(grid.rustHandle(), pos, request.robot.pose.yaw, target) != 0;
}

std::optional<LocalPlanner::BlockedReferenceSpan>
LocalPlanner::blockedReferenceSpan(const LocalPlanRequest &request) const {
  const auto &route = request.reference;
  if (!route.valid()) return std::nullopt;
  const local::scan::Grid grid(params_, request);
  if (!grid.valid()) return std::nullopt;
  std::vector<double> route_xyz;
  route_xyz.reserve(static_cast<std::size_t>(route.count) * 3U);
  for (int i = 0; i < route.count; ++i) {
    route_xyz.push_back(route.points[i].x);
    route_xyz.push_back(route.points[i].y);
    route_xyz.push_back(route.points[i].z);
  }
  const double rpos[3] = {request.robot.pose.position.x, request.robot.pose.position.y,
                          request.robot.pose.position.z};
  double center[3] = {0.0, 0.0, 0.0};
  double radius_m = 0.0;
  if (lt_scan_grid_blocked_reference_span(grid.rustHandle(), rpos, route_xyz.data(),
                                          static_cast<std::size_t>(route.count),
                                          params_.scan.voxelResolution, center, &radius_m) == 0) {
    return std::nullopt;
  }
  return BlockedReferenceSpan{{center[0], center[1], center[2]}, radius_m};
}

void LocalPlanner::pause() {
  if (task_) task_->pause();
}

void LocalPlanner::reset() { task_->reset(); }
const LocalPlannerParams &LocalPlanner::params() const { return params_; }

}  // namespace nav_kernel
