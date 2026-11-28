// Mapd adapter for SCAN-Planner's GridMap query seam.
// Upstream algorithm commit: 348e8a590a50a5a6bbab8d8c6dcfd171f009be26.
// SPDX-License-Identifier: Apache-2.0
#include "planning/local/scan/grid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "collision/body.hpp"
#include "collision/terrain.hpp"
#include "lingtu_nav_core.h"

namespace nav_kernel::local::scan {
namespace {

LtScanClearanceDeparture toRustDeparture(const Grid::ClearanceDeparture &d) noexcept {
  LtScanClearanceDeparture out{};
  out.origin[0] = d.origin.x;
  out.origin[1] = d.origin.y;
  out.origin[2] = d.origin.z;
  out.current_yaw = d.currentYaw;
  out.min_clearance_m = d.minClearanceM;
  out.max_distance_m = d.maxDistanceM;
  out.preview_yaw = d.previewYaw.value_or(0.0);
  out.has_preview_yaw = d.previewYaw.has_value() ? 1U : 0U;
  out.can_start = d.canStart ? 1U : 0U;
  out.started = d.started ? 1U : 0U;
  out.active = d.active ? 1U : 0U;
  return out;
}

Grid::ClearanceDeparture fromRustDeparture(const LtScanClearanceDeparture &d) noexcept {
  Grid::ClearanceDeparture out{};
  out.origin = {d.origin[0], d.origin[1], d.origin[2]};
  out.currentYaw = d.current_yaw;
  out.minClearanceM = d.min_clearance_m;
  out.maxDistanceM = d.max_distance_m;
  if (d.has_preview_yaw != 0U) {
    out.previewYaw = d.preview_yaw;
  }
  out.canStart = d.can_start != 0U;
  out.started = d.started != 0U;
  out.active = d.active != 0U;
  return out;
}

std::int32_t toRustShape(lingtu::nav::collision::Shape shape) noexcept {
  using lingtu::nav::collision::Shape;
  switch (shape) {
    case Shape::Box: return LT_NAV_SHAPE_BOX;
    case Shape::Sphere: return LT_NAV_SHAPE_SPHERE;
    case Shape::Cylinder: return LT_NAV_SHAPE_CYLINDER;
    case Shape::Capsule: return LT_NAV_SHAPE_CAPSULE;
  }
  return LT_NAV_SHAPE_BOX;
}

LtNavBodyPart toRustBodyPart(const lingtu::nav::collision::Part &part) noexcept {
  LtNavBodyPart out{};
  out.center = {part.center.x, part.center.y, part.center.z};
  for (std::size_t i = 0; i < 9; ++i) out.rotation[i] = part.rotation[i];
  out.half_size = {part.half_size.x, part.half_size.y, part.half_size.z};
  out.radius_m = part.radius_m;
  out.half_length_m = part.half_length_m;
  out.shape = toRustShape(part.shape);
  out.support_contact = part.support_contact ? 1U : 0U;
  return out;
}

LtScanBsplineView toRustBsplineView(const Grid::BsplineView &view) noexcept {
  LtScanBsplineView out{};
  out.controls = view.controls;
  out.rows = view.rows;
  out.cols = view.cols;
  out.degree = view.degree;
  out.last_knot = view.lastKnot;
  out.knots = view.knots;
  out.knots_len = view.knotsLen;
  out.interval = view.interval;
  out.uniform_step = view.uniformStep;
  out.uniform_knots = view.uniformKnots ? 1U : 0U;
  return out;
}

void collectRustPredictions(const LocalPlannerParams &params,
                            const LocalPlanRequest &input,
                            bool hasBody,
                            double &predictionAgeS,
                            double &predictionHorizonS,
                            std::vector<LtScanPrediction> &out) {
  predictionAgeS = 0.0;
  predictionHorizonS = 1.0;
  out.clear();
  if (!input.environment.predictions.fresh(input.clock.timestampS)) {
    return;
  }
  const auto &view = input.environment.predictions;
  if (!std::isfinite(view.observedAtS) || !std::isfinite(view.horizonS) ||
      view.horizonS <= 0.0) {
    return;
  }
  const double cylinderRadius = std::max(0.0, params.scan.cylinderRadius);
  const double clearanceBelow = std::max(0.0, params.scan.bodyClearanceBelow);
  const double clearanceAbove = std::max(0.0, params.scan.bodyClearanceAbove);
  predictionAgeS = std::max(0.0, input.clock.timestampS - view.observedAtS);
  predictionHorizonS = view.horizonS;
  if (view.count == 0U) {
    return;
  }
  out.reserve(view.count);
  for (std::size_t i = 0; i < view.count; ++i) {
    auto prediction = view.obstacles[i];
    if (!std::isfinite(prediction.start.x) || !std::isfinite(prediction.start.y) ||
        !std::isfinite(prediction.end.x) || !std::isfinite(prediction.end.y) ||
        !std::isfinite(prediction.radius) || prediction.radius < 0.0 ||
        !std::isfinite(prediction.minZ) || !std::isfinite(prediction.maxZ) ||
        prediction.minZ > prediction.maxZ) {
      continue;
    }
    if (!hasBody) {
      prediction.radius += cylinderRadius;
      prediction.minZ -= clearanceAbove;
      prediction.maxZ += clearanceBelow;
    }
    LtScanPrediction rp{};
    rp.start_x = prediction.start.x;
    rp.start_y = prediction.start.y;
    rp.end_x = prediction.end.x;
    rp.end_y = prediction.end.y;
    rp.radius = prediction.radius;
    rp.min_z = prediction.minZ;
    rp.max_z = prediction.maxZ;
    out.push_back(rp);
  }
}

}  // namespace

Grid::Grid(const LocalPlannerParams &params, const LocalPlanRequest &input)
    : checkObstacle_(params.checkObstacle || input.body != nullptr ||
                     input.observedBody != nullptr),
      allowBoundaryDeparture_(!input.intent() || !input.intent()->operatorTurning),
      hasBody_((input.observedBody ? input.observedBody : input.body) != nullptr),
      configuredResolution_(params.scan.voxelResolution),
      robotYaw_(input.robot.pose.yaw),
      robotPosition_(input.robot.pose.position),
      collision_(input.environment.collision) {
  const auto body = input.observedBody ? input.observedBody : input.body;
  if (input.observedBody && !input.body) {
    reason_ = "body_model_missing";
    return;
  }
  if (body && (body->parts.empty() || !std::isfinite(robotYaw_))) {
    reason_ = "body_model_invalid";
    return;
  }

  const double cylinderOffset = std::max(0.0, params.scan.cylinderOffset);
  const double cylinderRadius = std::max(0.0, params.scan.cylinderRadius);
  const double clearanceBelow = std::max(0.0, params.scan.bodyClearanceBelow);
  const double clearanceAbove = std::max(0.0, params.scan.bodyClearanceAbove);
  const double headingAlignThreshold = std::max(0.0, params.scan.headingErrorThresholdRad);
  const double maxDepartureYawRate =
      params.scan.maxYawRateRadS > 0.0 ? std::min(1.0, params.scan.maxYawRateRadS) : 1.0;

  std::vector<double> bodyHeadings;
  double headingSweepPadding = 0.0;
  // Assisted translation preserves body heading instead of following the
  // spline tangent. Collision queries must use the same footprint.
  if (input.intent() != nullptr) {
    bodyHeadings.push_back(robotYaw_);
  } else if (input.bodyHeading) {
    if (!std::isfinite(*input.bodyHeading) || !std::isfinite(robotYaw_)) {
      reason_ = "body_heading_invalid";
      return;
    }
    // Only the measured start needs alignment; future segments hold the target yaw.
    const double angle = normalizeAngle(*input.bodyHeading - robotYaw_);
    const double res = checkObstacle_ ? collision_.resolution : configuredResolution_;
    if (!std::isfinite(res) || res <= 0.0) return;
    const int steps = std::max(
        1, static_cast<int>(std::ceil(std::abs(angle) * cylinderOffset / (0.5 * res))));
    if (std::abs(angle) < 1e-9) {
      bodyHeadings.push_back(robotYaw_);
    } else {
      bodyHeadings.reserve(static_cast<std::size_t>(steps + 1));
      for (int i = 0; i <= steps; ++i) {
        bodyHeadings.push_back(robotYaw_ + angle * i / steps);
      }
      headingSweepPadding = std::abs(angle) * cylinderOffset / (2.0 * steps);
    }
  }
  hasFixedBodyHeading_ = !bodyHeadings.empty();

  double predictionAgeS = 0.0;
  double predictionHorizonS = 1.0;
  std::vector<LtScanPrediction> rustPredictions;

  if (!checkObstacle_) {
    reason_ = std::isfinite(configuredResolution_) && configuredResolution_ > 0.0
                  ? "ready"
                  : "grid_resolution_invalid";
    if (reason_ != "ready") return;
  } else {
    if (!collision_.valid()) return;
    if (body) {
      const auto bytes = (collision_.cellCount() + 7U) / 8U;
      if (!collision_.measuredOccupiedStorage ||
          collision_.measuredOccupiedStorage->size() != bytes) {
        reason_ = "body_raw_evidence_missing";
        return;
      }
    }
    if (std::abs(collision_.resolution - params.scan.voxelResolution) >
        std::max(1e-9, 1e-6 * params.scan.voxelResolution)) {
      reason_ = "collision_map_resolution_mismatch";
      return;
    }
    collectRustPredictions(params, input, body != nullptr,
                           predictionAgeS, predictionHorizonS, rustPredictions);
    predictionCount_ = rustPredictions.size();
    reason_ = "ready";
  }

  std::vector<LtScanNoGoBox> noGoBoxes;
  if (input.environment.no_go_regions && !input.environment.no_go_regions->empty()) {
    noGoBoxes.reserve(input.environment.no_go_regions->size());
    for (const auto &r : *input.environment.no_go_regions) {
      LtScanNoGoBox box{};
      box.min[0] = r.min[0];
      box.min[1] = r.min[1];
      box.min[2] = r.min[2];
      box.max[0] = r.max[0];
      box.max[1] = r.max[1];
      box.max[2] = r.max[2];
      noGoBoxes.push_back(box);
    }
  }

  const double gridYaw = collision_.gridFromPlanningYaw;
  const double gridCos = std::isfinite(gridYaw) ? std::cos(gridYaw) : 1.0;
  const double gridSin = std::isfinite(gridYaw) ? std::sin(gridYaw) : 0.0;
  const bool measPresent =
      collision_.measuredOccupiedStorage && !collision_.measuredOccupiedStorage->empty();

  LtScanGridConfig cfg{};
  cfg.valid = 1U;
  cfg.check_obstacle = checkObstacle_ ? 1U : 0U;
  cfg.collision_valid = collision_.valid() ? 1U : 0U;
  cfg.allow_boundary_departure = allowBoundaryDeparture_ ? 1U : 0U;
  cfg.configured_resolution = configuredResolution_;
  cfg.cylinder_offset = cylinderOffset;
  cfg.cylinder_radius = cylinderRadius;
  cfg.clearance_below = clearanceBelow;
  cfg.clearance_above = clearanceAbove;
  cfg.heading_align_threshold_rad = headingAlignThreshold;
  cfg.max_departure_yaw_rate_rad_s = maxDepartureYawRate;
  cfg.heading_sweep_padding = headingSweepPadding;
  cfg.robot_yaw = robotYaw_;
  cfg.robot_pos[0] = robotPosition_.x;
  cfg.robot_pos[1] = robotPosition_.y;
  cfg.robot_pos[2] = robotPosition_.z;
  cfg.prediction_age_s = predictionAgeS;
  cfg.prediction_horizon_s = predictionHorizonS;
  cfg.size_x = collision_.sizeX;
  cfg.size_y = collision_.sizeY;
  cfg.size_z = collision_.sizeZ;
  cfg.resolution = collision_.resolution;
  cfg.aabb_min[0] = collision_.aabbMin.x;
  cfg.aabb_min[1] = collision_.aabbMin.y;
  cfg.aabb_min[2] = collision_.aabbMin.z;
  cfg.aabb_max[0] = collision_.aabbMax.x;
  cfg.aabb_max[1] = collision_.aabbMax.y;
  cfg.aabb_max[2] = collision_.aabbMax.z;
  cfg.grid_from_planning_translation[0] = collision_.gridFromPlanningTranslation.x;
  cfg.grid_from_planning_translation[1] = collision_.gridFromPlanningTranslation.y;
  cfg.grid_from_planning_translation[2] = collision_.gridFromPlanningTranslation.z;
  cfg.grid_from_planning_yaw = gridYaw;
  cfg.grid_from_planning_cos = gridCos;
  cfg.grid_from_planning_sin = gridSin;
  cfg.inflated_bits = collision_.inflatedBits;
  cfg.inflated_bytes = collision_.inflatedBytes;
  cfg.measured_bits = measPresent ? collision_.measuredOccupiedStorage->data() : nullptr;
  cfg.measured_bytes =
      collision_.measuredOccupiedStorage ? collision_.measuredOccupiedStorage->size() : 0U;
  cfg.body_headings = bodyHeadings.empty() ? nullptr : bodyHeadings.data();
  cfg.body_headings_count = bodyHeadings.size();
  cfg.no_go_boxes = noGoBoxes.empty() ? nullptr : noGoBoxes.data();
  cfg.no_go_count = noGoBoxes.size();
  cfg.predictions = rustPredictions.empty() ? nullptr : rustPredictions.data();
  cfg.prediction_count = rustPredictions.size();

  if (body) {
    std::vector<LtNavBodyPart> rustParts;
    rustParts.reserve(body->parts.size());
    for (const auto &part : body->parts) {
      rustParts.push_back(toRustBodyPart(part));
    }
    LtScanBodyConfig bodyCfg{};
    bodyCfg.parts = rustParts.data();
    bodyCfg.part_count = rustParts.size();
    bodyCfg.margin_m = body->margin_m;
    bodyCfg.horizontal_margin_m = body->horizontal_margin_m;
    bodyCfg.terrain_handle = collision_.terrain ? collision_.terrain->rustHandle() : nullptr;
    rust_.ptr = lt_scan_grid_create_with_body(&cfg, &bodyCfg);
  } else {
    rust_.ptr = lt_scan_grid_create_with_body(&cfg, nullptr);
  }
}

bool Grid::updateDynamicState(const LocalPlannerParams &params,
                              const LocalPlanRequest &input) {
  if (!valid() || !std::isfinite(input.robot.pose.yaw) ||
      !std::isfinite(input.robot.pose.position.x) ||
      !std::isfinite(input.robot.pose.position.y) ||
      !std::isfinite(input.robot.pose.position.z)) {
    return false;
  }
  const bool nextAllowBoundaryDeparture =
      !input.intent() || !input.intent()->operatorTurning;
  double predictionAgeS = 0.0;
  double predictionHorizonS = 1.0;
  std::vector<LtScanPrediction> rustPredictions;
  if (checkObstacle_) {
    collectRustPredictions(params, input, hasBody_,
                           predictionAgeS, predictionHorizonS, rustPredictions);
  }
  const double pos[3] = {
      input.robot.pose.position.x,
      input.robot.pose.position.y,
      input.robot.pose.position.z,
  };
  if (lt_scan_grid_update_dynamic_state(
          rust_.ptr, pos, input.robot.pose.yaw,
          nextAllowBoundaryDeparture ? 1U : 0U,
          predictionAgeS, predictionHorizonS,
          rustPredictions.empty() ? nullptr : rustPredictions.data(),
          rustPredictions.size()) != 0) {
    return false;
  }
  allowBoundaryDeparture_ = nextAllowBoundaryDeparture;
  robotYaw_ = input.robot.pose.yaw;
  robotPosition_ = input.robot.pose.position;
  predictionCount_ = rustPredictions.size();
  collision_.occupiedCells = input.environment.collision.occupiedCells;
  collision_.occupiedCellsKnown = input.environment.collision.occupiedCellsKnown;
  return true;
}

Grid::RustHandle::~RustHandle() noexcept {
  lt_scan_grid_destroy(ptr);
}

Grid::RustHandle::RustHandle(const RustHandle &other)
    : ptr(other.ptr != nullptr ? lt_scan_grid_clone(other.ptr) : nullptr) {}

Grid::RustHandle &Grid::RustHandle::operator=(const RustHandle &other) {
  if (this != &other) {
    lt_scan_grid_destroy(ptr);
    ptr = other.ptr != nullptr ? lt_scan_grid_clone(other.ptr) : nullptr;
  }
  return *this;
}

Grid::RustHandle &Grid::RustHandle::operator=(RustHandle &&other) noexcept {
  if (this != &other) {
    lt_scan_grid_destroy(ptr);
    ptr = other.ptr;
    other.ptr = nullptr;
  }
  return *this;
}

bool Grid::atRobotPosition(const Vec3 &point) const noexcept {
  return std::abs(point.x - robotPosition_.x) <= 1e-6 &&
         std::abs(point.y - robotPosition_.y) <= 1e-6 &&
         std::abs(point.z - robotPosition_.z) <= 1e-6;
}

bool Grid::valid() const noexcept {
  return reason_ == "ready" && rust_.ptr != nullptr;
}

const std::string &Grid::reason() const noexcept {
  return reason_;
}

double Grid::resolution() const noexcept {
  return checkObstacle_ ? collision_.resolution : configuredResolution_;
}

int Grid::occupiedCellCount() const noexcept {
  return static_cast<int>(std::min<std::size_t>(
      collision_.occupiedCount(), static_cast<std::size_t>(std::numeric_limits<int>::max())));
}

int Grid::collisionPointCount() const noexcept {
  return occupiedCellCount();
}

bool Grid::obstacleFree(const Vec3 &center, double yaw) const noexcept {
  return inflatedOccupancy(center, yaw) == 0;
}

bool Grid::predictionIntersects(const Vec3 &start, double startYaw,
                                const Vec3 &end, double endYaw) const noexcept {
  if (rust_.ptr == nullptr) return false;
  const double s[3] = {start.x, start.y, start.z};
  const double e[3] = {end.x, end.y, end.z};
  return lt_scan_grid_prediction_intersects(rust_.ptr, s, startYaw, e, endYaw) != 0;
}

int Grid::inflatedOccupancy(const Vec3 &center, double yaw) const noexcept {
  if (rust_.ptr == nullptr) return -1;
  const double p[3] = {center.x, center.y, center.z};
  return lt_scan_grid_inflated_occupancy(rust_.ptr, p, yaw);
}

int Grid::cylinderOccupancy(const Vec3 &center, double yaw) const noexcept {
  if (rust_.ptr == nullptr) return -1;
  const double p[3] = {center.x, center.y, center.z};
  return lt_scan_grid_cylinder_occupancy(rust_.ptr, p, yaw);
}

int Grid::segmentInflatedOccupancy(const Vec3 &start, double startYaw,
                                   const Vec3 &end, double endYaw) const noexcept {
  if (rust_.ptr == nullptr) return -1;
  const double s[3] = {start.x, start.y, start.z};
  const double e[3] = {end.x, end.y, end.z};
  return lt_scan_grid_segment_inflated_occupancy(rust_.ptr, s, startYaw, e, endYaw);
}

int Grid::measuredClearanceHits(const Vec3 &center, double yaw, double clearanceM,
                                std::array<ClearanceSample, 4> &hits) const noexcept {
  if (rust_.ptr == nullptr) return 0;
  const double p[3] = {center.x, center.y, center.z};
  LtScanClearanceSample raw[4]{};
  const int n = lt_scan_grid_measured_clearance_hits(rust_.ptr, p, yaw, clearanceM, raw);
  for (int i = 0; i < n && i < 4; ++i) {
    hits[static_cast<std::size_t>(i)] = {raw[i].distance_m, raw[i].normal_x, raw[i].normal_y};
  }
  return n;
}

int Grid::trajectoryOccupancy(const Vec3 &start, const Vec3 &velocity,
                              const Vec3 &end, const Vec3 &endVelocity,
                              double startAheadS, double endAheadS,
                              bool checkPredictions,
                              std::optional<double> *previousHeading,
                              ClearanceDeparture *departure) const noexcept {
  if (rust_.ptr == nullptr) return -1;
  const double s[3] = {start.x, start.y, start.z};
  const double v[3] = {velocity.x, velocity.y, velocity.z};
  const double e[3] = {end.x, end.y, end.z};
  const double ev[3] = {endVelocity.x, endVelocity.y, endVelocity.z};
  double prevH = previousHeading && previousHeading->has_value() ? **previousHeading : 0.0;
  std::uint8_t hasPrev = previousHeading && previousHeading->has_value() ? 1U : 0U;
  LtScanClearanceDeparture dep = departure ? toRustDeparture(*departure) : LtScanClearanceDeparture{};
  const int rc = lt_scan_grid_trajectory_occupancy(
      rust_.ptr, s, v, e, ev, startAheadS, endAheadS, checkPredictions ? 1U : 0U,
      previousHeading ? &prevH : nullptr,
      previousHeading ? &hasPrev : nullptr,
      departure ? &dep : nullptr);
  if (previousHeading) {
    if (hasPrev != 0U) *previousHeading = prevH;
    else previousHeading->reset();
  }
  if (departure) *departure = fromRustDeparture(dep);
  return rc;
}

bool Grid::trajectoryPredictionIntersects(const Vec3 &start, const Vec3 &velocity,
                                          const Vec3 &end, const Vec3 &endVelocity,
                                          double startAheadS, double endAheadS,
                                          std::optional<double> *previousHeading) const noexcept {
  if (rust_.ptr == nullptr) return false;
  const double s[3] = {start.x, start.y, start.z};
  const double v[3] = {velocity.x, velocity.y, velocity.z};
  const double e[3] = {end.x, end.y, end.z};
  const double ev[3] = {endVelocity.x, endVelocity.y, endVelocity.z};
  double prevH = previousHeading && previousHeading->has_value() ? **previousHeading : 0.0;
  std::uint8_t hasPrev = previousHeading && previousHeading->has_value() ? 1U : 0U;
  const int hit = lt_scan_grid_trajectory_prediction_intersects(
      rust_.ptr, s, v, e, ev, startAheadS, endAheadS,
      previousHeading ? &prevH : nullptr,
      previousHeading ? &hasPrev : nullptr);
  if (previousHeading) {
    if (hasPrev != 0U) *previousHeading = prevH;
    else previousHeading->reset();
  }
  return hit != 0;
}

std::optional<Grid::ClearanceDeparture> Grid::beginClearanceDeparture(
    const Vec3 &position, double yaw, double startAheadS,
    bool checkPredictions, std::optional<double> previewYaw) const noexcept {
  if (rust_.ptr == nullptr) return std::nullopt;
  const double p[3] = {position.x, position.y, position.z};
  LtScanClearanceDeparture dep{};
  const int ok = lt_scan_grid_begin_clearance_departure(
      rust_.ptr, p, yaw, startAheadS, checkPredictions ? 1U : 0U,
      previewYaw.has_value() ? 1U : 0U, previewYaw.value_or(0.0), &dep);
  if (ok == 0) return std::nullopt;
  return fromRustDeparture(dep);
}

bool Grid::clearanceDepartureStep(
    ClearanceDeparture &departure, const Vec3 &start, double startYaw,
    const Vec3 &end, double endYaw, double startAheadS, double endAheadS,
    bool checkPredictions) const noexcept {
  if (rust_.ptr == nullptr) return false;
  const double s[3] = {start.x, start.y, start.z};
  const double e[3] = {end.x, end.y, end.z};
  LtScanClearanceDeparture dep = toRustDeparture(departure);
  const int ok = lt_scan_grid_clearance_departure_step(
      rust_.ptr, &dep, s, startYaw, e, endYaw, startAheadS, endAheadS,
      checkPredictions ? 1U : 0U);
  departure = fromRustDeparture(dep);
  return ok != 0;
}

int Grid::applyClearanceDeparture(
    int state, ClearanceDeparture &departure,
    const Vec3 &start, double startYaw, const Vec3 &end, double endYaw,
    double startAheadS, double endAheadS, bool checkPredictions) const noexcept {
  if (rust_.ptr == nullptr) {
    if (state >= 0) departure.active = false;
    return state;
  }
  const double s[3] = {start.x, start.y, start.z};
  const double e[3] = {end.x, end.y, end.z};
  LtScanClearanceDeparture dep = toRustDeparture(departure);
  const int rc = lt_scan_grid_apply_clearance_departure(
      rust_.ptr, state, &dep, s, startYaw, e, endYaw, startAheadS, endAheadS,
      checkPredictions ? 1U : 0U);
  departure = fromRustDeparture(dep);
  return rc;
}

Grid::BsplineCheckResult Grid::checkBsplineTrajectory(
    const BsplineView &position, const BsplineView &velocity,
    double startTime, double endTime, double dt,
    double twoThirdsTime, bool checkTwoThirdsStop,
    bool checkPredictions, double dynamicEmergencyHorizonS,
    ClearanceDeparture *departure) const noexcept {
  BsplineCheckResult out{};
  if (rust_.ptr == nullptr) return out;
  const LtScanBsplineView posView = toRustBsplineView(position);
  const LtScanBsplineView velView = toRustBsplineView(velocity);
  LtScanClearanceDeparture dep =
      departure != nullptr ? toRustDeparture(*departure) : LtScanClearanceDeparture{};
  LtScanBsplineCheckResult raw{};
  const int rc = lt_scan_grid_check_bspline_trajectory(
      rust_.ptr, &posView, &velView, startTime, endTime, dt,
      twoThirdsTime, checkTwoThirdsStop ? 1U : 0U,
      checkPredictions ? 1U : 0U, dynamicEmergencyHorizonS,
      departure != nullptr ? &dep : nullptr, &raw);
  if (departure != nullptr) {
    *departure = fromRustDeparture(dep);
  }
  switch (rc) {
    case LT_SCAN_TRAJ_HIT_CLEAR: out.hitKind = BsplineHitKind::Clear; break;
    case LT_SCAN_TRAJ_HIT_STATIC: out.hitKind = BsplineHitKind::Static; break;
    case LT_SCAN_TRAJ_HIT_DYNAMIC: out.hitKind = BsplineHitKind::Dynamic; break;
    default: out.hitKind = BsplineHitKind::Invalid; break;
  }
  out.hitTimeS = raw.hit_time_s;
  out.hitStaticChecked = raw.hit_static_checked != 0U;
  return out;
}

bool Grid::bsplinePredictionIntersects(
    const BsplineView &position, const BsplineView &velocity,
    double startTime, double endTime, double dt) const noexcept {
  if (rust_.ptr == nullptr) return false;
  const LtScanBsplineView posView = toRustBsplineView(position);
  const LtScanBsplineView velView = toRustBsplineView(velocity);
  return lt_scan_grid_bspline_prediction_intersects(
             rust_.ptr, &posView, &velView, startTime, endTime, dt) != 0;
}

bool Grid::boundaryDepartureFree(const Pose &start, const Vec3 &end) const noexcept {
  if (rust_.ptr == nullptr) return false;
  const double sp[3] = {start.position.x, start.position.y, start.position.z};
  const double ep[3] = {end.x, end.y, end.z};
  return lt_scan_grid_boundary_departure_free(rust_.ptr, sp, start.yaw, ep) != 0;
}

int Grid::brakingOccupancy(const Pose &body, const Twist &command,
                           double reactionS, double linearDeceleration,
                           double yawDeceleration) const noexcept {
  if (rust_.ptr == nullptr) return -1;
  const double bp[3] = {body.position.x, body.position.y, body.position.z};
  return lt_scan_grid_braking_occupancy(
      rust_.ptr, bp, body.yaw, command.vx, command.vy, command.wz,
      reactionS, linearDeceleration, yawDeceleration);
}

double Grid::brakingScale(const Pose &body, const Twist &command,
                          double reactionS, double linearDeceleration,
                          double yawDeceleration) const noexcept {
  if (rust_.ptr == nullptr) return 0.0;
  const double bp[3] = {body.position.x, body.position.y, body.position.z};
  return lt_scan_grid_braking_scale(
      rust_.ptr, bp, body.yaw, command.vx, command.vy, command.wz,
      reactionS, linearDeceleration, yawDeceleration);
}

}  // namespace nav_kernel::local::scan
