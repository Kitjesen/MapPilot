// Mapd adapter for SCAN-Planner's GridMap query seam.
// Upstream algorithm commit: 348e8a590a50a5a6bbab8d8c6dcfd171f009be26.
// SPDX-License-Identifier: Apache-2.0
#include "planning/local/scan/grid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#if defined(_MSC_VER)
#include <intrin.h>
#endif

#include "collision/body.hpp"
#include "collision/terrain.hpp"
#include "planning/local/grid_axis.hpp"

namespace nav_kernel::local::scan {
namespace {
constexpr double bodySweepSpacingM = .01;

inline unsigned countTrailingZeros64(std::uint64_t value) noexcept {
#if defined(_MSC_VER) && defined(_M_X64)
  unsigned long index = 0;
  _BitScanForward64(&index, value);
  return static_cast<unsigned>(index);
#elif defined(__GNUC__) || defined(__clang__)
  return static_cast<unsigned>(__builtin_ctzll(value));
#else
  unsigned count = 0;
  while ((value & 1U) == 0U) {
    value >>= 1U;
    ++count;
  }
  return count;
#endif
}

inline std::uint64_t loadLe64(const std::uint8_t *ptr) noexcept {
#if defined(__BYTE_ORDER__) && defined(__ORDER_BIG_ENDIAN__) && \
    (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
  std::uint64_t value = 0;
  for (unsigned i = 0; i < 8U; ++i) {
    value |= static_cast<std::uint64_t>(ptr[i]) << (8U * i);
  }
  return value;
#else
  std::uint64_t value = 0;
  std::memcpy(&value, ptr, sizeof(value));
  return value;
#endif
}

inline std::uint64_t readWordAtSignedBit(const std::uint64_t *words, std::size_t wordCount,
                                         std::size_t bitCount, std::int64_t bitPos) noexcept {
  if (bitPos >= static_cast<std::int64_t>(bitCount) || bitPos + 64 <= 0) {
    return 0ULL;
  }
  if (bitPos >= 0) {
    const std::size_t uPos = static_cast<std::size_t>(bitPos);
    const std::size_t wordIdx = uPos >> 6U;
    const unsigned shift = static_cast<unsigned>(uPos & 63U);
    const std::uint64_t lo = wordIdx < wordCount ? words[wordIdx] : 0ULL;
    if (shift == 0U) {
      return lo;
    }
    const std::uint64_t hi = (wordIdx + 1U) < wordCount ? words[wordIdx + 1U] : 0ULL;
    return (lo >> shift) | (hi << (64U - shift));
  }
  return words[0] << static_cast<unsigned>(-bitPos);
}

double pointSegmentSquared(const Vec3 &p, const Vec3 &a, const Vec3 &b) {
  const double dx = b.x-a.x, dy = b.y-a.y;
  const double length = dx*dx+dy*dy;
  const double t = length > 1e-12
      ? std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/length, 0.0, 1.0) : 0.0;
  return std::pow(p.x-a.x-t*dx, 2) + std::pow(p.y-a.y-t*dy, 2);
}

double segmentSquared(const Vec3 &a, const Vec3 &b, const Vec3 &c, const Vec3 &d) {
  const double ax = b.x-a.x, ay = b.y-a.y;
  const double bx = d.x-c.x, by = d.y-c.y;
  const double cross = ax*by-ay*bx;
  if (std::abs(cross) > 1e-12) {
    const double t = ((c.x-a.x)*by-(c.y-a.y)*bx)/cross;
    const double u = ((c.x-a.x)*ay-(c.y-a.y)*ax)/cross;
    if (t >= 0.0 && t <= 1.0 && u >= 0.0 && u <= 1.0) return 0.0;
  }
  return std::min({pointSegmentSquared(a,c,d), pointSegmentSquared(b,c,d),
                   pointSegmentSquared(c,a,b), pointSegmentSquared(d,a,b)});
}
}  // namespace

Grid::Grid(const LocalPlannerParams &params, const LocalPlanRequest &input)
    : checkObstacle_(params.checkObstacle || input.body != nullptr || input.observedBody != nullptr),
      allowBoundaryDeparture_(!input.intent() || !input.intent()->operatorTurning),
      configuredResolution_(params.scan.voxelResolution),
      cylinderOffset_(std::max(0.0, params.scan.cylinderOffset)),
      cylinderRadius_(std::max(0.0, params.scan.cylinderRadius)),
      clearanceBelow_(std::max(0.0, params.scan.bodyClearanceBelow)),
      clearanceAbove_(std::max(0.0, params.scan.bodyClearanceAbove)),
      headingAlignThresholdRad_(std::max(0.0, params.scan.headingErrorThresholdRad)),
      maxDepartureYawRateRadS_(
          params.scan.maxYawRateRadS > 0.0 ? std::min(1.0, params.scan.maxYawRateRadS) : 1.0),
      robotYaw_(input.robot.pose.yaw),
      robotPosition_(input.robot.pose.position),
      collision_(input.environment.collision),
      gridFromPlanningCos_(std::isfinite(input.environment.collision.gridFromPlanningYaw)
                               ? std::cos(input.environment.collision.gridFromPlanningYaw)
                               : 1.0),
      gridFromPlanningSin_(std::isfinite(input.environment.collision.gridFromPlanningYaw)
                               ? std::sin(input.environment.collision.gridFromPlanningYaw)
                               : 0.0),
      body_(input.observedBody ? input.observedBody : input.body),
      no_go_regions_(input.environment.no_go_regions) {
  if (input.observedBody && !input.body) {
    reason_ = "body_model_missing";
    return;
  }
  if (body_ && (body_->parts.empty() || !std::isfinite(robotYaw_))) {
    reason_ = "body_model_invalid";
    return;
  }
  if (body_) {
    bodySweepRadius_ = lingtu::nav::collision::sweepRadius(*body_);
  }
  // Assisted translation preserves body heading instead of following the
  // spline tangent. Collision queries must use the same footprint.
  if (input.intent() != nullptr) bodyHeadings_.push_back(robotYaw_);
  else if (input.bodyHeading) {
    if (!std::isfinite(*input.bodyHeading) || !std::isfinite(robotYaw_)) {
      reason_ = "body_heading_invalid";
      return;
    }
    // Only the measured start needs alignment; future segments hold the target yaw.
    const double angle = normalizeAngle(*input.bodyHeading - robotYaw_);
    const double resolution = checkObstacle_ ? collision_.resolution : configuredResolution_;
    if (!std::isfinite(resolution) || resolution <= 0.0) return;
    const int steps = std::max(1, static_cast<int>(std::ceil(
        std::abs(angle) * cylinderOffset_ / (0.5 * resolution))));
    if (std::abs(angle) < 1e-9) bodyHeadings_.push_back(robotYaw_);
    else {
      for (int i = 0; i <= steps; ++i)
        bodyHeadings_.push_back(robotYaw_ + angle * i / steps);
      headingSweepPadding_ = std::abs(angle) * cylinderOffset_ / (2.0 * steps);
    }
  }
  if (!checkObstacle_) {
    reason_ = std::isfinite(configuredResolution_) && configuredResolution_ > 0.0
                  ? "ready"
                  : "grid_resolution_invalid";
    return;
  }
  if (!collision_.valid()) {
    return;
  }
  if (body_) {
    const auto bytes = (collision_.cellCount() + 7U) / 8U;
    if (!collision_.measuredOccupiedStorage ||
        collision_.measuredOccupiedStorage->size() != bytes) {
      reason_ = "body_raw_evidence_missing";
      return;
    }
  }
  // `complete` and the epoch/sequence counters describe transport history.
  // The bitmap itself has already passed the DDS decoder's exact-size and
  // geometry checks; they are not additional collision-query prerequisites.
  if (std::abs(collision_.resolution - params.scan.voxelResolution) >
      std::max(1e-9, 1e-6 * params.scan.voxelResolution)) {
    reason_ = "collision_map_resolution_mismatch";
    return;
  }
  if (input.environment.predictions.fresh(input.clock.timestampS)) {
    const auto &view = input.environment.predictions;
    if (!std::isfinite(view.observedAtS) || !std::isfinite(view.horizonS) ||
        view.horizonS <= 0.0) {
      // Dynamic predictions are an optional overlay.  Keep the measured 3D
      // collision bitmap usable when that overlay has a malformed timestamp.
      reason_ = "ready";
      return;
    }
    predictionAgeS_ = std::max(0.0, input.clock.timestampS - view.observedAtS);
    predictionHorizonS_ = view.horizonS;
    predictions_.reserve(view.count);
    for (std::size_t i = 0; i < view.count; ++i) {
      auto prediction = view.obstacles[i];
      if (!std::isfinite(prediction.start.x) || !std::isfinite(prediction.start.y) ||
          !std::isfinite(prediction.end.x) || !std::isfinite(prediction.end.y) ||
          !std::isfinite(prediction.radius) || prediction.radius < 0.0 ||
          !std::isfinite(prediction.minZ) || !std::isfinite(prediction.maxZ) ||
          prediction.minZ > prediction.maxZ) {
        continue;
      }
      if (!body_) {
        prediction.radius += params.scan.cylinderRadius;
        prediction.minZ -= std::max(0.0, params.scan.bodyClearanceAbove);
        prediction.maxZ += std::max(0.0, params.scan.bodyClearanceBelow);
      }
      predictions_.push_back(prediction);
    }
  }
  reason_ = "ready";
}

bool Grid::predictionIntersects(const Vec3 &start, double startYaw,
                                const Vec3 &end, double endYaw) const noexcept {
  if (predictions_.empty()) return false;
  if (body_) return bodyPredictionIntersects(start, startYaw, end, endYaw,
                                            0.0, 0.0, true, true);
  const auto intersects = [&](const Vec3 &fromPoint, double fromYaw,
                              const Vec3 &toPoint, double toYaw, double padding) {
    for (const auto &prediction : predictions_) {
      const double radius = prediction.radius + padding;
      if (std::max(fromPoint.z, toPoint.z) < prediction.minZ ||
          std::min(fromPoint.z, toPoint.z) > prediction.maxZ) continue;
      const double ageFraction = std::clamp(predictionAgeS_ / predictionHorizonS_, 0.0, 1.0);
      // The prediction begins at its observation time. Keep only the remaining
      // sweep; retaining its past path invents obstacles the object has left.
      const Vec3 current{prediction.start.x + ageFraction * (prediction.end.x - prediction.start.x),
                         prediction.start.y + ageFraction * (prediction.end.y - prediction.start.y),
                         0.0};
      for (const double sign : {-1.0, 1.0}) {
        const Vec3 from{fromPoint.x + sign*cylinderOffset_*std::cos(fromYaw),
                         fromPoint.y + sign*cylinderOffset_*std::sin(fromYaw), fromPoint.z};
        const Vec3 to{toPoint.x + sign*cylinderOffset_*std::cos(toYaw),
                       toPoint.y + sign*cylinderOffset_*std::sin(toYaw), toPoint.z};
        if (segmentSquared(from, to, current, prediction.end) <=
            radius * radius) return true;
      }
    }
    return false;
  };
  if (bodyHeadings_.empty()) return intersects(start, startYaw, end, endYaw, 0.0);
  if (atRobotPosition(start))
    for (double yaw : bodyHeadings_)
      if (intersects(start, yaw, start, yaw, headingSweepPadding_)) return true;
  return intersects(start, bodyHeadings_.back(), end, bodyHeadings_.back(), 0.0);
}

bool Grid::atRobotPosition(const Vec3 &point) const noexcept {
  return std::abs(point.x - robotPosition_.x) <= 1e-6 &&
         std::abs(point.y - robotPosition_.y) <= 1e-6 &&
         std::abs(point.z - robotPosition_.z) <= 1e-6;
}

bool Grid::valid() const noexcept {
  return reason_ == "ready";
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

bool Grid::noGoPose(const Vec3 &center, double yaw, double padding) const noexcept {
  if (!no_go_regions_ || no_go_regions_->empty()) return false;
  namespace c = lingtu::nav::collision;
  const double cosine = gridFromPlanningCos_;
  const double sine = gridFromPlanningSin_;
  const c::Pose pose{{collision_.gridFromPlanningTranslation.x + cosine*center.x - sine*center.y,
                      collision_.gridFromPlanningTranslation.y + sine*center.x + cosine*center.y,
                      collision_.gridFromPlanningTranslation.z + center.z},
                     yaw + collision_.gridFromPlanningYaw};
  for (const auto &region : *no_go_regions_) {
    const c::Aabb box{{(region.min[0]+region.max[0])*.5,
                       (region.min[1]+region.max[1])*.5,
                       (region.min[2]+region.max[2])*.5},
                      {(region.max[0]-region.min[0])*.5,
                       (region.max[1]-region.min[1])*.5,
                       (region.max[2]-region.min[2])*.5}};
    if (body_) {
      for (const auto &part : body_->parts)
        if (c::intersects(part, pose, box, body_->margin_m + padding,
                          body_->horizontal_margin_m)) return true;
      continue;
    }
    if (pose.position.z + clearanceAbove_ + padding < region.min[2] ||
        pose.position.z - clearanceBelow_ - padding > region.max[2]) continue;
    for (double sign : {-1.0, 1.0}) {
      const double x = pose.position.x + sign*cylinderOffset_*std::cos(pose.yaw);
      const double y = pose.position.y + sign*cylinderOffset_*std::sin(pose.yaw);
      const double dx = std::max({region.min[0]-x, 0.0, x-region.max[0]});
      const double dy = std::max({region.min[1]-y, 0.0, y-region.max[1]});
      if (dx*dx + dy*dy <= std::pow(cylinderRadius_ + padding, 2)) return true;
    }
  }
  return false;
}

bool Grid::noGoSweep(const Vec3 &start, double startYaw,
                      const Vec3 &end, double endYaw) const noexcept {
  if (!no_go_regions_ || no_go_regions_->empty()) return false;
  if (noGoPose(start, startYaw) || noGoPose(end, endYaw)) return true;
  const double angle = normalizeAngle(endYaw-startYaw);
  const double travel = body_ ? lingtu::nav::collision::sweepBound(bodySweepRadius_,
      {{start.x,start.y,start.z}, startYaw}, {{end.x,end.y,end.z},endYaw})
      : std::sqrt(std::pow(end.x-start.x,2)+std::pow(end.y-start.y,2)+std::pow(end.z-start.z,2))
          + cylinderOffset_*std::abs(angle);
  const int samples = std::max(1, static_cast<int>(std::ceil(travel/bodySweepSpacingM)));
  for (int i=0; i<samples; ++i) {
    const double t=(i+.5)/samples;
    if (noGoPose({start.x+t*(end.x-start.x), start.y+t*(end.y-start.y),
                   start.z+t*(end.z-start.z)}, startYaw+t*angle, travel/(2*samples))) return true;
  }
  return false;
}

int Grid::inflatedOccupancy(const Vec3 &center, double yaw) const noexcept {
  if (!valid()) return -1;
  if (noGoPose(center, yaw)) return 1;
  if (!checkObstacle_) return 0;
  if (timedPredictionIntersects(center, yaw, center, yaw, 0.0, 0.0)) return 1;
  if (body_) return measuredSegmentOccupancy(center, yaw, center, yaw);
  if (!bodyHeadings_.empty())
    return measuredSegmentOccupancy(center, yaw, center, yaw);
  return cylinderOccupancy(center, yaw);
}

int Grid::cylinderOccupancy(const Vec3 &center, double yaw) const noexcept {
  if (!valid()) return -1;
  if (!bodyHeadings_.empty()) yaw = bodyHeadings_.back();
  if (noGoPose(center, yaw)) return 1;
  if (!checkObstacle_) return 0;
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  const int front = occupiedState({center.x + cylinderOffset_ * c,
                                   center.y + cylinderOffset_ * s, center.z});
  if (front != 0) return front;
  return occupiedState({center.x - cylinderOffset_ * c,
                        center.y - cylinderOffset_ * s, center.z});
}

int Grid::segmentInflatedOccupancy(const Vec3 &start, double startYaw,
                                    const Vec3 &end, double endYaw) const noexcept {
  if (!valid()) return -1;
  if (checkObstacle_ &&
      timedPredictionIntersects(start, startYaw, end, endYaw, 0.0, 0.0)) return 1;
  return measuredSegmentOccupancy(start, startYaw, end, endYaw);
}

bool Grid::timedPredictionIntersects(const Vec3 &start, double startYaw,
                                     const Vec3 &end, double endYaw,
                                     double startAheadS, double endAheadS,
                                     bool useBodyHeading) const noexcept {
  if (predictions_.empty()) return false;
  if (body_) return bodyPredictionIntersects(start, startYaw, end, endYaw,
                                            startAheadS, endAheadS, useBodyHeading);
  if (useBodyHeading && !bodyHeadings_.empty()) {
    if (startAheadS <= 1e-9 && atRobotPosition(start)) {
      for (double yaw : bodyHeadings_) {
        for (const auto &prediction : predictions_) {
          if (start.z < prediction.minZ || start.z > prediction.maxZ) continue;
          const double fraction = std::clamp(predictionAgeS_ / predictionHorizonS_, 0.0, 1.0);
          const Vec3 center{prediction.start.x + fraction*(prediction.end.x-prediction.start.x),
                              prediction.start.y + fraction*(prediction.end.y-prediction.start.y), 0};
          const double radius = prediction.radius + headingSweepPadding_;
          for (double sign : {-1.0, 1.0}) {
            const Vec3 point{start.x + sign*cylinderOffset_*std::cos(yaw),
                              start.y + sign*cylinderOffset_*std::sin(yaw), 0};
            if (pointSegmentSquared(center, point, point) <= radius*radius) return true;
          }
        }
      }
    }
    return timedPredictionIntersects(start, bodyHeadings_.back(), end, bodyHeadings_.back(),
                                      startAheadS, endAheadS, false);
  }
  {
    const double fromYaw = startYaw;
    const double toYaw = endYaw;
    for (const auto &prediction : predictions_) {
      const double radius = prediction.radius;
      if (std::max(start.z, end.z) < prediction.minZ ||
          std::min(start.z, end.z) > prediction.maxZ) continue;
      const auto centerAt = [&](double ahead) {
        const double f = std::clamp((predictionAgeS_ + ahead) / predictionHorizonS_, 0.0, 1.0);
        return Vec3{prediction.start.x + f*(prediction.end.x-prediction.start.x),
                    prediction.start.y + f*(prediction.end.y-prediction.start.y), 0.0};
      };
      // Split at the prediction horizon: afterward the last predicted position
      // is retained. Each piece has linear relative motion, not two independent sweeps.
      const double split = std::clamp(predictionHorizonS_ - predictionAgeS_, startAheadS, endAheadS);
      const std::array<double, 3> times{startAheadS, split, endAheadS};
      for (const double sign : {-1.0, 1.0}) {
        const Vec3 from{start.x + sign*cylinderOffset_*std::cos(fromYaw),
                       start.y + sign*cylinderOffset_*std::sin(fromYaw), 0.0};
        const Vec3 to{end.x + sign*cylinderOffset_*std::cos(toYaw),
                     end.y + sign*cylinderOffset_*std::sin(toYaw), 0.0};
        // Geometry queries have no arrival time: compare the entire segment
        // against the object's current position, not its future swept volume.
        if (endAheadS == startAheadS) {
          if (pointSegmentSquared(centerAt(startAheadS), from, to) <=
              radius * radius) return true;
          continue;
        }
        const auto relativeAt = [&](double ahead) {
          const double f = endAheadS > startAheadS ? (ahead-startAheadS)/(endAheadS-startAheadS) : 0.0;
          const auto center = centerAt(ahead);
          return Vec3{from.x + f*(to.x-from.x)-center.x,
                      from.y + f*(to.y-from.y)-center.y, 0.0};
        };
        for (int i = 0; i < 2; ++i) {
          if (pointSegmentSquared({}, relativeAt(times[i]), relativeAt(times[i+1])) <=
              radius * radius) return true;
        }
      }
    }
  }
  return false;
}

bool Grid::bodyPredictionIntersects(const Vec3 &start, double startYaw,
                                    const Vec3 &end, double endYaw,
                                    double startAheadS, double endAheadS,
                                    bool useBodyHeading, bool futureSweep) const noexcept {
  namespace c = lingtu::nav::collision;
  if (useBodyHeading && !bodyHeadings_.empty()) {
    const double targetYaw = bodyHeadings_.back();
    if (startAheadS <= 1e-9 && atRobotPosition(start) &&
        bodyPredictionIntersects(start, robotYaw_, start, targetYaw,
                                  0.0, 0.0, false, futureSweep)) return true;
    return bodyPredictionIntersects(start, targetYaw, end, targetYaw,
                                     startAheadS, endAheadS, false, futureSweep);
  }
  const double yawDelta = c::shortestYawDelta(startYaw, endYaw);
  const auto poseAt = [&](double fraction) {
    return c::Pose{{start.x + fraction*(end.x-start.x),
                     start.y + fraction*(end.y-start.y),
                     start.z + fraction*(end.z-start.z)}, startYaw + fraction*yawDelta};
  };
  for (const auto &prediction : predictions_) {
    const auto centerAt = [&](double ahead) {
      const double fraction = std::clamp(
          (predictionAgeS_ + ahead) / predictionHorizonS_, 0.0, 1.0);
      return c::Vec3{prediction.start.x + fraction*(prediction.end.x-prediction.start.x),
                      prediction.start.y + fraction*(prediction.end.y-prediction.start.y), 0.0};
    };
    const auto intersects = [&](c::Pose from, c::Pose to, const c::Vec3 &first,
                                const c::Vec3 &last, c::Aabb obstacle) {
      from.position.x -= first.x;
      from.position.y -= first.y;
      to.position.x -= last.x;
      to.position.y -= last.y;
      const double distance = c::sweepBound(bodySweepRadius_, from, to);
      const double spacing = std::min(.01, .25 * resolution());
      const int samples = std::max(1, static_cast<int>(std::ceil(distance / spacing)));
      const double padding = distance / (2.0 * samples);
      const double turn = c::shortestYawDelta(from.yaw, to.yaw);
      for (int sample = 0; sample < samples; ++sample) {
        const double fraction = (sample + .5) / samples;
        const c::Pose pose{{from.position.x + fraction*(to.position.x-from.position.x),
                            from.position.y + fraction*(to.position.y-from.position.y),
                            from.position.z + fraction*(to.position.z-from.position.z)},
                           from.yaw + fraction*turn};
        for (const auto &part : body_->parts)
          if (c::intersects(part, pose, obstacle, body_->margin_m + padding,
                              body_->horizontal_margin_m)) return true;
      }
      return false;
    };
    // Prediction cylinders are conservatively enclosed by a box. Body shape
    // and margin are applied once, directly against this raw obstacle volume.
    c::Aabb obstacle{{0.0, 0.0, .5*(prediction.minZ+prediction.maxZ)},
                      {prediction.radius, prediction.radius, .5*(prediction.maxZ-prediction.minZ)}};
    if (futureSweep) {
      const auto current = centerAt(0.0);
      const c::Vec3 center{.5*(current.x+prediction.end.x),
                            .5*(current.y+prediction.end.y), 0.0};
      obstacle.half_size.x += .5*std::abs(prediction.end.x-current.x);
      obstacle.half_size.y += .5*std::abs(prediction.end.y-current.y);
      if (intersects(poseAt(0.0), poseAt(1.0), center, center, obstacle)) return true;
    } else if (endAheadS == startAheadS) {
      const auto center = centerAt(startAheadS);
      if (intersects(poseAt(0.0), poseAt(1.0), center, center, obstacle)) return true;
    } else {
      // At the horizon the prediction stops. Each side has linear relative
      // translation, so the same point-travel bound also covers between samples.
      const double split = std::clamp(predictionHorizonS_ - predictionAgeS_, startAheadS, endAheadS);
      const std::array<double, 3> times{startAheadS, split, endAheadS};
      for (int piece = 0; piece < 2; ++piece) {
        if (times[piece+1] <= times[piece]) continue;
        const double first = (times[piece]-startAheadS)/(endAheadS-startAheadS);
        const double last = (times[piece+1]-startAheadS)/(endAheadS-startAheadS);
        if (intersects(poseAt(first), poseAt(last), centerAt(times[piece]),
                       centerAt(times[piece+1]), obstacle)) return true;
      }
    }
  }
  return false;
}

int Grid::trajectoryOccupancy(const Vec3 &start, const Vec3 &velocity,
                               const Vec3 &end, const Vec3 &endVelocity,
                               double startAheadS, double endAheadS,
                               bool checkPredictions,
                               std::optional<double> *previousHeading,
                               ClearanceDeparture *departure) const noexcept {
  if (!valid() || !std::isfinite(startAheadS) || !std::isfinite(endAheadS) ||
      startAheadS < 0.0 || endAheadS < startAheadS) return -1;
  const auto heading = [&](const Vec3 &v, double previousYaw) {
    // Quiet motion preserves the known heading rather than replaying the request yaw.
    return std::hypot(v.x, v.y) <= 0.03 ? previousYaw : std::atan2(v.y, v.x);
  };
  const double knownYaw = previousHeading ? previousHeading->value_or(robotYaw_) : robotYaw_;
  double startYaw = startAheadS <= 1e-9 && atRobotPosition(start)
                        ? robotYaw_ : heading(velocity, knownYaw);
  double endYaw = heading(endVelocity, startYaw);
  if (!bodyHeadings_.empty()) {
    if (startAheadS <= 1e-9 && atRobotPosition(start)) {
      const int alignment = measuredSegmentOccupancy(start, robotYaw_, start, bodyHeadings_.back());
      if (alignment != 0) return alignment;
    }
    startYaw = endYaw = bodyHeadings_.back();
  }
  // The next sample must retain the future heading when this curve slows down.
  if (previousHeading) *previousHeading = endYaw;
  if (checkObstacle_ && checkPredictions &&
      timedPredictionIntersects(start, startYaw, end, endYaw, startAheadS, endAheadS)) return 1;
  const int state = measuredSegmentOccupancy(start, startYaw, end, endYaw, false);
  if (departure == nullptr) return state;
  return applyClearanceDeparture(
      state, *departure, start, startYaw, end, endYaw,
      startAheadS, endAheadS, checkPredictions);
}

bool Grid::trajectoryPredictionIntersects(
    const Vec3 &start, const Vec3 &velocity,
    const Vec3 &end, const Vec3 &endVelocity,
    double startAheadS, double endAheadS,
    std::optional<double> *previousHeading) const noexcept {
  if (!valid() || !checkObstacle_ || predictions_.empty() ||
      !std::isfinite(startAheadS) || !std::isfinite(endAheadS) ||
      startAheadS < 0.0 || endAheadS < startAheadS) return false;
  const auto heading = [&](const Vec3 &v, double previousYaw) {
    return std::hypot(v.x, v.y) <= 0.03 ? previousYaw : std::atan2(v.y, v.x);
  };
  const double knownYaw = previousHeading ? previousHeading->value_or(robotYaw_) : robotYaw_;
  const double startYaw = startAheadS <= 1e-9 && atRobotPosition(start)
                              ? robotYaw_ : heading(velocity, knownYaw);
  const double endYaw = heading(endVelocity, startYaw);
  if (previousHeading) *previousHeading = bodyHeadings_.empty() ? endYaw : bodyHeadings_.back();
  return timedPredictionIntersects(start, startYaw, end, endYaw, startAheadS, endAheadS);
}

int Grid::measuredSegmentOccupancy(const Vec3 &start, double startYaw,
                                   const Vec3 &end, double endYaw,
                                   bool useBodyHeading) const noexcept {
  if (noGoSweep(start, startYaw, end, endYaw)) return 1;
  if (!checkObstacle_) return 0;
  if (body_) {
    if (useBodyHeading && !bodyHeadings_.empty()) {
      const double targetYaw = bodyHeadings_.back();
      if (atRobotPosition(start) && std::abs(normalizeAngle(targetYaw - robotYaw_)) > 1e-9) {
        const int turn = bodySweepOccupancy(start, robotYaw_, start, targetYaw);
        if (turn != 0) return turn;
      }
      return bodySweepOccupancy(start, targetYaw, end, targetYaw);
    }
    return bodySweepOccupancy(start, startYaw, end, endYaw);
  }
  const double c = gridFromPlanningCos_;
  const double s = gridFromPlanningSin_;
  const auto toGrid = [&](const Vec3 &point) {
    return Vec3{
        collision_.gridFromPlanningTranslation.x + c * point.x - s * point.y,
        collision_.gridFromPlanningTranslation.y + s * point.x + c * point.y,
        collision_.gridFromPlanningTranslation.z + point.z};
  };
  const Vec3 startGrid = toGrid(start);
  const Vec3 endGrid = toGrid(end);
  const auto offset = [&](double yaw) {
    return Vec3{cylinderOffset_ * std::cos(yaw + collision_.gridFromPlanningYaw),
                cylinderOffset_ * std::sin(yaw + collision_.gridFromPlanningYaw), 0.0};
  };
  const auto check = [&](const Vec3& from, const Vec3& fromOffset,
                         const Vec3& to, const Vec3& toOffset) {
    for (double sign : {1.0, -1.0}) {
      const int state = occupiedGridSegment(
          {from.x + sign * fromOffset.x, from.y + sign * fromOffset.y, from.z},
          {to.x + sign * toOffset.x, to.y + sign * toOffset.y, to.z});
      if (state != 0) return state;
    }
    return 0;
  };
  if (!useBodyHeading || bodyHeadings_.empty())
    return check(startGrid, offset(startYaw), endGrid, offset(endYaw));
  if (atRobotPosition(start)) {
    auto previous = offset(bodyHeadings_.front());
    for (std::size_t h = 0; h < bodyHeadings_.size(); ++h) {
      const auto current = offset(bodyHeadings_[h]);
      const int state = check(startGrid, previous, startGrid, current);
      if (state != 0) return state;
      previous = current;
    }
  }
  const auto target = offset(bodyHeadings_.back());
  return check(startGrid, target, endGrid, target);
}

int Grid::bodyPoseOccupancy(const Vec3 &center, double yaw,
                             double extraMargin,
                             std::vector<std::size_t> *occupiedCells,
                             PartSurfaceCache *partSurfaceCache) const noexcept {
  namespace c = lingtu::nav::collision;
  if (!valid() || !body_ || !std::isfinite(center.x) || !std::isfinite(center.y) ||
      !std::isfinite(center.z) || !std::isfinite(yaw)) return -1;
  if (noGoPose(center, yaw, extraMargin)) return 1;
  const double cosine = gridFromPlanningCos_;
  const double sine = gridFromPlanningSin_;
  const c::Pose pose{{collision_.gridFromPlanningTranslation.x + cosine * center.x - sine * center.y,
                      collision_.gridFromPlanningTranslation.y + sine * center.x + cosine * center.y,
                      collision_.gridFromPlanningTranslation.z + center.z},
                     yaw + collision_.gridFromPlanningYaw};
  const double margin = body_->margin_m + extraMargin;
  const double resolution = collision_.resolution;
  const auto bit = [](const std::vector<std::uint8_t> &bits, std::size_t index) {
    return (bits[index / 8U] & static_cast<std::uint8_t>(1U << (index % 8U))) != 0U;
  };
  const double groundHeight = c::nominalGroundHeight(*body_, pose);
  const c::Terrain *terrain = collision_.terrain.get();
  const bool hasExcluded = !excludedCells_.empty();
  for (std::size_t partIdx = 0; partIdx < body_->parts.size(); ++partIdx) {
    const auto &part = body_->parts[partIdx];
    const c::PreparedPart geometry =
        c::preparePart(part, pose, margin, body_->horizontal_margin_m);
    const auto &bounds = geometry.bounds;
    const c::Vec3 minimum{bounds.center.x - bounds.half_size.x,
                           bounds.center.y - bounds.half_size.y,
                           bounds.center.z - bounds.half_size.z};
    const c::Vec3 maximum{bounds.center.x + bounds.half_size.x,
                           bounds.center.y + bounds.half_size.y,
                           bounds.center.z + bounds.half_size.z};
    // The complete expanded body must remain inside observed grid coverage.
    if (minimum.x <= collision_.aabbMin.x || minimum.y <= collision_.aabbMin.y ||
        minimum.z <= collision_.aabbMin.z || maximum.x >= collision_.aabbMax.x ||
        maximum.y >= collision_.aabbMax.y || maximum.z >= collision_.aabbMax.z) return -1;
    constexpr double contact = 1e-12;
    const auto index = [resolution](double value, double origin) {
      return static_cast<int>(std::floor((value - origin) / resolution));
    };
    const int x0 = index(minimum.x - contact, collision_.aabbMin.x);
    const int y0 = index(minimum.y - contact, collision_.aabbMin.y);
    const int z0 = index(minimum.z - contact, collision_.aabbMin.z);
    const int x1 = index(maximum.x + contact, collision_.aabbMin.x);
    const int y1 = index(maximum.y + contact, collision_.aabbMin.y);
    const int z1 = index(maximum.z + contact, collision_.aabbMin.z);
    bool fittedSurface = false;
    std::optional<c::TerrainSurface> surface;
    const c::TerrainSurface *cachedSurface =
        (terrain && partSurfaceCache && partIdx < partSurfaceCache->size() &&
         (*partSurfaceCache)[partIdx].has_value())
            ? &(*(*partSurfaceCache)[partIdx])
            : nullptr;
    if (cachedSurface) {
      const auto &prim = geometry.primitive_bounds;
      const auto &patch = cachedSurface->observed_bounds;
      const double expected =
          part.support_contact ? (prim.center.z - prim.half_size.z) : groundHeight;
      if (std::abs(prim.center.x - patch.center.x) > patch.half_size.x ||
          std::abs(prim.center.y - patch.center.y) > patch.half_size.y ||
          std::abs(cachedSurface->heightAt(prim.center.x, prim.center.y) - expected) >
              resolution + 0.03) {
        cachedSurface = nullptr;
      }
    }
    for (int z = z0; z <= z1; ++z) for (int y = y0; y <= y1; ++y)
      for (int x = x0; x <= x1; ++x) {
        if (x < 0 || x >= collision_.sizeX || y < 0 || y >= collision_.sizeY ||
            z < 0 || z >= collision_.sizeZ) return -1;
        const std::size_t linear = (static_cast<std::size_t>(z) * collision_.sizeY + y) *
                                      collision_.sizeX + x;
        const bool occupied = bit(*collision_.measuredOccupiedStorage, linear);
        // Live local queries test measured obstacles; unknown evidence stays unchanged.
        if (!occupied) continue;
        if (hasExcluded &&
            std::binary_search(excludedCells_.begin(), excludedCells_.end(), linear)) {
          continue;
        }
        const c::Aabb cell{{collision_.aabbMin.x + (x + .5) * resolution,
                            collision_.aabbMin.y + (y + .5) * resolution,
                            collision_.aabbMin.z + (z + .5) * resolution},
                           {resolution * .5, resolution * .5, resolution * .5}};
        if (!c::intersects(geometry, cell) || c::allowsGroundContact(geometry, cell)) continue;
        if (terrain) {
          if (terrain->hitBoundsClear(geometry, cell)) continue;
          if (cachedSurface &&
              c::terrainCellClear(*terrain, part, pose, margin, cell, *cachedSurface,
                                  body_->horizontal_margin_m)) {
            continue;
          }
          if (!fittedSurface) {
            cachedSurface = nullptr;
            surface = c::partTerrainSurface(terrain, part, pose, groundHeight, resolution,
                                            margin, body_->horizontal_margin_m);
            fittedSurface = true;
            if (partSurfaceCache && partIdx < partSurfaceCache->size() && surface) {
              (*partSurfaceCache)[partIdx] = surface;
            }
          }
          if (surface && c::terrainCellClear(*terrain, part, pose, margin, cell, *surface,
                                             body_->horizontal_margin_m)) {
            continue;
          }
        }
        if (!occupiedCells) return 1;
        occupiedCells->push_back(linear);
      }
  }
  return occupiedCells && !occupiedCells->empty() ? 1 : 0;
}

int Grid::bodySweepOccupancy(const Vec3 &start, double startYaw,
                              const Vec3 &end, double endYaw) const noexcept {
  namespace c = lingtu::nav::collision;
  if (!valid() || !body_ || !std::isfinite(startYaw) || !std::isfinite(endYaw) ||
      !std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.z) ||
      !std::isfinite(end.x) || !std::isfinite(end.y) || !std::isfinite(end.z)) return -1;
  const c::Pose from{{start.x, start.y, start.z}, startYaw};
  const c::Pose to{{end.x, end.y, end.z}, endYaw};
  const double distance = c::sweepBound(bodySweepRadius_, from, to);
  PartSurfaceCache surfaceCache;
  PartSurfaceCache *cachePtr = nullptr;
  if (collision_.terrain) {
    surfaceCache.resize(body_->parts.size());
    cachePtr = &surfaceCache;
  }
  const int startState = bodyPoseOccupancy(start, startYaw, 0.0, nullptr, cachePtr);
  if (startState != 0 || distance <= 1e-12) return startState;
  const int endState = bodyPoseOccupancy(end, endYaw, 0.0, nullptr, cachePtr);
  if (endState != 0) return endState;
  const double spacing = std::min(bodySweepSpacingM, .25 * collision_.resolution);
  const int samples = std::max(1, static_cast<int>(std::ceil(distance / spacing)));
  const double padding = distance / (2.0 * samples);
  const double yawDelta = c::shortestYawDelta(startYaw, endYaw);
  // A midpoint plus half the segment travel covers the sweep without extending
  // the sampling allowance beyond a clear departure or arrival.
  for (int sample = 0; sample < samples; ++sample) {
    const double t = (sample + .5) / samples;
    const int state = bodyPoseOccupancy({start.x + t * (end.x - start.x),
                                        start.y + t * (end.y - start.y),
                                        start.z + t * (end.z - start.z)},
                                       startYaw + t * yawDelta, padding, nullptr, cachePtr);
    if (state != 0) return state;
  }
  return 0;
}

int Grid::brakingOccupancy(const Pose &body, const Twist &command,
                           double reactionS, double linearDeceleration,
                           double yawDeceleration) const noexcept {
  PartSurfaceCache surfaceCache;
  PartSurfaceCache *cachePtr = nullptr;
  if (body_ && collision_.terrain) {
    surfaceCache.resize(body_->parts.size());
    cachePtr = &surfaceCache;
  }
  return brakingOccupancyCached(body, command, reactionS, linearDeceleration, yawDeceleration,
                                cachePtr);
}

int Grid::brakingOccupancyCached(const Pose &body, const Twist &command,
                                 double reactionS, double linearDeceleration,
                                 double yawDeceleration,
                                 PartSurfaceCache *partSurfaceCache) const noexcept {
  if (!std::isfinite(command.vx) || !std::isfinite(command.vy) ||
      !std::isfinite(command.wz) || !std::isfinite(body.yaw) ||
      !std::isfinite(reactionS) || reactionS < 0.0 ||
      !std::isfinite(linearDeceleration) || linearDeceleration <= 0.0 ||
      !std::isfinite(yawDeceleration) || yawDeceleration <= 0.0 || !valid()) return -1;
  const double speed = std::hypot(command.vx, command.vy);
  if (body_ && speed == 0.0 && command.wz == 0.0 && predictions_.empty())
    return bodyPoseOccupancy(body.position, body.yaw, 0.0, nullptr, partSurfaceCache);
  const double stopTime = std::max(speed / linearDeceleration,
                                    std::abs(command.wz) / yawDeceleration);
  // A linearly decreasing twist follows the same arc as a constant twist
  // over this effective duration, including command latency before braking.
  const double duration = reactionS + stopTime;
  const double effectiveDuration = reactionS + 0.5 * stopTime;
  const double sweptLength = (speed + cylinderOffset_ * std::abs(command.wz)) * effectiveDuration;
  std::optional<lingtu::nav::collision::TerrainSurface> brakingSurface;
  Vec3 bodyInGrid{};
  double brakingOriginHeight = 0.0;
  if (body_ && collision_.terrain) {
    namespace c = lingtu::nav::collision;
    const double cosine = gridFromPlanningCos_;
    const double sine = gridFromPlanningSin_;
    bodyInGrid={collision_.gridFromPlanningTranslation.x+cosine*body.position.x-sine*body.position.y,
                collision_.gridFromPlanningTranslation.y+sine*body.position.x+cosine*body.position.y,
                collision_.gridFromPlanningTranslation.z+body.position.z};
    const c::Pose current{{bodyInGrid.x,bodyInGrid.y,bodyInGrid.z},
                           body.yaw+collision_.gridFromPlanningYaw};
    brakingSurface=collision_.terrain->surface(
        {bodyInGrid.x,bodyInGrid.y,c::nominalGroundHeight(*body_,current)},
        resolution()+.03,2*resolution());
    if (brakingSurface) {
      brakingOriginHeight = brakingSurface->heightAt(bodyInGrid.x, bodyInGrid.y);
    }
  }
  double bodyPointSpeed = 0.0;
  if (body_) {
    const double radius = bodySweepRadius_;
    const double slope = brakingSurface ?
        std::hypot(brakingSurface->normal.x,brakingSurface->normal.y)/brakingSurface->normal.z : 0;
    bodyPointSpeed = speed*std::hypot(1.,slope) + radius * std::abs(command.wz);
  }
  // Without timed obstacles, effective time parameterizes
  // the same complete braking arc. Sample its point-travel bound, rather than
  // repeatedly querying nearly stationary poses at the end of braking.
  const bool spatialSampling = body_ && predictions_.empty();
  const double samplingDistance = body_
      ? bodyPointSpeed * (spatialSampling ? effectiveDuration : duration) : sweptLength;
  const double samplingSpacing = body_
      ? std::min(bodySweepSpacingM, .25 * resolution()) : .5 * resolution();
  const int samples = std::max(1, static_cast<int>(std::ceil(
      std::max({samplingDistance / samplingSpacing, std::abs(command.wz) * effectiveDuration / 0.05,
                spatialSampling ? 0.0 : duration / 0.01}))));
  const double bodyCos = std::cos(body.yaw);
  const double bodySin = std::sin(body.yaw);
  const auto poseAt = [&](double time) {
    const double angle = command.wz * time;
    double x = command.vx * time;
    double y = command.vy * time;
    if (std::abs(command.wz) > 1e-6) {
      x = (command.vx * std::sin(angle) + command.vy * (std::cos(angle) - 1.0)) / command.wz;
      y = (command.vx * (1.0 - std::cos(angle)) + command.vy * std::sin(angle)) / command.wz;
    }
    Pose predicted{{body.position.x + bodyCos * x - bodySin * y,
                     body.position.y + bodySin * x + bodyCos * y,
                     body.position.z}, body.yaw + angle};
    if (brakingSurface) {
      const double gridX = collision_.gridFromPlanningTranslation.x +
          gridFromPlanningCos_ * predicted.position.x -
          gridFromPlanningSin_ * predicted.position.y;
      const double gridY = collision_.gridFromPlanningTranslation.y +
          gridFromPlanningSin_ * predicted.position.x +
          gridFromPlanningCos_ * predicted.position.y;
      // shortcut: predict a locally planar base response; field use still needs
      // locomotion validation. Every part/contact retains its 3-D map query.
      predicted.position.z += brakingSurface->heightAt(gridX, gridY) - brakingOriginHeight;
    }
    return predicted;
  };
  if (body_) {
    const int startState = bodyPoseOccupancy(body.position, body.yaw, 0.0, nullptr,
                                             partSurfaceCache);
    if (startState != 0) return startState;
    const auto end = poseAt(effectiveDuration);
    const int endState = bodyPoseOccupancy(end.position, end.yaw, 0.0, nullptr, partSurfaceCache);
    if (endState != 0) return endState;
  }
  Pose previous = body;
  double previousTime = 0.0;
  double previousEffectiveTime = 0.0;
  for (int i = 1; i <= samples; ++i) {
    const double elapsed = duration * i / samples;
    const double braking = std::max(0.0, elapsed - reactionS);
    const double time = spatialSampling ? effectiveDuration * i / samples
        : (stopTime > 0.0 ? elapsed - 0.5 * braking * braking / stopTime : elapsed);
    const Pose next = poseAt(time);
    int occupied = 0;
    if (timedPredictionIntersects(previous.position, previous.yaw,
                                  next.position, next.yaw, previousTime, elapsed, false)) return 1;
    if (body_) {
      // The exact arc midpoint plus half the point-travel bound covers this
      // interval without inventing extra travel before braking starts.
      const double padding = spatialSampling ? .5 * samplingDistance / samples
          : .5 * bodyPointSpeed * (time - previousEffectiveTime);
      const auto midpoint = poseAt(.5 * (time + previousEffectiveTime));
      occupied = bodyPoseOccupancy(midpoint.position, midpoint.yaw, padding, nullptr,
                                   partSurfaceCache);
    } else {
      occupied = measuredSegmentOccupancy(previous.position, previous.yaw,
                                           next.position, next.yaw, false);
    }
    if (occupied != 0) return occupied;
    previous = next;
    previousTime = elapsed;
    previousEffectiveTime = time;
  }
  return 0;
}

double Grid::brakingScale(const Pose &body, const Twist &command,
                           double reactionS, double linearDeceleration,
                           double yawDeceleration) const noexcept {
  PartSurfaceCache surfaceCache;
  PartSurfaceCache *cachePtr = nullptr;
  if (body_ && collision_.terrain) {
    surfaceCache.resize(body_->parts.size());
    cachePtr = &surfaceCache;
  }
  if (brakingOccupancyCached(body, command, reactionS, linearDeceleration, yawDeceleration,
                             cachePtr) == 0)
    return 1.0;
  if (brakingOccupancyCached(body, {}, reactionS, linearDeceleration, yawDeceleration,
                             cachePtr) != 0)
    return 0.0;

  // Scaling shortens the same braking arc. Height starts at the measured base;
  // only observed terrain, never a planned ascent, may change its prediction.
  double safe = 0.0;
  double blocked = 1.0;
  for (int iteration = 0; iteration < 8; ++iteration) {
    const double scale = (safe + blocked) * 0.5;
    const Twist candidate{command.vx * scale, command.vy * scale, command.wz * scale};
    if (brakingOccupancyCached(body, candidate, reactionS, linearDeceleration, yawDeceleration,
                               cachePtr) == 0)
      safe = scale;
    else
      blocked = scale;
  }
  return safe;
}

int Grid::occupiedState(const Vec3 &planningPoint) const noexcept {
  if (!valid() || !std::isfinite(planningPoint.x) || !std::isfinite(planningPoint.y) ||
      !std::isfinite(planningPoint.z)) {
    return -1;
  }

  const double c = gridFromPlanningCos_;
  const double s = gridFromPlanningSin_;
  const Vec3 point{
      collision_.gridFromPlanningTranslation.x + c * planningPoint.x - s * planningPoint.y,
      collision_.gridFromPlanningTranslation.y + s * planningPoint.x + c * planningPoint.y,
      collision_.gridFromPlanningTranslation.z + planningPoint.z,
  };
  return occupiedGridState(point);
}

int Grid::occupiedGridState(const Vec3 &point) const noexcept {
  if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
    return -1;
  constexpr double boundaryEpsilon = 1e-4;
  if (point.x < collision_.aabbMin.x + boundaryEpsilon ||
      point.y < collision_.aabbMin.y + boundaryEpsilon ||
      point.z < collision_.aabbMin.z + boundaryEpsilon ||
      point.x > collision_.aabbMax.x - boundaryEpsilon ||
      point.y > collision_.aabbMax.y - boundaryEpsilon ||
      point.z > collision_.aabbMax.z - boundaryEpsilon) {
    return -1;
  }

  const auto logicalIndex = [this](double value, double minimum) {
    return GridAxis(minimum, collision_.resolution).index(value);
  };
  const std::int64_t x = logicalIndex(point.x, collision_.aabbMin.x);
  const std::int64_t y = logicalIndex(point.y, collision_.aabbMin.y);
  const std::int64_t z = logicalIndex(point.z, collision_.aabbMin.z);
  if (x < 0 || x >= collision_.sizeX || y < 0 || y >= collision_.sizeY ||
      z < 0 || z >= collision_.sizeZ) {
    return -1;
  }
  const std::size_t linear =
      (static_cast<std::size_t>(z) * static_cast<std::size_t>(collision_.sizeY) +
       static_cast<std::size_t>(y)) *
          static_cast<std::size_t>(collision_.sizeX) +
      static_cast<std::size_t>(x);
  return collision_.occupiedLinear(linear) ? 1 : 0;
}

const Grid::MeasuredBand2D &Grid::measuredBand2D(int z0, int z1) const noexcept {
  for (const auto &entry : measuredBandCache_) {
    if (entry.z0 == z0 && entry.z1 == z1) {
      return entry;
    }
  }
  auto &slot = measuredBandCache_[measuredBandNext_];
  measuredBandNext_ = (measuredBandNext_ + 1U) & (measuredBandCache_.size() - 1U);
  slot.z0 = z0;
  slot.z1 = z1;

  const std::size_t strideX = static_cast<std::size_t>(collision_.sizeX);
  const std::size_t strideY = static_cast<std::size_t>(collision_.sizeY);
  const std::size_t planeBits = strideX * strideY;
  const std::size_t planeWords = (planeBits + 63U) / 64U;
  slot.bits.assign(planeWords, 0ULL);
  if (planeWords == 0U || z0 > z1) {
    slot.boundary.assign(planeWords, 0ULL);
    return slot;
  }

  const auto &measured = *collision_.measuredOccupiedStorage;
  const std::uint8_t *src = measured.data();
  const std::size_t srcBytes = measured.size();
  std::uint64_t *dst = slot.bits.data();

  for (int z = z0; z <= z1; ++z) {
    const std::size_t srcBitStart = static_cast<std::size_t>(z) * planeBits;
    const std::size_t byteOffset = srcBitStart >> 3U;
    const unsigned bitShift = static_cast<unsigned>(srcBitStart & 7U);
    if (bitShift == 0U) {
      const std::size_t safeWords =
          srcBytes >= byteOffset + 8U
              ? std::min(planeWords, (srcBytes - byteOffset - 8U) / 8U + 1U)
              : 0U;
      for (std::size_t w = 0; w < safeWords; ++w) {
        dst[w] |= loadLe64(src + byteOffset + 8U * w);
      }
      for (std::size_t w = safeWords; w < planeWords; ++w) {
        const std::size_t bitsInWord = std::min<std::size_t>(64U, planeBits - 64U * w);
        const std::size_t bPos = byteOffset + 8U * w;
        const std::size_t nBytes = (bitsInWord + 7U) >> 3U;
        std::uint64_t word = 0U;
        for (std::size_t b = 0; b < nBytes; ++b) {
          word |= static_cast<std::uint64_t>(src[bPos + b]) << (8U * b);
        }
        dst[w] |= word;
      }
    } else {
      const unsigned invShift = 64U - bitShift;
      const std::size_t safeWords =
          srcBytes >= byteOffset + 9U
              ? std::min(planeWords, (srcBytes - byteOffset - 9U) / 8U + 1U)
              : 0U;
      for (std::size_t w = 0; w < safeWords; ++w) {
        const std::size_t bPos = byteOffset + 8U * w;
        const std::uint64_t lo = loadLe64(src + bPos);
        const std::uint64_t hi = static_cast<std::uint64_t>(src[bPos + 8U]);
        dst[w] |= (lo >> bitShift) | (hi << invShift);
      }
      for (std::size_t w = safeWords; w < planeWords; ++w) {
        const std::size_t bitsInWord = std::min<std::size_t>(64U, planeBits - 64U * w);
        const std::size_t bPos = byteOffset + 8U * w;
        const std::size_t nBytes = (bitShift + bitsInWord + 7U) >> 3U;
        std::uint64_t lo = 0U;
        const std::size_t loBytes = std::min<std::size_t>(8U, nBytes);
        for (std::size_t b = 0; b < loBytes; ++b) {
          lo |= static_cast<std::uint64_t>(src[bPos + b]) << (8U * b);
        }
        std::uint64_t word = lo >> bitShift;
        if (nBytes == 9U) {
          word |= static_cast<std::uint64_t>(src[bPos + 8U]) << invShift;
        }
        dst[w] |= word;
      }
    }
  }

  const unsigned tailBits = static_cast<unsigned>(planeBits & 63U);
  if (tailBits != 0U) {
    dst[planeWords - 1U] &= (std::uint64_t{1} << tailBits) - 1U;
  }

  // Compute 8-connected boundary via separable 3x3 AND:
  // interior = bits & (all 8 neighbors), with out-of-grid neighbors treated as 0.
  slot.boundary.resize(planeWords);
  if (strideX < 3U || strideY < 3U) {
    std::memcpy(slot.boundary.data(), dst, planeWords * sizeof(std::uint64_t));
    return slot;
  }
  measuredBandScratch_.resize(planeWords);
  std::uint64_t *h3 = measuredBandScratch_.data();
  for (std::size_t w = 0; w < planeWords; ++w) {
    const std::uint64_t cur = dst[w];
    const std::uint64_t left = (cur << 1U) | (w > 0U ? (dst[w - 1U] >> 63U) : 0ULL);
    const std::uint64_t right =
        (cur >> 1U) | ((w + 1U) < planeWords ? (dst[w + 1U] << 63U) : 0ULL);
    h3[w] = cur & left & right;
  }
  // Clear x == 0 and x == sizeX - 1 so horizontal shifts never wrap across rows.
  for (std::size_t y = 0; y < strideY; ++y) {
    const std::size_t b0 = y * strideX;
    h3[b0 >> 6U] &= ~(std::uint64_t{1} << (b0 & 63U));
    const std::size_t b1 = b0 + strideX - 1U;
    h3[b1 >> 6U] &= ~(std::uint64_t{1} << (b1 & 63U));
  }
  std::uint64_t *bnd = slot.boundary.data();
  const std::size_t minBit = strideX;
  const std::size_t maxBit = planeBits - strideX;
  const std::int64_t signedStrideX = static_cast<std::int64_t>(strideX);
  for (std::size_t w = 0; w < planeWords; ++w) {
    const std::size_t base = w << 6U;
    const std::uint64_t cur = h3[w];
    if (cur == 0ULL || base + 64U <= minBit || base >= maxBit) {
      bnd[w] = dst[w];
      continue;
    }
    std::uint64_t validMask = ~std::uint64_t{0};
    if (base < minBit) {
      validMask &= (~std::uint64_t{0}) << static_cast<unsigned>(minBit - base);
    }
    if (base + 64U > maxBit) {
      validMask &= (std::uint64_t{1} << static_cast<unsigned>(maxBit - base)) - 1ULL;
    }
    const std::int64_t sBase = static_cast<std::int64_t>(base);
    const std::uint64_t up = readWordAtSignedBit(h3, planeWords, planeBits, sBase - signedStrideX);
    const std::uint64_t down =
        readWordAtSignedBit(h3, planeWords, planeBits, sBase + signedStrideX);
    const std::uint64_t interior = cur & up & down & validMask;
    bnd[w] = dst[w] & ~interior;
  }
  return slot;
}

double Grid::measuredCylinderClearance(const Vec3 &center, double yaw) const noexcept {
  if (!valid() || !checkObstacle_ || body_ || cylinderRadius_ <= 0.0 ||
      !collision_.measuredOccupiedStorage ||
      collision_.measuredOccupiedStorage->size() != (collision_.cellCount() + 7U) / 8U ||
      !std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z) ||
      !std::isfinite(yaw)) {
    return -1.0;
  }
  if (!bodyHeadings_.empty()) yaw = bodyHeadings_.back();

  const double c = gridFromPlanningCos_;
  const double s = gridFromPlanningSin_;
  const Vec3 gridCenter{
      collision_.gridFromPlanningTranslation.x + c * center.x - s * center.y,
      collision_.gridFromPlanningTranslation.y + s * center.x + c * center.y,
      collision_.gridFromPlanningTranslation.z + center.z,
  };
  const double gridYaw = yaw + collision_.gridFromPlanningYaw;
  const double ox = cylinderOffset_ * std::cos(gridYaw);
  const double oy = cylinderOffset_ * std::sin(gridYaw);

  const double res = collision_.resolution;
  const double halfRes = 0.5 * res;
  const double searchR = cylinderRadius_ + res;
  const GridAxis axisX(collision_.aabbMin.x, res);
  const GridAxis axisY(collision_.aabbMin.y, res);
  const GridAxis axisZ(collision_.aabbMin.z, res);
  const std::size_t strideX = static_cast<std::size_t>(collision_.sizeX);

  double minDistSq = std::numeric_limits<double>::infinity();
  for (const double sign : {1.0, -1.0}) {
    const Vec3 cyl{gridCenter.x + sign * ox, gridCenter.y + sign * oy, gridCenter.z};
    if (occupiedGridState(cyl) < 0) return -1.0;

    const int x0 = std::max<int>(0, static_cast<int>(axisX.index(cyl.x - searchR)));
    const int x1 = std::min<int>(collision_.sizeX - 1,
                                 static_cast<int>(axisX.index(cyl.x + searchR)));
    const int y0 = std::max<int>(0, static_cast<int>(axisY.index(cyl.y - searchR)));
    const int y1 = std::min<int>(collision_.sizeY - 1,
                                 static_cast<int>(axisY.index(cyl.y + searchR)));
    const int z0 = std::max<int>(
        0, static_cast<int>(axisZ.index(cyl.z - clearanceBelow_ - halfRes)));
    const int z1 = std::min<int>(
        collision_.sizeZ - 1, static_cast<int>(axisZ.index(cyl.z + clearanceAbove_ + halfRes)));

    if (x0 <= x1 && y0 <= y1 && z0 <= z1) {
      const auto &band = measuredBand2D(z0, z1);
      const std::uint64_t *fullMask = band.bits.data();
      const std::uint64_t *bndMask = band.boundary.data();
      const int cylX = static_cast<int>(axisX.index(cyl.x));
      const int cylY = static_cast<int>(axisY.index(cyl.y));

      // Check the 3x3 neighborhood of cyl in the full band so cylinder centers
      // inside a solid obstacle or on an exact cell face stay bit-exact.
      const int cx0 = std::max(x0, cylX - 1);
      const int cx1 = std::min(x1, cylX + 1);
      const int cy0 = std::max(y0, cylY - 1);
      const int cy1 = std::min(y1, cylY + 1);
      for (int y = cy0; y <= cy1; ++y) {
        const double vy = collision_.aabbMin.y + (static_cast<double>(y) + 0.5) * res;
        const double dy = std::max(0.0, std::abs(cyl.y - vy) - halfRes);
        const double dySq = dy * dy;
        if (dySq >= minDistSq) continue;
        const std::size_t rowBase = static_cast<std::size_t>(y) * strideX;
        for (int x = cx0; x <= cx1; ++x) {
          const std::size_t bitIdx = rowBase + static_cast<std::size_t>(x);
          if ((fullMask[bitIdx >> 6U] & (std::uint64_t{1} << (bitIdx & 63U))) == 0ULL) continue;
          const double vx = collision_.aabbMin.x + (static_cast<double>(x) + 0.5) * res;
          const double dx = std::max(0.0, std::abs(cyl.x - vx) - halfRes);
          const double distSq = dx * dx + dySq;
          if (distSq < minDistSq) {
            minDistSq = distSq;
            if (minDistSq <= 0.0) return 0.0;
          }
        }
      }

      // Scan boundary rows outward from cylY and stop each side once dySq >= minDistSq.
      const auto scanRow = [&](int y) noexcept -> bool {
        const double vy = collision_.aabbMin.y + (static_cast<double>(y) + 0.5) * res;
        const double dy = std::max(0.0, std::abs(cyl.y - vy) - halfRes);
        const double dySq = dy * dy;
        if (dySq >= minDistSq) return false;
        const std::size_t rowBase = static_cast<std::size_t>(y) * strideX;
        const std::size_t bitBegin = rowBase + static_cast<std::size_t>(x0);
        const std::size_t bitEnd = rowBase + static_cast<std::size_t>(x1) + 1U;
        std::size_t wordIdx = bitBegin >> 6U;
        const std::size_t lastWordIdx = (bitEnd - 1U) >> 6U;
        for (; wordIdx <= lastWordIdx; ++wordIdx) {
          std::uint64_t word = bndMask[wordIdx];
          if (word == 0ULL) continue;
          const std::size_t wordBitBase = wordIdx << 6U;
          if (wordBitBase < bitBegin) {
            word &= (~std::uint64_t{0}) << (bitBegin - wordBitBase);
          }
          if (wordBitBase + 64U > bitEnd) {
            const unsigned keep = static_cast<unsigned>(bitEnd - wordBitBase);
            word &= (std::uint64_t{1} << keep) - 1ULL;
          }
          while (word != 0ULL) {
            const unsigned bit = countTrailingZeros64(word);
            word &= word - 1ULL;
            const int x = static_cast<int>((wordBitBase + bit) - rowBase);
            const double vx = collision_.aabbMin.x + (static_cast<double>(x) + 0.5) * res;
            const double dx = std::max(0.0, std::abs(cyl.x - vx) - halfRes);
            const double distSq = dx * dx + dySq;
            if (distSq < minDistSq) {
              minDistSq = distSq;
              if (minDistSq <= 0.0) return true;
            }
          }
        }
        return true;
      };

      const int yMid = std::clamp(cylY, y0, y1);
      scanRow(yMid);
      if (minDistSq <= 0.0) return 0.0;
      bool upActive = true;
      bool downActive = true;
      for (int offset = 1; upActive || downActive; ++offset) {
        if (upActive) {
          const int yUp = yMid + offset;
          if (yUp > y1 || !scanRow(yUp)) {
            upActive = false;
          } else if (minDistSq <= 0.0) {
            return 0.0;
          }
        }
        if (downActive) {
          const int yDown = yMid - offset;
          if (yDown < y0 || !scanRow(yDown)) {
            downActive = false;
          } else if (minDistSq <= 0.0) {
            return 0.0;
          }
        }
      }
    }
    if (cylinderOffset_ == 0.0) break;
  }
  return std::sqrt(minDistSq);
}

int Grid::measuredClearanceHits(
    const Vec3 &center, double yaw, double clearanceM,
    std::array<ClearanceSample, 4> &hits) const noexcept {
  const bool hasMeasured =
      collision_.measuredOccupiedStorage &&
      collision_.measuredOccupiedStorage->size() == (collision_.cellCount() + 7U) / 8U;
  const bool hasNoGo = no_go_regions_ && !no_go_regions_->empty();
  if (!valid() || (!checkObstacle_ && !hasNoGo) || body_ || cylinderRadius_ <= 0.0 ||
      !std::isfinite(clearanceM) || clearanceM <= 0.0 ||
      (!hasMeasured && !hasNoGo) ||
      !std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z) ||
      !std::isfinite(yaw)) {
    return 0;
  }
  if (!bodyHeadings_.empty()) yaw = bodyHeadings_.back();

  const double c = gridFromPlanningCos_;
  const double s = gridFromPlanningSin_;
  const Vec3 gridCenter{
      collision_.gridFromPlanningTranslation.x + c * center.x - s * center.y,
      collision_.gridFromPlanningTranslation.y + s * center.x + c * center.y,
      collision_.gridFromPlanningTranslation.z + center.z,
  };
  const double gridYaw = yaw + collision_.gridFromPlanningYaw;
  const double ox = cylinderOffset_ * std::cos(gridYaw);
  const double oy = cylinderOffset_ * std::sin(gridYaw);

  const double res = collision_.resolution;
  const double halfRes = 0.5 * res;
  const double searchR = cylinderRadius_ + clearanceM;
  const double searchRSq = searchR * searchR;
  const std::size_t strideX = static_cast<std::size_t>(collision_.sizeX);

  struct OctantHit {
    double distSq{std::numeric_limits<double>::infinity()};
    double rx{0.0};
    double ry{0.0};
  };

  int count = 0;
  for (const double sign : {1.0, -1.0}) {
    const Vec3 cyl{gridCenter.x + sign * ox, gridCenter.y + sign * oy, gridCenter.z};
    std::array<OctantHit, 8> octants{};
    bool insideOccupied = false;

    if (hasMeasured && checkObstacle_ && occupiedGridState(cyl) >= 0) {
      const GridAxis axisX(collision_.aabbMin.x, res);
      const GridAxis axisY(collision_.aabbMin.y, res);
      const GridAxis axisZ(collision_.aabbMin.z, res);

      const int x0 = std::max<int>(0, static_cast<int>(axisX.index(cyl.x - searchR)));
      const int x1 = std::min<int>(collision_.sizeX - 1,
                                   static_cast<int>(axisX.index(cyl.x + searchR)));
      const int y0 = std::max<int>(0, static_cast<int>(axisY.index(cyl.y - searchR)));
      const int y1 = std::min<int>(collision_.sizeY - 1,
                                   static_cast<int>(axisY.index(cyl.y + searchR)));
      const int z0 = std::max<int>(
          0, static_cast<int>(axisZ.index(cyl.z - clearanceBelow_ - halfRes)));
      const int z1 = std::min<int>(
          collision_.sizeZ - 1, static_cast<int>(axisZ.index(cyl.z + clearanceAbove_ + halfRes)));

      if (x0 <= x1 && y0 <= y1 && z0 <= z1) {
        const auto &band = measuredBand2D(z0, z1);
        const std::uint64_t *fullMask = band.bits.data();
        const std::uint64_t *bndMask = band.boundary.data();
        const int cylX = static_cast<int>(axisX.index(cyl.x));
        const int cylY = static_cast<int>(axisY.index(cyl.y));

        // Check the 3x3 neighborhood of cyl in the full band first: catches
        // cylinder centers inside solid blobs and exact face contacts in O(1).
        const int cx0 = std::max(x0, cylX - 1);
        const int cx1 = std::min(x1, cylX + 1);
        const int cy0 = std::max(y0, cylY - 1);
        const int cy1 = std::min(y1, cylY + 1);
        for (int y = cy0; y <= cy1 && !insideOccupied; ++y) {
          const double vy = collision_.aabbMin.y + (static_cast<double>(y) + 0.5) * res;
          const double cy = std::clamp(cyl.y, vy - halfRes, vy + halfRes);
          const double ry = cyl.y - cy;
          const double rySq = ry * ry;
          if (rySq >= searchRSq) continue;
          const std::size_t rowBase = static_cast<std::size_t>(y) * strideX;
          for (int x = cx0; x <= cx1; ++x) {
            const std::size_t bitIdx = rowBase + static_cast<std::size_t>(x);
            if ((fullMask[bitIdx >> 6U] & (std::uint64_t{1} << (bitIdx & 63U))) == 0ULL) continue;
            const double vx = collision_.aabbMin.x + (static_cast<double>(x) + 0.5) * res;
            const double cx = std::clamp(cyl.x, vx - halfRes, vx + halfRes);
            const double rx = cyl.x - cx;
            const double distSq = rx * rx + rySq;
            if (distSq <= 1e-12) {
              insideOccupied = true;
              break;
            }
            if (distSq < searchRSq) {
              const int oct = (ry < 0.0 ? 4 : 0) | (rx < 0.0 ? 2 : 0) |
                              (std::abs(ry) > std::abs(rx) ? 1 : 0);
              if (distSq < octants[static_cast<std::size_t>(oct)].distSq) {
                octants[static_cast<std::size_t>(oct)] = {distSq, rx, ry};
              }
            }
          }
        }

        // Interior occupied cells outside the 3x3 neighborhood cannot become best1
        // or best2 (even with no-go overrides), so scanning the 8-connected
        // boundary bitmask preserves bit-exact clearance hits.
        for (int y = y0; y <= y1 && !insideOccupied; ++y) {
          const double vy = collision_.aabbMin.y + (static_cast<double>(y) + 0.5) * res;
          const double cy = std::clamp(cyl.y, vy - halfRes, vy + halfRes);
          const double ry = cyl.y - cy;
          const double rySq = ry * ry;
          if (rySq >= searchRSq) continue;
          const std::size_t rowBase = static_cast<std::size_t>(y) * strideX;
          const std::size_t bitBegin = rowBase + static_cast<std::size_t>(x0);
          const std::size_t bitEnd = rowBase + static_cast<std::size_t>(x1) + 1U;
          std::size_t wordIdx = bitBegin >> 6U;
          const std::size_t lastWordIdx = (bitEnd - 1U) >> 6U;
          for (; wordIdx <= lastWordIdx && !insideOccupied; ++wordIdx) {
            std::uint64_t word = bndMask[wordIdx];
            if (word == 0ULL) continue;
            const std::size_t wordBitBase = wordIdx << 6U;
            if (wordBitBase < bitBegin) {
              word &= (~std::uint64_t{0}) << (bitBegin - wordBitBase);
            }
            if (wordBitBase + 64U > bitEnd) {
              const unsigned keep = static_cast<unsigned>(bitEnd - wordBitBase);
              word &= (std::uint64_t{1} << keep) - 1ULL;
            }
            while (word != 0ULL) {
              const unsigned bit = countTrailingZeros64(word);
              word &= word - 1ULL;
              const int x = static_cast<int>((wordBitBase + bit) - rowBase);
              const double vx = collision_.aabbMin.x + (static_cast<double>(x) + 0.5) * res;
              const double cx = std::clamp(cyl.x, vx - halfRes, vx + halfRes);
              const double rx = cyl.x - cx;
              const double distSq = rx * rx + rySq;
              if (distSq <= 1e-12) {
                // Cylinder center is inside a measured obstacle; avoid interior voxel chatter.
                insideOccupied = true;
                break;
              }
              if (distSq < searchRSq) {
                const int oct = (ry < 0.0 ? 4 : 0) | (rx < 0.0 ? 2 : 0) |
                                (std::abs(ry) > std::abs(rx) ? 1 : 0);
                if (distSq < octants[static_cast<std::size_t>(oct)].distSq) {
                  octants[static_cast<std::size_t>(oct)] = {distSq, rx, ry};
                }
              }
            }
          }
        }
      }
    }

    if (hasNoGo && !insideOccupied) {
      for (const auto &region : *no_go_regions_) {
        if (cyl.z + clearanceAbove_ < region.min[2] ||
            cyl.z - clearanceBelow_ > region.max[2]) {
          continue;
        }
        const double cx = std::clamp(cyl.x, region.min[0], region.max[0]);
        const double cy = std::clamp(cyl.y, region.min[1], region.max[1]);
        const double rx = cyl.x - cx;
        const double ry = cyl.y - cy;
        const double distSq = rx * rx + ry * ry;
        if (distSq <= 1e-12) {
          insideOccupied = true;
          break;
        }
        if (distSq < searchRSq) {
          const int oct = (ry < 0.0 ? 4 : 0) | (rx < 0.0 ? 2 : 0) |
                          (std::abs(ry) > std::abs(rx) ? 1 : 0);
          if (distSq < octants[static_cast<std::size_t>(oct)].distSq) {
            octants[static_cast<std::size_t>(oct)] = {distSq, rx, ry};
          }
        }
      }
    }
    if (insideOccupied) {
      if (cylinderOffset_ == 0.0) break;
      continue;
    }

    int best1 = -1;
    double best1Sq = std::numeric_limits<double>::infinity();
    for (int k = 0; k < 8; ++k) {
      if (octants[static_cast<std::size_t>(k)].distSq < best1Sq) {
        best1Sq = octants[static_cast<std::size_t>(k)].distSq;
        best1 = k;
      }
    }
    if (best1 >= 0) {
      const auto &h1 = octants[static_cast<std::size_t>(best1)];
      const double d1 = std::sqrt(h1.distSq);
      const double ngx1 = h1.rx / d1;
      const double ngy1 = h1.ry / d1;
      hits[static_cast<std::size_t>(count++)] = {
          d1 - cylinderRadius_, c * ngx1 + s * ngy1, -s * ngx1 + c * ngy1};

      // Also include the closest orthogonal/opposing obstacle so narrow
      // corridors stay C1-smooth and centered instead of chattering.
      int best2 = -1;
      double best2Sq = std::numeric_limits<double>::infinity();
      for (int k = 0; k < 8; ++k) {
        if (k == best1) continue;
        const auto &hk = octants[static_cast<std::size_t>(k)];
        if (!std::isfinite(hk.distSq) || hk.distSq >= best2Sq) continue;
        if (hk.rx * ngx1 + hk.ry * ngy1 <= 1e-6) {
          best2Sq = hk.distSq;
          best2 = k;
        }
      }
      if (best2 >= 0) {
        const auto &h2 = octants[static_cast<std::size_t>(best2)];
        const double d2 = std::sqrt(h2.distSq);
        const double ngx2 = h2.rx / d2;
        const double ngy2 = h2.ry / d2;
        hits[static_cast<std::size_t>(count++)] = {
            d2 - cylinderRadius_, c * ngx2 + s * ngy2, -s * ngx2 + c * ngy2};
      }
    }

    if (cylinderOffset_ == 0.0) break;
  }
  return count;
}

std::optional<Grid::ClearanceDeparture> Grid::beginClearanceDeparture(
    const Vec3 &position, double yaw, double startAheadS,
    bool checkPredictions, std::optional<double> previewYaw) const noexcept {
  if (!allowBoundaryDeparture_ || body_ || !valid() || !checkObstacle_ ||
      cylinderRadius_ <= 0.0) {
    return std::nullopt;
  }
  if (!bodyHeadings_.empty()) yaw = bodyHeadings_.back();
  if (noGoPose(position, yaw)) return std::nullopt;
  if (checkPredictions &&
      timedPredictionIntersects(position, yaw, position, yaw, startAheadS, startAheadS)) {
    return std::nullopt;
  }
  const double d0 = measuredCylinderClearance(position, yaw);
  // Require raw measured evidence within inflation range so unmeasured or
  // synthetic inflated obstacles are never excused as a clearance buffer.
  if (!std::isfinite(d0) || d0 < 0.0 || d0 > cylinderRadius_ + collision_.resolution) {
    return std::nullopt;
  }
  const double floorM = std::max(0.5 * cylinderRadius_, collision_.resolution);
  if (d0 < floorM) return std::nullopt;

  ClearanceDeparture departure;
  departure.origin = position;
  departure.currentYaw = yaw;
  departure.minClearanceM = std::max(floorM, d0 - collision_.resolution);
  departure.maxDistanceM = std::max(0.5, 1.5 * cylinderRadius_ + cylinderOffset_);
  departure.previewYaw = previewYaw;
  departure.started = true;
  departure.active = true;

  // Match ClosedLoopController's configured alignment gate: if the preview
  // exceeds it, translation freezes while turning in place to release yaw.
  if (bodyHeadings_.empty() && previewYaw && std::isfinite(*previewYaw)) {
    const double yawError = normalizeAngle(*previewYaw - yaw);
    if (std::abs(yawError) > headingAlignThresholdRad_) {
      const double releaseYaw =
          normalizeAngle(*previewYaw - std::copysign(headingAlignThresholdRad_, yawError));
      if (!clearanceDepartureStep(departure, position, yaw, position, releaseYaw,
                                  startAheadS, startAheadS, checkPredictions)) {
        return std::nullopt;
      }
    }
  }
  return departure;
}

bool Grid::clearanceDepartureStep(
    ClearanceDeparture &departure, const Vec3 &start, double startYaw,
    const Vec3 &end, double endYaw, double startAheadS, double endAheadS,
    bool checkPredictions) const noexcept {
  static_cast<void>(startYaw);
  if (!departure.active || !valid() || body_) return false;
  if (distance2D(departure.origin, end) > departure.maxDistanceM) return false;
  if (std::abs(end.z - departure.origin.z) > std::max(0.15, collision_.resolution)) return false;

  // A holonomic quadruped cannot teleport yaw when rest-to-moving velocity crosses
  // 0.03 m/s; track physically rate-limited body yaw matching ClosedLoopController.
  // Zero dt checks an in-place turn.
  const double dt = std::max(0.0, endAheadS - startAheadS);
  const double targetYaw = bodyHeadings_.empty() ? endYaw : bodyHeadings_.back();
  const double yawFrom = departure.currentYaw;
  const double yawError = normalizeAngle(targetYaw - yawFrom);
  const double maxTurn = maxDepartureYawRateRadS_ * dt;
  const double yawDelta =
      (dt > 0.0 && std::abs(yawError) > maxTurn) ? std::copysign(maxTurn, yawError) : yawError;
  const double yawTo = normalizeAngle(yawFrom + yawDelta);

  if (noGoSweep(start, yawFrom, end, yawTo)) return false;
  if (checkPredictions &&
      timedPredictionIntersects(start, yawFrom, end, yawTo, startAheadS, endAheadS)) {
    return false;
  }
  const double stepTravel =
      std::hypot(end.x - start.x, end.y - start.y) + cylinderOffset_ * std::abs(yawDelta);
  const int samples = std::max(
      1, static_cast<int>(std::ceil(stepTravel / (0.5 * collision_.resolution))));
  const double halfStepPad = 0.5 * stepTravel / static_cast<double>(samples);
  const double requiredClearance = departure.minClearanceM + halfStepPad;
  for (int i = 0; i < samples; ++i) {
    const double t = (static_cast<double>(i) + 0.5) / static_cast<double>(samples);
    const Vec3 samplePos{
        start.x + t * (end.x - start.x),
        start.y + t * (end.y - start.y),
        start.z + t * (end.z - start.z),
    };
    const double sampleYaw = yawFrom + t * yawDelta;
    const double clearance = measuredCylinderClearance(samplePos, sampleYaw);
    if (clearance < requiredClearance) return false;
  }
  departure.currentYaw = yawTo;
  return true;
}

int Grid::applyClearanceDeparture(
    int state, ClearanceDeparture &departure,
    const Vec3 &start, double startYaw, const Vec3 &end, double endYaw,
    double startAheadS, double endAheadS, bool checkPredictions) const noexcept {
  const bool allowStart = departure.canStart;
  departure.canStart = false;
  if (state == 0) {
    departure.active = false;
    if (departure.started) {
      if (cylinderOffset_ <= 0.0 ||
          distance2D(departure.origin, end) > departure.maxDistanceM) {
        departure.started = false;
      } else {
        // Keep rate-limited body yaw advancing across a twin-cylinder straddle gap
        // between the front cylinder clearing a narrow corner and the rear passing it.
        const double dt = std::max(0.0, endAheadS - startAheadS);
        const double targetYaw = bodyHeadings_.empty() ? endYaw : bodyHeadings_.back();
        const double yawError = normalizeAngle(targetYaw - departure.currentYaw);
        const double maxTurn = maxDepartureYawRateRadS_ * dt;
        const double yawDelta =
            (dt > 0.0 && std::abs(yawError) > maxTurn)
                ? std::copysign(maxTurn, yawError)
                : yawError;
        departure.currentYaw = normalizeAngle(departure.currentYaw + yawDelta);
      }
    }
    return 0;
  }
  if (state < 0) return state;
  if (allowStart && !departure.started) {
    if (auto started = beginClearanceDeparture(
            start, startYaw, startAheadS, checkPredictions, departure.previewYaw)) {
      departure = *started;
    }
  } else if (!departure.active && departure.started &&
             allowBoundaryDeparture_ && !body_ && valid() && checkObstacle_ &&
             (allowStart || cylinderOffset_ > 0.0)) {
    departure.active = true;
  }
  if (departure.active &&
      clearanceDepartureStep(departure, start, startYaw, end, endYaw,
                             startAheadS, endAheadS, checkPredictions)) {
    return 0;
  }
  departure.active = false;
  return state;
}

Grid Grid::sourceBodyGrid() const {
  Grid result = *this;
  auto body = std::make_shared<lingtu::nav::collision::Body>(*body_);
  body->margin_m = 0;
  body->horizontal_margin_m = 0;
  result.bodySweepRadius_ = lingtu::nav::collision::sweepRadius(*body);
  result.body_ = std::move(body);
  return result;
}

Grid Grid::excludingCells(const std::vector<std::size_t> &cells) const {
  Grid result = *this;
  result.excludedCells_.insert(result.excludedCells_.end(), cells.begin(), cells.end());
  std::sort(result.excludedCells_.begin(), result.excludedCells_.end());
  result.excludedCells_.erase(
      std::unique(result.excludedCells_.begin(), result.excludedCells_.end()),
      result.excludedCells_.end());
  for (auto &band : result.measuredBandCache_) {
    band.z0 = -1;
    band.z1 = -1;
  }
  return result;
}

bool Grid::boundaryDepartureFree(const Pose &start, const Vec3 &end) const noexcept {
  if (noGoSweep(start.position, start.yaw, end, start.yaw)) return false;
  if (body_) {
    if (!valid() || std::abs(start.position.z - end.z) > 1e-6 ||
        distance2D(start.position, end) > 0.5 ||
        bodyPredictionIntersects(start.position, start.yaw, end, start.yaw,
                                  0, 0, false, true) ||
        bodyPoseOccupancy(end, start.yaw) != 0) return false;
    const int startState = bodyPoseOccupancy(start.position, start.yaw);
    if (startState < 0) return false;
    if (startState == 0)
      return bodySweepOccupancy(start.position, start.yaw, end, start.yaw) == 0;

    // A recovery may leave its clearance buffer, but the source primitives
    // must remain clear along the entire exit, including continuous coverage.
    const Grid source = sourceBodyGrid();
    if (source.bodySweepOccupancy(start.position, start.yaw, end, start.yaw) != 0)
      return false;

    // Match midpoint sweep coverage so its sampling allowance cannot create a new start cell.
    std::vector<std::size_t> initialCells;
    const double padding = .5 * std::min(bodySweepSpacingM, .25 * resolution());
    if (bodyPoseOccupancy(start.position, start.yaw, padding, &initialCells) < 0) return false;
    // Only this candidate view excludes the already-overlapping buffer cells.
    // New obstacles retain full clearance; measured evidence is never changed.
    const Grid departure = excludingCells(initialCells);
    return departure.bodySweepOccupancy(start.position, start.yaw, end, start.yaw) == 0;
  }
  // The static padding exception never permits entering a moving object's
  // swept volume, even when that volume also covers the initial footprint.
  if (predictionIntersects(start.position, start.yaw, end, start.yaw)) return false;
  if (!valid() || !std::isfinite(start.yaw) ||
      std::abs(start.position.z - end.z) > 1e-6 ||
      distance2D(start.position, end) > 0.5 ||
      inflatedOccupancy(end, start.yaw) != 0) return false;
  const double c = gridFromPlanningCos_;
  const double s = gridFromPlanningSin_;
  const auto toGrid = [&](const Vec3 &p, double sign) {
    const double x = p.x + sign * cylinderOffset_ * std::cos(start.yaw);
    const double y = p.y + sign * cylinderOffset_ * std::sin(start.yaw);
    return Vec3{collision_.gridFromPlanningTranslation.x + c * x - s * y,
                collision_.gridFromPlanningTranslation.y + s * x + c * y,
                collision_.gridFromPlanningTranslation.z + p.z};
  };
  for (double sign : {-1.0, 1.0})
    if (occupiedGridSegment(toGrid(start.position, sign), toGrid(end, sign), true) != 0)
      return false;
  return true;
}

int Grid::occupiedGridSegment(const Vec3 &start, const Vec3 &end,
                              bool leaveInitialCell) const noexcept {
  const int startState = occupiedGridState(start);
  const int endState = occupiedGridState(end);
  if (startState < 0 || endState < 0) return -1;
  if ((!leaveInitialCell && startState != 0) || endState != 0) return 1;

  const double resolution = collision_.resolution;
  const std::array<GridAxis, 3> axes{{{collision_.aabbMin.x, resolution},
                                     {collision_.aabbMin.y, resolution},
                                     {collision_.aabbMin.z, resolution}}};
  const std::array<double, 3> from{axes[0].coordinate(start.x), axes[1].coordinate(start.y),
                                  axes[2].coordinate(start.z)};
  const std::array<double, 3> to{axes[0].coordinate(end.x), axes[1].coordinate(end.y),
                                axes[2].coordinate(end.z)};
  std::array<std::int64_t, 3> cell{}, target{};
  std::array<int, 3> step{};
  std::array<double, 3> next{}, delta{};
  for (std::size_t axis = 0; axis < 3; ++axis) {
    cell[axis] = static_cast<std::int64_t>(std::floor(from[axis])) - axes[axis].base;
    target[axis] = static_cast<std::int64_t>(std::floor(to[axis])) - axes[axis].base;
    next[axis] = std::numeric_limits<double>::infinity();
    if (cell[axis] == target[axis]) continue;
    const double direction = to[axis] - from[axis];
    step[axis] = direction > 0.0 ? 1 : -1;
    delta[axis] = 1.0 / std::abs(direction);
    const double boundary = std::floor(from[axis]) + (step[axis] > 0 ? 1.0 : 0.0);
    next[axis] = (boundary - from[axis]) / direction;
  }

  while (cell != target) {
    const double crossing = std::min({next[0], next[1], next[2]});
    const double tolerance = 4.0 * std::numeric_limits<double>::epsilon() *
                             std::max(1.0, std::abs(crossing));
    const std::array<bool, 3> crosses{next[0] - crossing <= tolerance,
                                     next[1] - crossing <= tolerance,
                                     next[2] - crossing <= tolerance};
    // Floor assigns the boundary point to positive-axis cells before negative-axis exits.
    for (const int direction : {1, -1}) {
      bool moved = false;
      for (std::size_t axis = 0; axis < 3; ++axis) {
        if (!crosses[axis] || step[axis] != direction) continue;
        cell[axis] += step[axis];
        next[axis] = cell[axis] == target[axis]
                         ? std::numeric_limits<double>::infinity()
                         : next[axis] + delta[axis];
        moved = true;
      }
      if (!moved) continue;
      const std::size_t linear =
          (static_cast<std::size_t>(cell[2]) * static_cast<std::size_t>(collision_.sizeY) +
           static_cast<std::size_t>(cell[1])) * static_cast<std::size_t>(collision_.sizeX) +
          static_cast<std::size_t>(cell[0]);
      if (collision_.occupiedLinear(linear)) return 1;
    }
  }
  return 0;
}

}  // namespace nav_kernel::local::scan
