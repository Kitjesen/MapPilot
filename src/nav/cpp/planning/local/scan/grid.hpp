#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "planning/local/planner.hpp"

namespace nav_kernel::local::scan {

// ROS-free Mapd adapter: inflated bits for twin cylinders, measured bits for Body.
class Grid {
 public:
  Grid(const LocalPlannerParams &params, const LocalPlanRequest &input);

  [[nodiscard]] bool valid() const noexcept;
  [[nodiscard]] bool allowBoundaryDeparture() const noexcept { return allowBoundaryDeparture_; }
  [[nodiscard]] const std::string &reason() const noexcept;
  [[nodiscard]] double resolution() const noexcept;
  [[nodiscard]] double robotYaw() const noexcept { return robotYaw_; }
  [[nodiscard]] bool hasFixedBodyHeading() const noexcept { return !bodyHeadings_.empty(); }
  [[nodiscard]] bool atRobotPosition(const Vec3 &point) const noexcept;
  struct ClearanceSample {
    double distanceM{0.0};  // Signed clearance outside cylinderRadius_.
    double normalX{0.0};    // Planning-frame unit outward normal.
    double normalY{0.0};
  };
  // Up to two opposing closest measured 3D obstacle hits per twin cylinder
  // within cylinderRadius_ + clearanceM (0..4 hits).
  [[nodiscard]] int measuredClearanceHits(
      const Vec3 &center, double yaw, double clearanceM,
      std::array<ClearanceSample, 4> &hits) const noexcept;
  [[nodiscard]] int occupiedCellCount() const noexcept;
  [[nodiscard]] int collisionPointCount() const noexcept;
  // SCAN's upstream twin-cylinder query; inflation belongs to Mapd.
  [[nodiscard]] int cylinderOccupancy(const Vec3 &center, double yaw) const noexcept;
  // Snapshot geometry at the request time, including aged dynamic positions.
  // Native motion checks use this separately from SCAN's cylinder query.
  [[nodiscard]] int inflatedOccupancy(const Vec3 &center, double yaw) const noexcept;
  [[nodiscard]] int segmentInflatedOccupancy(const Vec3 &start, double startYaw,
                                              const Vec3 &end, double endYaw) const noexcept;
  [[nodiscard]] bool obstacleFree(const Vec3 &center, double yaw) const noexcept;
  // Explicit conservative future sweep, used by the boundary-exit exception.
  [[nodiscard]] bool predictionIntersects(const Vec3 &start, double startYaw,
                                          const Vec3 &end, double endYaw) const noexcept;
  // Static clearance-buffer departure for twin-cylinder trajectories when raw
  // measured 3D evidence proves physical separation from obstacles.
  struct ClearanceDeparture {
    Vec3 origin{};
    double currentYaw{0.0};
    double minClearanceM{0.0};
    double maxDistanceM{0.0};
    std::optional<double> previewYaw{};
    bool canStart{false};
    bool started{false};
    bool active{false};
  };

  [[nodiscard]] int trajectoryOccupancy(const Vec3 &start, const Vec3 &velocity,
                                         const Vec3 &end, const Vec3 &endVelocity,
                                         double startAheadS, double endAheadS,
                                         bool checkPredictions = true,
                                         std::optional<double> *previousHeading = nullptr,
                                         ClearanceDeparture *departure = nullptr) const noexcept;
  [[nodiscard]] bool trajectoryPredictionIntersects(
      const Vec3 &start, const Vec3 &velocity,
      const Vec3 &end, const Vec3 &endVelocity,
      double startAheadS, double endAheadS,
      std::optional<double> *previousHeading = nullptr) const noexcept;
  [[nodiscard]] std::optional<ClearanceDeparture> beginClearanceDeparture(
      const Vec3 &position, double yaw, double startAheadS = 0.0,
      bool checkPredictions = true,
      std::optional<double> previewYaw = std::nullopt) const noexcept;
  [[nodiscard]] bool clearanceDepartureStep(
      ClearanceDeparture &departure, const Vec3 &start, double startYaw,
      const Vec3 &end, double endYaw, double startAheadS, double endAheadS,
      bool checkPredictions = true) const noexcept;
  [[nodiscard]] int applyClearanceDeparture(
      int state, ClearanceDeparture &departure,
      const Vec3 &start, double startYaw, const Vec3 &end, double endYaw,
      double startAheadS, double endAheadS, bool checkPredictions = true) const noexcept;
  [[nodiscard]] std::size_t predictionCount() const noexcept { return predictions_.size(); }
  // A straight, fixed-heading exit may leave its initially occupied boundary
  // cell, but must end free and cannot enter any other occupied cell.
  [[nodiscard]] bool boundaryDepartureFree(const Pose &start, const Vec3 &end) const noexcept;
  [[nodiscard]] int brakingOccupancy(const Pose &body, const Twist &command,
                                    double reactionS, double linearDeceleration,
                                    double yawDeceleration) const noexcept;
  [[nodiscard]] double brakingScale(const Pose &body, const Twist &command,
                                    double reactionS, double linearDeceleration,
                                    double yawDeceleration) const noexcept;

 private:
  [[nodiscard]] bool noGoPose(const Vec3 &center, double yaw, double padding = 0.0) const noexcept;
  [[nodiscard]] bool noGoSweep(const Vec3 &start, double startYaw,
                                const Vec3 &end, double endYaw) const noexcept;
  [[nodiscard]] int occupiedState(const Vec3 &planningPoint) const noexcept;
  [[nodiscard]] int measuredSegmentOccupancy(const Vec3 &start, double startYaw,
                                              const Vec3 &end, double endYaw,
                                              bool useBodyHeading = true) const noexcept;
  [[nodiscard]] bool timedPredictionIntersects(const Vec3 &start, double startYaw,
                                               const Vec3 &end, double endYaw,
                                               double startAheadS, double endAheadS,
                                               bool useBodyHeading = true) const noexcept;
  [[nodiscard]] bool bodyPredictionIntersects(const Vec3 &start, double startYaw,
                                              const Vec3 &end, double endYaw,
                                              double startAheadS, double endAheadS,
                                              bool useBodyHeading,
                                              bool futureSweep = false) const noexcept;
  struct MeasuredBand2D {
    int z0{-1};
    int z1{-1};
    std::vector<std::uint64_t> bits;
    // 8-connected boundary (occupied cells missing at least one 8-neighbor, OOB = 0).
    std::vector<std::uint64_t> boundary;
  };
  using PartSurfaceCache = std::vector<std::optional<lingtu::nav::collision::TerrainSurface>>;

  [[nodiscard]] const MeasuredBand2D &measuredBand2D(int z0, int z1) const noexcept;
  [[nodiscard]] int occupiedGridState(const Vec3 &point) const noexcept;
  [[nodiscard]] double measuredCylinderClearance(const Vec3 &center, double yaw) const noexcept;
  [[nodiscard]] int bodyPoseOccupancy(const Vec3 &center, double yaw,
                                     double extraMargin = 0.0,
                                     std::vector<std::size_t> *occupiedCells = nullptr,
                                     PartSurfaceCache *partSurfaceCache = nullptr) const noexcept;
  [[nodiscard]] int bodySweepOccupancy(const Vec3 &start, double startYaw,
                                      const Vec3 &end, double endYaw) const noexcept;
  [[nodiscard]] int brakingOccupancyCached(const Pose &body, const Twist &command,
                                           double reactionS, double linearDeceleration,
                                           double yawDeceleration,
                                           PartSurfaceCache *partSurfaceCache) const noexcept;
  [[nodiscard]] Grid sourceBodyGrid() const;
  [[nodiscard]] Grid excludingCells(const std::vector<std::size_t> &cells) const;
  [[nodiscard]] int occupiedGridSegment(const Vec3 &start, const Vec3 &end,
                                         bool leaveInitialCell = false) const noexcept;

  bool checkObstacle_{false};
  bool allowBoundaryDeparture_{true};
  double configuredResolution_{0.0};
  double cylinderOffset_{0.0};
  double cylinderRadius_{0.0}, clearanceBelow_{0.0}, clearanceAbove_{0.0};
  double headingAlignThresholdRad_{0.8};
  double maxDepartureYawRateRadS_{1.0};
  std::vector<double> bodyHeadings_{};
  double headingSweepPadding_{0.0};
  double robotYaw_{0.0};
  Vec3 robotPosition_{};
  double predictionAgeS_{0.0}, predictionHorizonS_{1.0};
  LocalCollisionMapView collision_{};
  double gridFromPlanningCos_{1.0};
  double gridFromPlanningSin_{0.0};
  std::shared_ptr<const lingtu::nav::collision::Body> body_{};
  double bodySweepRadius_{0.0};
  std::shared_ptr<const std::vector<lingtu::maps::NoGoRegion>> no_go_regions_;
  std::vector<PredictedObstacle> predictions_;
  std::vector<std::size_t> excludedCells_{};
  // Per-Grid single-threaded 2D OR-projected bitmask cache for [z0, z1] bands.
  mutable std::array<MeasuredBand2D, 4> measuredBandCache_{};
  mutable std::vector<std::uint64_t> measuredBandScratch_{};
  mutable std::size_t measuredBandNext_{0};
  std::string reason_{"collision_map_invalid"};
};

}  // namespace nav_kernel::local::scan
