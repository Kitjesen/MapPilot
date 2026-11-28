#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "planning/local/planner.hpp"

extern "C" {
struct LtScanGridHandle;
}

namespace nav_kernel::local::scan {

// ROS-free Mapd adapter delegating all twin-cylinder and 3D Body/Terrain queries
// to `lingtu_nav_core` (`LtScanGridHandle`).
class Grid {
 public:
  Grid(const LocalPlannerParams &params, const LocalPlanRequest &input);
  // Updates per-tick dynamic fields in place when static map/body/policy match.
  [[nodiscard]] bool updateDynamicState(const LocalPlannerParams &params,
                                        const LocalPlanRequest &input);

  [[nodiscard]] const LtScanGridHandle *rustHandle() const noexcept { return rust_.ptr; }
  [[nodiscard]] bool valid() const noexcept;
  [[nodiscard]] bool allowBoundaryDeparture() const noexcept { return allowBoundaryDeparture_; }
  [[nodiscard]] const std::string &reason() const noexcept;
  [[nodiscard]] double resolution() const noexcept;
  [[nodiscard]] double robotYaw() const noexcept { return robotYaw_; }
  [[nodiscard]] bool hasFixedBodyHeading() const noexcept { return hasFixedBodyHeading_; }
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
  struct BsplineView {
    const double *controls{nullptr};
    std::int32_t rows{0};
    std::int32_t cols{0};
    std::int32_t degree{0};
    std::int32_t lastKnot{0};
    const double *knots{nullptr};
    std::int32_t knotsLen{0};
    double interval{0.0};
    double uniformStep{0.0};
    bool uniformKnots{false};
  };

  enum class BsplineHitKind : std::int32_t {
    Invalid = -1,
    Clear = 0,
    Static = 1,
    Dynamic = 2,
  };

  struct BsplineCheckResult {
    BsplineHitKind hitKind{BsplineHitKind::Invalid};
    double hitTimeS{0.0};
    bool hitStaticChecked{false};
  };

  [[nodiscard]] BsplineCheckResult checkBsplineTrajectory(
      const BsplineView &position, const BsplineView &velocity,
      double startTime, double endTime, double dt,
      double twoThirdsTime, bool checkTwoThirdsStop,
      bool checkPredictions, double dynamicEmergencyHorizonS,
      ClearanceDeparture *departure = nullptr) const noexcept;
  [[nodiscard]] bool bsplinePredictionIntersects(
      const BsplineView &position, const BsplineView &velocity,
      double startTime, double endTime, double dt) const noexcept;
  [[nodiscard]] std::size_t predictionCount() const noexcept { return predictionCount_; }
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
  struct RustHandle {
    LtScanGridHandle *ptr{nullptr};
    RustHandle() noexcept = default;
    ~RustHandle() noexcept;
    RustHandle(const RustHandle &other);
    RustHandle &operator=(const RustHandle &other);
    RustHandle(RustHandle &&other) noexcept : ptr(other.ptr) { other.ptr = nullptr; }
    RustHandle &operator=(RustHandle &&other) noexcept;
  };

  bool checkObstacle_{false};
  bool allowBoundaryDeparture_{true};
  bool hasFixedBodyHeading_{false};
  bool hasBody_{false};
  double configuredResolution_{0.0};
  double robotYaw_{0.0};
  Vec3 robotPosition_{};
  std::size_t predictionCount_{0};
  // Keeps caller-backed inflated/measured bitmaps alive for Rust handle queries.
  LocalCollisionMapView collision_{};
  RustHandle rust_{};
  std::string reason_{"collision_map_invalid"};
};

}  // namespace nav_kernel::local::scan
