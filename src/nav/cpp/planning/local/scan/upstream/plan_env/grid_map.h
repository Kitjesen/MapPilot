#pragma once

#include <Eigen/Eigen>
#include <array>
#include <memory>
#include <optional>

extern "C" {
struct LtScanGridHandle;
}

namespace nav_kernel::local::scan {
class Grid;
}

namespace nav_kernel::local::scan::upstream {

class GridMap {
 public:
  using Ptr = std::shared_ptr<GridMap>;

  struct ClearanceDeparture {
    double originX{0.0};
    double originY{0.0};
    double originZ{0.0};
    double currentYaw{0.0};
    double minClearanceM{0.0};
    double maxDistanceM{0.0};
    std::optional<double> previewYaw{};
    bool canStart{false};
    bool started{false};
    bool active{false};
  };

  struct ClearanceSample {
    double distanceM{0.0};
    double normalX{0.0};
    double normalY{0.0};
  };

  GridMap() = default;
  explicit GridMap(const Grid &grid) noexcept;

  void setGrid(const Grid *grid) noexcept;
  [[nodiscard]] const LtScanGridHandle *rustGridHandle() const noexcept;

  [[nodiscard]] double getResolution() const noexcept;
  [[nodiscard]] bool hasFixedBodyHeading() const noexcept;
  [[nodiscard]] int getMeasuredClearanceHits(
      const Eigen::Vector3d &position, double yaw, double clearanceM,
      std::array<ClearanceSample, 4> &hits) const noexcept;
  [[nodiscard]] int getInflateOccupancy(const Eigen::Vector3d &position,
                                        double yaw) const noexcept;
  [[nodiscard]] int getInflateOccupancySegment(const Eigen::Vector3d &start, double startYaw,
                                               const Eigen::Vector3d &end, double endYaw) const noexcept;
  [[nodiscard]] int getTrajectoryOccupancy(const Eigen::Vector3d &start,
      const Eigen::Vector3d &velocity, const Eigen::Vector3d &end,
      const Eigen::Vector3d &endVelocity, double startTime, double endTime,
      std::optional<double> *previousHeading = nullptr,
      ClearanceDeparture *departure = nullptr) const noexcept;
  [[nodiscard]] int getTimedTrajectoryOccupancy(const Eigen::Vector3d &start,
      const Eigen::Vector3d &velocity, const Eigen::Vector3d &end,
      const Eigen::Vector3d &endVelocity, double startTime, double endTime,
      std::optional<double> *previousHeading = nullptr,
      ClearanceDeparture *departure = nullptr,
      bool checkPredictions = true) const noexcept;

 private:
  const Grid *grid_{nullptr};
};

}  // namespace nav_kernel::local::scan::upstream
