#pragma once

#include <lingtu/settings.hpp>

// Ported from SCAN-Planner plan_manage/closed_loop_controller.cpp at
// commit 348e8a590a50a5a6bbab8d8c6dcfd171f009be26.
// ROS messages, timers and publishers are replaced by value inputs/outputs;
// Teleoperation may supply body heading independently of travel direction.
// SPDX-License-Identifier: Apache-2.0

#include <cstdint>
#include <optional>

#include <Eigen/Eigen>

#include "nav_kernel/types.hpp"
#include "planning/local/scan/upstream/bspline_opt/uniform_bspline.h"

extern "C" {
struct LtScanControllerHandle;
}

namespace nav_kernel::local::scan::upstream {

struct BsplineTrajectory {
  Eigen::MatrixXd positionPoints{};
  Eigen::VectorXd knots{};
  int order{3};
  std::int64_t trajectoryId{0};
  double startTimeS{0.0};
};

struct ClosedLoopControllerParams {
  double timeForward{::lingtu::settings::follower::parameters::scan_follower::time_forward_s};
  double headingErrorThreshold{::lingtu::settings::follower::parameters::scan_follower::heading_error_rad};
  double positionGain{::lingtu::settings::follower::parameters::scan_follower::position_gain};
  double yawGain{::lingtu::settings::follower::parameters::scan_follower::yaw_gain};
  double maxLinearSpeed{::lingtu::settings::limits::native_nav::follower::max_speed_mps};
  double maxVx{::lingtu::settings::limits::parameters::scan_follower::max_vx_mps};
  double maxVy{::lingtu::settings::limits::parameters::scan_follower::max_vy_mps};
  double maxYawRate{::lingtu::settings::limits::native_nav::follower::max_yaw_rate_rad_s};
  double finishDistance{::lingtu::settings::follower::parameters::scan_follower::finish_distance_m};
};

struct ClosedLoopControllerState {
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
  double yaw{0.0};
  double nowS{0.0};
  std::optional<double> desiredHeading{};
  std::optional<double> desiredYawRate{};
};

struct ClosedLoopControllerOutput {
  Twist command{};
  double yawError{0.0};
  double endDistance{0.0};
  double executionTimeS{0.0};
  double durationS{0.0};
  double positionErrorM{0.0};
  bool executionFrozen{false};
  bool finished{false};
};

class ClosedLoopController {
 public:
  ClosedLoopController();
  ~ClosedLoopController();
  ClosedLoopController(const ClosedLoopController &other);
  ClosedLoopController &operator=(const ClosedLoopController &other);
  ClosedLoopController(ClosedLoopController &&other) noexcept;
  ClosedLoopController &operator=(ClosedLoopController &&other) noexcept;

  bool setTrajectory(const BsplineTrajectory &trajectory, double nowS);
  ClosedLoopControllerOutput step(const ClosedLoopControllerState &state,
                                  const ClosedLoopControllerParams &params);
  void reset() noexcept;

  [[nodiscard]] bool hasTrajectory() const noexcept;
  [[nodiscard]] std::int64_t trajectoryId() const noexcept;

 private:
  LtScanControllerHandle *handle_{nullptr};
};

}  // namespace nav_kernel::local::scan::upstream
