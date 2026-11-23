#include "tracking/follower.hpp"

#include "planning/local/planner.hpp"
#include "planning/local/scan/upstream/plan_manage/closed_loop_controller.h"
#include "trajectory/spline.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <utility>

namespace nav_kernel {
namespace {

constexpr double kSpeedEpsilon = 1e-4;

}  // namespace

const char *followerAlgorithmName(FollowerAlgorithm algorithm) noexcept {
  switch (algorithm) {
    case FollowerAlgorithm::Spline:
      return "spline";
  }
  return "spline";
}

class Follower::Impl {
 public:
  FollowerOutput follow(const LocalPlan &plan, const FollowerState &input) {
    FollowerOutput output;
    const auto *spline = plan.spline();
    if (!plan.ready() || spline == nullptr ||
        !std::isfinite(input.currentTime) || !std::isfinite(input.vehicleYawRelative) ||
        !std::isfinite(input.vehicleRelative.x) || !std::isfinite(input.vehicleRelative.y) ||
        !std::isfinite(input.vehicleRelative.z) ||
        (input.desiredHeading && !std::isfinite(*input.desiredHeading)) ||
        (input.desiredYawRate && !std::isfinite(*input.desiredYawRate))) {
      stopLinear();
      output.awaitingTrajectory = (!plan.ready() || spline == nullptr);
      return output;
    }
    const SplineFollowerParams &scan = input.params.spline;
    const bool newTrajectory = !controller_.hasTrajectory() ||
                              controller_.trajectoryId() != spline->trajectoryId;
    const double speedLimit = spline->maxLinearSpeedMps > 0.0
                                  ? spline->maxLinearSpeedMps
                                  : std::hypot(scan.maxVx, scan.maxVy);
    const double controlTime = input.currentTime;

    if (newTrajectory) {
      local::scan::upstream::BsplineTrajectory trajectory;
      trajectory.positionPoints.resize(
          3, static_cast<Eigen::Index>(spline->controls.size()));
      for (std::size_t index = 0; index < spline->controls.size(); ++index) {
        trajectory.positionPoints(0, static_cast<Eigen::Index>(index)) =
            spline->controls[index].x;
        trajectory.positionPoints(1, static_cast<Eigen::Index>(index)) =
            spline->controls[index].y;
        trajectory.positionPoints(2, static_cast<Eigen::Index>(index)) =
            spline->controls[index].z;
      }
      trajectory.knots.resize(static_cast<Eigen::Index>(spline->knots.size()));
      for (std::size_t index = 0; index < spline->knots.size(); ++index) {
        trajectory.knots(static_cast<Eigen::Index>(index)) =
            spline->knots[index];
      }
      trajectory.order = spline->order;
      trajectory.trajectoryId = spline->trajectoryId;
      trajectory.startTimeS = controlTime;
      if (!controller_.setTrajectory(trajectory, controlTime)) {
        stopLinear();
        return output;
      }
    }

    local::scan::upstream::ClosedLoopControllerState state;
    state.position = {input.vehicleRelative.x, input.vehicleRelative.y,
                      input.vehicleRelative.z};
    state.yaw = input.vehicleYawRelative;
    state.nowS = controlTime;
    state.desiredHeading = input.desiredHeading;
    state.desiredYawRate = input.desiredYawRate;

    local::scan::upstream::ClosedLoopControllerParams params;
    params.timeForward = scan.timeForward;
    params.headingErrorThreshold = scan.headingErrorThreshold;
    params.positionGain = scan.positionGain;
    params.yawGain = scan.yawGain;
    params.maxLinearSpeed = speedLimit;
    params.maxVx = scan.maxVx;
    params.maxVy = scan.maxVy;
    params.maxYawRate = scan.maxYawRateRadS;
    params.finishDistance = scan.finishDistance;

    const local::scan::upstream::ClosedLoopControllerOutput controlled =
        controller_.step(state, params);
    output.cmd = controlled.command;
    output.directionError = controlled.yawError;
    output.endDistance = controlled.endDistance;
    output.executionFrozen = controlled.executionFrozen;
    output.finished = controlled.finished;
    output.awaitingTrajectory = false;
    if (input.safetyStop >= 1) {
      output.cmd.vx = 0.0;
      output.cmd.vy = 0.0;
      output.executionFrozen = true;
      if (input.safetyStop >= 2) output.cmd.wz = 0.0;
    }
    output.tracking = {controller_.hasTrajectory(), spline->trajectoryId,
                       controlled.executionTimeS, controlled.durationS,
                       controlled.positionErrorM, controlled.yawError,
                       controlled.endDistance, output.executionFrozen,
                       output.finished, speedLimit, input.currentTime};
    lastCommand_ = output.cmd;
    tracking_ = output.tracking;
    output.canAccelerate =
        std::hypot(output.cmd.vx, output.cmd.vy) > kSpeedEpsilon;
    return output;
  }

  void stopLinear() {
    lastCommand_ = {};
    tracking_.executionFrozen = true;
  }

  void resetTarget() { reset(); }

  void resetIntent() { reset(); }

  void reset() {
    controller_.reset();
    lastCommand_ = {};
    tracking_ = {};
  }

  FollowerDiagnostics diagnostics() const {
    return {
        controller_.hasTrajectory(),
        FollowerAlgorithm::Spline,
        std::hypot(lastCommand_.vx, lastCommand_.vy),
        lastCommand_.vx >= 0.0,
        tracking_,
    };
  }

 private:
  local::scan::upstream::ClosedLoopController controller_{};
  Twist lastCommand_{};
  FollowerTracking tracking_{};
};

Follower::Follower() : impl_(std::make_unique<Impl>()) {}
Follower::~Follower() = default;
Follower::Follower(Follower &&) noexcept = default;
Follower &Follower::operator=(Follower &&) noexcept = default;

FollowerOutput Follower::follow(const LocalPlan &plan, const FollowerState &state) {
  return impl_->follow(plan, state);
}

void Follower::stopLinear() {
  impl_->stopLinear();
}

void Follower::resetTarget() {
  impl_->resetTarget();
}

void Follower::resetIntent() {
  impl_->resetIntent();
}

void Follower::reset() {
  impl_->reset();
}

FollowerDiagnostics Follower::diagnostics() const {
  return impl_->diagnostics();
}

}  // namespace nav_kernel
