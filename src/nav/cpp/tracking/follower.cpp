#include "tracking/follower.hpp"

#include <cmath>
#include <utility>

#include "lingtu_nav_core.h"
#include "planning/local/planner.hpp"

namespace nav_kernel {
namespace {

static_assert(sizeof(Vec3) == 3 * sizeof(double));

inline FollowerTracking fromLtTracking(const LtNavFollowerTracking &t) noexcept {
  return {t.active != 0U,     t.trajectory_id,        t.execution_time_s,   t.duration_s,
          t.position_error_m, t.heading_error_rad,    t.end_distance_m,     t.execution_frozen != 0U,
          t.finished != 0U,   t.speed_limit_mps,      t.sample_time_s};
}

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
  Impl() : handle_(lt_nav_follower_create()) {}
  ~Impl() { lt_nav_follower_destroy(handle_); }

  FollowerOutput follow(const LocalPlan &plan, const FollowerState &input) {
    FollowerOutput output;
    const auto *spline = plan.spline();
    if (!handle_ || !plan.ready() || spline == nullptr ||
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
    const bool newTrajectory = lt_nav_follower_has_trajectory(handle_) == 0 ||
                               lt_nav_follower_trajectory_id(handle_) != spline->trajectoryId;
    const double speedLimit = spline->maxLinearSpeedMps > 0.0
                                  ? spline->maxLinearSpeedMps
                                  : std::hypot(scan.maxVx, scan.maxVy);
    const double controlTime = input.currentTime;

    if (newTrajectory) {
      const double *ctrl_ptr =
          spline->controls.empty() ? nullptr : &spline->controls[0].x;
      const double *knot_ptr =
          spline->knots.empty() ? nullptr : spline->knots.data();
      if (lt_nav_follower_set_trajectory(
              handle_, ctrl_ptr, spline->controls.size(), knot_ptr, spline->knots.size(),
              spline->order, spline->trajectoryId, controlTime, controlTime) != 0) {
        stopLinear();
        return output;
      }
    }

    LtNavFollowerState st{};
    st.pos_x = input.vehicleRelative.x;
    st.pos_y = input.vehicleRelative.y;
    st.pos_z = input.vehicleRelative.z;
    st.yaw = input.vehicleYawRelative;
    st.now_s = controlTime;
    st.desired_heading = input.desiredHeading.value_or(0.0);
    st.desired_yaw_rate = input.desiredYawRate.value_or(0.0);
    st.has_desired_heading = input.desiredHeading.has_value() ? 1U : 0U;
    st.has_desired_yaw_rate = input.desiredYawRate.has_value() ? 1U : 0U;
    st.safety_stop = input.safetyStop;

    LtNavFollowerParams pm{};
    pm.time_forward = scan.timeForward;
    pm.heading_error_threshold = scan.headingErrorThreshold;
    pm.position_gain = scan.positionGain;
    pm.yaw_gain = scan.yawGain;
    pm.max_linear_speed = speedLimit;
    pm.max_vx = scan.maxVx;
    pm.max_vy = scan.maxVy;
    pm.max_yaw_rate = scan.maxYawRateRadS;
    pm.finish_distance = scan.finishDistance;

    LtNavFollowerOutput raw{};
    (void)lt_nav_follower_step(handle_, &st, &pm, &raw);

    output.cmd = {raw.cmd.vx, raw.cmd.vy, raw.cmd.wz};
    output.directionError = raw.direction_error;
    output.endDistance = raw.end_distance;
    output.executionFrozen = raw.execution_frozen != 0U;
    output.finished = raw.finished != 0U;
    output.awaitingTrajectory = false;
    output.canAccelerate = raw.can_accelerate != 0U;
    output.tracking = fromLtTracking(raw.tracking);
    return output;
  }

  void stopLinear() { lt_nav_follower_stop_linear(handle_); }
  void resetTarget() { reset(); }
  void resetIntent() { reset(); }
  void reset() { lt_nav_follower_reset(handle_); }

  FollowerDiagnostics diagnostics() const {
    LtNavFollowerDiagnostics raw{};
    (void)lt_nav_follower_diagnostics(handle_, &raw);
    return {
        raw.active != 0U,
        FollowerAlgorithm::Spline,
        raw.linear_speed,
        raw.forward != 0U,
        fromLtTracking(raw.tracking),
    };
  }

 private:
  LtNavFollowerHandle *handle_{nullptr};
};

Follower::Follower() : impl_(std::make_unique<Impl>()) {}
Follower::~Follower() = default;
Follower::Follower(Follower &&) noexcept = default;
Follower &Follower::operator=(Follower &&) noexcept = default;

FollowerOutput Follower::follow(const LocalPlan &plan, const FollowerState &state) {
  return impl_->follow(plan, state);
}

void Follower::stopLinear() { impl_->stopLinear(); }
void Follower::resetTarget() { impl_->resetTarget(); }
void Follower::resetIntent() { impl_->resetIntent(); }
void Follower::reset() { impl_->reset(); }

FollowerDiagnostics Follower::diagnostics() const { return impl_->diagnostics(); }

}  // namespace nav_kernel
