#include "planning/local/scan/upstream/plan_manage/closed_loop_controller.h"

#include <cstddef>
#include <utility>

#include "lingtu_nav_core.h"

namespace nav_kernel::local::scan::upstream {

ClosedLoopController::ClosedLoopController()
    : handle_(lt_scan_controller_create()) {}

ClosedLoopController::~ClosedLoopController() {
  lt_scan_controller_destroy(handle_);
  handle_ = nullptr;
}

ClosedLoopController::ClosedLoopController(const ClosedLoopController &other)
    : handle_(other.handle_ != nullptr ? lt_scan_controller_clone(other.handle_)
                                       : lt_scan_controller_create()) {}

ClosedLoopController &ClosedLoopController::operator=(
    const ClosedLoopController &other) {
  if (this != &other) {
    LtScanControllerHandle *cloned = other.handle_ != nullptr
        ? lt_scan_controller_clone(other.handle_)
        : lt_scan_controller_create();
    lt_scan_controller_destroy(handle_);
    handle_ = cloned;
  }
  return *this;
}

ClosedLoopController::ClosedLoopController(ClosedLoopController &&other) noexcept
    : handle_(std::exchange(other.handle_, nullptr)) {}

ClosedLoopController &ClosedLoopController::operator=(
    ClosedLoopController &&other) noexcept {
  if (this != &other) {
    lt_scan_controller_destroy(handle_);
    handle_ = std::exchange(other.handle_, nullptr);
  }
  return *this;
}

bool ClosedLoopController::setTrajectory(const BsplineTrajectory &trajectory,
                                         double nowS) {
  if (handle_ == nullptr) handle_ = lt_scan_controller_create();
  if (trajectory.positionPoints.rows() != 3 || trajectory.positionPoints.cols() < 0 ||
      trajectory.knots.size() < 0) {
    reset();
    return false;
  }
  const std::size_t cols = static_cast<std::size_t>(trajectory.positionPoints.cols());
  const std::size_t knotsLen = static_cast<std::size_t>(trajectory.knots.size());
  const double *ctrlPtr = cols > 0U ? trajectory.positionPoints.data() : nullptr;
  const double *knotPtr = knotsLen > 0U ? trajectory.knots.data() : nullptr;
  return lt_scan_controller_set_trajectory(
             handle_, ctrlPtr, cols, knotPtr, knotsLen, trajectory.order,
             trajectory.trajectoryId, trajectory.startTimeS, nowS) == 0;
}

ClosedLoopControllerOutput ClosedLoopController::step(
    const ClosedLoopControllerState &state,
    const ClosedLoopControllerParams &params) {
  ClosedLoopControllerOutput output;
  if (handle_ == nullptr) return output;

  LtScanControllerState st{};
  st.position[0] = state.position.x();
  st.position[1] = state.position.y();
  st.position[2] = state.position.z();
  st.yaw = state.yaw;
  st.now_s = state.nowS;
  st.desired_heading = state.desiredHeading.value_or(0.0);
  st.desired_yaw_rate = state.desiredYawRate.value_or(0.0);
  st.has_desired_heading = state.desiredHeading.has_value() ? 1U : 0U;
  st.has_desired_yaw_rate = state.desiredYawRate.has_value() ? 1U : 0U;

  LtScanControllerParams pm{};
  pm.time_forward = params.timeForward;
  pm.heading_error_threshold = params.headingErrorThreshold;
  pm.position_gain = params.positionGain;
  pm.yaw_gain = params.yawGain;
  pm.max_linear_speed = params.maxLinearSpeed;
  pm.max_vx = params.maxVx;
  pm.max_vy = params.maxVy;
  pm.max_yaw_rate = params.maxYawRate;
  pm.finish_distance = params.finishDistance;

  LtScanControllerOutput raw{};
  if (lt_scan_controller_step(handle_, &st, &pm, &raw) != 0) return output;

  output.command = {raw.vx, raw.vy, raw.wz};
  output.yawError = raw.yaw_error;
  output.endDistance = raw.end_distance;
  output.executionTimeS = raw.execution_time_s;
  output.durationS = raw.duration_s;
  output.positionErrorM = raw.position_error_m;
  output.executionFrozen = raw.execution_frozen != 0U;
  output.finished = raw.finished != 0U;
  return output;
}

void ClosedLoopController::reset() noexcept {
  lt_scan_controller_reset(handle_);
}

bool ClosedLoopController::hasTrajectory() const noexcept {
  return lt_scan_controller_has_trajectory(handle_) != 0;
}

std::int64_t ClosedLoopController::trajectoryId() const noexcept {
  return lt_scan_controller_trajectory_id(handle_);
}

}  // namespace nav_kernel::local::scan::upstream
