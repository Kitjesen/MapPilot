#include "navigation/recovery.hpp"

#include <algorithm>
#include <cmath>

namespace lingtu::nav::navigation {
namespace {

double wrapAngle(double angle) noexcept {
  return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace

RotateRecovery::RotateRecovery(RecoveryConfig config) : config_(config) {
  config_.rotate_speed = std::max(0.05, config_.rotate_speed);
  config_.rotate_angle = std::max(0.05, config_.rotate_angle);
  config_.timeout_s = std::max(0.1, config_.timeout_s);
  config_.check_step = std::max(0.05, config_.check_step);
}

void RotateRecovery::reset() noexcept {
  active_ = false;
  flipped_ = false;
  start_time_s_ = 0.0;
  last_yaw_ = 0.0;
  accumulated_angle_ = 0.0;
}

RecoveryStep RotateRecovery::step(const nav_kernel::Pose &pose,
                                  const nav_kernel::LocalPlanner &planner,
                                  const nav_kernel::LocalPlanRequest &request,
                                  double max_yaw_rate,
                                  double now_s) {
  if (!std::isfinite(pose.yaw) || !std::isfinite(now_s)) {
    reset();
    return {RecoveryStatus::Blocked, {}, "recovery_invalid_input"};
  }

  const double base_step = std::min(config_.check_step, config_.rotate_angle);
  if (!active_) {
    const int preferred = next_dir_;
    next_dir_ = -next_dir_;
    if (planner.turnClear(request, pose.yaw + preferred * base_step)) {
      dir_ = preferred;
      flipped_ = false;
    } else if (planner.turnClear(request, pose.yaw - preferred * base_step)) {
      dir_ = -preferred;
      flipped_ = true;
    } else {
      return {RecoveryStatus::Blocked, {}, "recovery_turn_blocked"};
    }
    active_ = true;
    start_time_s_ = now_s;
    last_yaw_ = pose.yaw;
    accumulated_angle_ = 0.0;
  } else {
    if (now_s < start_time_s_) {
      reset();
      return {RecoveryStatus::Blocked, {}, "recovery_clock_regression"};
    }
    const double delta = wrapAngle(pose.yaw - last_yaw_);
    last_yaw_ = pose.yaw;
    accumulated_angle_ += std::max(0.0, dir_ * delta);
  }

  const double remaining = config_.rotate_angle - accumulated_angle_;
  if (remaining <= 0.02) {
    reset();
    return {RecoveryStatus::Done, {}, "rotate_recovery_done"};
  }
  if (now_s - start_time_s_ >= config_.timeout_s) {
    reset();
    return {RecoveryStatus::Timeout, {}, "rotate_recovery_timeout"};
  }

  const double step_check = std::max(0.05, std::min(config_.check_step, remaining));
  if (!planner.turnClear(request, pose.yaw + dir_ * step_check)) {
    if (!flipped_ && planner.turnClear(request, pose.yaw - dir_ * step_check)) {
      dir_ = -dir_;
      flipped_ = true;
      accumulated_angle_ = 0.0;
    } else {
      reset();
      return {RecoveryStatus::Blocked, {}, "recovery_turn_blocked"};
    }
  }

  const double speed_cap =
      (std::isfinite(max_yaw_rate) && max_yaw_rate > 0.0)
          ? std::min(config_.rotate_speed, max_yaw_rate)
          : config_.rotate_speed;
  const double slow_scale = std::clamp(remaining / 0.35, 0.25, 1.0);
  const double wz = dir_ * speed_cap * slow_scale;
  return {RecoveryStatus::Running, {0.0, 0.0, wz}, "rotate_recovery_running"};
}

}  // namespace lingtu::nav::navigation

