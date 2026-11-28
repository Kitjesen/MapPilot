#include "navigation/recovery.hpp"

#include <utility>

#include "lingtu_nav_core.h"
#include "planning/local/scan/grid.hpp"

namespace lingtu::nav::navigation {
namespace {

RecoveryStatus fromRustStatus(std::int32_t code) noexcept {
  switch (code) {
    case LT_RECOVERY_STATUS_IDLE:
      return RecoveryStatus::Idle;
    case LT_RECOVERY_STATUS_RUNNING:
      return RecoveryStatus::Running;
    case LT_RECOVERY_STATUS_DONE:
      return RecoveryStatus::Done;
    case LT_RECOVERY_STATUS_BLOCKED:
      return RecoveryStatus::Blocked;
    case LT_RECOVERY_STATUS_TIMEOUT:
      return RecoveryStatus::Timeout;
    default:
      return RecoveryStatus::Blocked;
  }
}

RecoveryPhase fromRustPhase(std::int32_t code) noexcept {
  switch (code) {
    case LT_RECOVERY_PHASE_ESCAPE_TRANSLATE:
      return RecoveryPhase::EscapeTranslate;
    case LT_RECOVERY_PHASE_ROTATE:
      return RecoveryPhase::Rotate;
    default:
      return RecoveryPhase::Idle;
  }
}

}  // namespace

RotateRecovery::RotateRecovery(RecoveryConfig config) {
  LtNavRecoveryConfig raw{};
  raw.rotate_speed = config.rotate_speed;
  raw.rotate_angle = config.rotate_angle;
  raw.timeout_s = config.timeout_s;
  raw.check_step = config.check_step;
  raw.translation_speed = config.translation_speed;
  raw.min_translation_speed = config.min_translation_speed;
  raw.min_rotate_speed = config.min_rotate_speed;
  raw.escape_distance_m = config.escape_distance_m;
  raw.early_exit_angle_rad = config.early_exit_angle_rad;
  raw.escape_timeout_s = config.escape_timeout_s;
  handle_ = lt_nav_recovery_create(&raw);
}

RotateRecovery::~RotateRecovery() noexcept {
  lt_nav_recovery_destroy(handle_);
}

RotateRecovery::RotateRecovery(const RotateRecovery &other)
    : handle_(lt_nav_recovery_clone(other.handle_)) {}

RotateRecovery &RotateRecovery::operator=(const RotateRecovery &other) {
  if (this != &other) {
    LtNavRecoveryHandle *cloned = lt_nav_recovery_clone(other.handle_);
    lt_nav_recovery_destroy(handle_);
    handle_ = cloned;
  }
  return *this;
}

RotateRecovery::RotateRecovery(RotateRecovery &&other) noexcept
    : handle_(std::exchange(other.handle_, nullptr)) {}

RotateRecovery &RotateRecovery::operator=(RotateRecovery &&other) noexcept {
  if (this != &other) {
    lt_nav_recovery_destroy(handle_);
    handle_ = std::exchange(other.handle_, nullptr);
  }
  return *this;
}

void RotateRecovery::reset() noexcept {
  lt_nav_recovery_reset(handle_);
}

void RotateRecovery::resetHistory() noexcept {
  lt_nav_recovery_reset_history(handle_);
}

bool RotateRecovery::active() const noexcept {
  return lt_nav_recovery_active(handle_) != 0U;
}

RecoveryPhase RotateRecovery::phase() const noexcept {
  return fromRustPhase(lt_nav_recovery_phase(handle_));
}

RecoveryStep RotateRecovery::step(const nav_kernel::Pose &pose,
                                  const nav_kernel::LocalPlanner &planner,
                                  const nav_kernel::LocalPlanRequest &request,
                                  double max_yaw_rate,
                                  double now_s,
                                  double max_linear_speed) {
  const nav_kernel::local::scan::Grid grid(planner.params(), request);
  const double pos[3] = {pose.position.x, pose.position.y, pose.position.z};
  LtNavRecoveryStep out{};
  if (lt_nav_recovery_step(handle_, grid.valid() ? grid.rustHandle() : nullptr, pos, pose.yaw,
                           max_yaw_rate, now_s, max_linear_speed, &out) != 0) {
    return {RecoveryStatus::Blocked, {}, "recovery_invalid_input", RecoveryPhase::Idle};
  }
  return {fromRustStatus(out.status),
          {out.cmd.vx, out.cmd.vy, out.cmd.wz},
          lt_nav_recovery_reason_str(out.reason_code),
          fromRustPhase(out.phase)};
}

}  // namespace lingtu::nav::navigation
