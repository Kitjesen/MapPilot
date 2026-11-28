#pragma once

#include <string>

#include "planning/local/planner.hpp"

extern "C" {
struct LtNavRecoveryHandle;
}

namespace lingtu::nav::navigation {

enum class RecoveryStatus {
  Idle,
  Running,
  Done,
  Blocked,
  Timeout,
};

enum class RecoveryPhase {
  Idle,
  EscapeTranslate,
  Rotate,
};

struct RecoveryConfig {
  double rotate_speed{0.5};
  double rotate_angle{3.14159265358979323846};
  double timeout_s{10.0};
  double check_step{0.25};
  double translation_speed{0.25};
  double min_translation_speed{0.18};
  double min_rotate_speed{0.35};
  double escape_distance_m{0.35};
  double early_exit_angle_rad{0.60};
  double escape_timeout_s{4.0};
};

struct RecoveryStep {
  RecoveryStatus status{RecoveryStatus::Idle};
  nav_kernel::Twist cmd{};
  std::string reason{"idle"};
  RecoveryPhase phase{RecoveryPhase::Idle};
};

// Thin C++ wrapper delegating two-phase 3D recovery (escape translation +
// deadband-safe rotation) to Rust `lingtu_nav_core` (`LtNavRecoveryHandle`).
class RotateRecovery {
 public:
  explicit RotateRecovery(RecoveryConfig config = {});
  ~RotateRecovery() noexcept;
  RotateRecovery(const RotateRecovery &other);
  RotateRecovery &operator=(const RotateRecovery &other);
  RotateRecovery(RotateRecovery &&other) noexcept;
  RotateRecovery &operator=(RotateRecovery &&other) noexcept;

  [[nodiscard]] RecoveryStep step(const nav_kernel::Pose &pose,
                                  const nav_kernel::LocalPlanner &planner,
                                  const nav_kernel::LocalPlanRequest &request,
                                  double max_yaw_rate,
                                  double now_s,
                                  double max_linear_speed = 0.0);

  void reset() noexcept;
  void resetHistory() noexcept;
  [[nodiscard]] bool active() const noexcept;
  [[nodiscard]] RecoveryPhase phase() const noexcept;

 private:
  LtNavRecoveryHandle *handle_{nullptr};
};

}  // namespace lingtu::nav::navigation
