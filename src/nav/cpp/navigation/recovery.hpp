#pragma once

#include <string>

#include "planning/local/planner.hpp"

namespace lingtu::nav::navigation {

enum class RecoveryStatus {
  Idle,
  Running,
  Done,
  Blocked,
  Timeout,
};

struct RecoveryConfig {
  double rotate_speed{0.5};
  double rotate_angle{3.14159265358979323846};
  double timeout_s{10.0};
  double check_step{0.25};
};

struct RecoveryStep {
  RecoveryStatus status{RecoveryStatus::Idle};
  nav_kernel::Twist cmd{};
  std::string reason{"idle"};
};

// Pure in-place 3D rotation executor. Checks the swept robot body against the
// live 3D collision grid every tick and owns no task-level retry policy.
class RotateRecovery {
 public:
  explicit RotateRecovery(RecoveryConfig config = {});

  [[nodiscard]] RecoveryStep step(const nav_kernel::Pose &pose,
                                  const nav_kernel::LocalPlanner &planner,
                                  const nav_kernel::LocalPlanRequest &request,
                                  double max_yaw_rate,
                                  double now_s);

  void reset() noexcept;
  [[nodiscard]] bool active() const noexcept { return active_; }

 private:
  RecoveryConfig config_{};
  bool active_{false};
  bool flipped_{false};
  int dir_{1};
  int next_dir_{1};
  double start_time_s_{0.0};
  double last_yaw_{0.0};
  double accumulated_angle_{0.0};
};

}  // namespace lingtu::nav::navigation

