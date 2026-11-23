#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "control/final.hpp"
#include "navigation/executor.hpp"
#include "nav_kernel/velocity_smoother.hpp"
#include "app/goal/trigger.hpp"
#include "input/gate.hpp"
#include "input/active/identity.hpp"
#include "status/nav_status_writer.hpp"

namespace lingtu::nav::endpoint {

enum class AutonomyOutcomeKind {
  kNone,
  kRollingPlanningFailed,
  kRollingReached,
  kGoalFailed,
  kGoalReached,
};

struct AutonomyOutcome {
  AutonomyOutcomeKind kind{AutonomyOutcomeKind::kNone};
  std::string reason;
  bool inspection_arrival_intent{false};
  std::optional<GoalReplanTrigger> replan_trigger;
  bool terminal_failure_intent{false};
};

struct AutonomyActions {
  std::function<double()> steady_now_s;
  std::function<lingtu::nav::navigation::ExecutionOutput(const nav_kernel::Pose &, double)>
      tick_autonomy;
  std::function<void()> pause_linear_motion;
  std::function<lingtu::nav::navigation::ExecutionOutput(const nav_kernel::Pose &, double)>
      tick_recovery{};
};

struct AutonomyInput {
  const CommandSafetyConfig &safety;
  const std::optional<nav_kernel::Pose> &map_body;
  const InputGateState &input_gate;
  bool path_active{false};
  bool motion_allowed{false};
  bool rolling_segment_active{false};
  bool publish_cmd_vel{false};
  const LocalDiagnostics &previous_local;
  TimingDiagnostics &timing;
  std::optional<GoalReplanIdentity> active_goal_identity;
  bool recovery_active{false};
  bool recovery_enabled{false};
};

struct AutonomyCounterDelta {
  std::uint64_t cmd_vel_count{0};
  std::uint64_t output_count{0};
};

struct AutonomyTimingDelta {
  bool nav_tick_measured{false};
  double nav_tick_ms{0.0};
  double final_control_ms{0.0};
};

struct AutonomyPublishIntents {
  bool local_path{false};
  bool waypoint{false};
  bool cmd_vel{false};
  nav_kernel::Twist command{};
};

struct AutonomyResult {
  bool handled{false};
  bool clear_local_path{false};
  bool clear_local_planner_debug{false};
  std::optional<lingtu::nav::navigation::ExecutionOutput> output;
  std::optional<LocalDiagnostics> local;
  AutonomyPublishIntents publish;
  AutonomyCounterDelta delta;
  AutonomyTimingDelta timing;
  AutonomyOutcome outcome;
};

class AutonomyTick {
 public:
  AutonomyTick(AutonomyActions actions, FinalControl &final_control);

  AutonomyResult tick(const AutonomyInput &input);

 private:
  AutonomyActions actions_;
  FinalControl &final_control_;
};

}  // namespace lingtu::nav::endpoint
