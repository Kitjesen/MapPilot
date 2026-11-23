#include "control/autonomy.hpp"
#include "control/diagnostics.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace lingtu::nav::endpoint {
namespace {

using Clock = std::chrono::steady_clock;

double elapsedMs(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

bool isZeroCommand(const nav_kernel::Twist &command) {
  return linearSpeed(command) <= 1e-6 && std::abs(command.wz) <= 1e-6;
}
}  // namespace

AutonomyTick::AutonomyTick(AutonomyActions actions, FinalControl &final_control)
    : actions_(std::move(actions)), final_control_(final_control) {
  if (!actions_.steady_now_s || !actions_.tick_autonomy ||
      !actions_.pause_linear_motion) {
    throw std::invalid_argument("autonomy tick actions must all be configured");
  }
}

AutonomyResult AutonomyTick::tick(const AutonomyInput &input) {
  AutonomyResult result;
  const double now_s = actions_.steady_now_s();

  if (input.path_active && (!input.input_gate.ready || !input.motion_allowed))
    actions_.pause_linear_motion();

  if (input.map_body && input.path_active && input.input_gate.ready && input.motion_allowed) {
    result.handled = true;
    const bool run_recovery =
        input.recovery_active && !input.rolling_segment_active &&
        static_cast<bool>(actions_.tick_recovery);
    const auto nav_tick_start = Clock::now();
    auto output = run_recovery
                      ? actions_.tick_recovery(*input.map_body, now_s)
                      : actions_.tick_autonomy(*input.map_body, now_s);
    result.timing.nav_tick_measured = true;
    result.timing.nav_tick_ms = elapsedMs(nav_tick_start);

    const nav_kernel::Twist path_follower_cmd = output.cmd_vel;
    std::optional<CommandSafetyDecision> final_safety;
    bool safety_applied = false;
    const bool raw_command_zero = isZeroCommand(output.cmd_vel);
    if (output.goal_reached || raw_command_zero) {
      const auto final_start = Clock::now();
      final_control_.stop(now_s, output.goal_reached ? "goal_reached" : "zero_command");
      result.timing.final_control_ms += elapsedMs(final_start);
      output.cmd_vel = {};
    } else {
      CommandSafetyConfig path_safety = input.safety;
      path_safety.min_motion_speed_mps = 0.0;
      const auto final_start = Clock::now();
      const auto final = final_control_.finalize(FinalInput{
          FinalMode::kAutonomyPath,
          path_safety,
          path_follower_cmd,
          false,
          input.publish_cmd_vel,
          now_s,
      });
      result.timing.final_control_ms += elapsedMs(final_start);
      output.cmd_vel = final.decision.cmd;
      if (final.decision.stopped ||
          (linearSpeed(path_follower_cmd) > 1e-6 && linearSpeed(output.cmd_vel) <= 1e-6)) {
        actions_.pause_linear_motion();
        output.trajectory_frozen = true;
        output.tracking.executionFrozen = true;
      }
      if (!final.reason.empty()) {
        output.reason = final.reason;
      }
      final_safety = final.decision;
      safety_applied = final.safety_applied;
    }

    auto local = makeLocalDiagnostics(
        output, final_safety.has_value() ? &*final_safety : nullptr,
        safety_applied);
    local.path_follower_cmd_vel = path_follower_cmd;
    result.local = std::move(local);
    result.publish.local_path = true;
    result.publish.waypoint = true;
    result.publish.cmd_vel = input.publish_cmd_vel;
    result.publish.command = output.cmd_vel;
    result.delta.cmd_vel_count = input.publish_cmd_vel ? 1U : 0U;
    result.delta.output_count = 1U;

    if (run_recovery) {
      using lingtu::nav::navigation::RecoveryStatus;
      const bool hand_back_to_fsm =
          output.recovery == RecoveryStatus::Done ||
          output.recovery == RecoveryStatus::Timeout ||
          (output.recovery == RecoveryStatus::Blocked &&
           output.reason == "recovery_turn_blocked");
      if (hand_back_to_fsm) {
        result.outcome.kind = AutonomyOutcomeKind::kGoalFailed;
        result.outcome.reason = output.reason;
        GoalReplanTrigger trigger;
        trigger.kind = GoalReplanTriggerKind::kRecoveryDone;
        trigger.reason = output.reason;
        if (input.active_goal_identity) {
          trigger.goal = *input.active_goal_identity;
        }
        result.outcome.replan_trigger = std::move(trigger);
      } else if (output.recovery == RecoveryStatus::Blocked) {
        result.outcome.kind = AutonomyOutcomeKind::kGoalFailed;
        result.outcome.reason = output.reason;
        result.outcome.terminal_failure_intent = true;
      }
    } else if (output.planning_failed) {
      result.outcome.kind = input.rolling_segment_active
                                ? AutonomyOutcomeKind::kRollingPlanningFailed
                                : AutonomyOutcomeKind::kGoalFailed;
      result.outcome.reason = output.reason;
      if (!input.rolling_segment_active && output.blocked_point &&
          output.blocked_obstacle_generation != 0U) {
        GoalReplanTrigger trigger;
        trigger.kind = GoalReplanTriggerKind::kLocalPlanningBlocked;
        trigger.reason = output.reason;
        if (input.active_goal_identity) {
          trigger.goal = *input.active_goal_identity;
        }
        trigger.blocked_point = lingtu::nav::plan::GlobalPlanPoint{
            output.blocked_point->x, output.blocked_point->y, output.blocked_point->z};
        trigger.blocked_radius_m = output.blocked_radius_m;
        trigger.obstacle_generation = output.blocked_obstacle_generation;
        result.outcome.replan_trigger = std::move(trigger);
      } else if (!input.rolling_segment_active && input.recovery_enabled) {
        GoalReplanTrigger trigger;
        trigger.kind = GoalReplanTriggerKind::kUnlocatedBlocked;
        trigger.reason = output.reason;
        if (input.active_goal_identity) {
          trigger.goal = *input.active_goal_identity;
        }
        result.outcome.replan_trigger = std::move(trigger);
      } else {
        result.outcome.terminal_failure_intent = true;
      }
    } else if (output.goal_reached) {
      if (input.rolling_segment_active) {
        result.outcome.kind = AutonomyOutcomeKind::kRollingReached;
        result.outcome.reason = "segment_reached";
      } else {
        result.outcome.kind = AutonomyOutcomeKind::kGoalReached;
        result.outcome.reason = "goal_reached";
        result.outcome.inspection_arrival_intent = true;
      }
    }

    result.output = std::move(output);
    return result;
  }

  if (input.path_active && !input.input_gate.ready) {
    const std::string reason = input.input_gate.reason;
    const std::string stop_reason = inputGateStopReason(reason);
    const auto final_start = Clock::now();
    final_control_.stop(now_s, stop_reason);
    result.timing.final_control_ms += elapsedMs(final_start);
    result.handled = true;
    result.clear_local_path = true;
    result.clear_local_planner_debug = true;
    auto local = makeStoppedLocalDiagnostics(input.previous_local, reason, stop_reason);
    local.tracking.executionFrozen = local.tracking.active;
    result.local = std::move(local);
    result.publish.cmd_vel = input.publish_cmd_vel;
    result.publish.command = {};
    result.delta.cmd_vel_count = input.publish_cmd_vel ? 1U : 0U;
  }

  return result;
}

}  // namespace lingtu::nav::endpoint
