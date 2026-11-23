#include "control/teleop.hpp"
#include "control/diagnostics.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace lingtu::nav::endpoint {
namespace {

using Clock = std::chrono::steady_clock;

const std::vector<float> kEmptyObstacles;

double elapsedMs(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

bool isZeroCommand(const nav_kernel::Twist &command) {
  return command.vx == 0.0 && command.vy == 0.0 && command.wz == 0.0;
}

CommandSafetyDecision failClosedDecision(const std::string &reason) {
  CommandSafetyDecision decision;
  decision.should_publish = true;
  decision.stopped = true;
  decision.limited = true;
  decision.reason = reason;
  return decision;
}

}  // namespace

TeleopTick::TeleopTick(TeleopActions actions, FinalControl &final_control)
    : actions_(std::move(actions)), final_control_(final_control) {
  if (!actions_.teleop_receive_age_s || !actions_.steady_now_s ||
      !actions_.tick_teleop_intent ||
      !actions_.pause_linear_motion || !actions_.stop_linear_motion) {
    throw std::invalid_argument("teleop tick actions must all be configured");
  }
}

TeleopResult TeleopTick::tick(const TeleopInput &input) {
  const auto tick_start = Clock::now();
  TeleopResult result;
  if (input.active_request == nullptr) {
    const bool idle_teleop =
        !input.path_active &&
        (input.config.control_mode == ControlMode::Teleop ||
         input.config.control_mode == ControlMode::TeleopAvoid);
    if (idle_teleop) {
      const auto final_start = Clock::now();
      final_control_.stop(actions_.steady_now_s(), "idle");
      result.timing.final_control_ms += elapsedMs(final_start);
      result.handled = true;
      result.teleop = input.previous_teleop;
      result.teleop.fresh = false;
      result.teleop.published = input.config.publish_cmd_vel;
      result.teleop.stopped = true;
      result.teleop.slowed = false;
      result.teleop.limited = false;
      result.teleop.reason = "idle";
      result.teleop.output = {};
      result.publish.cmd_vel = input.config.publish_cmd_vel;
      result.publish.command = {};
      result.delta.cmd_vel_count = input.config.publish_cmd_vel ? 1U : 0U;
    }
    result.timing.teleop_gate_ms = elapsedMs(tick_start);
    return result;
  }

  result.handled = true;
  const double tick_now = actions_.steady_now_s();
  CommandSafetyConfig sample_safety = input.safety;
  // A takeover keeps the operator budget even inside an autonomous Product.
  sample_safety.max_vx_mps = input.config.teleop_max_speed_mps;
  sample_safety.max_vy_mps = input.config.teleop_max_speed_mps;
  sample_safety.max_speed_mps = std::min(sample_safety.max_speed_mps,
      std::hypot(input.config.teleop_max_speed_mps, input.config.teleop_max_speed_mps));
  sample_safety.max_yaw_rate = std::min(sample_safety.max_yaw_rate, input.config.teleop_max_yaw_rate);
  double max_age_s = input.config.teleop_cmd_max_age_s;
  if (input.sample_freshness_budget_s) {
    const double budget_s = *input.sample_freshness_budget_s;
    max_age_s = max_age_s > 0.0 ? std::min(max_age_s, budget_s) : budget_s;
  }
  bool velocity_stopped = false;
  bool linear_motion_paused = false;
  bool linear_motion_stopped = false;
  const auto stop_velocity = [&](const std::string &reason) {
    if (!velocity_stopped) {
      const auto final_start = Clock::now();
      final_control_.stop(tick_now, reason);
      result.timing.final_control_ms += elapsedMs(final_start);
      velocity_stopped = true;
    }
  };
  const auto stop_linear_motion = [&] {
    if (!linear_motion_stopped) {
      actions_.stop_linear_motion();
      linear_motion_paused = true;
      linear_motion_stopped = true;
    }
  };
  const auto pause_linear_motion = [&] {
    if (!linear_motion_paused && !linear_motion_stopped) {
      actions_.pause_linear_motion();
      linear_motion_paused = true;
    }
  };
  const bool manual_input_bypass =
      input.manual_mode && manualModeMayBypassInputGate(input.input_gate);
  if (!input.path_active && !input.input_gate.ready && !manual_input_bypass) {
    result.teleop = input.previous_teleop;
    if (input.config.teleop_local_planner) {
      pause_linear_motion();
    }
    result.teleop.seen = true;
    result.teleop.manual_mode = input.manual_mode;
    result.teleop.fresh = false;
    result.teleop.published = input.config.publish_cmd_vel;
    result.teleop.stopped = true;
    result.teleop.slowed = false;
    result.teleop.limited = true;
    result.teleop.reason = input.input_gate.reason;
    result.teleop.output = {};
    result.publish.cmd_vel = input.config.publish_cmd_vel;
    result.delta.cmd_vel_count = input.config.publish_cmd_vel ? 1U : 0U;
    result.delta.teleop_output_count = input.config.publish_cmd_vel ? 1U : 0U;
    result.delta.teleop_stop_count = 1U;
    result.delta.teleop_limited_count = 1U;
    stop_velocity(result.teleop.reason);
  } else if (!input.path_active) {
    const auto precheck =
        evaluateCommandSafety(sample_safety, *input.active_request);
    auto decision = precheck;
    bool hard_zero_requested = isZeroCommand(precheck.cmd);
    // Pure rotation needs final swept-footprint safety, not a translation path.
    const bool use_assisted_planner =
        !input.manual_mode && input.config.teleop_local_planner && input.map_body &&
        precheck.should_publish &&
        !precheck.stopped && linearSpeed(precheck.cmd) > 1e-6 &&
        linearSpeed(precheck.cmd) >= input.config.teleop_min_motion_speed_mps;
    if (use_assisted_planner) {
      const auto nav_tick_start = Clock::now();
      auto assisted = actions_.tick_teleop_intent(
          *input.map_body, precheck.cmd, tick_now);
      result.timing.nav_tick_measured = true;
      result.timing.nav_tick_ms = elapsedMs(nav_tick_start);

      const bool path_ready =
          assisted.path_found && assisted.local_path_map.size() >= 2;
      if (path_ready) {
        hard_zero_requested = isZeroCommand(assisted.cmd_vel);
        CommandSafetyConfig path_safety = sample_safety;
        path_safety.min_motion_speed_mps = 0.0;
        const auto final_start = Clock::now();
        const auto final = final_control_.finalize(FinalInput{
            FinalMode::kTeleopPath,
            path_safety,
            assisted.cmd_vel,
            precheck.limited,
            input.config.publish_cmd_vel,
            tick_now,
        });
        result.timing.final_control_ms += elapsedMs(final_start);
        decision = final.decision;
        velocity_stopped = velocity_stopped || final.smoother_stopped;
        if (decision.stopped) {
          pause_linear_motion();
        } else if (linearSpeed(assisted.cmd_vel) > 1e-6 &&
                   linearSpeed(decision.cmd) <= 1e-6) {
          pause_linear_motion();
        }
        if (!decision.stopped && decision.reason == "accepted") {
          decision.reason = assisted.reason;
        }
        if (!decision.stopped && assisted.slow_down > 0) {
          decision.slowed = true;
        }
      } else {
        decision = failClosedDecision("teleop_assist_no_path");
        decision.reason = assisted.reason.empty() ? "teleop_assist_no_path" : assisted.reason;
        pause_linear_motion();
      }

      auto local = makeLocalDiagnostics(assisted, &decision, true);
      local.goal_reached = false;
      local.near_field_stop = assisted.near_field_stop || decision.stopped;
      local.target_index = 0;
      local.cmd_vel = decision.cmd;
      result.local = std::move(local);
      result.local_path = std::move(assisted.local_path_map);
      result.local_planner_debug = std::move(assisted.local_planner_debug);
      result.waypoint = assisted.target;
      result.publish.local_path = true;
      result.publish.waypoint = true;
      result.delta.output_count = 1U;
    } else {
      if (!precheck.stopped && precheck.should_publish && !hard_zero_requested) {
        const auto final_start = Clock::now();
        const auto final = final_control_.finalize(FinalInput{
            FinalMode::kTeleopCommand,
            sample_safety,
            precheck.cmd,
            precheck.limited,
            input.config.publish_cmd_vel,
            tick_now,
            !input.manual_mode && input.config.teleop_local_planner &&
                    input.config.local_planner_backend == nav_kernel::LocalPlannerBackend::Scan &&
                    !input.config.velocity_smoother_enabled &&
                    linearSpeed(*input.active_request) <= 1e-6 &&
                    std::abs(input.active_request->wz) > 1e-6
                ? input.config.path_follower_max_yaw_accel_rad_s2 : 0.0,
            1.0 / input.config.tick_hz,
        });
        result.timing.final_control_ms += elapsedMs(final_start);
        decision = final.decision;
        velocity_stopped = velocity_stopped || final.smoother_stopped;
      }
      if (input.manual_mode && decision.should_publish && !decision.stopped) {
        decision.reason = "manual_mode";
      }
      if (input.config.teleop_local_planner) {
        stop_linear_motion();
        // The owning loop must discard the cancelled translation's status/path.
        result.local.emplace();
        result.publish.local_path = true;
      }
    }

    const double publish_age_s = actions_.teleop_receive_age_s();
    if (max_age_s > 0.0 &&
        publish_age_s > max_age_s) {
      decision = {};
      decision.should_publish = true;
      decision.stopped = true;
      decision.limited = true;
      decision.reason = "stale";
      if (input.config.teleop_local_planner) {
        stop_linear_motion();
      }
      if (use_assisted_planner && result.local) {
        result.local->near_field_stop = true;
        result.local->cmd_vel = {};
        result.local->final_safety_stopped = true;
        result.local->final_safety_slowed = false;
        result.local->final_safety_limited = true;
        result.local->final_safety_reason = "stale";
      }
    }

    if (decision.stopped || hard_zero_requested) {
      stop_velocity(decision.reason);
    }

    if (result.local) {
      if (linear_motion_stopped) {
        result.local->tracking = {};
      } else if (linear_motion_paused && result.local->tracking.active) {
        result.local->tracking.executionFrozen = true;
      }
    }

    result.teleop.seen = true;
    result.teleop.manual_mode = input.manual_mode;
    result.teleop.fresh = max_age_s <= 0.0 || publish_age_s <= max_age_s;
    result.teleop.age_s = publish_age_s;
    result.teleop.request = *input.active_request;
    result.teleop.output = decision.cmd;
    result.teleop.published = input.config.publish_cmd_vel && decision.should_publish;
    result.teleop.stopped = decision.stopped;
    result.teleop.slowed = decision.slowed;
    result.teleop.limited = decision.limited;
    result.teleop.reason = decision.reason;
    result.teleop.obstacle_distance_m = decision.obstacle_distance_m;
    result.teleop.traversability_cost = decision.traversability_cost;
    result.publish.cmd_vel = result.teleop.published;
    result.publish.command = decision.cmd;
    result.delta.cmd_vel_count = result.publish.cmd_vel ? 1U : 0U;
    result.delta.teleop_output_count = result.publish.cmd_vel ? 1U : 0U;
    result.delta.teleop_stop_count = decision.stopped ? 1U : 0U;
    result.delta.teleop_slow_count = decision.slowed ? 1U : 0U;
    result.delta.teleop_limited_count = decision.limited ? 1U : 0U;
  } else {
    result.teleop = input.previous_teleop;
    result.teleop.seen = true;
    result.teleop.fresh = true;
    result.teleop.published = false;
    result.teleop.reason = "auto_active";
  }

  result.timing.teleop_gate_ms = elapsedMs(tick_start);
  return result;
}

}  // namespace lingtu::nav::endpoint
