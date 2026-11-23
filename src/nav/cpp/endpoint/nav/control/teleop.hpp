#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "control/final.hpp"
#include "nav_kernel/velocity_smoother.hpp"
#include "app/config/config.hpp"
#include "navigation/executor.hpp"
#include "status/nav_status_writer.hpp"

namespace lingtu::nav::endpoint {

struct TeleopSampleFreshness {
  using Clock = std::chrono::steady_clock;
  Clock::time_point received_at{};
  double source_age_at_receive_s{0.0};
  double budget_s{0.0};
  bool received{false};

  void record(Clock::time_point at, double source_age_s, double freshness_budget_s) noexcept {
    received_at = at;
    source_age_at_receive_s = std::max(0.0, source_age_s);
    budget_s = freshness_budget_s;
    received = true;
  }

  [[nodiscard]] double age(Clock::time_point now) const noexcept {
    if (!received) return std::numeric_limits<double>::infinity();
    return source_age_at_receive_s + std::chrono::duration<double>(now - received_at).count();
  }

  [[nodiscard]] bool fresh(Clock::time_point now, double max_age_s) const noexcept {
    const double age_s = age(now);
    return received && age_s <= budget_s && (max_age_s <= 0.0 || age_s <= max_age_s);
  }
};

struct TeleopActions {
  // Source age at admission plus elapsed steady time, including transport delay.
  std::function<double()> teleop_receive_age_s;
  std::function<double()> steady_now_s;
  std::function<lingtu::nav::navigation::ExecutionOutput(const nav_kernel::Pose &,
                                                 const nav_kernel::Twist &, double)>
      tick_teleop_intent;
  std::function<void()> pause_linear_motion;
  std::function<void()> stop_linear_motion;
};

struct TeleopInput {
  const CliConfig &config;
  const CommandSafetyConfig &safety;
  const std::optional<nav_kernel::Pose> &map_body;
  const InputGateState &input_gate;
  const nav_kernel::Twist *active_request{nullptr};
  bool path_active{false};
  const TeleopDiagnostics &previous_teleop;
  TimingDiagnostics &timing;
  bool manual_mode{false};
  std::optional<double> sample_freshness_budget_s{};
};

struct TeleopCounterDelta {
  std::uint64_t cmd_vel_count{0};
  std::uint64_t teleop_output_count{0};
  std::uint64_t teleop_stop_count{0};
  std::uint64_t teleop_slow_count{0};
  std::uint64_t teleop_limited_count{0};
  std::uint64_t output_count{0};
};

struct TeleopTimingDelta {
  bool nav_tick_measured{false};
  double nav_tick_ms{0.0};
  double final_control_ms{0.0};
  double teleop_gate_ms{0.0};
};

struct TeleopPublishIntents {
  bool cmd_vel{false};
  nav_kernel::Twist command{};
  bool local_path{false};
  bool waypoint{false};
};

struct TeleopResult {
  bool handled{false};
  TeleopDiagnostics teleop{};
  std::optional<LocalDiagnostics> local;
  std::vector<nav_kernel::Vec3> local_path;
  nav_kernel::LocalPlannerDebugSnapshot local_planner_debug;
  nav_kernel::Vec3 waypoint{};
  TeleopPublishIntents publish;
  TeleopCounterDelta delta;
  TeleopTimingDelta timing;
};

class TeleopTick {
 public:
  TeleopTick(TeleopActions actions, FinalControl &final_control);

  TeleopResult tick(const TeleopInput &input);

 private:
  TeleopActions actions_;
  FinalControl &final_control_;
};

}  // namespace lingtu::nav::endpoint
