#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "app/goal/trigger.hpp"
#include "nav_kernel/types.hpp"
#include "planning/global/contract.hpp"

namespace lingtu::nav::endpoint {

enum class NavState {
  Idle,
  Planning,
  Controlling,
  Recovering,
  Paused,
  Cancelled,
};

const char *navStateName(NavState state) noexcept;

enum class NavAction {
  None,
  Hold,
  StartReplan,
  StartRecovery,
  Fail,
  Cancel,
  Reject,
  Ignore,
};

struct NavFsmConfig {
  double backoff_s{0.5};
  double progress_reset_m{0.5};
  int max_recoveries{0};
};

struct NavGoal {
  std::string task_id;
  std::string request_id;
  std::uint64_t active_goal_epoch{0U};
  lingtu::nav::plan::MapIdentity map_identity;
};

struct NavDecision {
  NavAction action{NavAction::None};
  std::string reason{"idle"};
};

struct NavFsmSnapshot {
  NavState state{NavState::Idle};
  bool backoff_pending{false};
  bool replan_in_flight{false};
  int recoveries{0};
  int max_recoveries{0};
  std::string task_id;
  std::string request_id;
  std::uint64_t active_goal_epoch{0U};
  std::optional<lingtu::nav::plan::MapIdentity> map_identity;
  double deadline_s{0.0};
  std::string reason{"idle"};
};

// Single explicit navigation state machine owning goal phase transitions,
// backoff timing, progress-anchored recovery budgets, and temporary route
// blockage overlays. Planners and recovery actuators remain stateless executors.
class NavFsm {
 public:
  explicit NavFsm(NavFsmConfig config = {});

  [[nodiscard]] NavDecision observeGoal(const NavGoal &goal, double now_s);
  void observeProgress(const nav_kernel::Vec3 &pos);

  [[nodiscard]] NavDecision onTrigger(const NavGoal &goal,
                                      GoalReplanTriggerKind kind,
                                      const std::optional<nav_kernel::Vec3> &pos,
                                      double now_s,
                                      bool stop_confirmed = true);
  [[nodiscard]] NavDecision armReplan(const NavGoal &goal, double now_s, bool stop_confirmed = true);
  [[nodiscard]] NavDecision tickPlanning(const NavGoal &goal, double now_s);
  [[nodiscard]] NavDecision onPlanDone(const NavGoal &goal, double now_s, bool success);

  // Synchronizes paused state and drains any cancelled in-flight replan without
  // consuming recovery retries. Returns true if an active recovery was stopped.
  bool syncPaused(const std::optional<NavGoal> &goal, double now_s, bool planner_busy);

  [[nodiscard]] NavDecision cancel(const NavGoal &goal, double now_s, const std::string &reason);
  void reset();

  void recordBlockage(const GoalReplanTrigger &trigger,
                      const nav_kernel::Vec3 &robot_pos,
                      double robot_radius_m,
                      double body_offset_m);
  [[nodiscard]] lingtu::nav::plan::GlobalPlanTemporaryOverlay buildOverlay(
      std::uint64_t frame_epoch, std::uint64_t obstacle_generation);

  [[nodiscard]] bool recovering() const noexcept { return state_ == NavState::Recovering; }
  [[nodiscard]] bool recoveryEnabled() const noexcept { return config_.max_recoveries > 0; }
  [[nodiscard]] bool attemptActive() const noexcept;
  [[nodiscard]] NavFsmSnapshot snapshot() const;

 private:
  struct GoalKey {
    std::string task_id;
    std::string request_id;
  };

  void setState(NavState next, const std::string &reason);
  [[nodiscard]] NavDecision reject(const std::string &reason);
  [[nodiscard]] bool validGoal(const NavGoal &goal) const;
  [[nodiscard]] bool sameKey(const NavGoal &goal) const;
  [[nodiscard]] bool sameToken(const NavGoal &goal) const;
  [[nodiscard]] bool validTime(double now_s);
  void bindGoal(const NavGoal &goal);
  void resetAttemptState();
  void cancelAttempt(const std::string &reason);
  void clearGoal();
  [[nodiscard]] NavDecision startRecoveryOrFail(const std::string &exhausted_reason);

  NavFsmConfig config_{};
  NavState state_{NavState::Idle};
  bool backoff_pending_{false};
  bool replan_in_flight_{false};
  int recoveries_{0};
  int replans_at_anchor_{0};
  std::optional<nav_kernel::Vec3> anchor_;

  GoalKey key_{};
  std::uint64_t active_goal_epoch_{0U};
  std::optional<lingtu::nav::plan::MapIdentity> map_identity_;
  bool has_goal_{false};
  double deadline_s_{0.0};
  std::optional<double> last_time_s_;
  std::string reason_{"idle"};

  std::optional<GoalReplanIdentity> blocked_goal_;
  std::vector<lingtu::nav::plan::GlobalPlanBlockedRegion> blocked_regions_;
  std::uint64_t overlay_revision_{0U};
};

}  // namespace lingtu::nav::endpoint

