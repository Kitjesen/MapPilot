#pragma once

#include <functional>
#include <optional>
#include <string>
#include <utility>

#include "app/goal/fsm.hpp"
#include "app/goal/plan.hpp"
#include "command/cancel.hpp"
#include "command/ingress.hpp"
#include "control/autonomy.hpp"
#include "safety/stop.hpp"

namespace lingtu::nav::endpoint {

struct GoalTerminalActions {
  std::function<void(const std::string &)> report_error;
  std::function<void(const std::string &)> pause_inspection;
  std::function<void()> sync_goal_diagnostics;
  std::function<void()> reset_recovery{};
};

struct GoalTerminalResult {
  bool action_committed{false};
  bool delivery_acknowledged{false};
  std::string reason;
};

enum class GoalInterrupt {
  kNewGoal,
  kCancel,
  kStop,
  kEstop,
  kShutdown,
  kOperatorTakeover,
  kControlHold,
  kInspectionPause,
  kInspectionCancel,
  kMapDrift,
};

enum class TerminalStopPolicy {
  kGenericStop,
  kReached,
  kStop,
  kCancel,
  kEstop,
  kShutdown,
};

struct GoalAutonomyEvent {
  AutonomyOutcome outcome;
  // Snapshot captured immediately before the autonomy tick which produced outcome.
  GoalPlanSnapshot goal_snapshot;
  bool inspection_active{false};
  bool rolling_segment_active{false};
};

struct GoalFrame {
  double steady_now_s{0.0};
  double wall_now_s{0.0};
  GoalPlanAdmissionContext fresh_admission;
  bool inspection_active{false};
  bool rolling_segment_active{false};
  bool map_drift{false};
};

struct GoalStepResult {
  bool handled{false};
  bool zero_kept_fresh{false};
  bool replan_started{false};
  bool pending_resumed{false};
  bool interrupted{false};
  std::string reason{"idle"};
  TerminalStopPolicy terminal_stop_policy{TerminalStopPolicy::kGenericStop};
  GoalPlanAdvanceResult plan_advance;
  std::optional<GoalTerminalIntent> terminal_intent;
  std::optional<AutonomyOutcome> inspection_completion;
};

struct GoalAutonomyStep {
  GoalFrame frame;
  AutonomyOutcome outcome;
  bool inspection_active{false};
  bool rolling_active{false};
};

struct GoalFrameActions {
  std::function<void(const GoalStepResult &)> before_autonomy;
  std::function<GoalAutonomyStep(const GoalPlanSnapshot &)> run_autonomy;
  std::function<void(const GoalStepResult &)> after_autonomy;
};

struct GoalFrameResult {
  GoalStepResult planning;
  std::optional<GoalStepResult> autonomy;
  GoalStepResult pending;
  bool pending_advanced{false};
  bool terminal_acked{false};
  std::optional<AutonomyOutcome> inspection_done;
};

struct GoalInterruptResult {
  GoalStepResult step;
  std::optional<GoalTerminalResult> terminal;
};

struct GoalSubmitResult {
  GoalPlanSubmitResult plan;
  std::optional<GoalTerminalResult> preempted;
};

struct GoalResumeActions {
  std::function<void()> release_operator;
  std::function<void()> activate_route;
  std::function<void()> changed;
};

// Transport-free single-thread coordinator for goal planning, retries, and stop-confirmed
// terminal commits. Live local obstacle evidence stays in SCAN/recovery.
class GoalRuntime {
 public:
  GoalRuntime(GoalPlanController &goal_plan, MotionStop &motion_stop,
              GoalTerminalActions actions, NavFsmConfig config = {});

  [[nodiscard]] GoalStepResult advancePlanningCycle(const GoalFrame &frame);
  [[nodiscard]] GoalStepResult handleAutonomyOutcome(const GoalFrame &frame,
                                                     const GoalAutonomyEvent &event);
  [[nodiscard]] GoalStepResult drainPendingCycle(const GoalFrame &frame);
  [[nodiscard]] GoalTerminalResult
  serviceTerminal(const GoalStepResult &result, const std::string &estop_reason = "estop_latched");
  [[nodiscard]] GoalFrameResult
  advanceFrame(const GoalFrame &frame, const GoalFrameActions &actions);
  [[nodiscard]] GoalInterruptResult
  interruptAndService(GoalInterrupt interruption, double steady_now_s,
                      const std::string &estop_reason = "estop_latched");
  [[nodiscard]] GoalSubmitResult
  submitGoal(const GoalPlanRequest &request, const GoalPlanAdmissionContext &admission,
             double steady_now_s);
  [[nodiscard]] CommandAck cancelTask(const GoalCancelRequest &request);
  [[nodiscard]] std::pair<bool, std::string> pauseTask(
      const std::string &task_id, const std::string &request_id, const std::string &reason);
  [[nodiscard]] std::pair<bool, std::string> resumeTask(
      const std::string &task_id, const std::string &request_id, double source_stamp_s,
      GoalPlanAdmissionContext context, GoalResumeActions actions,
      const std::string &blocker = {});
  [[nodiscard]] MotionStopResult interruptRelated(
      GoalInterrupt interruption, double now_s, const std::string &reason,
      std::function<bool()> commit);
  [[nodiscard]] MotionStopResult commitRelated(const GoalStepResult &result,
                                               const std::string &reason,
                                               std::function<bool()> commit);
  [[nodiscard]] GoalStepResult interrupt(GoalInterrupt interruption, double steady_now_s);
  [[nodiscard]] bool replanPending() const;
  [[nodiscard]] bool recovering() const noexcept { return fsm_.recovering(); }
  [[nodiscard]] bool recoveryEnabled() const noexcept { return fsm_.recoveryEnabled(); }
  [[nodiscard]] NavFsmSnapshot snapshot() const;

 private:
  [[nodiscard]] GoalStepResult pause(const std::string &reason);
  [[nodiscard]] static std::optional<NavGoal> activeGoal(const GoalPlanSnapshot &snapshot);
  [[nodiscard]] std::optional<NavGoal> trackedGoal() const;
  [[nodiscard]] bool syncActiveGoal(const GoalFrame &frame, const GoalPlanSnapshot &snap,
                                    const std::optional<NavGoal> &current, GoalStepResult &out,
                                    bool check_wall_time);
  [[nodiscard]] std::optional<GoalStepResult>
  handleGoalReached(const GoalFrame &frame, const GoalAutonomyEvent &event,
                    const GoalPlanSnapshot &current_snapshot);
  [[nodiscard]] std::optional<GoalStepResult>
  handleGoalFailed(const GoalFrame &frame, const GoalAutonomyEvent &event,
                   const GoalPlanSnapshot &current_snapshot);

  void resetRecovery();
  void cancelFsm(const std::optional<NavGoal> &active, double steady_now_s,
                 const std::string &reason);
  void failActive(const NavGoal &goal, double steady_now_s, const std::string &reason,
                  GoalStepResult &out);
  void setTerminal(GoalStepResult &result, lingtu::message::NavigationGoalState state,
                   const std::string &reason, bool invalidate_planning,
                   TerminalStopPolicy stop_policy = TerminalStopPolicy::kGenericStop);
  void adoptTerminal(GoalStepResult &result, GoalTerminalIntent terminal,
                     TerminalStopPolicy stop_policy = TerminalStopPolicy::kGenericStop);

  GoalPlanController &goal_plan_;
  MotionStop &motion_stop_;
  GoalTerminalActions actions_;
  NavFsm fsm_;
  std::optional<GoalReplanTrigger> pending_replan_;
};

}  // namespace lingtu::nav::endpoint
