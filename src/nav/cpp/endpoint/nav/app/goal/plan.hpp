#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "app/goal/task.hpp"
#include "input/active/identity.hpp"
#include "message/protocol/navigation.hpp"

namespace lingtu::nav::endpoint {

enum class GoalPlanOrigin {
  kExternal,
  kInspection,
};

struct GoalPlanTarget {
  nav_kernel::Vec3 position{};
  std::optional<double> yaw;
  std::optional<double> max_speed_mps{};
  std::optional<double> acceptance_radius_m{};
};

struct GoalPlanRequest {
  std::string task_id;
  std::string request_id;
  GoalPlanOrigin origin{GoalPlanOrigin::kExternal};
  double source_stamp_s{0.0};
  std::optional<lingtu::nav::plan::MapIdentity> expected_map_identity;
  std::optional<GoalPlanTarget> target;
  std::string decode_error;
  // Activate the replacement path while the previous task keeps moving,
  // instead of stopping first. A failed replacement leaves the previous path active.
  bool continue_motion{false};
};

struct GoalPlanAdmissionContext {
  bool motion_allowed{false};
  std::string hold_reason{};
  bool autonomy_mode{false};
  std::string control_mode_name{"autonomy"};
  double autonomy_request_not_before_s{0.0};
  std::optional<nav_kernel::Vec3> map_position;
  std::optional<double> map_yaw;
  bool odometry_ready{false};
  bool input_ready{true};
  std::string input_gate_reason;
  bool retained_path_ready{true};
  std::string retained_path_reason{"retained_global_path_missing"};
  bool planner_map_configured{false};
  std::string planner_map_missing_reason{"active_octomap_not_configured"};
  std::uint64_t frame_epoch{0U};
  bool rolling_segment_active{false};
  lingtu::nav::plan::GlobalPlannerOptions planner_options{};
  lingtu::nav::plan::GlobalPlanTemporaryOverlay temporary_overlay{};
  bool replan_pending{false};
  std::shared_ptr<const lingtu::nav::collision::Body> body{};
};

struct GoalPlanAdvanceContext {
  std::uint64_t frame_epoch{0U};
  std::string hold_reason{};
  double now_s{0.0};
};

struct GoalPlanStatus {
  std::string task_id;
  std::string request_id;
  std::uint64_t goal_epoch{0U};
  lingtu::message::NavigationGoalState state{lingtu::message::NavigationGoalState::Failed};
  std::string reason;
  bool project_to_navigation_state{true};
  GoalPlanOrigin origin{GoalPlanOrigin::kExternal};
};

struct GoalPlanPathTolerance {
  double position_m{0.0};
  double yaw_rad{0.0};
};

struct GoalPlanInspectionDecision {
  bool accepted{true};
  std::string reason;
  std::optional<GoalPlanPathTolerance> tolerance;
};

struct GoalPlanPathActivation {
  std::vector<nav_kernel::Vec3> path;
  std::optional<double> goal_yaw;
  std::optional<GoalPlanPathTolerance> tolerance;
  std::optional<lingtu::nav::plan::MapIdentity> map_identity;
  double stamp_s{0.0};
  std::optional<double> max_speed_mps{};
  std::optional<double> acceptance_radius_m{};
  std::shared_ptr<const lingtu::nav::collision::Body> body{};
  std::optional<double> support_height_m{};
  std::optional<double> support_height_tolerance_m{};
  std::optional<nav_kernel::Vec3> requested_goal;
};

struct GoalPlanDiagnostics {
  bool seen{false};
  bool accepted{false};
  bool reached_goal{false};
  std::string reason{"no_goal_received"};
  std::size_t waypoints{0U};
  double goal_error_m{-1.0};
  double elapsed_ms{0.0};
  nav_kernel::Vec3 start{};
  nav_kernel::Vec3 goal{};
};

struct GoalPlanActions {
  std::function<bool(const std::string &)> preempt_rolling;
  std::function<void()> clear_external_inspection;
  std::function<GoalPlanMapIdentityResult()> current_map_identity;
  std::function<void(const GoalPlanStatus &)> publish_status;
  std::function<bool()> inspection_active;
  std::function<void(const std::string &, double)> inspection_leg_failed;
  std::function<void(const std::string &)> inspection_pause;
  std::function<GoalPlanInspectionDecision(double)> inspection_plan_ready;
  std::function<void(const GoalPlanPathActivation &)> activate_path;
};

struct GoalTerminalIntent {
  lingtu::message::NavigationGoalState state{lingtu::message::NavigationGoalState::Cancelled};
  std::string reason;
  bool invalidate_planning{false};
  bool project_planning_to_navigation_state{true};
  bool inspection_failed{false};
};

struct GoalPlanSubmitResult {
  bool accepted{false};
  std::string reason;
  bool counted_failure{false};
  bool count_frame_rejection{false};
  bool record_frame_error{false};
};

struct GoalPlanAdvanceResult {
  bool completion_consumed{false};
  bool counted_failure{false};
  bool record_frame_error{false};
  bool path_activated{false};
  bool inspection_status_changed{false};
  std::optional<GoalTerminalIntent> terminal_intent;
  double elapsed_ms{0.0};
  std::string map_identity_error;
};

struct GoalPlanResumeCheck {
  bool accepted{false};
  std::string reason;
  bool waiting_for_replan{false};
};

struct GoalPlanSnapshot {
  std::uint64_t goal_epoch{0U};
  std::string planning_task_id;
  std::string planning_request_id;
  std::uint64_t planning_goal_epoch{0U};
  std::optional<GoalPlanOrigin> planning_origin;
  bool replan_in_progress{false};
  bool replacement_plan_in_progress{false};
  std::uint64_t replan_attempt{0U};
  bool pending_plan_queued{false};
  std::string pending_task_id;
  std::string pending_request_id;
  std::uint64_t pending_goal_epoch{0U};
  std::optional<GoalPlanOrigin> pending_origin;
  std::string active_task_id;
  std::string active_request_id;
  std::uint64_t active_goal_epoch{0U};
  std::optional<GoalPlanOrigin> active_origin;
  bool active_paused{false};
  std::string paused_task_id;
  std::optional<lingtu::nav::plan::MapIdentity> active_map_identity;
  bool busy{false};
  GoalPlanDiagnostics diagnostics;
};

[[nodiscard]] inline bool goalPlanAcceptsReplanTrigger(const GoalPlanSnapshot &snapshot) noexcept {
  return !snapshot.active_paused && !snapshot.busy && !snapshot.pending_plan_queued;
}

[[nodiscard]] bool goalPlanInputGapIsRecoverable(const std::string &reason) noexcept;

class GoalPlanController {
 public:
  GoalPlanController(GlobalPlanTask::Planner planner, GoalPlanActions actions);

  [[nodiscard]] GoalPlanSubmitResult canSubmit(const GoalPlanRequest &request,
                                               const GoalPlanAdmissionContext &context) const;
  [[nodiscard]] GoalPlanSubmitResult submit(const GoalPlanRequest &request,
                                            const GoalPlanAdmissionContext &context);
  [[nodiscard]] GoalPlanSubmitResult replanActive(const GoalPlanAdmissionContext &context);
  [[nodiscard]] GoalPlanSubmitResult resumePending(const GoalPlanAdmissionContext &fresh_context,
                                                   double now_s);
  [[nodiscard]] GoalPlanAdvanceResult advance(const GoalPlanAdvanceContext &context);
  [[nodiscard]] std::pair<bool, std::string>
  canPause(const std::string &task_id, const std::string &request_id) const;
  [[nodiscard]] bool applyPause(const std::string &task_id, const std::string &request_id,
                                const std::string &reason);
  [[nodiscard]] GoalPlanResumeCheck canResume(const std::string &task_id,
                                                const std::string &request_id,
                                                const GoalPlanAdmissionContext &context) const;
  [[nodiscard]] bool applyResume(const std::string &task_id, const std::string &request_id,
                                 double resume_source_stamp_s, bool waiting_for_replan);
  [[nodiscard]] std::pair<bool, std::string> cancelPending(const std::string &task_id,
                                                           const std::string &request_id,
                                                           const std::string &reason);
  [[nodiscard]] std::pair<bool, std::string> cancelReplacementPlanning(const std::string &task_id,
                                                                       const std::string &request_id,
                                                                       const std::string &reason);
  void abortAll(const std::string &reason, bool project_planning_to_navigation_state = true);
  void failAll(const std::string &reason);
  void completeActive(lingtu::message::NavigationGoalState state, const std::string &reason);
  void applyTerminal(const GoalTerminalIntent &intent);
  [[nodiscard]] std::pair<bool, std::string> setTaskSpeedLimit(
      const std::string &task_id, double max_speed_mps, double configured_max_speed_mps);
  void invalidateForHold(const std::string &reason);
  [[nodiscard]] GoalPlanSnapshot snapshot() const;

 private:
  struct PlanningSlot {
    std::string task_id;
    std::string request_id;
    std::uint64_t epoch{0U};
    GoalPlanOrigin origin{GoalPlanOrigin::kExternal};
    GoalPlanTarget target{};
    double stamp_s{0.0};
    bool is_replan{false};
    bool project_state{true};
    bool continue_motion{false};
  };

  struct ActiveSlot {
    std::string task_id;
    std::string request_id;
    std::uint64_t epoch{0U};
    GoalPlanOrigin origin{GoalPlanOrigin::kExternal};
    GoalPlanTarget target{};
    double stamp_s{0.0};
    std::optional<lingtu::nav::plan::MapIdentity> map;
    lingtu::nav::plan::GlobalPlannerOptions options{};
  };

  struct PendingSlot {
    GoalPlanRequest request;
    std::uint64_t epoch{0U};
    bool project_state{false};
    bool resumed{false};
    double not_before_s{0.0};
    std::optional<lingtu::nav::plan::MapIdentity> map;
  };

  [[nodiscard]] GoalPlanSubmitResult validateSubmit(const GoalPlanRequest &request,
                                                    const GoalPlanAdmissionContext &context) const;
  [[nodiscard]] GoalPlanSubmitResult reject(std::string reason, bool count_frame_rejection = false,
                                            bool record_frame_error = false);
  void publishStatus(const std::string &task_id, const std::string &request_id,
                     std::uint64_t goal_epoch, lingtu::message::NavigationGoalState state,
                     const std::string &reason, bool project_to_navigation_state = true,
                     GoalPlanOrigin origin = GoalPlanOrigin::kExternal);
  void abortPlanning(const std::string &reason, bool project_planning_to_navigation_state = true);
  [[nodiscard]] GoalPlanSubmitResult
  startPlanning(const std::string &task_id, const std::string &request_id,
                const GoalPlanTarget &target, GoalPlanOrigin origin,
                const GoalPlanAdmissionContext &context, const std::string &planning_reason,
                bool is_replan, std::optional<std::uint64_t> reserved_goal_epoch = std::nullopt,
                bool project_planning_to_navigation_state = true, double source_stamp_s = 0.0);
  void invalidateForHold(const std::string &reason, bool close_pending_now);
  void finishPlanning(lingtu::message::NavigationGoalState state, const std::string &reason);
  void publishPendingTerminal(lingtu::message::NavigationGoalState state,
                              const std::string &reason);

  GlobalPlanTask task_;
  GoalPlanActions actions_;
  std::uint64_t goal_epoch_{0U};
  std::optional<PlanningSlot> planning_;
  std::optional<ActiveSlot> active_;
  std::optional<PendingSlot> pending_;
  std::string paused_task_;
  std::uint64_t replan_attempt_{0U};
  GoalPlanDiagnostics diagnostics_;
};

}  // namespace lingtu::nav::endpoint
