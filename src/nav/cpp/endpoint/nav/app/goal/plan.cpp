#include "app/goal/plan.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <utility>

#include "app/goal/fsm.hpp"
#include "input/gate.hpp"

namespace lingtu::nav::endpoint {
namespace {

using GoalState = lingtu::message::NavigationGoalState;

bool finiteVec(const nav_kernel::Vec3 &v) noexcept {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool retryableGlobalSearchFailure(const std::string &reason) {
  return reason == "empty_path" || reason == "no_path" || reason == "octomap_no_path" ||
         reason == "global_planner_failed" || reason == "goal_not_reached" ||
         reason == "search_iteration_limit" || reason == "support_disconnected" ||
         reason == "start_pose_blocked" || reason == "start_body_unknown" ||
         reason == "start_body_occupied" || reason == "start_temporary_overlay" ||
         reason == "start_snap_exhausted" || reason == "start_occupied" ||
         reason == "start_unsupported" || reason == "start_temporary_obstacle" ||
         reason == "goal_snap_exhausted" || reason == "start_outside_static_map" ||
         reason == "goal_outside_static_map";
}

GoalPlanSubmitResult validationFailure(std::string reason, bool count_frame_rejection = false,
                                         bool record_frame_error = false) {
  return {false, std::move(reason), true, count_frame_rejection, record_frame_error};
}

std::string gateBlockReason(const GoalPlanAdmissionContext &ctx,
                            const char *mode_prefix = "goal_not_allowed_in_") {
  if (!ctx.motion_allowed) return "estop_latched";
  if (!ctx.hold_reason.empty()) return ctx.hold_reason;
  if (!ctx.autonomy_mode) return std::string{mode_prefix} + ctx.control_mode_name;
  return {};
}

}  // namespace

bool goalPlanInputGapIsRecoverable(const std::string &reason) noexcept {
  return reason == "recovering" || reason == "odom_missing" || reason == "odom_stale" ||
         reason == "odom_future" || reason == "odom_velocity_nonfinite" ||
         reason == "odom_velocity_out_of_bounds" || reason == "tf_missing" ||
         reason == "tf_future" || reason == "tf_stale" || reason == "cloud_missing" ||
         reason == "cloud_future" || reason == "cloud_stale" || localCollisionInputHold(reason) ||
         reason == "traversability_missing" || reason == "traversability_future" ||
         reason == "traversability_stale" || reason == "localization_health_missing" ||
         reason == "localization_health_future" || reason == "localization_health_stale" ||
         reason == "localization_not_tracking" || reason == "localization_unhealthy" ||
         reason == "localization_catastrophic" || reason == "simulation_clock_missing" ||
         reason == "simulation_clock_stale";
}

GoalPlanController::GoalPlanController(GlobalPlanTask::Planner planner, GoalPlanActions actions)
    : task_(std::move(planner)), actions_(std::move(actions)) {
  if (!actions_.preempt_rolling || !actions_.clear_external_inspection ||
      !actions_.current_map_identity || !actions_.publish_status || !actions_.inspection_active ||
      !actions_.inspection_leg_failed || !actions_.inspection_pause ||
      !actions_.inspection_plan_ready || !actions_.activate_path) {
    throw std::invalid_argument("GoalPlanController requires complete actions");
  }
}

std::pair<bool, std::string> GoalPlanController::setTaskSpeedLimit(
    const std::string &task_id, double max_speed_mps, double configured_max_speed_mps) {
  if (!std::isfinite(max_speed_mps) || max_speed_mps <= 0.0 ||
      max_speed_mps > configured_max_speed_mps) {
    return {false, "task_speed_limit_invalid"};
  }
  if (task_id.empty() || !active_ || active_->task_id != task_id) {
    return {false, "task_not_active"};
  }
  active_->target.max_speed_mps = max_speed_mps;
  if (planning_ && planning_->task_id == task_id) {
    planning_->target.max_speed_mps = max_speed_mps;
  }
  if (pending_ && pending_->request.task_id == task_id && pending_->request.target) {
    pending_->request.target->max_speed_mps = max_speed_mps;
  }
  return {true, "task_speed_limit_updated"};
}

GoalPlanSubmitResult GoalPlanController::validateSubmit(
    const GoalPlanRequest &request, const GoalPlanAdmissionContext &context) const {
  if (request.task_id.empty()) return validationFailure("goal_task_id_empty");
  if (request.request_id.empty()) return validationFailure("goal_request_id_empty");
  if (request.origin == GoalPlanOrigin::kExternal && actions_.inspection_active()) {
    return validationFailure("inspection_run_active");
  }
  if (const auto block = gateBlockReason(context); !block.empty()) {
    return validationFailure(block, true, true);
  }
  if (request.expected_map_identity) {
    if (!request.expected_map_identity->valid()) {
      return validationFailure("goal_map_identity_invalid", true, true);
    }
    const GoalPlanMapIdentityResult current_map = actions_.current_map_identity();
    if (!current_map.identity || !current_map.identity->valid()) {
      return validationFailure("goal_map_identity_unavailable", true, true);
    }
    if (!lingtu::nav::plan::sameMapIdentity(*request.expected_map_identity,
                                            *current_map.identity)) {
      return validationFailure("goal_map_identity_mismatch", true, true);
    }
  }
  if (context.autonomy_request_not_before_s > 0.0 &&
      (!std::isfinite(request.source_stamp_s) || request.source_stamp_s <= 0.0 ||
       request.source_stamp_s <= context.autonomy_request_not_before_s)) {
    return validationFailure("goal_predates_autonomy_resume", true, true);
  }
  if (!request.target) {
    return validationFailure(
        request.decode_error.empty() ? "invalid_goal" : request.decode_error, true, true);
  }
  if (!context.planner_map_configured) return validationFailure(context.planner_map_missing_reason);
  if (!context.map_position) {
    return validationFailure(context.odometry_ready ? "map_odom_tf_not_ready"
                                                    : "odometry_not_ready");
  }
  if (!finiteVec(*context.map_position)) return validationFailure("invalid_replan_admission");
  return {true, {}, false, false, false};
}

GoalPlanSubmitResult GoalPlanController::canSubmit(
    const GoalPlanRequest &request, const GoalPlanAdmissionContext &context) const {
  return validateSubmit(request, context);
}

GoalPlanSubmitResult GoalPlanController::submit(const GoalPlanRequest &request,
                                                const GoalPlanAdmissionContext &context) {
  diagnostics_ = {};
  diagnostics_.seen = true;

  const GoalPlanSubmitResult check = validateSubmit(request, context);
  if (!check.accepted) {
    if (request.target) diagnostics_.goal = request.target->position;
    return reject(check.reason, check.count_frame_rejection, check.record_frame_error);
  }
  if (request.origin == GoalPlanOrigin::kExternal) actions_.clear_external_inspection();
  diagnostics_.goal = request.target->position;
  diagnostics_.start = *context.map_position;

  const bool project = !active_ || active_->task_id == request.task_id;
  if (request.origin == GoalPlanOrigin::kExternal && (pending_ || task_.busy())) {
    paused_task_.clear();
    if (task_.busy()) task_.cancel();
    if (pending_) publishPendingTerminal(GoalState::Cancelled, "superseded_by_new_goal");
    // A replan belongs to the still-active path; only its search is superseded.
    if (planning_ && !planning_->is_replan) {
      finishPlanning(GoalState::Cancelled, "superseded_by_new_goal");
    }
    planning_.reset();
    const auto pending_epoch = ++goal_epoch_;
    pending_ = PendingSlot{request, pending_epoch, project, false, 0.0,
                           request.expected_map_identity};
    publishStatus(request.task_id, request.request_id, pending_epoch, GoalState::Planning,
                  "planning_queued", project, request.origin);
    diagnostics_.reason = "planning_queued";
    return {true, "planning_queued", false, false, false};
  }
  if (task_.busy()) return reject("global_planner_busy");
  if (context.rolling_segment_active && !actions_.preempt_rolling("superseded_by_generic_goal")) {
    return reject("segment_preempt_zero_publish_failed", false, true);
  }

  paused_task_.clear();
  auto started = startPlanning(request.task_id, request.request_id, *request.target,
                               request.origin, context, "planning", false, std::nullopt, project,
                               request.source_stamp_s);
  if (started.accepted && planning_) {
    planning_->continue_motion = request.continue_motion;
  }
  return started;
}

GoalPlanSubmitResult GoalPlanController::replanActive(const GoalPlanAdmissionContext &context) {
  diagnostics_ = {};
  diagnostics_.seen = true;

  if (!std::isfinite(context.autonomy_request_not_before_s) ||
      (context.map_position && !finiteVec(*context.map_position))) {
    return reject("invalid_replan_admission");
  }
  if (!active_) return reject("no_active_external_goal");
  if (active_->origin != GoalPlanOrigin::kInspection && actions_.inspection_active()) {
    return reject("inspection_replan_not_supported");
  }
  if (task_.busy()) return reject("global_planner_busy");
  if (const auto block = gateBlockReason(context); !block.empty()) {
    return reject(block, true, true);
  }
  if (!context.map_position) {
    return reject(context.odometry_ready ? "map_odom_tf_not_ready" : "odometry_not_ready");
  }
  diagnostics_.start = *context.map_position;
  diagnostics_.goal = active_->target.position;
  if (!context.planner_map_configured) return reject(context.planner_map_missing_reason);
  if (!active_->map || !active_->map->valid()) {
    return reject("active_goal_map_identity_missing", false, true);
  }

  GoalPlanMapIdentityResult current_map = actions_.current_map_identity();
  if (current_map.identity && current_map.identity->valid() &&
      !lingtu::nav::plan::sameMapIdentity(*active_->map, *current_map.identity)) {
    return reject("active_map_changed_before_replan", false, true);
  }

  return startPlanning(active_->task_id, active_->request_id, active_->target, active_->origin,
                       context, "replanning_after_local_recovery", true, std::nullopt, true,
                       active_->stamp_s);
}

GoalPlanSubmitResult GoalPlanController::startPlanning(
    const std::string &task_id, const std::string &request_id, const GoalPlanTarget &target,
    GoalPlanOrigin origin, const GoalPlanAdmissionContext &context,
    const std::string &planning_reason, bool is_replan,
    std::optional<std::uint64_t> reserved_goal_epoch, bool project_planning_to_navigation_state,
    double source_stamp_s) {
  goal_epoch_ = reserved_goal_epoch ? std::max(goal_epoch_, *reserved_goal_epoch) : goal_epoch_ + 1U;
  GlobalPlanContext plan_ctx;
  plan_ctx.request_id = request_id;
  plan_ctx.start = *context.map_position;
  plan_ctx.goal = target.position;
  plan_ctx.goal_yaw = target.yaw;
  plan_ctx.max_speed_mps = target.max_speed_mps;
  plan_ctx.acceptance_radius_m = target.acceptance_radius_m;
  plan_ctx.goal_epoch = goal_epoch_;
  plan_ctx.frame_epoch = context.frame_epoch;
  plan_ctx.request.start = {plan_ctx.start.x, plan_ctx.start.y, plan_ctx.start.z, context.map_yaw};
  plan_ctx.request.goal = {plan_ctx.goal.x, plan_ctx.goal.y, plan_ctx.goal.z, target.yaw};
  if (const auto current_map = actions_.current_map_identity();
      current_map.identity && current_map.identity->valid()) {
    plan_ctx.request.map_identity = *current_map.identity;
  }
  plan_ctx.local_body = context.body;
  plan_ctx.request.options = (is_replan && active_) ? active_->options : context.planner_options;
  if (target.acceptance_radius_m) {
    plan_ctx.request.options.terminal_goal_xy_tolerance_m = std::min(
        plan_ctx.request.options.terminal_goal_xy_tolerance_m, *target.acceptance_radius_m);
  }
  if (is_replan) {
    plan_ctx.request.temporary_overlay = context.temporary_overlay;
  }

  if (!task_.start(std::move(plan_ctx))) {
    return reject("global_planner_busy");
  }

  if (is_replan) ++replan_attempt_;
  planning_ = PlanningSlot{task_id, request_id, goal_epoch_, origin, target, source_stamp_s,
                           is_replan, project_planning_to_navigation_state, false};
  publishStatus(task_id, request_id, goal_epoch_, GoalState::Planning, planning_reason,
                project_planning_to_navigation_state, origin);
  diagnostics_.reason = planning_reason;
  return {true, is_replan ? "replan_started" : "planning_started", false, false, false};
}

GoalPlanSubmitResult GoalPlanController::resumePending(
    const GoalPlanAdmissionContext &fresh_context, double now_s) {
  diagnostics_ = {};
  diagnostics_.seen = true;

  if (!pending_) return reject("no_pending_plan");
  if (!paused_task_.empty() && paused_task_ == pending_->request.task_id) {
    return reject("task_paused");
  }
  if (task_.busy()) return reject("pending_planner_not_drained");

  auto reject_pending = [this](GoalState state, std::string reason, bool count_frame_rejection,
                               bool record_frame_error) {
    publishPendingTerminal(state, reason);
    pending_.reset();
    return reject(std::move(reason), count_frame_rejection, record_frame_error);
  };

  const auto pending_map = pending_->map ? pending_->map
                                         : (active_ ? active_->map : std::nullopt);
  if (pending_map && pending_map->valid()) {
    const GoalPlanMapIdentityResult current_map = actions_.current_map_identity();
    if (!current_map.identity || !current_map.identity->valid()) {
      diagnostics_.accepted = false;
      diagnostics_.reason = "active_map_unavailable_before_pending_plan";
      return {false, diagnostics_.reason, false, false, true};
    }
    if (!lingtu::nav::plan::sameMapIdentity(*pending_map, *current_map.identity)) {
      return reject_pending(GoalState::Failed, "active_map_changed_before_pending_plan", false,
                            true);
    }
  }

  const PendingSlot &pending = *pending_;
  if (const auto block = gateBlockReason(fresh_context); !block.empty()) {
    return reject_pending(GoalState::Cancelled, block, true, true);
  }
  if (!fresh_context.input_ready && !localCollisionInputHold(fresh_context.input_gate_reason)) {
    const auto reason = inputGateStopReason(fresh_context.input_gate_reason);
    if (goalPlanInputGapIsRecoverable(fresh_context.input_gate_reason)) {
      // Transient sensor gap keeps the queued plan alive for the next frame.
      diagnostics_.accepted = false;
      diagnostics_.reason = reason;
      return {false, reason, false, false, true};
    }
    return reject_pending(GoalState::Failed, reason, false, true);
  }
  if (!std::isfinite(fresh_context.autonomy_request_not_before_s)) {
    return reject_pending(GoalState::Failed, "invalid_replan_admission", false, true);
  }
  if (fresh_context.autonomy_request_not_before_s > 0.0 &&
      (!std::isfinite(pending.request.source_stamp_s) || pending.request.source_stamp_s <= 0.0 ||
       (pending.request.source_stamp_s <= fresh_context.autonomy_request_not_before_s &&
        !(pending.resumed &&
          pending.request.source_stamp_s == fresh_context.autonomy_request_not_before_s)))) {
    return reject_pending(GoalState::Cancelled, "goal_predates_autonomy_resume", true, true);
  }
  if (!pending.request.target) {
    return reject_pending(
        GoalState::Failed,
        pending.request.decode_error.empty() ? "invalid_goal" : pending.request.decode_error, true,
        true);
  }
  diagnostics_.goal = pending.request.target->position;
  if (!fresh_context.map_position) {
    diagnostics_.accepted = false;
    diagnostics_.reason =
        fresh_context.odometry_ready ? "map_odom_tf_not_ready" : "odometry_not_ready";
    return {false, diagnostics_.reason, false, false, false};
  }
  if (!finiteVec(*fresh_context.map_position)) {
    return reject_pending(GoalState::Failed, "invalid_replan_admission", false, true);
  }
  diagnostics_.start = *fresh_context.map_position;
  if (!fresh_context.planner_map_configured) {
    return reject_pending(GoalState::Failed, fresh_context.planner_map_missing_reason, false,
                          false);
  }
  if (now_s < pending.not_before_s) {
    diagnostics_.reason = "planning_waiting";
    return {false, "planning_waiting", false, false, false};
  }
  if (fresh_context.rolling_segment_active &&
      !actions_.preempt_rolling("superseded_by_generic_goal")) {
    return reject_pending(GoalState::Cancelled, "segment_preempt_zero_publish_failed", false,
                          true);
  }

  PendingSlot ready = std::move(*pending_);
  pending_.reset();
  const bool project = !active_ || active_->task_id == ready.request.task_id;
  auto started = startPlanning(ready.request.task_id, ready.request.request_id,
                               *ready.request.target, ready.request.origin, fresh_context,
                               "planning", false, ready.epoch, project,
                               ready.request.source_stamp_s);
  if (started.accepted && planning_) {
    planning_->continue_motion = ready.request.continue_motion;
  }
  return started;
}

GoalPlanAdvanceResult GoalPlanController::advance(const GoalPlanAdvanceContext &context) {
  GoalPlanAdvanceResult out;
  if (!paused_task_.empty()) {
    // Poll only to drain a paused cancelled worker; never activate its late completion.
    (void)task_.poll();
    return out;
  }
  auto completion = task_.poll();
  if (!completion) return out;

  out.completion_consumed = true;
  const auto &res = completion->result;
  diagnostics_ = {};
  diagnostics_.seen = true;
  diagnostics_.start = completion->context.start;
  diagnostics_.goal = completion->context.goal;
  diagnostics_.reached_goal = res.reached_goal;
  diagnostics_.goal_error_m = res.goal_error_m;
  diagnostics_.elapsed_ms = res.elapsed_ms;
  out.elapsed_ms = res.elapsed_ms;
  const bool replan = planning_ && planning_->is_replan;

  auto fail_plan = [&](GoalState state, const std::string &reason, bool leg_failed, bool pause_insp,
                       bool bump_epoch, bool mark_insp) {
    if (replan) {
      const bool insp_failed = state == GoalState::Failed && active_ &&
                               active_->origin == GoalPlanOrigin::kInspection;
      planning_.reset();
      out.terminal_intent = GoalTerminalIntent{state, reason, false, true, insp_failed};
    } else {
      const bool project = !planning_ || planning_->project_state;
      finishPlanning(state, reason);
      if (actions_.inspection_active()) {
        if (leg_failed) actions_.inspection_leg_failed(reason, context.now_s);
        if (pause_insp) actions_.inspection_pause(reason);
      }
      if (bump_epoch && project && active_ && !active_->request_id.empty()) {
        out.terminal_intent =
            GoalTerminalIntent{GoalState::Cancelled, reason, false, true, false};
      }
    }
    if (bump_epoch) {
      ++goal_epoch_;
      task_.cancel();
    }
    out.inspection_status_changed |= mark_insp;
    return out;
  };

  GoalPlanMapIdentityResult current_map;
  if (completion->context.goal_epoch == goal_epoch_ && completion->error.empty() && !res.cancelled) {
    current_map = actions_.current_map_identity();
    out.map_identity_error = current_map.reason;
  }
  std::string stale = globalPlanStaleReason(*completion, goal_epoch_, current_map.identity);
  if (stale.empty() && replan && active_ && active_->map && res.map_identity.valid() &&
      !lingtu::nav::plan::sameMapIdentity(*active_->map, res.map_identity)) {
    stale = "active_map_changed_during_replan";
  }
  if (!stale.empty()) {
    diagnostics_.accepted = false;
    diagnostics_.reason = stale;
    out.counted_failure = true;
    out.record_frame_error = true;
    const bool map_invalidated = stale == "planner_map_identity_missing" ||
                                 stale == "active_map_changed_during_planning" ||
                                 stale == "active_map_changed_during_replan";
    return fail_plan(map_invalidated ? GoalState::Failed : GoalState::Cancelled, stale, true, false,
                     true, false);
  }

  if (!completion->error.empty()) {
    std::cerr << "nav_native: global planner exception: " << completion->error << '\n';
    diagnostics_.reason = "global_planner_exception";
    out.counted_failure = true;
    return fail_plan(GoalState::Failed, diagnostics_.reason, true, false, false, false);
  }

  if (!res.ok || !res.reached_goal) {
    diagnostics_.reason = res.ok
                              ? "goal_not_reached"
                              : (res.failure_reason.empty() ? "global_planner_failed"
                                                            : res.failure_reason);
    diagnostics_.waypoints = res.path.size();
    out.counted_failure = true;
    if (replan) {
      if (!res.cancelled && context.hold_reason.empty() && active_) {
        const auto epoch = planning_->epoch;
        planning_.reset();
        publishStatus(active_->task_id, active_->request_id, epoch, GoalState::PathActive,
                      "replan_waiting", true, active_->origin);
        return out;
      }
      return fail_plan(GoalState::Failed, diagnostics_.reason, true, false, false, false);
    }
    if (planning_ && context.hold_reason.empty() &&
        (completion->timed_out ||
         (!res.cancelled && retryableGlobalSearchFailure(diagnostics_.reason)))) {
      auto retry_map = res.map_identity.valid() ? std::optional{res.map_identity}
                                                : actions_.current_map_identity().identity;
      pending_ = PendingSlot{
          GoalPlanRequest{planning_->task_id, planning_->request_id, planning_->origin,
                          planning_->stamp_s, std::nullopt, planning_->target, {},
                          planning_->continue_motion},
          planning_->epoch, planning_->project_state, false,
          context.now_s + NavFsmConfig{}.backoff_s, std::move(retry_map)};
      finishPlanning(GoalState::Planning, "planning_waiting");
      return out;
    }
    return fail_plan(GoalState::Failed, diagnostics_.reason, true, false, false, false);
  }

  if (!context.hold_reason.empty()) {
    diagnostics_.accepted = false;
    diagnostics_.reason = context.hold_reason;
    return fail_plan(GoalState::Cancelled, diagnostics_.reason, false, true, false, false);
  }

  std::vector<nav_kernel::Vec3> global_path = globalPlanPath(*completion);
  if (global_path.empty()) {
    diagnostics_.reason = "empty_path";
    out.counted_failure = true;
    return fail_plan(GoalState::Failed, diagnostics_.reason, true, false, false, false);
  }

  GoalPlanInspectionDecision inspection_decision;
  if (actions_.inspection_active()) {
    inspection_decision = actions_.inspection_plan_ready(context.now_s);
    if (!inspection_decision.accepted) {
      diagnostics_.accepted = false;
      diagnostics_.reason = inspection_decision.reason.empty() ? "inspection_plan_rejected"
                                                               : inspection_decision.reason;
      return fail_plan(GoalState::Cancelled, diagnostics_.reason, false, false, true, true);
    }
  }

  diagnostics_.waypoints = global_path.size();
  GoalPlanPathActivation activation{
      global_path, completion->context.goal_yaw, inspection_decision.tolerance, res.map_identity,
      context.now_s, completion->context.max_speed_mps, completion->context.acceptance_radius_m,
      completion->context.local_body, std::nullopt, std::nullopt, completion->context.goal};
  // Preserve task speed limits applied while a replan worker was in flight.
  if (replan && active_) {
    activation.max_speed_mps = active_->target.max_speed_mps;
  }
  const auto &opts = completion->context.request.options;
  if (opts.ground_support && std::isfinite(opts.support_height_m) && opts.support_height_m > 0.0 &&
      std::isfinite(opts.support_height_tolerance_m) && opts.support_height_tolerance_m >= 0.0) {
    activation.support_height_m = opts.support_height_m;
    activation.support_height_tolerance_m = opts.support_height_tolerance_m;
  }

  actions_.activate_path(activation);
  if (!replan) {
    completeActive(GoalState::Cancelled, "superseded_by_new_goal");
    replan_attempt_ = 0U;
  }
  const auto p = std::exchange(planning_, std::nullopt);
  const std::string task_id = p ? p->task_id : std::string{};
  const std::string request_id = p ? p->request_id : std::string{};
  const std::uint64_t epoch = p ? p->epoch : 0U;
  const GoalPlanOrigin origin = p ? p->origin : GoalPlanOrigin::kExternal;
  const double stamp_s = p ? p->stamp_s : 0.0;
  paused_task_.clear();
  active_ = ActiveSlot{
      task_id, request_id, epoch, origin,
      GoalPlanTarget{completion->context.goal, completion->context.goal_yaw,
                     activation.max_speed_mps, completion->context.acceptance_radius_m},
      stamp_s, res.map_identity, opts};
  publishStatus(task_id, request_id, epoch, GoalState::PathActive,
                replan ? "path_replanned_after_local_recovery" : "path_active", true, origin);
  diagnostics_.accepted = true;
  diagnostics_.reason = replan ? "replan_accepted" : "accepted";
  out.path_activated = true;
  return out;
}

std::pair<bool, std::string> GoalPlanController::canPause(const std::string &task_id,
                                                          const std::string &request_id) const {
  if (task_id.empty() || request_id.empty()) {
    return {false, task_id.empty() ? "command_task_id_empty" : "command_request_id_empty"};
  }
  const bool pending_match = pending_ && pending_->request.task_id == task_id;
  const bool planning_match = task_.busy() && planning_ && planning_->task_id == task_id;
  const bool active_match = active_ && active_->task_id == task_id;
  if (!pending_match && !planning_match && !active_match) return {false, "task_not_active"};
  if (paused_task_ == task_id) return {false, "task_already_paused"};
  if (task_.busy() && (!planning_match || (active_match && !planning_match))) {
    return {false, "task_not_executing"};
  }
  return {true, "pause_ready"};
}

bool GoalPlanController::applyPause(const std::string &task_id, const std::string &request_id,
                                    const std::string &reason) {
  if (!canPause(task_id, request_id).first) return false;
  const bool planning_match = task_.busy() && planning_ && planning_->task_id == task_id;
  const bool active_match = active_ && active_->task_id == task_id;
  if (planning_match) {
    if (!active_match) {
      pending_ = PendingSlot{
          GoalPlanRequest{planning_->task_id, planning_->request_id, planning_->origin,
                          planning_->stamp_s, std::nullopt, planning_->target, {},
                          planning_->continue_motion},
          planning_->epoch, planning_->project_state, false, 0.0, std::nullopt};
    }
    task_.cancel();
    planning_.reset();
  }
  const std::string pause_reason = reason.empty() ? "operator_pause" : reason;
  std::uint64_t epoch = 0U;
  bool project = true;
  GoalPlanOrigin origin = GoalPlanOrigin::kExternal;
  if (pending_ && pending_->request.task_id == task_id) {
    pending_->request.request_id = request_id;
    epoch = pending_->epoch;
    project = pending_->project_state;
    origin = pending_->request.origin;
  } else if (active_ && active_->task_id == task_id) {
    active_->request_id = request_id;
    epoch = active_->epoch;
    origin = active_->origin;
  } else {
    return false;
  }
  paused_task_ = task_id;
  diagnostics_.seen = true;
  diagnostics_.accepted = true;
  diagnostics_.reached_goal = false;
  diagnostics_.reason = pause_reason;
  publishStatus(task_id, request_id, epoch, GoalState::Paused, pause_reason, project, origin);
  return true;
}

GoalPlanResumeCheck GoalPlanController::canResume(const std::string &task_id,
                                                  const std::string &request_id,
                                                  const GoalPlanAdmissionContext &context) const {
  if (task_id.empty() || request_id.empty()) {
    return {false, task_id.empty() ? "command_task_id_empty" : "command_request_id_empty", false};
  }
  const bool pending_match = pending_ && pending_->request.task_id == task_id;
  const bool active_match = active_ && active_->task_id == task_id;
  if (!pending_match && !active_match) return {false, "task_not_active", false};
  if (paused_task_ != task_id) return {false, "task_not_paused", false};
  if (task_.busy() && active_match) return {false, "task_not_executing", false};

  const bool waiting_replan =
      active_match && active_->origin == GoalPlanOrigin::kExternal &&
      !context.retained_path_ready && context.replan_pending;
  if (const auto block = gateBlockReason(context, "resume_not_allowed_in_"); !block.empty()) {
    return {false, block, waiting_replan};
  }
  if (!context.input_ready) {
    return goalPlanInputGapIsRecoverable(context.input_gate_reason)
               ? GoalPlanResumeCheck{true, "resume_waiting_for_inputs", waiting_replan}
               : GoalPlanResumeCheck{false, inputGateStopReason(context.input_gate_reason),
                                     waiting_replan};
  }
  if (active_match && !context.retained_path_ready && !waiting_replan) {
    return {false,
            context.retained_path_reason.empty() ? "retained_global_path_missing"
                                                 : context.retained_path_reason,
            waiting_replan};
  }
  if (!context.map_position) {
    return {true,
            context.odometry_ready ? "resume_waiting_for_pose" : "resume_waiting_for_odometry",
            waiting_replan};
  }
  if (!context.planner_map_configured) {
    return {false, context.planner_map_missing_reason, waiting_replan};
  }
  if (active_match) {
    if (!active_->map || !active_->map->valid()) {
      return {false, "active_goal_map_identity_missing", waiting_replan};
    }
    const GoalPlanMapIdentityResult current_map = actions_.current_map_identity();
    if (!current_map.identity || !current_map.identity->valid()) {
      return {true, "resume_waiting_for_map", waiting_replan};
    }
    if (!lingtu::nav::plan::sameMapIdentity(*active_->map, *current_map.identity)) {
      return {false, "active_map_changed_before_resume", waiting_replan};
    }
  }
  return {true, "resume_ready", waiting_replan};
}

bool GoalPlanController::applyResume(const std::string &task_id, const std::string &request_id,
                                     double resume_source_stamp_s, bool waiting_for_replan) {
  if (paused_task_.empty() || paused_task_ != task_id) return false;
  std::uint64_t epoch = 0U;
  GoalPlanOrigin origin = GoalPlanOrigin::kExternal;
  bool project = true;
  GoalState state = GoalState::PathActive;
  bool pending_match = false;
  if (pending_ && pending_->request.task_id == task_id) {
    pending_match = true;
    pending_->request.request_id = request_id;
    pending_->request.source_stamp_s = resume_source_stamp_s;
    pending_->resumed = true;
    epoch = pending_->epoch;
    origin = pending_->request.origin;
    project = pending_->project_state;
    state = GoalState::Planning;
  } else if (active_ && active_->task_id == task_id) {
    active_->request_id = request_id;
    epoch = active_->epoch;
    origin = active_->origin;
  } else {
    return false;
  }
  paused_task_.clear();
  diagnostics_.seen = true;
  diagnostics_.accepted = true;
  diagnostics_.reached_goal = false;
  diagnostics_.reason =
      pending_match ? "planning_queued" : (waiting_for_replan ? "replan_waiting" : "path_resumed");
  publishStatus(task_id, request_id, epoch, state, diagnostics_.reason, project, origin);
  return true;
}

std::pair<bool, std::string> GoalPlanController::cancelPending(const std::string &task_id,
                                                               const std::string &request_id,
                                                               const std::string &reason) {
  if (task_id.empty() || request_id.empty()) {
    return {false, task_id.empty() ? "command_task_id_empty" : "command_request_id_empty"};
  }
  if (!pending_ || pending_->request.task_id != task_id) return {false, "task_not_pending"};

  const auto cancelled = std::exchange(pending_, std::nullopt);
  if (paused_task_ == task_id) paused_task_.clear();
  publishStatus(task_id, request_id, cancelled->epoch, GoalState::Cancelled,
                reason.empty() ? "operator_cancel" : reason, cancelled->project_state,
                cancelled->request.origin);
  return {true, "cancel_ready"};
}

std::pair<bool, std::string> GoalPlanController::cancelReplacementPlanning(
    const std::string &task_id, const std::string &request_id, const std::string &reason) {
  if (task_id.empty() || request_id.empty()) {
    return {false, task_id.empty() ? "command_task_id_empty" : "command_request_id_empty"};
  }
  if (!task_.busy() || !planning_ || planning_->task_id != task_id) {
    return {false, "task_not_planning"};
  }
  if (planning_->is_replan || !active_ || active_->task_id == task_id || planning_->project_state) {
    return {false, "task_not_replacement_planning"};
  }

  const auto cancelled = std::exchange(planning_, std::nullopt);
  task_.cancel();
  ++goal_epoch_;
  if (paused_task_ == task_id) paused_task_.clear();
  publishStatus(task_id, request_id, cancelled->epoch, GoalState::Cancelled,
                reason.empty() ? "operator_cancel" : reason, false, cancelled->origin);
  return {true, "cancel_ready"};
}

void GoalPlanController::abortAll(const std::string &reason,
                                  bool project_planning_to_navigation_state) {
  const auto old_planning = std::exchange(planning_, std::nullopt);
  const auto old_pending = std::exchange(pending_, std::nullopt);
  const auto old_active = std::exchange(active_, std::nullopt);
  replan_attempt_ = 0U;
  invalidateForHold(reason, false);

  if (old_planning) {
    publishStatus(old_planning->task_id, old_planning->request_id, old_planning->epoch,
                  GoalState::Cancelled, reason, project_planning_to_navigation_state,
                  old_planning->origin);
  }
  if (old_pending) {
    publishStatus(old_pending->request.task_id, old_pending->request.request_id,
                  old_pending->epoch, GoalState::Cancelled, reason, old_pending->project_state,
                  old_pending->request.origin);
  }
  if (old_active) {
    publishStatus(old_active->task_id, old_active->request_id, old_active->epoch,
                  GoalState::Cancelled, reason, true, old_active->origin);
  }
}

void GoalPlanController::abortPlanning(const std::string &reason,
                                       bool project_planning_to_navigation_state) {
  const auto old_planning = std::exchange(planning_, std::nullopt);
  const auto old_pending = std::exchange(pending_, std::nullopt);
  invalidateForHold(reason, false);

  if (old_planning) {
    publishStatus(old_planning->task_id, old_planning->request_id, old_planning->epoch,
                  GoalState::Cancelled, reason, project_planning_to_navigation_state,
                  old_planning->origin);
  }
  if (old_pending) {
    publishStatus(old_pending->request.task_id, old_pending->request.request_id,
                  old_pending->epoch, GoalState::Cancelled, reason, old_pending->project_state,
                  old_pending->request.origin);
  }
}

void GoalPlanController::failAll(const std::string &reason) {
  completeActive(GoalState::Failed, reason);
  abortPlanning(reason, true);
}

void GoalPlanController::completeActive(GoalState state, const std::string &reason) {
  if (!lingtu::message::isTerminalNavigationGoalState(state)) {
    throw std::invalid_argument("terminal active status must be terminal");
  }
  const auto old_active = std::exchange(active_, std::nullopt);
  paused_task_.clear();
  replan_attempt_ = 0U;
  diagnostics_.seen = true;
  diagnostics_.accepted = state == GoalState::Reached;
  diagnostics_.reached_goal = state == GoalState::Reached;
  diagnostics_.reason = reason;
  if (old_active) {
    publishStatus(old_active->task_id, old_active->request_id, old_active->epoch, state, reason,
                  true, old_active->origin);
  }
}

void GoalPlanController::applyTerminal(const GoalTerminalIntent &intent) {
  if (!intent.invalidate_planning) {
    completeActive(intent.state, intent.reason);
  } else if (intent.state == GoalState::Failed) {
    failAll(intent.reason);
  } else {
    abortAll(intent.reason, intent.project_planning_to_navigation_state);
  }
}

void GoalPlanController::invalidateForHold(const std::string &reason) {
  invalidateForHold(reason, true);
}

void GoalPlanController::invalidateForHold(const std::string &reason, bool close_pending_now) {
  ++goal_epoch_;
  task_.cancel();
  if (close_pending_now) publishPendingTerminal(GoalState::Cancelled, reason);
  pending_.reset();
  paused_task_.clear();
  if (planning_) planning_->is_replan = false;
  diagnostics_.seen = true;
  diagnostics_.accepted = false;
  diagnostics_.reached_goal = false;
  diagnostics_.reason = reason;
}

void GoalPlanController::finishPlanning(GoalState state, const std::string &reason) {
  if (!planning_) return;
  publishStatus(planning_->task_id, planning_->request_id, planning_->epoch, state, reason,
                planning_->project_state, planning_->origin);
  planning_.reset();
}

void GoalPlanController::publishPendingTerminal(GoalState state, const std::string &reason) {
  if (!pending_) return;
  publishStatus(pending_->request.task_id, pending_->request.request_id, pending_->epoch, state,
                reason, pending_->project_state, pending_->request.origin);
}

GoalPlanSnapshot GoalPlanController::snapshot() const {
  GoalPlanSnapshot out;
  out.goal_epoch = goal_epoch_;
  if (planning_) {
    out.planning_task_id = planning_->task_id;
    out.planning_request_id = planning_->request_id;
    out.planning_goal_epoch = planning_->epoch;
    out.planning_origin = planning_->origin;
    out.replan_in_progress = planning_->is_replan && task_.busy();
    out.replacement_plan_in_progress =
        task_.busy() && !planning_->is_replan && active_ && planning_->task_id != active_->task_id;
  }
  out.replan_attempt = replan_attempt_;
  out.pending_plan_queued = pending_.has_value();
  if (pending_) {
    out.pending_task_id = pending_->request.task_id;
    out.pending_request_id = pending_->request.request_id;
    out.pending_goal_epoch = pending_->epoch;
    out.pending_origin = pending_->request.origin;
  }
  if (active_) {
    out.active_task_id = active_->task_id;
    out.active_request_id = active_->request_id;
    out.active_goal_epoch = active_->epoch;
    out.active_origin = active_->origin;
    out.active_map_identity = active_->map;
  }
  out.active_paused = !paused_task_.empty();
  out.paused_task_id = paused_task_;
  out.busy = task_.busy();
  out.diagnostics = diagnostics_;
  return out;
}

GoalPlanSubmitResult GoalPlanController::reject(std::string reason, bool count_frame_rejection,
                                                bool record_frame_error) {
  diagnostics_.accepted = false;
  diagnostics_.reached_goal = false;
  diagnostics_.reason = reason;
  return {false, std::move(reason), true, count_frame_rejection, record_frame_error};
}

void GoalPlanController::publishStatus(const std::string &task_id, const std::string &request_id,
                                       std::uint64_t goal_epoch, GoalState state,
                                       const std::string &reason, bool project_to_navigation_state,
                                       GoalPlanOrigin origin) {
  if (!task_id.empty() && !request_id.empty()) {
    actions_.publish_status(
        {task_id, request_id, goal_epoch, state, reason, project_to_navigation_state, origin});
  }
}

}  // namespace lingtu::nav::endpoint
