#include "app/goal/runtime.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "input/gate.hpp"

namespace lingtu::nav::endpoint {
namespace {

using GoalState = lingtu::message::NavigationGoalState;

bool validTime(double t) noexcept { return std::isfinite(t) && t >= 0.0; }

bool validPosition(const nav_kernel::Vec3 &p) noexcept {
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

bool hasGoalId(const std::string &task_id, const std::string &request_id,
               std::uint64_t epoch) noexcept {
  return !task_id.empty() && !request_id.empty() && epoch != 0U;
}

bool partialActiveId(const GoalPlanSnapshot &s) noexcept {
  return !s.active_task_id.empty() || !s.active_request_id.empty() || s.active_goal_epoch != 0U ||
         s.active_map_identity.has_value();
}

bool sameMap(const std::optional<lingtu::nav::plan::MapIdentity> &lhs,
             const std::optional<lingtu::nav::plan::MapIdentity> &rhs) {
  return lhs && rhs && lhs->valid() && rhs->valid() &&
         lingtu::nav::plan::sameMapIdentity(*lhs, *rhs);
}

bool sameGoalIds(const GoalPlanSnapshot &lhs, const GoalPlanSnapshot &rhs) noexcept {
  return hasGoalId(lhs.active_task_id, lhs.active_request_id, lhs.active_goal_epoch) &&
         lhs.active_task_id == rhs.active_task_id &&
         lhs.active_request_id == rhs.active_request_id &&
         lhs.active_goal_epoch == rhs.active_goal_epoch;
}

bool sameActiveGoal(const GoalPlanSnapshot &lhs, const GoalPlanSnapshot &rhs) {
  return sameGoalIds(lhs, rhs) && lhs.active_origin && rhs.active_origin &&
         lhs.active_origin == rhs.active_origin &&
         sameMap(lhs.active_map_identity, rhs.active_map_identity);
}

bool planUnstable(const GoalPlanSnapshot &s) noexcept {
  return s.busy || s.replan_in_progress || s.replacement_plan_in_progress;
}

bool triggerMatchesSnapshot(const GoalReplanTrigger &trigger, const GoalPlanSnapshot &snapshot) {
  return trigger.goal.valid() && trigger.goal.task_id == snapshot.active_task_id &&
         trigger.goal.request_id == snapshot.active_request_id &&
         trigger.goal.goal_epoch == snapshot.active_goal_epoch && snapshot.active_map_identity &&
         snapshot.active_map_identity->valid() &&
         lingtu::nav::plan::sameMapIdentity(trigger.goal.map_identity,
                                            *snapshot.active_map_identity);
}

bool validReplanTrigger(const GoalReplanTrigger &trigger) noexcept {
  switch (trigger.kind) {
    case GoalReplanTriggerKind::kLocalPlanningBlocked:
      return trigger.blocked_point.has_value() && trigger.obstacle_generation != 0U;
    case GoalReplanTriggerKind::kUnlocatedBlocked:
    case GoalReplanTriggerKind::kRecoveryDone:
      return true;
  }
  return false;
}

std::string interruptionReason(GoalInterrupt interruption) {
  switch (interruption) {
    case GoalInterrupt::kNewGoal: return "superseded_by_new_goal";
    case GoalInterrupt::kCancel: return "cancelled";
    case GoalInterrupt::kStop: return "stopped";
    case GoalInterrupt::kEstop: return "estop_latched";
    case GoalInterrupt::kShutdown: return "navd_shutdown";
    case GoalInterrupt::kOperatorTakeover: return "operator_takeover";
    case GoalInterrupt::kControlHold: return "control_hold";
    case GoalInterrupt::kInspectionPause: return "inspection_pause_requested";
    case GoalInterrupt::kInspectionCancel: return "inspection_cancel_requested";
    case GoalInterrupt::kMapDrift: return "map_drift";
  }
  return "control_hold";
}

}  // namespace

GoalRuntime::GoalRuntime(GoalPlanController &goal_plan, MotionStop &motion_stop,
                         GoalTerminalActions actions, NavFsmConfig config)
    : goal_plan_(goal_plan),
      motion_stop_(motion_stop),
      actions_(std::move(actions)),
      fsm_(config) {
  if (!actions_.report_error || !actions_.pause_inspection || !actions_.sync_goal_diagnostics) {
    throw std::invalid_argument("GoalRuntime requires terminal actions");
  }
}

GoalFrameResult GoalRuntime::advanceFrame(const GoalFrame &frame, const GoalFrameActions &actions) {
  if (!actions.before_autonomy || !actions.run_autonomy || !actions.after_autonomy) {
    throw std::invalid_argument("GoalRuntime requires complete frame actions");
  }

  GoalFrameResult out;
  auto finish_step = [&](const GoalStepResult &step) {
    if (!step.terminal_intent) return;
    const GoalTerminalResult term = serviceTerminal(step);
    out.terminal_acked |= term.delivery_acknowledged;
    if (term.delivery_acknowledged && step.inspection_completion) {
      out.inspection_done = step.inspection_completion;
    }
  };

  out.planning = advancePlanningCycle(frame);
  finish_step(out.planning);
  actions.before_autonomy(out.planning);

  if (!out.planning.terminal_intent && !out.planning.zero_kept_fresh) {
    const GoalPlanSnapshot pre = goal_plan_.snapshot();
    const GoalAutonomyStep step = actions.run_autonomy(pre);
    GoalStepResult outcome = handleAutonomyOutcome(
        step.frame, GoalAutonomyEvent{step.outcome, pre, step.inspection_active, step.rolling_active});
    out.autonomy = outcome;
    actions.after_autonomy(outcome);
    finish_step(outcome);
  }

  out.pending = drainPendingCycle(frame);
  out.pending_advanced = true;
  finish_step(out.pending);
  return out;
}

GoalInterruptResult GoalRuntime::interruptAndService(GoalInterrupt interruption,
                                                     double steady_now_s,
                                                     const std::string &estop_reason) {
  GoalInterruptResult out;
  out.step = interrupt(interruption, steady_now_s);
  if (out.step.terminal_intent) out.terminal = serviceTerminal(out.step, estop_reason);
  return out;
}

GoalSubmitResult GoalRuntime::submitGoal(const GoalPlanRequest &request,
                                         const GoalPlanAdmissionContext &admission,
                                         double steady_now_s) {
  GoalSubmitResult out;
  const GoalPlanSnapshot before = goal_plan_.snapshot();
  const bool has_existing = !before.active_task_id.empty() || !before.planning_task_id.empty() ||
                            before.pending_plan_queued;
  if (request.origin == GoalPlanOrigin::kExternal && !request.continue_motion &&
      (has_existing || fsm_.attemptActive())) {
    if (!goal_plan_.canSubmit(request, admission).accepted) {
      out.plan = goal_plan_.submit(request, admission);
      return out;
    }
    cancelFsm(activeGoal(before), steady_now_s, "superseded_by_new_goal");
    if (has_existing) {
      const MotionStopResult stopped =
          motion_stop_.commitGoalTerminalAfterStop("superseded_by_new_goal");
      if (!stopped.accepted) {
        const std::string failure = "goal_terminal_stop_unconfirmed:" + stopped.reason;
        actions_.pause_inspection(failure);
        actions_.report_error(failure);
        out.preempted = GoalTerminalResult{false, false, stopped.reason};
        out.plan = {false, "goal_terminal_pending", false, false, false};
        return out;
      }
      goal_plan_.abortAll("superseded_by_new_goal", true);
      actions_.sync_goal_diagnostics();
      out.preempted = GoalTerminalResult{true, true, "goal_terminal_acknowledged"};
    }
  }
  out.plan = goal_plan_.submit(request, admission);
  return out;
}

CommandAck GoalRuntime::cancelTask(const GoalCancelRequest &request) {
  if (request.task_id.empty()) return {false, "command_task_id_empty"};
  if (request.cancel_request_id.empty()) return {false, "command_request_id_empty"};

  const GoalPlanSnapshot snap = goal_plan_.snapshot();
  if (request.task_id == snap.pending_task_id) {
    const auto [ok, reason] =
        goal_plan_.cancelPending(request.task_id, request.cancel_request_id, request.reason);
    return {ok, ok ? "cancel_requested" : reason};
  }
  if (request.task_id == snap.planning_task_id && snap.replacement_plan_in_progress) {
    const auto [ok, reason] = goal_plan_.cancelReplacementPlanning(
        request.task_id, request.cancel_request_id, request.reason);
    return {ok, ok ? "cancel_requested" : reason};
  }
  if (request.task_id == snap.active_task_id || request.task_id == snap.planning_task_id) {
    const auto serviced = serviceTerminal(interrupt(GoalInterrupt::kCancel, request.steady_now_s));
    return {serviced.action_committed,
            serviced.action_committed ? "cancel_requested" : serviced.reason};
  }
  return {false, "task_not_active"};
}

std::pair<bool, std::string> GoalRuntime::pauseTask(const std::string &task_id,
                                                    const std::string &request_id,
                                                    const std::string &reason) {
  const auto check = goal_plan_.canPause(task_id, request_id);
  if (!check.first) return check;
  const auto stopped = motion_stop_.pauseTask();
  if (!stopped.accepted) return {false, stopped.reason};
  (void)goal_plan_.applyPause(task_id, request_id, reason);
  return {true, stopped.reason};
}

std::pair<bool, std::string> GoalRuntime::resumeTask(
    const std::string &task_id, const std::string &request_id, double source_stamp_s,
    GoalPlanAdmissionContext context, GoalResumeActions actions, const std::string &blocker) {
  if (!blocker.empty()) return {false, blocker};
  const auto paused = goal_plan_.snapshot();
  if (paused.paused_task_id != task_id) return {false, "task_not_active"};
  if (!paused.active_paused) return {false, "task_not_paused"};
  context.hold_reason.clear();
  context.autonomy_request_not_before_s =
      std::max(context.autonomy_request_not_before_s, source_stamp_s);
  const GoalPlanResumeCheck check = goal_plan_.canResume(task_id, request_id, context);
  if (!check.accepted) return {false, check.reason};
  const auto stopped = motion_stop_.resumeTask(source_stamp_s);
  if (!stopped.accepted) return {false, stopped.reason};
  actions.release_operator();
  (void)goal_plan_.applyResume(task_id, request_id, context.autonomy_request_not_before_s,
                               check.waiting_for_replan);
  if (goal_plan_.snapshot().active_task_id == task_id && !replanPending()) {
    actions.activate_route();
  }
  actions.changed();
  return {true, stopped.reason};
}

MotionStopResult GoalRuntime::interruptRelated(GoalInterrupt interruption, double now_s,
                                               const std::string &reason,
                                               std::function<bool()> commit) {
  return commitRelated(interrupt(interruption, now_s), reason, std::move(commit));
}

GoalTerminalResult GoalRuntime::serviceTerminal(const GoalStepResult &runtime_result,
                                                const std::string &estop_reason) {
  if (!runtime_result.terminal_intent) return {false, false, "goal_terminal_missing"};

  const GoalTerminalIntent &intent = *runtime_result.terminal_intent;
  if (runtime_result.terminal_stop_policy == TerminalStopPolicy::kReached) {
    goal_plan_.applyTerminal(intent);
    actions_.sync_goal_diagnostics();
    return {true, true, "goal_terminal_acknowledged"};
  }

  MotionStopResult stopped;
  switch (runtime_result.terminal_stop_policy) {
    case TerminalStopPolicy::kReached: break;
    case TerminalStopPolicy::kStop: stopped = motion_stop_.stopWithoutCommit(); break;
    case TerminalStopPolicy::kCancel: stopped = motion_stop_.cancelWithoutCommit(); break;
    case TerminalStopPolicy::kEstop: stopped = motion_stop_.estopWithoutCommit(estop_reason); break;
    case TerminalStopPolicy::kShutdown: {
      const bool ok = motion_stop_.shutdown("navd_shutdown");
      stopped = {ok, ok ? "navd_shutdown" : "shutdown_zero_publish_failed"};
      break;
    }
    case TerminalStopPolicy::kGenericStop:
      stopped = motion_stop_.commitGoalTerminalAfterStop(intent.reason);
      break;
  }

  if (!stopped.accepted) {
    const std::string failure = "goal_terminal_stop_unconfirmed:" + stopped.reason;
    actions_.pause_inspection(failure);
    actions_.report_error(failure);
    return {false, false, stopped.reason};
  }
  goal_plan_.applyTerminal(intent);
  actions_.sync_goal_diagnostics();
  return {true, true, "goal_terminal_acknowledged"};
}

MotionStopResult GoalRuntime::commitRelated(const GoalStepResult &result, const std::string &reason,
                                            std::function<bool()> commit) {
  const auto &intent = result.terminal_intent;
  const MotionStopResult stopped =
      motion_stop_.commitGoalTerminalAfterStop(intent ? intent->reason : reason);
  if (!stopped.accepted) return stopped;
  if (intent) goal_plan_.applyTerminal(*intent);
  if (!commit()) return {false, "inspection_state_commit_failed"};
  if (intent) actions_.sync_goal_diagnostics();
  return stopped;
}

std::optional<NavGoal> GoalRuntime::activeGoal(const GoalPlanSnapshot &snap) {
  if (!hasGoalId(snap.active_task_id, snap.active_request_id, snap.active_goal_epoch) ||
      !snap.active_map_identity || !snap.active_map_identity->valid()) {
    return std::nullopt;
  }
  // Bind NavFsm retries to the stable task across pause/resume request ID updates.
  return NavGoal{snap.active_task_id, snap.active_task_id, snap.active_goal_epoch,
                 *snap.active_map_identity};
}

std::optional<NavGoal> GoalRuntime::trackedGoal() const {
  const auto tracked = fsm_.snapshot();
  if (!hasGoalId(tracked.task_id, tracked.request_id, tracked.active_goal_epoch) ||
      !tracked.map_identity || !tracked.map_identity->valid()) {
    return std::nullopt;
  }
  return NavGoal{tracked.task_id, tracked.request_id, tracked.active_goal_epoch,
                 *tracked.map_identity};
}

void GoalRuntime::resetRecovery() {
  if (actions_.reset_recovery) actions_.reset_recovery();
}

void GoalRuntime::cancelFsm(const std::optional<NavGoal> &active, double steady_now_s,
                            const std::string &reason) {
  pending_replan_.reset();
  resetRecovery();
  const auto tracked = trackedGoal();
  if (!validTime(steady_now_s)) {
    const auto target = active ? active : tracked;
    if (!target) return;
    fsm_.reset();
    (void)fsm_.observeGoal(*target, 0.0);
    (void)fsm_.cancel(*target, steady_now_s, "invalid_time");
    return;
  }
  if (tracked) {
    (void)fsm_.cancel(*tracked, steady_now_s, reason);
  } else if (active) {
    (void)fsm_.observeGoal(*active, steady_now_s);
    (void)fsm_.cancel(*active, steady_now_s, reason);
  }
}

void GoalRuntime::failActive(const NavGoal &goal, double steady_now_s, const std::string &reason,
                             GoalStepResult &out) {
  pending_replan_.reset();
  resetRecovery();
  (void)fsm_.observeGoal(goal, steady_now_s);
  (void)fsm_.cancel(goal, steady_now_s, reason);
  out.handled = true;
  out.reason = reason;
  setTerminal(out, GoalState::Failed, reason, true);
}

bool GoalRuntime::syncActiveGoal(const GoalFrame &frame, const GoalPlanSnapshot &snap,
                                 const std::optional<NavGoal> &current, GoalStepResult &out,
                                 bool check_wall_time) {
  if (!validTime(frame.steady_now_s)) {
    out.handled = true;
    out.reason = "invalid_time";
    cancelFsm(current, frame.steady_now_s, "invalid_time");
    setTerminal(out, GoalState::Failed, "invalid_time", true);
    return false;
  }
  if (check_wall_time && !validTime(frame.wall_now_s)) {
    out.handled = true;
    out.reason = "invalid_wall_time";
    setTerminal(out, GoalState::Failed, "invalid_wall_time", true);
    return false;
  }
  if (partialActiveId(snap) && !current) {
    out.handled = true;
    out.reason = "active_goal_identity_missing";
    if (const auto tracked = trackedGoal()) {
      pending_replan_.reset();
      resetRecovery();
      (void)fsm_.observeGoal(*tracked, frame.steady_now_s);
      (void)fsm_.cancel(*tracked, frame.steady_now_s, out.reason);
    }
    setTerminal(out, GoalState::Failed, out.reason, true);
    return false;
  }
  if (!current) return true;

  const auto obs = fsm_.observeGoal(*current, frame.steady_now_s);
  if (obs.action == NavAction::Cancel && obs.reason == "superseded_by_new_goal") {
    pending_replan_.reset();
    resetRecovery();
  }
  if (obs.action == NavAction::Reject ||
      (obs.action == NavAction::Cancel && obs.reason != "superseded_by_new_goal")) {
    setTerminal(out, GoalState::Failed, obs.reason, true);
    return false;
  }
  if (fsm_.snapshot().state == NavState::Controlling && frame.fresh_admission.map_position &&
      validPosition(*frame.fresh_admission.map_position)) {
    fsm_.observeProgress(*frame.fresh_admission.map_position);
  }
  return true;
}

void GoalRuntime::setTerminal(GoalStepResult &result, GoalState state, const std::string &reason,
                              bool invalidate_planning, TerminalStopPolicy stop_policy) {
  pending_replan_.reset();
  resetRecovery();
  const GoalPlanSnapshot snap = goal_plan_.snapshot();
  const bool has_active = hasGoalId(snap.active_task_id, snap.active_request_id, snap.active_goal_epoch);
  const std::string &task_id = !snap.active_task_id.empty() ? snap.active_task_id
                                                             : snap.planning_task_id;
  result.handled = true;
  result.reason = reason;
  if (task_id.empty()) return;

  const bool project = !invalidate_planning || state == GoalState::Failed ||
                       (stop_policy != TerminalStopPolicy::kStop &&
                        stop_policy != TerminalStopPolicy::kEstop &&
                        stop_policy != TerminalStopPolicy::kShutdown) ||
                       has_active;
  const std::optional<GoalPlanOrigin> origin = has_active ? snap.active_origin
                                                          : snap.planning_origin;
  const bool insp_failed = origin == GoalPlanOrigin::kInspection && state == GoalState::Failed;
  if (origin == GoalPlanOrigin::kInspection) {
    if (state == GoalState::Reached) {
      result.inspection_completion =
          AutonomyOutcome{AutonomyOutcomeKind::kGoalReached, reason, false, std::nullopt, false};
    } else if (state == GoalState::Failed) {
      result.inspection_completion =
          AutonomyOutcome{AutonomyOutcomeKind::kGoalFailed, reason, false, std::nullopt, false};
    }
  }
  result.terminal_stop_policy = stop_policy;
  result.terminal_intent =
      GoalTerminalIntent{state, reason, invalidate_planning, project, insp_failed};
}

void GoalRuntime::adoptTerminal(GoalStepResult &result, GoalTerminalIntent intent,
                                TerminalStopPolicy stop_policy) {
  pending_replan_.reset();
  resetRecovery();
  result.handled = true;
  result.reason = intent.reason;
  if (intent.inspection_failed) {
    result.inspection_completion = AutonomyOutcome{
        AutonomyOutcomeKind::kGoalFailed, intent.reason, false, std::nullopt, false};
  }
  result.terminal_stop_policy = stop_policy;
  result.terminal_intent = std::move(intent);
}

bool GoalRuntime::replanPending() const { return pending_replan_.has_value(); }

GoalStepResult GoalRuntime::interrupt(GoalInterrupt interruption, double steady_now_s) {
  GoalStepResult out;
  out.handled = true;
  out.interrupted = true;
  out.reason = interruptionReason(interruption);
  if (interruption == GoalInterrupt::kOperatorTakeover) return pause("operator_takeover");

  cancelFsm(activeGoal(goal_plan_.snapshot()), steady_now_s, out.reason);
  switch (interruption) {
    case GoalInterrupt::kOperatorTakeover:
    case GoalInterrupt::kNewGoal:
      break;
    case GoalInterrupt::kCancel:
      setTerminal(out, GoalState::Cancelled, out.reason, true, TerminalStopPolicy::kCancel);
      break;
    case GoalInterrupt::kStop:
    case GoalInterrupt::kEstop:
    case GoalInterrupt::kShutdown: {
      const GoalPlanSnapshot snap = goal_plan_.snapshot();
      if (hasGoalId(snap.active_task_id, snap.active_request_id, snap.active_goal_epoch) ||
          hasGoalId(snap.planning_task_id, snap.planning_request_id, snap.planning_goal_epoch)) {
        const auto policy = interruption == GoalInterrupt::kStop
                                ? TerminalStopPolicy::kStop
                                : (interruption == GoalInterrupt::kEstop
                                       ? TerminalStopPolicy::kEstop
                                       : TerminalStopPolicy::kShutdown);
        setTerminal(out, GoalState::Cancelled, out.reason, true, policy);
      } else {
        goal_plan_.invalidateForHold(out.reason);
      }
      break;
    }
    case GoalInterrupt::kControlHold:
    case GoalInterrupt::kInspectionPause:
    case GoalInterrupt::kInspectionCancel:
      setTerminal(out, GoalState::Cancelled, out.reason, true);
      break;
    case GoalInterrupt::kMapDrift:
      setTerminal(out, GoalState::Failed, out.reason, true);
      break;
  }
  return out;
}

std::optional<GoalStepResult> GoalRuntime::handleGoalReached(
    const GoalFrame &input, const GoalAutonomyEvent &event, const GoalPlanSnapshot &curr) {
  if (event.outcome.kind != AutonomyOutcomeKind::kGoalReached || event.rolling_segment_active ||
      input.rolling_segment_active || input.fresh_admission.rolling_segment_active ||
      !event.goal_snapshot.active_origin || !curr.active_origin ||
      event.goal_snapshot.active_origin != curr.active_origin) {
    return std::nullopt;
  }
  if (*curr.active_origin == GoalPlanOrigin::kExternal &&
      (event.inspection_active || input.inspection_active)) {
    return std::nullopt;
  }

  GoalStepResult out;
  if (!sameGoalIds(event.goal_snapshot, curr)) {
    out.handled = true;
    out.reason = "stale_autonomy_goal_reached_ignored";
    return out;
  }
  if (planUnstable(event.goal_snapshot) || planUnstable(curr)) {
    out.handled = true;
    out.reason = "goal_reached_plan_unstable";
    return out;
  }
  if (input.map_drift || !sameActiveGoal(event.goal_snapshot, curr)) {
    setTerminal(out, GoalState::Failed, "active_goal_map_identity_changed", true);
    return out;
  }
  setTerminal(out, GoalState::Reached, "goal_reached", false, TerminalStopPolicy::kReached);
  return out;
}

std::optional<GoalStepResult> GoalRuntime::handleGoalFailed(
    const GoalFrame &input, const GoalAutonomyEvent &event, const GoalPlanSnapshot &curr) {
  if (event.outcome.kind != AutonomyOutcomeKind::kGoalFailed || event.rolling_segment_active ||
      input.rolling_segment_active || input.fresh_admission.rolling_segment_active ||
      !event.goal_snapshot.active_origin || !curr.active_origin ||
      event.goal_snapshot.active_origin != curr.active_origin) {
    return std::nullopt;
  }
  const bool inspection = *curr.active_origin == GoalPlanOrigin::kInspection;
  const bool external_terminal = *curr.active_origin == GoalPlanOrigin::kExternal &&
                                 event.outcome.terminal_failure_intent &&
                                 !event.outcome.replan_trigger;
  if (!inspection && !external_terminal) return std::nullopt;

  GoalStepResult out;
  if (!sameGoalIds(event.goal_snapshot, curr)) {
    out.handled = true;
    out.reason = "stale_autonomy_failure_ignored";
    return out;
  }
  if (planUnstable(event.goal_snapshot) || planUnstable(curr)) {
    out.handled = true;
    out.reason = "goal_failed_plan_unstable";
    return out;
  }
  if (input.map_drift || !sameActiveGoal(event.goal_snapshot, curr)) {
    setTerminal(out, GoalState::Failed, "active_goal_map_identity_changed", true);
    return out;
  }
  if (inspection && event.outcome.replan_trigger &&
      validReplanTrigger(*event.outcome.replan_trigger) &&
      !event.outcome.inspection_arrival_intent) {
    return std::nullopt;
  }
  setTerminal(out, GoalState::Failed,
              event.outcome.reason.empty() ? "goal_failed" : event.outcome.reason, false);
  return out;
}

GoalStepResult GoalRuntime::handleAutonomyOutcome(const GoalFrame &frame,
                                                  const GoalAutonomyEvent &event) {
  GoalStepResult out;
  const GoalPlanSnapshot curr = goal_plan_.snapshot();
  const auto current = activeGoal(curr);
  if (!syncActiveGoal(frame, curr, current, out, false)) return out;
  if (auto reached = handleGoalReached(frame, event, curr)) return std::move(*reached);
  if (auto failed = handleGoalFailed(frame, event, curr)) return std::move(*failed);

  const bool replan_req = event.outcome.kind == AutonomyOutcomeKind::kGoalFailed &&
                          event.outcome.replan_trigger.has_value() &&
                          !event.outcome.inspection_arrival_intent;
  const bool inspection_goal = curr.active_origin == GoalPlanOrigin::kInspection;
  if (!replan_req || ((event.inspection_active || frame.inspection_active) && !inspection_goal) ||
      event.rolling_segment_active || frame.rolling_segment_active ||
      frame.fresh_admission.rolling_segment_active || frame.map_drift) {
    return out;
  }
  if (!event.goal_snapshot.active_origin || !curr.active_origin) {
    if (current) failActive(*current, frame.steady_now_s, "active_goal_identity_missing", out);
    return out;
  }
  if (event.goal_snapshot.active_origin != curr.active_origin) return out;
  if (!current) {
    setTerminal(out, GoalState::Failed, "active_goal_identity_missing", true);
    return out;
  }
  if (!activeGoal(event.goal_snapshot)) {
    failActive(*current, frame.steady_now_s, "active_goal_identity_missing", out);
    return out;
  }
  if (!sameActiveGoal(event.goal_snapshot, curr)) {
    if (!sameGoalIds(event.goal_snapshot, curr)) {
      out.handled = true;
      out.reason = "stale_autonomy_failure_ignored";
      return out;
    }
    failActive(*current, frame.steady_now_s, "active_goal_map_identity_changed", out);
    return out;
  }

  const GoalReplanTrigger &trigger = *event.outcome.replan_trigger;
  if (!triggerMatchesSnapshot(trigger, event.goal_snapshot) ||
      !triggerMatchesSnapshot(trigger, curr)) {
    failActive(*current, frame.steady_now_s, "replan_trigger_identity_mismatch", out);
    return out;
  }
  if (!validReplanTrigger(trigger)) {
    failActive(*current, frame.steady_now_s, "replan_trigger_payload_invalid", out);
    return out;
  }
  if (!goalPlanAcceptsReplanTrigger(curr) || !frame.fresh_admission.motion_allowed ||
      !frame.fresh_admission.hold_reason.empty() || !frame.fresh_admission.autonomy_mode ||
      !frame.fresh_admission.input_ready) {
    return out;
  }

  const auto fsm_snap = fsm_.snapshot();
  if (fsm_.attemptActive() && trigger.kind != GoalReplanTriggerKind::kRecoveryDone) {
    out.handled = true;
    out.reason = fsm_snap.state == NavState::Recovering
                     ? "recovering"
                     : (fsm_snap.backoff_pending ? "backoff_pending" : "replan_in_flight");
    return out;
  }

  out.handled = true;
  const auto triggered = fsm_.onTrigger(
      *current, trigger.kind, frame.fresh_admission.map_position, frame.steady_now_s, true);
  if (triggered.action == NavAction::Hold) {
    pending_replan_ = trigger;
    out.reason = "backoff_pending";
    return out;
  }
  if (triggered.action == NavAction::StartRecovery) {
    pending_replan_.reset();
    resetRecovery();
    out.reason = triggered.reason;
    return out;
  }
  setTerminal(out, GoalState::Failed, triggered.reason, true);
  return out;
}

GoalStepResult GoalRuntime::pause(const std::string &reason) {
  GoalStepResult out;
  out.handled = true;
  out.interrupted = true;
  out.reason = reason;
  const GoalPlanSnapshot snap = goal_plan_.snapshot();
  if (snap.active_paused) {
    out.reason = "task_paused";
    return out;
  }

  std::string task_id;
  std::string request_id;
  std::uint64_t epoch = 0U;
  if (!snap.active_task_id.empty()) {
    task_id = snap.active_task_id;
    request_id = snap.active_request_id;
    epoch = snap.active_goal_epoch;
  } else if (!snap.planning_task_id.empty()) {
    task_id = snap.planning_task_id;
    request_id = snap.planning_request_id;
    epoch = snap.planning_goal_epoch;
  } else if (snap.pending_plan_queued) {
    task_id = snap.pending_task_id;
    request_id = snap.pending_request_id;
    epoch = snap.pending_goal_epoch;
  }
  if (!hasGoalId(task_id, request_id, epoch)) return out;

  const auto check = goal_plan_.canPause(task_id, request_id);
  if (!check.first) {
    out.reason = check.second;
    return out;
  }
  const MotionStopResult stopped = motion_stop_.pauseTask();
  out.zero_kept_fresh = stopped.accepted;
  if (stopped.accepted) {
    (void)goal_plan_.applyPause(task_id, request_id, reason);
    out.reason = "task_paused";
  } else {
    out.reason = stopped.reason;
  }
  return out;
}

GoalStepResult GoalRuntime::advancePlanningCycle(const GoalFrame &input) {
  GoalStepResult out;
  const GoalPlanSnapshot before = goal_plan_.snapshot();
  auto current = activeGoal(before);

  if (before.active_paused) {
    const auto paused_goal = current ? current : trackedGoal();
    out.plan_advance = goal_plan_.advance(GoalPlanAdvanceContext{
        input.fresh_admission.frame_epoch, input.fresh_admission.hold_reason, input.wall_now_s});
    if (fsm_.syncPaused(paused_goal, input.steady_now_s, goal_plan_.snapshot().busy)) {
      resetRecovery();
      if (!pending_replan_ && current) {
        pending_replan_ = GoalReplanTrigger{
            GoalReplanTriggerKind::kRecoveryDone, "paused_recovery_replan",
            GoalReplanIdentity{before.active_task_id, before.active_request_id,
                               before.active_goal_epoch, *before.active_map_identity}};
      }
    }
    out.handled = true;
    out.reason = "task_paused";
    return out;
  }

  if (input.fresh_admission.motion_allowed && !input.fresh_admission.hold_reason.empty() &&
      input.fresh_admission.hold_reason != "operator_takeover") {
    return pause(input.fresh_admission.hold_reason);
  }
  if (!syncActiveGoal(input, before, current, out, true)) return out;

  if (current && fsm_.attemptActive() && before.pending_plan_queued) {
    (void)fsm_.cancel(*current, input.steady_now_s, "superseded_by_new_goal");
    pending_replan_.reset();
    resetRecovery();
    out.interrupted = true;
  }

  auto fsm_snap = fsm_.snapshot();
  if (pending_replan_ && current &&
      pending_replan_->goal.task_id == before.active_task_id &&
      pending_replan_->goal.goal_epoch == before.active_goal_epoch &&
      lingtu::nav::plan::sameMapIdentity(pending_replan_->goal.map_identity,
                                         *before.active_map_identity)) {
    pending_replan_->goal.request_id = before.active_request_id;
  }
  if (fsm_.attemptActive() || pending_replan_.has_value() || before.pending_plan_queued) {
    if (input.map_drift) return interrupt(GoalInterrupt::kMapDrift, input.steady_now_s);
    if (!input.fresh_admission.hold_reason.empty()) {
      return interrupt(GoalInterrupt::kOperatorTakeover, input.steady_now_s);
    }
    if (!input.fresh_admission.motion_allowed) {
      return interrupt(GoalInterrupt::kEstop, input.steady_now_s);
    }
    if (!input.fresh_admission.input_ready) {
      out.handled = true;
      out.reason = "input_gate_hold_pending";
      out.zero_kept_fresh = true;
      return out;
    }
    if (!input.fresh_admission.autonomy_mode ||
        (input.inspection_active && before.active_origin != GoalPlanOrigin::kInspection &&
         before.pending_origin != GoalPlanOrigin::kInspection &&
         before.planning_origin != GoalPlanOrigin::kInspection) ||
        input.rolling_segment_active || input.fresh_admission.rolling_segment_active) {
      return interrupt(GoalInterrupt::kControlHold, input.steady_now_s);
    }
    if (!fsm_.recovering() || before.pending_plan_queued) out.zero_kept_fresh = true;
  }

  const bool completing_replan = before.replan_in_progress && fsm_snap.replan_in_flight;
  const bool completing_replacement = before.replacement_plan_in_progress && !before.replan_in_progress;
  const auto completion_goal = trackedGoal();
  std::optional<NavDecision> plan_done;
  out.plan_advance = goal_plan_.advance(GoalPlanAdvanceContext{
      input.fresh_admission.frame_epoch, input.fresh_admission.hold_reason, input.wall_now_s});
  const GoalPlanSnapshot after = goal_plan_.snapshot();

  if (completing_replan && out.plan_advance.completion_consumed && completion_goal) {
    if (out.plan_advance.terminal_intent) {
      (void)fsm_.cancel(*completion_goal, input.steady_now_s,
                        out.plan_advance.terminal_intent->reason);
    } else {
      plan_done =
          fsm_.onPlanDone(*completion_goal, input.steady_now_s, out.plan_advance.path_activated);
      if (out.plan_advance.path_activated) {
        pending_replan_.reset();
      } else if (plan_done->action == NavAction::StartRecovery) {
        pending_replan_.reset();
        resetRecovery();
        out.zero_kept_fresh = false;
      } else if (plan_done->action == NavAction::Fail) {
        pending_replan_.reset();
        resetRecovery();
      }
    }
    out.handled = true;
  }

  if (out.plan_advance.terminal_intent) {
    GoalTerminalIntent intent = std::move(*out.plan_advance.terminal_intent);
    out.plan_advance.terminal_intent.reset();
    adoptTerminal(out, std::move(intent));
    return out;
  }

  if (completing_replacement && out.plan_advance.completion_consumed) {
    out.handled = true;
    if (out.plan_advance.path_activated) {
      if (completion_goal && completion_goal->task_id != after.active_task_id) {
        (void)fsm_.cancel(*completion_goal, input.steady_now_s, "superseded_by_new_goal");
        pending_replan_.reset();
        resetRecovery();
      }
      out.reason = "replacement_plan_completed";
      return out;
    }
    out.reason = after.pending_plan_queued
                     ? "planning_waiting"
                     : (after.diagnostics.reason.empty() ? "replacement_plan_failed"
                                                         : after.diagnostics.reason);
    return out;
  }

  if (completing_replan && out.plan_advance.completion_consumed) {
    if (out.plan_advance.path_activated) {
      out.reason = "replan_completed";
      return out;
    }
    if (plan_done && plan_done->action == NavAction::StartRecovery) {
      out.reason = plan_done->reason;
      return out;
    }
    if (plan_done && plan_done->action == NavAction::Fail) {
      setTerminal(out, GoalState::Failed, plan_done->reason, true);
      return out;
    }
    if (out.plan_advance.counted_failure) {
      out.reason = "replan_waiting";
      return out;
    }
  }

  if (after.pending_plan_queued) {
    out.handled = true;
    out.reason = after.busy ? "pending_plan_draining" : "pending_plan_ready";
    return out;
  }

  const GoalPlanSnapshot replan_snap = goal_plan_.snapshot();
  current = activeGoal(replan_snap);
  auto retry = fsm_.snapshot();
  if ((retry.state == NavState::Controlling || retry.state == NavState::Idle) && pending_replan_ &&
      current) {
    if (!triggerMatchesSnapshot(*pending_replan_, replan_snap)) {
      failActive(*current, input.steady_now_s, "replan_trigger_identity_mismatch", out);
      return out;
    }
    out.handled = true;
    const auto armed = fsm_.armReplan(*current, input.steady_now_s, true);
    if (armed.action != NavAction::Hold) {
      setTerminal(out, GoalState::Failed, armed.reason, true);
      return out;
    }
    retry = fsm_.snapshot();
  }

  if (retry.state == NavState::Planning && retry.backoff_pending && current) {
    if (!input.fresh_admission.map_position) {
      out.handled = true;
      out.reason = "replan_waiting_for_pose";
      return out;
    }
    const auto decision = fsm_.tickPlanning(*current, input.steady_now_s);
    out.handled = true;
    if (decision.action == NavAction::Hold) {
      out.reason = "backoff_pending";
      return out;
    }
    if (decision.action != NavAction::StartReplan) {
      setTerminal(out, GoalState::Failed, decision.reason, true);
      return out;
    }
    if (!pending_replan_ || !triggerMatchesSnapshot(*pending_replan_, replan_snap)) {
      (void)fsm_.cancel(*current, input.steady_now_s, "replan_trigger_missing_or_stale");
      setTerminal(out, GoalState::Failed, "replan_trigger_missing_or_stale", true);
      return out;
    }
    if (!validReplanTrigger(*pending_replan_)) {
      (void)fsm_.cancel(*current, input.steady_now_s, "replan_trigger_payload_stale");
      setTerminal(out, GoalState::Failed, "replan_trigger_payload_stale", true);
      return out;
    }

    GoalPlanAdmissionContext replan_admission = input.fresh_admission;
    const GoalReplanTrigger &trigger = *pending_replan_;
    fsm_.recordBlockage(trigger, *replan_admission.map_position,
                        replan_admission.planner_options.robot_radius,
                        replan_admission.planner_options.body_offset_m);
    replan_admission.temporary_overlay =
        fsm_.buildOverlay(replan_admission.frame_epoch, trigger.obstacle_generation);
    const GoalPlanSubmitResult started = goal_plan_.replanActive(replan_admission);
    if (!started.accepted) {
      (void)fsm_.cancel(*current, input.steady_now_s, started.reason);
      setTerminal(out, GoalState::Failed, started.reason, true);
      return out;
    }
    out.replan_started = true;
    out.reason = "replan_started";
    return out;
  }

  if (retry.state == NavState::Planning && retry.replan_in_flight) {
    out.handled = true;
    out.reason = "replan_in_flight";
  } else if (retry.state == NavState::Recovering) {
    out.handled = true;
    out.reason = "recovering";
  } else if (out.plan_advance.completion_consumed || out.plan_advance.path_activated) {
    out.handled = true;
    out.reason = "plan_advanced";
  }
  return out;
}

GoalStepResult GoalRuntime::drainPendingCycle(const GoalFrame &frame) {
  GoalStepResult out;
  const GoalPlanSnapshot snap = goal_plan_.snapshot();
  if (!snap.pending_plan_queued) return out;

  out.handled = true;
  if (snap.active_paused) {
    out.reason = "task_paused";
    return out;
  }
  if (snap.busy) {
    out.reason = "pending_plan_draining";
    return out;
  }
  const GoalPlanSubmitResult resumed =
      goal_plan_.resumePending(frame.fresh_admission, frame.wall_now_s);
  if (resumed.accepted) {
    out.pending_resumed = true;
    out.reason = "pending_plan_resumed";
    return out;
  }
  const bool wait_input = !frame.fresh_admission.input_ready &&
                          goalPlanInputGapIsRecoverable(frame.fresh_admission.input_gate_reason);
  const bool wait_map = resumed.reason == "active_map_unavailable_before_pending_plan";
  const bool wait_pose = resumed.reason == "map_odom_tf_not_ready" ||
                         resumed.reason == "odometry_not_ready";
  const bool wait_retry = resumed.reason == "planning_waiting";
  if (wait_input || wait_map || wait_pose || wait_retry) {
    out.zero_kept_fresh = true;
    out.reason = wait_input ? "pending_waiting_for_inputs"
                            : (wait_map ? "pending_waiting_for_map"
                                        : (wait_pose ? "pending_waiting_for_pose"
                                                     : "planning_waiting"));
    return out;
  }
  out.reason = resumed.reason;
  if (snap.active_task_id.empty()) {
    setTerminal(out, GoalState::Failed, out.reason, false);
  }
  return out;
}

NavFsmSnapshot GoalRuntime::snapshot() const { return fsm_.snapshot(); }

}  // namespace lingtu::nav::endpoint
