#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "app/goal/runtime.hpp"
#include "safety/stop.hpp"

namespace {

using lingtu::message::NavigationGoalState;
using lingtu::nav::endpoint::AutonomyOutcome;
using lingtu::nav::endpoint::AutonomyOutcomeKind;
using lingtu::nav::endpoint::GoalAutonomyStep;
using lingtu::nav::endpoint::GoalFrame;
using lingtu::nav::endpoint::GoalFrameActions;
using lingtu::nav::endpoint::GoalInterrupt;
using lingtu::nav::endpoint::GoalPlanActions;
using lingtu::nav::endpoint::GoalPlanAdmissionContext;
using lingtu::nav::endpoint::GoalPlanAdvanceContext;
using lingtu::nav::endpoint::GoalPlanController;
using lingtu::nav::endpoint::GoalPlanMapIdentityResult;
using lingtu::nav::endpoint::GoalPlanOrigin;
using lingtu::nav::endpoint::GoalPlanPathActivation;
using lingtu::nav::endpoint::GoalPlanRequest;
using lingtu::nav::endpoint::GoalPlanSnapshot;
using lingtu::nav::endpoint::GoalPlanStatus;
using lingtu::nav::endpoint::GoalPlanTarget;
using lingtu::nav::endpoint::GoalRuntime;
using lingtu::nav::endpoint::GoalStepResult;
using lingtu::nav::endpoint::GoalTerminalActions;
using lingtu::nav::endpoint::MotionStop;
using lingtu::nav::endpoint::MotionStopActions;

void require(bool condition, const char *message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

struct Fixture {
  lingtu::nav::plan::MapIdentity map_identity{"field", 7, "map"};
  std::vector<GoalPlanStatus> observed_statuses;
  std::vector<GoalPlanStatus> write_attempts;
  std::vector<std::string> reported_errors;
  std::vector<std::string> inspection_pauses;
  std::vector<std::string> estop_reasons;
  std::vector<std::string> motion_outputs;
  std::size_t stop_control_calls{0U};
  std::size_t diagnostic_syncs{0U};
  std::size_t path_activations{0U};
  GoalPlanController goal_plan;
  MotionStop motion_stop;
  GoalRuntime coordinator;

  Fixture()
      : goal_plan(
            [this](const lingtu::nav::plan::GlobalPlanRequest &request,
                   const lingtu::nav::plan::GlobalPlanCancelCheck &) {
              lingtu::nav::plan::GlobalPlanResult result;
              result.ok = true;
              result.reached_goal = true;
              result.map_identity = map_identity;
              // Real planners echo the overlay they searched with.
              result.overlay_revision = request.temporary_overlay.revision;
              result.overlay_frame_epoch = request.temporary_overlay.frame_epoch;
              result.overlay_obstacle_generation = request.temporary_overlay.obstacle_generation;
              result.path = {request.start, request.goal};
              return result;
            },
            goalActions()),
        motion_stop(true, stopActions()),
        coordinator(goal_plan, motion_stop, terminalActions()) {}

  GoalPlanActions goalActions() {
    GoalPlanActions actions;
    actions.preempt_rolling = [](const std::string &) { return true; };
    actions.clear_external_inspection = [] {};
    actions.current_map_identity = [this] { return GoalPlanMapIdentityResult{map_identity, {}}; };
    actions.publish_status = [this](const GoalPlanStatus &status) {
      if (status.origin == GoalPlanOrigin::kInspection) {
        return;
      }
      write_attempts.push_back(status);
      observed_statuses.push_back(status);
    };
    actions.inspection_active = [] { return false; };
    actions.inspection_leg_failed = [](const std::string &, double) {};
    actions.inspection_pause = [](const std::string &) {};
    actions.inspection_plan_ready = [](double) {
      return lingtu::nav::endpoint::GoalPlanInspectionDecision{};
    };
    actions.activate_path = [this](const GoalPlanPathActivation &) { ++path_activations; };
    return actions;
  }

  MotionStopActions stopActions() {
    MotionStopActions actions;
    actions.abort_goals = [this](const std::string &reason) { goal_plan.abortAll(reason); };
    actions.hold = [](const std::string &) {};
    actions.sync_goal_diagnostics = [] {};
    actions.rolling_segment_active = [] { return false; };
    actions.preempt_rolling_segment = [](const std::string &) { return true; };
    actions.clear_motion_outputs = [](const std::string &) { return true; };
    actions.suspend_motion_outputs = [](const std::string &) { return true; };
    actions.cancel_control = [] {};
    actions.stop_control = [this] { ++stop_control_calls; };
    actions.latch_estop = [this](const std::string &reason) { estop_reasons.push_back(reason); };
    actions.clear_control_estop = [] { return true; };
    actions.resume_control = [] { return true; };
    actions.cancel_inspection = [](const std::string &) {};

    actions.set_autonomy_request_not_before = [](double) {};
    actions.persist_estop_latch = [](const std::string &) { return true; };
    actions.clear_persisted_estop_latch = [] { return true; };
    actions.publish_zero = [this] {
      motion_outputs.emplace_back("zero");
      return true;
    };
    actions.clear_global_path = [] {};
    return actions;
  }

  GoalTerminalActions terminalActions() {
    GoalTerminalActions actions;
    actions.report_error = [this](const std::string &reason) { reported_errors.push_back(reason); };
    actions.pause_inspection = [this](const std::string &reason) {
      inspection_pauses.push_back(reason);
    };
    actions.sync_goal_diagnostics = [this] { ++diagnostic_syncs; };
    return actions;
  }

  GoalPlanAdmissionContext admission() const {
    GoalPlanAdmissionContext context;
    context.motion_allowed = true;
    context.autonomy_mode = true;
    context.map_position = nav_kernel::Vec3{0.0, 0.0, 0.0};
    context.odometry_ready = true;
    context.input_ready = true;
    context.planner_map_configured = true;
    context.frame_epoch = 7U;
    return context;
  }

  GoalFrame frame(double now_s) const {
    GoalFrame input;
    input.steady_now_s = now_s;
    input.wall_now_s = now_s;
    input.fresh_admission = admission();
    return input;
  }

  GoalPlanRequest request(std::string task_id = "task-a",
                          std::string request_id = "request-a") const {
    GoalPlanRequest result;
    result.task_id = std::move(task_id);
    result.request_id = std::move(request_id);
    result.origin = GoalPlanOrigin::kExternal;
    result.source_stamp_s = 1.0;
    result.target = GoalPlanTarget{nav_kernel::Vec3{2.0, 1.0, 0.0}, 0.0};
    return result;
  }

  void activateGoal(GoalPlanOrigin origin = GoalPlanOrigin::kExternal) {
    auto goal = request();
    goal.origin = origin;
    require(goal_plan.submit(goal, admission()).accepted, "fixture goal submission failed");
    for (int index = 0; index < 1000; ++index) {
      if (goal_plan.advance(GoalPlanAdvanceContext{7U, {}, 2.0 + index * 0.001}).path_activated) {
        require(origin == GoalPlanOrigin::kInspection || !observed_statuses.empty(),
                "fixture initial goal statuses were not published");
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    require(false, "fixture goal planning did not complete");
  }

  GoalFrameActions idleActions(std::size_t *run_calls = nullptr,
                               std::size_t *apply_calls = nullptr) {
    GoalFrameActions actions;
    actions.before_autonomy = [](const GoalStepResult &) {};
    actions.run_autonomy = [this, run_calls](const GoalPlanSnapshot &) {
      if (run_calls) ++*run_calls;
      return GoalAutonomyStep{frame(10.0), AutonomyOutcome{}, false, false};
    };
    actions.after_autonomy = [apply_calls](const GoalStepResult &) {
      if (apply_calls) ++*apply_calls;
    };
    return actions;
  }

  std::size_t countStatus(NavigationGoalState state) const {
    std::size_t count = 0U;
    for (const GoalPlanStatus &status : observed_statuses) {
      if (status.task_id == "task-a" && status.state == state) ++count;
    }
    return count;
  }
};

void testNormalFrameUsesStrictTypedContinuationOrder() {
  Fixture fixture;
  std::vector<std::string> order;
  GoalFrameActions actions;
  actions.before_autonomy = [&](const GoalStepResult &planning) {
    order.push_back("endpoint_work");
    require(planning.reason == "idle", "normal planning result changed");
    require(fixture.goal_plan.submit(fixture.request(), fixture.admission()).accepted,
            "endpoint work could not submit the goal used for snapshot ordering");
  };
  actions.run_autonomy = [&](const GoalPlanSnapshot &snapshot) {
    order.push_back("autonomy");
    require(snapshot.planning_task_id == "task-a" && snapshot.planning_request_id == "request-a",
            "controller captured the goal snapshot before endpoint work");
    return GoalAutonomyStep{fixture.frame(10.1), AutonomyOutcome{}, false, false};
  };
  actions.after_autonomy = [&](const GoalStepResult &runtime_outcome) {
    order.push_back("apply_outputs");
    require(!runtime_outcome.handled, "empty autonomy outcome was unexpectedly handled");
  };

  const auto result = fixture.coordinator.advanceFrame(fixture.frame(10.0), actions);

  require(order == std::vector<std::string>({"endpoint_work", "autonomy", "apply_outputs"}),
          "normal frame callback order changed");
  require(result.autonomy.has_value() && result.pending_advanced,
          "normal frame omitted autonomy handling or pending drain");
  require(!result.terminal_acked && !result.inspection_done,
          "normal frame fabricated a terminal acknowledgement or inspection completion");
}

void testPlanningTerminalBlocksAutonomyAndDrainUntilReplayAcknowledges() {
  Fixture fixture;
  fixture.activateGoal();
  std::size_t run_calls = 0U;
  std::size_t apply_calls = 0U;
  auto actions = fixture.idleActions(&run_calls, &apply_calls);
  std::size_t endpoint_work_calls = 0U;
  actions.before_autonomy = [&](const GoalStepResult &planning) {
    ++endpoint_work_calls;
    require(planning.terminal_intent.has_value(),
            "planning cycle did not surface terminal failure");
  };
  auto invalid_frame = fixture.frame(std::numeric_limits<double>::quiet_NaN());

  const auto frame_res = fixture.coordinator.advanceFrame(invalid_frame, actions);

  require(endpoint_work_calls == 1U && run_calls == 0U && apply_calls == 0U,
          "terminal planning frame ran autonomy callbacks or skipped endpoint work");
  require(!frame_res.autonomy && frame_res.pending_advanced && frame_res.terminal_acked,
          "planning terminal did not complete synchronously and skip autonomy");
  require(fixture.diagnostic_syncs == 1U, "planning terminal commit did not synchronize diagnostics");
}

void testInspectionCompletionAfterStop() {
  for (const auto kind : {AutonomyOutcomeKind::kGoalReached, AutonomyOutcomeKind::kGoalFailed}) {
    Fixture fixture;
    fixture.activateGoal(GoalPlanOrigin::kInspection);
    std::size_t run_calls = 0U;
    auto actions = fixture.idleActions();
    const std::string reason =
        kind == AutonomyOutcomeKind::kGoalReached ? "goal_reached" : "local_recovery_exhausted";
    actions.run_autonomy = [&](const GoalPlanSnapshot &) {
      ++run_calls;
      return GoalAutonomyStep{
          fixture.frame(30.1),
          AutonomyOutcome{kind, reason, false, std::nullopt, false}, true, false};
    };
    const auto completed = fixture.coordinator.advanceFrame(fixture.frame(30.0), actions);
    require(run_calls == 1U && completed.autonomy && completed.autonomy->handled,
            "inspection outcome did not reach its native owner");
    require(completed.inspection_done && completed.inspection_done->kind == kind &&
                completed.inspection_done->reason == reason,
            "normal inspection completion was lost or changed");
    require(completed.terminal_acked && completed.pending_advanced,
            "inspection leg did not complete synchronously and release the next leg");
    require(fixture.write_attempts.empty(), "internal waypoint result leaked as a public task end");
    const auto next = fixture.coordinator.advanceFrame(fixture.frame(30.3), fixture.idleActions());
    require(!next.inspection_done, "inspection completion was returned twice");
  }
}

void testInspectionCompletionUsesCommittedResult() {
  Fixture fixture;
  fixture.activateGoal(GoalPlanOrigin::kInspection);
  auto actions = fixture.idleActions();
  actions.run_autonomy = [&](const GoalPlanSnapshot &) {
    auto frame = fixture.frame(30.1);
    frame.map_drift = true;
    return GoalAutonomyStep{
        frame,
        AutonomyOutcome{AutonomyOutcomeKind::kGoalReached, "goal_reached", false, std::nullopt,
                        false},
        true, false};
  };
  const auto completed = fixture.coordinator.advanceFrame(fixture.frame(30.0), actions);
  require(completed.inspection_done &&
              completed.inspection_done->kind == AutonomyOutcomeKind::kGoalFailed &&
              completed.inspection_done->reason == "active_goal_map_identity_changed",
          "raw arrival bypassed the committed map-change failure");
}

void testInspectionCancelDoesNotFinishWaypoint() {
  Fixture fixture;
  fixture.activateGoal(GoalPlanOrigin::kInspection);
  const auto cancelled = fixture.coordinator.interruptAndService(GoalInterrupt::kCancel, 30.0);
  require(cancelled.terminal && cancelled.terminal->delivery_acknowledged,
          "inspection cancel did not service terminal synchronously");
  const auto completed =
      fixture.coordinator.advanceFrame(fixture.frame(30.1), fixture.idleActions());
  require(!completed.terminal_acked && !completed.inspection_done,
          "cancelling a route was returned as arrival or a retryable failure");
}

void testConsecutiveInspectionLegs() {
  Fixture fixture;
  for (int leg = 0; leg < 3; ++leg) {
    fixture.activateGoal(GoalPlanOrigin::kInspection);
    auto actions = fixture.idleActions();
    actions.run_autonomy = [&](const GoalPlanSnapshot &) {
      return GoalAutonomyStep{
          fixture.frame(30.0 + leg),
          AutonomyOutcome{AutonomyOutcomeKind::kGoalReached, "goal_reached", false, std::nullopt,
                          false},
          true, false};
    };
    const auto completed = fixture.coordinator.advanceFrame(fixture.frame(30.0 + leg), actions);
    require(completed.inspection_done &&
                completed.inspection_done->kind == AutonomyOutcomeKind::kGoalReached &&
                completed.terminal_acked,
            "inspection leg did not finish and release the next goal");
  }
  require(fixture.write_attempts.empty(), "waypoint progress published multiple public tasks");
}

void testExternalGoalCannotCompleteInspection() {
  Fixture fixture;
  fixture.activateGoal();
  GoalFrameActions actions;
  actions.before_autonomy = [](const GoalStepResult &) {};
  actions.run_autonomy = [&](const GoalPlanSnapshot &) {
    return GoalAutonomyStep{
        fixture.frame(35.1),
        AutonomyOutcome{AutonomyOutcomeKind::kGoalFailed, "ignored_tick_failure", false,
                        std::nullopt},
        true, false};
  };
  actions.after_autonomy = [](const GoalStepResult &runtime_outcome) {
    require(!runtime_outcome.handled,
            "unhandled autonomy fixture was unexpectedly consumed by the replan runtime");
  };

  const auto result = fixture.coordinator.advanceFrame(fixture.frame(35.0), actions);

  require(result.autonomy && !result.autonomy->handled,
          "unhandled autonomy observation was not preserved");
  require(!result.terminal_acked && !result.inspection_done && result.pending_advanced,
          "external goal manufactured an inspection terminal");
}

void testCapturedSnapshotCannotCommitReachedAfterGoalStateChangesDuringTick() {
  Fixture fixture;
  fixture.activateGoal();
  GoalFrameActions actions;
  actions.before_autonomy = [](const GoalStepResult &) {};
  actions.run_autonomy = [&](const GoalPlanSnapshot &snapshot) {
    require(snapshot.active_task_id == "task-a" && !snapshot.busy,
            "stale-snapshot fixture did not capture stable goal A");
    require(fixture.goal_plan.submit(fixture.request("task-b", "request-b"), fixture.admission())
                .accepted,
            "stale-snapshot fixture could not begin replacement goal B");
    return GoalAutonomyStep{
        fixture.frame(40.1),
        AutonomyOutcome{AutonomyOutcomeKind::kGoalReached, "goal_reached", true, std::nullopt},
        false, false};
  };
  actions.after_autonomy = [](const GoalStepResult &) {};

  const auto result = fixture.coordinator.advanceFrame(fixture.frame(40.0), actions);

  require(result.autonomy && result.autonomy->handled &&
              result.autonomy->reason == "goal_reached_plan_unstable",
          "goal change during tick was not rejected against the controller snapshot");
  require(!result.terminal_acked && fixture.countStatus(NavigationGoalState::Reached) == 0U,
          "stale captured goal identity committed a Reached terminal");
}

void testTerminalCompanionInterfacesForwardExactTransactions() {
  Fixture fixture;
  fixture.activateGoal();
  const auto terminal = fixture.coordinator.interrupt(GoalInterrupt::kStop, 50.0);
  const auto completed = fixture.coordinator.serviceTerminal(terminal);
  require(completed.action_committed && completed.delivery_acknowledged &&
              fixture.stop_control_calls == 1U,
          "serviceTerminal did not forward the exact terminal transaction");
}

void testLifecycleInterruptionsAreCompletedByController() {
  Fixture fixture;
  fixture.activateGoal();

  const auto stopped = fixture.coordinator.interruptAndService(GoalInterrupt::kStop, 55.0);
  require(stopped.step.terminal_intent.has_value(),
          "controller interruption did not surface the Stop terminal");
  require(stopped.terminal.has_value() && stopped.terminal->action_committed &&
              stopped.terminal->delivery_acknowledged,
          "controller interruption did not complete the Stop terminal transaction");
}

void testGoalSubmissionOwnsExternalPreemptionAndTerminalBarrier() {
  Fixture fixture;
  fixture.activateGoal();
  auto continue_req = fixture.request("task-b", "request-b");
  continue_req.continue_motion = true;
  const auto continued = fixture.coordinator.submitGoal(continue_req, fixture.admission(), 56.0);
  require(continued.plan.accepted && !continued.preempted &&
              fixture.goal_plan.snapshot().active_task_id == "task-a" &&
              fixture.goal_plan.snapshot().planning_task_id == "task-b",
          "continue_motion=true replacement did not keep A running while planning B");

  const auto preempted =
      fixture.coordinator.submitGoal(fixture.request("task-c", "request-c"), fixture.admission(), 56.5);
  require(preempted.plan.accepted && preempted.preempted &&
              preempted.preempted->delivery_acknowledged &&
              fixture.goal_plan.snapshot().active_task_id.empty(),
          "continue_motion=false external submission did not synchronously preempt active goal");
}

void testRejectedReplacementPreservesTheActiveGoalRetry() {
  Fixture fixture;
  fixture.activateGoal();
  const auto original = fixture.goal_plan.snapshot();
  lingtu::nav::endpoint::GoalReplanTrigger trigger;
  trigger.reason = "local_recovery_exhausted";
  trigger.blocked_point = lingtu::nav::plan::GlobalPlanPoint{2.0, 0.0, 0.0};
  trigger.obstacle_generation = 9U;
  trigger.goal = {original.active_task_id, original.active_request_id,
                  original.active_goal_epoch, *original.active_map_identity};
  const auto armed = fixture.coordinator.handleAutonomyOutcome(
      fixture.frame(58.1),
      {AutonomyOutcome{AutonomyOutcomeKind::kGoalFailed, "local_recovery_exhausted", false, trigger},
       original, false, false});
  require(armed.reason == "backoff_pending" && fixture.coordinator.replanPending(),
          "rejected replacement fixture did not arm the active goal retry");
  const auto retry_before = fixture.coordinator.snapshot();

  auto blocked_admission = fixture.admission();
  blocked_admission.autonomy_mode = false;
  blocked_admission.control_mode_name = "teleop";
  const auto rejected = fixture.coordinator.submitGoal(fixture.request("task-b", "request-b"),
                                                       blocked_admission, 58.2);
  require(!rejected.plan.accepted && rejected.plan.reason == "goal_not_allowed_in_teleop" &&
              !rejected.preempted,
          "blocked replacement goal did not retain its admission rejection");
  const auto retained = fixture.goal_plan.snapshot();
  const auto retry_after = fixture.coordinator.snapshot();
  require(retained.active_task_id == original.active_task_id &&
              retained.active_request_id == original.active_request_id &&
              retained.active_goal_epoch == original.active_goal_epoch &&
              fixture.coordinator.replanPending() && retry_after.state == retry_before.state &&
              retry_after.deadline_s == retry_before.deadline_s,
          "rejected replacement cancelled the active goal retry");

  const auto restarted =
      fixture.coordinator.advancePlanningCycle(fixture.frame(retry_before.deadline_s));
  require(restarted.replan_started && !restarted.terminal_intent,
          "healthy frame could not resume the original goal after replacement rejection");
  for (int index = 0; index < 1000; ++index) {
    const auto completed = fixture.coordinator.advancePlanningCycle(
        fixture.frame(retry_before.deadline_s + .001 + index * .001));
    if (completed.plan_advance.path_activated) {
      require(fixture.goal_plan.snapshot().active_task_id == original.active_task_id &&
                  fixture.countStatus(NavigationGoalState::Failed) == 0U,
              "replacement rejection changed the goal completed by replan");
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  require(false, "original goal did not activate its replanned path");
}

void testAcceptedGoalSynchronouslyPreemptsAndReplaces() {
  Fixture fixture;
  fixture.activateGoal();
  auto advance = [&](double now) {
    const auto frame = fixture.frame(now);
    auto actions = fixture.idleActions();
    actions.run_autonomy = [frame](const GoalPlanSnapshot &) {
      return GoalAutonomyStep{frame, AutonomyOutcome{}, false, false};
    };
    return fixture.coordinator.advanceFrame(frame, actions);
  };
  const auto sub_b = fixture.coordinator.submitGoal(fixture.request("task-b", "request-b"),
                                                    fixture.admission(), 58.3);
  require(sub_b.plan.accepted && sub_b.preempted && sub_b.preempted->delivery_acknowledged &&
              fixture.goal_plan.snapshot().active_task_id.empty(),
          "preempting B did not synchronously stop and cancel active A");

  const auto submitted = fixture.coordinator.submitGoal(fixture.request("task-c", "request-c"),
                                                        fixture.admission(), 59.5);
  require(submitted.plan.accepted && submitted.preempted &&
              submitted.preempted->delivery_acknowledged &&
              (fixture.goal_plan.snapshot().planning_task_id == "task-c" ||
               fixture.goal_plan.snapshot().pending_task_id == "task-c"),
          "accepted C did not synchronously close superseded B");
  for (int index = 0; index < 1000; ++index) {
    (void)advance(59.8 + index * .001);
    if (fixture.goal_plan.snapshot().active_task_id == "task-c") {
      require(fixture.path_activations == 2U,
              "synchronous preemption activated superseded B instead of C");
      for (const auto &status : fixture.observed_statuses) {
        require(status.task_id != "task-c" || (status.state != NavigationGoalState::Cancelled &&
                                              status.state != NavigationGoalState::Failed),
                "superseded B terminal was attributed to accepted C");
      }
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  require(false, "accepted C did not activate after closing superseded B");
}

void testControllerInterruptionPreservesEstopReason() {
  Fixture fixture;
  fixture.activateGoal();
  const auto estopped =
      fixture.coordinator.interruptAndService(GoalInterrupt::kEstop, 59.0, "operator_estop");
  require(estopped.terminal.has_value() && estopped.terminal->action_committed,
          "controller did not commit the estop terminal transaction");
  require(fixture.estop_reasons == std::vector<std::string>{"operator_estop"},
          "controller did not preserve the caller's estop reason");
}

void testIncompleteFrameActionsAreRejectedBeforeRuntimeMutation() {
  Fixture fixture;
  const auto before = fixture.goal_plan.snapshot();
  bool rejected = false;
  try {
    (void)fixture.coordinator.advanceFrame(fixture.frame(60.0), GoalFrameActions{});
  } catch (const std::invalid_argument &) {
    rejected = true;
  }
  const auto after = fixture.goal_plan.snapshot();
  require(rejected, "controller accepted incomplete frame actions");
  require(before.goal_epoch == after.goal_epoch && before.busy == after.busy,
          "invalid frame actions mutated navigation runtime state");
}

void testManualTakeoverIsTheOnlyFrameOutputForPausedActiveGoal() {
  Fixture fixture;
  fixture.activateGoal();
  const auto paused =
      fixture.coordinator.interruptAndService(GoalInterrupt::kOperatorTakeover, 61.0);
  require(paused.step.reason == "task_paused" && fixture.goal_plan.snapshot().active_paused,
          "active-goal takeover fixture did not pause its task");
  fixture.motion_outputs.clear();

  auto actions = fixture.idleActions();
  actions.before_autonomy = [&](const GoalStepResult &) {
    fixture.motion_outputs.emplace_back("manual_nonzero");
  };
  (void)fixture.coordinator.advanceFrame(fixture.frame(61.1), actions);

  require(fixture.motion_outputs == std::vector<std::string>{"manual_nonzero"},
          "paused active goal overwrote the frame's manual nonzero command with a later zero");
}

void testManualTakeoverIsTheOnlyFrameOutputForPausedInitialPlanning() {
  Fixture fixture;
  require(fixture.goal_plan.submit(fixture.request(), fixture.admission()).accepted,
          "initial-planning takeover fixture could not submit its goal");
  const auto original = fixture.goal_plan.snapshot();
  require(!original.planning_task_id.empty() && original.active_task_id.empty(),
          "initial-planning takeover fixture unexpectedly activated its goal");
  const auto paused =
      fixture.coordinator.interruptAndService(GoalInterrupt::kOperatorTakeover, 62.0);
  const auto retained = fixture.goal_plan.snapshot();
  require(paused.step.reason == "task_paused" && retained.active_paused &&
              retained.pending_plan_queued &&
              retained.pending_goal_epoch == original.planning_goal_epoch,
          "planning takeover did not retain the same pending goal epoch");
  fixture.motion_outputs.clear();

  auto actions = fixture.idleActions();
  actions.before_autonomy = [&](const GoalStepResult &) {
    fixture.motion_outputs.emplace_back("manual_nonzero");
  };
  (void)fixture.coordinator.advanceFrame(fixture.frame(62.1), actions);

  require(fixture.motion_outputs == std::vector<std::string>{"manual_nonzero"},
          "paused pending drain overwrote the frame's manual nonzero command with zero");
}

void testPausedCoordinatorIsSilentAndEndpointOwnsZeroHeartbeat() {
  Fixture fixture;
  fixture.activateGoal();
  (void)fixture.coordinator.interrupt(GoalInterrupt::kOperatorTakeover, 63.0);
  fixture.motion_outputs.clear();

  const auto planning = fixture.coordinator.advancePlanningCycle(fixture.frame(63.1));
  const auto draining = fixture.coordinator.drainPendingCycle(fixture.frame(63.1));
  require(planning.reason == "task_paused" && !planning.zero_kept_fresh &&
              !draining.zero_kept_fresh && fixture.motion_outputs.empty(),
          "paused coordinator wrote a fallback zero without owning a frame command");

  require(fixture.motion_stop.keepZeroFresh() &&
              fixture.motion_outputs == std::vector<std::string>{"zero"},
          "Endpoint MotionStop no longer owns the explicit idle zero heartbeat");
}

void testPauseResumeThroughSingleOwner() {
  Fixture fixture;
  fixture.activateGoal();
  const auto paused = fixture.coordinator.pauseTask("task-a", "pause-a", "operator_pause");
  require(paused.first && fixture.goal_plan.snapshot().active_paused,
          "pause did not commit synchronously");
  int released = 0, activated = 0;
  lingtu::nav::endpoint::GoalResumeActions actions{
      [&] { ++released; }, [&] { ++activated; }, [] {}};
  const auto resumed =
      fixture.coordinator.resumeTask("task-a", "resume-a", 3.0, fixture.admission(), actions);
  require(resumed.first && released == 1 && activated == 1 &&
              !fixture.goal_plan.snapshot().active_paused,
          "resume did not restore the same goal synchronously");
}

void testRelatedTaskCommitsOnlyAfterStop() {
  Fixture fixture;
  fixture.activateGoal(GoalPlanOrigin::kInspection);
  int parent_commits = 0;
  const auto result = fixture.coordinator.interruptRelated(
      GoalInterrupt::kInspectionCancel, 5.0, "inspection_cancel_requested", [&] {
        ++parent_commits;
        return true;
      });
  require(result.accepted && parent_commits == 1,
          "related task did not stop child and commit parent synchronously");
}

}  // namespace

int main() {
  try {
    testPauseResumeThroughSingleOwner();
    testRelatedTaskCommitsOnlyAfterStop();
    testNormalFrameUsesStrictTypedContinuationOrder();
    testPlanningTerminalBlocksAutonomyAndDrainUntilReplayAcknowledges();
    testInspectionCompletionAfterStop();
    testInspectionCompletionUsesCommittedResult();
    testInspectionCancelDoesNotFinishWaypoint();
    testConsecutiveInspectionLegs();
    testExternalGoalCannotCompleteInspection();
    testCapturedSnapshotCannotCommitReachedAfterGoalStateChangesDuringTick();
    testTerminalCompanionInterfacesForwardExactTransactions();
    testLifecycleInterruptionsAreCompletedByController();
    testGoalSubmissionOwnsExternalPreemptionAndTerminalBarrier();
    testRejectedReplacementPreservesTheActiveGoalRetry();
    testAcceptedGoalSynchronouslyPreemptsAndReplaces();
    testControllerInterruptionPreservesEstopReason();
    testIncompleteFrameActionsAreRejectedBeforeRuntimeMutation();
    testManualTakeoverIsTheOnlyFrameOutputForPausedActiveGoal();
    testManualTakeoverIsTheOnlyFrameOutputForPausedInitialPlanning();
    testPausedCoordinatorIsSilentAndEndpointOwnsZeroHeartbeat();
    return 0;
  } catch (const std::exception &exc) {
    std::fprintf(stderr, "test_goal_runtime_frame: FAIL: %s\n", exc.what());
    return 1;
  }
}
