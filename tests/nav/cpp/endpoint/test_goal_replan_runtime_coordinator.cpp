#include <cmath>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "command/ingress.hpp"
#include "command/cancel.hpp"
#include "safety/stop.hpp"
#include "app/goal/runtime.hpp"

namespace {

using lingtu::message::NavigationGoalState;
using lingtu::nav::endpoint::AutonomyOutcome;
using lingtu::nav::endpoint::AutonomyOutcomeKind;
using lingtu::nav::endpoint::CommandAck;
using lingtu::nav::endpoint::CommandIngress;
using lingtu::nav::endpoint::CommandIngressRequest;
using lingtu::nav::endpoint::GoalAutonomyEvent;
using lingtu::nav::endpoint::GoalCancelRequest;
using lingtu::nav::endpoint::GoalFrame;
using lingtu::nav::endpoint::GoalInterrupt;
using lingtu::nav::endpoint::GoalPlanActions;
using lingtu::nav::endpoint::GoalPlanAdmissionContext;
using lingtu::nav::endpoint::GoalPlanAdvanceContext;
using lingtu::nav::endpoint::GoalPlanController;
using lingtu::nav::endpoint::GoalPlanMapIdentityResult;
using lingtu::nav::endpoint::GoalPlanOrigin;
using lingtu::nav::endpoint::GoalPlanPathActivation;
using lingtu::nav::endpoint::GoalPlanRequest;
using lingtu::nav::endpoint::GoalPlanStatus;
using lingtu::nav::endpoint::GoalPlanTarget;
using lingtu::nav::endpoint::GoalReplanIdentity;
using lingtu::nav::endpoint::GoalReplanTrigger;
using lingtu::nav::endpoint::GoalReplanTriggerKind;
using lingtu::nav::endpoint::GoalRuntime;
using lingtu::nav::endpoint::GoalStepResult;
using lingtu::nav::endpoint::GoalTerminalActions;
using lingtu::nav::endpoint::GoalTerminalIntent;
using lingtu::nav::endpoint::MotionStop;
using lingtu::nav::endpoint::MotionStopActions;
using lingtu::nav::endpoint::TerminalStopPolicy;

void require(bool condition, const char *message) {
  if (!condition) {
    std::fprintf(stderr, "test_goal_replan_runtime_coordinator: FAIL: %s\n", message);
    std::exit(1);
  }
}

bool near(double lhs, double rhs) { return std::abs(lhs - rhs) < 1e-9; }

struct Fixture {
  lingtu::nav::plan::MapIdentity map_identity{"field", 7, "map"};
  bool map_lookup_available{true};
  std::vector<GoalPlanStatus> statuses;
  std::vector<GoalPlanPathActivation> activations;
  mutable std::mutex planner_requests_mutex;
  std::vector<lingtu::nav::plan::GlobalPlanRequest> planner_requests;
  std::atomic<int> planner_calls{0};
  std::atomic<int> fail_on_call{0};
  std::string search_failure{"planned_failure"};
  std::atomic<int> throw_on_call{0};
  std::atomic<int> block_on_call{0};
  std::atomic<bool> release_blocked{false};
  std::atomic<int> cancelled_plans{0};
  int stop_control_calls{0};
  int clear_motion_calls{0};
  int keep_zero_calls{0};
  bool clear_motion_ok{true};
  bool keep_zero_ok{true};
  bool inspection_active{false};
  int inspection_plan_ready_calls{0};
  int inspection_leg_failed_calls{0};
  lingtu::nav::endpoint::GoalPlanInspectionDecision inspection_decision;
  int reset_recovery_calls{0};
  GoalPlanController goal_plan;
  MotionStop motion_stop;
  GoalRuntime coordinator;

  explicit Fixture(lingtu::nav::endpoint::NavFsmConfig fsm_config = {})
      : goal_plan(
            [this](const lingtu::nav::plan::GlobalPlanRequest &request,
                   const lingtu::nav::plan::GlobalPlanCancelCheck &cancelled) {
              lingtu::nav::plan::GlobalPlanResult result;
              {
                std::lock_guard<std::mutex> lock(planner_requests_mutex);
                planner_requests.push_back(request);
              }
              const int call = ++planner_calls;
              result.overlay_revision = request.temporary_overlay.revision;
              result.overlay_frame_epoch = request.temporary_overlay.frame_epoch;
              result.overlay_obstacle_generation = request.temporary_overlay.obstacle_generation;
              if (block_on_call.load() == call) {
                while (!release_blocked.load() && !cancelled()) {
                  std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
              }
              if (cancelled()) {
                ++cancelled_plans;
                result.cancelled = true;
                return result;
              }
              if (throw_on_call.load() == call) {
                throw std::runtime_error("planned_exception");
              }
              if (fail_on_call.load() == call) {
                result.failure_reason = search_failure;
                result.map_identity = map_identity;
                return result;
              }
              result.ok = true;
              result.reached_goal = true;
              result.map_identity = map_identity;
              result.path = {request.start, request.goal};
              return result;
            },
            goalActions()),
        motion_stop(true, stopActions()),
        coordinator(goal_plan, motion_stop,
                    GoalTerminalActions{[](const std::string &) {},
                                        [](const std::string &) {}, [] {},
                                        [this] { ++reset_recovery_calls; }},
                    fsm_config) {}

  ~Fixture() { release_blocked.store(true); }

  GoalPlanActions goalActions() {
    GoalPlanActions actions;
    actions.preempt_rolling = [](const std::string &) { return true; };
    actions.clear_external_inspection = [] {};
    actions.current_map_identity = [this] {
      return map_lookup_available ? GoalPlanMapIdentityResult{map_identity, {}}
                                  : GoalPlanMapIdentityResult{std::nullopt, "lookup_pending"};
    };
    actions.publish_status = [this](const GoalPlanStatus &status) { statuses.push_back(status); };
    actions.inspection_active = [this] { return inspection_active; };
    actions.inspection_leg_failed = [this](const std::string &, double) {
      ++inspection_leg_failed_calls;
    };
    actions.inspection_pause = [](const std::string &) {};
    actions.inspection_plan_ready = [this](double) {
      ++inspection_plan_ready_calls;
      return inspection_decision;
    };
    actions.activate_path = [this](const GoalPlanPathActivation &activation) {
      activations.push_back(activation);
    };
    return actions;
  }

  MotionStopActions stopActions() {
    MotionStopActions actions;
    actions.abort_goals = [this](const std::string &reason) {
      goal_plan.abortAll(reason);
    };
    actions.hold = [](const std::string &) {};
    actions.sync_goal_diagnostics = [] {};
    actions.rolling_segment_active = [] { return false; };
    actions.preempt_rolling_segment = [](const std::string &) { return true; };
    actions.clear_motion_outputs = [this](const std::string &) {
      ++clear_motion_calls;
      return clear_motion_ok;
    };
    actions.suspend_motion_outputs = [](const std::string &) { return true; };
    actions.cancel_control = [] {};
    actions.stop_control = [this] { ++stop_control_calls; };
    actions.latch_estop = [](const std::string &) {};
    actions.clear_control_estop = [] { return true; };
    actions.resume_control = [] { return true; };
    actions.cancel_inspection = [](const std::string &) {};

    actions.set_autonomy_request_not_before = [](double) {};
    actions.persist_estop_latch = [](const std::string &) { return true; };
    actions.clear_persisted_estop_latch = [] { return true; };
    actions.publish_zero = [this] {
      ++keep_zero_calls;
      return keep_zero_ok;
    };
    actions.clear_global_path = [] {};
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
    context.frame_epoch = 3U;
    return context;
  }

  GoalPlanRequest request(std::string task_id = "task-a",
                          std::string request_id = "request-a") const {
    GoalPlanRequest result;
    result.task_id = std::move(task_id);
    result.request_id = std::move(request_id);
    result.origin = GoalPlanOrigin::kExternal;
    result.source_stamp_s = 1.0;
    result.target = GoalPlanTarget{nav_kernel::Vec3{4.0, 1.0, 0.0}, 0.25};
    return result;
  }

  void activate(const GoalPlanRequest &goal) {
    require(goal_plan.submit(goal, admission()).accepted, "fixture goal submission failed");
    for (int i = 0; i < 1000; ++i) {
      const auto result = goal_plan.advance(GoalPlanAdvanceContext{3U, {}, 2.0});
      if (result.path_activated) {
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    require(false, "fixture goal planning did not complete");
  }

  GoalFrame frameInput(double steady_now_s, double wall_now_s) const {
    GoalFrame input;
    input.steady_now_s = steady_now_s;
    input.wall_now_s = wall_now_s;
    input.fresh_admission = admission();
    input.inspection_active = inspection_active;
    return input;
  }

  GoalFrame frameInput(double time_s) const { return frameInput(time_s, time_s); }

  GoalReplanIdentity activeIdentity() const {
    const auto snapshot = goal_plan.snapshot();
    require(snapshot.active_map_identity.has_value(), "fixture active map identity missing");
    return GoalReplanIdentity{snapshot.active_task_id, snapshot.active_request_id,
                              snapshot.active_goal_epoch, *snapshot.active_map_identity};
  }

  std::vector<lingtu::nav::plan::GlobalPlanRequest> plannerRequests() const {
    std::lock_guard<std::mutex> lock(planner_requests_mutex);
    return planner_requests;
  }

  GoalAutonomyEvent recoveryEvent() const {
    // A located blockage well clear of the start; lifecycle tests ignore its overlay.
    GoalReplanTrigger trigger;
    trigger.reason = "local_recovery_exhausted";
    trigger.goal = activeIdentity();
    trigger.blocked_point = lingtu::nav::plan::GlobalPlanPoint{2.0, 0.0, 0.0};
    trigger.obstacle_generation = 9U;
    return {
        AutonomyOutcome{AutonomyOutcomeKind::kGoalFailed, "local_recovery_exhausted", false,
                            trigger},
        goal_plan.snapshot(),
        false,
        false,
    };
  }

  GoalAutonomyEvent blockedEvent(double x) const {
    GoalReplanTrigger trigger;
    trigger.kind = GoalReplanTriggerKind::kLocalPlanningBlocked;
    trigger.reason = "local_no_path";
    trigger.goal = activeIdentity();
    trigger.blocked_point = lingtu::nav::plan::GlobalPlanPoint{x, 0.0, 0.0};
    trigger.obstacle_generation = 9U;
    return {
        AutonomyOutcome{AutonomyOutcomeKind::kGoalFailed, "local_no_path", false,
                            trigger},
        goal_plan.snapshot(),
        false,
        false,
    };
  }

  GoalAutonomyEvent reachedEvent() const {
    return {
        AutonomyOutcome{AutonomyOutcomeKind::kGoalReached,
                        "planner_specific_reached_reason", true, std::nullopt, false},
        goal_plan.snapshot(),
        false,
        false,
    };
  }

  GoalStepResult arm(double time_s) {
    const auto frame = frameInput(time_s);
    const auto event = recoveryEvent();
    return coordinator.handleAutonomyOutcome(frame, event);
  }

  void waitForPlannerCalls(int expected, const char *message, int limit = 2000) {
    for (int i = 0; i < limit; ++i) {
      if (planner_calls.load() >= expected) {
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::fprintf(
        stderr,
        "test_goal_replan_runtime_coordinator: planner call wait timeout expected=%d actual=%d\n",
        expected, planner_calls.load());
    require(false, message);
  }
  GoalStepResult
  waitForPlanning(const std::function<bool(const GoalStepResult &)> &predicate,
                  double start_s, int limit = 2000) {
    GoalStepResult last_result;
    for (int i = 0; i < limit; ++i) {
      auto result = coordinator.advancePlanningCycle(frameInput(start_s + i * 0.001));
      if (predicate(result)) {
        return result;
      }
      last_result = result;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::fprintf(stderr,
                 "test_goal_replan_runtime_coordinator: wait timeout start_s=%.3f "
                 "last_reason=%s last_terminal=%d last_path_activated=%d\n",
                 start_s, last_result.reason.c_str(), last_result.terminal_intent.has_value(),
                 last_result.plan_advance.path_activated);
    require(false, "timed out waiting for coordinator result");
    return {};
  }

  GoalStepResult startReplan(double time_s) {
    const auto armed = arm(time_s);
    require(armed.handled && armed.reason == "backoff_pending", "fixture failed to arm replan");
    auto started = coordinator.advancePlanningCycle(frameInput(time_s + 0.5));
    require(started.replan_started, "fixture failed to start replan");
    return started;
  }

  void commitTerminal(const GoalStepResult &result) {
    require(result.terminal_intent.has_value(), "terminal intent missing");
    const auto serviced = coordinator.serviceTerminal(result);
    require(serviced.delivery_acknowledged, "terminal intent did not commit after stop");
  }

  auto tryCommitTerminal(const GoalStepResult &result) {
    require(result.terminal_intent.has_value(), "terminal intent missing");
    const auto stopped =
        motion_stop.commitGoalTerminalAfterStop(result.terminal_intent->reason);
    if (stopped.accepted) {
      goal_plan.applyTerminal(*result.terminal_intent);
    }
    return stopped;
  }

  std::size_t countStatus(const std::string &task_id, NavigationGoalState state) const {
    std::size_t count = 0U;
    for (const auto &status : statuses) {
      if (status.task_id == task_id && status.state == state) {
        ++count;
      }
    }
    return count;
  }
};

void testNormalReplanChainHasNoIntermediateTerminal() {
  Fixture fixture;
  fixture.activate(fixture.request());
  require(fixture.statuses.size() == 2U, "fixture did not activate exactly one goal");

  const auto failed_frame = fixture.frameInput(10.0);
  const auto failure_event = fixture.recoveryEvent();
  const auto armed = fixture.coordinator.handleAutonomyOutcome(failed_frame, failure_event);
  require(armed.handled && armed.reason == "backoff_pending",
          "eligible local recovery failure did not arm backoff");
  require(!armed.terminal_intent.has_value(), "normal replan arm returned a terminal intent");
  require(fixture.stop_control_calls == 0 && fixture.clear_motion_calls == 0,
          "normal replan entered the explicit stop transaction");
  require(fixture.statuses.size() == 2U,
          "normal replan published an intermediate lifecycle state while arming");

  const auto waiting = fixture.coordinator.advancePlanningCycle(fixture.frameInput(10.499));
  require(waiting.handled && waiting.reason == "backoff_pending" && waiting.zero_kept_fresh &&
              !waiting.replan_started,
          "backoff tick did not hold with a fresh zero");

  const auto started = fixture.coordinator.advancePlanningCycle(fixture.frameInput(10.5));
  require(started.handled && started.replan_started && started.reason == "replan_started",
          "deadline tick did not start one replan");
  require(fixture.statuses.size() == 3U &&
              fixture.statuses.back().state == NavigationGoalState::Planning,
          "replan start did not publish Planning");

  bool completed = false;
  for (int i = 0; i < 1000; ++i) {
    const auto result =
        fixture.coordinator.advancePlanningCycle(fixture.frameInput(10.501 + i * 0.001));
    if (result.plan_advance.path_activated) {
      require(result.reason == "replan_completed", "successful replan completion reason changed");
      require(!result.terminal_intent.has_value(),
              "successful replan requested a terminal intent");
      completed = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  require(completed, "replan did not complete");
  require(fixture.planner_calls == 2, "normal chain did not execute exactly one replan");
  require(fixture.statuses.size() == 4U &&
              fixture.statuses.back().state == NavigationGoalState::PathActive,
          "successful replan did not restore PathActive");
  for (const auto &status : fixture.statuses) {
    require(!lingtu::message::isTerminalNavigationGoalState(status.state),
            "successful replan published an intermediate terminal");
  }
}

void testInputGapPausesInFlightReplanWithoutTerminal() {
  Fixture fixture;
  fixture.activate(fixture.request());
  fixture.block_on_call.store(2);
  (void)fixture.startReplan(70.0);
  fixture.waitForPlannerCalls(2, "input-gap planner call did not start");

  auto held_input = fixture.frameInput(70.6);
  held_input.fresh_admission.input_ready = false;
  held_input.fresh_admission.input_gate_reason = "collision_stale";
  const auto held = fixture.coordinator.advancePlanningCycle(held_input);

  require(held.handled && held.reason == "input_gate_hold_pending" && held.zero_kept_fresh &&
              !held.terminal_intent.has_value(),
          "input gap cancelled or terminalized an in-flight replan");
  require(fixture.goal_plan.snapshot().active_task_id == "task-a" &&
              fixture.cancelled_plans.load() == 0 && fixture.keep_zero_calls == 0,
          "input gap changed the active goal or made runtime publish zero");

  fixture.release_blocked.store(true);
  bool resumed = false;
  for (int i = 0; i < 1000; ++i) {
    const auto result =
        fixture.coordinator.advancePlanningCycle(fixture.frameInput(70.7 + i * 0.001));
    if (result.plan_advance.path_activated) {
      resumed = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  require(resumed && fixture.goal_plan.snapshot().active_task_id == "task-a",
          "in-flight replan did not resume after input gap cleared");
}


void testLegacyRecoveryReasonWithoutTypedTriggerDoesNotArm() {
  Fixture fixture;
  fixture.activate(fixture.request());
  auto legacy_event = fixture.recoveryEvent();
  legacy_event.outcome.replan_trigger.reset();

  const auto ignored =
      fixture.coordinator.handleAutonomyOutcome(fixture.frameInput(10.0), legacy_event);

  require(!ignored.handled && !ignored.replan_started && !ignored.terminal_intent.has_value(),
          "legacy kGoalFailed plus reason text must not request a global replan");
  require(fixture.stop_control_calls == 0 && fixture.clear_motion_calls == 0 &&
              fixture.planner_calls.load() == 1 &&
              fixture.coordinator.snapshot().state ==
                  lingtu::nav::endpoint::NavState::Controlling,
          "untyped recovery text changed motion or retry ownership");
}

void testExternalTerminalFailureWaitsForStopAndEndsWithoutReplanning() {
  Fixture fixture;
  fixture.activate(fixture.request());
  auto event = fixture.recoveryEvent();
  event.outcome.replan_trigger.reset();
  event.outcome.terminal_failure_intent = true;
  event.outcome.reason = "localization_not_tracking";
  const auto pending = fixture.coordinator.handleAutonomyOutcome(fixture.frameInput(10.0), event);
  require(pending.handled && pending.terminal_intent && !pending.replan_started &&
              fixture.planner_calls.load() == 1,
          "external terminal failure must surface one terminal without restarting planning");
  fixture.clear_motion_ok = false;
  require(!fixture.tryCommitTerminal(pending).accepted &&
              fixture.countStatus("task-a", NavigationGoalState::Failed) == 0U &&
              fixture.goal_plan.snapshot().active_task_id == "task-a",
          "external failure committed before motion stop cleared");
  fixture.clear_motion_ok = true;
  fixture.commitTerminal(pending);
  require(fixture.countStatus("task-a", NavigationGoalState::Failed) == 1U &&
              fixture.statuses.back().reason == "localization_not_tracking" &&
              fixture.statuses.back().request_id == "request-a" &&
              fixture.goal_plan.snapshot().active_task_id.empty() &&
              fixture.planner_calls.load() == 1,
          "confirmed external failure did not clear the goal with its reason");
}

void testStaleExternalTerminalFailureCannotEndTheCurrentGoal() {
  Fixture fixture;
  fixture.activate(fixture.request());
  auto event = fixture.recoveryEvent();
  event.outcome.replan_trigger.reset();
  event.outcome.terminal_failure_intent = true;
  event.outcome.reason = "dynamic_resume_timeout";
  event.goal_snapshot.active_goal_epoch += 1U;
  const auto ignored = fixture.coordinator.handleAutonomyOutcome(fixture.frameInput(10.0), event);
  require(ignored.handled && ignored.reason == "stale_autonomy_failure_ignored" &&
              !ignored.terminal_intent && fixture.stop_control_calls == 0 &&
              fixture.goal_plan.snapshot().active_task_id == "task-a",
          "a stale external timeout stopped a different goal generation");
}

void testHandleAutonomyOutcomeDoesNotAdvanceOrResume() {
  Fixture fixture;
  fixture.activate(fixture.request());
  fixture.block_on_call.store(2);
  (void)fixture.startReplan(260.0);
  fixture.waitForPlannerCalls(2, "planner call wait timed out");
  const auto queued =
      fixture.goal_plan.submit(fixture.request("task-b", "request-b"), fixture.admission());
  require(queued.accepted && queued.reason == "planning_queued",
          "outcome-only fixture did not queue B");
  for (int i = 0; i < 2000 && fixture.cancelled_plans.load() < 1; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  require(fixture.cancelled_plans.load() == 1,
          "outcome-only fixture did not make the cancelled completion ready");

  const auto before = fixture.goal_plan.snapshot();
  const auto activation_count = fixture.activations.size();
  auto event = fixture.recoveryEvent();
  event.outcome = AutonomyOutcome{};
  const auto result = fixture.coordinator.handleAutonomyOutcome(fixture.frameInput(260.6), event);
  const auto after = fixture.goal_plan.snapshot();

  require(!result.plan_advance.completion_consumed && !result.plan_advance.path_activated &&
              !result.pending_resumed && !result.replan_started,
          "outcome handling advanced planner state");
  require(before.busy && before.pending_plan_queued && after.busy && after.pending_plan_queued &&
              after.pending_task_id == "task-b" && fixture.activations.size() == activation_count,
          "outcome handling drained or resumed queued planning");
}

void testAdvancePlanningCycleProgressesWithoutAutonomyOutcome() {
  Fixture fixture;
  require(fixture.goal_plan.submit(fixture.request(), fixture.admission()).accepted,
          "cycle-only fixture goal submission failed");

  bool activated = false;
  for (int i = 0; i < 2000; ++i) {
    const auto result =
        fixture.coordinator.advancePlanningCycle(fixture.frameInput(270.0 + i * 0.001));
    if (result.plan_advance.path_activated) {
      activated = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  require(activated && fixture.planner_calls.load() == 1 &&
              fixture.goal_plan.snapshot().active_task_id == "task-a",
          "advancePlanningCycle did not progress a planner completion without an outcome");
}

void testLocatedBlockagesAccumulateIntoReplacementOverlay() {
  Fixture fixture;
  fixture.activate(fixture.request());
  const auto replanAround = [&](double time_s, double x) {
    const auto armed =
        fixture.coordinator.handleAutonomyOutcome(fixture.frameInput(time_s), fixture.blockedEvent(x));
    require(armed.handled && armed.reason == "backoff_pending" && !armed.terminal_intent,
            "located blockage did not arm a replacement search");
    const auto started = fixture.coordinator.advancePlanningCycle(fixture.frameInput(time_s + 0.5));
    require(started.replan_started, "located blockage did not start a replacement search");
    fixture.waitForPlanning(
        [](const GoalStepResult &result) { return result.plan_advance.path_activated; },
        time_s + 0.501);
  };

  replanAround(10.0, 2.0);
  auto requests = fixture.plannerRequests();
  require(requests.size() == 2U && requests.front().temporary_overlay.empty(),
          "initial search must not carry a temporary overlay");
  const auto &first = requests.back().temporary_overlay;
  require(first.blocked_regions.size() == 1U && first.revision == 1U && first.frame_epoch == 3U &&
              first.obstacle_generation == 9U &&
              near(first.blocked_regions[0].center.x, 2.0) &&
              near(first.blocked_regions[0].radius_xy_m, 0.3) &&
              near(first.blocked_regions[0].min_z, -1.0) &&
              near(first.blocked_regions[0].max_z, 1.0),
          "replacement search did not avoid the located blockage");

  replanAround(20.0, 3.0);
  requests = fixture.plannerRequests();
  const auto &second = requests.back().temporary_overlay;
  require(requests.size() == 3U && second.blocked_regions.size() == 2U && second.revision == 2U &&
              near(second.blocked_regions[0].center.x, 2.0) &&
              near(second.blocked_regions[1].center.x, 3.0),
          "a later replacement must keep avoiding earlier blockages of the same goal");
}

void testBlockageInsideStartKeepOutStillReplans() {
  Fixture fixture;
  fixture.activate(fixture.request());
  // Default planner body radius is 0.25 m; 0.3 m leaves no room for a keep-out
  // beside the start, so the coordinator omits the degenerate region and still
  // replans from the current pose instead of terminating the goal.
  const auto armed =
      fixture.coordinator.handleAutonomyOutcome(fixture.frameInput(10.0), fixture.blockedEvent(0.3));
  require(armed.handled && armed.reason == "backoff_pending", "blockage did not arm");
  const auto due = fixture.coordinator.advancePlanningCycle(fixture.frameInput(10.5));
  require(due.replan_started && due.reason == "replan_started" &&
              !due.terminal_intent.has_value(),
          "a blockage near the start must still replan instead of terminating the goal");
  fixture.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.path_activated; },
      10.501);
  const auto requests = fixture.plannerRequests();
  require(fixture.planner_calls.load() == 2 && requests.size() == 2U &&
              requests.back().temporary_overlay.empty(),
          "degenerate start-overlapping keep-out must not be attached to the replan");
}

void testRecoveryFailureOnlyArmsUntilAdvanceDeadline() {
  Fixture fixture;
  fixture.activate(fixture.request());
  const auto frame = fixture.frameInput(280.0);
  const auto event = fixture.recoveryEvent();

  const auto armed = fixture.coordinator.handleAutonomyOutcome(frame, event);
  require(armed.handled && armed.reason == "backoff_pending" && !armed.replan_started &&
              !armed.plan_advance.completion_consumed && fixture.planner_calls.load() == 1,
          "recovery outcome did more than arm bounded retry");

  const auto early = fixture.coordinator.advancePlanningCycle(fixture.frameInput(280.499));
  require(early.handled && early.reason == "backoff_pending" && !early.replan_started &&
              fixture.planner_calls.load() == 1,
          "advancePlanningCycle started retry before the 0.5 second deadline");

  const auto due = fixture.coordinator.advancePlanningCycle(fixture.frameInput(280.5));
  require(due.handled && due.reason == "replan_started" && due.replan_started,
          "advancePlanningCycle did not exclusively start retry at the deadline");
}

void testDrainPendingCycleDoesNotAdvanceOrStartRetry() {
  Fixture completion;
  completion.block_on_call.store(1);
  require(completion.goal_plan.submit(completion.request(), completion.admission()).accepted,
          "drain-isolation planner submission failed");
  completion.waitForPlannerCalls(1, "planner call wait timed out");
  completion.release_blocked.store(true);
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  const auto before = completion.goal_plan.snapshot();
  const std::size_t activation_count = completion.activations.size();
  const auto drained = completion.coordinator.drainPendingCycle(completion.frameInput(300.0));
  const auto after = completion.goal_plan.snapshot();
  require(!drained.plan_advance.completion_consumed && !drained.plan_advance.path_activated &&
              !drained.replan_started && !drained.pending_resumed && before.busy == after.busy &&
              completion.activations.size() == activation_count,
          "pending drain consumed a ready planner completion");
  const auto activated = completion.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.path_activated; },
      300.0);
  require(activated.reason == "plan_advanced",
          "planning phase did not consume completion left by pending drain");

  Fixture retry;
  retry.activate(retry.request());
  require(retry.arm(310.0).reason == "backoff_pending", "drain-isolation retry did not arm");
  const auto no_start = retry.coordinator.drainPendingCycle(retry.frameInput(310.5));
  require(!no_start.replan_started && retry.planner_calls.load() == 1 &&
              retry.coordinator.snapshot().backoff_pending,
          "pending drain started a due bounded retry");
  const auto due = retry.coordinator.advancePlanningCycle(retry.frameInput(310.5));
  require(due.replan_started && due.reason == "replan_started",
          "planning phase did not retain exclusive bounded-start ownership");
}

void testSteadyClockOwnsRetryDeadlineAcrossWallRegression() {
  Fixture fixture;
  fixture.activate(fixture.request());

  const auto observed = fixture.coordinator.advancePlanningCycle(fixture.frameInput(320.0, 1000.0));
  require(!observed.terminal_intent.has_value() &&
              fixture.coordinator.snapshot().state !=
                  lingtu::nav::endpoint::NavState::Cancelled,
          "initial dual-clock observation failed");
  const auto wall_regressed =
      fixture.coordinator.advancePlanningCycle(fixture.frameInput(320.1, 900.0));
  require(!wall_regressed.terminal_intent.has_value() &&
              fixture.coordinator.snapshot().state !=
                  lingtu::nav::endpoint::NavState::Cancelled,
          "wall-clock regression cancelled the steady-clock retry");

  const auto event = fixture.recoveryEvent();
  const auto armed =
      fixture.coordinator.handleAutonomyOutcome(fixture.frameInput(320.2, 800.0), event);
  require(armed.reason == "backoff_pending" &&
              (fixture.coordinator.snapshot().deadline_s > 320.699 &&
               fixture.coordinator.snapshot().deadline_s < 320.701),
          "retry deadline was not based on steady time");
  const auto early = fixture.coordinator.advancePlanningCycle(fixture.frameInput(320.699, 5000.0));
  require(early.reason == "backoff_pending" && !early.replan_started,
          "wall-clock jump started retry before its steady deadline");
  const auto due = fixture.coordinator.advancePlanningCycle(fixture.frameInput(320.7, 100.0));
  require(due.replan_started && due.reason == "replan_started",
          "wall-clock regression moved the steady retry deadline");
}

void testInvalidWallTimeFailsClosedBeforePlannerAdvance() {
  Fixture fixture;
  fixture.activate(fixture.request());
  fixture.block_on_call.store(2);
  require(fixture.goal_plan.submit(fixture.request("task-b", "request-b"), fixture.admission())
              .accepted,
          "invalid-wall fixture replacement submission failed");
  fixture.waitForPlannerCalls(2, "planner call wait timed out");
  fixture.release_blocked.store(true);
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  const std::size_t activation_count = fixture.activations.size();

  const auto failed = fixture.coordinator.advancePlanningCycle(
      fixture.frameInput(330.0, std::numeric_limits<double>::quiet_NaN()));
  require(failed.reason == "invalid_wall_time" && failed.terminal_intent.has_value() &&
              !failed.plan_advance.completion_consumed && !failed.plan_advance.path_activated &&
              fixture.activations.size() == activation_count &&
              fixture.coordinator.snapshot().state !=
                  lingtu::nav::endpoint::NavState::Cancelled,
          "invalid wall time reached GoalPlan or cancelled the steady-clock retry");
  fixture.commitTerminal(failed);
  require(fixture.countStatus("task-a", NavigationGoalState::Failed) == 1U &&
              fixture.goal_plan.snapshot().active_task_id.empty(),
          "invalid wall time did not commit one durable Failed terminal");
}
void testExternalGoalReachedDefersStableTerminalUntilStop() {
  Fixture fixture;
  fixture.activate(fixture.request());
  const std::size_t statuses_before_reached = fixture.statuses.size();

  const auto frame = fixture.frameInput(15.0);
  const auto event = fixture.reachedEvent();
  const auto reached = fixture.coordinator.handleAutonomyOutcome(frame, event);

  require(reached.handled && reached.reason == "goal_reached" &&
              reached.terminal_intent.has_value(),
          "external goal reach did not surface one stable terminal intent");
  require(fixture.statuses.size() == statuses_before_reached &&
              fixture.countStatus("task-a", NavigationGoalState::Reached) == 0U,
          "external goal reach published terminal before commit");
  require(fixture.goal_plan.snapshot().active_task_id == "task-a" &&
              fixture.stop_control_calls == 0,
          "deferring external reach mutated the active goal or stopped motion directly");
  fixture.commitTerminal(reached);
  require(fixture.countStatus("task-a", NavigationGoalState::Reached) == 1U &&
              fixture.goal_plan.snapshot().active_task_id.empty(),
          "external goal reach did not commit one Reached terminal");
}
void testStaleGoalReachedIdentityIsIgnored() {
  auto run = [](const std::function<void(GoalAutonomyEvent &)> &mutate) {
    Fixture fixture;
    fixture.activate(fixture.request());
    const std::size_t statuses_before_reached = fixture.statuses.size();
    auto event = fixture.reachedEvent();
    mutate(event);
    const auto frame = fixture.frameInput(17.0);
    const auto ignored = fixture.coordinator.handleAutonomyOutcome(frame, event);
    require(ignored.handled && ignored.reason == "stale_autonomy_goal_reached_ignored" &&
                !ignored.terminal_intent.has_value(),
            "stale goal reach identity was not ignored");
    require(fixture.statuses.size() == statuses_before_reached &&
                fixture.goal_plan.snapshot().active_task_id == "task-a" &&
                fixture.stop_control_calls == 0,
            "stale goal reach changed the active lifecycle");
  };

  run([](GoalAutonomyEvent &event) {
    event.goal_snapshot.active_task_id = "stale-task";
  });
  run([](GoalAutonomyEvent &event) {
    event.goal_snapshot.active_request_id = "stale-request";
  });
  run([](GoalAutonomyEvent &event) { ++event.goal_snapshot.active_goal_epoch; });
}
void testGoalReachedMapDriftFailsClosed() {
  Fixture fixture;
  fixture.activate(fixture.request());
  const auto frame = fixture.frameInput(18.0);
  auto event = fixture.reachedEvent();
  event.goal_snapshot.active_map_identity->content_epoch = 8;

  const auto failed = fixture.coordinator.handleAutonomyOutcome(frame, event);

  require(failed.handled && failed.reason == "active_goal_map_identity_changed" &&
              failed.terminal_intent.has_value(),
          "same-ID reached map drift did not fail closed");
  require(fixture.countStatus("task-a", NavigationGoalState::Failed) == 0U &&
              fixture.countStatus("task-a", NavigationGoalState::Reached) == 0U,
          "reached map drift published terminal before the stop barrier");
  fixture.commitTerminal(failed);
  require(fixture.countStatus("task-a", NavigationGoalState::Failed) == 1U &&
              fixture.countStatus("task-a", NavigationGoalState::Reached) == 0U,
          "reached map drift did not commit exactly one Failed terminal");
}
void testGoalReachedHonorsCurrentMapDrift() {
  Fixture drift;
  drift.activate(drift.request());
  auto drift_input = drift.frameInput(19.0);
  const auto drift_event = drift.reachedEvent();
  drift_input.map_drift = true;
  const auto failed = drift.coordinator.handleAutonomyOutcome(drift_input, drift_event);

  require(failed.reason == "active_goal_map_identity_changed" &&
              failed.terminal_intent.has_value() &&
              drift.countStatus("task-a", NavigationGoalState::Reached) == 0U,
          "current map drift was consumed as Reached");
  drift.commitTerminal(failed);
  require(drift.countStatus("task-a", NavigationGoalState::Failed) == 1U &&
              drift.countStatus("task-a", NavigationGoalState::Reached) == 0U,
          "current map drift did not commit exactly one Failed terminal");
}
void testGoalReachedRequiresStableCapturedAndCurrentPlan() {
  auto require_unstable = [](Fixture &fixture, const GoalStepResult &result) {
    require(result.handled && result.reason == "goal_reached_plan_unstable" &&
                !result.terminal_intent.has_value(),
            "unstable plan state consumed goal reach");
    require(fixture.goal_plan.snapshot().active_task_id == "task-a" &&
                fixture.countStatus("task-a", NavigationGoalState::Reached) == 0U,
            "unstable plan state changed the active lifecycle");
  };

  auto run_captured =
      [&require_unstable](const std::function<void(GoalAutonomyEvent &)> &mutate) {
        Fixture fixture;
        fixture.activate(fixture.request());
        const auto frame = fixture.frameInput(20.0);
        auto event = fixture.reachedEvent();
        mutate(event);
        require_unstable(fixture, fixture.coordinator.handleAutonomyOutcome(frame, event));
      };
  run_captured([](GoalAutonomyEvent &event) { event.goal_snapshot.busy = true; });
  run_captured(
      [](GoalAutonomyEvent &event) { event.goal_snapshot.replan_in_progress = true; });

  Fixture current_busy;
  current_busy.activate(current_busy.request());
  auto before_busy = current_busy.reachedEvent();
  current_busy.block_on_call.store(2);
  require(current_busy.goal_plan
              .submit(current_busy.request("task-b", "request-b"), current_busy.admission())
              .accepted,
          "current-busy fixture did not start replacement planning");
  current_busy.waitForPlannerCalls(2, "planner call wait timed out");
  const auto busy_frame = current_busy.frameInput(20.1);
  require_unstable(current_busy,
                   current_busy.coordinator.handleAutonomyOutcome(busy_frame, before_busy));

  Fixture current_replan;
  current_replan.activate(current_replan.request());
  auto before_replan = current_replan.reachedEvent();
  current_replan.block_on_call.store(2);
  (void)current_replan.startReplan(21.0);
  current_replan.waitForPlannerCalls(2, "planner call wait timed out");
  const auto replan_frame = current_replan.frameInput(21.6);
  require_unstable(current_replan,
                   current_replan.coordinator.handleAutonomyOutcome(replan_frame, before_replan));

  Fixture replacement;
  replacement.activate(replacement.request());
  require(replacement.arm(22.0).reason == "backoff_pending",
          "replacement fixture did not arm bounded state");
  auto before_replacement = replacement.reachedEvent();
  replacement.block_on_call.store(2);
  require(replacement.goal_plan
              .submit(replacement.request("task-b", "request-b"), replacement.admission())
              .accepted,
          "replacement fixture did not start replacement planning");
  replacement.waitForPlannerCalls(2, "planner call wait timed out");
  const auto replacement_frame = replacement.frameInput(22.1);
  require_unstable(replacement, replacement.coordinator.handleAutonomyOutcome(replacement_frame,
                                                                              before_replacement));
}
void testReachedClosesAThenResumesPendingB() {
  Fixture fixture;
  fixture.activate(fixture.request());
  fixture.block_on_call.store(2);
  (void)fixture.startReplan(23.0);
  fixture.waitForPlannerCalls(2, "planner call wait timed out");
  const auto queued =
      fixture.goal_plan.submit(fixture.request("task-b", "request-b"), fixture.admission());
  require(queued.accepted && queued.reason == "planning_queued",
          "pending-B reached fixture did not queue B");

  GoalStepResult planning;
  for (int i = 0; i < 2000; ++i) {
    planning = fixture.coordinator.advancePlanningCycle(fixture.frameInput(23.501 + i * 0.001));
    if (!fixture.goal_plan.snapshot().busy) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  const auto stable_a = fixture.goal_plan.snapshot();
  require(planning.reason == "pending_plan_ready" && !planning.pending_resumed && !stable_a.busy &&
              !stable_a.replan_in_progress && stable_a.active_task_id == "task-a" &&
              stable_a.pending_plan_queued && stable_a.pending_task_id == "task-b",
          "planning phase resumed B before the autonomy outcome");

  const auto reached_frame = fixture.frameInput(24.0);
  const auto reached_event = fixture.reachedEvent();
  const auto reached = fixture.coordinator.handleAutonomyOutcome(reached_frame, reached_event);
  require(reached.terminal_intent.has_value() && reached.reason == "goal_reached" &&
              fixture.goal_plan.snapshot().pending_plan_queued &&
              fixture.goal_plan.snapshot().pending_task_id == "task-b",
          "A reach resumed or discarded pending B before stop commit");

  fixture.commitTerminal(reached);
  const auto stopped_a = fixture.goal_plan.snapshot();
  require(stopped_a.active_task_id.empty() && stopped_a.pending_plan_queued &&
              stopped_a.pending_task_id == "task-b" &&
              fixture.countStatus("task-a", NavigationGoalState::Reached) == 1U,
          "A stop-confirmed reach did not preserve queued B");

  const auto resumed = fixture.coordinator.drainPendingCycle(reached_frame);
  require(resumed.pending_resumed && resumed.reason == "pending_plan_resumed" &&
              !fixture.goal_plan.snapshot().pending_plan_queued,
          "queued B did not resume after A commit");
  const auto activated = fixture.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.path_activated; },
      24.001);
  require(activated.plan_advance.path_activated &&
              fixture.goal_plan.snapshot().active_task_id == "task-b" &&
              fixture.countStatus("task-a", NavigationGoalState::Reached) == 1U,
          "resumed B did not activate after exactly one A Reached terminal");
}

void testContinueMotionReplacementKeepsARunningThenActivatesB() {
  Fixture fixture;
  fixture.activate(fixture.request());
  require(fixture.activations.size() == 1U &&
              fixture.goal_plan.snapshot().active_task_id == "task-a",
          "replacement fixture did not start with active A");

  auto req_b = fixture.request("task-b", "request-b");
  req_b.continue_motion = true;
  const auto submitted = fixture.coordinator.submitGoal(req_b, fixture.admission(), 30.0);
  require(submitted.plan.accepted && !submitted.preempted &&
              fixture.goal_plan.snapshot().active_task_id == "task-a" &&
              fixture.countStatus("task-a", NavigationGoalState::Cancelled) == 0U,
          "continue_motion=true interrupted A while planning B");

  const auto activated = fixture.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.path_activated; },
      30.5);
  require(activated.reason == "replacement_plan_completed" &&
              !activated.terminal_intent.has_value() &&
              fixture.goal_plan.snapshot().active_task_id == "task-b" &&
              fixture.activations.size() == 2U &&
              fixture.countStatus("task-a", NavigationGoalState::Cancelled) == 1U &&
              fixture.countStatus("task-b", NavigationGoalState::PathActive) == 1U,
          "continue_motion=true did not activate B and cancel A cleanly");
}

void testTypedTaskCancelDuringInitialPlanningUsesTicketedRuntimeTerminal() {
  Fixture fixture;
  fixture.block_on_call.store(1);
  const GoalPlanRequest goal = fixture.request();
  require(fixture.goal_plan.submit(goal, fixture.admission()).accepted,
          "initial-planning cancel fixture could not submit goal");
  fixture.waitForPlannerCalls(1, "initial-planning cancel fixture did not enter planner");
  const auto planning = fixture.goal_plan.snapshot();
  require(planning.active_task_id.empty() && planning.planning_task_id == goal.task_id,
          "initial-planning cancel fixture unexpectedly activated the goal");

  CommandIngressRequest request;
  request.client_id = "operator-a";
  request.request_id = "cancel-initial-planning";
  request.task_id = goal.task_id;
  request.raw_kind = static_cast<std::int32_t>(lingtu::message::NavigationCommandKind::TaskCancel);
  request.payload.reason = "operator_cancel";
  CommandIngress ingress;
  const auto handled =
      ingress.handle(request, [&](lingtu::message::NavigationCommandKind, const auto &payload) {
        return fixture.coordinator.cancelTask(
            GoalCancelRequest{request.task_id, request.request_id, payload.reason, 64.0});
      });

  require(handled.dispatched && handled.ack.accepted && handled.ack.reason == "cancel_requested" &&
              fixture.clear_motion_calls == 1,
          "initial-planning TaskCancel bypassed runtime terminal service");
  const auto &status = fixture.statuses.back();
  require(status.task_id == goal.task_id && status.request_id == goal.request_id &&
              status.state == NavigationGoalState::Cancelled && status.reason == "cancelled" &&
              status.project_to_navigation_state,
          "initial-planning TaskCancel did not preserve its exact terminal");
  for (int i = 0; i < 1000 && fixture.cancelled_plans.load() == 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  require(fixture.cancelled_plans.load() == 1 &&
              fixture.goal_plan.snapshot().planning_task_id.empty(),
          "initial-planning TaskCancel did not cancel the in-flight planner exactly once");
}

void testTypedTaskCancelRoutesActiveTaskThroughTicketedRuntimeTerminal() {
  Fixture fixture;
  const GoalPlanRequest goal = fixture.request();
  fixture.activate(goal);

  CommandIngressRequest request;
  request.client_id = "operator-a";
  request.request_id = "cancel-active-command";
  request.task_id = goal.task_id;
  request.raw_kind = static_cast<std::int32_t>(lingtu::message::NavigationCommandKind::TaskCancel);
  request.payload.reason = "operator_cancel";
  CommandIngress ingress;
  const auto handled =
      ingress.handle(request, [&](lingtu::message::NavigationCommandKind, const auto &payload) {
        return fixture.coordinator.cancelTask(
            GoalCancelRequest{request.task_id, request.request_id, payload.reason, 64.5});
      });

  require(handled.dispatched && handled.ack.accepted && handled.ack.reason == "cancel_requested" &&
              fixture.clear_motion_calls == 1,
          "active TaskCancel did not complete one runtime terminal service");
  const auto &status = fixture.statuses.back();
  require(status.task_id == goal.task_id && status.request_id == goal.request_id &&
              status.request_id != request.request_id &&
              status.state == NavigationGoalState::Cancelled &&
              status.project_to_navigation_state &&
              fixture.goal_plan.snapshot().active_task_id.empty(),
          "active TaskCancel lost goal identity, cancel policy, or terminal projection");
}

void testTypedTaskCancelRoutesQueuedAndReplacementPlanningWithoutStoppingActiveA() {
  {
    Fixture fixture;
    fixture.activate(fixture.request());
    fixture.block_on_call.store(2);
    require(fixture.goal_plan.replanActive(fixture.admission()).accepted,
            "queued-cancel fixture could not start active-A replan");
    fixture.waitForPlannerCalls(2, "queued-cancel fixture did not enter active-A replan");
    require(fixture.goal_plan.submit(fixture.request("task-b", "request-b"), fixture.admission())
                    .accepted &&
                fixture.goal_plan.snapshot().pending_task_id == "task-b",
            "queued-cancel fixture did not expose pending B");
    const std::size_t status_count_before = fixture.statuses.size();
    const int clear_motion_before = fixture.clear_motion_calls;

    const CommandAck cancelled = fixture.coordinator.cancelTask(
        GoalCancelRequest{"task-b", "cancel-queued-command", "operator_cancel", 65.0});
    const auto after = fixture.goal_plan.snapshot();
    require(cancelled.accepted && cancelled.reason == "cancel_requested" &&
                fixture.clear_motion_calls == clear_motion_before && !after.pending_plan_queued &&
                after.active_task_id == "task-a" && fixture.activations.size() == 1U &&
                fixture.statuses.size() == status_count_before + 1U,
            "queued B TaskCancel routed through stop/terminal service or changed active A");
    const auto &status = fixture.statuses.back();
    require(status.task_id == "task-b" && status.request_id == "cancel-queued-command" &&
                status.state == NavigationGoalState::Cancelled &&
                !status.project_to_navigation_state,
            "queued B TaskCancel changed command identity or projected over active A");
  }

  {
    Fixture fixture;
    fixture.activate(fixture.request());
    fixture.block_on_call.store(2);
    require(fixture.goal_plan.submit(fixture.request("task-b", "request-b"), fixture.admission())
                .accepted,
            "replacement-planning cancel fixture could not submit B");
    fixture.waitForPlannerCalls(2, "replacement-planning cancel fixture did not enter planner");
    const auto before = fixture.goal_plan.snapshot();
    require(before.replacement_plan_in_progress && before.planning_task_id == "task-b" &&
                before.active_task_id == "task-a",
            "replacement-planning cancel fixture did not expose planning B over active A");
    const std::size_t status_count_before = fixture.statuses.size();
    const int clear_motion_before = fixture.clear_motion_calls;

    const CommandAck cancelled = fixture.coordinator.cancelTask(
        GoalCancelRequest{"task-b", "cancel-replacement-command", "operator_cancel", 65.5});
    const auto after = fixture.goal_plan.snapshot();
    require(cancelled.accepted && cancelled.reason == "cancel_requested" &&
                fixture.clear_motion_calls == clear_motion_before &&
                after.planning_task_id.empty() && after.active_task_id == "task-a" &&
                fixture.activations.size() == 1U &&
                fixture.statuses.size() == status_count_before + 1U,
            "replacement-planning B cancel used stop service or changed active A");
    const auto &status = fixture.statuses.back();
    require(status.task_id == "task-b" && status.request_id == "cancel-replacement-command" &&
                status.state == NavigationGoalState::Cancelled &&
                !status.project_to_navigation_state,
            "replacement-planning B cancel changed command identity or projected over active A");
    for (int i = 0; i < 1000 && fixture.cancelled_plans.load() == 0; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    require(fixture.cancelled_plans.load() == 1,
            "replacement-planning B cancel did not stop its planner exactly once");
  }
}

void testTypedTaskCancelRejectsForeignTaskWithoutLifecycleEffects() {
  Fixture fixture;
  fixture.activate(fixture.request());
  fixture.block_on_call.store(2);
  auto req_b = fixture.request("task-b", "request-b");
  req_b.continue_motion = true;
  require(fixture.goal_plan.submit(req_b, fixture.admission()).accepted,
          "foreign-cancel fixture could not submit replacement B");
  fixture.waitForPlannerCalls(2, "foreign-cancel fixture did not enter planner");
  const auto before = fixture.goal_plan.snapshot();
  const std::size_t status_count_before = fixture.statuses.size();
  const int clear_motion_before = fixture.clear_motion_calls;

  const CommandAck rejected = fixture.coordinator.cancelTask(
      GoalCancelRequest{"task-foreign", "cancel-command-foreign", "operator_cancel", 63.0});
  const auto after = fixture.goal_plan.snapshot();
  require(!rejected.accepted && rejected.reason == "task_not_active",
          "foreign typed TaskCancel was not rejected by task identity");
  require(fixture.clear_motion_calls == clear_motion_before &&
              fixture.statuses.size() == status_count_before,
          "foreign typed TaskCancel triggered terminal, stop, status, or publication effects");
  require(after.planning_task_id == before.planning_task_id &&
              after.planning_request_id == before.planning_request_id &&
              after.planning_goal_epoch == before.planning_goal_epoch,
          "foreign typed TaskCancel mutated planning replacement identity");
  fixture.release_blocked.store(true);
  const auto activated = fixture.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.path_activated; },
      63.1);
  require(activated.plan_advance.path_activated &&
              fixture.goal_plan.snapshot().active_task_id == "task-b",
          "foreign typed TaskCancel prevented the untouched replacement from activating");
}

void testInspectionOutcomesSurfaceTicketedTerminalsAndRollingStaysExcluded() {
  auto require_excluded = [](Fixture &fixture, const GoalFrame &frame,
                             const GoalAutonomyEvent &event) {
    const std::size_t statuses_before = fixture.statuses.size();
    const auto excluded = fixture.coordinator.handleAutonomyOutcome(frame, event);
    require(!excluded.terminal_intent.has_value() &&
                fixture.statuses.size() == statuses_before,
            "inspection/rolling reach produced a terminal intent or status");
    require(!fixture.goal_plan.snapshot().active_task_id.empty() && fixture.stop_control_calls == 0,
            "inspection/rolling reach changed the active lifecycle");
  };

  Fixture inspection_origin;
  auto inspection_goal = inspection_origin.request();
  inspection_goal.origin = GoalPlanOrigin::kInspection;
  inspection_origin.activate(inspection_goal);
  auto inspection_frame = inspection_origin.frameInput(25.0);
  inspection_frame.inspection_active = true;
  auto inspection_event = inspection_origin.reachedEvent();
  inspection_event.inspection_active = true;
  const auto inspection_reached =
      inspection_origin.coordinator.handleAutonomyOutcome(inspection_frame, inspection_event);
  require(inspection_reached.terminal_intent.has_value() &&
              inspection_reached.reason == "goal_reached" &&
              !inspection_reached.terminal_intent->inspection_failed,
          "inspection-origin reach did not surface a terminal intent");
  require(inspection_origin.countStatus("task-a", NavigationGoalState::Reached) == 0U,
          "inspection-origin reach published before commit");
  inspection_origin.commitTerminal(inspection_reached);
  const auto &reached_status = inspection_origin.statuses.back();
  require(reached_status.task_id == "task-a" && reached_status.request_id == "request-a" &&
              reached_status.state == NavigationGoalState::Reached &&
              inspection_origin.countStatus("task-a", NavigationGoalState::Reached) == 1U,
          "inspection-origin reach did not commit one terminal preserving identity");

  Fixture inspection_failed;
  auto failed_goal = inspection_failed.request();
  failed_goal.origin = GoalPlanOrigin::kInspection;
  inspection_failed.activate(failed_goal);
  auto failed_frame = inspection_failed.frameInput(25.05);
  failed_frame.inspection_active = true;
  auto failed_event = inspection_failed.recoveryEvent();
  failed_event.inspection_active = true;
  failed_event.outcome.reason = "inspection_action_failed";
  failed_event.outcome.replan_trigger.reset();
  failed_event.outcome.terminal_failure_intent = true;
  const auto failed_result =
      inspection_failed.coordinator.handleAutonomyOutcome(failed_frame, failed_event);
  require(failed_result.terminal_intent.has_value() &&
              failed_result.reason == "inspection_action_failed" &&
              failed_result.terminal_intent->inspection_failed,
          "inspection-origin failure did not surface a terminal intent");
  inspection_failed.commitTerminal(failed_result);
  const auto &failed_status = inspection_failed.statuses.back();
  require(failed_status.state == NavigationGoalState::Failed &&
              failed_status.reason == "inspection_action_failed" &&
              inspection_failed.countStatus("task-a", NavigationGoalState::Failed) == 1U,
          "inspection-origin failure did not commit one terminal preserving status values");

  auto run_external =
      [&require_excluded](
          const std::function<void(GoalFrame &, GoalAutonomyEvent &)>
              &mutate) {
        Fixture fixture;
        fixture.activate(fixture.request());
        auto frame = fixture.frameInput(25.1);
        auto event = fixture.reachedEvent();
        mutate(frame, event);
        require_excluded(fixture, frame, event);
      };
  run_external([](GoalFrame &, GoalAutonomyEvent &event) {
    event.inspection_active = true;
  });
  run_external([](GoalFrame &frame, GoalAutonomyEvent &) {
    frame.inspection_active = true;
  });
  run_external([](GoalFrame &, GoalAutonomyEvent &event) {
    event.rolling_segment_active = true;
  });
  run_external([](GoalFrame &frame, GoalAutonomyEvent &) {
    frame.rolling_segment_active = true;
  });
  run_external([](GoalFrame &frame, GoalAutonomyEvent &) {
    frame.fresh_admission.rolling_segment_active = true;
  });
  run_external([](GoalFrame &, GoalAutonomyEvent &event) {
    event.outcome.kind = AutonomyOutcomeKind::kRollingReached;
  });
}

void testNormalReplanDoesNotTerminalizeOnZeroFailure() {
  Fixture zero_failed;
  zero_failed.activate(zero_failed.request());
  require(zero_failed.arm(30.0).reason == "backoff_pending", "zero failure fixture did not arm");
  zero_failed.keep_zero_ok = false;
  auto refreshed = zero_failed.coordinator.advancePlanningCycle(zero_failed.frameInput(30.1));
  require(refreshed.reason == "backoff_pending" && refreshed.zero_kept_fresh &&
              !refreshed.terminal_intent.has_value(),
          "backoff wait still entered the zero refresh failure path");
  require(zero_failed.countStatus("task-a", NavigationGoalState::Failed) == 0U,
          "input wait published a terminal directly");
  require(zero_failed.countStatus("task-a", NavigationGoalState::Failed) == 0U,
          "backoff wait published a terminal directly");
}

void testInspectionLocalRecoveryRetriesWithoutEndingTheWaypoint() {
  Fixture fixture;
  fixture.inspection_active = true;
  fixture.inspection_decision.tolerance =
      lingtu::nav::endpoint::GoalPlanPathTolerance{0.13, 0.07};
  auto goal = fixture.request();
  goal.origin = GoalPlanOrigin::kInspection;
  fixture.activate(goal);
  const auto original = fixture.goal_plan.snapshot();
  fixture.fail_on_call.store(2);

  auto event = fixture.recoveryEvent();
  event.inspection_active = true;
  const auto armed = fixture.coordinator.handleAutonomyOutcome(fixture.frameInput(39.0), event);
  require(armed.reason == "backoff_pending" && !armed.terminal_intent,
          "inspection local recovery ended the waypoint instead of scheduling replan");
  const auto started = fixture.coordinator.advancePlanningCycle(fixture.frameInput(39.5));
  require(started.replan_started && !started.terminal_intent,
          "active inspection waypoint could not start a shared replan");
  const auto waiting = fixture.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.completion_consumed; },
      39.501);
  require(waiting.reason == "replan_waiting" && !waiting.terminal_intent &&
              fixture.inspection_leg_failed_calls == 0,
          "temporary inspection no-path invoked business failure policy");
  const auto retained = fixture.goal_plan.snapshot();
  require(retained.active_task_id == original.active_task_id &&
              retained.active_request_id == original.active_request_id &&
              retained.active_goal_epoch == original.active_goal_epoch &&
              retained.active_origin == GoalPlanOrigin::kInspection,
          "inspection no-path changed the active waypoint identity");

  const auto retry = fixture.coordinator.snapshot();
  const auto restarted =
      fixture.coordinator.advancePlanningCycle(fixture.frameInput(retry.deadline_s));
  require(restarted.replan_started && !restarted.terminal_intent,
          "inspection waypoint did not retry its retained destination");
  const auto completed = fixture.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.path_activated; },
      retry.deadline_s + 0.001);
  require(completed.reason == "replan_completed" && fixture.activations.size() == 2U &&
              fixture.planner_calls.load() == 3 && fixture.inspection_plan_ready_calls == 2 &&
              fixture.inspection_leg_failed_calls == 0 &&
              fixture.countStatus("task-a", NavigationGoalState::Failed) == 0U &&
              fixture.activations.back().tolerance &&
              fixture.activations.back().tolerance->position_m == 0.13 &&
              fixture.activations.back().tolerance->yaw_rad == 0.07,
          "inspection replan lost arrival tolerance or emitted a premature failure");
}

void testPlannerNoPathWaitsAndRetriesSameGoal() {
  Fixture fixture;
  fixture.activate(fixture.request());
  const auto original = fixture.goal_plan.snapshot();
  fixture.fail_on_call.store(2);
  (void)fixture.startReplan(40.0);
  const auto waiting = fixture.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.completion_consumed; },
      40.501);
  require(waiting.reason == "replan_waiting" && waiting.zero_kept_fresh &&
              !waiting.terminal_intent.has_value(),
          "ordinary no-path completion terminated the task or stopped refreshing zero");
  const auto retained = fixture.goal_plan.snapshot();
  require(retained.active_task_id == original.active_task_id &&
              retained.active_request_id == original.active_request_id &&
              retained.active_goal_epoch == original.active_goal_epoch &&
              retained.active_map_identity && original.active_map_identity &&
              lingtu::nav::plan::sameMapIdentity(*retained.active_map_identity,
                                               *original.active_map_identity) &&
              retained.diagnostics.reason == "planned_failure",
          "no-path wait changed the active destination identity or hid the search failure");
  require(fixture.statuses.back().state == NavigationGoalState::PathActive &&
              fixture.statuses.back().reason == "replan_waiting" &&
              waiting.zero_kept_fresh,
          "waiting did not publish a nonterminal state or hold zero output");
  const auto retry = fixture.coordinator.snapshot();
  require(retry.state == lingtu::nav::endpoint::NavState::Planning && retry.backoff_pending,
          "ordinary no-path completion did not schedule a later retry");
  const auto early = fixture.coordinator.advancePlanningCycle(
      fixture.frameInput(retry.deadline_s - 0.001));
  require(early.reason == "backoff_pending" && early.zero_kept_fresh && !early.replan_started &&
              fixture.planner_calls.load() == 2,
          "waiting restarted too early or resumed the old local path");
  const auto started = fixture.coordinator.advancePlanningCycle(fixture.frameInput(retry.deadline_s));
  require(started.replan_started && !started.terminal_intent.has_value(),
          "retained destination could not start another global search");
  const auto completed = fixture.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.path_activated; },
      retry.deadline_s + 0.001);
  require(completed.reason == "replan_completed" && fixture.activations.size() == 2U &&
              fixture.planner_calls.load() == 3 &&
              fixture.countStatus("task-a", NavigationGoalState::Failed) == 0U,
          "waiting retry did not activate a new path without an intermediate failure");
  const auto requests = fixture.plannerRequests();
  require(requests.size() == 3U && requests[1].goal.x == requests[2].goal.x &&
              requests[1].goal.y == requests[2].goal.y &&
              requests[1].goal.z == requests[2].goal.z,
          "automatic retry changed the requested destination");
}

void testPendingReplanPauseResumeKeepsDestination() {
  Fixture fixture;
  fixture.activate(fixture.request());
  fixture.fail_on_call.store(2);
  (void)fixture.startReplan(420.0);
  const auto waiting = fixture.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.completion_consumed; },
      420.501);
  require(waiting.reason == "replan_waiting", "no-path fixture did not enter waiting");
    require(fixture.coordinator.replanPending(), "pending retry lost its source before pausing");
    require(fixture.goal_plan.applyPause("task-a", "pause-request", "operator_pause"),
            "waiting task rejected pause");
    const int calls_before_pause = fixture.planner_calls.load();
    const int zero_calls_before_pause = fixture.keep_zero_calls;
    for (double now : {430.0, 430.1}) {
      const auto paused = fixture.coordinator.advancePlanningCycle(fixture.frameInput(now));
      require(paused.reason == "task_paused" && !paused.zero_kept_fresh &&
                  !paused.replan_started && !paused.terminal_intent.has_value() &&
                  fixture.planner_calls.load() == calls_before_pause,
              "paused retry searched past its deadline, resumed motion, or ended the task");
    }
    require(fixture.keep_zero_calls == zero_calls_before_pause,
            "paused retry coordinator emitted a redundant zero command");
    auto resume_context = fixture.admission();
    resume_context.retained_path_ready = false;
    resume_context.replan_pending = fixture.coordinator.replanPending();
    const auto resume = fixture.goal_plan.canResume("task-a", "resume-request", resume_context);
    require(resume.accepted &&
                fixture.goal_plan.applyResume("task-a", "resume-request", 0.0,
                                              resume.waiting_for_replan),
            "waiting destination without an installed path rejected resume");
    auto started = fixture.coordinator.advancePlanningCycle(fixture.frameInput(431.0));
    require(started.replan_started && !started.terminal_intent.has_value(),
            "resumed retry rejected the changed command request identity");
    const auto completed = fixture.waitForPlanning(
        [](const GoalStepResult &result) { return result.plan_advance.path_activated; },
        432.0);
    const auto active = fixture.goal_plan.snapshot();
    require(completed.reason == "replan_completed" && active.active_task_id == "task-a" &&
                active.active_request_id == "resume-request" &&
                !fixture.coordinator.replanPending() &&
                fixture.countStatus("task-a", NavigationGoalState::Failed) == 0U,
            "pause/resume did not continue the same destination after waiting");
}

void testInFlightReplanPauseDrainsBeforeResume() {
  Fixture fixture;
  fixture.activate(fixture.request());
  fixture.block_on_call.store(2);
  (void)fixture.startReplan(480.0);
  fixture.waitForPlannerCalls(2, "in-flight pause search did not start");
  require(fixture.goal_plan.applyPause("task-a", "pause-request", "operator_pause"),
          "in-flight search rejected task pause");
  const int zero_calls_before_pause = fixture.keep_zero_calls;
  for (int i = 0; i < 2000; ++i) {
    const auto held = fixture.coordinator.advancePlanningCycle(
        fixture.frameInput(481.0 + i * 0.001));
    require(held.reason == "task_paused" && !held.zero_kept_fresh && !held.replan_started &&
                !held.plan_advance.path_activated && !held.terminal_intent.has_value() &&
                fixture.activations.size() == 1U && fixture.planner_calls.load() == 2,
            "paused search activated a cancelled path, searched again, or terminated the goal");
    if (!fixture.goal_plan.snapshot().busy) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  require(fixture.keep_zero_calls == zero_calls_before_pause,
          "paused in-flight search coordinator emitted a redundant zero command");
  require(!fixture.goal_plan.snapshot().busy && fixture.cancelled_plans.load() == 1 &&
              fixture.goal_plan.snapshot().active_paused && fixture.coordinator.replanPending() &&
              fixture.coordinator.snapshot().state ==
                  lingtu::nav::endpoint::NavState::Paused &&
              fixture.coordinator.snapshot().backoff_pending,
          "cancelled paused search did not drain into a retained retry");
  auto resume_context = fixture.admission();
  resume_context.retained_path_ready = false;
  resume_context.replan_pending = fixture.coordinator.replanPending();
  const auto resume = fixture.goal_plan.canResume("task-a", "resume-request", resume_context);
  require(resume.accepted &&
              fixture.goal_plan.applyResume("task-a", "resume-request", 0.0,
                                            resume.waiting_for_replan),
          "drained paused search rejected resume without an installed path");
  const auto started = fixture.coordinator.advancePlanningCycle(fixture.frameInput(500.0));
  require(started.replan_started && !started.terminal_intent.has_value(),
          "resumed paused search stayed stuck in flight");
  const auto completed = fixture.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.path_activated; },
      500.001);
  require(completed.reason == "replan_completed" && fixture.activations.size() == 2U &&
              fixture.goal_plan.snapshot().active_task_id == "task-a" &&
              fixture.goal_plan.snapshot().active_request_id == "resume-request" &&
              fixture.countStatus("task-a", NavigationGoalState::Failed) == 0U &&
              fixture.countStatus("task-a", NavigationGoalState::Cancelled) == 0U,
          "resumed cancelled search did not complete the same retained destination");
}


void testSameTaskCanReplanAgainAfterSuccessAndResume() {
  Fixture fixture;
  fixture.activate(fixture.request());
  (void)fixture.startReplan(50.0);
  const auto replanned = fixture.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.path_activated; },
      50.501);
  require(replanned.reason == "replan_completed", "successful replan did not complete");

  require(fixture.goal_plan.applyPause("task-a", "pause-request", "operator_pause"),
          "same-task pause was rejected");
  const auto resume_context = fixture.admission();
  const auto resume = fixture.goal_plan.canResume("task-a", "resume-request", resume_context);
  require(resume.accepted &&
              fixture.goal_plan.applyResume("task-a", "resume-request", 0.0,
                                            resume.waiting_for_replan),
          "same-task resume was rejected");

  const auto armed_again = fixture.arm(51.0);
  require(armed_again.reason == "backoff_pending" && !armed_again.terminal_intent.has_value(),
          "same task could not retry after a successful replan and pause/resume");
  const auto started_again = fixture.coordinator.advancePlanningCycle(fixture.frameInput(51.5));
  require(started_again.replan_started, "same task did not start its next replan");
  const auto completed_again = fixture.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.path_activated; },
      51.501);
  require(completed_again.reason == "replan_completed" &&
              fixture.goal_plan.snapshot().active_task_id == "task-a" &&
              fixture.goal_plan.snapshot().active_request_id == "resume-request" &&
              fixture.countStatus("task-a", NavigationGoalState::Failed) == 0U,
          "another successful replan changed the retained task or ended it");

  const auto preemption = fixture.coordinator.interrupt(GoalInterrupt::kNewGoal, 52.0);
  require(!preemption.terminal_intent.has_value() &&
              fixture.goal_plan.submit(fixture.request("task-b", "request-b"), fixture.admission())
                  .accepted,
          "new destination could not start the replacement transaction");
  const auto new_path = fixture.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.path_activated; },
      54.1);
  require(new_path.plan_advance.path_activated &&
              fixture.goal_plan.snapshot().active_task_id == "task-b",
          "new destination did not activate directly in advance()");
  auto fresh = fixture.arm(60.0);
  require(fresh.reason == "backoff_pending" && !fresh.terminal_intent.has_value(),
          "new task did not retain its own retry timing");
}

void testPendingGoalDrainsAndResumesWithFreshRetryTiming() {
  for (const char *reason : {"", "local_collision_missing", "local_collision_future",
                             "collision_stale"}) {
    Fixture fixture;
    fixture.activate(fixture.request());
    fixture.block_on_call.store(2);
    (void)fixture.startReplan(70.0);
    fixture.waitForPlannerCalls(2, "planner call wait timed out");

    auto req_b = fixture.request("task-b", "request-b");
    req_b.continue_motion = true;
    const auto queued = fixture.goal_plan.submit(req_b, fixture.admission());
    require(queued.accepted && queued.reason == "planning_queued",
            "new task was not retained by GoalPlan while replan was busy");

    GoalStepResult planning;
    double drain_time_s = 70.501;
    for (int i = 0; i < 2000; ++i) {
      drain_time_s = 70.501 + i * 0.001;
      planning = fixture.coordinator.advancePlanningCycle(fixture.frameInput(drain_time_s));
      if (planning.reason == "pending_plan_ready") {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    require(planning.reason == "pending_plan_ready" && !planning.pending_resumed,
            "planning phase did not drain stale A without resuming B");
    auto pending_frame = fixture.frameInput(drain_time_s);
    pending_frame.fresh_admission.input_ready = std::string(reason).empty();
    pending_frame.fresh_admission.input_gate_reason = reason;
    const auto resumed = fixture.coordinator.drainPendingCycle(pending_frame);
    require(resumed.pending_resumed && resumed.reason == "pending_plan_resumed",
            "drain phase did not resume pending task without an outcome");
    const auto activated = fixture.waitForPlanning(
        [](const GoalStepResult &result) { return result.plan_advance.path_activated; },
        72.5);
    require(activated.reason == "replacement_plan_completed", "replacement task did not activate");
    require(fixture.cancelled_plans.load() == 1, "stale replan was not cancelled exactly once");
    require(fixture.goal_plan.snapshot().active_task_id == "task-b",
            "stale A completion displaced task B");

    auto fresh = fixture.arm(73.0);
    require(fresh.reason == "backoff_pending" && !fresh.terminal_intent.has_value(),
            "task B did not get fresh retry timing");
  }
}

void testPendingRejectionClosesBWithoutKillingActiveA() {
  Fixture fixture;
  fixture.activate(fixture.request());
  fixture.block_on_call.store(2);
  (void)fixture.startReplan(80.0);
  fixture.waitForPlannerCalls(2, "planner call wait timed out");
  auto req_b = fixture.request("task-b", "request-b");
  req_b.continue_motion = true;
  require(fixture.goal_plan.submit(req_b, fixture.admission()).accepted,
          "pending rejection fixture did not queue B");

  auto rejected_input = fixture.frameInput(80.501);
  rejected_input.fresh_admission.planner_map_configured = false;
  rejected_input.fresh_admission.planner_map_missing_reason = "fresh_map_missing";
  GoalStepResult rejected;
  for (int i = 0; i < 2000; ++i) {
    rejected_input.steady_now_s = 80.501 + i * 0.001;
    rejected_input.wall_now_s = 80.501 + i * 0.001;
    const auto planning = fixture.coordinator.advancePlanningCycle(rejected_input);
    if (planning.reason == "pending_plan_ready") {
      require(!planning.pending_resumed, "planning phase resumed B before pending rejection");
      rejected = fixture.coordinator.drainPendingCycle(rejected_input);
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  require(!rejected.terminal_intent.has_value() && rejected.reason == "fresh_map_missing",
          "pending continue_motion B rejection must not produce active A terminal intent");
  require(fixture.countStatus("task-b", NavigationGoalState::Failed) == 1U,
          "pending B was not terminalled exactly once");
  require(fixture.countStatus("task-a", NavigationGoalState::Failed) == 0U &&
              fixture.goal_plan.snapshot().active_task_id == "task-a",
          "pending continue_motion B rejection must keep active A running");
  const auto after_ack = fixture.coordinator.drainPendingCycle(rejected_input);
  require(!after_ack.pending_resumed && !after_ack.terminal_intent.has_value() &&
              fixture.activations.size() == 1U,
          "rejected pending B resumed or replayed a terminal");
}

void testContinueMotionReplacementFailureRetainsActiveA() {
  Fixture fixture;
  fixture.activate(fixture.request());
  fixture.block_on_call.store(2);
  fixture.fail_on_call.store(3);
  (void)fixture.startReplan(90.0);
  fixture.waitForPlannerCalls(2, "planner call wait timed out");
  auto req_b = fixture.request("task-b", "request-b");
  req_b.continue_motion = true;
  require(fixture.goal_plan.submit(req_b, fixture.admission()).accepted,
          "replacement failure fixture did not queue B");

  GoalStepResult planning;
  double drain_time_s = 90.501;
  for (int i = 0; i < 2000; ++i) {
    drain_time_s = 90.501 + i * 0.001;
    planning = fixture.coordinator.advancePlanningCycle(fixture.frameInput(drain_time_s));
    if (planning.reason == "pending_plan_ready") {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  require(planning.reason == "pending_plan_ready" && !planning.pending_resumed,
          "planning phase resumed failed replacement B");
  const auto resumed = fixture.coordinator.drainPendingCycle(fixture.frameInput(drain_time_s));
  require(resumed.pending_resumed, "drain phase did not start replacement B");
  auto failed = fixture.waitForPlanning(
      [](const GoalStepResult &result) { return result.plan_advance.completion_consumed; },
      drain_time_s + 0.001);
  require(failed.reason == "planned_failure", "replacement failure reason changed");
  require(fixture.countStatus("task-b", NavigationGoalState::Failed) == 1U,
          "failed replacement B did not publish exactly one terminal");
  require(fixture.countStatus("task-a", NavigationGoalState::Failed) == 0U &&
              fixture.goal_plan.snapshot().active_task_id == "task-a",
          "failed continue_motion replacement B must retain active A");
}

void testOperatorTakeoverPausesAndPreservesEverySingleGoalPhase() {
  {
    Fixture fixture;
    fixture.activate(fixture.request());
    const auto before = fixture.goal_plan.snapshot();
    const auto armed = fixture.arm(500.0);
    require(armed.reason == "backoff_pending",
            "operator-takeover retry fixture did not arm bounded retry");
    const auto retry_before = fixture.coordinator.snapshot();
    const auto takeover = fixture.coordinator.interrupt(
        GoalInterrupt::kOperatorTakeover, 500.1);
    require(takeover.handled && takeover.interrupted && takeover.zero_kept_fresh &&
                takeover.reason == "task_paused" &&
                !takeover.terminal_intent.has_value(),
            "operator takeover converted a pause into a terminal failure");
    const auto paused = fixture.goal_plan.snapshot();
    require(paused.active_paused &&
                paused.active_task_id == before.active_task_id &&
                paused.active_goal_epoch == before.active_goal_epoch &&
                fixture.coordinator.snapshot().state == retry_before.state &&
                fixture.coordinator.replanPending() &&
                fixture.countStatus("task-a", NavigationGoalState::Cancelled) == 0U,
            "operator takeover discarded active identity, bounded retry, or pause state");
    const int stop_calls = fixture.stop_control_calls;
    const int zero_calls = fixture.keep_zero_calls;
    const auto duplicate = fixture.coordinator.interrupt(
        GoalInterrupt::kOperatorTakeover, 500.2);
    require(duplicate.reason == "task_paused" &&
                fixture.stop_control_calls == stop_calls &&
                fixture.keep_zero_calls == zero_calls && fixture.goal_plan.snapshot().active_paused,
            "duplicate takeover restarted the pause transaction");
    const auto released = fixture.coordinator.advancePlanningCycle(fixture.frameInput(500.3));
    require(released.reason == "task_paused" && !released.zero_kept_fresh &&
                fixture.goal_plan.snapshot().active_paused &&
                fixture.coordinator.snapshot().state == lingtu::nav::endpoint::NavState::Paused &&
                fixture.coordinator.snapshot().backoff_pending == retry_before.backoff_pending &&
                fixture.keep_zero_calls == zero_calls,
            "release without explicit resume restarted a paused retry");
  }

  {
    Fixture fixture;
    fixture.search_failure = "empty_path";
    fixture.fail_on_call = 1;
    require(fixture.goal_plan.submit(fixture.request(), fixture.admission()).accepted,
            "operator pending fixture could not start a goal");
    const auto queued = fixture.waitForPlanning(
        [](const GoalStepResult &result) { return result.plan_advance.completion_consumed; },
        509.5);
    require(!queued.terminal_intent && fixture.goal_plan.snapshot().pending_plan_queued,
            "operator pending fixture did not queue its initial retry");
    const auto before = fixture.goal_plan.snapshot();
    const auto takeover = fixture.coordinator.interrupt(
        GoalInterrupt::kOperatorTakeover, 510.0);
    const auto paused = fixture.goal_plan.snapshot();
    require(takeover.reason == "task_paused" && !takeover.terminal_intent &&
                paused.active_paused && paused.pending_plan_queued &&
                paused.pending_task_id == before.pending_task_id &&
                paused.pending_goal_epoch == before.pending_goal_epoch,
            "operator takeover lost a queued goal or changed its epoch");
    const int zero_calls = fixture.keep_zero_calls;
    const auto held = fixture.coordinator.drainPendingCycle(fixture.frameInput(510.1));
    require(held.reason == "task_paused" && !held.zero_kept_fresh && !held.pending_resumed &&
                fixture.planner_calls.load() == 1 && fixture.keep_zero_calls == zero_calls,
            "operator release automatically started a paused pending goal");
  }

  {
    Fixture fixture;
    fixture.block_on_call.store(1);
    require(fixture.goal_plan.submit(fixture.request(), fixture.admission()).accepted,
            "operator planning fixture could not start a goal");
    fixture.waitForPlannerCalls(1, "operator planning fixture worker did not start");
    const auto before = fixture.goal_plan.snapshot();
    const auto takeover = fixture.coordinator.interrupt(
        GoalInterrupt::kOperatorTakeover, 520.0);
    const auto paused = fixture.goal_plan.snapshot();
    require(takeover.reason == "task_paused" && !takeover.terminal_intent &&
                paused.active_paused && paused.pending_plan_queued &&
                paused.pending_task_id == before.planning_task_id &&
                paused.pending_goal_epoch == before.planning_goal_epoch,
            "operator takeover did not preserve an in-flight planning goal");
    for (int i = 0; i < 1000 && fixture.goal_plan.snapshot().busy; ++i) {
      const auto held = fixture.coordinator.advancePlanningCycle(
          fixture.frameInput(520.1 + i * 0.001));
      require(!held.plan_advance.path_activated && !held.terminal_intent,
              "late cancelled planning result activated during operator pause");
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    require(!fixture.goal_plan.snapshot().busy && fixture.activations.empty() &&
                fixture.goal_plan.snapshot().active_paused,
            "operator-paused planning worker did not drain without activation");
  }
}

void testFaultPauseKeepsGoal() {
  Fixture fixture;
  fixture.activate(fixture.request());
  const auto before = fixture.goal_plan.snapshot();
  auto frame = fixture.frameInput(530.0);
  frame.fresh_admission.hold_reason = "stop_confirmation_timeout";
  const auto held = fixture.coordinator.advancePlanningCycle(frame);
  require(held.reason == "task_paused" && !held.terminal_intent &&
              fixture.goal_plan.snapshot().active_paused &&
              fixture.goal_plan.snapshot().active_task_id == before.active_task_id,
          "automatic fault must pause the original goal instead of cancelling it");
  const auto recovered = fixture.coordinator.advancePlanningCycle(fixture.frameInput(530.1));
  require(recovered.reason == "task_paused" && !recovered.pending_resumed &&
              fixture.goal_plan.snapshot().active_goal_epoch == before.active_goal_epoch &&
              fixture.countStatus(before.active_task_id, NavigationGoalState::Cancelled) == 0U,
          "clearing a fault must not cancel or automatically restart its goal");
}

void testIntentionalInterruptionsCancelActiveAttempt() {
  const std::vector<GoalInterrupt> interruptions = {
      GoalInterrupt::kNewGoal,
      GoalInterrupt::kCancel,
      GoalInterrupt::kStop,
      GoalInterrupt::kEstop,
      GoalInterrupt::kControlHold,
      GoalInterrupt::kInspectionPause,
      GoalInterrupt::kInspectionCancel,
      GoalInterrupt::kMapDrift,
  };
  for (std::size_t i = 0; i < interruptions.size(); ++i) {
    Fixture fixture;
    fixture.activate(fixture.request());
    require(fixture.arm(100.0 + i * 10.0).reason == "backoff_pending",
            "interrupt fixture did not arm");
    const auto interrupted = fixture.coordinator.interrupt(interruptions[i], 100.1 + i * 10.0);
    require(interrupted.handled && interrupted.interrupted, "interrupt was not acknowledged");
    const auto state = fixture.coordinator.snapshot().state;
    require(state != lingtu::nav::endpoint::NavState::Planning &&
                state != lingtu::nav::endpoint::NavState::Recovering,
            "interrupt left retry attempt active");
    const bool owns_terminal =
        interruptions[i] == GoalInterrupt::kCancel ||
        interruptions[i] == GoalInterrupt::kStop ||
        interruptions[i] == GoalInterrupt::kEstop ||
        interruptions[i] == GoalInterrupt::kControlHold ||
        interruptions[i] == GoalInterrupt::kInspectionPause ||
        interruptions[i] == GoalInterrupt::kInspectionCancel ||
        interruptions[i] == GoalInterrupt::kMapDrift;
    require(interrupted.terminal_intent.has_value() == owns_terminal,
            "hold/map terminal classification changed");
    if (interruptions[i] == GoalInterrupt::kEstop) {
      require(interrupted.reason == "estop_latched",
              "active estop must acknowledge the latched estop fact");
      require(interrupted.terminal_stop_policy == TerminalStopPolicy::kEstop,
              "active estop terminal must retain the estop stop policy");
      fixture.commitTerminal(interrupted);
      const auto &status = fixture.statuses.back();
      require(status.state == NavigationGoalState::Cancelled &&
                  status.reason == "estop_latched" &&
                  status.project_to_navigation_state,
              "active estop must commit one projected Cancelled/estop_latched terminal");
    }
  }

  Fixture stale;
  stale.activate(stale.request());
  stale.block_on_call.store(2);
  (void)stale.startReplan(190.0);
  stale.waitForPlannerCalls(2, "planner call wait timed out");
  const auto interrupted =
      stale.coordinator.interrupt(GoalInterrupt::kMapDrift, 190.6);
  require(interrupted.terminal_intent.has_value(),
          "in-flight map drift did not return terminal intent");
  stale.commitTerminal(interrupted);
  for (int i = 0; i < 2000 && stale.goal_plan.snapshot().busy; ++i) {
    (void)stale.coordinator.advancePlanningCycle(stale.frameInput(190.601 + i * 0.001));
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  require(!stale.goal_plan.snapshot().busy, "interrupted planner completion did not drain");
  require(stale.activations.size() == 1U, "stale interrupted completion activated a path");
}

void testInspectionInterruptionsProduceCancelledTicketsWithDiagnosticReasons() {
  struct InspectionInterruptionCase {
    GoalInterrupt interruption;
    const char *reason;
  };
  const std::vector<InspectionInterruptionCase> cases = {
      {GoalInterrupt::kInspectionPause, "inspection_pause_requested"},
      {GoalInterrupt::kInspectionCancel, "inspection_cancel_requested"},
  };

  for (const auto &test_case : cases) {
    Fixture fixture;
    fixture.activate(fixture.request());
    const auto terminal = fixture.coordinator.interrupt(test_case.interruption, 300.0);
    require(terminal.terminal_intent.has_value() && terminal.reason == test_case.reason,
            "inspection interruption did not surface a diagnostic terminal");
    require(fixture.countStatus("task-a", NavigationGoalState::Cancelled) == 0U,
            "inspection interruption published before stop commit");
    fixture.commitTerminal(terminal);
    const auto &status = fixture.statuses.back();
    require(status.state == NavigationGoalState::Cancelled &&
                status.reason == test_case.reason &&
                fixture.countStatus("task-a", NavigationGoalState::Cancelled) == 1U,
            "inspection interruption did not commit one Cancelled terminal with diagnostic reason");
  }
}

void testIneligibleOutcomesNeverTakeOver() {
  auto run =
      [](const std::function<void(GoalFrame &, GoalAutonomyEvent &)>
             &mutate) {
        Fixture fixture;
        fixture.activate(fixture.request());
        auto frame = fixture.frameInput(210.0);
        auto event = fixture.recoveryEvent();
        mutate(frame, event);
        const auto result = fixture.coordinator.handleAutonomyOutcome(frame, event);
        require(!result.handled && fixture.stop_control_calls == 0 &&
                    fixture.coordinator.snapshot().state ==
                        lingtu::nav::endpoint::NavState::Controlling,
                "ineligible autonomy outcome took over goal lifecycle");
      };

  run([](GoalFrame &, GoalAutonomyEvent &event) {
    event.outcome.reason = "other_failure";
    event.outcome.replan_trigger.reset();
  });
  run([](GoalFrame &, GoalAutonomyEvent &event) {
    event.goal_snapshot.active_origin = GoalPlanOrigin::kInspection;
  });
  run([](GoalFrame &, GoalAutonomyEvent &event) {
    event.inspection_active = true;
  });
  run([](GoalFrame &, GoalAutonomyEvent &event) {
    event.rolling_segment_active = true;
  });
  run([](GoalFrame &frame, GoalAutonomyEvent &) {
    frame.inspection_active = true;
  });
  run([](GoalFrame &frame, GoalAutonomyEvent &) {
    frame.rolling_segment_active = true;
  });
  run([](GoalFrame &, GoalAutonomyEvent &event) {
    event.outcome.kind = AutonomyOutcomeKind::kRollingPlanningFailed;
  });
}

void testPendingReplanObservesRuntimeChangesBeforeSubmission() {
  for (int change = 1; change < 6; ++change) {
    Fixture fixture;
    fixture.activate(fixture.request());
    require(fixture.arm(235.0).reason == "backoff_pending", "fixture did not arm retry");
    auto frame = fixture.frameInput(235.5);
    const char *reason = nullptr;
    switch (change) {
      case 1:
        frame.fresh_admission.input_ready = false;
        frame.fresh_admission.input_gate_reason = "collision_stale";
        reason = "input_gate_hold_pending";
        break;
      case 2:
        frame.fresh_admission.input_ready = false;
        frame.fresh_admission.input_gate_reason = "odom_stale";
        reason = "input_gate_hold_pending";
        break;
      case 3: frame.map_drift = true; reason = "map_drift"; break;
      case 4: frame.inspection_active = true; reason = "control_hold"; break;
      case 5: frame.rolling_segment_active = true; reason = "control_hold"; break;
    }
    const auto observed = fixture.coordinator.advancePlanningCycle(frame);
    require(observed.reason == reason && !observed.replan_started && fixture.planner_calls == 1,
            "runtime state change reached request submission or changed its outcome");
    if (change < 3) {
      require(!observed.terminal_intent && observed.zero_kept_fresh &&
                  fixture.coordinator.snapshot().backoff_pending,
              "temporary runtime hold ended or consumed the pending retry");
    } else {
      require(observed.terminal_intent.has_value(), "runtime interruption lost its terminal");
    }
  }
}

void testInvalidTimeAdmissionAndIdentityFailClosed() {
  for (double invalid :
       {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) {
    Fixture fixture;
    fixture.activate(fixture.request());
    const auto frame = fixture.frameInput(invalid, 1000.0);
    const auto event = fixture.recoveryEvent();
    auto failed = fixture.coordinator.handleAutonomyOutcome(frame, event);
    require(failed.terminal_intent.has_value() &&
                fixture.coordinator.snapshot().state ==
                    lingtu::nav::endpoint::NavState::Cancelled,
            "invalid time did not cancel the current retry");
  }

  Fixture rollback;
  rollback.activate(rollback.request());
  (void)rollback.coordinator.advancePlanningCycle(rollback.frameInput(220.0, 1000.0));
  auto regressed = rollback.coordinator.advancePlanningCycle(rollback.frameInput(219.0, 1001.0));
  require(regressed.terminal_intent.has_value() &&
              rollback.coordinator.snapshot().state ==
                  lingtu::nav::endpoint::NavState::Cancelled,
          "clock rollback did not fail closed");

  Fixture missing;
  missing.activate(missing.request());
  const auto missing_frame = missing.frameInput(230.0);
  auto missing_event = missing.recoveryEvent();
  missing_event.goal_snapshot.active_map_identity.reset();
  auto missing_result = missing.coordinator.handleAutonomyOutcome(missing_frame, missing_event);
  require(missing_result.terminal_intent.has_value() &&
              missing.coordinator.snapshot().task_id == "task-a" &&
              missing.coordinator.snapshot().state ==
                  lingtu::nav::endpoint::NavState::Cancelled,
          "missing captured identity did not cancel the current retry");

  Fixture invalid_position;
  invalid_position.activate(invalid_position.request());
  require(invalid_position.arm(240.0).reason == "backoff_pending",
          "invalid admission fixture did not arm");
  auto invalid_input = invalid_position.frameInput(240.5);
  invalid_input.fresh_admission.map_position->x = std::numeric_limits<double>::quiet_NaN();
  auto invalid_result = invalid_position.coordinator.advancePlanningCycle(invalid_input);
  require(invalid_result.terminal_intent.has_value() &&
              invalid_result.reason == "invalid_replan_admission",
          "invalid fresh position did not fail closed");

  Fixture map_changed;
  map_changed.activate(map_changed.request());
  require(map_changed.arm(250.0).reason == "backoff_pending", "map-change fixture did not arm");
  map_changed.map_identity.content_epoch = 8;
  auto changed = map_changed.coordinator.advancePlanningCycle(map_changed.frameInput(250.5));
  require(changed.terminal_intent.has_value() &&
              changed.reason == "active_map_changed_before_replan",
          "map identity change did not fail closed");
}

void testReplanKeepsGoalAcrossPoseAndMapLookupGaps() {
  Fixture fixture;
  fixture.activate(fixture.request());
  require(fixture.arm(300.0).reason == "backoff_pending", "fixture did not arm replan");
  auto missing_pose = fixture.frameInput(300.5);
  missing_pose.fresh_admission.map_position.reset();
  const auto held = fixture.coordinator.advancePlanningCycle(missing_pose);
  require(held.reason == "replan_waiting_for_pose" && held.zero_kept_fresh &&
              !held.terminal_intent && fixture.planner_calls == 1 &&
              fixture.coordinator.snapshot().state ==
                  lingtu::nav::endpoint::NavState::Planning &&
              fixture.coordinator.snapshot().backoff_pending,
          "temporary pose gap ended the goal or consumed the pending search");
  fixture.map_lookup_available = false;
  const auto started = fixture.coordinator.advancePlanningCycle(fixture.frameInput(300.6));
  require(started.replan_started && !started.terminal_intent,
          "temporary map lookup gap rejected the replan");
  GoalStepResult completed;
  for (int i = 0; i < 1000; ++i) {
    completed = fixture.coordinator.advancePlanningCycle(fixture.frameInput(300.7));
    if (completed.plan_advance.completion_consumed) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  require(completed.plan_advance.path_activated && !completed.terminal_intent &&
              fixture.activations.size() == 2U &&
              fixture.activations.back().map_identity->content_epoch == 7U,
          "map-bound replan was discarded during a lookup gap");

  Fixture changed;
  changed.activate(changed.request());
  require(changed.arm(310.0).reason == "backoff_pending", "map-change fixture did not arm");
  changed.map_lookup_available = false;
  changed.map_identity.content_epoch = 8U;
  require(changed.coordinator.advancePlanningCycle(changed.frameInput(310.5)).replan_started,
          "map-change search did not start");
  for (int i = 0; i < 1000; ++i) {
    completed = changed.coordinator.advancePlanningCycle(changed.frameInput(310.6));
    if (completed.terminal_intent) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  require(completed.terminal_intent &&
              completed.reason == "active_map_changed_during_replan" &&
              changed.activations.size() == 1U,
          "lookup gap allowed a replan from a different map to replace the bound route");
}

void testActiveShutdownCreatesProjectedCancelledIntentAndExactDuplicateReplay() {
  Fixture fixture;
  fixture.activate(fixture.request());

  const auto shutdown =
      fixture.coordinator.interrupt(GoalInterrupt::kShutdown, 260.0);
  require(shutdown.handled && shutdown.interrupted && shutdown.reason == "navd_shutdown",
          "active shutdown did not produce the canonical interruption reason");
  require(shutdown.terminal_intent.has_value() &&
              shutdown.terminal_stop_policy == TerminalStopPolicy::kShutdown,
          "active shutdown did not create a shutdown terminal");
  fixture.commitTerminal(shutdown);
  const auto &status = fixture.statuses.back();
  require(status.task_id == "task-a" && status.request_id == "request-a" &&
              status.state == NavigationGoalState::Cancelled &&
              status.reason == "navd_shutdown" && status.project_to_navigation_state,
          "active shutdown terminal did not preserve projected Cancelled/navd_shutdown identity");
}

void testPlanningOnlyShutdownCreatesNonProjectedCancelledIntent() {
  Fixture fixture;
  require(fixture.goal_plan.submit(fixture.request(), fixture.admission()).accepted,
          "planning-only shutdown fixture did not accept the goal");
  const auto before = fixture.goal_plan.snapshot();
  require(!before.planning_task_id.empty() && before.active_task_id.empty(),
          "planning-only shutdown fixture unexpectedly activated the goal");

  const auto shutdown =
      fixture.coordinator.interrupt(GoalInterrupt::kShutdown, 270.0);
  require(shutdown.terminal_intent.has_value() &&
              shutdown.terminal_stop_policy == TerminalStopPolicy::kShutdown,
          "planning-only shutdown did not create a shutdown terminal");
  fixture.commitTerminal(shutdown);
  const auto &status = fixture.statuses.back();
  require(status.task_id == "task-a" && status.request_id == "request-a" &&
              status.state == NavigationGoalState::Cancelled &&
              status.reason == "navd_shutdown" && !status.project_to_navigation_state,
          "planning-only shutdown fabricated an execution-projected terminal");
}

void testShutdownWithoutGoalCreatesNoTerminalIntent() {
  Fixture fixture;
  const auto shutdown =
      fixture.coordinator.interrupt(GoalInterrupt::kShutdown, 280.0);
  require(shutdown.handled && shutdown.interrupted && shutdown.reason == "navd_shutdown",
          "goal-free shutdown did not record the synchronous shutdown fact");
  require(!shutdown.terminal_intent.has_value(),
          "goal-free shutdown created a fake terminal intent");
}

void testInitialSearchFailuresRemainPlanningAcrossRuntimeRetries() {
  for (bool inspection : {false, true}) {
    Fixture fixture;
    fixture.inspection_active = inspection;
    fixture.search_failure = "empty_path";
    fixture.fail_on_call = 1;
    auto goal = fixture.request();
    if (inspection) goal.origin = GoalPlanOrigin::kInspection;
    require(fixture.goal_plan.submit(goal, fixture.admission()).accepted,
            "initial retry runtime fixture was rejected");
    double now_s = 600.0;
    const auto complete = [&] {
      for (int tick = 0; tick < 1000; ++tick) {
        now_s += .001;
        auto result = fixture.coordinator.advancePlanningCycle(fixture.frameInput(now_s));
        require(!result.terminal_intent, "ordinary initial search surfaced a terminal");
        if (result.plan_advance.completion_consumed) return result;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      require(false, "initial retry runtime fixture did not complete");
      return GoalStepResult{};
    };
    (void)complete();
    require(fixture.goal_plan.snapshot().pending_plan_queued && fixture.activations.empty() &&
                fixture.countStatus(goal.task_id, NavigationGoalState::Failed) == 0U,
            "initial ordinary no-path result dropped the runtime goal");
    auto early = fixture.frameInput(now_s + .499);
    const auto held = fixture.coordinator.drainPendingCycle(early);
    require(held.zero_kept_fresh && held.reason == "planning_waiting" &&
                !held.terminal_intent && fixture.planner_calls == 1,
            "initial runtime retry did not retain zero output during backoff");
    auto input_gap = fixture.frameInput(now_s + .5);
    input_gap.fresh_admission.input_ready = false;
    input_gap.fresh_admission.input_gate_reason = "odom_stale";
    const auto input_held = fixture.coordinator.drainPendingCycle(input_gap);
    require(input_held.zero_kept_fresh && input_held.reason == "pending_waiting_for_inputs" &&
                !input_held.terminal_intent && fixture.goal_plan.snapshot().pending_plan_queued,
            "input gap ended an initial pending runtime goal");

    fixture.fail_on_call = 2;
    now_s += .51;
    auto fresh = fixture.frameInput(now_s);
    fresh.fresh_admission.map_position = nav_kernel::Vec3{1, 2, 0};
    require(fixture.coordinator.drainPendingCycle(fresh).pending_resumed,
            "initial runtime goal did not resume with recovered inputs");
    (void)complete();
    require(fixture.goal_plan.snapshot().pending_plan_queued && fixture.activations.empty(),
            "second ordinary initial search failure was mistaken for terminal replacement failure");
    now_s += .5;
    require(fixture.coordinator.drainPendingCycle(fixture.frameInput(now_s)).pending_resumed,
            "repeated initial runtime search did not resume again");
    require(complete().plan_advance.path_activated && fixture.activations.size() == 1U &&
                fixture.goal_plan.snapshot().active_task_id == goal.task_id &&
                fixture.goal_plan.snapshot().active_request_id == goal.request_id &&
                fixture.inspection_leg_failed_calls == 0,
            "successful runtime retry lost its task or ended the inspection waypoint");
    const auto requests = fixture.plannerRequests();
    require(requests.size() == 3U && requests[1].start.x == 1 && requests[1].start.y == 2,
            "runtime initial retry did not take its fresh pose");
  }
}

}  // namespace

int main() {
  testInitialSearchFailuresRemainPlanningAcrossRuntimeRetries();
  testInspectionLocalRecoveryRetriesWithoutEndingTheWaypoint();
  testNormalReplanChainHasNoIntermediateTerminal();
  testInputGapPausesInFlightReplanWithoutTerminal();
  testLegacyRecoveryReasonWithoutTypedTriggerDoesNotArm();
  testExternalTerminalFailureWaitsForStopAndEndsWithoutReplanning();
  testStaleExternalTerminalFailureCannotEndTheCurrentGoal();
  testHandleAutonomyOutcomeDoesNotAdvanceOrResume();
  testAdvancePlanningCycleProgressesWithoutAutonomyOutcome();
  testRecoveryFailureOnlyArmsUntilAdvanceDeadline();
  testLocatedBlockagesAccumulateIntoReplacementOverlay();
  testBlockageInsideStartKeepOutStillReplans();
  testDrainPendingCycleDoesNotAdvanceOrStartRetry();
  testSteadyClockOwnsRetryDeadlineAcrossWallRegression();
  testInvalidWallTimeFailsClosedBeforePlannerAdvance();
  testExternalGoalReachedDefersStableTerminalUntilStop();
  testStaleGoalReachedIdentityIsIgnored();
  testGoalReachedMapDriftFailsClosed();
  testGoalReachedHonorsCurrentMapDrift();
  testGoalReachedRequiresStableCapturedAndCurrentPlan();
  testReachedClosesAThenResumesPendingB();
  testContinueMotionReplacementKeepsARunningThenActivatesB();
  testTypedTaskCancelDuringInitialPlanningUsesTicketedRuntimeTerminal();
  testTypedTaskCancelRoutesActiveTaskThroughTicketedRuntimeTerminal();
  testTypedTaskCancelRoutesQueuedAndReplacementPlanningWithoutStoppingActiveA();
  testTypedTaskCancelRejectsForeignTaskWithoutLifecycleEffects();
  testInspectionOutcomesSurfaceTicketedTerminalsAndRollingStaysExcluded();
  testNormalReplanDoesNotTerminalizeOnZeroFailure();
  testPlannerNoPathWaitsAndRetriesSameGoal();
  testPendingReplanPauseResumeKeepsDestination();
  testInFlightReplanPauseDrainsBeforeResume();
  testSameTaskCanReplanAgainAfterSuccessAndResume();
  testPendingGoalDrainsAndResumesWithFreshRetryTiming();
  testPendingRejectionClosesBWithoutKillingActiveA();
  testContinueMotionReplacementFailureRetainsActiveA();
  testOperatorTakeoverPausesAndPreservesEverySingleGoalPhase();
  testFaultPauseKeepsGoal();
  testIntentionalInterruptionsCancelActiveAttempt();
  testInspectionInterruptionsProduceCancelledTicketsWithDiagnosticReasons();
  testIneligibleOutcomesNeverTakeOver();
  testPendingReplanObservesRuntimeChangesBeforeSubmission();
  testInvalidTimeAdmissionAndIdentityFailClosed();
  testReplanKeepsGoalAcrossPoseAndMapLookupGaps();
  testActiveShutdownCreatesProjectedCancelledIntentAndExactDuplicateReplay();
  testPlanningOnlyShutdownCreatesNonProjectedCancelledIntent();
  testShutdownWithoutGoalCreatesNoTerminalIntent();
  {
    // End-to-end coordinator cycle: blocked -> global replan fails -> Recovering ->
    // rotation completes -> replan succeeds -> progress reset -> exhaustion.
    Fixture fsm_fixture(lingtu::nav::endpoint::NavFsmConfig{0.5, 0.5, 1});
    fsm_fixture.activate(fsm_fixture.request());
    fsm_fixture.fail_on_call.store(2);
    (void)fsm_fixture.startReplan(600.0);
    const auto enter_rec = fsm_fixture.waitForPlanning(
        [](const GoalStepResult &r) { return r.plan_advance.completion_consumed; },
        600.501);
    require(enter_rec.reason == "start_rotate_recovery" && fsm_fixture.coordinator.recovering() &&
                !enter_rec.zero_kept_fresh && !enter_rec.terminal_intent.has_value(),
            "failed global replan with max_recoveries=1 must enter Recovering and allow autonomy tick");

    auto rot_done = fsm_fixture.recoveryEvent();
    rot_done.outcome.replan_trigger->kind = GoalReplanTriggerKind::kRecoveryDone;
    rot_done.outcome.replan_trigger->blocked_point.reset();
    rot_done.outcome.reason = "rotate_recovery_done";
    const auto armed_after_rot =
        fsm_fixture.coordinator.handleAutonomyOutcome(fsm_fixture.frameInput(603.0), rot_done);
    require(armed_after_rot.reason == "backoff_pending" && !fsm_fixture.coordinator.recovering(),
            "kRecoveryDone must transition Recovering -> Planning backoff");
    const auto started_after_rot =
        fsm_fixture.coordinator.advancePlanningCycle(fsm_fixture.frameInput(603.5));
    require(started_after_rot.replan_started, "post-recovery replan must start");
    const auto replanned = fsm_fixture.waitForPlanning(
        [](const GoalStepResult &r) { return r.plan_advance.path_activated; }, 603.501);
    require(replanned.reason == "replan_completed" &&
                fsm_fixture.coordinator.snapshot().recoveries == 1,
            "replan completion must return to Controlling while preserving recovery count");

    // Without 0.5 m progress, another unlocated failure exhausts the 1-recovery budget.
    auto unlocated = fsm_fixture.recoveryEvent();
    unlocated.outcome.replan_trigger->kind = GoalReplanTriggerKind::kUnlocatedBlocked;
    unlocated.outcome.replan_trigger->blocked_point.reset();
    unlocated.outcome.reason = "local_blocked_stuck";
    const auto exhausted =
        fsm_fixture.coordinator.handleAutonomyOutcome(fsm_fixture.frameInput(605.0), unlocated);
    require(exhausted.terminal_intent.has_value() &&
                exhausted.reason == "recovery_retries_exhausted",
            "exhausted recovery budget must surface Failed terminal intent");
  }
  return 0;
}
