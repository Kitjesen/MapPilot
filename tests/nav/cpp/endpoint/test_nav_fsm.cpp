#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>

#include "app/goal/fsm.hpp"

namespace {

using lingtu::nav::endpoint::GoalReplanIdentity;
using lingtu::nav::endpoint::GoalReplanTrigger;
using lingtu::nav::endpoint::GoalReplanTriggerKind;
using lingtu::nav::endpoint::NavAction;
using lingtu::nav::endpoint::NavFsm;
using lingtu::nav::endpoint::NavFsmConfig;
using lingtu::nav::endpoint::NavGoal;
using lingtu::nav::endpoint::NavState;
using lingtu::nav::plan::MapIdentity;

void require(bool condition, const char *message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

NavGoal makeGoal(const std::string &task = "task-a",
                 std::uint64_t epoch = 1U,
                 std::int64_t map_epoch = 7) {
  return NavGoal{task, task, epoch, MapIdentity{"field", map_epoch, "map"}};
}

GoalReplanTrigger makeBlockedTrigger(const NavGoal &goal, double x, double y = 0.0) {
  GoalReplanTrigger trigger;
  trigger.kind = GoalReplanTriggerKind::kLocalPlanningBlocked;
  trigger.reason = "local_blocked_replan";
  trigger.goal = GoalReplanIdentity{goal.task_id, goal.request_id, goal.active_goal_epoch,
                                    goal.map_identity};
  trigger.blocked_point = lingtu::nav::plan::GlobalPlanPoint{x, y, 0.2};
  trigger.blocked_radius_m = 0.35;
  trigger.obstacle_generation = 9U;
  return trigger;
}

void testDddmrCycleAndExhaustionWithoutProgress() {
  NavFsm fsm(NavFsmConfig{0.5, 0.5, 2});
  const NavGoal goal = makeGoal();
  require(fsm.snapshot().state == NavState::Idle, "initial state must be Idle");

  const auto observed = fsm.observeGoal(goal, 1.0);
  require(observed.action == NavAction::None && fsm.snapshot().state == NavState::Controlling,
          "observed goal must enter Controlling");

  // 1. Located blockage -> Planning (backoff -> replan) -> Planner fails -> Recovering #1.
  const nav_kernel::Vec3 trapped{0.0, 0.0, 0.0};
  const auto trig1 =
      fsm.onTrigger(goal, GoalReplanTriggerKind::kLocalPlanningBlocked, trapped, 2.0);
  require(trig1.action == NavAction::Hold && fsm.snapshot().state == NavState::Planning &&
              fsm.snapshot().backoff_pending,
          "located blockage must enter Planning backoff");

  fsm.recordBlockage(makeBlockedTrigger(goal, 2.0), trapped, 0.25, 0.05);
  const auto overlay1 = fsm.buildOverlay(3U, 9U);
  require(overlay1.blocked_regions.size() == 1U && overlay1.revision == 1U,
          "located blockage must be recorded in overlay");

  require(fsm.tickPlanning(goal, 2.49).action == NavAction::Hold,
          "backoff must wait until deadline");
  require(fsm.tickPlanning(goal, 2.50).action == NavAction::StartReplan &&
              fsm.snapshot().replan_in_flight,
          "backoff expiry must start global replan");

  const auto fail1 = fsm.onPlanDone(goal, 2.6, false);
  require(fail1.action == NavAction::StartRecovery && fsm.recovering() &&
              fsm.snapshot().state == NavState::Recovering && fsm.snapshot().recoveries == 1,
          "failed global replan must enter Recovering #1");
  require(fsm.buildOverlay(3U, 9U).empty(),
          "entering Recovering must clear temporary blocked regions before fresh scan");

  // 2. RotateRecovery completes -> Planning -> Replan succeeds -> Controlling,
  //    but moving < 0.5 m must NOT reset recovery counter!
  const auto rot_done = fsm.onTrigger(goal, GoalReplanTriggerKind::kRecoveryDone, trapped, 5.0);
  require(rot_done.action == NavAction::Hold && fsm.snapshot().state == NavState::Planning,
          "completed rotation must arm post-recovery replan");
  require(fsm.tickPlanning(goal, 5.5).action == NavAction::StartReplan,
          "post-recovery replan must start after backoff");
  require(fsm.onPlanDone(goal, 5.6, true).action == NavAction::None &&
              fsm.snapshot().state == NavState::Controlling && fsm.snapshot().recoveries == 1,
          "successful replan alone must not reset recovery counter");

  fsm.observeProgress({0.30, 0.10, 0.0});
  require(fsm.snapshot().recoveries == 1, "sub-0.5m jitter must not reset recovery counter");

  // 3. Unlocated local failure -> Recovering #2 -> Done -> Replan fails -> Exhausted (Fail).
  const auto unlocated = fsm.onTrigger(
      goal, GoalReplanTriggerKind::kUnlocatedBlocked, nav_kernel::Vec3{0.30, 0.10, 0.0}, 7.0);
  require(unlocated.action == NavAction::StartRecovery && fsm.snapshot().recoveries == 2 &&
              fsm.recovering(),
          "unlocated blockage must enter Recovering #2");

  require(fsm.onTrigger(goal, GoalReplanTriggerKind::kRecoveryDone, trapped, 10.0).action ==
              NavAction::Hold,
          "second rotation completion must arm replan");
  require(fsm.tickPlanning(goal, 10.5).action == NavAction::StartReplan,
          "second post-recovery replan must start");
  const auto exhausted = fsm.onPlanDone(goal, 10.6, false);
  require(exhausted.action == NavAction::Fail &&
              exhausted.reason == "recovery_retries_exhausted" &&
              fsm.snapshot().state == NavState::Cancelled,
          "exceeding max_recoveries without 0.5m progress must terminate cleanly");
}

void testProgressResetAndBlockageDeduplication() {
  NavFsm fsm(NavFsmConfig{0.5, 0.5, 2});
  const NavGoal goal = makeGoal();
  (void)fsm.observeGoal(goal, 1.0);

  const nav_kernel::Vec3 start{1.0, 1.0, 0.0};
  require(fsm.onTrigger(goal, GoalReplanTriggerKind::kUnlocatedBlocked, start, 2.0).action ==
              NavAction::StartRecovery &&
              fsm.snapshot().recoveries == 1,
          "first recovery must increment counter");
  require(fsm.onTrigger(goal, GoalReplanTriggerKind::kRecoveryDone, start, 4.0).action ==
              NavAction::Hold,
          "recovery done must arm replan");
  require(fsm.tickPlanning(goal, 4.5).action == NavAction::StartReplan, "replan must start");
  require(fsm.onPlanDone(goal, 4.6, true).action == NavAction::None, "replan must succeed");

  // Deduplicate nearby blocked regions within 0.15 m XY.
  fsm.recordBlockage(makeBlockedTrigger(goal, 3.0, 1.0), start, 0.25, 0.05);
  fsm.recordBlockage(makeBlockedTrigger(goal, 3.08, 1.05), start, 0.25, 0.05);
  fsm.recordBlockage(makeBlockedTrigger(goal, 4.0, 1.0), start, 0.25, 0.05);
  require(fsm.buildOverlay(1U, 9U).blocked_regions.size() == 2U,
          "nearby blockages within 0.15m must merge while distinct blockages accumulate");

  // Real progress >= 0.5 m resets recoveries and clears old temporary blockages.
  fsm.observeProgress({1.6, 1.0, 0.0});
  require(fsm.snapshot().recoveries == 0 && fsm.buildOverlay(2U, 9U).empty(),
          "moving >= 0.5m from anchor must reset recovery budget and clear old blockages");
}

void testPauseResumeAndClockGuards() {
  NavFsm fsm(NavFsmConfig{0.5, 0.5, 2});
  const NavGoal goal = makeGoal();
  (void)fsm.observeGoal(goal, 10.0);
  require(fsm.onTrigger(goal, GoalReplanTriggerKind::kUnlocatedBlocked, nav_kernel::Vec3{}, 11.0)
                  .action == NavAction::StartRecovery,
          "must enter Recovering");

  // Pausing during Recovering stops rotation and stages backoff_pending for resume.
  require(fsm.syncPaused(goal, 11.2, false) && fsm.snapshot().state == NavState::Paused &&
              fsm.snapshot().backoff_pending && fsm.snapshot().recoveries == 1,
          "pausing Recovering must transition to Paused without consuming extra retries");

  require(fsm.observeGoal(goal, 12.0).action == NavAction::None &&
              fsm.snapshot().state == NavState::Planning && fsm.snapshot().backoff_pending,
          "resuming after paused recovery must enter Planning backoff");

  // Clock regression fails closed.
  const auto regressed = fsm.tickPlanning(goal, 11.5);
  require(regressed.action == NavAction::Reject && regressed.reason == "clock_regression" &&
              fsm.snapshot().state == NavState::Cancelled,
          "clock regression must fail closed into Cancelled");

  const auto nan_obs =
      fsm.observeGoal(makeGoal("task-b"), std::numeric_limits<double>::quiet_NaN());
  require(nan_obs.action == NavAction::Reject && nan_obs.reason == "invalid_time",
          "NaN timestamp must be rejected");
}

void testDroppedNearStartBlockagesDoNotEscalateWhileRecordedOnesDo() {
  NavFsm fsm(NavFsmConfig{0.5, 0.5, 2});
  const NavGoal goal = makeGoal();
  require(fsm.observeGoal(goal, 1.0).action == NavAction::None,
          "observed goal must enter Controlling");

  const nav_kernel::Vec3 origin{0.0, 0.0, 0.0};
  double t = 2.0;

  // Repeated near-start blockages dropped by recordBlockage produce empty-overlay
  // retries and must not accumulate toward start_rotate_recovery.
  for (int i = 0; i < 5; ++i) {
    const auto trig =
        fsm.onTrigger(goal, GoalReplanTriggerKind::kLocalPlanningBlocked, origin, t);
    require(trig.action == NavAction::Hold && fsm.snapshot().state == NavState::Planning &&
                fsm.snapshot().recoveries == 0,
            "dropped near-start blockage must stay in Planning backoff without recovery");
    require(fsm.tickPlanning(goal, t + 0.5).action == NavAction::StartReplan,
            "backoff expiry must start replan");
    fsm.recordBlockage(makeBlockedTrigger(goal, 0.8), origin, 0.32, 0.23);
    require(fsm.buildOverlay(1U, 9U).empty(),
            "near-start blockage within start keep-out must be dropped");
    const auto done = fsm.onPlanDone(goal, t + 0.6, true);
    require(done.action == NavAction::None && fsm.snapshot().state == NavState::Controlling &&
                fsm.snapshot().recoveries == 0,
            "empty-overlay replan must return to Controlling cleanly");
    t += 1.0;
  }

  // Genuine recorded static blockages at the same anchor still escalate after 3 replans.
  for (std::size_t i = 0U; i < 3U; ++i) {
    const auto trig =
        fsm.onTrigger(goal, GoalReplanTriggerKind::kLocalPlanningBlocked, origin, t);
    require(trig.action == NavAction::Hold && fsm.snapshot().state == NavState::Planning,
            "first 3 recorded blockages must arm replans before recovery");
    require(fsm.tickPlanning(goal, t + 0.5).action == NavAction::StartReplan,
            "recorded blockage backoff must start replan");
    fsm.recordBlockage(makeBlockedTrigger(goal, 2.0 + 0.5 * static_cast<double>(i)),
                       origin, 0.32, 0.23);
    require(fsm.buildOverlay(1U, 9U).blocked_regions.size() == i + 1U,
            "non-near-start blockage must be retained in overlay");
    require(fsm.onPlanDone(goal, t + 0.6, true).action == NavAction::None &&
                fsm.snapshot().state == NavState::Controlling,
            "successful detour replan must return to Controlling");
    t += 1.0;
  }

  const auto escalate =
      fsm.onTrigger(goal, GoalReplanTriggerKind::kLocalPlanningBlocked, origin, t);
  require(escalate.action == NavAction::StartRecovery && fsm.recovering() &&
              fsm.snapshot().state == NavState::Recovering && fsm.snapshot().recoveries == 1 &&
              fsm.buildOverlay(1U, 9U).empty(),
          "4th trigger after 3 recorded blockages at the same anchor must enter Recovering");
}

}  // namespace

int main() {
  try {
    testDddmrCycleAndExhaustionWithoutProgress();
    testProgressResetAndBlockageDeduplication();
    testPauseResumeAndClockGuards();
    testDroppedNearStartBlockagesDoNotEscalateWhileRecordedOnesDo();
  } catch (const std::exception &error) {
    std::fprintf(stderr, "test_nav_fsm: FAIL: %s\n", error.what());
    return 1;
  }
  return 0;
}
