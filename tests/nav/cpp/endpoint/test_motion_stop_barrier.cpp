#include <chrono>
#include <filesystem>
#include <initializer_list>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "safety/stop.hpp"

namespace {

using lingtu::nav::endpoint::EstopLatchStore;
using lingtu::nav::endpoint::MotionStop;
using lingtu::nav::endpoint::MotionStopActions;
using lingtu::nav::endpoint::ResumeRequest;

void require(bool condition, const char *message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

struct Fixture {
  bool publish_cmd_vel{true};
  bool rolling_segment_active{false};
  bool preempt_rolling_ok{true};
  bool clear_motion_outputs_ok{true};
  bool suspend_motion_outputs_ok{true};
  bool persist_estop_ok{true};
  bool clear_persisted_estop_ok{true};
  bool clear_control_estop_ok{true};
  bool resume_autonomy_ok{true};
  bool publish_zero_ok{true};
  bool estop_latched{false};
  bool takeover_latched{false};
  bool abort_executed{false};
  std::vector<std::string> order;
  MotionStopActions actions;

  Fixture() {
    actions.abort_goals = [&](const std::string &reason) {
      abort_executed = true;
      order.emplace_back("abort_goals:" + reason);
    };
    actions.hold = [&](const std::string &reason) { order.emplace_back("hold:" + reason); };
    actions.sync_goal_diagnostics = [&] { order.emplace_back("sync_goal_diagnostics"); };
    actions.rolling_segment_active = [&] { return rolling_segment_active; };
    actions.preempt_rolling_segment = [&](const std::string &reason) {
      order.emplace_back("preempt_rolling:" + reason);
      if (preempt_rolling_ok) {
        rolling_segment_active = false;
      }
      return preempt_rolling_ok;
    };
    actions.clear_motion_outputs = [&](const std::string &reason) {
      order.emplace_back("clear_motion_outputs:" + reason);
      return clear_motion_outputs_ok;
    };
    actions.suspend_motion_outputs = [&](const std::string &reason) {
      order.emplace_back("suspend_motion_outputs:" + reason);
      return suspend_motion_outputs_ok;
    };
    actions.cancel_control = [&] { order.emplace_back("cancel_control"); };
    actions.stop_control = [&] { order.emplace_back("stop_control"); };
    actions.latch_estop = [&](const std::string &reason) {
      order.emplace_back("latch_estop:" + reason);
      estop_latched = true;
      takeover_latched = false;
    };
    actions.clear_control_estop = [&] {
      order.emplace_back("clear_control_estop");
      if (clear_control_estop_ok) {
        estop_latched = false;
      }
      return clear_control_estop_ok;
    };
    actions.resume_control = [&] {
      order.emplace_back("resume_control");
      if (resume_autonomy_ok) {
        takeover_latched = false;
      }
      return resume_autonomy_ok;
    };
    actions.cancel_inspection = [&](const std::string &reason) {
      order.emplace_back("cancel_inspection:" + reason);
    };
    actions.set_autonomy_request_not_before = [&](double stamp_s) {
      order.emplace_back("set_resume_stamp:" + std::to_string(stamp_s));
    };
    actions.set_teleop_request_not_before = [&](double stamp_s) {
      order.emplace_back("set_teleop_stamp:" + std::to_string(stamp_s));
    };
    actions.persist_estop_latch = [&](const std::string &reason) {
      order.emplace_back("persist_estop:" + reason);
      return persist_estop_ok;
    };
    actions.clear_persisted_estop_latch = [&] {
      order.emplace_back("clear_persisted_estop");
      return clear_persisted_estop_ok;
    };
    actions.publish_zero = [&] {
      order.emplace_back("publish_zero");
      return publish_zero_ok;
    };
    actions.clear_global_path = [&] { order.emplace_back("clear_global_path"); };
  }
};

void orderIs(const Fixture &fixture, std::initializer_list<std::string> wanted) {
  require(fixture.order == std::vector<std::string>(wanted), "action order mismatch");
}

void testClearAndHoldEndpointMotion() {
  Fixture normal;
  MotionStop stop_normal(true, normal.actions);
  require(stop_normal.clearEndpointMotion("clear_a"), "clearEndpointMotion should succeed");
  require(stop_normal.holdEndpointMotion("hold_a"), "holdEndpointMotion should succeed");
  orderIs(normal, {"clear_motion_outputs:clear_a", "suspend_motion_outputs:hold_a"});

  Fixture rolling;
  rolling.rolling_segment_active = true;
  MotionStop stop_rolling(true, rolling.actions);
  require(stop_rolling.clearEndpointMotion("rolling_a"),
          "clearEndpointMotion should preempt active rolling segment");
  orderIs(rolling, {"preempt_rolling:rolling_a"});
}

void testCancelFlowsAndFailures() {
  Fixture synced;
  MotionStop stop_synced(true, synced.actions);
  const auto ok = stop_synced.cancel();
  require(ok.accepted && ok.reason == "cancelled" && synced.abort_executed,
          "default cancel did not execute synchronous goal abort after zero");
  orderIs(synced, {"cancel_control", "cancel_inspection:navigation_cancelled",
                   "clear_motion_outputs:cancelled", "abort_goals:cancelled",
                   "sync_goal_diagnostics"});

  Fixture no_commit;
  MotionStop stop_no_commit(true, no_commit.actions);
  const auto no_commit_ok = stop_no_commit.cancelWithoutCommit();
  require(no_commit_ok.accepted && !no_commit.abort_executed,
          "cancelWithoutCommit must skip goal abort");
  orderIs(no_commit, {"cancel_control", "cancel_inspection:navigation_cancelled",
                      "clear_motion_outputs:cancelled"});

  Fixture clear_fail;
  clear_fail.clear_motion_outputs_ok = false;
  MotionStop stop_clear_fail(true, clear_fail.actions);
  const auto fail_clear = stop_clear_fail.cancel();
  require(!fail_clear.accepted && fail_clear.reason == "zero_publish_failed" &&
              !clear_fail.abort_executed,
          "cancel must fail closed without committing terminal when zero clear fails");
  orderIs(clear_fail, {"cancel_control", "cancel_inspection:navigation_cancelled",
                       "clear_motion_outputs:cancelled", "hold:zero_publish_failed"});

  Fixture no_pub;
  no_pub.publish_cmd_vel = false;
  MotionStop stop_no_pub(false, no_pub.actions);
  const auto fail_pub = stop_no_pub.cancel();
  require(!fail_pub.accepted &&
              fail_pub.reason == "zero_publish_unavailable_cancel_remains_stopped" &&
              !no_pub.abort_executed,
          "cancel must fail closed when publish_cmd_vel is false");
  orderIs(no_pub, {"cancel_control", "cancel_inspection:navigation_cancelled",
                   "clear_motion_outputs:cancelled",
                   "hold:zero_publish_unavailable_cancel_remains_stopped"});
}

void testPauseAndResumeTask() {
  Fixture ok_fix;
  MotionStop stop_ok(true, ok_fix.actions);
  const auto paused = stop_ok.pauseTask();
  require(paused.accepted && paused.reason == "pause_requested",
          "pauseTask should suspend motion synchronously");
  orderIs(ok_fix, {"stop_control", "suspend_motion_outputs:task_paused"});

  Fixture suspend_fail;
  suspend_fail.suspend_motion_outputs_ok = false;
  const auto pause_fail = MotionStop(true, suspend_fail.actions).pauseTask();
  require(!pause_fail.accepted &&
              pause_fail.reason == "zero_publish_failed_pause_remains_stopped",
          "pauseTask must reject when suspend fails");

  Fixture no_pub_pause;
  const auto pause_no_pub = MotionStop(false, no_pub_pause.actions).pauseTask();
  require(!pause_no_pub.accepted &&
              pause_no_pub.reason == "zero_publish_unavailable_pause_remains_stopped",
          "pauseTask must reject when publish_cmd_vel is false");

  Fixture resume_ok_fix;
  const auto resumed = MotionStop(true, resume_ok_fix.actions).resumeTask(42.5);
  require(resumed.accepted && resumed.reason == "resume_requested",
          "resumeTask should unhold and record autonomy stamp synchronously");
  orderIs(resume_ok_fix, {"suspend_motion_outputs:task_resuming", "resume_control",
                          "set_resume_stamp:" + std::to_string(42.5)});

  Fixture resume_estop_fix;
  resume_estop_fix.resume_autonomy_ok = false;
  const auto resume_blocked = MotionStop(true, resume_estop_fix.actions).resumeTask(12.0);
  require(!resume_blocked.accepted && resume_blocked.reason == "estop_latched",
          "resumeTask must stay blocked if estop is latched");
}

void testStopVariantsAndCommitGoalTerminalAfterStop() {
  Fixture synced;
  const auto stopped = MotionStop(true, synced.actions).stop();
  require(stopped.accepted && stopped.reason == "stopped" && synced.abort_executed,
          "stop() must execute synchronous goal abort after zero");
  orderIs(synced, {"stop_control", "cancel_inspection:navigation_stopped",
                   "clear_motion_outputs:stopped", "abort_goals:stopped",
                   "sync_goal_diagnostics"});

  Fixture physical;
  const auto phys = MotionStop(true, physical.actions).stopWithoutCommit();
  require(phys.accepted && phys.reason == "stopped" && !physical.abort_executed,
          "stopWithoutCommit must keep physical stop side effects only");
  orderIs(physical, {"stop_control", "cancel_inspection:navigation_stopped",
                     "clear_motion_outputs:stopped"});

  Fixture fail_clear;
  fail_clear.clear_motion_outputs_ok = false;
  const auto fail_res = MotionStop(true, fail_clear.actions).stop();
  require(!fail_res.accepted && fail_res.reason == "zero_publish_failed" &&
              !fail_clear.abort_executed,
          "stop() failure must hold and skip terminal commit");

  Fixture no_pub;
  const auto no_pub_res = MotionStop(false, no_pub.actions).stopWithoutCommit();
  require(!no_pub_res.accepted &&
              no_pub_res.reason == "zero_publish_unavailable_stop_remains_latched",
          "stopWithoutCommit must report publish_cmd_vel unavailable");

  Fixture terminal_ok;
  const auto term_res = MotionStop(true, terminal_ok.actions)
      .commitGoalTerminalAfterStop("goal_reached");
  require(term_res.accepted && term_res.reason == "goal_reached",
          "commitGoalTerminalAfterStop must succeed on zero clear");
  orderIs(terminal_ok, {"stop_control", "clear_motion_outputs:goal_reached"});

  Fixture terminal_fail;
  terminal_fail.clear_motion_outputs_ok = false;
  const auto term_fail = MotionStop(true, terminal_fail.actions)
      .commitGoalTerminalAfterStop("goal_reached");
  require(!term_fail.accepted &&
              term_fail.reason == "zero_publish_failed_goal_terminal_pending",
          "commitGoalTerminalAfterStop must hold when zero fails");
}

void testEstopVariantsAndClearEstop() {
  Fixture synced;
  const auto ok = MotionStop(true, synced.actions).estop("manual_estop");
  require(ok.accepted && ok.reason == "estop_latched" && synced.estop_latched &&
              synced.abort_executed,
          "estop() must latch, persist, zero, and abort goals");
  orderIs(synced, {"latch_estop:manual_estop", "persist_estop:manual_estop", "cancel_control",
                   "cancel_inspection:estop_latched", "clear_motion_outputs:estop_latched",
                   "abort_goals:estop_latched", "sync_goal_diagnostics"});

  Fixture no_commit;
  const auto phys = MotionStop(true, no_commit.actions).estopWithoutCommit("fault");
  require(phys.accepted && phys.reason == "estop_latched" && no_commit.estop_latched &&
              !no_commit.abort_executed,
          "estopWithoutCommit must not commit goal terminal");

  Fixture persist_fail;
  persist_fail.persist_estop_ok = false;
  const auto pf = MotionStop(true, persist_fail.actions).estop("fault");
  require(!pf.accepted && pf.reason == "estop_latch_persist_failed_estop_remains_latched" &&
              persist_fail.estop_latched && !persist_fail.abort_executed,
          "estop persist failure must remain latched and skip terminal commit");

  Fixture clear_blocked;
  const auto pre_err = MotionStop(true, clear_blocked.actions).clearEstop("odometry_stale");
  require(!pre_err.accepted && pre_err.reason == "odometry_stale",
          "clearEstop must reject precondition error");
  require(clear_blocked.order.empty(), "clearEstop precondition failure should touch nothing");

  Fixture clear_persist_fail;
  clear_persist_fail.clear_persisted_estop_ok = false;
  const auto cpf = MotionStop(true, clear_persist_fail.actions).clearEstop({});
  require(!cpf.accepted && cpf.reason == "estop_latch_clear_failed_estop_remains_latched",
          "clearEstop must report persisted clear failure");

  Fixture clear_ok;
  const auto cleared = MotionStop(true, clear_ok.actions).clearEstop({});
  require(cleared.accepted && cleared.reason == "estop_cleared" && !clear_ok.estop_latched &&
              clear_ok.abort_executed,
          "clearEstop should clear persisted and control estop");
  orderIs(clear_ok, {"clear_motion_outputs:estop_cleared", "abort_goals:estop_cleared",
                     "sync_goal_diagnostics", "clear_persisted_estop", "clear_control_estop"});
}

void testResumeAutonomyAndTeleopKeepZeroAndShutdown() {
  Fixture not_held;
  const auto auto_noop = MotionStop(true, not_held.actions).resumeAutonomy(ResumeRequest{{}, false, 1.0});
  require(auto_noop.accepted && auto_noop.reason == "autonomy_already_ready" &&
              not_held.order.empty(),
          "resumeAutonomy when not held should be no-op");

  const auto auto_res =
      MotionStop(true, not_held.actions).resumeAutonomy(ResumeRequest{{}, true, 15.0});
  require(auto_res.accepted && auto_res.reason == "autonomy_resume_ready",
          "resumeAutonomy should unsuspend and resume control");
  orderIs(not_held, {"suspend_motion_outputs:autonomy_resume_ready", "resume_control",
                     "set_resume_stamp:" + std::to_string(15.0)});

  Fixture teleop_fix;
  const auto teleop_res =
      MotionStop(true, teleop_fix.actions).resumeTeleop(ResumeRequest{{}, true, 22.0});
  require(teleop_res.accepted && teleop_res.reason == "teleop_resume_ready_reassert_command",
          "resumeTeleop should clear motion outputs, record stamp, and resume control");
  orderIs(teleop_fix, {"clear_motion_outputs:teleop_resume_ready",
                       "set_teleop_stamp:" + std::to_string(22.0), "resume_control"});

  Fixture zero_fix;
  require(MotionStop(true, zero_fix.actions).keepZeroFresh(), "keepZeroFresh should forward");
  orderIs(zero_fix, {"publish_zero"});

  Fixture shut_ok;
  require(MotionStop(true, shut_ok.actions).shutdown("navd_shutdown"),
          "shutdown should stop, cancel inspection, and zero");
  orderIs(shut_ok, {"stop_control", "cancel_inspection:navd_shutdown",
                    "clear_motion_outputs:navd_shutdown"});

  Fixture shut_fail;
  shut_fail.clear_motion_outputs_ok = false;
  require(!MotionStop(true, shut_fail.actions).shutdown("navd_shutdown"),
          "shutdown must report failure when zero clear fails");
}

void testEstopLatchStoreRoundTrip() {
  const auto dir = std::filesystem::temp_directory_path() /
                   ("lingtu_estop_store_test_" +
                    std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  const auto latch_path = dir / "nested" / "estop.latch";
  EstopLatchStore store(latch_path.string());

  require(!store.load().has_value(), "missing latch file must return nullopt");
  require(store.persist("bench_estop\r\nignored"), "persist should create parent dirs and write");
  const auto loaded = store.load();
  require(loaded && *loaded == "bench_estop", "load should trim line endings");
  require(store.clear(), "clear should remove latch file");
  require(!store.load().has_value(), "cleared latch file must return nullopt");

  std::error_code ec;
  std::filesystem::remove_all(dir, ec);
}

}  // namespace

int main() {
  try {
    testClearAndHoldEndpointMotion();
    testCancelFlowsAndFailures();
    testPauseAndResumeTask();
    testStopVariantsAndCommitGoalTerminalAfterStop();
    testEstopVariantsAndClearEstop();
    testResumeAutonomyAndTeleopKeepZeroAndShutdown();
    testEstopLatchStoreRoundTrip();
    return 0;
  } catch (const std::exception &exc) {
    std::fprintf(stderr, "test_motion_stop_barrier: FAIL: %s\n", exc.what());
    return 1;
  }
}
