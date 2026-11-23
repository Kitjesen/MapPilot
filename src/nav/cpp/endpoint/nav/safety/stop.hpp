#pragma once

#include <cstdio>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>

namespace lingtu::nav::endpoint {

class EstopLatchStore {
 public:
  explicit EstopLatchStore(std::string path);

  [[nodiscard]] std::optional<std::string> load() const;
  [[nodiscard]] bool persist(const std::string &reason) const;
  [[nodiscard]] bool clear() const;

 private:
  static bool syncFile(std::FILE *file);
  bool syncParentDirectory() const;

  std::filesystem::path path_;
};

struct MotionStopResult {
  bool accepted{false};
  std::string reason;
};

struct ResumeRequest {
  std::string precondition_error;
  bool held{false};
  double source_stamp_s{0.0};
};

struct MotionStopActions {
  std::function<void(const std::string &)> abort_goals;
  std::function<void(const std::string &)> hold;
  std::function<void()> sync_goal_diagnostics;
  std::function<bool()> rolling_segment_active;
  std::function<bool(const std::string &)> preempt_rolling_segment;
  std::function<bool(const std::string &)> clear_motion_outputs;
  std::function<bool(const std::string &)> suspend_motion_outputs;

  std::function<void()> cancel_control;
  std::function<void()> stop_control;
  std::function<void(const std::string &)> latch_estop;
  std::function<bool()> clear_control_estop;
  std::function<bool()> resume_control;

  std::function<void(const std::string &)> cancel_inspection;
  std::function<void(double)> set_autonomy_request_not_before;
  std::function<void(double)> set_teleop_request_not_before;

  std::function<bool(const std::string &)> persist_estop_latch;
  std::function<bool()> clear_persisted_estop_latch;

  std::function<bool()> publish_zero;
  std::function<void()> clear_global_path;
};

class MotionStop {
 public:
  MotionStop(bool publish_cmd_vel, MotionStopActions actions);

  bool clearEndpointMotion(const std::string &reason) const;
  bool holdEndpointMotion(const std::string &reason) const;

  MotionStopResult cancel() const;
  MotionStopResult cancelWithoutCommit() const;
  MotionStopResult pauseTask() const;
  MotionStopResult resumeTask(double source_stamp_s) const;
  MotionStopResult commitGoalTerminalAfterStop(const std::string &reason) const;
  MotionStopResult stop() const;
  MotionStopResult stopWithoutCommit() const;
  MotionStopResult estop(const std::string &reason) const;
  MotionStopResult estopWithoutCommit(const std::string &reason) const;
  MotionStopResult clearEstop(const std::string &precondition_error) const;
  MotionStopResult resumeAutonomy(const ResumeRequest &request) const;
  MotionStopResult resumeTeleop(const ResumeRequest &request) const;
  bool keepZeroFresh() const;
  bool shutdown(const std::string &reason = "navd_shutdown") const;

 private:
  void abortGoals(const std::string &reason) const;
  MotionStopResult failClosed(MotionStopResult result) const;
  std::optional<MotionStopResult> checkZero(bool cleared, bool fail_closed, const char *fail_reason,
                                            const char *unavail_reason) const;
  MotionStopResult runCancel(bool abort_goals) const;
  MotionStopResult runStop(bool abort_goals) const;
  MotionStopResult runEstop(const std::string &estop_reason, bool abort_goals) const;

  bool publish_cmd_vel_{false};
  MotionStopActions actions_;
};

}  // namespace lingtu::nav::endpoint
