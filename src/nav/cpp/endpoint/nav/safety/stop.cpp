#include "safety/stop.hpp"

#include <fstream>
#include <utility>

#if defined(_WIN32)
#include <io.h>
#else
#include <fcntl.h>
#include <unistd.h>
#endif

namespace lingtu::nav::endpoint {

EstopLatchStore::EstopLatchStore(std::string path) : path_(std::move(path)) {}

std::optional<std::string> EstopLatchStore::load() const {
  if (path_.empty()) return std::nullopt;
  std::error_code error;
  const bool exists = std::filesystem::exists(path_, error);
  if (error) return std::string("estop_latch_state_unreadable");
  if (!exists) return std::nullopt;
  std::ifstream input(path_);
  std::string reason;
  if (input) std::getline(input, reason);
  return reason.empty() ? std::optional<std::string>("persisted_estop")
                        : std::optional<std::string>(reason);
}

bool EstopLatchStore::persist(const std::string &reason) const {
  if (path_.empty()) return true;
  std::error_code error;
  const auto parent = path_.parent_path();
  if (!parent.empty()) {
    std::filesystem::create_directories(parent, error);
    if (error) return false;
  }
  const std::string path_text = path_.string();
  std::FILE *output = std::fopen(path_text.c_str(), "wb");
  if (output == nullptr) return false;
  std::string line = reason.empty() ? "estop" : reason;
  if (const auto newline = line.find_first_of("\r\n"); newline != std::string::npos) {
    line.resize(newline);
  }
  line.push_back('\n');
  const bool written = std::fwrite(line.data(), 1, line.size(), output) == line.size();
  const bool synced = written && syncFile(output);
  const bool closed = std::fclose(output) == 0;
  return synced && closed && syncParentDirectory();
}

bool EstopLatchStore::clear() const {
  if (path_.empty()) return true;
  std::error_code error;
  std::filesystem::remove(path_, error);
  if (error) return false;
  (void)syncParentDirectory();
  return true;
}

bool EstopLatchStore::syncFile(std::FILE *file) {
  if (std::fflush(file) != 0) return false;
#if defined(_WIN32)
  return ::_commit(::_fileno(file)) == 0;
#else
  return ::fsync(::fileno(file)) == 0;
#endif
}

bool EstopLatchStore::syncParentDirectory() const {
#if defined(_WIN32)
  return true;
#else
  const auto parent =
      path_.parent_path().empty() ? std::filesystem::path(".") : path_.parent_path();
  const int descriptor = ::open(parent.c_str(), O_RDONLY | O_DIRECTORY);
  if (descriptor < 0) return false;
  const bool synced = ::fsync(descriptor) == 0;
  ::close(descriptor);
  return synced;
#endif
}

MotionStop::MotionStop(bool publish_cmd_vel, MotionStopActions actions)
    : publish_cmd_vel_(publish_cmd_vel), actions_(std::move(actions)) {}

bool MotionStop::clearEndpointMotion(const std::string &reason) const {
  return actions_.rolling_segment_active() ? actions_.preempt_rolling_segment(reason)
                                           : actions_.clear_motion_outputs(reason);
}

bool MotionStop::holdEndpointMotion(const std::string &reason) const {
  return actions_.suspend_motion_outputs(reason);
}

void MotionStop::abortGoals(const std::string &reason) const {
  if (actions_.abort_goals) actions_.abort_goals(reason);
  actions_.sync_goal_diagnostics();
}

MotionStopResult MotionStop::failClosed(MotionStopResult result) const {
  actions_.hold(result.reason);
  return result;
}

std::optional<MotionStopResult> MotionStop::checkZero(bool cleared, bool fail_closed,
                                                      const char *fail_reason,
                                                      const char *unavail_reason) const {
  if (!cleared) {
    MotionStopResult out{false, fail_reason};
    return fail_closed ? failClosed(std::move(out)) : out;
  }
  if (!publish_cmd_vel_) {
    MotionStopResult out{false, unavail_reason};
    return fail_closed ? failClosed(std::move(out)) : out;
  }
  return std::nullopt;
}

MotionStopResult MotionStop::cancel() const { return runCancel(true); }
MotionStopResult MotionStop::cancelWithoutCommit() const { return runCancel(false); }

MotionStopResult MotionStop::runCancel(bool abort_goals) const {
  actions_.cancel_control();
  actions_.cancel_inspection("navigation_cancelled");
  if (auto err = checkZero(clearEndpointMotion("cancelled"), true, "zero_publish_failed",
                           "zero_publish_unavailable_cancel_remains_stopped")) {
    return *err;
  }
  if (abort_goals) abortGoals("cancelled");
  return {true, "cancelled"};
}

MotionStopResult MotionStop::pauseTask() const {
  actions_.stop_control();
  if (auto err = checkZero(actions_.suspend_motion_outputs("task_paused"), true,
                           "zero_publish_failed_pause_remains_stopped",
                           "zero_publish_unavailable_pause_remains_stopped")) {
    return *err;
  }
  return {true, "pause_requested"};
}

MotionStopResult MotionStop::resumeTask(double source_stamp_s) const {
  if (auto err = checkZero(actions_.suspend_motion_outputs("task_resuming"), true,
                           "zero_publish_failed_resume_remains_stopped",
                           "zero_publish_unavailable_resume_remains_stopped")) {
    return *err;
  }
  if (!actions_.resume_control()) return {false, "estop_latched"};
  actions_.set_autonomy_request_not_before(source_stamp_s);
  return {true, "resume_requested"};
}

MotionStopResult MotionStop::commitGoalTerminalAfterStop(const std::string &reason) const {
  actions_.stop_control();
  if (auto err = checkZero(clearEndpointMotion(reason), true,
                           "zero_publish_failed_goal_terminal_pending",
                           "zero_publish_unavailable_goal_terminal_pending")) {
    return *err;
  }
  return {true, reason};
}

MotionStopResult MotionStop::stop() const { return runStop(true); }
MotionStopResult MotionStop::stopWithoutCommit() const { return runStop(false); }

MotionStopResult MotionStop::runStop(bool abort_goals) const {
  actions_.stop_control();
  actions_.cancel_inspection("navigation_stopped");
  if (auto err = checkZero(clearEndpointMotion("stopped"), true, "zero_publish_failed",
                           "zero_publish_unavailable_stop_remains_latched")) {
    return *err;
  }
  if (abort_goals) abortGoals("stopped");
  return {true, "stopped"};
}

MotionStopResult MotionStop::estop(const std::string &reason) const {
  return runEstop(reason, true);
}

MotionStopResult MotionStop::estopWithoutCommit(const std::string &reason) const {
  return runEstop(reason, false);
}

MotionStopResult MotionStop::runEstop(const std::string &estop_reason, bool abort_goals) const {
  actions_.latch_estop(estop_reason);
  const bool persisted = actions_.persist_estop_latch(estop_reason);
  actions_.cancel_control();
  actions_.cancel_inspection("estop_latched");
  if (auto err = checkZero(clearEndpointMotion("estop_latched"), false,
                           "zero_publish_failed_estop_remains_latched",
                           "zero_publish_unavailable_estop_remains_latched")) {
    return *err;
  }
  if (!persisted) return {false, "estop_latch_persist_failed_estop_remains_latched"};
  if (abort_goals) abortGoals("estop_latched");
  return {true, "estop_latched"};
}

MotionStopResult MotionStop::clearEstop(const std::string &precondition_error) const {
  if (!precondition_error.empty()) return {false, precondition_error};
  if (auto err = checkZero(clearEndpointMotion("estop_cleared"), false,
                           "zero_publish_failed_estop_remains_latched",
                           "zero_publish_unavailable_estop_remains_latched")) {
    return *err;
  }
  abortGoals("estop_cleared");
  if (!actions_.clear_persisted_estop_latch()) {
    return {false, "estop_latch_clear_failed_estop_remains_latched"};
  }
  const bool cleared = actions_.clear_control_estop();
  return {cleared, cleared ? "estop_cleared" : "estop_remains_latched"};
}

MotionStopResult MotionStop::resumeAutonomy(const ResumeRequest &request) const {
  if (!request.precondition_error.empty()) return {false, request.precondition_error};
  if (!request.held) return {true, "autonomy_already_ready"};
  if (auto err = checkZero(actions_.suspend_motion_outputs("autonomy_resume_ready"), false,
                           "zero_publish_failed_motion_remains_held",
                           "zero_publish_unavailable_motion_remains_held")) {
    return *err;
  }
  if (!actions_.resume_control()) return {false, "estop_latched"};
  actions_.set_autonomy_request_not_before(request.source_stamp_s);
  return {true, "autonomy_resume_ready"};
}

MotionStopResult MotionStop::resumeTeleop(const ResumeRequest &request) const {
  if (!request.precondition_error.empty()) return {false, request.precondition_error};
  if (!request.held) return {true, "teleop_already_ready"};
  if (auto err = checkZero(clearEndpointMotion("teleop_resume_ready"), false,
                           "zero_publish_failed_motion_remains_held",
                           "zero_publish_unavailable_motion_remains_held")) {
    return *err;
  }
  actions_.set_teleop_request_not_before(request.source_stamp_s);
  if (!actions_.resume_control()) return {false, "estop_latched"};
  return {true, "teleop_resume_ready_reassert_command"};
}

bool MotionStop::keepZeroFresh() const { return actions_.publish_zero(); }

bool MotionStop::shutdown(const std::string &reason) const {
  actions_.stop_control();
  actions_.cancel_inspection(reason);
  return clearEndpointMotion(reason) && publish_cmd_vel_;
}

}  // namespace lingtu::nav::endpoint
