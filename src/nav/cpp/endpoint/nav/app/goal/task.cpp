#include "app/goal/task.hpp"

#include <chrono>
#include <cmath>
#include <exception>
#include <stdexcept>
#include <utility>

namespace lingtu::nav::endpoint {

std::string
globalPlanStaleReason(const GlobalPlanCompletion &completion, std::uint64_t current_goal_epoch,
                      const std::optional<lingtu::nav::plan::MapIdentity> &current_map) {
  if (completion.context.goal_epoch != current_goal_epoch) {
    return "goal_superseded_during_planning";
  }
  // A relocalization frame epoch does not invalidate a map-frame route, and
  // overlay bookkeeping is not a reason to discard a found path.
  if (!completion.error.empty() || completion.result.cancelled || !completion.result.ok) {
    return {};
  }
  if (!completion.result.map_identity.valid()) {
    return "planner_map_identity_missing";
  }
  // A completed route is compared with the active map once here; autonomy
  // also stops if the active map changes while the route is executing.
  if (current_map && current_map->valid() &&
      !lingtu::nav::plan::sameMapIdentity(completion.result.map_identity, *current_map)) {
    return "active_map_changed_during_planning";
  }
  return {};
}

std::vector<nav_kernel::Vec3> globalPlanPath(const GlobalPlanCompletion &completion) {
  std::vector<nav_kernel::Vec3> path;
  path.reserve(completion.result.path.size());
  for (const auto &point : completion.result.path) {
    path.push_back({point.x, point.y, point.z});
  }
  return path;
}

GlobalPlanTask::GlobalPlanTask(Planner planner) : planner_(std::move(planner)) {
  if (!planner_) {
    throw std::invalid_argument("GlobalPlanTask requires a planner implementation");
  }
}

GlobalPlanTask::~GlobalPlanTask() {
  if (future_.valid()) {
    if (cancel_requested_) {
      cancel_requested_->store(true, std::memory_order_relaxed);
    }
    future_.wait();
  }
}

bool GlobalPlanTask::start(GlobalPlanContext context) {
  if (busy()) {
    return false;
  }
  context_ = std::move(context);
  discard_result_ = false;
  cancel_requested_ = std::make_shared<std::atomic_bool>(false);
  timed_out_ = std::make_shared<std::atomic_bool>(false);
  started_at_ = std::chrono::steady_clock::now();
  const auto request = context_->request;
  const auto cancel_requested = cancel_requested_;
  const auto timed_out = timed_out_;
  const auto deadline = context_->timeout.count() > 0
                            ? started_at_ + context_->timeout
                            : std::chrono::steady_clock::time_point::max();
  future_ = std::async(std::launch::async, [planner = planner_, request, cancel_requested, timed_out, deadline]() {
    auto result = planner(request, [cancel_requested, timed_out, deadline]() {
      if (cancel_requested->load(std::memory_order_relaxed)) return true;
      if (std::chrono::steady_clock::now() < deadline) return false;
      timed_out->store(true, std::memory_order_relaxed);
      return true;
    });
    if (std::chrono::steady_clock::now() >= deadline) {
      timed_out->store(true, std::memory_order_relaxed);
    }
    return result;
  });
  return true;
}

std::optional<GlobalPlanCompletion> GlobalPlanTask::poll() {
  if (!future_.valid() || !context_) {
    return std::nullopt;
  }
  if (future_.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
    return std::nullopt;
  }

  GlobalPlanCompletion completion;
  completion.context = std::move(*context_);
  completion.timed_out = timed_out_->load(std::memory_order_relaxed);
  context_.reset();
  cancel_requested_.reset();
  timed_out_.reset();
  try {
    completion.result = future_.get();
  } catch (const std::exception &exc) {
    completion.error = exc.what();
  } catch (...) {
    completion.error = "unknown planner exception";
  }
  if (completion.timed_out) {
    completion.result.ok = false;
    completion.result.reached_goal = false;
    completion.result.cancelled = true;
    completion.result.path.clear();
    completion.result.failure_reason = kGlobalPlanTimeoutReason;
  }
  if (discard_result_) {
    discard_result_ = false;
    return std::nullopt;
  }
  return completion;
}

void GlobalPlanTask::cancel() {
  if (future_.valid()) {
    discard_result_ = true;
    if (cancel_requested_) {
      cancel_requested_->store(true, std::memory_order_relaxed);
    }
  }
}

bool GlobalPlanTask::busy() const {
  return future_.valid();
}

}  // namespace lingtu::nav::endpoint
