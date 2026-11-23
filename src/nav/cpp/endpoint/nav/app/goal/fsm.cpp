#include "app/goal/fsm.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <utility>

namespace lingtu::nav::endpoint {
namespace {

bool finite(double value) {
  return std::isfinite(value);
}

bool sameBlockedGoal(const GoalReplanIdentity &left, const GoalReplanIdentity &right) {
  // Replacement plans advance goal_epoch while retaining blockages for the same task and map.
  return left.task_id == right.task_id && left.request_id == right.request_id &&
         lingtu::nav::plan::sameMapIdentity(left.map_identity, right.map_identity);
}

}  // namespace

const char *navStateName(NavState state) noexcept {
  switch (state) {
    case NavState::Idle:
      return "Idle";
    case NavState::Planning:
      return "Planning";
    case NavState::Controlling:
      return "Controlling";
    case NavState::Recovering:
      return "Recovering";
    case NavState::Paused:
      return "Paused";
    case NavState::Cancelled:
      return "Cancelled";
  }
  return "Unknown";
}

NavFsm::NavFsm(NavFsmConfig config) : config_(config) {
  if (!finite(config_.backoff_s) || config_.backoff_s < 0.0) {
    throw std::invalid_argument("nav fsm backoff must be finite and non-negative");
  }
  if (!finite(config_.progress_reset_m) || config_.progress_reset_m <= 0.0) {
    throw std::invalid_argument("nav fsm progress reset must be positive and finite");
  }
  if (config_.max_recoveries < 0) {
    throw std::invalid_argument("nav fsm max_recoveries must be non-negative");
  }
}

void NavFsm::setState(NavState next, const std::string &reason) {
  const NavState prev = state_;
  state_ = next;
  reason_ = reason;
  if (prev != next && config_.max_recoveries > 0) {
    std::clog << "[nav_fsm] " << navStateName(prev) << " -> " << navStateName(next)
              << " (reason=" << reason_ << ", recovery=" << recoveries_ << "/"
              << config_.max_recoveries << ")\n";
  }
}

bool NavFsm::attemptActive() const noexcept {
  return state_ == NavState::Recovering ||
         (state_ == NavState::Planning && (backoff_pending_ || replan_in_flight_));
}

NavDecision NavFsm::observeGoal(const NavGoal &goal, double now_s) {
  if (!validTime(now_s)) {
    return reject(reason_);
  }
  if (!validGoal(goal)) {
    cancelAttempt("invalid_goal_identity");
    return {NavAction::Reject, reason_};
  }
  if (!has_goal_) {
    bindGoal(goal);
    resetAttemptState();
    setState(NavState::Controlling, "new_goal_observed");
    return {NavAction::None, reason_};
  }
  if (!sameKey(goal)) {
    const bool superseded_active = attemptActive();
    bindGoal(goal);
    resetAttemptState();
    setState(NavState::Controlling,
             superseded_active ? "superseded_by_new_goal" : "new_goal_observed");
    return {superseded_active ? NavAction::Cancel : NavAction::None, reason_};
  }
  const bool same_map =
      map_identity_ && lingtu::nav::plan::sameMapIdentity(*map_identity_, goal.map_identity);
  if (!same_map) {
    if (attemptActive()) {
      cancelAttempt("map_identity_changed");
      map_identity_ = goal.map_identity;
      active_goal_epoch_ = goal.active_goal_epoch;
      return {NavAction::Cancel, reason_};
    }
    map_identity_ = goal.map_identity;
    active_goal_epoch_ = goal.active_goal_epoch;
    blocked_regions_.clear();
    if (state_ == NavState::Paused) {
      setState(NavState::Controlling, "map_identity_advanced");
    } else {
      reason_ = "map_identity_advanced";
    }
    return {NavAction::None, reason_};
  }
  if (goal.active_goal_epoch != active_goal_epoch_) {
    if (attemptActive()) {
      cancelAttempt("active_goal_epoch_changed");
      active_goal_epoch_ = goal.active_goal_epoch;
      return {NavAction::Cancel, reason_};
    }
    active_goal_epoch_ = goal.active_goal_epoch;
    if (state_ == NavState::Paused) {
      setState(NavState::Controlling, "active_goal_epoch_advanced");
    } else {
      reason_ = "active_goal_epoch_advanced";
    }
    return {NavAction::None, reason_};
  }
  if (state_ == NavState::Paused) {
    if (backoff_pending_ || replan_in_flight_) {
      setState(NavState::Planning, "resumed_to_planning");
    } else {
      setState(NavState::Controlling, "resumed_to_controlling");
    }
    return {NavAction::None, reason_};
  }
  reason_ = "goal_unchanged";
  return {NavAction::None, reason_};
}

void NavFsm::observeProgress(const nav_kernel::Vec3 &pos) {
  if (state_ != NavState::Controlling || !anchor_ || !finite(pos.x) || !finite(pos.y)) {
    return;
  }
  if (std::hypot(pos.x - anchor_->x, pos.y - anchor_->y) >= config_.progress_reset_m) {
    recoveries_ = 0;
    replans_at_anchor_ = 0;
    anchor_.reset();
    blocked_regions_.clear();
  }
}

NavDecision NavFsm::startRecoveryOrFail(const std::string &exhausted_reason) {
  if (recoveries_ >= config_.max_recoveries) {
    cancelAttempt(exhausted_reason);
    return {NavAction::Fail, reason_};
  }
  ++recoveries_;
  replans_at_anchor_ = 0;
  blocked_regions_.clear();
  backoff_pending_ = false;
  replan_in_flight_ = false;
  deadline_s_ = 0.0;
  setState(NavState::Recovering, "start_rotate_recovery");
  return {NavAction::StartRecovery, reason_};
}

NavDecision NavFsm::onTrigger(const NavGoal &goal,
                              GoalReplanTriggerKind kind,
                              const std::optional<nav_kernel::Vec3> &pos,
                              double now_s,
                              bool stop_confirmed) {
  if (!anchor_ && pos && finite(pos->x) && finite(pos->y)) {
    anchor_ = *pos;
  }
  if (kind == GoalReplanTriggerKind::kRecoveryDone) {
    return armReplan(goal, now_s, stop_confirmed);
  }

  constexpr int kMaxReplansBeforeRecovery = 3;
  const bool escalate_to_recovery =
      kind == GoalReplanTriggerKind::kUnlocatedBlocked ||
      (config_.max_recoveries > 0 && replans_at_anchor_ >= kMaxReplansBeforeRecovery);
  if (!escalate_to_recovery) {
    return armReplan(goal, now_s, stop_confirmed);
  }

  if (!validTime(now_s)) {
    return reject(reason_);
  }
  if (!validGoal(goal)) {
    cancelAttempt("invalid_goal_identity");
    return {NavAction::Reject, reason_};
  }
  if (!has_goal_ || !sameKey(goal)) {
    bindGoal(goal);
    resetAttemptState();
    setState(NavState::Controlling, "new_goal_observed");
  }
  if (!sameToken(goal)) {
    cancelAttempt(goal.map_identity.valid() && map_identity_ &&
                          lingtu::nav::plan::sameMapIdentity(*map_identity_, goal.map_identity)
                      ? "stale_active_goal_epoch"
                      : "stale_map_identity");
    return {NavAction::Cancel, reason_};
  }
  if (state_ == NavState::Cancelled) {
    return {NavAction::Reject, reason_};
  }
  if (state_ == NavState::Recovering) {
    reason_ = "recovery_already_active";
    return {NavAction::Hold, reason_};
  }
  if (config_.max_recoveries <= 0) {
    cancelAttempt("unlocated_blockage");
    return {NavAction::Fail, reason_};
  }
  return startRecoveryOrFail("recovery_retries_exhausted");
}

NavDecision NavFsm::armReplan(const NavGoal &goal, double now_s, bool stop_confirmed) {
  if (!validTime(now_s)) {
    return reject(reason_);
  }
  if (!validGoal(goal)) {
    cancelAttempt("invalid_goal_identity");
    return {NavAction::Reject, reason_};
  }
  if (!has_goal_ || !sameKey(goal)) {
    bindGoal(goal);
    resetAttemptState();
    setState(NavState::Controlling, "new_goal_observed");
  }
  if (!sameToken(goal)) {
    cancelAttempt(goal.map_identity.valid() && map_identity_ &&
                          lingtu::nav::plan::sameMapIdentity(*map_identity_, goal.map_identity)
                      ? "stale_active_goal_epoch"
                      : "stale_map_identity");
    return {NavAction::Cancel, reason_};
  }
  if (state_ == NavState::Cancelled) {
    return {NavAction::Reject, reason_};
  }
  if (state_ == NavState::Planning && backoff_pending_) {
    reason_ = "backoff_already_pending";
    return {NavAction::Hold, reason_};
  }
  if (state_ == NavState::Planning && replan_in_flight_) {
    reason_ = "replan_already_in_flight";
    return {NavAction::Hold, reason_};
  }
  if (!stop_confirmed) {
    reason_ = "stop_pending";
    return {NavAction::Hold, reason_};
  }
  const double max_value = std::numeric_limits<double>::max();
  if ((config_.backoff_s > 0.0 && now_s == max_value) || now_s > max_value - config_.backoff_s) {
    cancelAttempt("deadline_overflow");
    return {NavAction::Reject, reason_};
  }
  deadline_s_ = now_s + config_.backoff_s;
  backoff_pending_ = true;
  replan_in_flight_ = false;
  setState(NavState::Planning, "backoff_pending");
  return {NavAction::Hold, reason_};
}

NavDecision NavFsm::tickPlanning(const NavGoal &goal, double now_s) {
  if (!validTime(now_s)) {
    return reject(reason_);
  }
  if (!has_goal_ || !sameKey(goal)) {
    reason_ = "tick_for_unknown_goal";
    return {NavAction::Ignore, reason_};
  }
  if (!sameToken(goal)) {
    cancelAttempt(goal.map_identity.valid() && map_identity_ &&
                          lingtu::nav::plan::sameMapIdentity(*map_identity_, goal.map_identity)
                      ? "stale_active_goal_epoch"
                      : "stale_map_identity");
    return {NavAction::Cancel, reason_};
  }
  if (state_ != NavState::Planning || !backoff_pending_) {
    reason_ = "no_pending_replan";
    return {NavAction::None, reason_};
  }
  if (now_s < deadline_s_) {
    reason_ = "backoff_pending";
    return {NavAction::Hold, reason_};
  }
  backoff_pending_ = false;
  replan_in_flight_ = true;
  setState(NavState::Planning, "start_replan");
  return {NavAction::StartReplan, reason_};
}

NavDecision NavFsm::onPlanDone(const NavGoal &goal, double now_s, bool success) {
  if (!validTime(now_s)) {
    return reject(reason_);
  }
  if (!has_goal_ || !sameKey(goal) || !sameToken(goal) || !replan_in_flight_) {
    reason_ = "stale_replan_completion";
    return {NavAction::Ignore, reason_};
  }
  replan_in_flight_ = false;
  backoff_pending_ = false;
  deadline_s_ = 0.0;
  if (success) {
    setState(NavState::Controlling, "replan_completed");
    return {NavAction::None, reason_};
  }
  if (config_.max_recoveries > 0) {
    return startRecoveryOrFail("recovery_retries_exhausted");
  }
  const auto armed = armReplan(goal, now_s, true);
  if (armed.action != NavAction::Hold) {
    return armed;
  }
  reason_ = "replan_waiting";
  return {NavAction::Hold, reason_};
}

bool NavFsm::syncPaused(const std::optional<NavGoal> &goal, double now_s, bool planner_busy) {
  const bool was_recovering = (state_ == NavState::Recovering);
  if (finite(now_s)) {
    last_time_s_ = last_time_s_ ? std::max(*last_time_s_, now_s) : now_s;
  }
  if (was_recovering) {
    backoff_pending_ = true;
    replan_in_flight_ = false;
    if (finite(now_s)) {
      deadline_s_ = now_s + config_.backoff_s;
    }
  }
  if (replan_in_flight_ && !planner_busy && goal) {
    replan_in_flight_ = false;
    backoff_pending_ = true;
    if (finite(now_s)) {
      deadline_s_ = now_s + config_.backoff_s;
    }
  }
  if (state_ != NavState::Cancelled) {
    setState(NavState::Paused, "task_paused");
  }
  return was_recovering;
}

NavDecision NavFsm::cancel(const NavGoal &goal, double now_s, const std::string &reason) {
  if (!validTime(now_s)) {
    return reject(reason_);
  }
  if (!has_goal_ || !sameKey(goal)) {
    reason_ = "cancel_for_unknown_goal";
    return {NavAction::Ignore, reason_};
  }
  cancelAttempt(reason.empty() ? "cancelled" : reason);
  return {NavAction::Cancel, reason_};
}

void NavFsm::reset() {
  clearGoal();
  resetAttemptState();
  state_ = NavState::Idle;
  last_time_s_.reset();
  reason_ = "reset";
}

void NavFsm::recordBlockage(const GoalReplanTrigger &trigger,
                            const nav_kernel::Vec3 &robot_pos,
                            double robot_radius_m,
                            double body_offset_m) {
  if (!blocked_goal_ || !sameBlockedGoal(*blocked_goal_, trigger.goal)) {
    blocked_goal_ = trigger.goal;
    blocked_regions_.clear();
  }
  if (!trigger.blocked_point) {
    return;
  }

  // Keep-out around the occupied route sample, shrunk so the measured start
  // stays outside the body keep-out even after 0.20 m global-map voxelization.
  constexpr double kDefaultRadiusM = 0.3;
  constexpr double kMinRadiusM = 0.05;
  constexpr double kStartMarginM = 0.45;
  constexpr double kHalfHeightM = 1.0;
  constexpr double kMergeDistanceM = 0.15;

  const auto &point = *trigger.blocked_point;
  const double desired =
      trigger.blocked_radius_m && finite(*trigger.blocked_radius_m) && *trigger.blocked_radius_m > 0.0
          ? *trigger.blocked_radius_m
          : kDefaultRadiusM;
  const double reach = robot_radius_m + body_offset_m;
  const double clearance =
      std::hypot(point.x - robot_pos.x, point.y - robot_pos.y) - reach - kStartMarginM;
  const double radius = std::min(desired, clearance);
  if (radius < kMinRadiusM) {
    return;
  }

  // Only count replans backed by an accepted blockage region toward rotation
  // escalation; dropped near-start blockages produce empty-overlay retries.
  ++replans_at_anchor_;

  const lingtu::nav::plan::GlobalPlanBlockedRegion candidate{
      point, radius, point.z - kHalfHeightM, point.z + kHalfHeightM};
  for (auto &existing : blocked_regions_) {
    if (std::hypot(existing.center.x - candidate.center.x,
                   existing.center.y - candidate.center.y) <= kMergeDistanceM) {
      existing.radius_xy_m = std::max(existing.radius_xy_m, candidate.radius_xy_m);
      existing.min_z = std::min(existing.min_z, candidate.min_z);
      existing.max_z = std::max(existing.max_z, candidate.max_z);
      return;
    }
  }
  blocked_regions_.push_back(candidate);
}

lingtu::nav::plan::GlobalPlanTemporaryOverlay NavFsm::buildOverlay(
    std::uint64_t frame_epoch, std::uint64_t obstacle_generation) {
  lingtu::nav::plan::GlobalPlanTemporaryOverlay overlay;
  if (blocked_regions_.empty()) {
    return overlay;
  }
  overlay.revision = ++overlay_revision_;
  overlay.frame_epoch = frame_epoch;
  overlay.obstacle_generation = obstacle_generation;
  overlay.blocked_regions = blocked_regions_;
  return overlay;
}

NavFsmSnapshot NavFsm::snapshot() const {
  NavFsmSnapshot result;
  result.state = state_;
  result.backoff_pending = backoff_pending_;
  result.replan_in_flight = replan_in_flight_;
  result.recoveries = recoveries_;
  result.max_recoveries = config_.max_recoveries;
  result.task_id = key_.task_id;
  result.request_id = key_.request_id;
  result.active_goal_epoch = active_goal_epoch_;
  result.map_identity = map_identity_;
  result.deadline_s = deadline_s_;
  result.reason = reason_;
  return result;
}

NavDecision NavFsm::reject(const std::string &reason) {
  return {NavAction::Reject, reason};
}

bool NavFsm::validGoal(const NavGoal &goal) const {
  return !goal.task_id.empty() && !goal.request_id.empty() && goal.active_goal_epoch > 0U &&
         goal.map_identity.valid();
}

bool NavFsm::sameKey(const NavGoal &goal) const {
  return has_goal_ && key_.task_id == goal.task_id && key_.request_id == goal.request_id;
}

bool NavFsm::sameToken(const NavGoal &goal) const {
  return sameKey(goal) && active_goal_epoch_ == goal.active_goal_epoch && map_identity_ &&
         lingtu::nav::plan::sameMapIdentity(*map_identity_, goal.map_identity);
}

bool NavFsm::validTime(double now_s) {
  if (!finite(now_s)) {
    cancelAttempt("invalid_time");
    return false;
  }
  if (last_time_s_ && now_s < *last_time_s_) {
    cancelAttempt("clock_regression");
    return false;
  }
  last_time_s_ = now_s;
  return true;
}

void NavFsm::bindGoal(const NavGoal &goal) {
  key_.task_id = goal.task_id;
  key_.request_id = goal.request_id;
  active_goal_epoch_ = goal.active_goal_epoch;
  map_identity_ = goal.map_identity;
  has_goal_ = true;
}

void NavFsm::resetAttemptState() {
  backoff_pending_ = false;
  replan_in_flight_ = false;
  recoveries_ = 0;
  replans_at_anchor_ = 0;
  anchor_.reset();
  deadline_s_ = 0.0;
  blocked_goal_.reset();
  blocked_regions_.clear();
}

void NavFsm::cancelAttempt(const std::string &reason) {
  backoff_pending_ = false;
  replan_in_flight_ = false;
  deadline_s_ = 0.0;
  if (has_goal_) {
    setState(NavState::Cancelled, reason);
  } else {
    setState(NavState::Idle, reason);
  }
}

void NavFsm::clearGoal() {
  key_ = {};
  active_goal_epoch_ = 0U;
  map_identity_.reset();
  has_goal_ = false;
}

}  // namespace lingtu::nav::endpoint
