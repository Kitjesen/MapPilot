#include "tare_policy.hpp"

#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "explore_ffi_bridge.hpp"

namespace lingtu::explore {

struct TarePolicy::Impl {
  explicit Impl(LtExploreTareHandle* raw) : handle(raw) {}
  ~Impl() { lt_explore_tare_destroy(handle); }

  Impl(const Impl&) = delete;
  Impl& operator=(const Impl&) = delete;

  LtExploreTareHandle* handle{nullptr};
};

TarePolicy::TarePolicy(TarePolicyConfig config) : config_(std::move(config)) {
  ffi::EnsureAbiMatch();
  const LtExploreTareConfig c_cfg = ffi::ToTareConfig(config_);
  LtExploreTareHandle* raw = lt_explore_tare_create(&c_cfg);
  if (raw == nullptr) {
    const char* err = lt_explore_last_error();
    throw std::invalid_argument(err != nullptr && err[0] != '\0'
                                    ? err
                                    : "invalid TARE policy configuration");
  }
  impl_ = std::make_unique<Impl>(raw);
}

TarePolicy::~TarePolicy() = default;
TarePolicy::TarePolicy(TarePolicy&&) noexcept = default;
TarePolicy& TarePolicy::operator=(TarePolicy&&) noexcept = default;

const char* TarePolicy::name() const {
  return lt_explore_tare_name();
}

ExploreDecision TarePolicy::plan(const ExploreInput& input) {
  return plan(input, {});
}

ExploreDecision TarePolicy::plan(
    const ExploreInput& input,
    const ExploreCancelCheck& external_cancel) {
  std::vector<LtExplorePose2D> visited;
  visited.reserve(input.visited_goals.size());
  for (const Pose2D& pose : input.visited_goals) {
    visited.push_back(ffi::ToPose(pose));
  }
  const LtExploreInputView c_input = ffi::ToInputView(input, visited);
  LtExploreDecisionSummary summary{};
  const int32_t rc = lt_explore_tare_plan(
      impl_->handle,
      &c_input,
      external_cancel ? &ffi::CancelTrampoline : nullptr,
      external_cancel ? &external_cancel : nullptr,
      &summary);

  ExploreDecision decision;
  if (rc != LT_EXPLORE_OK) {
    decision.reason = "tare_plan_ffi_error";
    decision.diagnostics.phase = "rejected";
    return decision;
  }

  decision.has_goal = summary.has_goal != 0U;
  decision.done = summary.done != 0U;
  decision.goal_x = summary.goal_x;
  decision.goal_y = summary.goal_y;
  decision.goal_z = summary.goal_z;
  decision.goal_yaw = summary.goal_yaw;
  decision.reason = summary.reason;
  decision.diagnostics = ffi::FromDiagnostics(
      summary.diagnostics, input.map.frame_id, input.map.session_id, input.map.map_id);

  if (summary.candidate_count > 0U) {
    std::vector<LtExploreCandidate> cands(summary.candidate_count);
    const int64_t copied =
        lt_explore_tare_copy_last_candidates(impl_->handle, cands.data(), cands.size());
    if (copied > 0) {
      decision.candidates.reserve(static_cast<std::size_t>(copied));
      for (int64_t i = 0; i < copied; ++i) {
        decision.candidates.push_back(ffi::FromCandidate(cands[static_cast<std::size_t>(i)]));
      }
    }
  }
  if (summary.route_count > 0U) {
    std::vector<LtExplorePose2D> route(summary.route_count);
    const int64_t copied =
        lt_explore_tare_copy_last_route(impl_->handle, route.data(), route.size());
    if (copied > 0) {
      decision.route.reserve(static_cast<std::size_t>(copied));
      for (int64_t i = 0; i < copied; ++i) {
        decision.route.push_back(ffi::FromPose(route[static_cast<std::size_t>(i)]));
      }
    }
  }
  return decision;
}

TareDecision TarePolicy::select(
    const Grid2D& grid,
    const Pose2D& robot,
    const std::vector<Pose2D>& visited_goals) {
  ExploreInput input;
  input.exploration_grid = grid;
  input.robot_pose = robot;
  input.visited_goals = visited_goals;
  input.stamp_s = static_cast<double>(++legacy_generation_);
  input.map_frame = "map";
  input.map.frame_id = "map";
  input.map.session_id = "in_process";
  input.map.reset_epoch = 1U;
  input.map.generation = legacy_generation_;
  input.map.live = true;
  return plan(input);
}

void TarePolicy::reset() {
  if (impl_ && impl_->handle != nullptr) {
    lt_explore_tare_reset(impl_->handle);
  }
  legacy_generation_ = 0U;
}

ExploreDiagnostics TarePolicy::diagnostics() const {
  LtExploreDiagnostics diag{};
  char frame_buf[256]{};
  char session_buf[256]{};
  char map_buf[256]{};
  if (impl_ && impl_->handle != nullptr) {
    lt_explore_tare_diagnostics(impl_->handle, &diag);
    lt_explore_tare_diagnostics_strings(
        impl_->handle,
        frame_buf,
        sizeof(frame_buf),
        session_buf,
        sizeof(session_buf),
        map_buf,
        sizeof(map_buf));
  }
  return ffi::FromDiagnostics(diag, frame_buf, session_buf, map_buf);
}

}  // namespace lingtu::explore
