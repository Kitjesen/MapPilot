#include "semantic_views.hpp"

#include <memory>
#include <stdexcept>
#include <vector>

#include "explore_ffi_bridge.hpp"

namespace lingtu::explore {

SemanticViewProposals ProposeSemanticViews(
    const ExploreInput& input,
    const std::vector<double>& reference_heights_m,
    const SemanticSearchHistory& history,
    TarePolicyConfig config,
    const ExploreCancelCheck& cancel) {
  ffi::EnsureAbiMatch();

  const std::vector<LtExplorePose2D> empty_visited;
  const LtExploreInputView c_input = ffi::ToInputView(input, empty_visited);
  const LtExploreMapIdentityView c_hist_map = ffi::ToIdentityView(history.map);
  std::vector<LtExploreCameraView> c_views;
  c_views.reserve(history.views.size());
  for (const CameraSearchView& view : history.views) {
    c_views.push_back(LtExploreCameraView{
        ffi::ToPose(view.pose),
        view.range_m,
        view.horizontal_fov_rad,
    });
  }
  const LtExploreTareConfig c_cfg = ffi::ToTareConfig(config);

  LtExploreSemanticResultHandle* raw = nullptr;
  const int32_t rc = lt_explore_propose_semantic_views(
      &c_input,
      reference_heights_m.empty() ? nullptr : reference_heights_m.data(),
      reference_heights_m.size(),
      &c_hist_map,
      c_views.empty() ? nullptr : c_views.data(),
      c_views.size(),
      &c_cfg,
      cancel ? &ffi::CancelTrampoline : nullptr,
      cancel ? &cancel : nullptr,
      &raw);
  if (rc == LT_EXPLORE_ERR_INVALID_ARG) {
    const char* err = lt_explore_last_error();
    throw std::invalid_argument(err != nullptr && err[0] != '\0'
                                    ? err
                                    : "invalid TARE policy configuration");
  }

  std::unique_ptr<LtExploreSemanticResultHandle, decltype(&lt_explore_semantic_result_destroy)>
      handle(raw, &lt_explore_semantic_result_destroy);
  SemanticViewProposals result;
  if (rc != LT_EXPLORE_OK || !handle) {
    result.reason = "semantic_views_ffi_error";
    result.diagnostics.phase = "rejected";
    return result;
  }

  LtExploreSemanticSummary summary{};
  if (lt_explore_semantic_result_summary(handle.get(), &summary) != LT_EXPLORE_OK) {
    result.reason = "semantic_views_ffi_error";
    result.diagnostics.phase = "rejected";
    return result;
  }

  result.reason = summary.reason;
  result.geometry_exhausted = summary.geometry_exhausted != 0U;
  if (summary.map_valid != 0U) {
    result.map = input.map;
    result.diagnostics = ffi::FromDiagnostics(
        summary.diagnostics, input.map.frame_id, input.map.session_id, input.map.map_id);
  } else {
    result.diagnostics = ffi::FromDiagnostics(summary.diagnostics, "", "", "");
  }

  if (summary.candidate_count > 0U) {
    std::vector<LtExploreCandidate> cands(summary.candidate_count);
    const int64_t copied =
        lt_explore_semantic_result_copy_candidates(handle.get(), cands.data(), cands.size());
    if (copied > 0) {
      result.candidates.reserve(static_cast<std::size_t>(copied));
      for (int64_t i = 0; i < copied; ++i) {
        result.candidates.push_back(ffi::FromCandidate(cands[static_cast<std::size_t>(i)]));
      }
    }
  }
  return result;
}

}  // namespace lingtu::explore
