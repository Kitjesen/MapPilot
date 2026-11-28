#pragma once

#include <lingtu_explore_core.h>

#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include "explore_contract.hpp"
#include "tare_policy.hpp"

namespace lingtu::explore::ffi {

inline void EnsureAbiMatch() {
  static const bool kChecked = [] {
    if (lt_explore_core_abi_version() != LT_EXPLORE_CORE_ABI_VERSION ||
        lt_explore_tare_config_size() != sizeof(LtExploreTareConfig) ||
        lt_explore_input_view_size() != sizeof(LtExploreInputView) ||
        lt_explore_candidate_size() != sizeof(LtExploreCandidate) ||
        lt_explore_diagnostics_size() != sizeof(LtExploreDiagnostics)) {
      throw std::runtime_error("lingtu_explore_core_rs ABI mismatch");
    }
    return true;
  }();
  (void)kChecked;
}

inline std::uint8_t CancelTrampoline(const void* ctx) {
  const auto* fn = static_cast<const ExploreCancelCheck*>(ctx);
  if (fn == nullptr || !(*fn)) {
    return 0U;
  }
  try {
    return (*fn)() ? 1U : 0U;
  } catch (...) {
    return 1U;
  }
}

inline LtExploreGridView ToGridView(const Grid2D& grid) {
  LtExploreGridView view{};
  view.width = grid.width;
  view.height = grid.height;
  view.resolution = grid.resolution;
  view.origin_x = grid.origin_x;
  view.origin_y = grid.origin_y;
  view.cells = grid.cells.empty() ? nullptr : grid.cells.data();
  view.cells_len = grid.cells.size();
  return view;
}

inline LtExplorePose2D ToPose(const Pose2D& pose) {
  return LtExplorePose2D{pose.x, pose.y, pose.yaw};
}

inline Pose2D FromPose(const LtExplorePose2D& pose) {
  return Pose2D{pose.x, pose.y, pose.yaw};
}

inline LtExploreMapIdentityView ToIdentityView(const ExploreMapIdentity& id) {
  LtExploreMapIdentityView view{};
  view.frame_id = id.frame_id.empty() ? nullptr : id.frame_id.data();
  view.frame_id_len = id.frame_id.size();
  view.session_id = id.session_id.empty() ? nullptr : id.session_id.data();
  view.session_id_len = id.session_id.size();
  view.map_id = id.map_id.empty() ? nullptr : id.map_id.data();
  view.map_id_len = id.map_id.size();
  view.map_content_epoch = id.map_content_epoch;
  view.reset_epoch = id.reset_epoch;
  view.generation = id.generation;
  view.live = id.live ? 1U : 0U;
  return view;
}

inline LtExploreTareConfig ToTareConfig(const TarePolicyConfig& cfg) {
  LtExploreTareConfig out{};
  out.min_frontier_size = cfg.min_frontier_size;
  out.sensor_range_m = cfg.sensor_range_m;
  out.sensor_horizontal_fov_rad = cfg.sensor_horizontal_fov_rad;
  out.sensor_yaw_offset_rad = cfg.sensor_yaw_offset_rad;
  out.candidate_radius_m = cfg.candidate_radius_m;
  out.min_goal_distance_m = cfg.min_goal_distance_m;
  out.novelty_radius_m = cfg.novelty_radius_m;
  out.max_candidates = cfg.max_candidates;
  out.coverage_resolution_m = cfg.coverage_resolution_m;
  out.local_route_radius_m = cfg.local_route_radius_m;
  out.return_home_distance_m = cfg.return_home_distance_m;
  out.keypose_min_distance_m = cfg.keypose_min_distance_m;
  out.keypose_connect_distance_m = cfg.keypose_connect_distance_m;
  out.gain_weight = cfg.gain_weight;
  out.travel_weight = cfg.travel_weight;
  out.momentum_weight = cfg.momentum_weight;
  out.directed_progress_weight = cfg.directed_progress_weight;
  out.revisit_weight = cfg.revisit_weight;
  out.max_plan_time_ms = cfg.max_plan_time_ms;
  out.route_2opt_iterations = cfg.route_2opt_iterations;
  out.max_grid_cells = cfg.max_grid_cells;
  out.max_frontier_cells = cfg.max_frontier_cells;
  out.max_frontier_clusters = cfg.max_frontier_clusters;
  out.max_coverage_cells = cfg.max_coverage_cells;
  out.max_known_map_candidate_samples = cfg.max_known_map_candidate_samples;
  out.max_known_map_gain_checks_per_candidate = cfg.max_known_map_gain_checks_per_candidate;
  out.max_known_map_visibility_checks = cfg.max_known_map_visibility_checks;
  out.max_keyposes = cfg.max_keyposes;
  out.max_keypose_edges = cfg.max_keypose_edges;
  out.max_keypose_neighbor_links = cfg.max_keypose_neighbor_links;
  out.max_route_targets = cfg.max_route_targets;
  out.known_map_require_line_of_sight = cfg.known_map_require_line_of_sight ? 1U : 0U;
  out.return_home_when_done = cfg.return_home_when_done ? 1U : 0U;
  return out;
}

inline LtExploreInputView ToInputView(
    const ExploreInput& input,
    const std::vector<LtExplorePose2D>& visited_buf) {
  LtExploreInputView view{};
  view.exploration_grid = ToGridView(input.exploration_grid);
  if (input.live_observation_grid.has_value()) {
    view.live_observation_grid = ToGridView(*input.live_observation_grid);
    view.has_live_observation_grid = 1U;
  }
  view.robot_pose = ToPose(input.robot_pose);
  view.visited_goals = visited_buf.empty() ? nullptr : visited_buf.data();
  view.visited_goals_len = visited_buf.size();
  view.stamp_s = input.stamp_s;
  view.map_frame = input.map_frame.empty() ? nullptr : input.map_frame.data();
  view.map_frame_len = input.map_frame.size();
  if (input.directed_target.has_value()) {
    view.directed_target_x = input.directed_target->x;
    view.directed_target_y = input.directed_target->y;
    view.has_directed_target = 1U;
  }
  view.directed_intent_revision = input.directed_intent_revision;
  view.map = ToIdentityView(input.map);
  return view;
}

inline ExploreCandidate FromCandidate(const LtExploreCandidate& c) {
  ExploreCandidate out;
  out.x = c.x;
  out.y = c.y;
  out.z = c.z;
  out.yaw = c.yaw;
  out.score = c.score;
  out.distance_m = c.distance_m;
  out.frontier_size = c.frontier_size;
  out.covered_frontier_cells = c.covered_frontier_cells;
  out.route_cost_m = c.route_cost_m;
  out.revisit_penalty = c.revisit_penalty;
  out.cluster_id = c.cluster_id;
  return out;
}

inline ExploreDiagnostics FromDiagnostics(
    const LtExploreDiagnostics& d,
    const std::string& frame_id,
    const std::string& session_id,
    const std::string& map_id) {
  ExploreDiagnostics out;
  out.phase = d.phase;
  out.frame_id = frame_id;
  out.session_id = session_id;
  out.map_id = map_id;
  out.map_content_epoch = d.map_content_epoch;
  out.reset_epoch = d.reset_epoch;
  out.generation = d.generation;
  out.accepted_generation = d.accepted_generation;
  out.accepted_intent_revision = d.accepted_intent_revision;
  out.reachable_free_cells = d.reachable_free_cells;
  out.frontier_cells = d.frontier_cells;
  out.frontier_clusters = d.frontier_clusters;
  out.keypose_nodes = d.keypose_nodes;
  out.keypose_edges = d.keypose_edges;
  out.covered_cells = d.covered_cells;
  out.covered_reachable_cells = d.covered_reachable_cells;
  out.uncovered_reachable_cells = d.uncovered_reachable_cells;
  out.route_targets = d.route_targets;
  out.reset_count = d.reset_count;
  out.coverage_ratio = d.coverage_ratio;
  out.route_length_m = d.route_length_m;
  out.planning_time_ms = d.planning_time_ms;
  out.state_committed = d.state_committed != 0U;
  return out;
}

}  // namespace lingtu::explore::ffi
