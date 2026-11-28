#include "frontier.hpp"

#include <memory>
#include <utility>

#include "explore_ffi_bridge.hpp"

namespace lingtu::explore::detail {

bool WorldToCell(const Grid2D& grid, double x, double y, Cell* out) {
  if (out == nullptr) {
    return false;
  }
  const LtExploreGridView view = ffi::ToGridView(grid);
  LtExploreCell cell{};
  if (lt_explore_world_to_cell(&view, x, y, &cell) != 1) {
    return false;
  }
  out->row = cell.row;
  out->col = cell.col;
  return true;
}

std::pair<double, double> CellToWorld(const Grid2D& grid, int row, int col) {
  const LtExploreGridView view = ffi::ToGridView(grid);
  double x = 0.0;
  double y = 0.0;
  lt_explore_cell_to_world(&view, row, col, &x, &y);
  return {x, y};
}

bool HasFreeLineOfSight(const Grid2D& grid, const Pose2D& from, const Pose2D& to) {
  const LtExploreGridView view = ffi::ToGridView(grid);
  const LtExplorePose2D c_from = ffi::ToPose(from);
  const LtExplorePose2D c_to = ffi::ToPose(to);
  return lt_explore_has_free_los(&view, &c_from, &c_to) == 1;
}

FrontierAnalysis AnalyzeFrontiers(
    const Grid2D& grid,
    const Pose2D& robot,
    int min_frontier_size,
    std::size_t max_frontier_cells,
    std::size_t max_frontier_clusters,
    const ExploreCancelCheck& cancel) {
  ffi::EnsureAbiMatch();
  FrontierAnalysis result;
  const LtExploreGridView view = ffi::ToGridView(grid);
  const LtExplorePose2D c_robot = ffi::ToPose(robot);
  std::unique_ptr<LtExploreFrontierResultHandle, decltype(&lt_explore_frontier_result_destroy)>
      handle(
          lt_explore_analyze_frontiers(
              &view,
              &c_robot,
              min_frontier_size,
              max_frontier_cells,
              max_frontier_clusters,
              cancel ? &ffi::CancelTrampoline : nullptr,
              cancel ? &cancel : nullptr),
          &lt_explore_frontier_result_destroy);
  if (!handle) {
    result.reason = "frontier_analysis_failed";
    return result;
  }

  LtExploreFrontierSummary summary{};
  if (lt_explore_frontier_result_summary(handle.get(), &summary) != LT_EXPLORE_OK) {
    result.reason = "frontier_analysis_failed";
    return result;
  }
  result.valid = summary.valid != 0U;
  result.resource_limited = summary.resource_limited != 0U;
  result.reason = summary.reason;
  result.robot_cell = {summary.robot_cell.row, summary.robot_cell.col};
  result.reachable_free_cells = summary.reachable_free_cells;
  result.frontier_cells = summary.frontier_cells;

  if (summary.cell_count > 0U) {
    result.reachable.resize(summary.cell_count);
    result.travel_distance_m.resize(summary.cell_count);
    lt_explore_frontier_result_copy_maps(
        handle.get(),
        result.reachable.data(),
        result.reachable.size(),
        result.travel_distance_m.data(),
        result.travel_distance_m.size());
  }

  result.clusters.reserve(summary.cluster_count);
  std::vector<LtExploreCell> cell_buf;
  for (std::size_t i = 0; i < summary.cluster_count; ++i) {
    LtExploreFrontierClusterMeta meta{};
    if (lt_explore_frontier_result_cluster_meta(handle.get(), i, &meta) != LT_EXPLORE_OK) {
      break;
    }
    FrontierCluster cluster;
    cluster.id = meta.id;
    cluster.centroid = {meta.centroid.row, meta.centroid.col};
    cell_buf.resize(meta.cell_count);
    if (meta.cell_count > 0U &&
        lt_explore_frontier_result_copy_cluster_cells(
            handle.get(), i, cell_buf.data(), cell_buf.size()) == LT_EXPLORE_OK) {
      cluster.cells.reserve(meta.cell_count);
      for (const LtExploreCell& c : cell_buf) {
        cluster.cells.push_back({c.row, c.col});
      }
    }
    result.clusters.push_back(std::move(cluster));
  }
  return result;
}

}  // namespace lingtu::explore::detail
