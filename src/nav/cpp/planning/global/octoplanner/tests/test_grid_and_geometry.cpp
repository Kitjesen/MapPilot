#include "planner.hpp"
#include "mls_backend.hpp"
#include "lingtu/maps/no_go.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace global_planner {

using mls::SurfaceCell;

static PlannerConfig gridFixtureConfig() {
  PlannerConfig config;
  config.body_collision = false;
  config.surface_closing_radius_m = 0.0;
  config.search_resolution_m = 0.0;
  config.max_iterations = 250000;
  config.snap_search_radius_cells = 8;
  config.terminal_goal_tolerance_m = std::numeric_limits<double>::infinity();
  config.terminal_goal_xy_tolerance_m = std::numeric_limits<double>::infinity();
  config.terminal_goal_z_tolerance_m = std::numeric_limits<double>::infinity();
  config.preblocked_costmap_weight = 1.5;
  config.floor_change_penalty = 4.0;
  config.obstacle_clearance_radius_cells = 4;
  config.obstacle_clearance_weight = 2.0;
  return config;
}

struct OctoPlannerGridQueryTest {
  static void supportedStartCannotAttachAcrossMissingGround() {
    auto config = gridFixtureConfig();
    config.robot_radius = .32;
    config.body_clearance_below_m = .05;
    config.body_clearance_above_m = .35;
    config.support_height_m = .435;
    config.support_height_tolerance_m = .1;
    config.max_slope = .5773502691896257;
    config.ground_support = true;
    config.direct_support_only = true;
    config.snap_search_radius_cells = 24;
    config.enable_preblocked_costmap = false;
    config.obstacle_clearance_radius_cells = 0;
    const PointPose start{.05, .05, .535}, goal{2.25, .05, .535};
    for (bool gap : {true, false}) {
      std::vector<SurfaceCell> cells;
      for (int x = -6; x <= 35; ++x)
        for (int y = -6; y <= 6; ++y)
          if (!gap || x <= 5 || x >= 14) cells.push_back({x, y, 0});
      OctoPlanner3D planner;
      planner.setConfig(config);
      planner.setOccupiedCells(cells, {}, 0.1);
      if (!planner.hasSurfaceSupport(start) || !planner.hasSurfaceSupport(goal))
        throw std::runtime_error("start-gap fixture lost its observed endpoint support");
      if (planner.hasSurfaceSupport({1.05, .05, .535}) == gap)
        throw std::runtime_error("start-gap fixture has unexpected intermediate support");
      planner.makePlan(start, goal);
      std::vector<PointPose> path;
      planner.getPlannerResults(path);
      if (gap && !path.empty())
        throw std::runtime_error("supported start attached across an 80 cm missing-ground gap");
      if (!gap && path.empty())
        throw std::runtime_error("continuous observed ground lost its valid start connection");
    }
  }

  static void supportedRouteTurnsInsideAnLShapedFloor() {
    std::vector<SurfaceCell> cells;
    for (int x = -10; x <= 10; ++x)
      for (int y = -10; y <= 10; ++y)
        if (y <= 0 || x <= -3) cells.push_back({x, y, 0});
    auto config = gridFixtureConfig();
    config.robot_radius = .01;
    config.body_clearance_below_m = config.body_clearance_above_m = .05;
    config.support_height_m = .4;
    config.support_height_tolerance_m = .05;
    config.direct_support_only = true;
    config.enable_preblocked_costmap = false;
    config.obstacle_clearance_radius_cells = 0;
    config.snap_search_radius_cells = 0;
    OctoPlanner3D planner;
    planner.setConfig(config);
    planner.setOccupiedCells(cells, {}, 0.1);
    planner.makePlan({.45, -.25, .50}, {-.55, .65, .50});
    std::vector<PointPose> path;
    planner.getPlannerResults(path);
    if (path.empty()) throw std::runtime_error("L-shaped supported floor lost its valid connection");
    for (const auto& point : path) {
      if (!planner.hasSurfaceSupport(point))
        throw std::runtime_error("route cut across the unsupported corner of an L-shaped floor");
    }
  }

  static void temporaryObstacleDoesNotCrossObservedFloor() {
    std::vector<SurfaceCell> cells;
    for (int x = -8; x <= 8; ++x)
      for (int y = -8; y <= 8; ++y) {
        cells.push_back({x, y, -7});
        cells.push_back({x, y, 13});
      }
    auto config = gridFixtureConfig();
    config.robot_radius = .155;
    config.support_height_m = .35;
    config.support_height_tolerance_m = .05;
    config.body_clearance_below_m = config.body_clearance_above_m = .10;
    OctoPlanner3D planner;
    planner.setConfig(config);
    planner.setOccupiedCells(cells, {}, 0.05);
    ExternalBlockedRegion blocked;
    blocked.center = {.025, .025, .025};
    blocked.radius_xy_m = .1;
    blocked.min_z = 0.0;
    blocked.max_z = .05;
    planner.setExternalPreblockedRegions({blocked});
    if (!planner.isExternalPreblockedAt(.025, .025, .025) ||
        planner.isExternalPreblockedAt(.025, .025, 1.025))
      throw std::runtime_error("temporary obstacle missed its level or crossed an observed floor");
    if (planner.noGoIntersects({-.1, .025, .025}, {.1, .025, .025}, .155))
      throw std::runtime_error("empty no-go list reported an intersection");
    planner.setNoGoRegions(std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(
        std::vector<lingtu::maps::NoGoRegion>{{"box", {-.05, -.05, -.05}, {.05, .05, .1}}}));
    if (!planner.noGoIntersects({-.2, 0, .025}, {.2, 0, .025}, .155) ||
        planner.noGoIntersects({-.2, 0, 1.025}, {.2, 0, 1.025}, .155))
      throw std::runtime_error("no-go region check failed layer isolation");
  }

  static void stepTransitionsKeepObservedSupportAndBodyClearance() {
    const auto map = [](bool gap = false, bool unknown_gap = false, bool wall = false,
                        int rise_cells = 4) {
      std::vector<SurfaceCell> cells;
      for (int x = -16; x <= 16; ++x)
        for (int y = -8; y <= 8; ++y) {
          const bool missing = x >= -1 && x <= 1;
          if (unknown_gap && missing) continue;
          const int floor = gap && missing ? -15 : (x < 0 ? -7 : -7 + rise_cells);
          cells.push_back({x, y, floor});
          if (wall && x == 0)
            for (int z = -2; z <= 9; ++z) cells.push_back({x, y, z});
        }
      return cells;
    };
    auto config = gridFixtureConfig();
    config.robot_radius = .155;
    config.support_height_m = .35;
    config.support_height_tolerance_m = .05;
    config.body_clearance_below_m = config.body_clearance_above_m = .10;
    config.direct_support_only = true;
    config.max_step_height = .25;
    config.max_slope = 0.0;
    config.snap_search_radius_cells = 0;
    config.max_iterations = 5000;
    OctoPlanner3D planner;
    planner.setConfig(config);
    planner.setOccupiedCells(map(), {}, 0.05);
    const PointPose lower{-.225, .025, .05}, upper{.225, .025, .25};
    if (!planner.hasSurfaceSupport(lower) || !planner.hasSurfaceSupport(upper))
      throw std::runtime_error("observed 20 cm step fixture lost endpoint support");
    for (bool reverse : {false, true}) {
      const auto start = reverse ? upper : lower, goal = reverse ? lower : upper;
      planner.makePlan(start, goal);
      std::vector<PointPose> path;
      planner.getPlannerResults(path);
      if (path.empty() || !planner.searchInfo().used_surface_graph)
        throw std::runtime_error("prepared surface graph missed a permitted 20 cm step");
      for (std::size_t i = 1; i < path.size(); ++i)
        if (!planner.metricConnectionWithinLimits(path[i - 1], path[i]))
          throw std::runtime_error("prepared step route exceeded metric step/slope limits");
    }
    for (const auto& blocked : {map(true), map(false, true), map(false, false, true)}) {
      planner.setOccupiedCells(blocked, {}, 0.05);
      planner.makePlan(lower, upper);
      std::vector<PointPose> blocked_path;
      planner.getPlannerResults(blocked_path);
      if (!blocked_path.empty())
        throw std::runtime_error("surface graph crossed a drop, unknown gap or wall");
    }
    config.max_step_height = .15;
    planner.setConfig(config);
    planner.setOccupiedCells(map(), {}, 0.05);
    planner.makePlan(lower, upper);
    std::vector<PointPose> step_limited;
    planner.getPlannerResults(step_limited);
    if (!step_limited.empty()) throw std::runtime_error("step limit was bypassed");
  }

  static void pcdBoundsAndSliceContainBoundaryCells() {
    const auto path = std::filesystem::temp_directory_path() /
        ("lingtu-octo-bounds-" +
         std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".pcd");
    {
      std::ofstream out(path, std::ios::binary | std::ios::trunc);
      out << "VERSION 0.7\nFIELDS x y z\nSIZE 8 8 8\nTYPE F F F\nCOUNT 1 1 1\nDATA ascii\n";
      for (double x : {0.05, 0.15, 0.30}) {
        for (double y : {0.05, 0.15, 0.30}) {
          out << x << ' ' << y << " 0.0\n";
        }
      }
      if (!out) throw std::runtime_error("failed to write PCD boundary fixture");
    }

    auto config = gridFixtureConfig();
    config.body_collision = false;
    config.ground_support = true;
    config.direct_support_only = true;
    config.support_height_m = 0.0;
    OctoPlanner3D planner;
    planner.setConfig(config);
    planner.setPcdMap(path.string(), 0.10);
    std::error_code ec;
    std::filesystem::remove(path, ec);

    double min_x = 0.0, min_y = 0.0, min_z = 0.0, max_x = 0.0, max_y = 0.0, max_z = 0.0;
    if (!planner.mapMetricBounds(min_x, min_y, min_z, max_x, max_y, max_z)) {
      throw std::runtime_error("PCD map bounds unavailable");
    }
    if (std::abs(min_x - 0.0) > 1e-9 || std::abs(max_x - 0.30) > 1e-9 ||
        std::abs(min_z - (-0.10)) > 1e-9) {
      throw std::runtime_error("PCD snapped metric bounds disagreed with voxelization");
    }
    const auto surfaces = planner.artifact()->rust_graph->surfaces();
    if (surfaces.observed.size() != 9U) {
      throw std::runtime_error("unexpected PCD observed surface count");
    }
    for (const auto& cell : surfaces.observed) {
      if (!planner.isInsideMetricBounds({cell.x, cell.y, cell.z})) {
        throw std::runtime_error("occupied PCD voxel center fell outside metric_bounds_");
      }
    }
    const auto slice = planner.projectPlanningSlice(0.05);
    if (!slice.available || slice.cols != 3 || slice.rows != 3) {
      throw std::runtime_error("planning slice dropped boundary column at max_x=0.30");
    }
    for (std::uint8_t v : slice.cells) {
      if (v != 1U) throw std::runtime_error("boundary PCD column was not walkable in slice");
    }
  }
};

}  // namespace global_planner

namespace {

int runGridSmoke() {
  try {
    global_planner::OctoPlannerGridQueryTest::supportedStartCannotAttachAcrossMissingGround();
    global_planner::OctoPlannerGridQueryTest::supportedRouteTurnsInsideAnLShapedFloor();
    global_planner::OctoPlannerGridQueryTest::temporaryObstacleDoesNotCrossObservedFloor();
    global_planner::OctoPlannerGridQueryTest::stepTransitionsKeepObservedSupportAndBodyClearance();
    global_planner::OctoPlannerGridQueryTest::pcdBoundsAndSliceContainBoundaryCells();
    std::cout << "surface query, policy and step boundary checks passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}

}  // namespace

namespace suite_slice {

namespace {

unsigned cell(const global_planner::OctoPlanner3D::PlanningSlice& slice, double x, double y) {
  const int col = static_cast<int>(std::floor((x - slice.origin.x) / slice.resolution));
  const int row = static_cast<int>(std::floor((y - slice.origin.y) / slice.resolution));
  return slice.cells.at(static_cast<std::size_t>(row) * slice.cols + col);
}

void expect(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

}  // namespace

int run() {
  try {
    std::vector<global_planner::mls::SurfaceCell> cells;
    for (int x = -10; x <= 10; ++x) {
      for (int y = -10; y <= 10; ++y) {
        if (!(x >= -8 && x <= -4 && y >= -8 && y <= -4)) cells.push_back({x, y, -1});
        cells.push_back({x, y, 9});
      }
    }
    for (int y = -3; y <= 3; ++y) cells.push_back({4, y, 0});
    cells.push_back({-2, 5, 1});

    global_planner::PlannerConfig config;
    config.body_collision = true;
    config.robot_radius = 0.2;
    config.support_depth_cells = 1;
    config.direct_support_only = true;
    config.ground_support = true;
    config.max_step_height = 0.0;
    global_planner::OctoPlanner3D planner;
    planner.setConfig(config);
    planner.setOccupiedCells(cells, {}, 0.2);

    const auto lower = planner.projectPlanningSlice(0.1);
    expect(lower.available, "flat floor projection unavailable");
    expect(lower.cells.size() == static_cast<std::size_t>(lower.rows * lower.cols),
           "projection omitted unchecked cells");
    expect(cell(lower, -0.3, 0.1) == 1U, "supported floor was not allowed");
    expect(cell(lower, 0.9, 0.1) == 2U, "body obstacle was not marked blocked");
    expect(cell(lower, -0.3, 1.1) == 2U, "overhead body collision was not marked blocked");
    expect(cell(lower, -1.3, -1.3) == 0U, "missing ground support was marked walkable");

    const auto upper = planner.projectPlanningSlice(2.1);
    expect(upper.available && cell(upper, -1.3, -1.3) == 1U,
           "upper-floor fixture did not provide supported floor");
    expect(cell(lower, -1.3, -1.3) == 0U && upper.origin.z > lower.origin.z + 1.5,
           "projection merged the upper floor into the lower floor");

    const auto limited = planner.projectPlanningSlice(0.1, 4U);
    expect(!limited.available && limited.cells.empty() && limited.rows == 0 && limited.cols == 0,
           "oversized grid was downsampled into apparently checked space");

    planner.setCancelCheck([] { return true; });
    const auto cancelled = planner.projectPlanningSlice(0.1);
    expect(!cancelled.available && cancelled.cells.empty(), "partial cancelled grid was published");

    // Regression: high_z / low_z floor(+1e-9) and negative-bound slice indexing.
    {
      std::vector<global_planner::mls::SurfaceCell> body_cells;
      for (int x = -4; x <= 4; ++x) {
        for (int y = -4; y <= 4; ++y) body_cells.push_back({x, y, -3});
      }
      // At r=0.05, reference_z=0.0, above=0.35: 0.35/0.05 = 6.999999999999999 -> high_z=7.
      body_cells.push_back({0, 0, 7});
      global_planner::PlannerConfig cfg;
      cfg.body_collision = true;
      cfg.ground_support = false;
      cfg.robot_radius = 0.04;
      cfg.support_height_m = 0.35;
      cfg.body_clearance_below_m = 0.05;
      cfg.body_clearance_above_m = 0.35;
      global_planner::OctoPlanner3D p;
      p.setConfig(cfg);
      p.setOccupiedCells(body_cells, {}, 0.05);
      const auto high_slice = p.projectPlanningSlice(0.0);
      expect(high_slice.available && cell(high_slice, 0.125, 0.025) == 1U,
             "high_z fixture was unexpectedly blocked away from obstacle");
      expect(cell(high_slice, 0.025, 0.025) == 2U,
             "high_z under-rounded 0.35/0.05 to 6 and missed obstacle at z=7");

      // At r=0.05, reference_z=0.35, below=0.20: (0.35-0.20)/0.05 = 2.999999999999999 -> low_z=3.
      // An obstacle in cell z=2 ([0.10, 0.15)) lies below reference_z - below and must stay clear,
      // while an obstacle at z=3 ([0.15, 0.20)) must block.
      std::vector<global_planner::mls::SurfaceCell> low_cells;
      for (int x = -4; x <= 4; ++x) {
        for (int y = -4; y <= 4; ++y) low_cells.push_back({x, y, 2});
      }
      low_cells.push_back({2, 0, 3});
      cfg.body_clearance_below_m = 0.20;
      p.setConfig(cfg);
      p.setOccupiedCells(low_cells, {}, 0.05);
      const auto low_slice = p.projectPlanningSlice(0.35);
      expect(low_slice.available && cell(low_slice, 0.025, 0.025) == 1U,
             "low_z under-rounded (0.35-0.20)/0.05 to 2 and falsely collided with z=2");
      expect(cell(low_slice, 0.125, 0.025) == 2U,
             "low_z missed obstacle at exact boundary cell z=3");

      // Negative cell bounds where k*r/r drifts below k (-197*0.1/0.1 = -197.00000000000003).
      std::vector<global_planner::mls::SurfaceCell> neg_cells;
      for (int x = -197; x <= -160; ++x) {
        for (int y = 0; y <= 2; ++y) neg_cells.push_back({x, y, -1});
      }
      cfg.body_collision = false;
      p.setConfig(cfg);
      p.setOccupiedCells(neg_cells, {}, 0.10);
      const auto neg_slice = p.projectPlanningSlice(0.05);
      expect(neg_slice.available && neg_slice.cols == 38 && neg_slice.rows == 3,
             "negative metric bounds drifted slice column count");
    }

    // Batched FFI + no-go + external-preblocked parity against cell-by-cell reference.
    {
      auto no_go = std::make_shared<std::vector<lingtu::maps::NoGoRegion>>(
          std::vector<lingtu::maps::NoGoRegion>{
              {"lower_box", {-0.55, -0.35, -0.1}, {-0.15, 0.25, 0.45}},
              {"upper_box", {-0.55, -0.35, 1.8}, {-0.15, 0.25, 2.5}},
          });
      global_planner::ExternalBlockedRegion temp_lower{};
      temp_lower.center = {0.3, -0.5, 0.1};
      temp_lower.radius_xy_m = 0.25;
      temp_lower.min_z = -0.1;
      temp_lower.max_z = 0.4;
      global_planner::ExternalBlockedRegion temp_upper{};
      temp_upper.center = {0.3, 0.7, 2.1};
      temp_upper.radius_xy_m = 0.25;
      temp_upper.min_z = 1.9;
      temp_upper.max_z = 2.4;

      global_planner::PlannerConfig parity_cfg;
      parity_cfg.body_collision = true;
      parity_cfg.robot_radius = 0.22;
      parity_cfg.body_offset_m = 0.05;
      parity_cfg.support_height_m = 0.0;
      parity_cfg.body_clearance_below_m = 0.05;
      parity_cfg.body_clearance_above_m = 0.35;
      parity_cfg.ground_support = true;
      parity_cfg.direct_support_only = true;
      parity_cfg.max_step_height = 0.0;

      global_planner::OctoPlanner3D p;
      p.setConfig(parity_cfg);
      p.setOccupiedCells(cells, {}, 0.2);
      p.setNoGoRegions(no_go);
      p.setExternalPreblockedRegions({temp_lower, temp_upper});

      const double ref_z = 0.1;
      const auto got = p.projectPlanningSlice(ref_z);
      expect(got.available, "batched parity slice unavailable");
      const double r = got.resolution;
      const double below = 0.0;
      const double above = std::max(r, parity_cfg.body_clearance_below_m + parity_cfg.body_clearance_above_m);
      const int low_z = static_cast<int>(std::floor((ref_z - below) / r + 1e-9));
      const int high_z = static_cast<int>(std::floor((ref_z + above) / r + 1e-9));
      const int radius_cells = std::max(0, static_cast<int>(std::ceil(parity_cfg.robot_radius / r - 1e-9)));
      const double radius_sq = parity_cfg.robot_radius * parity_cfg.robot_radius;
      const double reach = parity_cfg.robot_radius + parity_cfg.body_offset_m;
      const int min_gx = static_cast<int>(std::floor((got.origin.x + 0.5 * r) / r));
      const int min_gy = static_cast<int>(std::floor((got.origin.y + 0.5 * r) / r));
      const int ref_gz = static_cast<int>(std::floor(ref_z / r));
      const auto& graph = *p.artifact()->rust_graph;

      for (int row = 0; row < got.rows; ++row) {
        for (int col = 0; col < got.cols; ++col) {
          const int gx = min_gx + col;
          const int gy = min_gy + row;
          const double cx = (static_cast<double>(gx) + 0.5) * r;
          const double cy = (static_cast<double>(gy) + 0.5) * r;
          bool blocked = false;
          for (const auto& reg : *no_go) {
            if (lingtu::maps::SweptCylinderIntersectsNoGo(
                    reg, {cx, cy, ref_z}, {cx, cy, ref_z}, reach, below, above)) {
              blocked = true;
              break;
            }
          }
          if (!blocked) {
            for (const auto& reg : {temp_lower, temp_upper}) {
              if (ref_z + above < reg.min_z || ref_z - below > reg.max_z) continue;
              const double lim = reg.radius_xy_m + reach;
              if (std::abs(cx - reg.center.x) <= lim && std::abs(cy - reg.center.y) <= lim) {
                blocked = true;
                break;
              }
            }
          }
          if (!blocked && graph.occupied(gx, gy, ref_gz, ref_gz)) blocked = true;
          if (!blocked) {
            for (int dx = -radius_cells; dx <= radius_cells && !blocked; ++dx) {
              for (int dy = -radius_cells; dy <= radius_cells && !blocked; ++dy) {
                if ((dx * r) * (dx * r) + (dy * r) * (dy * r) > radius_sq + 1e-9) continue;
                if (graph.occupied(gx + dx, gy + dy, low_z, high_z)) blocked = true;
              }
            }
          }
          const bool supported = graph.height(cx, cy, ref_z, r, r).has_value();
          const std::uint8_t expected = (!blocked && supported) ? 1U : (blocked ? 2U : 0U);
          if (got.cells[static_cast<std::size_t>(row) * got.cols + col] != expected) {
            throw std::runtime_error("batched projectPlanningSlice differed from cell-by-cell reference");
          }
        }
      }
    }

    std::cout << "planning slice floor, obstacle, missing support, floor separation and limits passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}

}  // namespace suite_slice

int main() {
  if (const int rc = runGridSmoke(); rc != 0) return rc;
  if (const int rc = suite_slice::run(); rc != 0) return rc;
  return 0;
}
