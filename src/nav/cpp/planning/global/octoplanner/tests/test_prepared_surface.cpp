#include "octoplanner3d_core.hpp"
#include "planner.hpp"
#include "mls_backend.hpp"
#include "lingtu/maps/no_go.hpp"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace r = octoplanner3d::runtime;

namespace {

void require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}

std::vector<global_planner::mls::SurfaceCell> fixture(bool closed_wall) {
  std::vector<global_planner::mls::SurfaceCell> cells;
  for (int x = -24; x < 24; ++x) {
    for (int y = -14; y < 14; ++y) {
      cells.push_back({x, y, -1});
      cells.push_back({x, y, 39});
      if (x == 0 && (closed_wall || y < 0)) {
        for (int z = 0; z < 16; ++z) cells.push_back({x, y, z});
      }
    }
  }
  return cells;
}

void writeAsciiPcd(const std::filesystem::path& path,
                   const std::vector<std::array<double, 3>>& points) {
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  out << "# .PCD v0.7 - Point Cloud Data file format\n"
      << "VERSION 0.7\n"
      << "FIELDS x y z\n"
      << "SIZE 4 4 4\n"
      << "TYPE F F F\n"
      << "COUNT 1 1 1\n"
      << "WIDTH " << points.size() << "\n"
      << "HEIGHT 1\n"
      << "VIEWPOINT 0 0 0 1 0 0 0\n"
      << "POINTS " << points.size() << "\n"
      << "DATA ascii\n";
  for (const auto& p : points) {
    out << p[0] << ' ' << p[1] << ' ' << p[2] << '\n';
  }
  require(static_cast<bool>(out), "cannot write PCD fixture");
}

bool sameResult(const r::PlanResult& a, const r::PlanResult& b) {
  if (!a.ok || !b.ok || a.path.size() != b.path.size()) return false;
  for (std::size_t i = 0; i < a.path.size(); ++i) {
    if (std::abs(a.path[i].x - b.path[i].x) > 1e-6 ||
        std::abs(a.path[i].y - b.path[i].y) > 1e-6 ||
        std::abs(a.path[i].z - b.path[i].z) > 1e-6) {
      return false;
    }
  }
  return true;
}

}  // namespace

namespace global_planner {

struct OctoPlannerGridQueryTest {
  static void checkPreparedArtifact(OctoPlanner3D& planner) {
    require(planner.artifact() && planner.artifact()->rust_graph,
            "prepared Rust MLS graph is missing");
    const auto surfaces = planner.artifact()->rust_graph->surfaces();
    require(!surfaces.observed.empty() || !surfaces.inferred.empty(),
            "Rust MLS artifact has no prepared surface");
  }

  static void checkQueryReuse(OctoPlanner3D& planner, const PlannerConfig& config) {
    const auto prepared = planner.artifact_->rust_graph;
    auto query_config = config;
    query_config.max_iterations = 12000;
    query_config.snap_search_radius_cells = 10;
    query_config.terminal_goal_tolerance_m = .12;
    query_config.same_floor_preference = false;
    planner.setConfig(query_config);
    require(planner.artifact_->rust_graph == prepared,
            "query-only changes rebuilt the prepared Rust artifact");
  }

  static void checkBodyHeight(OctoPlanner3D& planner) {
    const PointPose from{-.5, 0, .35};
    const PointPose to{-.43, 0, .40};
    require(planner.hasSurfaceSupport(to) && planner.metricConnectionWithinLimits(from, to),
            "body-height change over one floor was rejected");
    require(!planner.metricConnectionWithinLimits(from, {-.4, 0, .59}),
            "out-of-window climb was accepted");
    require(!planner.metricConnectionWithinLimits(from, {.5, 0, .55}),
            "body-height exception bypassed the step limit");
    require(!planner.metricConnectionWithinLimits(from, {-.5, 0, .40}),
            "body-height exception accepted a vertical-only climb");
    auto raised = fixture(false);
    raised.push_back({-8, 0, 1});
    OctoPlanner3D steps;
    steps.setConfig(planner.config_);
    steps.setOccupiedCells(raised, {}, 0.05);
    require(!steps.metricConnectionWithinLimits({-.475, .025, .35},
                                                {-.375, .025, .45}),
            "body-height exception ignored a real change in observed floor height");
  }
};

}  // namespace global_planner

namespace {

void runPreparedSurfaceChecks() {
  using namespace global_planner;

  PlannerConfig config;
  config.robot_radius = .1;
  config.body_clearance_below_m = .1;
  config.body_clearance_above_m = .2;
  config.support_height_m = .35;
  config.support_height_tolerance_m = .05;
  config.ground_support = true;
  config.direct_support_only = true;
  config.search_resolution_m = .1;
  config.snap_search_radius_cells = 12;
  config.max_step_height = .15;
  config.max_slope = .6;
  config.max_iterations = 10000;
  config.terminal_goal_tolerance_m = .1;
  config.terminal_goal_xy_tolerance_m = .1;
  config.terminal_goal_z_tolerance_m = .05;

  const PointPose start{-.975, .025, .35};
  const PointPose goal{.975, .025, .35};
  OctoPlanner3D planner;
  planner.setConfig(config);
  planner.setOccupiedCells(fixture(false), {}, 0.05);
  OctoPlannerGridQueryTest::checkPreparedArtifact(planner);
  OctoPlannerGridQueryTest::checkBodyHeight(planner);

  const auto run = [&](const PointPose& target) {
    planner.makePlan(start, target);
    std::vector<PointPose> path;
    planner.getPlannerResults(path);
    return path;
  };
  auto route = run(goal);
  require(!route.empty(), "open map did not produce a route");
  require(planner.searchInfo().used_rust_graph && !planner.searchInfo().rust_fallback,
          "open map did not use the checked Rust route");
  require(std::hypot(route.front().x - start.x, route.front().y - start.y) < 1e-6,
          "prepared route moved the actual start XY");
  require(std::hypot(route.back().x - goal.x, route.back().y - goal.y) < 1e-6,
          "valid raw goal XY was lost");
  for (const auto& point : route)
    require(std::abs(point.z - start.z) < .051, "route switched floors");
  for (std::size_t i = 1; i < route.size(); ++i)
    require(std::abs(route[i].z - route[i - 1].z) <= config.max_step_height + 1e-6,
            "Rust route exceeded the configured step height");

  int cancel_checks = 0;
  planner.setCancelCheck([&] { return ++cancel_checks > 5; });
  require(run(goal).empty() &&
          planner.searchInfo().outcome == OctoPlanner3D::SearchInfo::Outcome::Cancelled,
          "cancelled Rust query retained an executable route");
  planner.setCancelCheck({});
  require(!run(goal).empty(), "cancelled query left the planner busy");
  OctoPlannerGridQueryTest::checkQueryReuse(planner, config);
  require(run({goal.x, goal.y, 2.35}).empty(), "separate map floors were connected");

  planner.setCancelCheck([] { return true; });
  planner.makePlan(start, goal);
  planner.getPlannerResults(route);
  require(route.empty() && planner.searchInfo().outcome ==
              OctoPlanner3D::SearchInfo::Outcome::Cancelled,
          "cancelled Rust query returned a route or lost cancellation");
  planner.setCancelCheck({});

  planner.setOccupiedCells(fixture(true), {}, 0.05);
  OctoPlannerGridQueryTest::checkPreparedArtifact(planner);
  require(run(goal).empty(), "closed wall was crossed by the global route");
  require(!planner.searchInfo().rust_fallback && planner.searchInfo().outcome ==
              OctoPlanner3D::SearchInfo::Outcome::Exhausted,
          "Rust exhaustion triggered a second planning backend");
}

void runPcdSessionChecks() {
  const auto directory = std::filesystem::temp_directory_path() /
      ("lingtu-prepared-pcd-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::create_directories(directory);
  const auto map = directory / "map.pcd";
  std::vector<std::array<double, 3>> points;
  for (int x = -12; x <= 12; ++x) {
    for (int y = -5; y <= 5; ++y) {
      points.push_back({(x + 0.5) * 0.2, (y + 0.5) * 0.2, 0.0});
    }
  }
  writeAsciiPcd(map, points);

  lingtu::nav::plan::MapIdentity identity{"prepared-test", 1, "map"};
  r::PlanRequest request;
  request.start = {-1.8, 0.1, 0.35};
  request.goal = {1.8, 0.1, 0.35};
  auto& options = request.options;
  options.robot_radius = 0.15;
  options.body_clearance_below_m = 0.1;
  options.body_clearance_above_m = 0.2;
  options.support_height_m = 0.35;
  options.support_height_tolerance_m = 0.05;
  options.max_step_height = 0.45;
  options.max_slope = 0.0;
  options.max_iterations = 20000;
  options.snap_search_radius_cells = 4;
  options.terminal_goal_tolerance_m = 0.2;
  options.terminal_goal_xy_tolerance_m = 0.2;
  options.terminal_goal_z_tolerance_m = 0.1;

  r::PlannerSession session;
  session.prepare(map, identity, options);
  const auto first = session.run(map, identity, request);
  require(first.ok && first.reached_goal && first.used_rust_graph,
          "fresh prepared PCD route failed");
  require(session.mapLoadCount() == 1 && session.prepareCount() == 1,
          "initial PCD session counts unexpected");

  auto limited = request;
  limited.options.max_iterations = 1;
  const auto stopped = session.run(map, identity, limited);
  require(!stopped.ok && stopped.failure_reason == "search_iteration_limit",
          "updated query budget was ignored");
  require(session.prepareCount() == 1, "query controls rebuilt prepared geometry");
  require(sameResult(first, session.run(map, identity, request)),
          "query budget was not restored");

  auto blocked = request;
  blocked.no_go_regions = std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(
      std::vector<lingtu::maps::NoGoRegion>{{"wall", {-0.2, -2.0, -0.5}, {0.2, 2.0, 1.5}}});
  require(!session.run(map, identity, blocked).ok,
          "prepared PCD planner ignored a new no-go policy");
  require(sameResult(first, session.run(map, identity, request)),
          "removed no-go policy remained in prepared geometry");

  // Persistent `.nav/` binary cache: miss -> save, warm hit skips PCD load,
  // and invalidates on epoch/map/profile change or file corruption.
  {
    const auto cache_dir = directory / ".nav";
    r::PlannerSession cold(cache_dir);
    cold.prepare(map, identity, options);
    const auto cold_res = cold.run(map, identity, request);
    require(cold_res.ok && sameResult(first, cold_res),
            "cached cold session route differs from uncached route");
    require(cold.mapLoadCount() == 1 && cold.prepareCount() == 1 && cold.cacheLoadCount() == 0,
            "cold cache session counts unexpected");

    std::size_t cache_files = 0;
    std::filesystem::path slot_file;
    for (const auto& entry : std::filesystem::directory_iterator(cache_dir)) {
      if (entry.is_regular_file() && entry.path().extension() == ".bin") {
        ++cache_files;
        slot_file = entry.path();
      }
    }
    require(cache_files == 1, "expected exactly one .nav/profile-<slot>.bin after cold build");

    r::PlannerSession warm(cache_dir);
    warm.prepare(map, identity, options);
    const auto warm_res = warm.run(map, identity, request);
    require(warm_res.ok && sameResult(first, warm_res),
            "warm cache session route differs from cold build");
    require(warm.mapLoadCount() == 0 && warm.prepareCount() == 1 && warm.cacheLoadCount() == 1,
            "warm cache hit must increment cacheLoadCount without incrementing mapLoadCount");

    // Different preparation profile gets its own slot without clobbering the first.
    auto alt_options = options;
    alt_options.robot_radius = 0.25;
    r::PlannerSession alt_session(cache_dir);
    alt_session.prepare(map, identity, alt_options);
    require(alt_session.mapLoadCount() == 1 && alt_session.cacheLoadCount() == 0,
            "changed preparation profile should miss cache");
    r::PlannerSession warm_again(cache_dir);
    warm_again.prepare(map, identity, options);
    require(warm_again.mapLoadCount() == 0 && warm_again.cacheLoadCount() == 1,
            "second profile overwrote the original profile slot");

    // Content epoch bump invalidates the cached slot.
    auto bumped_identity = identity;
    bumped_identity.content_epoch = 2;
    r::PlannerSession bumped(cache_dir);
    bumped.prepare(map, bumped_identity, options);
    require(bumped.mapLoadCount() == 1 && bumped.cacheLoadCount() == 0,
            "content_epoch bump did not invalidate cached artifact");

    // Truncated cache file cleanly rebuilds and self-heals.
    {
      std::ofstream corrupt(slot_file, std::ios::binary | std::ios::trunc);
      corrupt << "LTMLS";
    }
    r::PlannerSession healed(cache_dir);
    healed.prepare(map, bumped_identity, options);
    require(healed.mapLoadCount() == 1 && healed.cacheLoadCount() == 0,
            "corrupted cache file was not rebuilt");
    r::PlannerSession after_heal(cache_dir);
    after_heal.prepare(map, bumped_identity, options);
    require(after_heal.mapLoadCount() == 0 && after_heal.cacheLoadCount() == 1,
            "healed cache file did not hit on subsequent load");

    // Mutating map.pcd invalidates cache via source_file_size/mtime.
    auto modified_points = points;
    modified_points.push_back({0.1, 0.1, 0.0});
    writeAsciiPcd(map, modified_points);
    r::PlannerSession updated_pcd(cache_dir);
    updated_pcd.prepare(map, bumped_identity, options);
    require(updated_pcd.mapLoadCount() == 1 && updated_pcd.cacheLoadCount() == 0,
            "modified map.pcd did not invalidate cached artifact");
  }

  // Reject legacy .ot files cleanly now that OctoMap support has been removed.
  const auto legacy_ot = directory / "octomap.ot";
  std::ofstream(legacy_ot) << "# legacy\n";
  bool rejected_ot = false;
  try {
    (void)r::runPlan(legacy_ot, request);
  } catch (const std::runtime_error&) {
    rejected_ot = true;
  }
  require(rejected_ot, "legacy .ot input was not rejected");

  std::filesystem::remove_all(directory);
}

}  // namespace

int main() try {
  runPreparedSurfaceChecks();
  runPcdSessionChecks();
  std::cout << "Prepared surface and direct PCD session checks passed\n";
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
