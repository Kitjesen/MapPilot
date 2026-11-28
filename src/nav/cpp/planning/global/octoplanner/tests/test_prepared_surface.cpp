#include "octoplanner3d_core.hpp"
#include "lingtu/maps/no_go.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace r = octoplanner3d::runtime;

namespace {

void require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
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

std::vector<std::array<double, 3>> makeFloorPoints(bool with_wall) {
  std::vector<std::array<double, 3>> pts;
  for (int x = -12; x <= 12; ++x) {
    for (int y = -5; y <= 5; ++y) {
      pts.push_back({(x + 0.5) * 0.2, (y + 0.5) * 0.2, 0.0});
      if (with_wall && x == 0) {
        for (int z = 1; z <= 4; ++z) {
          pts.push_back({(x + 0.5) * 0.2, (y + 0.5) * 0.2, z * 0.2});
        }
      }
    }
  }
  return pts;
}

void runPreparedSurfaceAndSessionChecks() {
  const auto directory = std::filesystem::temp_directory_path() /
      ("lingtu-prepared-pcd-" +
       std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::create_directories(directory);
  const auto map = directory / "map.pcd";
  const auto points = makeFloorPoints(false);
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
  require(first.ok && first.reached_goal && first.used_rust_graph && !first.rust_fallback,
          "fresh prepared PCD route failed");
  require(session.mapLoadCount() == 1 && session.prepareCount() == 1,
          "initial PCD session counts unexpected");
  require(std::hypot(first.path.front().x - request.start.x,
                     first.path.front().y - request.start.y) < 1e-6,
          "prepared route moved actual start XY");
  require(std::hypot(first.path.back().x - request.goal.x,
                     first.path.back().y - request.goal.y) < 1e-6,
          "valid raw goal XY was lost");
  for (std::size_t i = 1; i < first.path.size(); ++i) {
    require(std::abs(first.path[i].z - first.path[i - 1].z) <= options.max_step_height + 1e-6,
            "route exceeded configured step height");
  }

  // Per-call cancellation must never poison subsequent queries on the session.
  const auto cancelled = session.run(map, identity, request, [] { return true; });
  require(!cancelled.ok && cancelled.cancelled && cancelled.path.empty(),
          "cancelled query returned a route");
  require(sameResult(first, session.run(map, identity, request)),
          "cancelled query poisoned the next session run");

  // Query-only changes do not rebuild prepared geometry.
  auto limited = request;
  limited.options.max_iterations = 1;
  limited.options.snap_search_radius_cells = 10;
  limited.options.same_floor_preference = true;
  const auto stopped = session.run(map, identity, limited);
  require(!stopped.ok && stopped.failure_reason == "search_iteration_limit",
          "updated query budget was ignored");
  require(session.prepareCount() == 1, "query controls rebuilt prepared geometry");
  require(sameResult(first, session.run(map, identity, request)),
          "query budget was not restored");

  // No-go policy is applied per query without mutating prepared state.
  auto blocked = request;
  blocked.no_go_regions = std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(
      std::vector<lingtu::maps::NoGoRegion>{{"wall", {-0.2, -2.0, -0.5}, {0.2, 2.0, 1.5}}});
  require(!session.run(map, identity, blocked).ok,
          "prepared PCD planner ignored a new no-go policy");
  require(sameResult(first, session.run(map, identity, request)),
          "removed no-go policy remained in prepared geometry");

  // 2D height-slice projection and stack-scoped cancel safety.
  const auto slice = session.project(map, identity, options, 0.35);
  require(slice.available && slice.resolution > 0.0 && slice.rows > 0 && slice.cols > 0 &&
              slice.cells.size() == static_cast<std::size_t>(slice.rows * slice.cols),
          "planning slice projection failed on prepared PCD");
  const auto cancelled_slice =
      session.project(map, identity, options, 0.35, [] { return true; });
  require(!cancelled_slice.available && cancelled_slice.cells.empty(),
          "cancelled projection returned cells");
  require(session.project(map, identity, options, 0.35).available,
          "cancelled projection poisoned subsequent projection");

  // Live in-memory clearing opens a phantom wall without modifying disk map.pcd.
  {
    const auto wall_map = directory / "wall.pcd";
    writeAsciiPcd(wall_map, makeFloorPoints(true));
    const lingtu::nav::plan::MapIdentity wall_id{"wall-test", 1, "map"};
    r::PlannerSession live;
    live.prepare(wall_map, wall_id, options);
    require(!live.run(wall_map, wall_id, request).ok, "solid phantom wall was crossed");

    std::vector<r::ObservedClearColumn> cols;
    for (int y = -5; y <= 5; ++y) {
      cols.push_back({0.1, (y + 0.5) * 0.2, 0.0, 0.14, 1.1});
    }
    const auto cleared = live.clearObservedObstacles(wall_id, cols);
    require(cleared.applied && cleared.cleared_cells > 0U && cleared.resolution_m > 0.0,
            "clearObservedObstacles did not clear phantom wall voxels");
    const auto after_clear = live.run(wall_map, wall_id, request);
    require(after_clear.ok && after_clear.reached_goal,
            "route still failed after clearing phantom wall in memory");
  }

  // Persistent `.nav/` binary cache: miss -> save, warm hit skips PCD load,
  // inert legacy options hit the same slot, and effective/epoch/corrupt/PCD changes invalidate.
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

    // Inert legacy fields must not invalidate the prepared cache slot.
    auto inert_options = options;
    inert_options.body_collision = !options.body_collision;
    inert_options.enable_preblocked_costmap = !options.enable_preblocked_costmap;
    inert_options.support_depth_cells = options.support_depth_cells + 2;
    inert_options.lowest_traversable_only = !options.lowest_traversable_only;
    r::PlannerSession inert_warm(cache_dir);
    inert_warm.prepare(map, identity, inert_options);
    require(inert_warm.mapLoadCount() == 0 && inert_warm.cacheLoadCount() == 1,
            "inert legacy option change unexpectedly invalidated .nav/ cache");

    // Different effective preparation profile gets its own slot without clobbering the first.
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
  runPreparedSurfaceAndSessionChecks();
  std::cout << "Prepared surface and direct PCD session checks passed\n";
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
