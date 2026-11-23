#include "octoplanner3d_core.hpp"
#include "planner.hpp"
#include "lingtu/maps/no_go.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

namespace r = octoplanner3d::runtime;

void require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}

std::string readBytes(const std::filesystem::path& path) {
  std::ifstream file(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(file), {}};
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

void writePolicy(const std::filesystem::path& dir,
                 const std::vector<lingtu::maps::NoGoRegion>& regions) {
  std::ofstream file(dir / lingtu::maps::kNoGoFilename);
  file << lingtu::maps::NoGoRegionsJson(regions);
}

int runXyzSuite() {
  const auto dir = std::filesystem::temp_directory_path() /
      ("lingtu-xyz-pcd-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::create_directories(dir);
  const auto path = dir / "map.pcd";

  r::PlanRequest request;
  request.start = {-2.1, 0.1, 0.35, {}};
  request.goal = {2.1, 0.1, 0.35, 1.2};
  request.options.robot_radius = 0.15;
  request.options.body_clearance_below_m = 0.10;
  request.options.body_clearance_above_m = 0.25;
  request.options.support_height_m = 0.35;
  request.options.support_height_tolerance_m = 0.05;
  request.options.direct_support_only = true;
  request.options.surface_closing_radius_m = 0.0;
  request.options.max_step_height = 0.45;
  request.options.max_slope = 0.0;
  request.options.max_iterations = 20000;
  request.options.snap_search_radius_cells = 2;
  request.options.terminal_goal_tolerance_m = 0.15;
  request.options.terminal_goal_xy_tolerance_m = 0.15;
  request.options.terminal_goal_z_tolerance_m = 0.15;
  request.options.obstacle_clearance_radius_cells = 0;

  for (int scene = 0; scene < 3; ++scene) {
    std::vector<std::array<double, 3>> pts;
    for (int x = -15; x <= 15; ++x) {
      for (int y = -10; y <= 10; ++y) {
        if (!(scene == 2 && x >= -2 && x <= 2)) {
          pts.push_back({(x + 0.5) * 0.2, (y + 0.5) * 0.2, 0.0});
        }
        if (scene == 1 && x == 0) {
          for (int z = 1; z <= 4; ++z) {
            pts.push_back({(x + 0.5) * 0.2, (y + 0.5) * 0.2, z * 0.2});
          }
        }
      }
    }
    writeAsciiPcd(path, pts);
    const auto result = r::runPlan(path, request);
    if (scene == 0) {
      require(result.ok && result.reached_goal, "supported XYZ guidance did not reach its goal");
      auto alternate = request;
      alternate.start.yaw = 2.4;
      alternate.goal.yaw = -2.4;
      const auto other = r::runPlan(path, alternate);
      require(other.ok && other.reached_goal && other.path.size() == result.path.size(),
              "endpoint heading changed XYZ reachability");
      for (std::size_t i = 0; i < result.path.size(); ++i) {
        require(std::hypot(result.path[i].x - other.path[i].x,
                           result.path[i].y - other.path[i].y,
                           result.path[i].z - other.path[i].z) < 1e-6,
                "endpoint heading changed the XYZ route");
      }
      const auto cancelled = r::runPlan(path, request, [] { return true; });
      require(cancelled.cancelled && cancelled.path.empty(),
              "cancellation returned an executable route");
    } else {
      require(!result.ok,
              scene == 1 ? "XYZ route crossed a solid wall" : "XYZ route crossed a ground gap");
    }
  }

  // Doorway + search budget test.
  {
    std::vector<std::array<double, 3>> pts;
    for (int x = -12; x <= 12; ++x) {
      for (int y = -8; y <= 8; ++y) {
        pts.push_back({(x + 0.5) * 0.2, (y + 0.5) * 0.2, 0.0});
        if (x == 0 && (y < -1 || y > 2)) {
          for (int z = 1; z <= 4; ++z)
            pts.push_back({(x + 0.5) * 0.2, (y + 0.5) * 0.2, z * 0.2});
        }
      }
    }
    writeAsciiPcd(path, pts);
    auto passage = request;
    const auto result = r::runPlan(path, passage);
    require(result.ok && result.reached_goal, "graph search lost a clear doorway");
    passage.options.max_iterations = 1;
    const auto limited = r::runPlan(path, passage);
    require(!limited.ok && limited.failure_reason == "search_iteration_limit",
            "graph search bypassed the request search budget");
  }

  std::filesystem::remove_all(dir);
  std::cout << "XYZ passed: heading-independent guidance, static wall, ground gap and cancellation\n";
  return 0;
}

int runNoGoAndOverlaySuite() {
  using namespace lingtu::maps;
  const auto dir = std::filesystem::temp_directory_path() /
      ("lingtu-no-go-pcd-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
  std::filesystem::create_directories(dir);
  const auto path = dir / "map.pcd";

  std::vector<std::array<double, 3>> pts;
  for (int x = -16; x <= 16; ++x) {
    for (int y = -12; y <= 12; ++y) {
      pts.push_back({(x + 0.5) * 0.2, (y + 0.5) * 0.2, 0.0});
    }
  }
  writeAsciiPcd(path, pts);
  const auto measured = readBytes(path);

  r::PlanRequest request;
  request.start = {-2.3, 0.1, 0.35};
  request.goal = {2.3, 0.1, 0.35};
  request.options.robot_radius = 0.1;
  request.options.body_clearance_below_m = 0.05;
  request.options.body_clearance_above_m = 0.3;
  request.options.support_height_m = 0.35;
  request.options.support_height_tolerance_m = 0.05;
  request.options.direct_support_only = true;
  request.options.surface_closing_radius_m = 0.0;
  request.options.snap_search_radius_cells = 2;
  request.options.max_iterations = 20000;
  request.options.obstacle_clearance_radius_cells = 0;

  const auto baseline = r::runPlan(path, request);
  require(baseline.ok && baseline.reached_goal, "unrestricted baseline failed");

  const NoGoRegion box{"middle", {-0.3, -0.6, -0.5}, {0.3, 0.6, 1.0}};
  writePolicy(dir, {box});
  const auto detour = r::runPlan(path, request);
  require(detour.ok && detour.reached_goal, "global failed to route around policy box");
  bool left_center = false;
  for (std::size_t i = 1; i < detour.path.size(); ++i) {
    const auto& a = detour.path[i - 1];
    const auto& b = detour.path[i];
    require(!SweptCylinderIntersectsNoGo(box, {a.x, a.y, a.z}, {b.x, b.y, b.z}, 0.1, 0.05, 0.3),
            "route crosses no-go region");
    left_center = left_center || std::abs(a.y) > 0.65;
  }
  require(left_center, "policy did not change route");

  r::PlannerSession session;
  lingtu::nav::plan::MapIdentity identity{"fixture", 1, "map"};
  const auto cached = session.run(path, identity, request);
  require(cached.ok && cached.reached_goal, "cached planner ignored policy loading");

  writePolicy(dir, {{"upstairs", {-0.3, -0.6, 3.0}, {0.3, 0.6, 4.0}}});
  const auto below = r::runPlan(path, request);
  require(below.ok && below.reached_goal, "upper-floor restriction blocked lower floor");

  writePolicy(dir, {{"thin", {-0.005, -3.0, -0.5}, {0.005, 3.0, 1.5}}});
  const auto blocked = r::runPlan(path, request);
  require(!blocked.ok && !blocked.reached_goal, "search crossed thin no-go slab");

  writePolicy(dir, {});
  const auto cleared = session.run(path, identity, request);
  require(cleared.ok && cleared.reached_goal, "removing policy did not restore route");
  require(readBytes(path) == measured, "policy mutated measured PCD");

  // Temporary obstacle overlay validation & detour.
  auto overlay_req = request;
  overlay_req.temporary_overlay.revision = 0;
  overlay_req.temporary_overlay.frame_epoch = 1;
  overlay_req.temporary_overlay.obstacle_generation = 1;
  overlay_req.temporary_overlay.blocked_regions.push_back({{0.0, 0.1, 0.35}, 0.5, -0.5, 1.0});
  const auto invalid_overlay = r::runPlan(path, overlay_req);
  require(!invalid_overlay.ok && invalid_overlay.failure_reason == "temporary_overlay_revision_missing",
          "temporary overlay accepted missing revision");

  overlay_req.temporary_overlay.revision = 1;
  const auto temp_detour = session.run(path, identity, overlay_req);
  require(temp_detour.ok && temp_detour.reached_goal,
          "temporary overlay failed to detour cleanly");
  bool bypassed = false;
  for (const auto& p : temp_detour.path) {
    if (std::abs(p.y) > 0.55) bypassed = true;
  }
  require(bypassed, "temporary overlay did not deflect path");

  std::filesystem::remove_all(dir);
  std::cout << "no-go and temporary overlay global checks passed\n";
  return 0;
}

}  // namespace

int main() try {
  if (const int rc = runXyzSuite(); rc != 0) return rc;
  if (const int rc = runNoGoAndOverlaySuite(); rc != 0) return rc;
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
