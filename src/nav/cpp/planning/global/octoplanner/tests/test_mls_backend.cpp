#include "planner.hpp"
#include "mls_backend.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace global_planner {
struct OctoPlannerGridQueryTest {
  static void runSurfaceRepair() {
    const auto require = [](bool ok, const char* why) {
      if (!ok) throw std::runtime_error(why);
    };
    const auto containsCell = [](const std::vector<mls::SurfaceCell>& cells,
                                 int x, int y, int z) {
      return std::any_of(cells.begin(), cells.end(), [&](const mls::SurfaceCell& c) {
        return c.x == x && c.y == y && c.z == z;
      });
    };
    std::vector<mls::SurfaceCell> occupied;
    for (int z : {-1, 39})
      for (int x = -20; x <= 20; ++x)
        for (int y = -20; y <= 20; ++y)
          if (std::abs(x) > 1 || std::abs(y) > 1)
            occupied.push_back({x, y, z});
    const std::vector<mls::SurfaceCell> base_free{{-40, -40, -20}, {40, 40, 60}};
    const auto nodes = occupied.size();

    PlannerConfig config;
    config.body_collision = true;
    config.robot_radius = .1;
    config.body_clearance_below_m = .1;
    config.body_clearance_above_m = .25;
    config.support_height_m = .35;
    config.support_height_tolerance_m = .05;
    config.direct_support_only = false;
    config.surface_closing_radius_m = 0;
    OctoPlanner3D planner;
    planner.setConfig(config);
    planner.setOccupiedCells(occupied, base_free, .05);
    const auto raw = planner.artifact_->rust_graph;
    require(bool(raw), "raw Rust surface artifact is missing");
    require(!raw->inferred(0, 0, -1, -1), "zero radius filled a hole");
    require(!planner.hasSurfaceSupport({.025, .025, .35}),
            "fixture was already supported without repair");
    config.surface_closing_radius_m = .2;
    planner.setConfig(config);
    const auto repaired = planner.artifact_->rust_graph;
    require(bool(repaired), "repaired Rust surface artifact is missing");
    require(repaired->inferred(0, 0, -1, -1) && repaired->inferred(0, 0, 39, 39),
            "closing lost one of two surfaces at the same XY");
    require(!planner.isOccupiedCell({0, 0, -1}) && occupied.size() == nodes,
            "support repair changed observed obstacles");
    require(!repaired->inferred(22, 0, -1, -1), "closing expanded the outside floor edge");
    require(repaired->height(.025, .025, 0, .05, .05) == 0.0 &&
            repaired->height(.025, .025, 2, .05, .05) == 2.0,
            "shared support query lost inferred or stacked terrain");
    require(!raw->height(.025, .025, 0, .05, .05) && !repaired->height(.025, .025, 1, .05, .05),
            "shared support query fabricated an unsupported height");
    require(planner.hasSurfaceSupport({.025, .025, .35}),
            "updated closing radius did not repair planner support");
    const auto oldSurface = planner.artifact_->rust_graph;
    auto visibleHoleFree = base_free;
    visibleHoleFree.push_back({0, 0, -1});
    planner.setOccupiedCells(occupied, visibleHoleFree, .05);
    // Surface closing ignores known_free rays (matching DimOS) so grazing LiDAR
    // hits on a sparse floor do not turn scan holes into uncrossable drops.
    require(planner.artifact_->rust_graph->inferred(0, 0, -1, -1) &&
            planner.artifact_->rust_graph->height(.025, .025, 0, .01, .05) == 0.0,
            "grazing free ray prevented morphological closing of a one-cell hole");
    require(planner.artifact_->rust_graph && oldSurface != planner.artifact_->rust_graph,
            "map replacement reused the old Rust surface artifact");
    require(oldSurface->inferred(0, 0, -1, -1), "map replacement mutated a retained surface snapshot");
    planner.setOccupiedCells(occupied, base_free, .05);

    std::vector<mls::SurfaceCell> oneCellHole;
    for (int x = -12; x <= 12; ++x)
      for (int y = -12; y <= 12; ++y)
        if (x || y) oneCellHole.push_back({x, y, -1});
    OctoPlanner3D completion;
    completion.setConfig(config);
    completion.setOccupiedCells(oneCellHole, base_free, .05);
    require(completion.hasSurfaceSupport({.025, .025, .35}),
            "prepared support rejected a closed one-cell hole");
    auto aboveFloorFree = base_free;
    aboveFloorFree.push_back({0, 0, 0});
    completion.setOccupiedCells(oneCellHole, aboveFloorFree, .05);
    require(completion.hasSurfaceSupport({.025, .025, .35}),
            "prepared support confused air above floor with missing ground");
    auto freeFloorFree = aboveFloorFree;
    freeFloorFree.push_back({0, 0, -1});
    completion.setOccupiedCells(oneCellHole, freeFloorFree, .05);
    require(completion.hasSurfaceSupport({.025, .025, .35}),
            "known_free ray blocked morphological closing of a one-cell hole");
    for (bool through : {false, true}) {
      std::vector<mls::SurfaceCell> slot;
      for (int x = -12; x <= 12; ++x)
        for (int y = -12; y <= 12; ++y)
          if (x || (!through && y > 0))
            slot.push_back({x, y, -1});
      const auto slot_nodes = slot.size();
      completion.setOccupiedCells(slot, base_free, .05);
      require(completion.artifact_->rust_graph->inferred(0, 0, -1, -1) &&
              completion.hasSurfaceSupport({.025, .025, .35}),
              "morphology did not fill an unknown narrow slot");
      require(!completion.isOccupiedCell({0, 0, -1}) && slot.size() == slot_nodes,
              "slot completion changed raw occupancy evidence");
    }
    config.surface_closing_radius_m = 0;
    planner.setConfig(config);
    require(!planner.hasSurfaceSupport({.025, .025, .35}), "disabled repair reused stale support");

    auto obstructed = occupied;
    obstructed.push_back({0, 0, 6});
    config.surface_closing_radius_m = .2;
    planner.setConfig(config);
    planner.setOccupiedCells(obstructed, base_free, .05);
    require(!planner.artifact_->rust_graph->inferred(0, 0, -1, -1),
            "repair ignored observed headroom obstacle");
    require(planner.isOccupiedCell({0, 0, 6}),
            "obstacle column index lost a real collision");

    auto lowCeiling = oneCellHole;
    lowCeiling.push_back({0, 0, -1});
    lowCeiling.push_back({0, 0, 11});
    completion.setOccupiedCells(lowCeiling, base_free, .05);
    require(!completion.hasSurfaceSupport({.025, .025, .35}),
            "headroom extractor kept a low-ceiling column as standable surface");

    // Exact multiple body_h = 0.55 at res = 0.05 (0.55/0.05 = 11.000000000000002)
    // must ceil to 11 cells, not 12: z=11 (dz=12) stays clear, z=10 (dz=11) blocks.
    {
      auto exact_cfg = config;
      exact_cfg.support_height_m = .35;
      exact_cfg.body_clearance_above_m = .20;
      exact_cfg.surface_closing_radius_m = 0.0;
      exact_cfg.direct_support_only = true;
      OctoPlanner3D exact_headroom;
      exact_headroom.setConfig(exact_cfg);
      auto clear_ceiling = oneCellHole;
      clear_ceiling.push_back({0, 0, -1});
      clear_ceiling.push_back({0, 0, 11});
      exact_headroom.setOccupiedCells(clear_ceiling, base_free, .05);
      require(exact_headroom.hasSurfaceSupport({.025, .025, .35}),
              "exact 0.55 m headroom at res=0.05 over-rounded clearance to 12 cells");
      auto blocked_ceiling = oneCellHole;
      blocked_ceiling.push_back({0, 0, -1});
      blocked_ceiling.push_back({0, 0, 10});
      exact_headroom.setOccupiedCells(blocked_ceiling, base_free, .05);
      require(!exact_headroom.hasSurfaceSupport({.025, .025, .35}),
              "exact 0.55 m headroom missed an obstacle at dz=11 cells");
    }

    auto thinWall = occupied;
    thinWall.push_back({1, 0, 6});
    config.search_resolution_m = .1;
    config.robot_radius = .001;
    planner.setConfig(config);
    planner.setOccupiedCells(thinWall, base_free, .05);
    require(planner.isOccupiedCell({1, 0, 6}),
            "fine-map obstacle was lost after search-resolution update");

    std::vector<mls::SurfaceCell> gap;
    for (int x = -20; x <= 20; ++x)
      for (int y = -20; y <= 20; ++y)
        if (std::abs(x) > 8) gap.push_back({x, y, -1});
    planner.setOccupiedCells(gap, {}, .05);
    require(!planner.artifact_->rust_graph->inferred(0, 0, -1, -1),
            "20 cm closing bridged an 85 cm gap");

    planner.setOccupiedCells(occupied, base_free, .05);
    for (int x = -21; x <= 21; ++x)
      for (int y = -21; y <= 21; ++y)
        for (int z : {-1, 0, 39, 40}) {
          const bool expected = containsCell(occupied, x, y, z);
          require(planner.isOccupiedCell({x, y, z}) == expected,
                  "planner occupancy differs from original coarse voxel occupancy");
        }
    const std::array<GridIndex, 5> hits{{{-9, -2, 1}, {-8, 0, 3}, {-1, 7, 2}, {0, -1, 1}, {8, 8, 2}}};
    std::vector<mls::SurfaceCell> sparse;
    for (const auto& p : hits) sparse.push_back({p.x, p.y, p.z});
    config.ground_support = false;
    planner.setConfig(config);
    planner.setOccupiedCells(sparse, {}, .05);
    for (int x = -10; x <= 8; ++x)
      for (int y = -3; y <= 8; ++y)
        for (int z = 0; z < 4; ++z) {
          const bool expected = std::any_of(hits.begin(), hits.end(), [&](const GridIndex& p) {
            return p.x == x && p.y == y && p.z == z;
          });
          require(planner.isOccupiedCell({x, y, z}) == expected,
                  "planner occupancy lost a hit or included an obstacle outside its voxel");
        }
  }

  static void setStart(OctoPlanner3D& planner, const PointPose& start, bool actual) {
    planner.start_point_ = start;
    planner.has_start_ = actual;
  }
};
}  // namespace global_planner

namespace {

using namespace global_planner;
using global_planner::mls::SurfaceCell;

void require(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}

void runMlsBackendChecks() {
  const double resolution = 0.05;
  const LtMlsConfig surface_config{1, 1, 0.0F};
  std::vector<SurfaceCell> line;
  for (int x = 0; x < 12; ++x) line.push_back({x, 0, 0});

  const LtMlsGraphConfig graph_config{3, 1, 0, 0, 0.0F, 0.0F};
  auto handle = mls::PreparedArtifactHandle::create(line, {}, surface_config, graph_config, 7);
  const auto artifact_summary = handle.summary();
  require(artifact_summary.revision == 7 && artifact_summary.observed_surfaces == line.size(),
          "Rust MLS artifact summary changed");
  require(artifact_summary.inferred_surfaces == 0 && artifact_summary.nodes >= 3 &&
              artifact_summary.edges > 0,
          "Rust MLS artifact did not retain the prepared graph");
  const auto artifact_surface = handle.surfaces();
  require(artifact_surface.observed == line && artifact_surface.inferred.empty(),
          "Rust MLS artifact surface export changed");
  require(handle.below(3, 0, 0) == std::optional<std::int32_t>(0) &&
              !handle.inferred(3, 0, 0, 0),
          "Rust MLS surface queries changed");
  require(handle.height(0.35, 0.025, 0.0, 0.05, resolution) ==
              std::optional<double>(resolution),
          "Rust MLS height query changed");
  const auto artifact_graph = handle.graph();
  require(artifact_graph.nodes.size() == artifact_summary.nodes &&
              artifact_graph.edges.size() == artifact_summary.edges,
          "Rust MLS artifact graph export changed");
  require(!artifact_graph.edges.empty() && artifact_graph.edges.front().id != 0,
          "Rust MLS graph did not export stable edge IDs");

  auto restored = mls::PreparedArtifactHandle::createFromGraph(
      artifact_surface.observed, artifact_surface.inferred, artifact_graph, graph_config, 7);
  require(restored.summary().nodes == artifact_summary.nodes &&
              restored.summary().edges == artifact_summary.edges,
          "Rust MLS graph restore changed summary");
  restored.setGeometry(line, {}, surface_config);

  const auto update = handle.update({1, 1, 0, 1, 0, 0}, {{1, 0, 0}}, {});
  require(update.revision == 8 && !update.graph_rebuilt_globally,
          "Rust MLS artifact update did not use local graph repair");

  require(lt_mls_abi_version() == LT_MLS_ABI_VERSION,
          "Rust MLS ABI version header/library mismatch");

  // rustGraphConfig computes hard wall clearance from robot_radius (not body_offset_m,
  // and independent of body_collision).
  {
    PlannerConfig cfg;
    cfg.body_collision = false;
    cfg.robot_radius = 0.25;
    cfg.body_offset_m = 0.40;
    require(mls::rustGraphConfig(cfg, 0.20).wall_clearance_cells == 1,
            "wall_clearance_cells must be floor(robot_radius / resolution) when body_collision=false");
    cfg.body_collision = true;
    require(mls::rustGraphConfig(cfg, 0.20).wall_clearance_cells == 1,
            "wall_clearance_cells must not include body_offset_m");
    cfg.robot_radius = 0.15;
    require(mls::rustGraphConfig(cfg, 0.20).wall_clearance_cells == 0,
            "small robot_radius should floor to 0 wall_clearance_cells");

    // IEEE-754 exact-multiple regression checks for wall_clearance_cells, stride,
    // height_stride, and step_cells.
    cfg.robot_radius = 0.30;
    require(mls::rustGraphConfig(cfg, 0.10).wall_clearance_cells == 3,
            "0.30 / 0.10 under-rounded wall_clearance_cells to 2");
    cfg.robot_radius = 0.35;
    require(mls::rustGraphConfig(cfg, 0.05).wall_clearance_cells == 7,
            "0.35 / 0.05 under-rounded wall_clearance_cells to 6");
    cfg.search_resolution_m = 0.55;
    cfg.max_step_height = 0.55;
    cfg.max_slope = 1.0 / 7.0;
    const auto exact_graph_cfg = mls::rustGraphConfig(cfg, 0.05);
    require(exact_graph_cfg.node_spacing_cells == 11,
            "0.55 / 0.05 over-rounded stride to 12");
    require(exact_graph_cfg.max_step_cells == 11,
            "0.55 / 0.05 over-rounded step_cells to 12");
    cfg.search_resolution_m = 0.05;
    require(mls::rustGraphConfig(cfg, 0.05).horizontal_hop_cells == 7,
            "1.0 / (1/7) over-rounded height_stride");
  }

  // Compact Rust binary cache round-trip, invalidation, and truncation rejection.
  {
    const auto cache_file = std::filesystem::temp_directory_path() /
        ("lingtu-mls-cache-test-" +
         std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".bin");
    mls::CacheKey key;
    key.map_id = "backend-test";
    key.content_epoch = 3;
    key.frame_id = "map";
    key.source_file_size = 1024;
    key.source_mtime_ns = 987654321;
    key.profile = PlannerConfig{}.preparation();

    handle.saveCache(cache_file.string(), key);
    auto loaded = mls::PreparedArtifactHandle::loadCache(cache_file.string(), key);
    require(loaded.has_value(), "Rust MLS cache round-trip load failed");
    require(loaded->summary().revision == handle.summary().revision &&
                loaded->summary().observed_surfaces == handle.summary().observed_surfaces &&
                loaded->summary().nodes == handle.summary().nodes &&
                loaded->summary().edges == handle.summary().edges,
            "Rust MLS cache round-trip changed artifact summary");
    require(loaded->occupied(3, 0, 0, 0) && !loaded->occupied(3, 0, 1, 5),
            "Rust MLS cache lost ColumnGrid occupied index");

    auto bad_key = key;
    bad_key.content_epoch = 4;
    require(!mls::PreparedArtifactHandle::loadCache(cache_file.string(), bad_key).has_value(),
            "Rust MLS cache accepted mismatched content_epoch");
    bad_key = key;
    bad_key.profile[2] += 0.1;
    require(!mls::PreparedArtifactHandle::loadCache(cache_file.string(), bad_key).has_value(),
            "Rust MLS cache accepted mismatched preparation profile");

    std::ifstream in(cache_file, std::ios::binary);
    std::string raw((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    in.close();
    raw.resize(raw.size() / 2);
    {
      std::ofstream trunc(cache_file, std::ios::binary | std::ios::trunc);
      trunc.write(raw.data(), static_cast<std::streamsize>(raw.size()));
    }
    require(!mls::PreparedArtifactHandle::loadCache(cache_file.string(), key).has_value(),
            "Rust MLS cache accepted a truncated file");
    std::error_code ec;
    std::filesystem::remove(cache_file, ec);
  }
}

struct SyntheticScene {
  std::vector<SurfaceCell> occupied;
  std::vector<SurfaceCell> known_free;
};

SyntheticScene scene(bool wall = false, bool gap = false, bool stairs = false) {
  SyntheticScene result;
  for (int x = -20; x < 20; ++x)
    for (int y = -8; y < 8; ++y)
      for (int z = -1; z < 35; ++z) {
        const int floor = stairs ? std::clamp((x + 8) / 4, 0, 6) - 1 : -1;
        const bool occupied = (z == floor && !(gap && x == 0)) ||
                              (wall && x == 0 && z < 20);
        if (occupied) {
          result.occupied.push_back({x, y, z});
        } else {
          result.known_free.push_back({x, y, z});
        }
      }
  return result;
}

PlannerConfig routeCheckConfig() {
  PlannerConfig c;
  c.body_collision = true;
  c.robot_radius = .32;
  c.body_clearance_below_m = .05;
  c.body_clearance_above_m = .35;
  c.support_height_m = .435;
  c.support_height_tolerance_m = .10;
  c.max_step_height = .45;
  c.max_slope = .70;
  c.ground_support = true;
  c.direct_support_only = true;
  c.surface_closing_radius_m = 0;
  return c;
}

void runSurfaceRouteChecks() {
  const auto planPath = [](const SyntheticScene& world,
                           const PointPose& start, const PointPose& goal,
                           const std::vector<lingtu::maps::NoGoRegion>& no_go = {},
                           PlannerConfig c = routeCheckConfig()) {
    OctoPlanner3D planner;
    planner.setConfig(c);
    planner.setOccupiedCells(world.occupied, world.known_free, .1);
    planner.setNoGoRegions(
        std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(no_go));
    planner.makePlan(start, goal);
    std::vector<PointPose> path;
    planner.getPlannerResults(path);
    for (const auto& p : path) {
      if (!planner.hasSurfaceSupport(p)) {
        path.clear();
        break;
      }
    }
    return path;
  };
  const auto floor = scene();
  const PointPose a{-.85, .05, .385}, b{.85, .05, .385};
  require(!planPath(floor, a, b).empty(), "flat floor surface route failed");
  require(planPath(scene(true), a, b).empty(), "wall crossed by surface route");
  require(planPath(scene(false, true), a, b).empty(), "gap crossed by surface route");
  const auto detour = planPath(floor, a, b, {{"test", {-.1, -.1, .2}, {.1, .2, .6}}});
  require(detour.size() > 2U, "no-go box did not detour around restricted box");
  require(planPath(floor, a, b, {{"barrier", {-.1, -2.0, .2}, {.1, 2.0, .6}}}).empty(),
          "full-width no-go barrier crossed by surface route");
  require(!planPath(floor, a, b, {{"upper", {-.1, -.1, 2}, {.1, .2, 3}}}).empty(),
          "upper no-go falsely blocked lower floor");
  require(!planPath(scene(false, false, true), {-1.15, .05, .385}, {1.05, .05, .785}).empty(),
          "stairs surface route failed");

  // Hard global wall clearance (robot_radius=0.25 at res=0.20 -> wall_clearance_cells=1)
  // blocks a 2-cell crack and passes a 3-cell doorway even with body_collision=false.
  const auto buildOpening = [](int y_min, int y_max) {
    SyntheticScene s;
    for (int x = 0; x <= 14; ++x) {
      for (int y = 0; y <= 8; ++y) {
        s.occupied.push_back({x, y, -1});
        if (x == 7 && (y < y_min || y > y_max)) {
          for (int z = 0; z <= 4; ++z) s.occupied.push_back({x, y, z});
        }
      }
    }
    return s;
  };
  PlannerConfig clearance_cfg;
  clearance_cfg.body_collision = false;
  clearance_cfg.robot_radius = 0.25;
  clearance_cfg.body_clearance_below_m = 0.05;
  clearance_cfg.body_clearance_above_m = 0.35;
  clearance_cfg.support_height_m = 0.35;
  clearance_cfg.support_height_tolerance_m = 0.05;
  clearance_cfg.search_resolution_m = 0.20;
  clearance_cfg.surface_closing_radius_m = 0.0;
  clearance_cfg.direct_support_only = true;
  clearance_cfg.obstacle_clearance_weight = 0.0;
  clearance_cfg.snap_search_radius_cells = 4;

  const auto planClearance = [&](const SyntheticScene& world,
                                 const PointPose& s, const PointPose& g) {
    OctoPlanner3D planner;
    planner.setConfig(clearance_cfg);
    planner.setOccupiedCells(world.occupied, {}, 0.20);
    planner.makePlan(s, g);
    std::vector<PointPose> path;
    planner.getPlannerResults(path);
    return path;
  };
  require(planClearance(buildOpening(4, 5), {0.5, 0.9, 0.35}, {2.5, 0.9, 0.35}).empty(),
          "2-cell crack was crossed despite wall_clearance_cells=1");
  require(!planClearance(buildOpening(4, 6), {0.5, 0.9, 0.35}, {2.5, 0.9, 0.35}).empty(),
          "3-cell doorway was blocked at wall_clearance_cells=1");
  require(!planClearance(buildOpening(4, 6), {0.1, 0.9, 0.35}, {2.9, 0.9, 0.35}).empty(),
          "wall-adjacent start/goal failed to snap inward");
}

}  // namespace

int main() try {
  runMlsBackendChecks();
  global_planner::OctoPlannerGridQueryTest::runSurfaceRepair();
  runSurfaceRouteChecks();
  std::cout << "MLS backend, surface repair and surface route checks passed\n";
  return 0;
} catch (const std::exception& error) {
  std::cerr << error.what() << '\n';
  return 1;
}
