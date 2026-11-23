#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

#include "lingtu/maps/io/pcd.hpp"
#include "lingtu/maps/no_go.hpp"
#include "input/active/octomap.hpp"
#include "planning/global/octoplanner/octoplanner3d_core.hpp"

namespace {

using lingtu::nav::endpoint::ActiveOctomapGate;
using lingtu::nav::endpoint::runWithActiveOctomap;

lingtu::nav::plan::MapIdentity mapIdentity(std::string map_id = "field") {
  return {std::move(map_id), 7, "map"};
}

[[noreturn]] void fail(const std::string &message) {
  throw std::runtime_error(message);
}

void require(bool condition, const std::string &message) {
  if (!condition) {
    fail(message);
  }
}

class TempMapRoot {
 public:
  TempMapRoot() {
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    path_ = std::filesystem::temp_directory_path() /
            ("lingtu_nav_active_octomap_gate_" + std::to_string(stamp));
    std::filesystem::remove_all(path_);
    std::filesystem::create_directories(path_ / "field");
  }

  ~TempMapRoot() {
    std::error_code ec;
    std::filesystem::remove_all(path_, ec);
  }

  const std::filesystem::path &path() const { return path_; }

 private:
  std::filesystem::path path_;
};

void writeFile(const std::filesystem::path &path, const std::string &content) {
  std::filesystem::create_directories(path.parent_path());
  std::ofstream file(path, std::ios::binary | std::ios::trunc);
  file << content;
  require(file.good(), "failed to write fixture: " + path.string());
}

std::string readFile(const std::filesystem::path &path) {
  std::ifstream file(path, std::ios::binary);
  return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

std::filesystem::path writeValidMap(const std::filesystem::path &root) {
  const auto map_dir = root / "field";
  const auto map_pcd = map_dir / "map.pcd";
  const std::vector<lingtu::maps::PointXyz> points = {
      {0.0F, 0.0F, 0.0F},
      {0.2F, 0.0F, 0.0F},
      {1.0F, 1.0F, 0.0F},
  };
  std::string pcd_error;
  require(
      lingtu::maps::WriteBinaryXyzPcd(map_pcd, points, &pcd_error),
      "failed to write PCD fixture: " + pcd_error);
  writeFile(map_dir / "metadata.json",
            "{\"schema_version\":\"lingtu.saved_map_artifacts.v1\","
            "\"frame_id\":\"map\","
            "\"artifacts\":{"
            "\"map_pcd\":{\"path\":\"map.pcd\"}}}");
  return map_pcd;
}

void testValidActiveMapGetsPrivateSnapshot() {
  TempMapRoot root;
  const auto configured = writeValidMap(root.path());
  ActiveOctomapGate gate(mapIdentity());

  auto result = gate.prepare(configured);

  require(result.ok(), "valid active map was rejected: " + result.reason);
  require(result.artifact->mapId() == "field", "prepared map id is not active map");
  require(result.artifact->identity().content_epoch == 7,
          "prepared map content epoch is not runtime-bound");
  require(result.artifact->identity().frame_id == "map", "prepared frame is invalid");
  require(result.artifact->loadPath() != configured,
          "planner must load a private snapshot, not the mutable active path");
  require(result.artifact->loadPath().extension() == ".pcd",
          "private snapshot lost .pcd extension");
  require(readFile(result.artifact->loadPath()) == readFile(configured),
          "private snapshot bytes differ from validated artifact");
  require(std::filesystem::last_write_time(result.artifact->loadPath()) ==
              std::filesystem::last_write_time(configured),
          "private snapshot lost the source stamp");
  const auto current = gate.currentIdentity(configured);
  require(current.ok(), "current active map identity is unavailable: " + current.reason);
  require(lingtu::nav::plan::sameMapIdentity(*current.identity, result.artifact->identity()),
          "prepare and current identity disagree");
}

void testPreparedPcdSessionRunsOnPrivateSnapshot() {
  TempMapRoot root;
  const auto configured = writeValidMap(root.path());
  lingtu::nav::plan::GlobalPlannerOptions options;
  options.support_height_m = .35;
  options.support_height_tolerance_m = .05;
  ActiveOctomapGate gate(mapIdentity());
  const auto prepared = gate.prepare(configured);
  require(prepared.ok(), "private snapshot failed");
  octoplanner3d::runtime::PlannerSession session;
  session.prepare(prepared.artifact->loadPath(), prepared.artifact->identity(), options);
  require(session.prepareCount() == 1 && session.mapLoadCount() == 1,
          "PCD planner session did not prepare on private snapshot");
}

void testConfiguredPathMustBelongToActiveMap() {
  TempMapRoot root;
  (void)writeValidMap(root.path());
  const auto other = root.path() / "other" / "map.pcd";
  writeFile(other, "unrelated map\n");
  ActiveOctomapGate gate(mapIdentity());

  const auto result = gate.prepare(other);

  require(!result.ok(), "non-active map path unexpectedly passed gate");
}

void testNonPcdArtifactsAreRejectedByNavigationGate() {
  TempMapRoot root;
  (void)writeValidMap(root.path());
  ActiveOctomapGate gate(mapIdentity());

  const auto legacy_ot = root.path() / "field" / "octomap.ot";
  writeFile(legacy_ot, "# legacy octomap\n");
  require(!gate.currentIdentity(legacy_ot).ok(),
          "legacy .ot artifact unexpectedly passed pure-PCD navigation gate");

  const auto bogus = root.path() / "field" / "notes.txt";
  writeFile(bogus, "not a map\n");
  require(!gate.currentIdentity(bogus).ok(),
          "unsupported .txt artifact unexpectedly passed navigation gate");
}

void testMissingArtifactNeverInvokesPlanner() {
  TempMapRoot root;
  const auto configured = writeValidMap(root.path());
  std::filesystem::remove(configured);
  ActiveOctomapGate gate(mapIdentity());
  lingtu::nav::plan::GlobalPlanRequest request;
  bool planner_called = false;

  bool rejected = false;
  try {
    (void)runWithActiveOctomap(gate, configured, request, {},
                               [&](const auto &, const auto &, const auto &, const auto &) {
                                 planner_called = true;
                                 return lingtu::nav::plan::GlobalPlanResult{};
                               });
  } catch (const std::runtime_error &) {
    rejected = true;
  }

  require(rejected, "guarded planner did not surface gate rejection");
  require(!planner_called, "planner was invoked after active map gate rejected input");
}

void testPlannerLoadsImmutableSnapshotAfterValidation() {
  TempMapRoot root;
  const auto configured = writeValidMap(root.path());
  const std::string accepted_content = readFile(configured);
  lingtu::nav::plan::GlobalPlanRequest request;
  std::filesystem::path planner_path;
  {
    ActiveOctomapGate gate(mapIdentity());
    const auto result = runWithActiveOctomap(
        gate, configured, request, {},
        [&](const auto &snapshot_path, const auto &, const auto &, const auto &) {
          planner_path = snapshot_path;
          writeFile(configured, "source replaced after validation\n");
          require(readFile(planner_path) == accepted_content,
                  "planner snapshot changed after mutable source was replaced");
          return lingtu::nav::plan::GlobalPlanResult{};
        });

    require(result.map_identity.valid(), "guarded planner result has no map identity");
    require(planner_path != configured, "planner still received mutable active artifact path");
    require(std::filesystem::exists(planner_path),
            "cached planner snapshot disappeared while its gate was alive");
  }
  require(!std::filesystem::exists(planner_path),
          "private planner snapshot was not removed with its gate");
}

void testRepeatedPrepareReusesValidatedSnapshot() {
  TempMapRoot root;
  const auto configured = writeValidMap(root.path());
  ActiveOctomapGate gate(mapIdentity());

  const auto first = gate.prepare(configured);
  const auto second = gate.prepare(configured);

  require(first.ok() && second.ok(), "repeated valid prepare failed");
  require(first.artifact.get() == second.artifact.get(),
          "same map revision created duplicate private snapshots");
}

void testPolicySurvivesPrivateSnapshot() {
  TempMapRoot root;
  const auto configured = writeValidMap(root.path());
  const std::vector<lingtu::maps::NoGoRegion> regions{{"door", {1, 2, 0}, {2, 3, 2}}};
  writeFile(configured.parent_path() / lingtu::maps::kNoGoFilename,
            lingtu::maps::NoGoRegionsJson(regions));
  ActiveOctomapGate gate(mapIdentity());
  const auto prepared = gate.prepare(configured);
  require(prepared.ok(), "policy map rejected");
  require(prepared.artifact->noGoRegions() && prepared.artifact->noGoRegions()->size() == 1,
          "private snapshot lost independent no-go policy");
  require(prepared.artifact->noGoRegions()->front().id == "door", "policy identity changed");
  bool received = false;
  lingtu::nav::plan::GlobalPlanRequest request;
  runWithActiveOctomap(gate, configured, request, {},
                       [&](const auto &path, const auto &, const auto &input, const auto &) {
                         require(path != configured, "policy test did not use private snapshot");
                         require(input.no_go_regions == prepared.artifact->noGoRegions(),
                                 "planner did not receive validated policy");
                         received = true;
                         return lingtu::nav::plan::GlobalPlanResult{};
                       });
  require(received, "planner not called");
  ActiveOctomapGate malformed(mapIdentity());
  writeFile(configured.parent_path() / lingtu::maps::kNoGoFilename, "{}");
  const auto rejected = malformed.prepare(configured);
  require(!rejected.ok() && rejected.reason.find("no-go") != std::string::npos,
          "malformed user restrictions were ignored");
}

void testReconfigureSwitchesActiveMapAndInvalidatesCache() {
  TempMapRoot root;
  const auto first_pcd = writeValidMap(root.path());
  const auto second_dir = root.path() / "plant_b";
  std::filesystem::create_directories(second_dir);
  const auto second_pcd = second_dir / "map.pcd";
  std::string pcd_error;
  require(
      lingtu::maps::WriteBinaryXyzPcd(second_pcd, {{0.0F, 0.0F, 0.0F}, {0.5F, 0.0F, 0.0F}}, &pcd_error),
      "failed to write second PCD fixture: " + pcd_error);
  writeFile(second_dir / "metadata.json",
            "{\"schema_version\":\"lingtu.saved_map_artifacts.v1\","
            "\"frame_id\":\"map\","
            "\"artifacts\":{\"map_pcd\":{\"path\":\"map.pcd\"}}}");

  ActiveOctomapGate gate(mapIdentity("field"));
  const auto prepared_first = gate.prepare(first_pcd);
  require(prepared_first.ok() && prepared_first.artifact->mapId() == "field",
          "initial active map prepare failed");

  gate.reconfigure({"plant_b", 11, "map"});
  require(!gate.prepare(first_pcd).ok(),
          "old map must be rejected after ActiveOctomapGate::reconfigure");
  const auto prepared_second = gate.prepare(second_pcd);
  require(prepared_second.ok(), "new map failed after reconfigure: " + prepared_second.reason);
  require(prepared_second.artifact->mapId() == "plant_b" &&
              prepared_second.artifact->identity().content_epoch == 11,
          "reconfigured map identity mismatch");
  require(prepared_second.artifact.get() != prepared_first.artifact.get(),
          "reconfigure must invalidate cached snapshot");
}

}  // namespace

int main() {
  try {
    testValidActiveMapGetsPrivateSnapshot();
    testPreparedPcdSessionRunsOnPrivateSnapshot();
    testConfiguredPathMustBelongToActiveMap();
    testNonPcdArtifactsAreRejectedByNavigationGate();
    testMissingArtifactNeverInvokesPlanner();
    testPlannerLoadsImmutableSnapshotAfterValidation();
    testRepeatedPrepareReusesValidatedSnapshot();
    testPolicySurvivesPrivateSnapshot();
    testReconfigureSwitchesActiveMapAndInvalidatesCache();
    std::cout << "test_active_octomap_gate: PASS\n";
    return 0;
  } catch (const std::exception &exc) {
    std::cerr << "test_active_octomap_gate: FAIL: " << exc.what() << "\n";
    return 1;
  }
}
