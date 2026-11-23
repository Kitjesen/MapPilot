#include "lingtu/maps/save.hpp"
#include "lingtu/maps/io/json.hpp"
#include "lingtu/maps/io/pcd.hpp"
#include "lingtu/maps/octomap/io.hpp"
#include "lingtu/maps/no_go.hpp"

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using lingtu::maps::MapSnapshot;
using lingtu::maps::MapState;
using lingtu::maps::MapStore;
using lingtu::maps::MapStoreConfig;
using lingtu::maps::SaveJobState;
using lingtu::maps::SaveMapEngine;
using lingtu::maps::SaveMapHooks;
using lingtu::maps::SaveMapRequest;
using lingtu::maps::SaveMapResult;
using lingtu::maps::SavePhase;

[[noreturn]] void Fail(const std::string& message) {
  std::cerr << message << "\n";
  std::exit(1);
}

void Require(bool condition, const std::string& message) {
  if (!condition) {
    Fail(message);
  }
}

std::filesystem::path TempRoot() {
  const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
  auto root = std::filesystem::temp_directory_path() /
      ("lingtu_maps_save_map_test_" + std::to_string(stamp));
  std::filesystem::remove_all(root);
  std::filesystem::create_directories(root);
  return root;
}

void WriteAsciiPcd(const std::filesystem::path& path, double offset = 0.0) {
  std::filesystem::create_directories(path.parent_path());
  std::ofstream file(path, std::ios::binary);
  file
      << "VERSION 0.7\n"
      << "FIELDS x y z\n"
      << "SIZE 4 4 4\n"
      << "TYPE F F F\n"
      << "COUNT 1 1 1\n"
      << "WIDTH 4\n"
      << "HEIGHT 1\n"
      << "POINTS 4\n"
      << "DATA ascii\n"
      << offset << " 0 0\n"
      << offset + 0.5 << " 0 0\n"
      << offset << " 0.5 0\n"
      << offset + 0.5 << " 0.5 0.2\n";
}

std::string ReadFile(const std::filesystem::path& path) {
  std::ifstream file(path, std::ios::binary);
  return std::string(
      std::istreambuf_iterator<char>(file),
      std::istreambuf_iterator<char>());
}

void ReplaceStateValue(
    const std::filesystem::path& path,
    const std::string& key,
    const std::string& value) {
  std::istringstream input(ReadFile(path));
  std::ostringstream output;
  std::string line;
  const std::string prefix = key + "=";
  bool replaced = false;
  while (std::getline(input, line)) {
    if (line.rfind(prefix, 0) == 0U) {
      output << prefix << value << '\n';
      replaced = true;
    } else {
      output << line << '\n';
    }
  }
  Require(replaced, "missing persisted SaveMap field: " + key);
  std::ofstream file(path, std::ios::binary | std::ios::trunc);
  file << output.str();
}

void WriteCompletePatchBundle(
    const std::filesystem::path& root,
    double offset = 0.0,
    std::size_t patch_count = 1U) {
  WriteAsciiPcd(root / "map.pcd", offset);
  std::ofstream poses(root / "poses.txt", std::ios::binary);
  for (std::size_t index = 1U; index <= patch_count; ++index) {
    const std::string name = "00000" + std::to_string(index) + ".pcd";
    WriteAsciiPcd(root / "patches" / name, offset + static_cast<double>(index - 1U));
    poses << name << ' ' << (index - 1U) << " 0 0 1 0 0 0\n";
  }
  poses.close();
  std::ofstream(root / "patch_bundle.manifest", std::ios::binary)
      << "LINGTU_PATCH_BUNDLE_V1\n"
      << "complete 1\n"
      << "dropped_count 0\n"
      << "first_sequence 0\n"
      << "last_sequence " << (patch_count - 1U) << "\n"
      << "patch_count " << patch_count << "\n";
  std::ofstream(root / "scan_origin.txt", std::ios::binary)
      << "lidar_origin_in_patch 0.16 0 0.12\n";
}

std::filesystem::path WriteFakePgo(const std::filesystem::path& root, bool fail = false) {
#if defined(_WIN32)
  const auto script = root / (fail ? "pgo_fail.cmd" : "pgo.cmd");
  std::ofstream file(script, std::ios::binary);
  file << "@echo off\r\n";
  if (fail) {
    file << "exit /b 7\r\n";
  } else {
    file << "if not \"%~5\"==\"--constraints\" if not \"%~5\"==\"--auto-constraints\" exit /b 18\r\n"
         << "if exist \"%~2\\force_skip\" (echo {\"ok\":true,\"performed\":false,\"code\":\"no_verified_loops\",\"message\":\"no verified loop constraints\",\"pose_count\":2,\"factor_count\":1,\"sequential_count\":1,\"loop_count\":0} & exit /b 0)\r\n"
         << "if exist \"%~2\\auto_skip\" (\r\n"
         << "  if not \"%~5\"==\"--auto-constraints\" exit /b 19\r\n"
         << "  echo {\"ok\":true,\"performed\":false,\"code\":\"no_verified_loops\",\"message\":\"no verified loop constraints\",\"pose_count\":2,\"factor_count\":1,\"sequential_count\":1,\"loop_count\":0}\r\n"
         << "  exit /b 0\r\n"
         << ")\r\n"
         << "if exist \"%~2\\auto_skip_incomplete_with_loop\" (\r\n"
         << "  if not \"%~5\"==\"--auto-constraints\" exit /b 19\r\n"
         << "  echo {\"ok\":true,\"performed\":false,\"code\":\"sequential_chain_incomplete\",\"message\":\"graph remains disconnected\",\"pose_count\":3,\"factor_count\":1,\"sequential_count\":0,\"loop_count\":1}\r\n"
         << "  exit /b 0\r\n"
         << ")\r\n"
         << "if \"%~5\"==\"--constraints\" findstr /c:\"RIGHT_TANGENT omega_x omega_y omega_z upsilon_x upsilon_y upsilon_z\" \"%~6\" > nul || (echo {\"ok\":false,\"performed\":false,\"code\":\"pgo_constraints_invalid\",\"message\":\"invalid constraints\",\"pose_count\":0,\"factor_count\":0,\"sequential_count\":0,\"loop_count\":0} & exit /b 7)\r\n"
         << "mkdir \"%~4\"\r\n"
         << "mkdir \"%~4\\patches\"\r\n"
         << "copy /y \"%~2\\map.pcd\" \"%~4\\map.pcd\" > nul\r\n"
         << "copy /y \"%~2\\map.pcd\" \"%~4\\patches\\000001.pcd\" > nul\r\n"
         << "copy /y \"%~2\\map.pcd\" \"%~4\\patches\\000002.pcd\" > nul\r\n"
         << "copy /y \"%~2\\scan_origin.txt\" \"%~4\\scan_origin.txt\" > nul\r\n"
         << "if exist \"%~2\\loop_bridged_3\" (\r\n"
         << "  copy /y \"%~2\\map.pcd\" \"%~4\\patches\\000003.pcd\" > nul\r\n"
         << "  >\"%~4\\patch_bundle.manifest\" echo LINGTU_PATCH_BUNDLE_V1\r\n"
         << "  >>\"%~4\\patch_bundle.manifest\" echo complete 1\r\n"
         << "  >>\"%~4\\patch_bundle.manifest\" echo dropped_count 0\r\n"
         << "  >>\"%~4\\patch_bundle.manifest\" echo first_sequence 0\r\n"
         << "  >>\"%~4\\patch_bundle.manifest\" echo last_sequence 2\r\n"
         << "  >>\"%~4\\patch_bundle.manifest\" echo patch_count 3\r\n"
         << "  >\"%~4\\poses.txt\" echo 000001.pcd 0 0 0 1 0 0 0\r\n"
         << "  >>\"%~4\\poses.txt\" echo 000002.pcd 1 0 0 1 0 0 0\r\n"
         << "  >>\"%~4\\poses.txt\" echo 000003.pcd 2 0 0 1 0 0 0\r\n"
         << "  >\"%~4\\map_optimization.json\" echo {\"schema\":\"lingtu.map_optimization.v1\",\"success\":true,\"performed\":true,\"code\":\"optimized\",\"converged\":true,\"pose_count\":3,\"patch_count\":3,\"factor_count\":2}\r\n"
         << "  echo {\"ok\":true,\"performed\":true,\"code\":\"optimized\",\"message\":\"optimized\",\"pose_count\":3,\"factor_count\":2,\"sequential_count\":1,\"loop_count\":1}\r\n"
         << "  exit /b 0\r\n"
         << ")\r\n"
         << "if exist \"%~2\\under_connected_3\" (\r\n"
         << "  copy /y \"%~2\\map.pcd\" \"%~4\\patches\\000003.pcd\" > nul\r\n"
         << "  >\"%~4\\patch_bundle.manifest\" echo LINGTU_PATCH_BUNDLE_V1\r\n"
         << "  >>\"%~4\\patch_bundle.manifest\" echo complete 1\r\n"
         << "  >>\"%~4\\patch_bundle.manifest\" echo dropped_count 0\r\n"
         << "  >>\"%~4\\patch_bundle.manifest\" echo first_sequence 0\r\n"
         << "  >>\"%~4\\patch_bundle.manifest\" echo last_sequence 2\r\n"
         << "  >>\"%~4\\patch_bundle.manifest\" echo patch_count 3\r\n"
         << "  >\"%~4\\poses.txt\" echo 000001.pcd 0 0 0 1 0 0 0\r\n"
         << "  >>\"%~4\\poses.txt\" echo 000002.pcd 1 0 0 1 0 0 0\r\n"
         << "  >>\"%~4\\poses.txt\" echo 000003.pcd 2 0 0 1 0 0 0\r\n"
         << "  >\"%~4\\map_optimization.json\" echo {\"schema\":\"lingtu.map_optimization.v1\",\"success\":true,\"performed\":true,\"code\":\"optimized\",\"converged\":true,\"pose_count\":3,\"patch_count\":3,\"factor_count\":1}\r\n"
         << "  echo {\"ok\":true,\"performed\":true,\"code\":\"optimized\",\"message\":\"optimized\",\"pose_count\":3,\"factor_count\":1,\"sequential_count\":0,\"loop_count\":1}\r\n"
         << "  exit /b 0\r\n"
         << ")\r\n"
         << "(echo LINGTU_PATCH_BUNDLE_V1&echo complete 1&echo dropped_count 0&echo first_sequence 0&echo last_sequence 1&echo patch_count 2)>\"%~4\\patch_bundle.manifest\"\r\n"
         << "(echo 000001.pcd 0 0 0 1 0 0 0&echo 000002.pcd 1 0 0 1 0 0 0)>\"%~4\\poses.txt\"\r\n"
         << "echo {\"schema\":\"lingtu.map_optimization.v1\",\"success\":true,\"performed\":true,\"code\":\"optimized\",\"converged\":true,\"pose_count\":2,\"patch_count\":2,\"factor_count\":2}>\"%~4\\map_optimization.json\"\r\n"
         << "if exist \"%~2\\bad_report\" echo {\"schema\":\"lingtu.map_optimization.v1\",\"success\":false,\"code\":\"optimized\",\"converged\":true,\"pose_count\":2,\"patch_count\":2,\"factor_count\":2}>\"%~4\\map_optimization.json\"\r\n"
         << "if exist \"%~2\\bad_counts\" echo {\"schema\":\"lingtu.map_optimization.v1\",\"success\":true,\"code\":\"optimized\",\"converged\":true,\"pose_count\":2,\"patch_count\":2,\"factor_count\":1}>\"%~4\\map_optimization.json\"\r\n"
         << "if exist \"%~2\\bad_manifest\" (echo LINGTU_PATCH_BUNDLE_V1&echo complete 1&echo dropped_count 0&echo first_sequence 0&echo last_sequence 2&echo patch_count 3)>\"%~4\\patch_bundle.manifest\"\r\n"
         << "if exist \"%~2\\bad_pose_set\" echo other.pcd 0 0 0 1 0 0 0 >\"%~4\\poses.txt\"\r\n"
         << "if exist \"%~2\\missing_scan_origin\" del /q \"%~4\\scan_origin.txt\"\r\n"
         << "if exist \"%~2\\performed_without_loop\" (echo {\"ok\":true,\"performed\":true,\"code\":\"optimized\",\"message\":\"optimized\",\"pose_count\":2,\"factor_count\":1,\"sequential_count\":1,\"loop_count\":0} & exit /b 0)\r\n"
         << "echo {\"ok\":true,\"performed\":true,\"code\":\"optimized\",\"message\":\"optimized\",\"pose_count\":2,\"factor_count\":2,\"sequential_count\":1,\"loop_count\":1}\r\n";
  }
#else
  const auto script = root / (fail ? "pgo_fail.sh" : "pgo.sh");
  std::ofstream file(script, std::ios::binary);
    file << "#!/bin/sh\n";
  if (fail) {
    file << "exit 7\n";
  } else {
    file << "[ \"$5\" = \"--constraints\" ] || [ \"$5\" = \"--auto-constraints\" ] || exit 18\n"
         << "if [ -f \"$2/force_skip\" ]; then\n"
         << "  printf '{\"ok\":true,\"performed\":false,\"code\":\"no_verified_loops\",\"message\":\"no verified loop constraints\",\"pose_count\":2,\"factor_count\":1,\"sequential_count\":1,\"loop_count\":0}\\n'\n"
         << "  exit 0\n"
         << "fi\n"
         << "if [ -f \"$2/auto_skip\" ]; then\n"
         << "  [ \"$5\" = \"--auto-constraints\" ] || exit 19\n"
         << "  printf '{\"ok\":true,\"performed\":false,\"code\":\"no_verified_loops\",\"message\":\"no verified loop constraints\",\"pose_count\":2,\"factor_count\":1,\"sequential_count\":1,\"loop_count\":0}\\n'\n"
         << "  exit 0\n"
         << "fi\n"
         << "if [ -f \"$2/auto_skip_incomplete_with_loop\" ]; then\n"
         << "  [ \"$5\" = \"--auto-constraints\" ] || exit 19\n"
         << "  printf '{\"ok\":true,\"performed\":false,\"code\":\"sequential_chain_incomplete\",\"message\":\"graph remains disconnected\",\"pose_count\":3,\"factor_count\":1,\"sequential_count\":0,\"loop_count\":1}\\n'\n"
         << "  exit 0\n"
         << "fi\n"
         << "if [ \"$5\" = \"--constraints\" ] && ! grep -q 'RIGHT_TANGENT omega_x omega_y omega_z upsilon_x upsilon_y upsilon_z' \"$6\"; then\n"
         << "  printf '{\"ok\":false,\"performed\":false,\"code\":\"pgo_constraints_invalid\",\"message\":\"invalid constraints\",\"pose_count\":0,\"factor_count\":0,\"sequential_count\":0,\"loop_count\":0}\\n'\n"
         << "  exit 7\n"
         << "fi\n"
         << "mkdir -p \"$4/patches\"\n"
         << "cp \"$2/map.pcd\" \"$4/map.pcd\"\n"
         << "cp \"$2/map.pcd\" \"$4/patches/000001.pcd\"\n"
         << "cp \"$2/map.pcd\" \"$4/patches/000002.pcd\"\n"
         << "cp \"$2/scan_origin.txt\" \"$4/scan_origin.txt\"\n"
         << "if [ -f \"$2/loop_bridged_3\" ]; then\n"
         << "  cp \"$2/map.pcd\" \"$4/patches/000003.pcd\"\n"
         << "  printf 'LINGTU_PATCH_BUNDLE_V1\\ncomplete 1\\ndropped_count 0\\nfirst_sequence 0\\nlast_sequence 2\\npatch_count 3\\n' > \"$4/patch_bundle.manifest\"\n"
         << "  printf '000001.pcd 0 0 0 1 0 0 0\\n000002.pcd 1 0 0 1 0 0 0\\n000003.pcd 2 0 0 1 0 0 0\\n' > \"$4/poses.txt\"\n"
         << "  printf '{\"schema\":\"lingtu.map_optimization.v1\",\"success\":true,\"performed\":true,\"code\":\"optimized\",\"converged\":true,\"pose_count\":3,\"patch_count\":3,\"factor_count\":2}\\n' > \"$4/map_optimization.json\"\n"
         << "  printf '{\"ok\":true,\"performed\":true,\"code\":\"optimized\",\"message\":\"optimized\",\"pose_count\":3,\"factor_count\":2,\"sequential_count\":1,\"loop_count\":1}\\n'\n"
         << "  exit 0\n"
         << "fi\n"
         << "if [ -f \"$2/under_connected_3\" ]; then\n"
         << "  cp \"$2/map.pcd\" \"$4/patches/000003.pcd\"\n"
         << "  printf 'LINGTU_PATCH_BUNDLE_V1\\ncomplete 1\\ndropped_count 0\\nfirst_sequence 0\\nlast_sequence 2\\npatch_count 3\\n' > \"$4/patch_bundle.manifest\"\n"
         << "  printf '000001.pcd 0 0 0 1 0 0 0\\n000002.pcd 1 0 0 1 0 0 0\\n000003.pcd 2 0 0 1 0 0 0\\n' > \"$4/poses.txt\"\n"
         << "  printf '{\"schema\":\"lingtu.map_optimization.v1\",\"success\":true,\"performed\":true,\"code\":\"optimized\",\"converged\":true,\"pose_count\":3,\"patch_count\":3,\"factor_count\":1}\\n' > \"$4/map_optimization.json\"\n"
         << "  printf '{\"ok\":true,\"performed\":true,\"code\":\"optimized\",\"message\":\"optimized\",\"pose_count\":3,\"factor_count\":1,\"sequential_count\":0,\"loop_count\":1}\\n'\n"
         << "  exit 0\n"
         << "fi\n"
         << "printf 'LINGTU_PATCH_BUNDLE_V1\\ncomplete 1\\ndropped_count 0\\nfirst_sequence 0\\nlast_sequence 1\\npatch_count 2\\n' > \"$4/patch_bundle.manifest\"\n"
         << "printf '000001.pcd 0 0 0 1 0 0 0\\n000002.pcd 1 0 0 1 0 0 0\\n' > \"$4/poses.txt\"\n"
         << "printf '{\"schema\":\"lingtu.map_optimization.v1\",\"success\":true,\"performed\":true,\"code\":\"optimized\",\"converged\":true,\"pose_count\":2,\"patch_count\":2,\"factor_count\":2}\\n' > \"$4/map_optimization.json\"\n"
         << "[ ! -f \"$2/bad_report\" ] || printf '{\"schema\":\"lingtu.map_optimization.v1\",\"success\":false,\"code\":\"optimized\",\"converged\":true,\"pose_count\":2,\"patch_count\":2,\"factor_count\":2}\\n' > \"$4/map_optimization.json\"\n"
         << "[ ! -f \"$2/bad_counts\" ] || printf '{\"schema\":\"lingtu.map_optimization.v1\",\"success\":true,\"code\":\"optimized\",\"converged\":true,\"pose_count\":2,\"patch_count\":2,\"factor_count\":1}\\n' > \"$4/map_optimization.json\"\n"
         << "[ ! -f \"$2/bad_manifest\" ] || printf 'LINGTU_PATCH_BUNDLE_V1\\ncomplete 1\\ndropped_count 0\\nfirst_sequence 0\\nlast_sequence 2\\npatch_count 3\\n' > \"$4/patch_bundle.manifest\"\n"
         << "[ ! -f \"$2/bad_pose_set\" ] || printf 'other.pcd 0 0 0 1 0 0 0\\n' > \"$4/poses.txt\"\n"
         << "[ ! -f \"$2/missing_scan_origin\" ] || rm -f \"$4/scan_origin.txt\"\n"
         << "if [ -f \"$2/performed_without_loop\" ]; then\n"
         << "  printf '{\"ok\":true,\"performed\":true,\"code\":\"optimized\",\"message\":\"optimized\",\"pose_count\":2,\"factor_count\":1,\"sequential_count\":1,\"loop_count\":0}\\n'\n"
         << "  exit 0\n"
         << "fi\n"
         << "printf '{\"ok\":true,\"performed\":true,\"code\":\"optimized\",\"message\":\"optimized\",\"pose_count\":2,\"factor_count\":2,\"sequential_count\":1,\"loop_count\":1}\\n'\n";
  }
  file.close();
  std::filesystem::permissions(
      script,
      std::filesystem::perms::owner_exec |
          std::filesystem::perms::owner_read |
          std::filesystem::perms::owner_write,
      std::filesystem::perm_options::add);
#endif
  return script;
}

std::filesystem::path WriteSlowPgo(const std::filesystem::path& root) {
#if defined(_WIN32)
  const auto script = root / "pgo_slow.cmd";
  std::ofstream file(script, std::ios::binary);
  file << "@echo off\r\n"
       << "ping -n 2 127.0.0.1 > nul\r\n";
#else
  const auto script = root / "pgo_slow.sh";
  std::ofstream file(script, std::ios::binary);
  file << "#!/bin/sh\n"
       << "sleep 1\n";
  file.close();
  std::filesystem::permissions(
      script,
      std::filesystem::perms::owner_exec |
          std::filesystem::perms::owner_read |
          std::filesystem::perms::owner_write,
      std::filesystem::perm_options::add);
#endif
  return script;
}

void WriteValidConstraints(const std::filesystem::path& path) {
  std::ofstream file(path, std::ios::binary);
  file << "LINGTU_PGO_CONSTRAINTS_V1\n"
       << "T_from_to tx ty tz qw qx qy qz\n"
       << "RIGHT_TANGENT omega_x omega_y omega_z upsilon_x upsilon_y upsilon_z\n"
       << "UPPER_TRIANGLE row_major 21\n"
       << "0 1 1 0 0 1 0 0 0 "
       << "1 0 0 0 0 0 1 0 0 0 0 1 0 0 0 1 0 0 1 0 1\n";
}

SaveMapRequest Request(
    const std::string& request_id,
    const std::string& map_id) {
  SaveMapRequest request;
  request.request_id = request_id;
  request.map_id = map_id;
  request.source.dynamic_filter_enabled = false;
  request.require.semantic = false;
  return request;
}

MapSnapshot Snapshot(const std::string& id, const std::filesystem::path& source) {
  MapSnapshot snapshot;
  snapshot.snapshot_id = id;
  snapshot.source_dir = source;
  snapshot.frame_id = "map";
  snapshot.captured_at_ns = 1;
  snapshot.first_sequence = 1U;
  snapshot.last_sequence = 1U;
  snapshot.slam_boot_id = "slam-test-boot";
  snapshot.product_session_id = "save-map-test-session";
  snapshot.reset_epoch = 1U;
  snapshot.observation_sequence = 1U;
  snapshot.source_point_count = 4U;
  snapshot.slam_healthy = true;
  return snapshot;
}

std::filesystem::path WorkMapDir(
    const MapStore& store,
    const std::string& job_id,
    const std::string& map_id) {
#if defined(_WIN32)
  return std::filesystem::temp_directory_path() / "lt_maps" / job_id / "maps" / map_id;
#else
  return store.RootDir() / ".save_jobs" / job_id / "work" / "maps" / map_id;
#endif
}

lingtu::maps::SaveMapStatus WaitTerminal(SaveMapEngine& engine, const std::string& id) {
  const auto status = engine.Wait(id, std::chrono::seconds(30));
  Require(status.has_value(), "SaveMap job disappeared: " + id);
  Require(
      status->state == SaveJobState::kSucceeded ||
          status->state == SaveJobState::kFailed ||
          status->state == SaveJobState::kCancelled,
      "SaveMap job did not reach terminal state: " + id);
  return *status;
}

void WaitPhase(SaveMapEngine& engine, const std::string& id, SavePhase phase) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::chrono::steady_clock::now() < deadline) {
    const auto status = engine.GetStatus(id);
    if (status.has_value() && status->phase == phase) {
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  Fail("SaveMap job did not enter expected phase");
}

void TestReoptimize(const std::filesystem::path& root) {
  const auto source = root / "reoptimize-source";
  WriteCompletePatchBundle(source, 3.0, 2U);
  const std::string online_report =
      R"({"schema":"lingtu.map_optimization.v1","backend":"lio_sam_isam2","success":true,"performed":true,"pose_count":2,"loop_count":1})";
  std::ofstream(source / "map_optimization.json") << online_report;
  MapStore store(MapStoreConfig{root / "reoptimize-store"});
  const auto optimizer = WriteFakePgo(root);
  {
    SaveMapEngine engine(store);
    auto request = Request("original", "reoptimized");
    request.pgo.executable = optimizer.string();
    Require(engine.Begin(request).accepted, "reoptimization source request rejected");
    Require(engine.ProvideSnapshot("original", Snapshot("original", source)).accepted,
            "reoptimization source snapshot rejected");
    const auto original = WaitTerminal(engine, "original");
    Require(original.state == SaveJobState::kSucceeded, "online source save failed");
    Require(ReadFile(original.map_dir / "map_optimization.json") == online_report,
            "normal online save unexpectedly ran offline optimization");
    const auto before_epoch = store.ContentEpoch("reoptimized");
    const auto started = engine.Reoptimize("original", "reoptimize");
    Require(started.accepted && !started.replayed && started.status.job_id == "reoptimize" &&
                started.status.source_job_id == "original",
            "reoptimization did not create a separate task");
    Require(engine.Reoptimize("original", "reoptimize").replayed,
            "same reoptimization request was started twice");
    const auto conflict = engine.Reoptimize("other", "reoptimize");
    Require(!conflict.accepted && conflict.reason_code == "idempotency_conflict",
            "reoptimization request_id accepted another source");
    const auto optimized = WaitTerminal(engine, "reoptimize");
    Require(optimized.state == SaveJobState::kSucceeded,
            "online snapshot was not reoptimized: " + optimized.message);
    Require(lingtu::maps::JsonObjectStringAtPath(
                ReadFile(optimized.map_dir / "map_optimization.json"), {"code"}) == "optimized" &&
                store.ContentEpoch("reoptimized") > before_epoch,
            "reoptimization did not publish a new optimized map version");
    Require(ReadFile(original.capture_dir / "map_optimization.json") == online_report &&
                ReadFile(optimized.capture_dir / "map_optimization.json") == online_report &&
                engine.GetStatus("original")->state == SaveJobState::kSucceeded,
            "reoptimization altered the original online report or task");
  }
  const auto reoptimize_dir = store.RootDir() / ".save_jobs" / "reoptimize";
  ReplaceStateValue(reoptimize_dir / "job.state", "state", "QUEUED");
  ReplaceStateValue(reoptimize_dir / "job.state", "map_committed", "0");
  std::filesystem::rename(reoptimize_dir / "capture", reoptimize_dir / "completed-capture");
  {
    std::atomic<bool> fail_before_copy{true};
    SaveMapHooks hooks;
    hooks.forced_failure = [&](const std::string& id, SavePhase phase) -> std::optional<std::string> {
      if (id == "reoptimize-copy-fail" && phase == SavePhase::kValidate &&
          fail_before_copy.exchange(false)) return "archive copy has not started";
      return std::nullopt;
    };
    SaveMapEngine recovered(store, hooks);
    const auto status = WaitTerminal(recovered, "reoptimize");
    Require(status.state == SaveJobState::kSucceeded && status.source_job_id == "original" &&
                status.source_saved && status.recovered &&
                recovered.Reoptimize("original", "reoptimize").replayed,
            "queued reoptimization did not recover before its archive copy");
    Require(recovered.Reoptimize("original", "reoptimize-copy-fail").accepted,
            "pre-copy reoptimization failure was not queued");
    const auto before_copy = WaitTerminal(recovered, "reoptimize-copy-fail");
    Require(before_copy.state == SaveJobState::kFailed && !before_copy.source_saved,
            "archive was copied before the pre-copy failure");
    const auto retry = recovered.Retry("reoptimize-copy-fail");
    Require(retry.accepted && retry.status.state == SaveJobState::kQueued &&
                WaitTerminal(recovered, "reoptimize-copy-fail").state == SaveJobState::kSucceeded,
            "reoptimization retry requested a live SLAM snapshot instead of its archive");
    const auto original = recovered.GetStatus("original");
    const auto current = ReadFile(store.MapPath("reoptimized") / "map_optimization.json");
    std::ofstream(original->capture_dir / "auto_skip") << "1\n";
    Require(recovered.Reoptimize("original", "reoptimize-skip").accepted,
            "no-loop reoptimization was not queued");
    const auto skipped = WaitTerminal(recovered, "reoptimize-skip");
    Require(skipped.state == SaveJobState::kFailed && skipped.reason_code == "no_verified_loops" &&
                skipped.source_saved,
            "unperformed reoptimization was reported as successful");
    Require(ReadFile(store.MapPath("reoptimized") / "map_optimization.json") == current,
            "failed reoptimization replaced the valid map");
    std::filesystem::remove(original->capture_dir / "patches" / "000001.pcd");
    const auto missing = recovered.Reoptimize("original", "reoptimize-incomplete");
    Require(!missing.accepted && missing.reason_code == "patch_bundle_incomplete" &&
                !recovered.GetStatus("reoptimize-incomplete").has_value(),
            "reoptimization accepted an incomplete patch bundle");
  }

  const auto failed_source = root / "reoptimize-fail-source";
  WriteCompletePatchBundle(failed_source, 4.0, 2U);
  std::ofstream(failed_source / "map_optimization.json") << online_report;
  SaveMapEngine engine(store);
  auto request = Request("original-fail", "reoptimize-fail-map");
  request.pgo.executable = WriteFakePgo(root, true).string();
  Require(engine.Begin(request).accepted &&
              engine.ProvideSnapshot(request.request_id, Snapshot("fail-source", failed_source)).accepted,
          "failing optimizer source was rejected");
  const auto saved = WaitTerminal(engine, request.request_id);
  Require(saved.state == SaveJobState::kSucceeded, "online save ran the failing offline optimizer");
  const auto saved_map = ReadFile(saved.map_dir / "map.pcd");
  Require(engine.Reoptimize(request.request_id, "reoptimize-fail").accepted,
          "failing reoptimization was not queued");
  const auto failed = WaitTerminal(engine, "reoptimize-fail");
  Require(failed.state == SaveJobState::kFailed && failed.reason_code == "pgo_failed" &&
              failed.source_saved && ReadFile(saved.map_dir / "map.pcd") == saved_map &&
              ReadFile(saved.capture_dir / "map_optimization.json") == online_report,
          "optimizer failure lost or replaced the original map");
}

void TestNoGoSave(const std::filesystem::path& root) {
  const auto original_source = root / "no-go-original-source";
  const auto replacement_source = root / "no-go-replacement-source";
  const std::string online_report =
      R"({"schema":"lingtu.map_optimization.v1","backend":"lio_sam_isam2","success":true,"performed":true,"pose_count":2,"loop_count":1})";
  for (const auto& entry : {std::make_pair(original_source, 3.0),
                            std::make_pair(replacement_source, 4.0)}) {
    WriteCompletePatchBundle(entry.first, entry.second, 2U);
    std::ofstream(entry.first / "map_optimization.json") << online_report;
  }
  MapStore store(MapStoreConfig{root / "no-go-save-store"});
  SaveMapEngine engine(store);
  auto request = Request("no-go-original", "restricted");
  request.pgo.executable = WriteFakePgo(root).string();
  Require(engine.Begin(request).accepted &&
              engine.ProvideSnapshot(request.request_id, Snapshot("original", original_source)).accepted,
          "no-go source save was rejected");
  const auto original = WaitTerminal(engine, request.request_id);
  Require(original.state == SaveJobState::kSucceeded, "no-go source save failed");

  lingtu::maps::MapPipelineCore pipeline(store);
  const lingtu::maps::NoGoRegion region{"door", {1, 2, 0}, {2, 3, 2}};
  Require(lingtu::maps::JsonObjectBoolAtPath(
      pipeline.SetNoGoRegionJson("restricted", region, store.ContentEpoch("restricted")),
      {"success"}) == true, "could not add the saved no-go policy");
  const auto map_dir = store.MapPath("restricted");
  const auto policy_path = map_dir / lingtu::maps::kNoGoFilename;
  const auto policy = ReadFile(policy_path);
  const auto before = ReadFile(map_dir / "map.pcd");
  auto epoch = store.ContentEpoch("restricted");
  Require(!std::filesystem::exists(original.capture_dir / lingtu::maps::kNoGoFilename),
          "no-go policy incorrectly appeared in the original scan archive");

  auto replacement = Request("no-go-replacement", "restricted");
  Require(engine.Begin(replacement).accepted &&
              engine.ProvideSnapshot(replacement.request_id, Snapshot("replacement", replacement_source)).accepted,
          "no-go same-name save was rejected");
  const auto saved = WaitTerminal(engine, replacement.request_id);
  Require(saved.state == SaveJobState::kSucceeded &&
              ReadFile(map_dir / "map.pcd") != before && store.ContentEpoch("restricted") > epoch,
          "no-go same-name save did not publish replacement geometry");
  Require(ReadFile(policy_path) == policy && lingtu::maps::ReadNoGoRegions(map_dir).size() == 1,
          "same-name SaveMap lost or changed the saved no-go policy");

  epoch = store.ContentEpoch("restricted");
  Require(engine.Reoptimize("no-go-original", "no-go-reoptimize").accepted,
          "no-go reoptimization was rejected");
  const auto optimized = WaitTerminal(engine, "no-go-reoptimize");
  Require(optimized.state == SaveJobState::kSucceeded && store.ContentEpoch("restricted") > epoch &&
              ReadFile(policy_path) == policy,
          "reoptimization from an older scan archive lost the current no-go policy");

  const auto good_map = ReadFile(map_dir / "map.pcd");
  const auto good_metadata = ReadFile(map_dir / "metadata.json");
  epoch = store.ContentEpoch("restricted");
  const std::string invalid_policy = "{invalid no-go policy\n";
  std::ofstream(policy_path, std::ios::binary | std::ios::trunc) << invalid_policy;
  auto invalid = Request("no-go-invalid", "restricted");
  Require(engine.Begin(invalid).accepted &&
              engine.ProvideSnapshot(invalid.request_id, Snapshot("invalid-policy", replacement_source)).accepted,
          "invalid-policy save was not admitted for processing");
  const auto failed = WaitTerminal(engine, invalid.request_id);
  Require(failed.state == SaveJobState::kFailed && failed.source_saved,
          "invalid no-go policy was silently replaced by a successful save");
  Require(store.ContentEpoch("restricted") == epoch && ReadFile(map_dir / "map.pcd") == good_map &&
              ReadFile(map_dir / "metadata.json") == good_metadata && ReadFile(policy_path) == invalid_policy,
          "invalid no-go policy failure changed the previous map, identity or policy evidence");
}

void TestManualSource(const std::filesystem::path& root) {
  MapStore store(MapStoreConfig{root / "manual_maps"});
  const auto source = root / "manual_source";
  WriteAsciiPcd(source / "map.pcd");
  const auto source_bytes = ReadFile(source / "map.pcd");
  auto request = Request("manual_source", "manual_map");
  request.auto_process = false;
  std::filesystem::path archived_source;
  {
    SaveMapEngine engine(store);
    Require(engine.Begin(request).accepted, "manual source request rejected");
    Require(!engine.GetSource(request.request_id).has_value() &&
                !engine.Process(request.request_id).accepted,
            "processing accepted a source before its receipt");
    const auto captured = engine.ProvideSnapshot(request.request_id, Snapshot("manual_capture", source));
    Require(captured.accepted && captured.status.state == SaveJobState::kCaptured &&
                captured.status.phase == SavePhase::kCapture && captured.status.source_saved,
            "manual source was not durably captured before processing");
    const auto path = engine.GetSource(request.request_id);
    Require(path.has_value() && ReadFile(*path) == source_bytes &&
                !std::filesystem::exists(store.MapPath(request.map_id)),
            "raw capture changed bytes or published a map before processing");
    archived_source = *path;
    auto conflicting = request;
    conflicting.auto_process = true;
    Require(!engine.Begin(conflicting).accepted,
            "request id reused with a different processing policy");
  }
  {
    SaveMapEngine engine(store);
    const auto restored = engine.GetStatus(request.request_id);
    Require(restored.has_value() && restored->state == SaveJobState::kCaptured && restored->source_saved &&
                !std::filesystem::exists(store.MapPath(request.map_id)),
            "manual capture was processed automatically after restart");
    const auto cancelled = engine.Cancel(request.request_id);
    Require(cancelled.accepted && cancelled.status.state == SaveJobState::kCancelled &&
                cancelled.status.source_saved && engine.GetSource(request.request_id) == archived_source,
            "cancelling manual processing lost the source archive");
    Require(engine.Process(request.request_id).accepted,
            "manual processing could not start from a cancelled archive");
    const auto replay = engine.Process(request.request_id);
    Require(replay.accepted && replay.replayed, "manual start was not idempotent");
    const auto completed = WaitTerminal(engine, request.request_id);
    Require(completed.state == SaveJobState::kSucceeded && completed.source_saved &&
                ReadFile(archived_source) == source_bytes,
            "successful processing lost or changed the raw source");
    Require(engine.Process(request.request_id).replayed,
            "processing an already completed job started it again");
  }
  // Older successful jobs deleted their raw capture and had no auto_process field.
  std::filesystem::remove_all(archived_source.parent_path());
  const auto state_path = store.RootDir() / ".save_jobs" / request.request_id / "job.state";
  auto state = ReadFile(state_path);
  Require(state.find("source_saved=") == std::string::npos,
          "source_saved was persisted as a second source of truth");
  const auto field = state.find("auto_process=");
  Require(field != std::string::npos, "processing policy was not persisted");
  state.erase(field, state.find('\n', field) - field + 1U);
  std::ofstream(state_path, std::ios::binary | std::ios::trunc) << state;
  {
    SaveMapEngine engine(store);
    const auto historical = engine.GetStatus(request.request_id);
    Require(historical.has_value() && historical->state == SaveJobState::kSucceeded &&
                !historical->source_saved && !engine.GetSource(request.request_id).has_value(),
            "old completed job claimed a deleted raw source");
    request.auto_process = true;
    Require(engine.Begin(request).accepted, "old processing policy did not default to automatic");
  }
}

void TestRetryAfterFailure(const std::filesystem::path& root) {
  MapStore store(MapStoreConfig{root / "retry_maps"});
  const auto source = root / "retry_source";
  WriteAsciiPcd(source / "map.pcd");
  std::atomic<bool> fail_commit{true};
  SaveMapHooks hooks;
  hooks.forced_failure = [&](const std::string&, SavePhase phase) -> std::optional<std::string> {
    if (phase == SavePhase::kCommit && fail_commit.load()) return "retry fixture failure";
    return std::nullopt;
  };
  SaveMapEngine engine(store, hooks);
  auto request = Request("retry_after_failure", "retry_map");
  request.require.octomap = true;
  const auto begun = engine.Begin(request);
  Require(begun.accepted, "retry fixture request rejected");
  const auto job_dir = store.RootDir() / ".save_jobs" / request.request_id;
  const auto work_dir = WorkMapDir(store, request.request_id, request.map_id).parent_path().parent_path();
  const auto status_json = lingtu::maps::SaveMapStatusJson(begun.status);
  Require(lingtu::maps::JsonObjectStringAtPath(status_json, {"job_dir"}) == job_dir.string() &&
              lingtu::maps::JsonObjectStringAtPath(status_json, {"work_dir"}) == work_dir.string(),
          "native status does not locate the job and platform workspace");
  Require(engine.ProvideSnapshot(request.request_id, Snapshot("retry_capture", source)).accepted,
          "retry fixture snapshot rejected");
  const auto failed = WaitTerminal(engine, request.request_id);
  Require(failed.state == SaveJobState::kFailed && failed.phase == SavePhase::kCommit && failed.source_saved,
          "failed save lost its actual commit phase");
  const auto captured = ReadFile(failed.capture_dir / "map.pcd");
  Require(!captured.empty() && std::filesystem::is_regular_file(work_dir / "source" / "map.pcd") &&
              std::filesystem::is_directory(work_dir / "maps") &&
              !std::filesystem::exists(work_dir / "i"),
          "failed save did not retain its capture and clearly named workspace");
  Require(!failed.source_report_json.empty() && !failed.artifact_report_json.empty(),
          "retry fixture did not produce both processing reports");
  fail_commit.store(false);
  const auto retried = engine.Retry(request.request_id);
  Require(retried.accepted && retried.status.state == SaveJobState::kQueued &&
              retried.status.source_report_json.empty() && retried.status.artifact_report_json.empty(),
          "retry retained reports from the previous attempt");
  const auto saved = WaitTerminal(engine, request.request_id);
  const auto saved_points = lingtu::maps::LoadPcdXyz(saved.map_dir / "map.pcd");
  Require(saved.state == SaveJobState::kSucceeded && saved.phase == SavePhase::kDone &&
              saved_points.ok && saved_points.points.size() == 4U &&
              saved_points.points.front().x == 0.0F && saved_points.points.back().x == 0.5F,
          "retry did not finish from the retained capture");
  Require(saved.source_saved && std::filesystem::is_regular_file(saved.capture_dir / "map.pcd") &&
              !std::filesystem::exists(work_dir) &&
              std::filesystem::is_regular_file(job_dir / "job.state") &&
              std::filesystem::is_regular_file(job_dir / "events.jsonl"),
          "successful retry lost its source archive or retained its workspace");
}

void TestDerivedArtifactInvalidation(const std::filesystem::path& root) {
  MapStore store(MapStoreConfig{root / "derived_maps"});
  lingtu::maps::MapPipelineCore pipeline(store);
  const auto map = store.MapPath("derived");
  WriteAsciiPcd(map / "map.pcd");
  lingtu::maps::OctomapBuildOptions options;
  const auto succeeded = [](const std::string& result) {
    Require(lingtu::maps::JsonObjectBoolAtPath(result, {"success"}) == true,
            "artifact rebuild failed: " + result);
  };
  const auto no_derived = [&]() {
    Require(!std::filesystem::exists(map / "esdf.npz") &&
                !std::filesystem::exists(map / "traversability.npz"),
            "occupancy rebuild retained obsolete derived layers");
    const auto record = store.GetMapRecord("derived");
    Require(record.has_value(), "rebuilt map disappeared");
    for (const auto& artifact : record->artifacts) {
      Require(artifact.type != lingtu::maps::ArtifactType::kEsdf &&
                  artifact.type != lingtu::maps::ArtifactType::kTraversability,
              "map still advertises an invalidated derived layer");
    }
  };
  succeeded(pipeline.BuildNavigationPackageJson("derived", options, true, true));
  const auto old_esdf = ReadFile(map / "esdf.npz");
  const auto old_traversability = ReadFile(map / "traversability.npz");
  const auto old_epoch = store.ContentEpoch("derived");
#if defined(_WIN32)
  _putenv_s("LINGTU_MAPS_INJECT_PUBLISH_FAILURE_AFTER", "3");
#else
  setenv("LINGTU_MAPS_INJECT_PUBLISH_FAILURE_AFTER", "3", 1);
#endif
  const auto failed = pipeline.BuildOccupancySnapshotJson("derived");
#if defined(_WIN32)
  _putenv_s("LINGTU_MAPS_INJECT_PUBLISH_FAILURE_AFTER", "");
#else
  unsetenv("LINGTU_MAPS_INJECT_PUBLISH_FAILURE_AFTER");
#endif
  Require(lingtu::maps::JsonObjectBoolAtPath(failed, {"success"}) == false &&
              lingtu::maps::JsonObjectBoolAtPath(failed, {"rolled_back"}) == true,
          "failed occupancy publication did not roll back");
  Require(ReadFile(map / "esdf.npz") == old_esdf &&
              ReadFile(map / "traversability.npz") == old_traversability &&
              store.ContentEpoch("derived") == old_epoch,
          "failed occupancy publication lost the previous derived layers");

  succeeded(pipeline.BuildOccupancySnapshotJson("derived"));
  no_derived();
  succeeded(pipeline.BuildTraversabilityArtifactJson("derived"));
  succeeded(pipeline.BuildEsdfArtifactJson("derived"));
  Require(std::filesystem::exists(map / "esdf.npz") &&
              !std::filesystem::exists(map / "traversability.npz"),
          "ESDF rebuild retained obsolete traversability");
  succeeded(pipeline.BuildNavigationPackageJson("derived", options, true, true));
  succeeded(pipeline.BuildNavigationPackageJson("derived", options, true, false));
  Require(std::filesystem::exists(map / "esdf.npz") &&
              !std::filesystem::exists(map / "traversability.npz"),
          "navigation package retained an omitted traversability layer");
  succeeded(pipeline.BuildNavigationPackageJson("derived", options, false, false));
  no_derived();
  Require(!std::filesystem::exists(map / "occupancy.npz") &&
              !std::filesystem::exists(map / "map.pgm") &&
              !std::filesystem::exists(map / "map.yaml"),
          "3D navigation package retained an omitted 2D projection");
  succeeded(pipeline.BuildNavigationPackageJson("derived", options, false, false, true));
  Require(std::filesystem::exists(map / "occupancy.npz"),
          "explicit occupancy request was ignored");

  lingtu::maps::SourceCommitOptions source_options;
  source_options.dynamic_filter_enabled = false;
  const auto source = root / "no_optimization_source";
  WriteAsciiPcd(source / "map.pcd");
  const auto source_result = pipeline.CommitSavedSourceJson("raw", source, source_options);
  succeeded(source_result);
  Require(source_result.find("\"optimization\":null") != std::string::npos,
          "missing optimization report was not reported as unknown");
}

void TestRealSavedSourceCleaner(const std::filesystem::path& root, const std::string& command) {
  const auto source=root/"dufo_source";
  std::filesystem::create_directories(source/"patches");
  std::ofstream(source/"map.pcd")
      << "VERSION 0.7\nFIELDS x y z intensity normal_x normal_y normal_z curvature\n"
         "SIZE 4 4 4 4 4 4 4 4\nTYPE F F F F F F F F\nCOUNT 1 1 1 1 1 1 1 1\n"
         "WIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA ascii\n"
         "2.025 .025 .025 11 0 0 1 .1\n4 0 0 12 0 1 0 .2\n10 10 10 13 1 0 0 .3\n";
  const auto original=ReadFile(source/"map.pcd");
  std::ofstream(source/"patches/a.pcd")
      << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
         "WIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA ascii\n2.025 .025 .025\n4 0 0\n";
  std::ofstream scan(source/"patches/b.pcd");
  scan<<"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
        "WIDTH 1681\nHEIGHT 1\nPOINTS 1681\nDATA ascii\n";
  for(int y=-20;y<=20;++y)for(int z=-20;z<=20;++z)scan<<"4 "<<.05*y<<' '<<.05*z<<'\n';
  scan.close();
  std::ofstream(source/"poses.txt")<<"a.pcd 0 0 0 1 0 0 0\nb.pcd 0 0 0 1 0 0 0\n";
  std::ofstream(source/"scan_origin.txt")<<"lidar_origin_in_patch 0 0 0\n";
  MapStore store(MapStoreConfig{root/"dufo_maps"});
  lingtu::maps::MapPipelineCore pipeline(store);
  lingtu::maps::SourceCommitOptions options;
  options.dynamic_filter_required=true;
  options.dynamic_filter_command='"'+command+'"';
  const auto result=pipeline.CommitSavedSourceJson("dufo",source,options);
  Require(lingtu::maps::JsonObjectBoolAtPath(result,{"success"})==true,result);
  Require(result.find("dufomap.")!=std::string::npos,"save pipeline did not call the DUFOMap binary");
  const auto committed=store.MapPath("dufo");
  const auto loaded=lingtu::maps::LoadPcdXyz(committed/"map.pcd");
  Require(loaded.ok && loaded.points.size()==2,"committed clean map did not load");
  Require(ReadFile(committed/"map.before_clean.pcd")==original,"save commit lost full-field original backup");
  Require(ReadFile(committed/"map.removed.pcd").find("normal_x normal_y normal_z curvature")!=std::string::npos,
      "save commit lost removed-point fields");
  const auto good_map=ReadFile(committed/"map.pcd");
  std::filesystem::remove(source/"scan_origin.txt");
  const auto failed=pipeline.CommitSavedSourceJson("dufo",source,options);
  Require(lingtu::maps::JsonObjectBoolAtPath(failed,{"success"})==false,"missing origin accepted by save pipeline");
  Require(ReadFile(committed/"map.pcd")==good_map,"failed cleanup replaced the previous map");
  std::cout<<"real DUFOMap save, reload, backup and failed replacement verified\n";
}

void TestSavedSourceFiltering(const std::filesystem::path& root) {
  const auto source = root / "source_filtering";
  const std::vector<lingtu::maps::PointXyz> points{
      {0, 0, 0}, {0.1F, 0.1F, 0.1F}, {1, 0, 0},
      {std::numeric_limits<float>::quiet_NaN(), 0, 0}};
  std::string error;
  Require(lingtu::maps::WriteBinaryXyzPcd(source / "map.pcd", points, &error), error);
  MapStore store(MapStoreConfig{root / "source_filtering_maps"});
  lingtu::maps::MapPipelineCore pipeline(store);
  lingtu::maps::SourceCommitOptions options;
  options.dynamic_filter_enabled = false;

  const auto saved = pipeline.CommitSavedSourceJson("unfiltered", source, options);
  Require(lingtu::maps::JsonObjectBoolAtPath(saved, {"success"}) == true, saved);
  Require(lingtu::maps::JsonObjectNumberAtPath(saved, {"source_point_count"}) == 3 &&
              lingtu::maps::JsonObjectNumberAtPath(saved, {"point_count"}) == 3,
          "unfiltered source commit lost finite point counts");
  const auto retained = lingtu::maps::LoadPcdXyz(store.MapPath("unfiltered") / "map.pcd");
  Require(retained.ok && retained.points.size() == 3U && retained.points[1].x == 0.1F,
          "unfiltered source commit changed the finite points");

  options.voxel_size = 0.5;
  const auto reduced = pipeline.CommitSavedSourceJson("voxel", source, options);
  Require(lingtu::maps::JsonObjectBoolAtPath(reduced, {"success"}) == true, reduced);
  Require(lingtu::maps::JsonObjectNumberAtPath(reduced, {"source_point_count"}) == 3 &&
              lingtu::maps::JsonObjectNumberAtPath(reduced, {"point_count"}) == 2,
          "voxel source commit changed the source or filtered point count");
  const auto filtered = lingtu::maps::LoadPcdXyz(store.MapPath("voxel") / "map.pcd");
  Require(filtered.ok && filtered.points.size() == 2U && filtered.points[1].x == 1,
          "voxel source commit did not retain one point per voxel");
}

#if defined(_WIN32)
void TestCrossVolumeCommit(const std::filesystem::path& source_root) {
  const auto working_directory = std::filesystem::current_path();
  if (working_directory.root_name() == source_root.root_name()) return;
  const auto job_id = "cross_volume_" +
      std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
  const auto root = working_directory / ("lingtu_maps_" + job_id);
  Require(std::filesystem::create_directory(root), "cross-volume test root already exists");
  const auto source = source_root / job_id;
  WriteAsciiPcd(source / "map.pcd", 3.0);
  std::atomic<bool> copied{false};
  {
    MapStore store(MapStoreConfig{root});
    SaveMapHooks hooks;
    hooks.before_phase = [&](const std::string& id, SavePhase phase) {
      if (phase != SavePhase::kCommit) return;
      Require(std::filesystem::is_regular_file(WorkMapDir(store, id, "map") / "map.pcd") &&
                  std::filesystem::is_regular_file(
                      root / (".save-staging-" + id) / "map.pcd"),
              "cross-volume staging did not use the copy fallback");
      copied.store(true);
    };
    SaveMapEngine engine(store, hooks);
    const auto request = Request(job_id, "map");
    Require(engine.Begin(request).accepted, "cross-volume save request rejected");
    Require(engine.ProvideSnapshot(job_id, Snapshot(job_id, source)).accepted,
            "cross-volume snapshot rejected");
    const auto status = WaitTerminal(engine, job_id);
    Require(copied.load() && status.state == SaveJobState::kSucceeded,
            "cross-volume save failed: " + status.message);
    const auto saved = lingtu::maps::LoadPcdXyz(status.map_dir / "map.pcd");
    Require(saved.ok && saved.points.size() == 4U && saved.points[0].x == 3.0F,
            "cross-volume save changed the committed points");
    Require(status.source_saved && std::filesystem::is_regular_file(status.capture_dir / "map.pcd") &&
                !std::filesystem::exists(WorkMapDir(store, job_id, "map")) &&
                !std::filesystem::exists(root / (".save-staging-" + job_id)),
            "cross-volume save lost its archive or retained staging data");
  }
  std::filesystem::remove_all(root);
  std::cout << "cross-volume commit verified " << source_root.root_name()
            << " -> " << working_directory.root_name() << '\n';
}
#endif

}  // namespace

int main(int argc, char** argv) {
  const auto root = TempRoot();
  if (argc == 2) {
    TestRealSavedSourceCleaner(root, argv[1]);
    std::filesystem::remove_all(root);
    return 0;
  }
  TestManualSource(root);
  TestReoptimize(root);
  TestNoGoSave(root);
  TestRetryAfterFailure(root);
  TestDerivedArtifactInvalidation(root);
  TestSavedSourceFiltering(root);
#if defined(_WIN32)
  TestCrossVolumeCommit(root);
#endif
  const auto source_v1 = root / "snapshots" / "v1";
  WriteAsciiPcd(source_v1 / "map.pcd", 0.0);
  std::ofstream(source_v1 / "scan_origin.txt") << "lidar_origin_in_patch 0.16 0 0.12\n";
  // Like a SLAM save, keep the scan the map came from, so the saved map is
  // replayed from rays and is navigation-ready.
  WriteAsciiPcd(source_v1 / "patches" / "scan_0.pcd", 0.0);
  std::ofstream(source_v1 / "poses.txt") << "scan_0.pcd 0 0 0 1 0 0 0\n";
  std::ofstream(source_v1 / "poses.raw.txt") << "scan_0.pcd 0 0 0 1 0 0 0\n";
  std::ofstream(source_v1 / "trajectory.raw.txt") << "1 0 0 0 0 0 0 1\n";
  WriteAsciiPcd(source_v1 / "map.pcd.preclean", 0.25);
  const auto invalid_source = root / "snapshots" / "invalid";
  std::filesystem::create_directories(invalid_source);
  {
    std::ofstream file(invalid_source / "map.pcd", std::ios::binary);
    file << "not a PCD\n";
  }
  const auto empty_source = root / "snapshots" / "empty";
  std::filesystem::create_directories(empty_source);
  std::ofstream(empty_source / "map.pcd", std::ios::binary);

  MapStore store(MapStoreConfig{root / "maps"});
  {
    SaveMapEngine owner(store);
    bool rejected = false;
    try {
      SaveMapEngine duplicate(store);
    } catch (const std::exception&) {
      rejected = true;
    }
    Require(rejected, "map root accepted two concurrent SaveMap engines");
  }
  SaveMapRequest persisted_pgo = Request("persisted_pgo", "persisted_pgo_map");
  persisted_pgo.pgo.executable = "custom-lt-pgo";
  persisted_pgo.pgo.constraints_file = "custom.constraints";
  persisted_pgo.pgo.timeout_sec = 12.5;
  {
    SaveMapEngine engine(store);
    Require(engine.Begin(persisted_pgo).accepted, "persisted PGO request was rejected");
  }
  {
    SaveMapEngine recovered(store);
    const auto replay = recovered.Begin(persisted_pgo);
    Require(replay.accepted && replay.replayed, "recovered PGO request did not replay");
    auto changed = persisted_pgo;
    changed.pgo.timeout_sec = 13.0;
    const auto conflict = recovered.Begin(changed);
    Require(
        !conflict.accepted && conflict.reason_code == "idempotency_conflict",
        "recovered PGO fields were not part of the request identity");
    Require(recovered.Cancel("persisted_pgo").accepted, "failed to cancel persisted PGO fixture");
  }
  ReplaceStateValue(
      store.RootDir() / ".save_jobs" / "persisted_pgo" / "job.state", "schema", "3");
  {
    SaveMapEngine recovered(store);
    const auto status = recovered.GetStatus("persisted_pgo");
    Require(status.has_value() && status->state == SaveJobState::kCancelled,
            "terminal v3 SaveMap history was not readable");
  }
  {
    SaveMapEngine engine(store);
    auto invalid_pgo_request = Request("invalid_pgo", "invalid_pgo");
    invalid_pgo_request.pgo.constraints_file = "nested/pose_graph.constraints";
    bool invalid_pgo_rejected = false;
    try {
      (void)engine.Begin(invalid_pgo_request);
    } catch (const std::invalid_argument&) {
      invalid_pgo_rejected = true;
    }
    Require(invalid_pgo_rejected, "SaveMap accepted a non-basename PGO constraints file");

    auto unsafe_native_request = Request("unsafe_native", "unsafe_native_map");
    unsafe_native_request.octomap.slam_source = "native_dds";
    unsafe_native_request.allow_unverified_snapshot = true;
    bool unsafe_native_rejected = false;
    try {
      (void)engine.Begin(unsafe_native_request);
    } catch (const std::invalid_argument&) {
      unsafe_native_rejected = true;
    }
    Require(
        unsafe_native_rejected,
        "native_dds SaveMap accepted the unverified snapshot compatibility mode");

    const auto strict_request = Request("missing_receipt", "receipt_gate");
    Require(engine.Begin(strict_request).accepted, "strict SaveMap request was not accepted");
    auto unverified = Snapshot("missing_receipt_snapshot", source_v1);
    unverified.slam_boot_id.clear();
    unverified.product_session_id.clear();
    unverified.reset_epoch = 0U;
    unverified.observation_sequence = 0U;
    unverified.source_point_count = 0U;
    const auto rejected = engine.ProvideSnapshot("missing_receipt", unverified);
    Require(!rejected.accepted, "SaveMap accepted a snapshot without an atomic receipt");
    Require(
        rejected.reason_code == "snapshot_receipt_required",
        "missing snapshot receipt returned the wrong reason");

    auto minimum_request = Request("receipt_too_small", "receipt_too_small");
    minimum_request.minimum_point_count = 5U;
    Require(engine.Begin(minimum_request).accepted, "minimum receipt request was not accepted");
    const auto minimum_rejected =
        engine.ProvideSnapshot("receipt_too_small", Snapshot("receipt_too_small", source_v1));
    Require(!minimum_rejected.accepted, "SaveMap ignored the receipt minimum point count");
    Require(
        minimum_rejected.reason_code == "snapshot_receipt_point_count_too_small",
        "small receipt returned the wrong reason");

    Require(
        engine.Begin(Request("empty_snapshot", "empty_snapshot")).accepted,
        "empty snapshot request was not accepted");
    const auto empty_rejected =
        engine.ProvideSnapshot("empty_snapshot", Snapshot("empty_snapshot", empty_source));
    Require(!empty_rejected.accepted, "SaveMap accepted an empty map.pcd");
    Require(
        empty_rejected.reason_code == "snapshot_pcd_missing",
        "empty map.pcd returned the wrong reason");

    Require(
        engine.Begin(Request("invalid_snapshot", "invalid_snapshot")).accepted,
        "invalid snapshot request was not accepted");
    const auto invalid_provided =
        engine.ProvideSnapshot("invalid_snapshot", Snapshot("invalid_snapshot", invalid_source));
    Require(invalid_provided.accepted, "ingress parsed a non-empty map.pcd");
    const auto invalid_status = WaitTerminal(engine, "invalid_snapshot");
    Require(invalid_status.state == SaveJobState::kFailed,
            "source processing accepted an invalid PCD");
    Require(invalid_status.reason_code == "source_pcd_unreadable",
            "invalid PCD did not fail in source processing");

    Require(
        engine.Begin(Request("receipt_count_differs", "receipt_count_differs")).accepted,
        "receipt-count fixture was not accepted");
    auto differing_receipt = Snapshot("receipt_count_differs", source_v1);
    differing_receipt.source_point_count = 99U;
    Require(engine.ProvideSnapshot("receipt_count_differs", differing_receipt).accepted,
            "SaveMap rescanned map.pcd to compare receipt point count");
    const auto receipt_status = WaitTerminal(engine, "receipt_count_differs");
    Require(receipt_status.state == SaveJobState::kSucceeded,
            "valid source with a sufficient receipt point count did not save: " +
                receipt_status.reason_code + " " + receipt_status.message);

    const auto request = Request("save_v1", "warehouse");
    const auto begin = engine.Begin(request);
    Require(begin.accepted && !begin.replayed, "first SaveMap request was not accepted");
    Require(std::filesystem::is_directory(begin.status.capture_dir), "capture dir missing");
    const auto provided = engine.ProvideSnapshot("save_v1", Snapshot("snapshot_v1", source_v1));
    Require(provided.accepted, "snapshot was not accepted");
    const auto status = WaitTerminal(engine, "save_v1");
    Require(status.state == SaveJobState::kSucceeded, "SaveMap v1 failed: " + status.message);
    Require(status.map_dir == store.MapPath("warehouse"), "SaveMap status did not expose direct map dir");
    Require(std::filesystem::is_regular_file(status.map_dir / "map.pcd"), "map.pcd missing");
    Require(ReadFile(status.map_dir / "scan_origin.txt") == ReadFile(source_v1 / "scan_origin.txt"),
            "SaveMap lost calibrated scan origin");
    for (const auto* filename : {"poses.raw.txt", "trajectory.raw.txt"})
      Require(ReadFile(status.map_dir / filename) == ReadFile(source_v1 / filename),
              "SaveMap lost original LIO evidence");
    Require(ReadFile(status.map_dir / "map.before_clean.pcd") == ReadFile(source_v1 / "map.pcd.preclean"),
            "SaveMap lost the original pre-cleaning backup");
    Require(!std::filesystem::exists(status.map_dir / "map.pcd.preclean") &&
                !std::filesystem::exists(status.map_dir / "map.clean.pcd"),
            "SaveMap published redundant legacy cleaning outputs");
    Require(lingtu::maps::JsonObjectBoolAtPath(
                status.source_report_json, {"optimization", "performed"}) == false &&
                lingtu::maps::JsonObjectStringAtPath(
                    status.source_report_json, {"optimization", "code"}) == "patch_bundle_incomplete",
            "SaveMap status lost the optimization skip reason");
    const auto skip_report = ReadFile(status.map_dir / "map_optimization.json");
    Require(lingtu::maps::IsValidJsonObject(skip_report), "PGO skip report is not valid JSON");
    Require(
        lingtu::maps::JsonObjectStringAtPath(skip_report, {"schema"}) ==
                "lingtu.map_optimization.v1" &&
            lingtu::maps::JsonObjectBoolAtPath(skip_report, {"success"}) == true &&
            lingtu::maps::JsonObjectStringAtPath(skip_report, {"code"}) ==
                "patch_bundle_incomplete" &&
            lingtu::maps::JsonObjectBoolAtPath(skip_report, {"performed"}) == false &&
            lingtu::maps::JsonObjectNumberAtPath(skip_report, {"pose_count"}) == 0.0 &&
            lingtu::maps::JsonObjectNumberAtPath(skip_report, {"factor_count"}) == 0.0 &&
            lingtu::maps::JsonObjectNumberAtPath(skip_report, {"sequential_count"}) == 0.0 &&
            lingtu::maps::JsonObjectNumberAtPath(skip_report, {"loop_count"}) == 0.0,
        "SaveMap without a complete patch bundle did not publish the exact PGO skip contract");
    Require(!std::filesystem::exists(status.map_dir / "octomap.ot"),
            "default Direct-PCD SaveMap unexpectedly built octomap.ot");
    Require(store.CheckMapActivation("warehouse").ok,
            "default PCD-only SaveMap was not activation-ready");
    Require(!std::filesystem::exists(status.map_dir / "occupancy.npz"),
            "default 3D SaveMap unexpectedly built a 2D projection");
    Require(!std::filesystem::exists(status.map_dir / "esdf.npz"),
            "default SaveMap unexpectedly built ESDF");
    Require(!std::filesystem::exists(status.map_dir / "traversability.npz"),
            "default SaveMap unexpectedly built traversability");
    Require(!std::filesystem::exists(status.map_dir / ".versions"),
            "SaveMap retained a version-history directory");
    Require(!std::filesystem::exists(status.map_dir / "current_version.txt"),
            "SaveMap retained a current-version pointer");
    Require(!std::filesystem::exists(status.map_dir / "save_manifest.json"),
            "SaveMap retained a redundant save manifest");
    Require(ReadFile(status.map_dir / "metadata.json").find("sha256") == std::string::npos,
            "saved map metadata still contains SHA fields");
    const auto journal = ReadFile(
        store.RootDir() / ".save_jobs" / "save_v1" / "events.jsonl");
    const auto state = ReadFile(
        store.RootDir() / ".save_jobs" / "save_v1" / "job.state");
    Require(state.find("fingerprint") == std::string::npos &&
                state.find("sha256") == std::string::npos,
            "SaveMap private state still persists hashes");
    Require(journal.find("MAP_COMMITTED") != std::string::npos,
            "SaveMap journal is missing MAP_COMMITTED");
    Require(journal.find("SUCCEEDED:DONE") != std::string::npos,
            "SaveMap journal is missing terminal success");
    Require(status.source_saved && std::filesystem::is_regular_file(status.capture_dir / "map.pcd"),
            "successful SaveMap lost its source archive");

    const auto record = store.GetMapRecord("warehouse");
    Require(record.has_value(), "MapRecord missing after SaveMap");
    Require(record->content_epoch > 0, "existing map directory must expose a content epoch");
    Require(!record->artifacts.empty(), "MapRecord artifacts missing");
    for (const auto& artifact : record->artifacts) {
      Require(std::filesystem::path(artifact.uri).parent_path() == store.MapPath("warehouse"),
              "MapRecord artifact must live directly in the map directory");
      Require(std::filesystem::is_regular_file(artifact.uri),
              "MapRecord artifact must point to a committed file");
    }

    const auto replay = engine.Begin(request);
    Require(replay.accepted && replay.replayed, "identical request_id was not replayed");
    auto conflict_request = request;
    conflict_request.map_id = "different_map";
    const auto conflict = engine.Begin(conflict_request);
    Require(!conflict.accepted && conflict.reason_code == "idempotency_conflict",
            "request_id conflict was not rejected");

    auto session_request = Request("session_bound", "session_bound_map");
    session_request.product_session_id = "product-11111111111111111111111111111111";
    const auto session_begin = engine.Begin(session_request);
    Require(session_begin.accepted && !session_begin.replayed,
            "session-bound SaveMap request was not accepted");
    Require(session_begin.status.product_session_id == session_request.product_session_id,
            "SaveMap status lost the request Product session");
    Require(
        engine.BeginJson(session_request).find(
            "\"product_session_id\":\"" + session_request.product_session_id + "\"") !=
            std::string::npos,
        "public SaveMap status did not expose the request Product session");
    auto foreign_session_request = session_request;
    foreign_session_request.product_session_id = "product-22222222222222222222222222222222";
    const auto session_conflict = engine.Begin(foreign_session_request);
    Require(
        !session_conflict.accepted &&
            session_conflict.reason_code == "idempotency_conflict",
        "request_id replay from another Product session was not rejected");
    auto foreign_snapshot = Snapshot("session_bound_snapshot", source_v1);
    foreign_snapshot.product_session_id = foreign_session_request.product_session_id;
    const auto foreign_snapshot_result =
        engine.ProvideSnapshot("session_bound", foreign_snapshot);
    Require(
        !foreign_snapshot_result.accepted &&
            foreign_snapshot_result.reason_code == "snapshot_product_session_mismatch",
        "SaveMap accepted a snapshot from another Product session");
    auto session_snapshot = Snapshot("session_bound_snapshot", source_v1);
    session_snapshot.product_session_id = session_request.product_session_id;
    Require(engine.ProvideSnapshot("session_bound", session_snapshot).accepted,
            "matching Product-session snapshot was rejected");
    Require(WaitTerminal(engine, "session_bound").state == SaveJobState::kSucceeded,
            "session-bound SaveMap did not complete");
  }

  {
    Require(store.SetActiveMap("warehouse", false).ok,
            "failed to establish active-map SaveMap conflict fixture");
    const auto epoch_before = store.ContentEpoch("warehouse");
    SaveMapEngine engine(store);
    const auto request = Request("active_map_conflict", "warehouse");
    Require(engine.Begin(request).accepted, "active-map conflict request rejected at ingress");
    Require(
        engine.ProvideSnapshot(
            request.request_id, Snapshot("active_map_conflict_snapshot", source_v1)).accepted,
        "active-map conflict snapshot rejected at ingress");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(status.state == SaveJobState::kFailed,
            "SaveMap overwrote the authoritative active map");
    Require(status.reason_code == "active_map_conflict",
            "SaveMap active-map conflict lost its stable reason");
    Require(store.ActiveMapId() == "warehouse",
            "rejected SaveMap changed the authoritative active map");
    Require(store.ContentEpoch("warehouse") == epoch_before,
            "rejected SaveMap changed active-map content");
    Require(store.ClearActiveMap("warehouse").ok,
            "failed to clear active-map SaveMap conflict fixture");
  }

  {
    const auto old_metadata = ReadFile(store.MapPath("warehouse") / "metadata.json");
    SaveMapHooks artifact_hooks;
    artifact_hooks.before_phase = [&](const std::string& job_id, SavePhase phase) {
      if (phase != SavePhase::kVerify) return;
      if (job_id == "empty_required_artifact") {
        std::ofstream(WorkMapDir(store, job_id, "empty_required_map") / "occupancy.npz",
                      std::ios::binary | std::ios::trunc);
      } else if (job_id == "wrong_metadata_frame") {
        std::ofstream metadata(
            WorkMapDir(store, job_id, "warehouse") / "metadata.json",
            std::ios::binary | std::ios::trunc);
        metadata << "{\"frame_id\":\"odom\"}\n";
      }
    };
    SaveMapEngine checked(store, artifact_hooks);
    for (const auto& fixture : std::vector<std::pair<std::string, std::string>>{
             {"empty_required_artifact", "empty_required_map"},
             {"wrong_metadata_frame", "warehouse"}}) {
      auto checked_request = Request(fixture.first, fixture.second);
      checked_request.require.occupancy = fixture.first == "empty_required_artifact";
      Require(checked.Begin(checked_request).accepted, "artifact validation request rejected");
      Require(checked.ProvideSnapshot(
                  fixture.first, Snapshot(fixture.first + "_snapshot", source_v1)).accepted,
              "artifact validation snapshot rejected");
      const auto checked_status = WaitTerminal(checked, fixture.first);
      Require(checked_status.state == SaveJobState::kFailed,
              "SaveMap committed an empty artifact or invalid metadata frame");
      Require(std::filesystem::is_regular_file(checked_status.capture_dir / "map.pcd"),
              "failed artifact validation lost the captured source");
      Require(!std::filesystem::exists(WorkMapDir(store, fixture.first, fixture.second)) &&
                  !std::filesystem::exists(store.RootDir() / (".save-staging-" + fixture.first)),
              "failed artifact validation retained transferred staging");
      if (fixture.second == "warehouse")
        Require(ReadFile(store.MapPath("warehouse") / "metadata.json") == old_metadata,
                "failed artifact validation replaced the existing map");
      else
        Require(!std::filesystem::exists(store.MapPath(fixture.second)),
                "failed artifact validation committed a map directory");
    }
  }

  {
    SaveMapEngine engine(store);
    Require(engine.Begin(Request(
                "new_map_interrupted", "new_map_interrupted")).accepted,
            "new-map recovery fixture was rejected");
  }
  {
    const auto state =
        store.RootDir() / ".save_jobs" / "new_map_interrupted" / "job.state";
    ReplaceStateValue(state, "state", "RUNNING");
    ReplaceStateValue(state, "phase", "COMMIT");
    ReplaceStateValue(state, "completed_at_ns", "0");
    const auto stage = store.RootDir() / ".save-staging-new_map_interrupted";
    std::filesystem::create_directory(stage);
    std::ofstream(stage / "partial", std::ios::binary) << "partial";
    SaveMapEngine recovered(store);
    const auto status = recovered.GetStatus("new_map_interrupted");
    Require(status.has_value() && status->state == SaveJobState::kWaitingSnapshot,
            "interrupted new map did not return to snapshot wait");
    Require(!std::filesystem::exists(stage), "interrupted new-map staging was retained");
    Require(!std::filesystem::exists(store.MapPath("new_map_interrupted")),
            "interrupted new map recovery created an empty canonical map directory");
    Require(!std::filesystem::exists(
                store.RootDir() / ".save-backup-new_map_interrupted-new_map_interrupted"),
            "interrupted new map recovery created an empty backup marker");
  }

  {
    const auto state = store.RootDir() / ".save_jobs" / "save_v1" / "job.state";
    ReplaceStateValue(state, "state", "RUNNING");
    ReplaceStateValue(state, "phase", "COMMIT");
    ReplaceStateValue(state, "completed_at_ns", "0");
    ReplaceStateValue(state, "map_committed", "0");
    const auto backup = store.RootDir() / ".save-backup-warehouse-save_v1";
    std::filesystem::create_directory(backup);
    SaveMapEngine recovered(store);
    const auto status = WaitTerminal(recovered, "save_v1");
    Require(status.state == SaveJobState::kSucceeded,
            "completed directory swap recovery did not restore success");
    Require(status.recovered, "directory swap recovery lacks recovery evidence");
    Require(!std::filesystem::exists(backup), "directory swap recovery retained backup");
  }

  const std::string v1_content = ReadFile(store.ContentPath("warehouse") / "map.pcd");
  const auto v1_epoch = store.ContentEpoch("warehouse");

  const auto pgo_source = root / "snapshots" / "pgo";
  WriteAsciiPcd(pgo_source / "map.pcd", 20.0);
  std::ofstream(pgo_source / "scan_origin.txt") << "lidar_origin_in_patch 0.16 0 0.12\n";
  WriteValidConstraints(pgo_source / "pose_graph.constraints");
  const auto fake_pgo = WriteFakePgo(root);
  const auto auto_pgo_source = root / "snapshots" / "pgo_auto_skip";
  WriteCompletePatchBundle(auto_pgo_source, 19.0, 2U);
  std::ofstream(auto_pgo_source / "auto_skip", std::ios::binary) << "1\n";
  {
    SaveMapEngine engine(store);
    auto request = Request("save_with_auto_pgo_skip", "auto_pgo_map");
    request.pgo.executable = fake_pgo.string();
    Require(engine.Begin(request).accepted, "automatic PGO SaveMap request was rejected");
    Require(
        engine.ProvideSnapshot(
            request.request_id, Snapshot("auto_pgo_snapshot", auto_pgo_source)).accepted,
        "automatic PGO snapshot was rejected");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(
        status.state == SaveJobState::kSucceeded,
        "automatic PGO skip did not preserve SaveMap success: " + status.message);
    const auto report = ReadFile(store.MapPath("auto_pgo_map") / "map_optimization.json");
    Require(
        lingtu::maps::IsValidJsonObject(report) &&
            lingtu::maps::JsonObjectBoolAtPath(report, {"success"}) == true &&
            lingtu::maps::JsonObjectBoolAtPath(report, {"performed"}) == false &&
            lingtu::maps::JsonObjectStringAtPath(report, {"code"}) ==
                "no_verified_loops" &&
            lingtu::maps::JsonObjectNumberAtPath(report, {"pose_count"}) == 2.0 &&
            lingtu::maps::JsonObjectNumberAtPath(report, {"factor_count"}) == 1.0 &&
            lingtu::maps::JsonObjectNumberAtPath(report, {"sequential_count"}) == 1.0 &&
            lingtu::maps::JsonObjectNumberAtPath(report, {"loop_count"}) == 0.0,
        "automatic PGO skip report did not preserve the exact CLI result");
  }
  const auto auto_pgo_opt_source = root / "snapshots" / "pgo_auto_optimize";
  WriteCompletePatchBundle(auto_pgo_opt_source, 19.5, 2U);
  {
    SaveMapEngine engine(store);
    auto request = Request("save_with_auto_pgo", "auto_optimized_map");
    request.pgo.executable = fake_pgo.string();
    Require(engine.Begin(request).accepted, "automatic PGO optimization request was rejected");
    Require(
        engine.ProvideSnapshot(
            request.request_id, Snapshot("auto_pgo_opt_snapshot", auto_pgo_opt_source)).accepted,
        "automatic PGO optimization snapshot was rejected");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(
        status.state == SaveJobState::kSucceeded,
        "automatic PGO optimization failed: " + status.message);
    Require(
        lingtu::maps::JsonObjectStringAtPath(
            ReadFile(store.MapPath("auto_optimized_map") / "map_optimization.json"),
            {"code"}) == "optimized",
        "automatic PGO did not publish the optimized bundle");
    Require(store.CheckMapActivation("auto_optimized_map").ok,
            "automatic PGO produced a map that cannot be activated for navigation");
  }
  const auto sam_source = root / "snapshots" / "sam_online";
  WriteCompletePatchBundle(sam_source, 19.5, 2U);
  const std::string sam_report = R"({"schema":"lingtu.map_optimization.v1","backend":"lio_sam_isam2","success":true,"performed":true,"pose_count":2,"loop_count":1})";
  std::ofstream(sam_source / "map_optimization.json") << sam_report;
  std::ofstream(sam_source / "keyframes.timestamps.txt") << "scan_0.pcd 1\nscan_1.pcd 2\n";
  std::ofstream(sam_source / "sam_loops.json") << "{\"schema\":\"lingtu.sam_loops.v1\",\"records\":[]}";
  std::ofstream(sam_source / "mapping_state.yaml") << "schema: lingtu.mapping_archive.v1\ncomplete: true\nsource_epoch: 7\n";
  // The evidence sidecar must survive the native map build/save transaction.
  {
    SaveMapEngine engine(store);
    auto request = Request("save_online_sam", "online_sam_map");
    request.pgo.executable = "must_not_run_old_pgo";
    Require(engine.Begin(request).accepted, "SAM save request rejected");
    Require(engine.ProvideSnapshot(request.request_id, Snapshot("sam_snapshot", sam_source)).accepted,
            "SAM snapshot rejected");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(status.state == SaveJobState::kSucceeded, "SAM save ran old PGO: " + status.message);
    Require(ReadFile(status.map_dir / "map_optimization.json") == sam_report,
            "SAM graph report was replaced");
    Require(std::filesystem::exists(status.map_dir / "keyframes.timestamps.txt"),
            "SAM replay timestamps lost in save");
    Require(ReadFile(status.map_dir / "sam_loops.json") == ReadFile(sam_source / "sam_loops.json"),
            "SAM loop evidence changed or disappeared in save");
    Require(ReadFile(status.map_dir / "mapping_state.yaml") == ReadFile(sam_source / "mapping_state.yaml"),
            "mapping continuation metadata changed or disappeared in save");
  }
  std::ofstream(sam_source / "map_optimization.json")
      << R"({"backend":"lio_sam_isam2","success":true,"pose_count":1})";
  {
    SaveMapEngine engine(store);
    auto request = Request("save_incomplete_sam", "incomplete_sam_map");
    Require(engine.Begin(request).accepted, "incomplete SAM request rejected before snapshot");
    Require(engine.ProvideSnapshot(request.request_id, Snapshot("bad_sam_snapshot", sam_source)).accepted,
            "incomplete SAM snapshot rejected before worker validation");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(status.state == SaveJobState::kFailed && status.reason_code == "online_graph_snapshot_invalid",
            "incomplete SAM graph silently fell back to old PGO");
  }
  const auto auto_without_loop_source =
      root / "snapshots" / "pgo_auto_performed_without_loop";
  WriteCompletePatchBundle(auto_without_loop_source, 19.75, 2U);
  std::ofstream(auto_without_loop_source / "performed_without_loop", std::ios::binary)
      << "1\n";
  {
    SaveMapEngine engine(store);
    auto request = Request(
        "save_auto_performed_without_loop",
        "auto_performed_without_loop");
    request.pgo.executable = fake_pgo.string();
    Require(engine.Begin(request).accepted, "invalid automatic PGO request was rejected");
    Require(
        engine.ProvideSnapshot(
            request.request_id,
            Snapshot("auto_performed_without_loop_snapshot", auto_without_loop_source)).accepted,
        "invalid automatic PGO snapshot was rejected");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(
        status.state == SaveJobState::kFailed &&
            status.reason_code == "pgo_output_invalid",
        "automatic PGO performed without a loop was accepted");
    Require(
        !std::filesystem::exists(store.MapPath("auto_performed_without_loop")),
        "invalid automatic PGO published a map");
  }
  const auto auto_loop_bridged_source = root / "snapshots" / "pgo_auto_loop_bridged";
  WriteCompletePatchBundle(auto_loop_bridged_source, 19.6, 3U);
  std::ofstream(auto_loop_bridged_source / "loop_bridged_3", std::ios::binary) << "1\n";
  {
    SaveMapEngine engine(store);
    auto request = Request("save_auto_loop_bridged", "auto_loop_bridged_map");
    request.pgo.executable = fake_pgo.string();
    Require(engine.Begin(request).accepted, "loop-bridged automatic PGO request was rejected");
    Require(
        engine.ProvideSnapshot(
            request.request_id,
            Snapshot("auto_loop_bridged_snapshot", auto_loop_bridged_source)).accepted,
        "loop-bridged automatic PGO snapshot was rejected");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(
        status.state == SaveJobState::kSucceeded,
        "loop-bridged connected automatic PGO was rejected: " + status.reason_code + ": " +
            status.message);
    Require(
        lingtu::maps::JsonObjectStringAtPath(
            ReadFile(store.MapPath("auto_loop_bridged_map") / "map_optimization.json"),
            {"code"}) == "optimized",
        "loop-bridged automatic PGO did not publish the optimized bundle");
  }
  const auto auto_skip_incomplete_source =
      root / "snapshots" / "pgo_auto_skip_incomplete_with_loop";
  WriteCompletePatchBundle(auto_skip_incomplete_source, 19.65, 3U);
  std::ofstream(auto_skip_incomplete_source / "auto_skip_incomplete_with_loop", std::ios::binary)
      << "1\n";
  {
    SaveMapEngine engine(store);
    auto request =
        Request("save_auto_skip_incomplete_with_loop", "auto_skip_incomplete_with_loop_map");
    request.pgo.executable = fake_pgo.string();
    Require(engine.Begin(request).accepted, "incomplete-with-loop skip request was rejected");
    Require(
        engine.ProvideSnapshot(
            request.request_id,
            Snapshot("auto_skip_incomplete_snapshot", auto_skip_incomplete_source)).accepted,
        "incomplete-with-loop skip snapshot was rejected");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(
        status.state == SaveJobState::kSucceeded,
        "disconnected skip carrying a verified loop failed SaveMap: " + status.reason_code +
            ": " + status.message);
    const auto report =
        ReadFile(store.MapPath("auto_skip_incomplete_with_loop_map") / "map_optimization.json");
    Require(
        lingtu::maps::JsonObjectBoolAtPath(report, {"performed"}) == false &&
            lingtu::maps::JsonObjectStringAtPath(report, {"code"}) ==
                "sequential_chain_incomplete" &&
            lingtu::maps::JsonObjectNumberAtPath(report, {"loop_count"}) == 1.0,
        "disconnected skip report did not preserve loop_count");
  }
  const auto auto_under_connected_source = root / "snapshots" / "pgo_auto_under_connected";
  WriteCompletePatchBundle(auto_under_connected_source, 19.7, 3U);
  std::ofstream(auto_under_connected_source / "under_connected_3", std::ios::binary) << "1\n";
  {
    SaveMapEngine engine(store);
    auto request = Request("save_auto_under_connected", "auto_under_connected_map");
    request.pgo.executable = fake_pgo.string();
    Require(engine.Begin(request).accepted, "under-connected automatic PGO request was rejected");
    Require(
        engine.ProvideSnapshot(
            request.request_id,
            Snapshot("auto_under_connected_snapshot", auto_under_connected_source)).accepted,
        "under-connected automatic PGO snapshot was rejected");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(
        status.state == SaveJobState::kFailed && status.reason_code == "pgo_output_invalid",
        "under-connected automatic PGO result was accepted");
    Require(
        !std::filesystem::exists(store.MapPath("auto_under_connected_map")),
        "under-connected automatic PGO published a map");
  }

  const auto slow_pgo = WriteSlowPgo(root);
  {
    SaveMapEngine engine(store);
    auto request = Request("save_auto_pgo_timeout", "auto_timeout_map");
    request.pgo.executable = slow_pgo.string();
    request.pgo.timeout_sec = 0.05;
    Require(engine.Begin(request).accepted, "automatic PGO timeout request was rejected");
    Require(
        engine.ProvideSnapshot(
            request.request_id, Snapshot("auto_timeout_snapshot", auto_pgo_opt_source)).accepted,
        "automatic PGO timeout snapshot was rejected");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(
        status.state == SaveJobState::kSucceeded,
        "automatic PGO timeout should preserve the original save");
    const auto report = ReadFile(store.MapPath("auto_timeout_map") / "map_optimization.json");
    Require(
        lingtu::maps::JsonObjectStringAtPath(report, {"code"}) == "pgo_timeout" &&
            lingtu::maps::JsonObjectBoolAtPath(report, {"performed"}) == false,
        "automatic PGO timeout did not publish its exact skip report");
  }
  {
    SaveMapEngine engine(store);
    auto request = Request("save_explicit_pgo_timeout", "explicit_timeout_map");
    request.pgo.executable = slow_pgo.string();
    request.pgo.timeout_sec = 0.05;
    Require(engine.Begin(request).accepted, "explicit PGO timeout request was rejected");
    Require(
        engine.ProvideSnapshot(
            request.request_id, Snapshot("explicit_timeout_snapshot", pgo_source)).accepted,
        "explicit PGO timeout snapshot was rejected");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(
        status.state == SaveJobState::kFailed && status.reason_code == "pgo_timeout",
        "explicit PGO timeout did not fail strictly");
    Require(
        !std::filesystem::exists(store.MapPath("explicit_timeout_map")),
        "explicit PGO timeout published a partial map");
  }
  const auto explicit_skip_source = root / "snapshots" / "pgo_explicit_skip";
  WriteAsciiPcd(explicit_skip_source / "map.pcd", 20.25);
  std::ofstream(explicit_skip_source / "scan_origin.txt")
      << "lidar_origin_in_patch 0.16 0 0.12\n";
  WriteValidConstraints(explicit_skip_source / "pose_graph.constraints");
  std::ofstream(explicit_skip_source / "force_skip", std::ios::binary) << "1\n";
  {
    SaveMapEngine engine(store);
    auto request = Request("save_explicit_pgo_skip", "explicit_skip_map");
    request.pgo.executable = fake_pgo.string();
    Require(engine.Begin(request).accepted, "explicit PGO skip request was rejected");
    Require(
        engine.ProvideSnapshot(
            request.request_id,
            Snapshot("explicit_pgo_skip_snapshot", explicit_skip_source)).accepted,
        "explicit PGO skip snapshot was rejected");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(
        status.state == SaveJobState::kFailed &&
            status.reason_code == "pgo_output_invalid",
        "explicit constraints accepted a not-performed optimizer result");
    Require(
        !std::filesystem::exists(store.MapPath("explicit_skip_map")),
        "explicit PGO skip published a raw map");
  }
  std::atomic<bool> saw_optimize_phase{false};
  SaveMapHooks pgo_hooks;
  pgo_hooks.before_phase = [&](const std::string& job_id, SavePhase phase) {
    if (job_id == "save_with_pgo" && phase == SavePhase::kOptimizeSource) {
      saw_optimize_phase.store(true);
    }
  };
  {
    SaveMapEngine engine(store, pgo_hooks);
    auto request = Request("save_with_pgo", "optimized_map");
    request.pgo.executable = fake_pgo.string();
    Require(engine.Begin(request).accepted, "PGO SaveMap request was rejected");
    Require(
        engine.ProvideSnapshot("save_with_pgo", Snapshot("pgo_snapshot", pgo_source)).accepted,
        "PGO snapshot was rejected");
    const auto status = WaitTerminal(engine, "save_with_pgo");
    Require(status.state == SaveJobState::kSucceeded, "PGO SaveMap failed: " + status.message);
    Require(lingtu::maps::JsonObjectBoolAtPath(
                status.source_report_json, {"optimization", "performed"}) == true &&
                lingtu::maps::JsonObjectStringAtPath(
                    status.source_report_json, {"optimization", "code"}) == "optimized",
            "SaveMap status lost the completed optimization result");
    Require(saw_optimize_phase.load(), "SaveMap did not expose OPTIMIZE_SOURCE phase");
    Require(
        ReadFile(store.MapPath("optimized_map") / "poses.txt").find("000001.pcd") !=
            std::string::npos,
        "SaveMap did not consume the optimizer output bundle");
    Require(
        ReadFile(store.MapPath("optimized_map") / "map_optimization.json").find("optimized") !=
            std::string::npos,
        "SaveMap did not publish the optimizer report");
    Require(
        std::filesystem::is_regular_file(
            store.MapPath("optimized_map") / "patch_bundle.manifest") &&
            std::filesystem::is_regular_file(
                store.MapPath("optimized_map") / "patches" / "000001.pcd"),
        "SaveMap did not publish the optimizer patch bundle evidence");
    Require(
        !std::filesystem::exists(store.MapPath("optimized_map") / "pose_graph.constraints"),
        "SaveMap published private pose graph constraints");
    const auto persisted = ReadFile(
        store.RootDir() / ".save_jobs" / "save_with_pgo" / "job.state");
    Require(
        persisted.find("pgo_executable=") != std::string::npos &&
            persisted.find("pgo_constraints_file=pose_graph.constraints") != std::string::npos &&
            persisted.find("pgo_timeout_sec=300") != std::string::npos,
        "SaveMap did not persist its PGO request fields");
  }

  const auto invalid_constraints_source = root / "snapshots" / "pgo_invalid_constraints";
  WriteAsciiPcd(invalid_constraints_source / "map.pcd", 21.0);
  std::ofstream(invalid_constraints_source / "pose_graph.constraints", std::ios::binary)
      << "LINGTU_PGO_CONSTRAINTS_V1\n"
      << "T_from_to tx ty tz qw qx qy qz\n"
      << "RIGHT_TANGENT wx wy wz tx ty tz\n"
      << "UPPER_TRIANGLE row_major 21\n"
      << "factor\n";
  {
    SaveMapEngine engine(store);
    auto request = Request("save_pgo_bad_constraints", "warehouse");
    request.pgo.executable = fake_pgo.string();
    Require(engine.Begin(request).accepted, "invalid-constraints PGO request was rejected");
    Require(
        engine.ProvideSnapshot(
            request.request_id,
            Snapshot("pgo_bad_constraints_snapshot", invalid_constraints_source)).accepted,
        "invalid-constraints snapshot was rejected");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(status.state == SaveJobState::kFailed,
            "invalid PGO constraints did not fail SaveMap");
    Require(status.reason_code == "pgo_constraints_invalid",
            "invalid PGO constraints returned the wrong reason");
  }
  Require(store.ContentEpoch("warehouse") == v1_epoch,
          "invalid PGO constraints changed the canonical content epoch");
  Require(ReadFile(store.ContentPath("warehouse") / "map.pcd") == v1_content,
          "invalid PGO constraints changed the canonical map.pcd");

  for (const std::string invalid_output : {
           "bad_report", "bad_counts", "bad_manifest", "bad_pose_set", "missing_scan_origin"}) {
    const auto invalid_output_source = root / "snapshots" / invalid_output;
    WriteAsciiPcd(invalid_output_source / "map.pcd", 22.0);
    std::ofstream(invalid_output_source / "scan_origin.txt")
        << "lidar_origin_in_patch 0.16 0 0.12\n";
    WriteValidConstraints(invalid_output_source / "pose_graph.constraints");
    std::ofstream(invalid_output_source / invalid_output, std::ios::binary) << "1\n";
    SaveMapEngine engine(store);
    const std::string job_id = "save_pgo_" + invalid_output;
    auto request = Request(job_id, "warehouse");
    request.pgo.executable = fake_pgo.string();
    Require(engine.Begin(request).accepted, "invalid PGO output request was rejected");
    Require(
        engine.ProvideSnapshot(job_id, Snapshot(job_id + "_snapshot", invalid_output_source)).accepted,
        "invalid PGO output snapshot was rejected");
    const auto status = WaitTerminal(engine, job_id);
    Require(status.state == SaveJobState::kFailed,
            "invalid PGO output did not fail SaveMap: " + invalid_output);
    Require(status.reason_code == "pgo_output_invalid",
            "invalid PGO output returned the wrong reason: " + invalid_output);
    Require(store.ContentEpoch("warehouse") == v1_epoch,
            "invalid PGO output changed the canonical content epoch: " + invalid_output);
    Require(ReadFile(store.ContentPath("warehouse") / "map.pcd") == v1_content,
            "invalid PGO output changed the canonical map.pcd: " + invalid_output);
  }

  {
    std::atomic<bool> entered_optimize{false};
    std::atomic<bool> release_optimize{false};
    SaveMapHooks legacy_hooks;
    legacy_hooks.before_phase = [&](const std::string& job_id, SavePhase phase) {
      if (job_id == "legacy_v3_interrupted" && phase == SavePhase::kOptimizeSource) {
        entered_optimize.store(true);
        while (!release_optimize.load()) {
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
      }
    };
    auto interrupted = std::make_unique<SaveMapEngine>(store, legacy_hooks);
    auto request = Request("legacy_v3_interrupted", "warehouse");
    request.pgo.executable = fake_pgo.string();
    Require(interrupted->Begin(request).accepted, "legacy-v3 fixture request was rejected");
    Require(
        interrupted->ProvideSnapshot(
            request.request_id, Snapshot("legacy_v3_snapshot", pgo_source)).accepted,
        "legacy-v3 fixture snapshot was rejected");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!entered_optimize.load() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    Require(entered_optimize.load(), "legacy-v3 fixture did not reach PGO phase");
    std::thread shutdown([engine = std::move(interrupted)]() mutable { engine.reset(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    release_optimize.store(true);
    shutdown.join();

    const auto job_dir = store.RootDir() / ".save_jobs" / request.request_id;
    const auto capture_sentinel = job_dir / "capture" / "legacy-sentinel";
    std::ofstream(capture_sentinel, std::ios::binary) << "preserve\n";
    ReplaceStateValue(job_dir / "job.state", "schema", "3");
    SaveMapEngine recovered(store);
    const auto status = recovered.GetStatus(request.request_id);
    Require(status.has_value() && status->state == SaveJobState::kFailed &&
                status->phase == SavePhase::kDone,
            "non-terminal v3 SaveMap job was resumed under the v4 behavior");
    Require(status->reason_code == "legacy_schema_requires_resubmit",
            "non-terminal v3 SaveMap job returned the wrong recovery reason");
    Require(std::filesystem::is_regular_file(capture_sentinel),
            "legacy-v3 recovery removed captured source evidence");
    const auto retry = recovered.Retry(request.request_id);
    Require(!retry.accepted && retry.reason_code == "legacy_schema_requires_resubmit",
            "legacy-v3 recovery was allowed to retry under the new behavior");
    Require(store.ContentEpoch("warehouse") == v1_epoch,
            "legacy-v3 recovery changed the canonical content epoch");
    Require(ReadFile(store.ContentPath("warehouse") / "map.pcd") == v1_content,
            "legacy-v3 recovery changed the canonical map.pcd");
  }

  const auto failing_pgo = WriteFakePgo(root, true);
  {
    SaveMapEngine engine(store);
    auto request = Request("save_pgo_fail", "warehouse");
    request.pgo.executable = failing_pgo.string();
    Require(engine.Begin(request).accepted, "failing PGO request was rejected");
    Require(
        engine.ProvideSnapshot("save_pgo_fail", Snapshot("pgo_fail_snapshot", pgo_source)).accepted,
        "failing PGO snapshot was rejected");
    const auto status = WaitTerminal(engine, "save_pgo_fail");
    Require(status.state == SaveJobState::kFailed, "failing optimizer did not fail SaveMap");
    Require(status.reason_code == "pgo_failed", "optimizer failure returned the wrong reason");
  }
  Require(
      store.ContentEpoch("warehouse") == v1_epoch,
      "optimizer failure changed the canonical content epoch");
  Require(
      ReadFile(store.ContentPath("warehouse") / "map.pcd") == v1_content,
      "optimizer failure changed the canonical map.pcd");

  const auto source_v2 = root / "snapshots" / "v2";
  WriteAsciiPcd(source_v2 / "map.pcd", 10.0);
  {
    SaveMapEngine* running = nullptr;
    SaveMapHooks hooks;
    hooks.before_phase = [&](const std::string& job_id, SavePhase phase) {
      if (phase != SavePhase::kCommit) return;
      Require(!std::filesystem::exists(WorkMapDir(store, job_id, "warehouse")) &&
                  std::filesystem::is_regular_file(
                      store.RootDir() / (".save-staging-" + job_id) / "map.pcd"),
              "commit did not transfer the private map staging directory");
      Require(running->Cancel(job_id).accepted, "commit-stage cancellation was rejected");
    };
    SaveMapEngine engine(store, hooks);
    running = &engine;
    const auto request = Request("cancel_commit_stage", "warehouse");
    Require(engine.Begin(request).accepted, "commit-stage cancel request rejected");
    Require(engine.ProvideSnapshot(request.request_id, Snapshot("commit_cancel", source_v2)).accepted,
            "commit-stage cancel snapshot rejected");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(status.state == SaveJobState::kCancelled &&
                std::filesystem::is_regular_file(status.capture_dir / "map.pcd"),
            "commit-stage cancellation lost the captured source");
    Require(!std::filesystem::exists(store.RootDir() / ".save-staging-cancel_commit_stage"),
            "commit-stage cancellation retained staging");
    Require(store.ContentEpoch("warehouse") == v1_epoch &&
                ReadFile(store.MapPath("warehouse") / "map.pcd") == v1_content,
            "commit-stage cancellation replaced the existing map");
  }
  SaveMapHooks fail_hooks;
  fail_hooks.forced_failure = [](const std::string& job_id, SavePhase phase)
      -> std::optional<std::string> {
    if (job_id == "save_v2_fail" && phase == SavePhase::kBuildArtifacts) {
      return "injected artifact failure";
    }
    return std::nullopt;
  };
  {
    SaveMapEngine engine(store, fail_hooks);
    const auto request = Request("save_v2_fail", "warehouse");
    Require(engine.Begin(request).accepted, "v2 failure request rejected");
    Require(engine.ProvideSnapshot("save_v2_fail", Snapshot("snapshot_v2", source_v2)).accepted,
            "v2 failure snapshot rejected");
    const auto status = WaitTerminal(engine, "save_v2_fail");
    Require(status.state == SaveJobState::kFailed, "injected failure did not fail job");
  }
  Require(store.ContentEpoch("warehouse") > 0, "failed save removed current map");
  Require(ReadFile(store.ContentPath("warehouse") / "map.pcd") == v1_content,
          "failed save changed current map content");

  {
    // Reproduce the durable state left when commit replacement and its inline
    // previous-map restore both fail. Startup must restore the backup even
    // though the job journal is already terminal.
    ReplaceStateValue(
        store.RootDir() / ".save_jobs" / "save_v2_fail" / "job.state",
        "reason_code",
        "save_map_failed");
    const auto backup = store.RootDir() / ".save-backup-warehouse-save_v2_fail";
    std::filesystem::rename(store.MapPath("warehouse"), backup);
    SaveMapEngine recovered(store);
    const auto status = recovered.GetStatus("save_v2_fail");
    Require(status.has_value() && status->state == SaveJobState::kFailed,
            "restart rewrote the failed commit history");
    Require(std::filesystem::is_directory(store.MapPath("warehouse")),
            "restart did not restore the previous map after inline restore failure");
    Require(!std::filesystem::exists(backup),
            "restart retained the previous-map backup after recovery");
    Require(ReadFile(store.ContentPath("warehouse") / "map.pcd") == v1_content,
            "restart restored different map content after commit failure");
  }

  {
    SaveMapEngine engine(store);
    const auto request = Request("cancel_before_snapshot", "warehouse");
    Require(engine.Begin(request).accepted, "cancel request setup failed");
    const auto cancelled = engine.Cancel("cancel_before_snapshot");
    Require(cancelled.accepted, "cancel request rejected");
    Require(cancelled.status.state == SaveJobState::kCancelled &&
                cancelled.status.phase == SavePhase::kCapture,
            "waiting cancellation lost its capture phase");
    const auto retried = engine.Retry("cancel_before_snapshot");
    Require(retried.accepted, "cancelled SaveMap job could not be retried");
    Require(retried.status.state == SaveJobState::kWaitingSnapshot,
            "retry without a captured snapshot must wait for a new snapshot");
    Require(
        engine.ProvideSnapshot(
            "cancel_before_snapshot",
            Snapshot("retry_snapshot", source_v2)).accepted,
        "retried SaveMap snapshot was rejected");
    const auto retry_status = WaitTerminal(engine, "cancel_before_snapshot");
    Require(retry_status.state == SaveJobState::kSucceeded,
            "retried SaveMap job did not succeed");
  }

  {
    std::atomic<bool> snapshot_copied{false};
    std::atomic<bool> release_snapshot{false};
    SaveMapHooks hooks;
    hooks.after_snapshot_copied = [&](const std::string& job_id) {
      if (job_id != "cancel_during_snapshot_copy") return;
      snapshot_copied.store(true);
      while (!release_snapshot.load()) {
        std::this_thread::yield();
      }
    };
    SaveMapEngine engine(store, hooks);
    const auto request = Request(
        "cancel_during_snapshot_copy", "cancel_during_snapshot_copy_map");
    Require(engine.Begin(request).accepted, "snapshot-copy cancel request rejected");

    SaveMapResult provided;
    std::thread provider([&]() {
      provided = engine.ProvideSnapshot(
          request.request_id, Snapshot("cancel_during_copy_snapshot", source_v2));
    });
    const auto copied_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!snapshot_copied.load() && std::chrono::steady_clock::now() < copied_deadline) {
      std::this_thread::yield();
    }
    Require(snapshot_copied.load(), "snapshot provider did not reach the post-copy boundary");
    const auto cancelled = engine.Cancel(request.request_id);
    Require(cancelled.accepted && cancelled.status.state == SaveJobState::kCancelled,
            "snapshot-copy overlap did not cancel the waiting SaveMap job");
    const auto early_retry = engine.Retry(request.request_id);
    Require(!early_retry.accepted &&
                early_retry.reason_code == "snapshot_capture_in_progress",
            "retry admitted a stale in-flight snapshot ACK after cancellation");
    release_snapshot.store(true);
    provider.join();

    Require(!provided.accepted,
            "snapshot ACK was accepted after its SaveMap job had been cancelled");
    const auto status = engine.GetStatus(request.request_id);
    Require(status.has_value() && status->state == SaveJobState::kCancelled,
            "snapshot ACK changed a cancelled SaveMap job back to queued");
    Require(!std::filesystem::exists(store.MapPath("cancel_during_snapshot_copy_map")),
            "cancelled snapshot-copy overlap published a map");
  }

  {
    std::atomic<bool> failure_ready{false};
    std::atomic<bool> release_failure{false};
    SaveMapHooks hooks;
    hooks.after_snapshot_copied = [&](const std::string& job_id) {
      if (job_id != "cancel_during_snapshot_failure") return;
      failure_ready.store(true);
      while (!release_failure.load()) {
        std::this_thread::yield();
      }
      throw std::runtime_error("snapshot identity mismatch");
    };
    SaveMapEngine engine(store, hooks);
    const auto request = Request(
        "cancel_during_snapshot_failure", "cancel_during_snapshot_failure_map");
    Require(engine.Begin(request).accepted, "snapshot-failure cancel request rejected");

    SaveMapResult rejected;
    std::thread provider([&]() {
      rejected = engine.ProvideSnapshot(
          request.request_id, Snapshot("cancel_during_failure_snapshot", source_v2));
    });
    const auto failure_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!failure_ready.load() && std::chrono::steady_clock::now() < failure_deadline) {
      std::this_thread::yield();
    }
    Require(failure_ready.load(), "snapshot provider did not reach the failure boundary");
    const auto cancelled = engine.Cancel(request.request_id);
    Require(cancelled.accepted && cancelled.status.state == SaveJobState::kCancelled,
            "snapshot-failure overlap did not cancel the waiting SaveMap job");
    release_failure.store(true);
    provider.join();

    Require(!rejected.accepted && rejected.replayed &&
                rejected.status.state == SaveJobState::kCancelled,
            "failure ACK overwrote a cancelled SaveMap job");
    const auto status = engine.GetStatus(request.request_id);
    Require(status.has_value() && status->state == SaveJobState::kCancelled,
            "failure ACK changed a cancelled SaveMap job to failed");
  }

  {
    SaveMapEngine engine(store);
    const auto request = Request("snapshot_race", "snapshot_race_map");
    Require(engine.Begin(request).accepted, "snapshot race request rejected");
    SaveMapResult first_result;
    SaveMapResult second_result;
    std::atomic<bool> start{false};
    std::thread first([&]() {
      while (!start.load()) std::this_thread::yield();
      first_result = engine.ProvideSnapshot(
          "snapshot_race", Snapshot("race_snapshot_one", source_v1));
    });
    std::thread second([&]() {
      while (!start.load()) std::this_thread::yield();
      second_result = engine.ProvideSnapshot(
          "snapshot_race", Snapshot("race_snapshot_two", source_v2));
    });
    start.store(true);
    first.join();
    second.join();
    const int accepted_snapshots =
        static_cast<int>(first_result.accepted && !first_result.replayed) +
        static_cast<int>(second_result.accepted && !second_result.replayed);
    Require(accepted_snapshots == 1,
            "concurrent snapshot callers did not bind exactly one map snapshot");
    const auto& rejected = first_result.accepted ? second_result : first_result;
    Require(
        rejected.reason_code == "snapshot_capture_in_progress" ||
            rejected.reason_code == "snapshot_idempotency_conflict",
        "concurrent snapshot caller was not rejected with a stable reason");
    Require(WaitTerminal(engine, "snapshot_race").state == SaveJobState::kSucceeded,
            "snapshot race winner did not produce a valid map version");
  }

  {
    SaveMapEngine engine(store);
    const auto first = Request("concurrent_first", "concurrent_map");
    const auto second = Request("concurrent_second", "concurrent_map");
    Require(engine.Begin(first).accepted && engine.Begin(second).accepted,
            "concurrent SaveMap submissions were rejected");
    Require(engine.ProvideSnapshot(
                "concurrent_first",
                Snapshot("concurrent_snapshot_1", source_v1)).accepted,
            "first concurrent snapshot rejected");
    Require(engine.ProvideSnapshot(
                "concurrent_second",
                Snapshot("concurrent_snapshot_2", source_v2)).accepted,
            "second concurrent snapshot rejected");
    const auto first_status = WaitTerminal(engine, "concurrent_first");
    const auto second_status = WaitTerminal(engine, "concurrent_second");
    Require(first_status.state == SaveJobState::kSucceeded,
            "first concurrent SaveMap failed");
    Require(second_status.state == SaveJobState::kSucceeded,
            "second concurrent SaveMap failed");
    Require(store.ContentEpoch("concurrent_map") > 0,
            "direct map directory lost its content epoch");
    const auto final_points = lingtu::maps::LoadPcdXyz(
        store.ContentPath("concurrent_map") / "map.pcd");
    Require(final_points.ok && !final_points.points.empty() && final_points.points[0].x > 5.0F,
            "second serialized SaveMap did not replace direct map content");
    Require(!std::filesystem::exists(store.MapPath("concurrent_map") / ".versions"),
            "concurrent saves retained version history");
  }

  {
    // Hold the job inside a running PGO child process, then cancel it.
    SaveMapEngine engine(store);
    auto request = Request("cancel_running", "cancel_map");
    request.pgo.executable = slow_pgo.string();
    request.pgo.timeout_sec = 60.0;
    Require(engine.Begin(request).accepted, "running cancel request rejected");
    Require(engine.ProvideSnapshot("cancel_running", Snapshot("snapshot_cancel", pgo_source)).accepted,
            "running cancel snapshot rejected");
    WaitPhase(engine, "cancel_running", SavePhase::kOptimizeSource);
    Require(!store.DeleteMap("cancel_map").ok,
            "map deletion bypassed the active SaveMap write lock");
    Require(!store.RenameMap("cancel_map", "cancel_map_renamed").ok,
            "map rename bypassed the active SaveMap write lock");
    Require(engine.Cancel("cancel_running").accepted, "running cancel call rejected");
    const auto status = WaitTerminal(engine, "cancel_running");
    Require(status.state == SaveJobState::kCancelled && status.phase == SavePhase::kOptimizeSource,
            "running cancellation lost its optimization phase");
    Require(!std::filesystem::exists(store.MapPath("cancel_map")),
            "cancelled save committed a map");
  }

  std::atomic<bool> entered_commit{false};
  std::atomic<bool> release_commit{false};
  SaveMapHooks recovery_hooks;
  recovery_hooks.before_phase = [&](const std::string& job_id, SavePhase phase) {
    if (job_id == "recover_job" && phase == SavePhase::kCommit) {
      entered_commit.store(true);
      while (!release_commit.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    }
  };
  auto interrupted = std::make_unique<SaveMapEngine>(store, recovery_hooks);
  auto recover_request = Request("recover_job", "recovered_map");
  recover_request.auto_process = false;
  Require(interrupted->Begin(recover_request).accepted, "recovery request rejected");
  Require(interrupted->ProvideSnapshot("recover_job", Snapshot("recover_snapshot", source_v2)).accepted,
          "recovery snapshot rejected");
  Require(interrupted->Process("recover_job").accepted, "manual recovery processing did not start");
  const auto enter_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!entered_commit.load() && std::chrono::steady_clock::now() < enter_deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  Require(entered_commit.load(), "recovery job did not enter commit");
  const auto recovery_capture = store.RootDir() / ".save_jobs/recover_job/capture/map.pcd";
  Require(!std::filesystem::exists(WorkMapDir(store, "recover_job", "recovered_map")) &&
              std::filesystem::is_regular_file(recovery_capture),
          "commit-stage recovery fixture did not preserve the captured source");
  std::thread shutdown([engine = std::move(interrupted)]() mutable { engine.reset(); });
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  release_commit.store(true);
  shutdown.join();
  Require(std::filesystem::is_regular_file(recovery_capture) &&
              !std::filesystem::exists(store.RootDir() / ".save-staging-recover_job"),
          "interrupted commit lost its capture or retained transferred staging");

  {
    SaveMapEngine recovered(store);
    const auto status = WaitTerminal(recovered, "recover_job");
    Require(status.state == SaveJobState::kSucceeded, "recovered job did not succeed: " + status.message);
    Require(status.recovered, "recovered job status did not preserve recovery evidence");
    Require(store.ContentEpoch("recovered_map") > 0, "recovered job identity missing");
  }

  {
    const auto active_state = store.RootDir() / "active_map.txt";
    std::filesystem::remove_all(active_state);
    std::filesystem::create_directory(active_state);
    SaveMapEngine engine(store);
    const auto request = Request("active_state_invalid", "active_state_invalid_map");
    Require(engine.Begin(request).accepted, "active-state failure request rejected");
    Require(
        engine.ProvideSnapshot(
            request.request_id,
            Snapshot("active_state_invalid_snapshot", source_v2)).accepted,
        "active-state failure snapshot rejected");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(status.state == SaveJobState::kFailed,
            "SaveMap accepted an invalid active-map state");
    Require(status.reason_code == "active_map_state_invalid",
            "invalid active-map state did not expose a stable reason code");
    Require(!std::filesystem::exists(store.MapPath("active_state_invalid_map")),
            "SaveMap mutated the map store after active-state validation failed");
    std::filesystem::remove_all(active_state);
  }

  {
    SaveMapEngine engine(store);
    Require(engine.Begin(Request("corrupt_save_state", "corrupt_save_map")).accepted,
            "failed to create SaveMap state-corruption fixture");
    Require(engine.Begin(Request("duplicate_save_key", "duplicate_save_map")).accepted,
            "failed to create SaveMap duplicate-key fixture");
  }
  ReplaceStateValue(
      store.RootDir() / ".save_jobs" / "corrupt_save_state" / "job.state",
      "state",
      "UNKNOWN");
  {
    std::ofstream duplicate(
        store.RootDir() / ".save_jobs" / "duplicate_save_key" / "job.state",
        std::ios::binary | std::ios::app);
    duplicate << "state=FAILED\n";
  }
  {
    SaveMapEngine recovered(store);
    for (const std::string job_id : {"corrupt_save_state", "duplicate_save_key"}) {
      const auto status = recovered.GetStatus(job_id);
      Require(status.has_value(), "corrupt SaveMap journal disappeared: " + job_id);
      Require(status->state == SaveJobState::kFailed,
              "corrupt SaveMap journal did not fail closed: " + job_id);
      Require(status->reason_code == "journal_corrupt",
              "corrupt SaveMap journal lacks stable reason: " + job_id);
      const auto retry = recovered.Retry(job_id);
      Require(!retry.accepted && retry.reason_code == "journal_corrupt",
              "corrupt SaveMap journal was allowed to retry: " + job_id);
    }
    const auto replay = recovered.Begin(
        Request("corrupt_save_state", "corrupt_save_map"));
    Require(!replay.accepted && replay.reason_code == "journal_corrupt",
            "corrupt SaveMap request identity was allowed to execute again");
  }

  {
    const auto lock_root = TempRoot();
    MapStore lock_store(MapStoreConfig{lock_root});
    const auto lock_dir = lock_root / ".save_engine_lock";
    std::filesystem::create_directories(lock_dir);
    std::ofstream owner(lock_dir / "owner.state", std::ios::binary);
    owner << "pid=not-a-pid\n";
    owner.close();
    bool rejected_corrupt_owner = false;
    try {
      SaveMapEngine engine(lock_store);
    } catch (const std::exception&) {
      rejected_corrupt_owner = true;
    }
    Require(rejected_corrupt_owner,
            "SaveMap engine stole a lock with corrupt ownership evidence");
    std::filesystem::remove_all(lock_root);
  }

  const auto obsolete_pointer = store.MapPath("concurrent_map") / "current_version.txt";
  {
    std::ofstream file(obsolete_pointer, std::ios::binary | std::ios::trunc);
    file << "obsolete\n";
  }
  const auto direct_record = store.GetMapRecord("concurrent_map");
  Require(direct_record.has_value(), "obsolete pointer hid direct map record");
  Require(!direct_record->artifacts.empty(), "obsolete pointer hid direct map artifacts");
  {
    SaveMapEngine engine(store);
    const auto request = Request(
        "save_over_obsolete_pointer", "concurrent_map");
    const auto begin = engine.Begin(request);
    Require(begin.accepted, "SaveMap did not accept direct-map replacement fixture");
    const auto provided = engine.ProvideSnapshot(
        request.request_id,
        Snapshot("snapshot_direct_replacement", source_v1));
    Require(provided.accepted, "SaveMap did not accept replacement snapshot");
    const auto status = WaitTerminal(engine, request.request_id);
    Require(status.state == SaveJobState::kSucceeded,
            "obsolete pointer blocked direct-map replacement");
    Require(!std::filesystem::exists(obsolete_pointer),
            "direct-map replacement retained obsolete pointer");
  }
  Require(store.ContentEpoch("concurrent_map") > 0,
          "direct map compatibility version changed");

  std::filesystem::remove_all(root);
  return 0;
}
