#include "global_planner.h"

#include <octomap/AbstractOcTree.h>
#include <octomap/OcTree.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <streambuf>
#include <string>
#include <vector>

#ifdef _WIN32
#include <io.h>
#else
#include <unistd.h>
#endif

namespace {

using global_planner::OctoPlanner3D;
using global_planner::PlannerConfig;
using global_planner::PointPose;

struct Args
{
  std::string map_path;
  std::string path_path;
  bool self_test{false};
  PlannerConfig config;
  std::optional<PointPose> planning_anchor;

  Args()
  {
    config.robot_radius = 0.155;
    config.body_clearance_below_m = 0.10;
    config.body_clearance_above_m = 0.10;
    config.ground_support = true;
    config.direct_support_only = false;
    config.support_radius_cells = 1;
    config.support_depth_cells = 2;
    config.support_height_m = 0.35;
    config.support_height_tolerance_m = 0.05;
    config.support_patch_radius_cells = 0;
    config.support_patch_min_samples = 0;
    config.lowest_traversable_only = false;
    config.max_step_height = 0.45;
    config.max_slope = 0.57735;
  }
};

struct Verification
{
  bool valid{false};
  bool route_valid{false};
  std::string route_reason{"not_checked"};
  std::string reason;
  std::size_t point_index{0};
  std::size_t segment_index{0};
  std::size_t checked_points{0};
  std::size_t checked_segments{0};
  double resolution{0.0};
};

class RedirectStdoutToStderr
{
public:
  RedirectStdoutToStderr()
  : original_cout_(std::cout.rdbuf(std::cerr.rdbuf())),
    original_stdout_fd_(duplicateFd(fileNo(stdout)))
  {
    std::fflush(stdout);
    if (original_stdout_fd_ >= 0) {
      duplicateTo(fileNo(stderr), fileNo(stdout));
    }
  }

  ~RedirectStdoutToStderr()
  {
    std::fflush(stdout);
    if (original_stdout_fd_ >= 0) {
      duplicateTo(original_stdout_fd_, fileNo(stdout));
      closeFd(original_stdout_fd_);
    }
    std::cout.rdbuf(original_cout_);
  }

private:
  static int fileNo(FILE * file)
  {
#ifdef _WIN32
    return _fileno(file);
#else
    return fileno(file);
#endif
  }

  static int duplicateFd(int fd)
  {
#ifdef _WIN32
    return _dup(fd);
#else
    return dup(fd);
#endif
  }

  static void duplicateTo(int from, int to)
  {
#ifdef _WIN32
    (void)_dup2(from, to);
#else
    (void)dup2(from, to);
#endif
  }

  static void closeFd(int fd)
  {
#ifdef _WIN32
    (void)_close(fd);
#else
    (void)close(fd);
#endif
  }

  std::streambuf * original_cout_;
  int original_stdout_fd_;
};

double parseDouble(const std::string & value, const std::string & option)
{
  char * end = nullptr;
  const double result = std::strtod(value.c_str(), &end);
  if (end == value.c_str() || *end != '\0' || !std::isfinite(result)) {
    throw std::runtime_error("invalid value for " + option + ": " + value);
  }
  return result;
}

int parseInt(const std::string & value, const std::string & option)
{
  char * end = nullptr;
  const long result = std::strtol(value.c_str(), &end, 10);
  if (end == value.c_str() || *end != '\0') {
    throw std::runtime_error("invalid value for " + option + ": " + value);
  }
  return static_cast<int>(result);
}

bool parseBool(const std::string & value, const std::string & option)
{
  if (value == "true" || value == "1") return true;
  if (value == "false" || value == "0") return false;
  throw std::runtime_error("invalid value for " + option + ": " + value);
}

Args parseArgs(int argc, char ** argv)
{
  Args args;
  for (int i = 1; i < argc; ++i) {
    const std::string option = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) throw std::runtime_error("missing value for " + option);
      return argv[++i];
    };
    if (option == "--map") args.map_path = next();
    else if (option == "--path") args.path_path = next();
    else if (option == "--planning-anchor") {
      args.planning_anchor = PointPose{
        parseDouble(next(), option),
        parseDouble(next(), option),
        parseDouble(next(), option)};
    }
    else if (option == "--self-test") args.self_test = true;
    else if (option == "--robot-radius") args.config.robot_radius = parseDouble(next(), option);
    else if (option == "--body-clearance-below")
      args.config.body_clearance_below_m = parseDouble(next(), option);
    else if (option == "--body-clearance-above")
      args.config.body_clearance_above_m = parseDouble(next(), option);
    else if (option == "--direct-support-only")
      args.config.direct_support_only = parseBool(next(), option);
    else if (option == "--support-radius-cells")
      args.config.support_radius_cells = parseInt(next(), option);
    else if (option == "--support-depth-cells")
      args.config.support_depth_cells = parseInt(next(), option);
    else if (option == "--support-height")
      args.config.support_height_m = parseDouble(next(), option);
    else if (option == "--support-height-tolerance")
      args.config.support_height_tolerance_m = parseDouble(next(), option);
    else if (option == "--support-patch-radius-cells")
      args.config.support_patch_radius_cells = parseInt(next(), option);
    else if (option == "--support-patch-min-samples")
      args.config.support_patch_min_samples = parseInt(next(), option);
    else if (option == "--lowest-traversable-only")
      args.config.lowest_traversable_only = parseBool(next(), option);
    else if (option == "--max-step-height")
      args.config.max_step_height = parseDouble(next(), option);
    else if (option == "--max-slope") args.config.max_slope = parseDouble(next(), option);
    else if (option == "--help" || option == "-h") {
      throw std::runtime_error(
        "usage: octoplanner3d_verify_path --map map.bt --path path.xyz "
        "[--planning-anchor x y z] "
        "[planner profile options]; path.xyz contains one 'x y z' point per line");
    } else {
      throw std::runtime_error("unknown argument: " + option);
    }
  }
  if (args.self_test) return args;
  if (args.map_path.empty()) throw std::runtime_error("missing --map");
  if (args.path_path.empty()) throw std::runtime_error("missing --path");
  return args;
}

std::shared_ptr<octomap::OcTree> loadTree(const std::string & path)
{
  std::unique_ptr<octomap::AbstractOcTree> raw(octomap::AbstractOcTree::read(path));
  if (!raw) {
    auto tree = std::make_shared<octomap::OcTree>(0.2);
    if (tree->readBinary(path)) return tree;
    throw std::runtime_error("failed to read OctoMap: " + path);
  }
  auto * tree = dynamic_cast<octomap::OcTree *>(raw.release());
  if (tree == nullptr) throw std::runtime_error("OctoMap is not an OcTree: " + path);
  return std::shared_ptr<octomap::OcTree>(tree);
}

std::vector<PointPose> loadPath(const std::string & path)
{
  std::ifstream input(path);
  if (!input) throw std::runtime_error("failed to open path: " + path);
  std::vector<PointPose> points;
  std::string line;
  std::size_t line_number = 0;
  while (std::getline(input, line)) {
    ++line_number;
    const auto comment = line.find('#');
    if (comment != std::string::npos) line.resize(comment);
    std::istringstream row(line);
    row >> std::ws;
    if (row.eof()) continue;
    PointPose point;
    std::string extra;
    if (!(row >> point.x >> point.y >> point.z) || (row >> extra) ||
        !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      throw std::runtime_error("invalid path point at line " + std::to_string(line_number));
    }
    points.push_back(point);
  }
  if (points.size() < 2U) throw std::runtime_error("path must contain at least two points");
  return points;
}

std::string jsonEscape(const std::string & value)
{
  std::ostringstream out;
  for (const char ch : value) {
    if (ch == '\\' || ch == '"') out << '\\';
    if (ch == '\n') out << "\\n";
    else if (ch == '\r') out << "\\r";
    else if (ch == '\t') out << "\\t";
    else out << ch;
  }
  return out.str();
}

std::shared_ptr<octomap::OcTree> makeSelfTestMap(bool wall)
{
  constexpr double resolution = 0.05;
  auto tree = std::make_shared<octomap::OcTree>(resolution);
  for (int x = -10; x <= 10; ++x) {
    for (int y = -10; y <= 10; ++y) {
      tree->updateNode(octomap::point3d(
        (x + 0.5) * resolution, (y + 0.5) * resolution, -0.325), true);
      for (int z = -6; z <= 6; ++z) {
        tree->updateNode(octomap::point3d(
          (x + 0.5) * resolution, (y + 0.5) * resolution,
          (z + 0.5) * resolution), false);
      }
    }
  }
  if (wall) {
    for (int y = -3; y <= 3; ++y) {
      for (int z = -2; z <= 4; ++z) {
        tree->updateNode(octomap::point3d(
          0.025, (y + 0.5) * resolution, (z + 0.5) * resolution), true);
      }
    }
  }
  tree->updateInnerOccupancy();
  return tree;
}

}  // namespace

namespace global_planner {

struct OctoPlannerGridQueryTest
{
  static const char * failureName(OctoPlanner3D::TraversabilityFailure failure)
  {
    using Failure = OctoPlanner3D::TraversabilityFailure;
    switch (failure) {
      case Failure::None: return "none";
      case Failure::OutsideBounds: return "outside_bounds";
      case Failure::UnknownSpace: return "unknown_space";
      case Failure::GroundSupport: return "ground_support";
      case Failure::ExternalPreblockedBelow: return "external_preblocked_below";
      case Failure::ExternalPreblockedBody: return "external_preblocked_body";
      case Failure::OccupiedBody: return "occupied_body";
    }
    return "unknown_failure";
  }

  static Verification verify(
    const std::shared_ptr<octomap::OcTree> & tree,
    const std::vector<PointPose> & path,
    const PlannerConfig & config,
    const PointPose * planning_anchor = nullptr)
  {
    Verification result;
    result.resolution = tree->getResolution();
    OctoPlanner3D planner;
    planner.setConfig(config);
    planner.setOctomap(tree);

    // A planner may snap the first output waypoint away from the requested
    // start.  When the request pose is available, anchor the verification
    // lattice at that pose so it uses the same planning offset as planning.
    // Falling back to the first waypoint preserves the standalone path-file
    // contract for callers that have no request metadata.
    const auto & first = planning_anchor != nullptr ? *planning_anchor : path.front();
    planner.planning_offset_ = {};
    if (config.support_height_m > 0.0 && !config.lowest_traversable_only) {
      const auto center = planner.gridToWorld(planner.worldToGrid(first.x, first.y, first.z));
      planner.planning_offset_ = {
        first.x - center.x(), first.y - center.y(), first.z - center.z()};
    }

    std::vector<GridIndex> cells;
    cells.reserve(path.size());
    for (std::size_t i = 0; i < path.size(); ++i) {
      const auto & point = path[i];
      const auto cell = planner.worldToGrid(
        point.x - planner.planning_offset_.x,
        point.y - planner.planning_offset_.y,
        point.z - planner.planning_offset_.z);
      OctoPlanner3D::TraversabilityFailure failure;
      if (!planner.isPlanningCellTraversableDetailed(
            cell, config.robot_radius, config.ground_support,
            config.direct_support_only, config.support_radius_cells,
            config.support_depth_cells, &failure)) {
        result.reason = std::string("point_") + failureName(failure);
        result.route_reason = result.reason;
        result.point_index = i;
        return result;
      }
      ++result.checked_points;
      cells.push_back(cell);
    }
    // Match the upstream graph contract independently of continuous motion.
    for (std::size_t i = 0; i + 1U < cells.size(); ++i) {
      const auto & a = cells[i];
      const auto & b = cells[i + 1U];
      const int span = std::max({std::abs(a.x-b.x), std::abs(a.y-b.y), std::abs(a.z-b.z)});
      if (span != 1) {
        result.reason = "non_adjacent_route";
        result.route_reason = result.reason;
        result.segment_index = i;
        return result;
      }
    }
    result.route_valid = true;
    result.route_reason = "ok";

    for (std::size_t i = 0; i + 1U < path.size(); ++i) {
      // The planner emits planningPoint(cell), which includes its lattice
      // offset.  Use the same reconstructed points for swept clearance;
      // checking the raw text coordinates would apply a different lattice
      // when the start was snapped.
      const auto from = planner.planningPoint(cells[i]);
      const auto to = planner.planningPoint(cells[i + 1U]);
      if (!planner.sweptRouteFree(
            from,
            to)) {
        result.reason = "segment_sweep_failed";
        result.segment_index = i;
        return result;
      }
      // Diagnostic only: this is stricter than a global graph route and is
      // not a SCAN trajectory validation or an additional search gate.
      if (!planner.isMotionAllowed(cells[i], cells[i + 1U])) {
        result.reason = "segment_motion_failed";
        result.segment_index = i;
        return result;
      }
      ++result.checked_segments;
    }
    result.valid = true;
    result.reason = "ok";
    return result;
  }
};

}  // namespace global_planner

namespace {

bool runSelfTest(const PlannerConfig & base_config)
{
  PlannerConfig config = base_config;
  config.robot_radius = 0.10;
  std::vector<PointPose> clear_path, blocked_path;
  for (int x = -8; x <= 7; ++x) {
    clear_path.push_back({(x+0.5)*0.05, 0.325, 0.025});
    blocked_path.push_back({(x+0.5)*0.05, 0.025, 0.025});
  }
  const auto clear = global_planner::OctoPlannerGridQueryTest::verify(
    makeSelfTestMap(false), clear_path, config);
  const auto blocked = global_planner::OctoPlannerGridQueryTest::verify(
    makeSelfTestMap(true), blocked_path, config);

  auto ramp = std::make_shared<octomap::OcTree>(0.05);
  for (int x = -10; x <= 10; ++x) {
    for (int y = -10; y <= 10; ++y) {
      for (int z = x - 7; z <= x + 8; ++z) {
        ramp->updateNode(octomap::point3d(
          (x + 0.5) * 0.05, (y + 0.5) * 0.05, (z + 0.5) * 0.05),
          z == x - 7);
      }
    }
  }
  ramp->updateInnerOccupancy();
  config.max_slope = 0.57735;
  std::vector<PointPose> ramp_path;
  for (int x = -8; x <= 7; ++x)
    ramp_path.push_back({(x+0.5)*0.05, 0.025, (x+0.5)*0.05});
  const auto rising = global_planner::OctoPlannerGridQueryTest::verify(ramp, ramp_path, config);
  const auto shortcut = global_planner::OctoPlannerGridQueryTest::verify(
    makeSelfTestMap(false), {clear_path.front(), clear_path.back()}, config);
  return clear.valid && clear.route_valid && !blocked.route_valid &&
    rising.route_valid && !rising.valid && rising.reason == "segment_motion_failed" &&
    !shortcut.route_valid && shortcut.route_reason == "non_adjacent_route";
}

}  // namespace

int main(int argc, char ** argv)
{
  try {
    const Args args = parseArgs(argc, argv);
    Verification result;
    {
      RedirectStdoutToStderr redirect;
      if (args.self_test) {
        const bool passed = runSelfTest(args.config);
        result.valid = passed;
        result.route_valid = passed;
        result.route_reason = passed ? "self_test_passed" : "self_test_failed";
        result.reason = passed ? "self_test_passed" : "self_test_failed";
      } else {
        result = global_planner::OctoPlannerGridQueryTest::verify(
          loadTree(args.map_path), loadPath(args.path_path), args.config,
          args.planning_anchor ? &*args.planning_anchor : nullptr);
      }
    }
    std::cout
      << "{\"route_valid\":" << (result.route_valid ? "true" : "false")
      << ",\"route_reason\":\"" << jsonEscape(result.route_reason) << "\""
      << ",\"valid\":" << (result.valid ? "true" : "false")
      << ",\"reason\":\"" << jsonEscape(result.reason) << "\""
      << ",\"point_index\":" << result.point_index
      << ",\"segment_index\":" << result.segment_index
      << ",\"checked_points\":" << result.checked_points
      << ",\"checked_segments\":" << result.checked_segments
      << ",\"resolution\":" << result.resolution << "}\n";
    return result.valid ? 0 : 2;
  } catch (const std::exception & error) {
    std::cout << "{\"valid\":false,\"error\":\""
              << jsonEscape(error.what()) << "\"}\n";
    return 1;
  }
}
