#include "planner.hpp"
#include "mls_backend.hpp"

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
using global_planner::mls::SurfaceCell;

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
    config.support_depth_cells = 2;
    config.support_height_m = 0.35;
    config.support_height_tolerance_m = 0.05;
    config.support_patch_radius_cells = 0;
    config.support_patch_min_samples = 0;
    config.lowest_traversable_only = false;
    config.max_step_height = 0.45;
    config.max_slope = 0.0;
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
  double planning_z_resolution{0.0};
  bool sweep_valid{false};
  bool motion_diagnostic_valid{false};
  struct SegmentFailure
  {
    std::size_t index;
    std::string reason;
    PointPose from;
    PointPose to;
    std::optional<PointPose> at;
    double horizontal_m;
    double rise_m;
  };
  std::vector<SegmentFailure> sweep_failures;
  std::vector<SegmentFailure> motion_failures;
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
    else if (option == "--planning-anchor-yaw") {
      if (!args.planning_anchor) throw std::runtime_error("planning-anchor-yaw requires planning-anchor");
      args.planning_anchor->yaw = parseDouble(next(), option);
    }
    else if (option == "--self-test") args.self_test = true;
    else if (option == "--robot-radius") args.config.robot_radius = parseDouble(next(), option);
    else if (option == "--body-offset") args.config.body_offset_m = parseDouble(next(), option);
    else if (option == "--body-clearance-below")
      args.config.body_clearance_below_m = parseDouble(next(), option);
    else if (option == "--body-clearance-above")
      args.config.body_clearance_above_m = parseDouble(next(), option);
    else if (option == "--body-collision")
      args.config.body_collision = parseBool(next(), option);
    else if (option == "--direct-support-only")
      args.config.direct_support_only = parseBool(next(), option);
    else if (option == "--support-depth-cells")
      args.config.support_depth_cells = parseInt(next(), option);
    else if (option == "--search-resolution")
      args.config.search_resolution_m = parseDouble(next(), option);
    else if (option == "--surface-closing-radius")
      args.config.surface_closing_radius_m = parseDouble(next(), option);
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
        "usage: octoplanner3d_verify_path --map map.pcd --path path.xyz "
        "[--planning-anchor x y z] [--planning-anchor-yaw radians] [--body-offset meters] "
        "[planner profile options]; path.xyz contains 'x y z [yaw]' per line");
    } else {
      throw std::runtime_error("unknown argument: " + option);
    }
  }
  if (args.self_test) return args;
  if (args.map_path.empty()) throw std::runtime_error("missing --map");
  if (args.path_path.empty()) throw std::runtime_error("missing --path");
  return args;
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
    if (!(row >> point.x >> point.y >> point.z) ||
        !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      throw std::runtime_error("invalid path point at line " + std::to_string(line_number));
    }
    row >> std::ws;
    if (!row.eof()) {
      double yaw;
      if (!(row >> yaw) || !std::isfinite(yaw) || (row >> extra))
        throw std::runtime_error("invalid path yaw at line " + std::to_string(line_number));
      point.yaw = yaw;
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

std::vector<SurfaceCell> makeSelfTestCells(bool wall)
{
  std::vector<SurfaceCell> occupied;
  for (int x = -10; x <= 10; ++x) {
    for (int y = -10; y <= 10; ++y) {
      occupied.push_back({x, y, -7});
    }
  }
  if (wall) {
    for (int y = -3; y <= 3; ++y) {
      for (int z = -2; z <= 4; ++z) {
        occupied.push_back({0, y, z});
      }
    }
  }
  return occupied;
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

  static OctoPlanner3D::TraversabilityFailure pointFailure(
    const OctoPlanner3D & planner,
    const PointPose & point,
    double yaw,
    const PlannerConfig & config,
    bool check_support,
    bool check_body_collision)
  {
    using Failure = OctoPlanner3D::TraversabilityFailure;
    const auto cell = planner.worldToGrid(point.x, point.y, point.z);
    if (!planner.isInsideMetricBounds(cell)) return Failure::OutsideBounds;
    const double reach = config.robot_radius + config.body_offset_m;
    if (planner.noGoIntersects(point, point, reach) ||
        planner.isExternalPreblockedAt(point.x, point.y, point.z)) {
      return Failure::ExternalPreblockedBody;
    }
    if (check_body_collision) {
      const double r = planner.mapResolution();
      const bool explicit_body =
        config.body_clearance_below_m > 0.0 || config.body_clearance_above_m > 0.0;
      const double below = explicit_body ? std::max(0.0, config.body_clearance_below_m) : 0.0;
      const double above =
        explicit_body ? std::max(0.0, config.body_clearance_above_m) : config.robot_radius;
      const double radius_sq = config.robot_radius * config.robot_radius;
      const auto & rust = planner.artifact() ? planner.artifact()->rust_graph : nullptr;
      for (double sign : (config.body_offset_m > 0.0 ? std::vector<double>{-1.0, 1.0}
                                                     : std::vector<double>{0.0})) {
        const double cx = point.x + sign * config.body_offset_m * std::cos(yaw);
        const double cy = point.y + sign * config.body_offset_m * std::sin(yaw);
        const int gx0 = static_cast<int>(std::floor((cx - config.robot_radius) / r));
        const int gx1 = static_cast<int>(std::floor((cx + config.robot_radius) / r));
        const int gy0 = static_cast<int>(std::floor((cy - config.robot_radius) / r));
        const int gy1 = static_cast<int>(std::floor((cy + config.robot_radius) / r));
        const int gz0 = static_cast<int>(std::floor((point.z - below) / r));
        const int gz1 = static_cast<int>(std::floor((point.z + above) / r));
        for (int gx = gx0; gx <= gx1; ++gx) {
          for (int gy = gy0; gy <= gy1; ++gy) {
            const double dx = std::max({gx * r - cx, 0.0, cx - (gx + 1) * r});
            const double dy = std::max({gy * r - cy, 0.0, cy - (gy + 1) * r});
            if (dx * dx + dy * dy > radius_sq + 1e-9) continue;
            const auto floor_z = (config.ground_support && rust)
              ? rust->below(gx, gy, cell.z) : std::nullopt;
            for (int gz = gz0; gz <= gz1; ++gz) {
              if (floor_z && gz <= *floor_z) continue;
              if ((gz + 1) * r <= point.z - below + 1e-6 ||
                  gz * r >= point.z + above - 1e-6) {
                continue;
              }
              if (planner.isOccupiedCell({gx, gy, gz})) return Failure::OccupiedBody;
            }
          }
        }
      }
    } else {
      const auto & rust = planner.artifact() ? planner.artifact()->rust_graph : nullptr;
      const auto floor_z = (config.ground_support && rust)
        ? rust->below(cell.x, cell.y, cell.z + 1) : std::nullopt;
      if ((!floor_z || cell.z > *floor_z) && planner.isOccupiedCell(cell)) {
        return Failure::OccupiedBody;
      }
    }
    if (check_support && !planner.hasSurfaceSupport(point)) return Failure::GroundSupport;
    return Failure::None;
  }

  static Verification verifyPlanner(
    const OctoPlanner3D & planner,
    const std::vector<PointPose> & path,
    const PlannerConfig & config,
    const PointPose * planning_anchor = nullptr)
  {
    Verification result;
    result.resolution = planner.mapResolution();
    result.planning_z_resolution = result.resolution;

    const auto segmentYaw = [](const PointPose & a, const PointPose & b, double fallback) {
      return std::hypot(b.x - a.x, b.y - a.y) > 1e-9
        ? std::atan2(b.y - a.y, b.x - a.x) : fallback;
    };
    const auto segmentSweep = [&](const PointPose & a, const PointPose & b,
                                  OctoPlanner3D::TraversabilityFailure * out_failure,
                                  PointPose * out_failed_point) -> bool {
      const double length = std::hypot(b.x - a.x, b.y - a.y, b.z - a.z);
      const double yaw = segmentYaw(a, b, a.yaw.value_or(b.yaw.value_or(0.0)));
      const int samples = std::max(1, static_cast<int>(std::ceil(4.0 * length / result.resolution)));
      for (int s = 0; s <= samples; ++s) {
        const double t = static_cast<double>(s) / samples;
        const PointPose sample{
          a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), a.z + t * (b.z - a.z), yaw};
        const auto failure = pointFailure(planner, sample, yaw, config, false, config.body_collision);
        if (failure != OctoPlanner3D::TraversabilityFailure::None) {
          if (out_failure) *out_failure = failure;
          if (out_failed_point) *out_failed_point = sample;
          return false;
        }
      }
      return true;
    };

    if (planning_anchor) {
      const double yaw = segmentYaw(*planning_anchor, path.front(), planning_anchor->yaw.value_or(0.0));
      const double horiz = std::hypot(path.front().x - planning_anchor->x,
                                      path.front().y - planning_anchor->y);
      const double dz = std::abs(path.front().z - planning_anchor->z);
      const bool vertical = dz > 1e-6 && horiz <= 1e-6;
      if (pointFailure(planner, *planning_anchor, yaw, config, false, config.body_collision) !=
              OctoPlanner3D::TraversabilityFailure::None ||
          !segmentSweep(*planning_anchor, path.front(), nullptr, nullptr) ||
          vertical ||
          !planner.metricConnectionWithinLimits(*planning_anchor, path.front())) {
        result.reason = result.route_reason = "start_connection_failed";
        result.point_index = 0;
        return result;
      }
    }

    for (std::size_t i = 0; i < path.size(); ++i) {
      const auto & point = path[i];
      const double yaw = point.yaw.value_or(
        i + 1 < path.size() ? segmentYaw(point, path[i + 1], 0.0)
                            : (i > 0 ? segmentYaw(path[i - 1], point, 0.0) : 0.0));
      const auto failure = pointFailure(
        planner, point, yaw, config, config.ground_support && i != 0, config.body_collision);
      if (failure != OctoPlanner3D::TraversabilityFailure::None) {
        result.reason = std::string("point_") + failureName(failure);
        result.route_reason = result.reason;
        result.point_index = i;
        return result;
      }
      ++result.checked_points;
    }
    result.route_valid = true;
    result.route_reason = "ok";

    for (std::size_t i = 0; i + 1U < path.size(); ++i) {
      const auto & from = path[i];
      const auto & to = path[i + 1U];
      const double horizontal = std::hypot(to.x - from.x, to.y - from.y);
      const double rise = std::abs(to.z - from.z);
      OctoPlanner3D::TraversabilityFailure sweep_failure =
        OctoPlanner3D::TraversabilityFailure::None;
      PointPose failed_point{};
      if (!segmentSweep(from, to, &sweep_failure, &failed_point)) {
        result.sweep_failures.push_back(
          {i, failureName(sweep_failure), from, to, failed_point, horizontal, rise});
      }
      const bool adjacent = horizontal <= result.resolution * 1.5;
      bool motion_ok = true;
      const char * reason = "slope_limit";
      if (rise > 1e-6 && horizontal <= 1e-6) {
        motion_ok = false;
        reason = "vertical_transition";
      } else if (adjacent) {
        if (!planner.metricConnectionWithinLimits(from, to)) {
          motion_ok = false;
          reason = (config.max_step_height > 0.0 && rise > config.max_step_height + 1e-6)
            ? "step_height_limit" : "slope_limit";
        }
      } else if (config.max_slope > 0.0 && rise > config.max_slope * horizontal + 1e-6) {
        motion_ok = false;
        reason = "slope_limit";
      }
      if (!motion_ok) {
        result.motion_failures.push_back(
          {i, reason, from, to, {}, horizontal, rise});
      }
      ++result.checked_segments;
    }
    result.sweep_valid = result.sweep_failures.empty();
    result.motion_diagnostic_valid = result.motion_failures.empty();
    result.valid = result.sweep_valid && result.motion_diagnostic_valid;
    result.reason = !result.sweep_valid ? "segment_sweep_failed" :
      (!result.motion_diagnostic_valid ? "segment_motion_failed" : "ok");
    if (!result.sweep_valid) result.segment_index = result.sweep_failures.front().index;
    else if (!result.motion_diagnostic_valid) result.segment_index = result.motion_failures.front().index;
    return result;
  }

  static Verification verifyCells(
    const std::vector<SurfaceCell> & occupied,
    double resolution,
    const std::vector<PointPose> & path,
    const PlannerConfig & config,
    const PointPose * planning_anchor = nullptr)
  {
    OctoPlanner3D planner;
    planner.setConfig(config);
    planner.setOccupiedCells(occupied, {}, resolution);
    return verifyPlanner(planner, path, config, planning_anchor);
  }

  static Verification verifyPcd(
    const std::string & pcd_path,
    const std::vector<PointPose> & path,
    const PlannerConfig & config,
    const PointPose * planning_anchor = nullptr)
  {
    const double resolution =
      std::isfinite(config.search_resolution_m) && config.search_resolution_m >= 0.20
      ? config.search_resolution_m
      : 0.20;
    OctoPlanner3D planner;
    planner.setConfig(config);
    planner.setPcdMap(pcd_path, resolution);
    return verifyPlanner(planner, path, config, planning_anchor);
  }
};

}  // namespace global_planner

namespace {

void writeSegmentFailures(const std::vector<Verification::SegmentFailure> & failures)
{
  const auto point = [](const PointPose & p) {
    std::cout << '[' << p.x << ',' << p.y << ',' << p.z << ']';
  };
  std::cout << '[';
  bool first = true;
  for (const auto & failure : failures) {
    if (!first) std::cout << ',';
    first = false;
    std::cout << "{\"segment_index\":" << failure.index
      << ",\"reason\":\"" << jsonEscape(failure.reason) << "\",\"from\":";
    point(failure.from);
    std::cout << ",\"to\":";
    point(failure.to);
    std::cout << ",\"at\":";
    if (failure.at) point(*failure.at);
    else std::cout << "null";
    std::cout << ",\"horizontal_m\":" << failure.horizontal_m
      << ",\"rise_m\":" << failure.rise_m << ",\"slope\":";
    if (failure.horizontal_m > 1e-9) std::cout << failure.rise_m / failure.horizontal_m;
    else std::cout << "null";
    std::cout << '}';
  }
  std::cout << ']';
}

bool runSelfTest(const PlannerConfig & base_config)
{
  constexpr double kRes = 0.05;
  PlannerConfig config = base_config;
  config.body_collision = true;
  config.robot_radius = 0.10;
  std::vector<PointPose> clear_path, blocked_path;
  for (int x = -8; x <= 7; ++x) {
    clear_path.push_back({(x + 0.5) * kRes, 0.325, 0.05});
    blocked_path.push_back({(x + 0.5) * kRes, 0.025, 0.05});
  }
  const auto clear = global_planner::OctoPlannerGridQueryTest::verifyCells(
    makeSelfTestCells(false), kRes, clear_path, config);
  const auto blocked = global_planner::OctoPlannerGridQueryTest::verifyCells(
    makeSelfTestCells(true), kRes, blocked_path, config);

  std::vector<SurfaceCell> ramp;
  for (int x = -10; x <= 10; ++x) {
    for (int y = -10; y <= 10; ++y) {
      ramp.push_back({x, y, x - 7});
    }
  }
  config.max_slope = 0.57735;
  std::vector<PointPose> ramp_path;
  for (int x = -8; x <= 7; ++x)
    ramp_path.push_back({(x + 0.5) * kRes, 0.025, (x + 1.0) * kRes});
  const auto rising = global_planner::OctoPlannerGridQueryTest::verifyCells(
    ramp, kRes, ramp_path, config);
  const auto shortcut = global_planner::OctoPlannerGridQueryTest::verifyCells(
    makeSelfTestCells(false), kRes, {clear_path.front(), clear_path.back()}, config);

  auto corner = makeSelfTestCells(false);
  for (int gz = -6; gz <= 4; ++gz) corner.push_back({-4, -1, gz});
  config.robot_radius = .01;
  config.body_clearance_below_m = config.body_clearance_above_m = .01;
  config.ground_support = false;
  const auto sparse_clear = global_planner::OctoPlannerGridQueryTest::verifyCells(
    makeSelfTestCells(false), kRes, {clear_path.front(), clear_path.back()}, config);
  const auto sparse_wall = global_planner::OctoPlannerGridQueryTest::verifyCells(
    makeSelfTestCells(true), kRes, {blocked_path.front(), blocked_path.back()}, config);
  const std::vector<PointPose> corner_path{
    {-.175, -.075, .05}, {-.175, -.075, .075}, {-.125, -.025, .075}};
  const auto hidden = global_planner::OctoPlannerGridQueryTest::verifyCells(
    corner, kRes, corner_path, config);

  config.robot_radius = .10;
  config.body_clearance_below_m = config.body_clearance_above_m = .01;
  const PointPose blocked_anchor{.025, .025, .05};
  const auto bad_entry = global_planner::OctoPlannerGridQueryTest::verifyCells(
    makeSelfTestCells(true), kRes, clear_path, config, &blocked_anchor);
  const PointPose high_anchor{clear_path.front().x, clear_path.front().y, .10};
  const auto vertical_entry = global_planner::OctoPlannerGridQueryTest::verifyCells(
    makeSelfTestCells(false), kRes, clear_path, config, &high_anchor);
  const PointPose free_anchor{clear_path.front().x + .01, clear_path.front().y, .05};
  const auto free_entry = global_planner::OctoPlannerGridQueryTest::verifyCells(
    makeSelfTestCells(false), kRes, clear_path, config, &free_anchor);

  const auto check = [&](bool ok, const char * name) {
    if (!ok) std::cerr << "self_test check failed: " << name << '\n';
    return ok;
  };
  return check(clear.valid && clear.route_valid, "clear") &&
    check(!blocked.route_valid, "blocked") &&
    check(rising.route_valid && !rising.valid && !rising.motion_diagnostic_valid, "rising") &&
    check(sparse_clear.valid, "sparse_clear") &&
    check(sparse_wall.route_valid && !sparse_wall.sweep_valid, "sparse_wall") &&
    check(hidden.route_valid && !hidden.sweep_valid && hidden.checked_segments == 2U &&
          !hidden.sweep_failures.empty() && hidden.sweep_failures.front().index == 1U &&
          hidden.sweep_failures.front().reason == "occupied_body" &&
          !hidden.motion_failures.empty() && hidden.motion_failures.front().index == 0U &&
          hidden.reason == "segment_sweep_failed", "hidden") &&
    check(shortcut.valid, "shortcut") &&
    check(!bad_entry.valid && bad_entry.reason == "start_connection_failed", "bad_entry") &&
    check(!vertical_entry.valid && vertical_entry.reason == "start_connection_failed", "vertical_entry") &&
    check(free_entry.valid, "free_entry");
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
        result.sweep_valid = result.motion_diagnostic_valid = passed;
      } else {
        result = global_planner::OctoPlannerGridQueryTest::verifyPcd(
          args.map_path, loadPath(args.path_path), args.config,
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
      << ",\"resolution\":" << result.resolution
      << ",\"planning_z_resolution\":" << result.planning_z_resolution
      << ",\"sweep_valid\":" << (result.sweep_valid ? "true" : "false")
      << ",\"motion_diagnostic_valid\":" << (result.motion_diagnostic_valid ? "true" : "false")
      << ",\"max_step_height_m\":" << args.config.max_step_height
      << ",\"max_slope\":" << args.config.max_slope
      << ",\"sweep_failures\":";
    writeSegmentFailures(result.sweep_failures);
    std::cout << ",\"motion_failures\":";
    writeSegmentFailures(result.motion_failures);
    std::cout << "}\n";
    return result.valid ? 0 : 2;
  } catch (const std::exception & error) {
    std::cout << "{\"valid\":false,\"error\":\""
              << jsonEscape(error.what()) << "\"}\n";
    return 1;
  }
}
