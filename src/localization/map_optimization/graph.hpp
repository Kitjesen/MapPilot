#pragma once

#include "localization/map_optimization/map.hpp"
#include "localization/map_optimization/poses.hpp"

#include <array>
#include <filesystem>
#include <string>
#include <vector>

namespace lingtu::localization::map_optimization {

struct GeometricConstraint {
  std::size_t from_index = 0;
  std::size_t to_index = 0;
  Pose pose_from_to;
  // SE(3) tangent information order is fixed:
  // [omega_x, omega_y, omega_z, upsilon_x, upsilon_y, upsilon_z].
  // A caller must provide every axis explicitly; zero defaults fail closed.
  // Packed row-major upper triangle of the full 6x6 information matrix.
  std::array<double, 21> information_upper{};
};

struct OptimizeOptions {
  std::string strategy = "pgo";
  std::size_t max_iterations = 30;
  std::vector<GeometricConstraint> geometric_constraints;
  // Original LIO attitudes, independent of warm-started optimizer estimates.
  // When empty, optimize_graph() uses the input keyframes as reference.
  std::vector<Keyframe> gravity_reference;
  double max_gravity_error_rad = 0.03;
};

struct OptimizationReport {
  std::size_t iterations = 0;
  bool converged = false;
  double initial_cost = 0.0;
  double final_cost = 0.0;
};

struct GraphSolution {
  bool ok = false;
  std::string code;
  std::string message;
  std::vector<Keyframe> keyframes;
  OptimizationReport report{};
};

// Nodes reachable from the fixed first pose through measured edges only.
std::vector<std::size_t> connected_pose_indices(
    std::size_t pose_count, const std::vector<GeometricConstraint>& constraints,
    std::size_t root = 0);

// Pure in-memory solve. Input poses are estimates, never synthesized factors.
// Both the save-time writer and the online worker use this quality gate.
GraphSolution optimize_graph(const std::vector<Keyframe>& keyframes,
                             const OptimizeOptions& options);

Result optimize_map(const Map& map, const OptimizeOptions& options);


}  // namespace lingtu::localization::map_optimization
