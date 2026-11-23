#pragma once

#include "localization/map_optimization/graph.hpp"

#include <array>

namespace lingtu::localization::map_optimization {
namespace detail {

struct GravityRelativeEval {
  std::array<double, 6> error{};
  std::array<std::array<double, 4>, 6> h_from{};
  std::array<std::array<double, 4>, 6> h_to{};
};

GravityRelativeEval evaluate_gravity_relative(
    const Pose& relative,
    const Pose& from_reference,
    const Pose& to_reference,
    const std::array<double, 4>& from_state,
    const std::array<double, 4>& to_state);

}  // namespace detail

// Inputs have passed the shared graph, pose, and gravity-reference validation.
GraphSolution optimize_gravity_graph(const std::vector<Keyframe>& keyframes,
                                     const std::vector<Keyframe>& gravity_reference,
                                     const OptimizeOptions& options);
}
