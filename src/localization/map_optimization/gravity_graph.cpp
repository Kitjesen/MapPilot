#include "localization/map_optimization/gravity_graph.hpp"
#include "localization/map_optimization/pose_math.hpp"

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>

namespace lingtu::localization::map_optimization {
namespace {
using State = gtsam::Vector4;  // World yaw correction, followed by XYZ.

gtsam::Pose3 pose(const State& state, const gtsam::Rot3& reference) {
  return {gtsam::Rot3::Rz(state[0]) * reference,
          gtsam::Point3(state[1], state[2], state[3])};
}
gtsam::Rot3 rotation(const Pose& value) {
  Eigen::Quaterniond q(value.qw, value.qx, value.qy, value.qz);
  return gtsam::Rot3(q.normalized());
}

struct Measurement {
  gtsam::Pose3 relative;
  gtsam::Pose3 relative_inverse;
  gtsam::Rot3 from_reference;
  gtsam::Rot3 to_reference;
  gtsam::Vector3 from_z_axis;
  gtsam::Vector3 to_z_axis;

  Measurement(const gtsam::Pose3& rel,
              const gtsam::Rot3& from_ref,
              const gtsam::Rot3& to_ref)
      : relative(rel),
        relative_inverse(rel.inverse()),
        from_reference(from_ref),
        to_reference(to_ref),
        // R_z(theta) leaves e_z invariant, so R(theta)^T * e_z = R_ref^T * e_z.
        from_z_axis(from_ref.matrix().row(2).transpose()),
        to_z_axis(to_ref.matrix().row(2).transpose()) {}

  static Eigen::Matrix<double, 6, 4> pose_jacobian(
      const gtsam::Rot3& rot, const gtsam::Vector3& z_axis) {
    Eigen::Matrix<double, 6, 4> H = Eigen::Matrix<double, 6, 4>::Zero();
    H.block<3, 1>(0, 0) = z_axis;
    H.block<3, 3>(3, 1) = rot.matrix().transpose();
    return H;
  }

  gtsam::Vector6 evaluate(const State& from, const State& to,
                          gtsam::Matrix* h1 = nullptr,
                          gtsam::Matrix* h2 = nullptr) const {
    const gtsam::Rot3 from_rot = gtsam::Rot3::Rz(from[0]) * from_reference;
    const gtsam::Rot3 to_rot = gtsam::Rot3::Rz(to[0]) * to_reference;
    const gtsam::Pose3 p_from(from_rot, gtsam::Point3(from[1], from[2], from[3]));
    const gtsam::Pose3 p_to(to_rot, gtsam::Point3(to[1], to[2], to[3]));

    if (h1 == nullptr && h2 == nullptr) {
      return gtsam::Pose3::Logmap(relative_inverse.compose(p_from.between(p_to)));
    }
    gtsam::Matrix6 H_pred_from, H_pred_to, H_delta_pred, H_log;
    const gtsam::Pose3 predicted = p_from.between(
        p_to,
        h1 != nullptr ? &H_pred_from : nullptr,
        h2 != nullptr ? &H_pred_to : nullptr);
    const gtsam::Pose3 delta = relative_inverse.compose(predicted, {}, &H_delta_pred);
    const gtsam::Vector6 err = gtsam::Pose3::Logmap(delta, &H_log);
    const gtsam::Matrix6 H_log_pred = H_log * H_delta_pred;
    if (h1 != nullptr) {
      *h1 = (H_log_pred * H_pred_from) * pose_jacobian(from_rot, from_z_axis);
    }
    if (h2 != nullptr) {
      *h2 = (H_log_pred * H_pred_to) * pose_jacobian(to_rot, to_z_axis);
    }
    return err;
  }
};

class RelativeFactor final : public gtsam::NoiseModelFactorN<State, State> {
  using Base = gtsam::NoiseModelFactorN<State, State>;
  Measurement measurement_;
 public:
  RelativeFactor(std::size_t from, std::size_t to, Measurement measurement,
                 const gtsam::SharedNoiseModel& noise)
      : Base(noise, from, to), measurement_(std::move(measurement)) {}
  gtsam::Vector evaluateError(const State& from, const State& to,
      gtsam::Matrix* h1 = nullptr,
      gtsam::Matrix* h2 = nullptr) const override {
    return measurement_.evaluate(from, to, h1, h2);
  }
};

// Eliminate the fixed node instead of approximating it with a large prior weight.
class AnchorFactor final : public gtsam::NoiseModelFactorN<State> {
  using Base = gtsam::NoiseModelFactorN<State>;
  Measurement measurement_;
  State anchor_;
  bool from_fixed_;
 public:
  AnchorFactor(std::size_t key, Measurement measurement, State anchor, bool from_fixed,
               const gtsam::SharedNoiseModel& noise)
      : Base(noise, key), measurement_(std::move(measurement)),
        anchor_(std::move(anchor)), from_fixed_(from_fixed) {}
  gtsam::Vector evaluateError(const State& value,
      gtsam::Matrix* h = nullptr) const override {
    if (from_fixed_) {
      return measurement_.evaluate(anchor_, value, nullptr, h);
    }
    return measurement_.evaluate(value, anchor_, h, nullptr);
  }
};
}

namespace detail {

GravityRelativeEval evaluate_gravity_relative(
    const Pose& relative,
    const Pose& from_reference,
    const Pose& to_reference,
    const std::array<double, 4>& from_state,
    const std::array<double, 4>& to_state) {
  const Measurement measurement(
      gtsam::Pose3(rotation(relative), gtsam::Point3(relative.x, relative.y, relative.z)),
      rotation(from_reference), rotation(to_reference));
  State from, to;
  for (int i = 0; i < 4; ++i) {
    from[i] = from_state[static_cast<std::size_t>(i)];
    to[i] = to_state[static_cast<std::size_t>(i)];
  }
  gtsam::Matrix h1, h2;
  const gtsam::Vector6 err = measurement.evaluate(from, to, &h1, &h2);
  GravityRelativeEval out;
  for (int r = 0; r < 6; ++r) {
    out.error[static_cast<std::size_t>(r)] = err[r];
    for (int c = 0; c < 4; ++c) {
      out.h_from[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)] = h1(r, c);
      out.h_to[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)] = h2(r, c);
    }
  }
  return out;
}

}  // namespace detail

GraphSolution optimize_gravity_graph(const std::vector<Keyframe>& keyframes,
                                     const std::vector<Keyframe>& gravity_reference,
                                     const OptimizeOptions& options) {
  GraphSolution result;
  try {
    std::vector<State> states;
    std::vector<gtsam::Rot3> references;
    states.reserve(keyframes.size());
    references.reserve(keyframes.size());
    for (std::size_t i = 0; i < keyframes.size(); ++i) {
      const auto& estimate = keyframes[i].pose;
      const auto& reference = gravity_reference[i].pose;
      State state;
      state << pose_rpy(estimate)[2] - pose_rpy(reference)[2], estimate.x, estimate.y, estimate.z;
      states.push_back(state);
      references.push_back(rotation(reference));
    }
    gtsam::NonlinearFactorGraph graph;
    gtsam::Values initial;
    for (std::size_t i = 1; i < states.size(); ++i) initial.insert(i, states[i]);
    for (const auto& edge : options.geometric_constraints) {
      const auto& p = edge.pose_from_to;
      Measurement measurement{{rotation(p), gtsam::Point3(p.x, p.y, p.z)},
                              references[edge.from_index], references[edge.to_index]};
      // A fixed-gravity solve cannot accept a measurement requiring different tilt.
      const auto g_from = references[edge.from_index].unrotate(gtsam::Point3(0, 0, 1));
      const auto g_to = references[edge.to_index].unrotate(gtsam::Point3(0, 0, 1));
      const auto predicted = measurement.relative.rotation().rotate(g_to);
      if (std::acos(std::clamp(g_from.dot(predicted), -1.0, 1.0)) > options.max_gravity_error_rad) {
        result.code = "optimizer_gravity_inconsistent";
        result.message = "measured rotation conflicts with the original gravity observations";
        return result;
      }
      gtsam::Matrix6 information;
      std::size_t packed = 0;
      for (int row = 0; row < 6; ++row)
        for (int col = row; col < 6; ++col)
          information(row, col) = information(col, row) = edge.information_upper[packed++];
      Eigen::SelfAdjointEigenSolver<gtsam::Matrix6> eig(information);
      if (eig.info() != Eigen::Success) throw std::runtime_error("information decomposition failed");
      // Rank-four information is intentional; do not invent precision in its nullspace.
      const gtsam::Matrix6 whitening = eig.eigenvalues().cwiseMax(0).cwiseSqrt().asDiagonal() *
                                       eig.eigenvectors().transpose();
      const auto noise = gtsam::noiseModel::Gaussian::SqrtInformation(whitening, false);
      if (edge.from_index == 0 || edge.to_index == 0)
        graph.emplace_shared<AnchorFactor>(edge.from_index == 0 ? edge.to_index : edge.from_index,
            measurement, states[0], edge.from_index == 0, noise);
      else
        graph.emplace_shared<RelativeFactor>(edge.from_index, edge.to_index, measurement, noise);
    }
    gtsam::LevenbergMarquardtParams parameters;
    parameters.maxIterations = options.max_iterations;
    parameters.relativeErrorTol = 1e-9;
    parameters.absoluteErrorTol = 1e-9;
    gtsam::LevenbergMarquardtOptimizer optimizer(graph, initial, parameters);
    const auto solved = optimizer.optimize();
    auto& report = result.report;
    report.iterations = optimizer.iterations();
    report.initial_cost = graph.error(initial);
    report.final_cost = graph.error(solved);
    // Reaching the iteration ceiling is not evidence of convergence, even if
    // this problem's weighted cost happens to be numerically small.
    report.converged = report.iterations < options.max_iterations;
    if (!report.converged || !std::isfinite(report.initial_cost) || !std::isfinite(report.final_cost) ||
        report.final_cost > report.initial_cost + 1e-9) {
      result.code = "optimizer_quality_failed";
      result.message = "GTSAM fixed-gravity solve did not meet the convergence gate";
      return result;
    }
    result.keyframes = keyframes;
    for (std::size_t i = 0; i < keyframes.size(); ++i) {
      const auto state = i == 0 ? states[0] : solved.at<State>(i);
      if (!state.allFinite()) throw std::runtime_error("GTSAM returned a nonfinite state");
      const auto output = pose(state, references[i]);
      const auto q = output.rotation().toQuaternion();
      result.keyframes[i].pose = {output.x(), output.y(), output.z(), q.w(), q.x(), q.y(), q.z()};
    }
    result.ok = true;
    result.code = "optimized";
    result.message = "GTSAM optimized XYZ and yaw while preserving observed gravity";
  } catch (const std::exception& error) {
    result.code = "optimizer_failed";
    result.message = error.what();
  }
  return result;
}
}
