// SPDX-License-Identifier: GPL-2.0-or-later
// Plane-parameter Jacobians adapted from GenZ-LIO / VoxelMap (GPL v2),
// cocel-postech/genz-lio bf444f7a747ed3da8548b56b49c14f207e8d49bb,
// core/VoxelMap.hpp::initPlane and core/HybridMetricUpdate.cpp::fillPlaneRows.
#pragma once

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace lingtu::ltlio::detail {

struct ProbabilityPlane {
    Eigen::Vector3d normal = Eigen::Vector3d::Zero();
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    // Joint covariance of [unit normal, center], including their cross terms.
    Eigen::Matrix<double, 6, 6> covariance = Eigen::Matrix<double, 6, 6>::Zero();
    double radius = 0.0;
    std::size_t support_points = 0;
};

inline Eigen::Matrix3d probabilitySkew(const Eigen::Vector3d& point) {
    Eigen::Matrix3d result;
    result << 0.0, -point.z(), point.y(), point.z(), 0.0, -point.x(),
              -point.y(), point.x(), 0.0;
    return result;
}

inline Eigen::Matrix3d matchingPointPoseCovariance(
        const Eigen::Vector3d& point_imu, const Eigen::Matrix3d& rotation,
        const Eigen::Ref<const Eigen::MatrixXd>& state_covariance) {
    Eigen::Matrix<double, 3, 6> jacobian;
    jacobian.leftCols<3>() = -rotation * probabilitySkew(point_imu);
    jacobian.rightCols<3>().setIdentity();
    // State indices [R,P] are 0..5. The active elevator transport height is
    // absent: the matching coordinates are R*p_imu + state.p until mode exit.
    // Retain rotation/translation cross covariance, not only diagonal blocks.
    return jacobian * state_covariance.topLeftCorner<6, 6>() * jacobian.transpose();
}

inline bool fitProbabilityPlane(const std::vector<Eigen::Vector3d>& points,
        const std::vector<Eigen::Matrix3d>& point_covariances,
        double max_rmse, ProbabilityPlane& plane) {
    if (points.size() < 4 || points.size() != point_covariances.size()) return false;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver;
    Eigen::Vector3d center;
    int skip_index = -1;
    int count = static_cast<int>(points.size());
    const auto fit = [&]() {
        center.setZero();
        for (int i = 0; i < static_cast<int>(points.size()); ++i)
            if (i != skip_index) center += points[i];
        center /= count;
        Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
        for (int i = 0; i < static_cast<int>(points.size()); ++i) {
            if (i == skip_index) continue;
            const Eigen::Vector3d delta = points[i] - center;
            scatter.noalias() += delta * delta.transpose();
        }
        solver.compute(scatter / count);
        return solver.info() == Eigen::Success && solver.eigenvalues().allFinite();
    };
    if (!fit()) return false;
    // Preserve LTLIO's thickness threshold and one-outlier fit policy.
    if (std::sqrt(std::max(0.0, solver.eigenvalues()[0])) > max_rmse) {
        if (count <= 4) return false;
        double largest_distance = -1.0;
        for (int i = 0; i < count; ++i) {
            const double distance = std::pow(solver.eigenvectors().col(0).dot(points[i] - center), 2);
            if (distance > largest_distance) { largest_distance = distance; skip_index = i; }
        }
        --count;
        if (!fit()) return false;
        if (std::sqrt(std::max(0.0, solver.eigenvalues()[0])) > max_rmse) return false;
    }
    const Eigen::Vector3d eigenvalues = solver.eigenvalues();
    const Eigen::Matrix3d eigenvectors = solver.eigenvectors();
    const double gap_tolerance = 64.0 * std::numeric_limits<double>::epsilon() *
        std::max(0.0, eigenvalues[2]);
    if (eigenvalues[1] - std::max(0.0, eigenvalues[0]) <= gap_tolerance ||
        eigenvalues[1] < 2.0 * eigenvalues[0]) return false;
    const double sign = eigenvectors.col(0).dot(center) > 0.0 ? -1.0 : 1.0;
    plane.normal = sign * eigenvectors.col(0);
    plane.center = center;
    plane.support_points = static_cast<std::size_t>(count);
    plane.radius = std::sqrt(std::max(0.0, eigenvalues[2]));
    // Exploit rank-2 normal Jacobian J_n = u1 * r1 + u2 * r2 and J_c = (1/N) * I_3
    // to accumulate scalar/row terms in the eigenbasis instead of 6x3 * 3x3 * 3x6 per point.
    const Eigen::Vector3d u0 = eigenvectors.col(0);
    const Eigen::Vector3d u1 = eigenvectors.col(1);
    const Eigen::Vector3d u2 = eigenvectors.col(2);
    const double inv_n = 1.0 / static_cast<double>(count);
    const double c1 = sign * inv_n / (eigenvalues[0] - eigenvalues[1]);
    const double c2 = sign * inv_n / (eigenvalues[0] - eigenvalues[2]);
    double cov_nn_11 = 0.0;
    double cov_nn_22 = 0.0;
    double cov_nn_12 = 0.0;
    double cov_nn_21 = 0.0;
    Eigen::RowVector3d cov_nc_1 = Eigen::RowVector3d::Zero();
    Eigen::RowVector3d cov_nc_2 = Eigen::RowVector3d::Zero();
    Eigen::Matrix3d cov_cc = Eigen::Matrix3d::Zero();
    for (int i = 0; i < static_cast<int>(points.size()); ++i) {
        if (i == skip_index) continue;
        const Eigen::Vector3d delta = points[i] - center;
        const double d0 = u0.dot(delta);
        const double d1 = u1.dot(delta);
        const double d2 = u2.dot(delta);
        const Eigen::RowVector3d r1 = c1 * (d1 * u0.transpose() + d0 * u1.transpose());
        const Eigen::RowVector3d r2 = c2 * (d2 * u0.transpose() + d0 * u2.transpose());
        const Eigen::Matrix3d& cov = point_covariances[i];
        const Eigen::RowVector3d r1_cov = r1 * cov;
        const Eigen::RowVector3d r2_cov = r2 * cov;
        cov_nn_11 += r1_cov.dot(r1);
        cov_nn_22 += r2_cov.dot(r2);
        cov_nn_12 += r1_cov.dot(r2);
        cov_nn_21 += r2_cov.dot(r1);
        cov_nc_1.noalias() += r1_cov;
        cov_nc_2.noalias() += r2_cov;
        cov_cc.noalias() += cov;
    }
    plane.covariance.topLeftCorner<3, 3>() =
        cov_nn_11 * (u1 * u1.transpose()) +
        cov_nn_12 * (u1 * u2.transpose()) +
        cov_nn_21 * (u2 * u1.transpose()) +
        cov_nn_22 * (u2 * u2.transpose());
    const Eigen::Matrix3d cov_nc = inv_n * (u1 * cov_nc_1 + u2 * cov_nc_2);
    plane.covariance.topRightCorner<3, 3>() = cov_nc;
    plane.covariance.bottomLeftCorner<3, 3>() = cov_nc.transpose();
    plane.covariance.bottomRightCorner<3, 3>() = (inv_n * inv_n) * cov_cc;
    return plane.covariance.allFinite();
}

inline double planeResidualVariance(const ProbabilityPlane& plane,
        const Eigen::Vector3d& point_world, const Eigen::Matrix3d& measurement_covariance) {
    Eigen::Matrix<double, 1, 6> jacobian;
    jacobian.leftCols<3>() = (point_world - plane.center).transpose();
    jacobian.rightCols<3>() = -plane.normal.transpose();
    return (jacobian * plane.covariance * jacobian.transpose()).value() +
        (plane.normal.transpose() * measurement_covariance * plane.normal).value();
}

inline double scaledPlaneInformation(double prior_scale, double residual_variance) {
    if (!(residual_variance > 0.0) || !std::isfinite(residual_variance)) return 0.0;
    // Author physical precision bounds. LTLIO solver information is w/s;
    // multiply by s here so it sees 1/R exactly once.
    return prior_scale * std::clamp(1.0 / residual_variance, 1e-5, 1e5);
}

}  // namespace lingtu::ltlio::detail
