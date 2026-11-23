#pragma once

#include "Context.h"
namespace lingtu::ltlio::detail {
/*
 * Copyright (c) 2026 xiaofan
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Error-state Kalman filter estimator interface.
 */


#define G_m_s2 (9.80665)
 

Eigen::Matrix3d Exp(const Eigen::Vector3d &ang_vel, double dt);

struct NormVec {
    Eigen::Vector3d norm_vec;
    Eigen::Vector3d point_imu_xyz;
    double d = 0.0;
    ProbabilityPlane plane;
    double residual_variance = 0.0;
    bool point_match = false;
    HybridMapPoint point_target;
    double discretization_variance = 0.0;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

class EskfEstimator {
public:
    using PoseJacobianMatrix = Eigen::Matrix<double, Eigen::Dynamic, 6, Eigen::RowMajor>;

    explicit EskfEstimator(Context& context);
    ~EskfEstimator();
    void UpdateByLidarIESKF(PointCloudXYZI &Dedistort_clouds_lidar);

    const State& get_cur_state() const;
    int validPointCount() const { return vaild_points_num_; }
    int lastPointMatchCount() const { return last_point_match_count_; }
    int lastPlaneMatchCount() const { return last_plane_match_count_; }
    int lastIterationCount() const { return last_iteration_count_; }
    // True only when the configured iteration stopping criterion was met.
    bool lastConverged() const { return last_converged_; }
    bool lastUpdateAccepted() const { return last_update_accepted_; }
    const std::string& lastRejectionReason() const { return last_rejection_reason_; }
    double candidateTranslation() const { return candidate_translation_; }
    double candidateRotation() const { return candidate_rotation_; }
    double candidateVelocityDelta() const { return candidate_velocity_delta_; }
    const GeometryDiagnostics& lastGeometry() const { return last_geometry_; }
    bool applyVelocityObservation(State& state, double sigma_v) const;
    void set_cur_state(const State& state_now);
    static Eigen::Matrix<double,StateIndex::STATE_TOTAL,1> getErrorState(const State &s1, const State &s2);

    PointCloudXYZIPtr transLidar2World(const PointCloudXYZI &points_lidar);
    std::vector<Eigen::Matrix3d> mapPointCovariances(const PointCloudXYZI& points_lidar) const;
    std::vector<PointVector> Nearest_Points;

private:
    Context& ctx_;
    void finishLidarUpdate(const State& prior);
    bool calculate(const State& state, const PointCloudXYZI& clouds_lidar,
                   Eigen::MatrixXd& Z, Eigen::MatrixXd& H, bool kd_research_en);
    bool calculatePose(const State& state, const PointCloudXYZI& clouds_lidar,
                       Eigen::VectorXd& Z, PoseJacobianMatrix& H_pose, bool kd_research_en);
    void prepareFrameCache(const PointCloudXYZI& clouds_lidar);
    void evaluatePointMatches(const State& state, const PointCloudXYZI& clouds_lidar, bool kd_research_en);
    void packMeasurementMatrices(const State& state, Eigen::MatrixXd& Z, Eigen::MatrixXd& H);
    void packPoseMeasurementMatrices(const State& state, Eigen::VectorXd& Z, PoseJacobianMatrix& H_pose);
    State state_;

    int vaild_points_num_ = 0;
    int last_iteration_count_ = 0;
    bool last_converged_ = false;
    bool last_update_accepted_ = false;
    int last_point_match_count_ = 0;
    int last_plane_match_count_ = 0;
    bool linearization_all_coincident_ = false;
    Eigen::Quaterniond matching_deviation_rotation_ = Eigen::Quaterniond::Identity();
    Eigen::Vector3d matching_deviation_translation_ = Eigen::Vector3d::Zero();
    std::string last_rejection_reason_ = "none";
    double candidate_translation_ = 0.0;
    double candidate_rotation_ = 0.0;
    double candidate_velocity_delta_ = 0.0;
    GeometryDiagnostics last_geometry_;
    std::vector<double> effect_meas_inv_var_;
    size_t cached_point_num_ = 0;
    std::vector<Eigen::Vector3d> point_lidar_vec_;
    std::vector<Eigen::Vector3d> point_imu_vec_;
    std::vector<Eigen::Vector3d> point_world_cache_;
    std::vector<NormVec, Eigen::aligned_allocator<NormVec>> norm_vector_;
    std::vector<uint8_t> is_effect_point_;
    std::vector<int> effective_indices_;
    std::vector<std::vector<float>> knn_distance_sq_;
    PoseJacobianMatrix pose_jacobian_cache_;
    Eigen::VectorXd pose_residual_cache_;
};


} // namespace lingtu::ltlio::detail
