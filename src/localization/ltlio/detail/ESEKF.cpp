// SPDX-License-Identifier: GPL-2.0-or-later
// Numerical body from Elevator-LIO 1d79af77; original source creator: xiaofan.
#include "ESEKF.h"

#include "IkdNearestQuery.hpp"
#include "ElevatorProcess.h"
#include "Localizability.hpp"

#include <cstddef>
#include <limits>
namespace lingtu::ltlio::detail {

static Eigen::Vector3d SO3Log(const Eigen::Matrix3d&SO3 ){
    const Eigen::AngleAxisd rotation(SO3);
    return rotation.angle() * rotation.axis();
}

static Eigen::Matrix3d A_T(const Eigen::Vector3d& v) {
    const double theta_sq = v.squaredNorm();
    const double theta = std::sqrt(theta_sq);
    const Eigen::Matrix3d K = skew3d(v);

    if (theta < 1e-6) {
        return Eigen::Matrix3d::Identity() + 0.5 * K + (1.0/6.0) * K * K;
    }

    const Eigen::Matrix3d K2 = K * K;
    return Eigen::Matrix3d::Identity()
           + ((1.0 - std::cos(theta)) / theta_sq) * K
           + ((theta - std::sin(theta)) / (theta_sq * theta)) * K2;
}

namespace {
    constexpr int kLidarPoseDim = 6;
    static_assert(StateIndex::R == 0 && StateIndex::P == 3,
                  "Pose6 Woodbury update assumes R and P occupy indices 0..5");

    std::string normalizeLowerCopy(std::string value) {
        std::transform(value.begin(), value.end(), value.begin(),
                       [](unsigned char c) { return std::tolower(c); });
        return value;
    }

    bool usePose6LidarUpdate(const Context& ctx_) {
        const std::string mode = normalizeLowerCopy(ctx_.lidar_update_mode);
        return mode.empty() || mode == "pose6" || mode == "pose_6";
    }

    using FullStateVector = Eigen::Matrix<double, StateIndex::STATE_TOTAL, 1>;
    using FullStateMatrix = Eigen::Matrix<double, StateIndex::STATE_TOTAL, StateIndex::STATE_TOTAL>;
    using PoseGainMatrix = Eigen::Matrix<double, StateIndex::STATE_TOTAL, kLidarPoseDim>;

    void applyPoseIterationCorrection(const FullStateVector &dx,
                                      FullStateVector &dx_new,
                                      FullStateMatrix &P) {
        const Eigen::Matrix3d so3_correction = A_T(dx.segment<3>(StateIndex::R)).transpose();
        dx_new.segment<3>(StateIndex::R) = (so3_correction * dx_new.segment<3>(StateIndex::R)).eval();
        P.middleRows<3>(StateIndex::R) = (so3_correction * P.middleRows<3>(StateIndex::R)).eval();
        P.middleCols<3>(StateIndex::R) = (P.middleCols<3>(StateIndex::R) * so3_correction.transpose()).eval();
    }

    void applyPoseFinalCovarianceCorrection(const FullStateVector &dx,
                                            FullStateMatrix &L,
                                            FullStateMatrix &P_base,
                                            PoseGainMatrix &K_x) {
        const Eigen::Matrix3d so3_correction = A_T(dx.segment<3>(StateIndex::R)).transpose();
        L.middleRows<3>(StateIndex::R).noalias() = so3_correction * P_base.middleRows<3>(StateIndex::R);
        K_x.middleRows<3>(StateIndex::R) = (so3_correction * K_x.middleRows<3>(StateIndex::R)).eval();
        L.middleCols<3>(StateIndex::R) = (L.middleCols<3>(StateIndex::R) * so3_correction.transpose()).eval();
        P_base.middleCols<3>(StateIndex::R) = (P_base.middleCols<3>(StateIndex::R) * so3_correction.transpose()).eval();
    }

    bool poseConverged(const Context& ctx_, const FullStateVector &update_x) {
        const double rot_max = update_x.segment<3>(StateIndex::R).cwiseAbs().maxCoeff();
        const double pos_max = update_x.segment<3>(StateIndex::P).cwiseAbs().maxCoeff();
        return rot_max <= ctx_.lidar_ieskf_converge_rot_rad && pos_max <= ctx_.lidar_ieskf_converge_pos_m;
    }

    bool shouldRematchPose(const Context& ctx_, const FullStateVector &update_x, int iter_idx, int iter_num) {
        const double rot_max = update_x.segment<3>(StateIndex::R).cwiseAbs().maxCoeff();
        const double pos_max = update_x.segment<3>(StateIndex::P).cwiseAbs().maxCoeff();
        return (rot_max <= ctx_.lidar_ieskf_rematch_rot_rad && pos_max <= ctx_.lidar_ieskf_rematch_pos_m)
               || iter_idx == iter_num - 2;
    }

} // namespace

Eigen::Matrix3d Exp(const Eigen::Vector3d &ang_vel, double dt)
{
    double ang_vel_norm = ang_vel.norm();
    Eigen::Matrix3d Eye3 = Eigen::Matrix3d::Identity();

    if (ang_vel_norm < 0.0000001)
    {
        return Eye3;
    }
    Eigen::Vector3d r_axis = ang_vel / ang_vel_norm;
    Eigen::Matrix3d K;

    K << skew3d(r_axis);
    double r_ang = ang_vel_norm * dt;
    return Eye3 + std::sin(r_ang) * K + (1.0 - std::cos(r_ang)) * K * K;
}

EskfEstimator::EskfEstimator(Context& context) : ctx_(context) {
    state_.q = Eigen::Quaterniond(1, 0, 0, 0);
    state_.p = Eigen::Vector3d(0, 0, 0);
    state_.v = Eigen::Vector3d(0, 0, 0);
    state_.bw = Eigen::Vector3d(0, 0, 0);
    state_.ba = Eigen::Vector3d(0, 0, 0);
    state_.g = Eigen::Vector3d(0, 0, -G_m_s2);
    state_.P = FullStateMatrix::Identity();
    state_.P.block<3,3>(StateIndex::P, StateIndex::P) = Eigen::Matrix3d::Identity() * 0.01;
    state_.P.block<3,3>(StateIndex::V, StateIndex::V) = Eigen::Matrix3d::Identity() * 0.01;
    state_.time = 0.0;
}

EskfEstimator::~EskfEstimator() = default;

void EskfEstimator::UpdateByLidarIESKF(PointCloudXYZI &Dedistort_clouds_lidar) {
    last_geometry_ = {};
    last_iteration_count_ = 0;
    last_converged_ = false;
    last_update_accepted_ = false;
    last_point_match_count_ = last_plane_match_count_ = 0;
    last_rejection_reason_ = "no_effective_points";
    candidate_translation_ = candidate_rotation_ = candidate_velocity_delta_ = 0.0;
    const State prior = state_;
    State s_next = state_;

    const int iter_num = std::max(1, ctx_.lidar_ieskf_max_iterations);
    if (Dedistort_clouds_lidar.points.size() < 10) {
        return;
    }
    prepareFrameCache(Dedistort_clouds_lidar);

    Eigen::Matrix3d last_geometry_rotation = Eigen::Matrix3d::Identity();
    bool has_valid_geometry = false;

    if (usePose6LidarUpdate(ctx_)) {
        PoseGainMatrix final_K_x = PoseGainMatrix::Zero();
        FullStateMatrix final_iter_P = FullStateMatrix::Identity();
        FullStateVector final_update_x = FullStateVector::Zero();
        bool rematch_next_iter = false;
        int converge_count = 0;

        for (int i = 0; i < iter_num; ++i) {
            const FullStateVector error_s = getErrorState(s_next, state_);
            FullStateVector dx_new = error_s;
            FullStateMatrix P_iter = s_next.P;
            applyPoseIterationCorrection(error_s, dx_new, P_iter);

            const bool search_this_iter = (i == 0) || rematch_next_iter;
            last_iteration_count_ = i + 1;
            const int previous_points = last_point_match_count_;
            const int previous_planes = last_plane_match_count_;
            if (!calculatePose(s_next, Dedistort_clouds_lidar,
                               pose_residual_cache_, pose_jacobian_cache_, search_this_iter)) {
                if (ctx_.hybrid_enabled && i > 0 && linearization_all_coincident_) {
                    // The previous valid iterate reached its matched points.
                    // Retain that iterate's H/K/P; zero-length norms have no
                    // new direction and must not turn convergence into rollback.
                    last_converged_ = true;
                    last_point_match_count_ = previous_points;
                    last_plane_match_count_ = previous_planes;
                    vaild_points_num_ = previous_points + previous_planes;
                    break;
                }
                state_ = prior;
                return;
            }
            last_geometry_rotation = s_next.q.toRotationMatrix();
            has_valid_geometry = true;

            Eigen::Matrix<double, kLidarPoseDim, kLidarPoseDim> HTH =
                    Eigen::Matrix<double, kLidarPoseDim, kLidarPoseDim>::Zero();
            Eigen::Matrix<double, kLidarPoseDim, 1> Ht_h =
                    Eigen::Matrix<double, kLidarPoseDim, 1>::Zero();
            for (int r = 0; r < pose_jacobian_cache_.rows(); ++r) {
                const double w = effect_meas_inv_var_.size() == static_cast<size_t>(pose_jacobian_cache_.rows())
                                 ? effect_meas_inv_var_[static_cast<size_t>(r)] : 1.0;
                const Eigen::Matrix<double, 1, kLidarPoseDim> h_row = pose_jacobian_cache_.row(r);
                const double residual = -pose_residual_cache_(r);
                HTH.noalias() += w * (h_row.transpose() * h_row);
                Ht_h.noalias() += w * h_row.transpose() * residual;
            }

            // Exact 6x6 Woodbury reduction of (s * P_iter^{-1} + E * HTH * E^T)^{-1} * E:
            // P_post_6 = P_iter(:, 0:6) * (s * I_6 + HTH * P_iter(0:6, 0:6))^{-1}.
            const Eigen::Matrix<double, kLidarPoseDim, kLidarPoseDim> S =
                    ctx_.lidar_prior_scale * Eigen::Matrix<double, kLidarPoseDim, kLidarPoseDim>::Identity() +
                    HTH * P_iter.topLeftCorner<kLidarPoseDim, kLidarPoseDim>();
            const PoseGainMatrix P_post_6 =
                    S.transpose().partialPivLu().solve(P_iter.leftCols<kLidarPoseDim>().transpose()).transpose();
            const FullStateVector K_h = P_post_6 * Ht_h;
            const PoseGainMatrix K_x = P_post_6 * HTH;
            const FullStateVector update_x = K_h + K_x * dx_new.head<kLidarPoseDim>() - dx_new;

            const bool converge = poseConverged(ctx_, update_x);

            s_next.q = s_next.q.toRotationMatrix() * so3Exp(update_x.block<3,1>(StateIndex::R,0));
            s_next.q.normalize();
            s_next.p  = s_next.p  + update_x.block<3,1>(StateIndex::P,0);
            s_next.v  = s_next.v  + update_x.block<3,1>(StateIndex::V,0);
            s_next.bw = s_next.bw + update_x.block<3,1>(StateIndex::BW,0);
            s_next.ba = s_next.ba + update_x.block<3,1>(StateIndex::BA,0);
            s_next.z  = s_next.z  + update_x(StateIndex::Z,0);
            s_next.vz = s_next.vz + update_x(StateIndex::VZ,0);
            s_next.az = s_next.az + update_x(StateIndex::AZ,0);

            final_update_x = update_x;
            final_K_x = K_x;
            final_iter_P = P_iter;

            if (converge) {
                ++converge_count;
            } else {
                converge_count = 0;
            }
            last_converged_ = converge_count > 1;
            rematch_next_iter = converge || (converge_count == 0 && i == iter_num - 2);

            if (converge_count > 1 || i == iter_num - 1) {
                break;
            }
        }

        if (has_valid_geometry) {
            last_geometry_ = analyzeLocalizability(pose_jacobian_cache_, effect_meas_inv_var_,
                                                   last_geometry_rotation);
        }
        state_ = s_next;
        FullStateMatrix L = final_iter_P;
        FullStateMatrix P_base = final_iter_P;
        applyPoseFinalCovarianceCorrection(final_update_x, L, P_base, final_K_x);
        state_.P = L - final_K_x * P_base.topRows<kLidarPoseDim>();
        state_.P = 0.5 * (state_.P + state_.P.transpose());
        finishLidarUpdate(prior);
        return;
    }

    FullStateMatrix J_k_inv = FullStateMatrix::Identity();
    const FullStateMatrix identity = FullStateMatrix::Identity();
    FullStateMatrix final_P_k = s_next.P;
    bool kd_research_en = true;
    Eigen::Matrix<double, StateIndex::STATE_TOTAL, Eigen::Dynamic> K;
    Eigen::MatrixXd H_k;
    Eigen::MatrixXd Z_k;
    for (int i = 0; i < iter_num; ++i) {
        const FullStateVector error_s = getErrorState(s_next, state_);
        J_k_inv.setIdentity();
        J_k_inv.block<3,3>(StateIndex::R,StateIndex::R) = A_T(error_s.block<3,1>(StateIndex::R,0));
        const FullStateMatrix P_k = J_k_inv * s_next.P * J_k_inv.transpose();
        const FullStateMatrix P_k_inv = P_k.inverse();
        last_iteration_count_ = i + 1;
        const int previous_points = last_point_match_count_;
        const int previous_planes = last_plane_match_count_;
        if (!calculate(s_next, Dedistort_clouds_lidar, Z_k, H_k, kd_research_en)) {
            if (ctx_.hybrid_enabled && i > 0 && linearization_all_coincident_) {
                last_converged_ = true;
                last_point_match_count_ = previous_points;
                last_plane_match_count_ = previous_planes;
                vaild_points_num_ = previous_points + previous_planes;
                break;
            }
            state_ = prior;
            return;
        }
        last_geometry_rotation = s_next.q.toRotationMatrix();
        has_valid_geometry = true;
        final_P_k = P_k;
        Eigen::Matrix<double, StateIndex::STATE_TOTAL, Eigen::Dynamic> H_kt = H_k.transpose();
        for (int row = 0; row < H_k.rows(); ++row)
            H_kt.col(row) *= effect_meas_inv_var_[static_cast<std::size_t>(row)];
        K = (H_kt * H_k + P_k_inv * ctx_.lidar_prior_scale).inverse() * H_kt;
        const FullStateVector left = -1.0 * (K * Z_k);
        const FullStateVector right = -1.0 * ((identity - K * H_k) * (J_k_inv * error_s));
        const FullStateVector update_x = left + right;

        const bool converge = poseConverged(ctx_, update_x);
        last_converged_ = converge;
        kd_research_en = shouldRematchPose(ctx_, update_x, i, iter_num);

        s_next.q = s_next.q.toRotationMatrix() * so3Exp(update_x.block<3,1>(StateIndex::R,0));
        s_next.q.normalize();
        s_next.p  = s_next.p  + update_x.block<3,1>(StateIndex::P,0);
        s_next.v  = s_next.v  + update_x.block<3,1>(StateIndex::V,0);
        s_next.bw = s_next.bw + update_x.block<3,1>(StateIndex::BW,0);
        s_next.ba = s_next.ba + update_x.block<3,1>(StateIndex::BA,0);
        s_next.z  = s_next.z  + update_x(StateIndex::Z,0);
        s_next.vz = s_next.vz + update_x(StateIndex::VZ,0);
        s_next.az = s_next.az + update_x(StateIndex::AZ,0);
        if (converge) {
            break;
        }
    }
    if (has_valid_geometry) {
        const GeometryJacobian pose_jacobian = H_k.leftCols<kLidarPoseDim>();
        last_geometry_ = analyzeLocalizability(pose_jacobian, effect_meas_inv_var_,
                                               last_geometry_rotation);
    }
    state_ = s_next;
    state_.P = (identity - K * H_k) * final_P_k;
    finishLidarUpdate(prior);
}

void EskfEstimator::finishLidarUpdate(const State& prior) {
    const auto finite_state = [](const State& value) {
        return value.q.coeffs().allFinite() && value.p.allFinite() &&
            value.v.allFinite() && value.bw.allFinite() && value.ba.allFinite() &&
            value.g.allFinite() && value.P.allFinite() &&
            std::isfinite(value.z) && std::isfinite(value.vz) && std::isfinite(value.az);
    };
    if (!finite_state(state_)) {
        last_rejection_reason_ = "nonfinite_candidate";
    } else {
        Eigen::Vector3d position_delta = state_.p - prior.p;
        position_delta.z() += state_.z - prior.z;
        Eigen::Vector3d velocity_delta = state_.v - prior.v;
        velocity_delta.z() += state_.vz - prior.vz;
        candidate_translation_ = position_delta.norm();
        candidate_rotation_ = state_.q.angularDistance(prior.q);
        candidate_velocity_delta_ = velocity_delta.norm();
        if (ctx_.max_update_translation_m > 0.0 &&
            candidate_translation_ > ctx_.max_update_translation_m)
            last_rejection_reason_ = "update_translation_too_large";
        else if (ctx_.max_update_rotation_rad > 0.0 &&
                 candidate_rotation_ > ctx_.max_update_rotation_rad)
            last_rejection_reason_ = "update_rotation_too_large";
        else if (ctx_.max_update_velocity_delta_mps > 0.0 &&
                 candidate_velocity_delta_ > ctx_.max_update_velocity_delta_mps)
            last_rejection_reason_ = "update_velocity_delta_too_large";
        else {
            last_update_accepted_ = true;
            last_rejection_reason_ = "none";
        }
    }
    if (!last_update_accepted_) {
        state_ = prior;
    } else if (ctx_.hybrid_enabled) {
        // Last accepted prediction-to-posterior correction drives the next
        // scan's point-specific range/motion gate, as in GenZ-LIO.
        matching_deviation_rotation_ = (prior.q.conjugate() * state_.q).normalized();
        matching_deviation_translation_ = prior.q.conjugate() * (state_.p - prior.p);
    }
}

bool EskfEstimator::applyVelocityObservation(State& state, double sigma_v) const {
    if (state.in_elevator || !std::isfinite(sigma_v) || sigma_v <= 0.0) return false;
    State candidate = state;
    Eigen::Matrix<double, 3, StateIndex::STATE_TOTAL> H =
        Eigen::Matrix<double, 3, StateIndex::STATE_TOTAL>::Zero();
    H.block<3, 3>(0, StateIndex::V).setIdentity();
    const Eigen::Vector3d residual = -state.v;
    const Eigen::Matrix3d noise = Eigen::Matrix3d::Identity() * sigma_v * sigma_v;
    ekfUpdate<3>(candidate, H, residual, noise);
    if (!candidate.q.coeffs().allFinite() || !candidate.p.allFinite() ||
        !candidate.v.allFinite() || !candidate.bw.allFinite() ||
        !candidate.ba.allFinite() || !candidate.g.allFinite() ||
        !candidate.P.allFinite() || !std::isfinite(candidate.z) ||
        !std::isfinite(candidate.vz) || !std::isfinite(candidate.az)) return false;
    candidate.q.normalize();
    state = std::move(candidate);
    return true;
}

Eigen::Matrix<double,StateIndex::STATE_TOTAL,1> EskfEstimator::getErrorState(const State &s1, const  State &s2){
    Eigen::Matrix<double,StateIndex::STATE_TOTAL,1> es;
    es.setZero();
    es.segment<3>(StateIndex::R)  = SO3Log((s2.q.conjugate() * s1.q).toRotationMatrix()); // δθ
    es.segment<3>(StateIndex::P)  = s1.p  - s2.p;
    es.segment<3>(StateIndex::V)  = s1.v  - s2.v;
    es.segment<3>(StateIndex::BW) = s1.bw - s2.bw;
    es.segment<3>(StateIndex::BA) = s1.ba - s2.ba;
    es.segment<3>(StateIndex::G)  = s1.g  - s2.g;
    es(StateIndex::Z)  = s1.z  - s2.z;
    es(StateIndex::VZ) = s1.vz - s2.vz;
    es(StateIndex::AZ) = s1.az - s2.az;
    return es;
}

void EskfEstimator::prepareFrameCache(const PointCloudXYZI &clouds_lidar) {
    const size_t point_num = clouds_lidar.size();
    cached_point_num_ = point_num;
    point_lidar_vec_.resize(point_num);
    point_imu_vec_.resize(point_num);
    point_world_cache_.resize(point_num);
    norm_vector_.resize(point_num);
    is_effect_point_.resize(point_num, 0);
    Nearest_Points.resize(point_num);
    knn_distance_sq_.resize(point_num);
    const size_t knn_size = static_cast<size_t>(std::max(1, ctx_.ikdtree_match_knn));
    for (size_t i = 0; i < point_num; ++i) {
        knn_distance_sq_[i].assign(knn_size, 0.0f);
        const Eigen::Vector3d point_lidar = clouds_lidar.points[i].getVector3fMap().cast<double>();
        point_lidar_vec_[i] = point_lidar;
        point_imu_vec_[i] = ctx_.imu_R_lidar * point_lidar + ctx_.imu_t_lidar;
    }
}

void EskfEstimator::evaluatePointMatches(const State &state, const PointCloudXYZI &clouds_lidar, bool kd_research_en) {
    IkdNearestQuery map_query(ctx_);

    const size_t point_num = clouds_lidar.size();
    const std::ptrdiff_t point_count = static_cast<std::ptrdiff_t>(point_num);
    const int near_points_num = std::max(1, ctx_.ikdtree_match_knn);
    const Eigen::Matrix3d R_wb = state.q.toRotationMatrix();
    const Eigen::Matrix3d sensor_covariance = ctx_.lidar_prior_scale * Eigen::Matrix3d::Identity();
    linearization_all_coincident_ = false;
    // A zero-distance convergence claim needs every previously valid row from
    // this scan, rather than merely one coincident point among lost matches.
    const std::vector<int> previous_effective = ctx_.hybrid_enabled && last_iteration_count_ > 1
        ? effective_indices_ : std::vector<int>{};

#ifdef MP_EN
    #pragma omp parallel for schedule(guided, 16) num_threads(MP_PROC_NUM)
#endif
    for (std::ptrdiff_t i = 0; i < point_count; ++i) {
        point_world_cache_[i] = R_wb * point_imu_vec_[i] + state.p;
    }

    if (!kd_research_en) {
        // Keep correspondence identity until rematch, but linearize its residual
        // and physical variance at the current iterate (as with its Jacobian).
        for (const int index : effective_indices_) {
            auto& match = norm_vector_[static_cast<std::size_t>(index)];
            const auto& point = point_world_cache_[static_cast<std::size_t>(index)];
            if (match.point_match) {
                if (!linearizeHybridPoint(point, match.point_target, sensor_covariance,
                        match.discretization_variance, ctx_.hybrid_point_weight,
                        match.norm_vec, match.d, match.residual_variance)) {
                    is_effect_point_[static_cast<std::size_t>(index)] =
                        std::isfinite(match.d) && match.d <= 1e-9 ? 2 : 0;
                }
            } else {
                match.d = match.norm_vec.dot(point - match.plane.center);
                match.residual_variance = planeResidualVariance(match.plane, point, sensor_covariance);
            }
        }
        effective_indices_.erase(std::remove_if(effective_indices_.begin(), effective_indices_.end(),
            [&](int index) { return is_effect_point_[static_cast<std::size_t>(index)] != 1; }),
            effective_indices_.end());
        linearization_all_coincident_ = effective_indices_.empty() && !previous_effective.empty() &&
            std::all_of(previous_effective.begin(), previous_effective.end(),
                [&](int index) { return is_effect_point_[static_cast<std::size_t>(index)] == 2; });
        last_point_match_count_ = last_plane_match_count_ = 0;
        for (const auto index : effective_indices_) {
            if (norm_vector_[static_cast<std::size_t>(index)].point_match) ++last_point_match_count_;
            else ++last_plane_match_count_;
        }
        return;
    }

    std::fill(is_effect_point_.begin(), is_effect_point_.end(), static_cast<uint8_t>(0));
    effective_indices_.clear();
    PointVector queries(point_num);
    std::vector<std::uint8_t> eligible(point_num, 0);

    {
        KD_TREE<PointType>::SearchGuard search_guard(ctx_.ikdtree);
#ifdef MP_EN
        #pragma omp parallel for schedule(guided, 16) num_threads(MP_PROC_NUM)
#endif
        for (std::ptrdiff_t i = 0; i < point_count; ++i) {
            auto& point_world = queries[i];
            point_world = clouds_lidar.points[i];
            point_world.x = static_cast<float>(point_world_cache_[i].x());
            point_world.y = static_cast<float>(point_world_cache_[i].y());
            point_world.z = static_cast<float>(point_world_cache_[i].z());

            auto &points_near = Nearest_Points[i];
            auto &distance_sq = knn_distance_sq_[i];
            const bool enough_neighbors = map_query.searchKnnGuarded(
                point_world, near_points_num, points_near, distance_sq);
            // Immature cells may have fewer points than a plane needs; allow their
            // bounded candidates into hybrid search without changing plane-only intake.
            const bool hybrid_neighbors = ctx_.hybrid_enabled && !points_near.empty() &&
                !distance_sq.empty() && distance_sq.front() <= ctx_.ikdtree_neighbor_max_dist2;
            if (!hybrid_neighbors &&
                (!enough_neighbors || distance_sq[near_points_num - 1] > ctx_.ikdtree_neighbor_max_dist2)) {
                continue;
            }

            eligible[i] = 1;
        }
    }

    const auto plane_batch = ctx_.ikd_map->planeCandidatesBatch(
        queries, Nearest_Points, eligible, ctx_.ikdtree_plane_fit_rmse_threshold,
        ctx_.hybrid_enabled);

#ifdef MP_EN
    #pragma omp parallel for schedule(guided, 16) num_threads(MP_PROC_NUM)
#endif
    for (std::ptrdiff_t i = 0; i < point_count; ++i) {
        if (!eligible[i]) continue;
        const Eigen::Matrix3d pose_covariance = matchingPointPoseCovariance(point_imu_vec_[i], R_wb, state.P);
        double best_log_likelihood = -std::numeric_limits<double>::infinity();
        for (const std::size_t plane_index : plane_batch.candidate_indices[i]) {
            const auto& plane = plane_batch.planes[plane_index];
            const Eigen::Vector3d delta = point_world_cache_[i] - plane.center;
            const double pd = plane.normal.dot(delta);
            const double tangent_distance_sq = std::max(0.0, delta.squaredNorm() - pd * pd);
            // A finite-plane bound is valid for planes; point AABB/radius
            // bounds are deliberately used only for the fallback point search.
            if (ctx_.correspondence_pruning_enabled &&
                tangent_distance_sq > 9.0 * plane.radius * plane.radius) continue;
            const double residual_variance = planeResidualVariance(plane, point_world_cache_[i], sensor_covariance);
            // Query pose uncertainty belongs only in association, not in R.
            const double association_variance = residual_variance +
                (plane.normal.transpose() * pose_covariance * plane.normal).value();
            if (!std::isfinite(association_variance) || !(residual_variance > 0.0) ||
                !(association_variance > 0.0) || pd * pd >= 9.0 * association_variance ||
                tangent_distance_sq > 9.0 * plane.radius * plane.radius) continue;
            // Include the Gaussian normalization: choosing only d^2/S would
            // favor an arbitrarily uncertain plane over a precise nearby one.
            const double log_likelihood = -0.5 * (std::log(association_variance) +
                                                 pd * pd / association_variance);
            if (log_likelihood <= best_log_likelihood) continue;
            best_log_likelihood = log_likelihood;
            norm_vector_[i].norm_vec = plane.normal;
            norm_vector_[i].point_imu_xyz = point_imu_vec_[i];
            norm_vector_[i].d = pd;
            norm_vector_[i].plane = plane;
            norm_vector_[i].residual_variance = residual_variance;
            norm_vector_[i].point_match = false;
            is_effect_point_[i] = 1;
        }
        if (!is_effect_point_[i] && ctx_.hybrid_enabled) {
            const double gate = std::min(ctx_.ikdtree_neighbor_max_dist2,
                hybridPointGateSquared(point_lidar_vec_[i], matching_deviation_rotation_,
                    matching_deviation_translation_, ctx_.hybrid_point_initial_threshold_m));
            const auto match = findHybridPointMatch(point_world_cache_[i],
                plane_batch.point_buckets, plane_batch.point_bucket_indices[i], gate,
                ctx_.correspondence_pruning_enabled);
            if (!match.found) continue;
            auto& measurement = norm_vector_[i];
            measurement.discretization_variance = hybridDiscretizationVariance(
                plane_batch.candidate_roots[i], match.candidate_points);
            if (!linearizeHybridPoint(point_world_cache_[i], match.target, sensor_covariance,
                    measurement.discretization_variance, ctx_.hybrid_point_weight,
                    measurement.norm_vec, measurement.d, measurement.residual_variance)) {
                if (std::isfinite(measurement.d) && measurement.d <= 1e-9) is_effect_point_[i] = 2;
                continue;
            }
            measurement.point_match = true;
            measurement.point_target = match.target;
            measurement.point_imu_xyz = point_imu_vec_[i];
            is_effect_point_[i] = 1;
        }
    }

    effective_indices_.reserve(point_num);
    for (size_t i = 0; i < point_num; ++i) {
        if (is_effect_point_[i] == 1) {
            effective_indices_.push_back(static_cast<int>(i));
        }
    }
    linearization_all_coincident_ = effective_indices_.empty() && !previous_effective.empty() &&
        std::all_of(previous_effective.begin(), previous_effective.end(),
            [&](int index) { return is_effect_point_[static_cast<std::size_t>(index)] == 2; });
    last_point_match_count_ = last_plane_match_count_ = 0;
    for (const auto index : effective_indices_) {
        if (norm_vector_[static_cast<std::size_t>(index)].point_match) ++last_point_match_count_;
        else ++last_plane_match_count_;
    }
}

void EskfEstimator::packMeasurementMatrices(const State &state,
                                            Eigen::MatrixXd &Z, Eigen::MatrixXd &H) {
    const Eigen::Matrix3d R_wb = state.q.toRotationMatrix();
    const int valid_points_num = static_cast<int>(effective_indices_.size());

    H = Eigen::MatrixXd::Zero(valid_points_num, StateIndex::STATE_TOTAL);
    Z.resize(valid_points_num, 1);
    effect_meas_inv_var_.clear();
    effect_meas_inv_var_.reserve(static_cast<size_t>(valid_points_num));

    for (int effect_i = 0; effect_i < valid_points_num; ++effect_i) {
        const size_t vi = static_cast<size_t>(effective_indices_[static_cast<size_t>(effect_i)]);
        const Eigen::Vector3d dr = -norm_vector_[vi].norm_vec.transpose() * R_wb * skew3d(norm_vector_[vi].point_imu_xyz);
        H.block<1,3>(effect_i, 0) = dr.transpose();
        H.block<1,3>(effect_i, 3) = norm_vector_[vi].norm_vec.transpose();
        Z(effect_i, 0) = norm_vector_[vi].d;
        effect_meas_inv_var_.push_back(scaledPlaneInformation(ctx_.lidar_prior_scale,
                                                             norm_vector_[vi].residual_variance));
    }
}

void EskfEstimator::packPoseMeasurementMatrices(const State &state,
                                                Eigen::VectorXd &Z, PoseJacobianMatrix &H_pose) {
    const Eigen::Matrix3d R_wb = state.q.toRotationMatrix();
    const int valid_points_num = static_cast<int>(effective_indices_.size());

    H_pose.resize(valid_points_num, kLidarPoseDim);
    Z.resize(valid_points_num);
    effect_meas_inv_var_.clear();
    effect_meas_inv_var_.reserve(static_cast<size_t>(valid_points_num));

    for (int effect_i = 0; effect_i < valid_points_num; ++effect_i) {
        const size_t vi = static_cast<size_t>(effective_indices_[static_cast<size_t>(effect_i)]);
        const Eigen::Vector3d dr = -norm_vector_[vi].norm_vec.transpose() * R_wb * skew3d(norm_vector_[vi].point_imu_xyz);
        H_pose.block<1,3>(effect_i, 0) = dr.transpose();
        H_pose.block<1,3>(effect_i, 3) = norm_vector_[vi].norm_vec.transpose();
        Z(effect_i) = norm_vector_[vi].d;
        effect_meas_inv_var_.push_back(scaledPlaneInformation(ctx_.lidar_prior_scale,
                                                             norm_vector_[vi].residual_variance));
    }
}

std::vector<Eigen::Matrix3d> EskfEstimator::mapPointCovariances(const PointCloudXYZI& points_lidar) const {
    std::vector<Eigen::Matrix3d> covariances;
    covariances.reserve(points_lidar.size());
    const Eigen::Matrix3d rotation = state_.q.toRotationMatrix();
    const Eigen::Matrix3d sensor_covariance = ctx_.lidar_prior_scale * Eigen::Matrix3d::Identity();
    for (const auto& point : points_lidar) {
        const Eigen::Vector3d lidar_point(point.x, point.y, point.z);
        const Eigen::Vector3d imu_point = ctx_.imu_R_lidar * lidar_point + ctx_.imu_t_lidar;
        const Eigen::Matrix3d covariance =
            sensor_covariance + matchingPointPoseCovariance(imu_point, rotation, state_.P);
        covariances.push_back(0.5 * (covariance + covariance.transpose()));
    }
    return covariances;
}

PointCloudXYZIPtr EskfEstimator::transLidar2World(const PointCloudXYZI &points_lidar) {
    const Eigen::Matrix3d R_wb = state_.q.toRotationMatrix();
    const Eigen::Matrix3d R_wl = R_wb * ctx_.imu_R_lidar;
    const Eigen::Vector3d t_wl = R_wb * ctx_.imu_t_lidar + state_.p;
    PointCloudXYZIPtr points_world(new PointCloudXYZI);
    points_world->points.resize(points_lidar.size());
    for (size_t i = 0; i < points_lidar.size(); ++i) {
        const auto &pt = points_lidar.points[i];
        const Eigen::Vector3d pw = R_wl * Eigen::Vector3d(pt.x, pt.y, pt.z) + t_wl;
        auto &out_pt = points_world->points[i];
        out_pt.x = static_cast<float>(pw.x());
        out_pt.y = static_cast<float>(pw.y());
        out_pt.z = static_cast<float>(pw.z());
        out_pt.curvature = pt.curvature;
        out_pt.intensity = pt.intensity;
    }
    points_world->width = static_cast<uint32_t>(points_world->points.size());
    points_world->height = 1;
    points_world->is_dense = true;
    return points_world;
}

bool EskfEstimator::calculate(const State& state, const PointCloudXYZI& clouds_lidar,
                              Eigen::MatrixXd& Z, Eigen::MatrixXd& H, bool kd_research_en) {
    if (cached_point_num_ != clouds_lidar.size()) {
        prepareFrameCache(clouds_lidar);
    }
    evaluatePointMatches(state, clouds_lidar, kd_research_en);

    vaild_points_num_ = static_cast<int>(effective_indices_.size());
    if (vaild_points_num_ < 1) {
        last_geometry_ = {};
        return false;
    }

    packMeasurementMatrices(state, Z, H);
    return true;
}

bool EskfEstimator::calculatePose(const State& state, const PointCloudXYZI& clouds_lidar,
                                  Eigen::VectorXd& Z, PoseJacobianMatrix& H_pose, bool kd_research_en) {
    if (cached_point_num_ != clouds_lidar.size()) {
        prepareFrameCache(clouds_lidar);
    }
    evaluatePointMatches(state, clouds_lidar, kd_research_en);

    vaild_points_num_ = static_cast<int>(effective_indices_.size());
    if (vaild_points_num_ < 1) {
        last_geometry_ = {};
        return false;
    }

    packPoseMeasurementMatrices(state, Z, H_pose);
    return true;
}

const State& EskfEstimator::get_cur_state() const {
    return state_;
}
void EskfEstimator::set_cur_state(const State& state_now) {
    state_ = state_now;
}

} // namespace lingtu::ltlio::detail
