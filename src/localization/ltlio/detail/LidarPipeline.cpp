#include "LidarPipeline.h"
#include "IMUProcess.h"
#include "ESEKF.h"
#include "ElevatorSelfExit.h"
#include "IkdMap.hpp"

#include <cstdint>
#include <unordered_map>

namespace lingtu::ltlio::detail {
/*
 * Copyright (c) 2026 xiaofan
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * LiDAR processing pipeline implementation.
 * Extracted from timer_500HZ_callback in main.cpp.
 */

namespace {

struct VoxelKey {
    std::int64_t x;
    std::int64_t y;
    std::int64_t z;
    bool operator==(const VoxelKey& other) const noexcept {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct VoxelKeyHash {
    std::size_t operator()(const VoxelKey& k) const noexcept {
        const std::uint64_t ux = static_cast<std::uint64_t>(k.x);
        const std::uint64_t uy = static_cast<std::uint64_t>(k.y);
        const std::uint64_t uz = static_cast<std::uint64_t>(k.z);
        return static_cast<std::size_t>(
            ux * 73856093ULL ^ uy * 19349663ULL ^ uz * 83492791ULL);
    }
};

struct VoxelAccum {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double intensity = 0.0;
    double normal_x = 0.0;
    double normal_y = 0.0;
    double normal_z = 0.0;
    double curvature = 0.0;
    std::uint32_t count = 0;
};

} // namespace

LidarPipeline::LidarPipeline(Context& context,
                               std::shared_ptr<EskfEstimator> estimator,
                               IMUProcess& imu_process,
                               ElevatorSelfExit& elevator_self_exit,
                               std::shared_ptr<IkdMap<PointType>> owned_map)
    : ctx_(context)
    , estimator_(std::move(estimator))
    , imu_process_(imu_process)
    , elevator_self_exit_(elevator_self_exit)
    , ikd_map_(std::move(owned_map))
    , cloud_init_accum_lidar_(new PointCloudXYZI)
    , cloud_init_lidar_(new PointCloudXYZI)
    , cloud_init_world_(new PointCloudXYZI)
    , downsampled_cloud_(new PointCloudXYZI)
    , mapping_cloud_(new PointCloudXYZI)
    , scale_voxelizer_(context.filter_size)
{
}

void LidarPipeline::initAdaptiveVoxel() {
    if (ctx_.scale_aware_sampling_enabled) {
        current_voxel_ = scale_voxelizer_.leafSize();
        return;
    }
    if (!ctx_.downsample_adaptive_enabled) {
        current_voxel_ = ctx_.filter_size;
        return;
    }
    AdaptiveVoxelPController::Config cfg;
    cfg.target_points = ctx_.downsample_target_points;
    cfg.alpha = ctx_.downsample_alpha;
    cfg.min_voxel = ctx_.downsample_min_voxel;
    cfg.max_voxel = ctx_.downsample_max_voxel;
    voxel_ctrl_.setConfig(cfg);
    if (!voxel_ctrl_initialized_) {
        voxel_ctrl_.setVoxel(ctx_.filter_size);
        current_voxel_ = voxel_ctrl_.voxel();
        voxel_ctrl_initialized_ = true;
    }
}

void LidarPipeline::updateAdaptiveConfig(double end_time) {
    if (ctx_.scale_aware_sampling_enabled) return;
    if (!ctx_.downsample_adaptive_enabled) return;

    double lidar_dt = 0.0;
    if (last_lidar_stamp_for_adaptive_ > 0.0 && end_time > last_lidar_stamp_for_adaptive_) {
        lidar_dt = end_time - last_lidar_stamp_for_adaptive_;
        if (adaptive_dt_warmed_up_ && smoothed_lidar_dt_for_adaptive_ > 1e-4) {
            lidar_dt = std::clamp(lidar_dt,
                                  smoothed_lidar_dt_for_adaptive_ * 0.25,
                                  smoothed_lidar_dt_for_adaptive_ * 4.0);
        }
    }
    if (lidar_dt <= 1e-4) {
        lidar_dt = smoothed_lidar_dt_for_adaptive_ > 1e-4 ? smoothed_lidar_dt_for_adaptive_ : 0.1;
    }
    if (smoothed_lidar_dt_for_adaptive_ <= 1e-4) {
        smoothed_lidar_dt_for_adaptive_ = lidar_dt;
    } else {
        constexpr double kAdaptiveDtEma = 0.2;
        smoothed_lidar_dt_for_adaptive_ =
            (1.0 - kAdaptiveDtEma) * smoothed_lidar_dt_for_adaptive_ + kAdaptiveDtEma * lidar_dt;
    }
    adaptive_dt_warmed_up_ = adaptive_dt_warmed_up_ || (last_lidar_stamp_for_adaptive_ > 0.0);
    last_lidar_stamp_for_adaptive_ = end_time;

    current_target_points_per_frame_ =
        std::max(1.0, ctx_.downsample_target_points * smoothed_lidar_dt_for_adaptive_);
    AdaptiveVoxelPController::Config cfg = voxel_ctrl_.config();
    cfg.target_points = current_target_points_per_frame_;
    voxel_ctrl_.setConfig(cfg);
}

void LidarPipeline::applyVoxelFilter(const PointCloudXYZI::Ptr& in,
                                      PointCloudXYZI::Ptr& out,
                                      double blind_dist) {
    if (!in || in->empty()) {
        out->clear();
        return;
    }
    const double blind_sq = blind_dist * blind_dist;
    const auto header = in->header;
    if (!(current_voxel_ > 0.0) || !std::isfinite(current_voxel_)) {
        PointCloudXYZI filtered;
        filtered.points.reserve(in->points.size());
        for (const auto& pt : in->points) {
            const double r2 = static_cast<double>(pt.x) * pt.x +
                              static_cast<double>(pt.y) * pt.y +
                              static_cast<double>(pt.z) * pt.z;
            if (!std::isfinite(r2) || r2 < blind_sq) continue;
            filtered.points.push_back(pt);
        }
        out->points = std::move(filtered.points);
        out->header = header;
        out->width = static_cast<uint32_t>(out->points.size());
        out->height = 1;
        out->is_dense = true;
        return;
    }

    // Single-pass O(N) voxel centroid filter; first-seen accumulation order
    // keeps output deterministic regardless of hash-table bucket order.
    const double inv_leaf = 1.0 / current_voxel_;
    const std::size_t reserve_hint = std::min<std::size_t>(in->points.size(), 8192);
    std::unordered_map<VoxelKey, std::size_t, VoxelKeyHash> voxel_index;
    voxel_index.reserve(reserve_hint);
    std::vector<VoxelAccum> accums;
    accums.reserve(reserve_hint);

    for (const auto& pt : in->points) {
        const double x = static_cast<double>(pt.x);
        const double y = static_cast<double>(pt.y);
        const double z = static_cast<double>(pt.z);
        const double r2 = x * x + y * y + z * z;
        if (!std::isfinite(r2) || r2 < blind_sq) continue;

        const VoxelKey key{
            static_cast<std::int64_t>(std::floor(x * inv_leaf)),
            static_cast<std::int64_t>(std::floor(y * inv_leaf)),
            static_cast<std::int64_t>(std::floor(z * inv_leaf))
        };
        auto [it, inserted] = voxel_index.emplace(key, accums.size());
        if (inserted) {
            accums.push_back(VoxelAccum{});
        }
        auto& acc = accums[it->second];
        acc.x += x;
        acc.y += y;
        acc.z += z;
        acc.intensity += static_cast<double>(pt.intensity);
        acc.normal_x += static_cast<double>(pt.normal_x);
        acc.normal_y += static_cast<double>(pt.normal_y);
        acc.normal_z += static_cast<double>(pt.normal_z);
        acc.curvature += static_cast<double>(pt.curvature);
        ++acc.count;
    }

    out->points.resize(accums.size());
    for (std::size_t i = 0; i < accums.size(); ++i) {
        const auto& acc = accums[i];
        const double inv_count = 1.0 / static_cast<double>(acc.count);
        auto& dst = out->points[i];
        dst.x = static_cast<float>(acc.x * inv_count);
        dst.y = static_cast<float>(acc.y * inv_count);
        dst.z = static_cast<float>(acc.z * inv_count);
        dst.intensity = static_cast<float>(acc.intensity * inv_count);
        dst.normal_x = static_cast<float>(acc.normal_x * inv_count);
        dst.normal_y = static_cast<float>(acc.normal_y * inv_count);
        dst.normal_z = static_cast<float>(acc.normal_z * inv_count);
        dst.curvature = static_cast<float>(acc.curvature * inv_count);
    }
    out->header = header;
    out->width = static_cast<uint32_t>(out->points.size());
    out->height = 1;
    out->is_dense = true;
}

bool LidarPipeline::dequeueFrame(FrameData& out) {
    if (ctx_.frames.empty()) return false;
    const auto& frame = ctx_.frames.front();
    out.raw_cloud = frame.cloud;
    out.base_time = frame.base_time;
    out.end_time = frame.end_time;
    return true;
}

bool LidarPipeline::handleFirstLidarInit(const FrameData& frame) {
    if (!first_lidar_) return false;

    cloud_init_accum_lidar_->points.insert(
        cloud_init_accum_lidar_->points.end(),
        frame.raw_cloud->points.begin(), frame.raw_cloud->points.end());
    cloud_init_accum_lidar_->width = static_cast<uint32_t>(cloud_init_accum_lidar_->points.size());
    cloud_init_accum_lidar_->height = 1;
    cloud_init_accum_lidar_->is_dense = false;
    init_lidar_accum_count_++;

    if (init_lidar_accum_count_ < kInitLidarAccumFrames) {
        ctx_.frames.pop_front();
        return true; // still accumulating
    }

    if (ctx_.scale_aware_sampling_enabled) {
        auto sampled = scale_voxelizer_.process(*cloud_init_accum_lidar_, frame.end_time, ctx_.blind);
        *cloud_init_lidar_ = std::move(sampled.mapping);
    } else {
        applyVoxelFilter(cloud_init_accum_lidar_, cloud_init_lidar_, ctx_.blind);
    }
    cloud_init_world_ = estimator_->transLidar2World(*cloud_init_lidar_);
    ikd_map_->add(cloud_init_world_, estimator_->mapPointCovariances(*cloud_init_lidar_));

    first_lidar_ = false;
    init_lidar_accum_count_ = 0;
    cloud_init_accum_lidar_->clear();
    ctx_.frames.pop_front();
    return true; // handled
}

void LidarPipeline::resolveFrameState(const FrameData& frame, State& out_state, bool& out_in_elevator) {
    imu_process_.get_state_at_t(out_state, frame.end_time);
    imu_process_.elev_process.processDoorDetector(
        *frame.raw_cloud, frame.end_time, out_state,
        true);
    out_in_elevator = out_state.in_elevator;
}

bool LidarPipeline::undistortFrame(const FrameData& frame, State& lidar_end_state,
                                    PointCloudXYZI::Ptr& out_cloud) {
    if (out_cloud != frame.raw_cloud) {
        *out_cloud = *frame.raw_cloud;
    }
    if (exit_from_elevator_) return true;

    std::vector<Pose> imu_pose_vec;
    imu_process_.get_imu_pose_from_t1_to_t2(imu_pose_vec, frame.base_time, frame.end_time);
    if (imu_pose_vec.empty()) return false;

    const Eigen::Matrix3d R_l_i = ctx_.imu_R_lidar.transpose();
    const Eigen::Matrix3d R_le_w = R_l_i * lidar_end_state.q.inverse().toRotationMatrix();
    const Eigen::Vector3d t_le_w = -R_le_w * lidar_end_state.p - R_l_i * ctx_.imu_t_lidar;

    auto it_pcl = out_cloud->points.begin();
    for (auto it_pose = imu_pose_vec.begin(); it_pose + 1 != imu_pose_vec.end(); ++it_pose) {
        const Pose& head = *it_pose;
        const Pose& tail = *(it_pose + 1);
        const Eigen::Matrix3d R_le_imu = R_le_w * head.q.toRotationMatrix();
        const Eigen::Vector3d pos_le = R_le_w * head.p + t_le_w;
        const Eigen::Vector3d vel_le = R_le_w * head.v;
        const Eigen::Vector3d half_acc_le = 0.5 * (R_le_w * tail.acc);
        const double gyr_norm = tail.gyr.norm();
        const bool has_rot = gyr_norm >= 1e-7;
        const Eigen::Vector3d r_axis =
            has_rot ? Eigen::Vector3d(tail.gyr / gyr_norm) : Eigen::Vector3d(0.0, 0.0, 0.0);

        for (; it_pcl != out_cloud->points.end(); ++it_pcl) {
            const double point_time = it_pcl->curvature / 1000.0;
            if (point_time > tail.offset_time + 1e-6) break;
            const double dt = point_time - head.offset_time;
            const Eigen::Vector3d P_L(it_pcl->x, it_pcl->y, it_pcl->z);
            const Eigen::Vector3d P_I = ctx_.imu_R_lidar * P_L + ctx_.imu_t_lidar;
            Eigen::Vector3d P_rot = P_I;
            if (has_rot) {
                const double r_ang = gyr_norm * dt;
                const Eigen::Vector3d c1 = r_axis.cross(P_I);
                const Eigen::Vector3d c2 = r_axis.cross(c1);
                P_rot += std::sin(r_ang) * c1 + (1.0 - std::cos(r_ang)) * c2;
            }
            const Eigen::Vector3d P_LE =
                R_le_imu * P_rot + pos_le + dt * (vel_le + dt * half_acc_le);
            it_pcl->x = static_cast<float>(P_LE.x());
            it_pcl->y = static_cast<float>(P_LE.y());
            it_pcl->z = static_cast<float>(P_LE.z());
        }
        if (it_pcl == out_cloud->points.end()) break;
    }
    return true;
}

void LidarPipeline::downsampleFrame(PointCloudXYZI::Ptr& cloud, double scan_end_time) {
    if (ctx_.scale_aware_sampling_enabled) {
        if (cloud->size() > 10) {
            auto sampled = scale_voxelizer_.process(*cloud, scan_end_time, ctx_.blind);
            *mapping_cloud_ = std::move(sampled.mapping);
            *downsampled_cloud_ = std::move(sampled.estimation);
            current_voxel_ = sampled.leaf_size;
            last_mapping_points_ = mapping_cloud_->size();
            last_sampling_leaf_size_ = sampled.leaf_size;
            last_scale_indicator_ = sampled.scale_indicator;
        } else {
            mapping_cloud_->clear();
            downsampled_cloud_->clear();
        }
        return;
    }
    last_sampling_leaf_size_ = current_voxel_;
    if (cloud->points.size() > 10)
        applyVoxelFilter(cloud, downsampled_cloud_, ctx_.blind);
    else
        downsampled_cloud_->clear();
    last_mapping_points_ = downsampled_cloud_->size();
    if (ctx_.downsample_adaptive_enabled && !downsampled_cloud_->empty())
        current_voxel_ = voxel_ctrl_.update(downsampled_cloud_->size());
}

void LidarPipeline::runIeskfUpdate(State& post_state) {
    estimator_->set_cur_state(post_state);
    ctx_.ikd_map->removeFar(post_state.p);
    estimator_->UpdateByLidarIESKF(*downsampled_cloud_);
    post_state = estimator_->get_cur_state();
}

void LidarPipeline::handleElevatorStop(State& post_state) {
    if (!ctx_.elevator_enable) return;
    if (!post_state.in_elevator || exit_from_elevator_) return;
    if (!elevator_self_exit_.stopCheckConfirmed()) return;

    int zupt_count = elevator_self_exit_.stopCheckLidarZuptCount();
    if (ctx_.elevator_zupt_enable && zupt_count < 3) {
        imu_process_.elev_process.applyZeroVelocityUpdateZ(post_state);
        estimator_->set_cur_state(post_state);
        elevator_self_exit_.setStopCheckLidarZuptCount(++zupt_count);

        if (zupt_count >= 3) {
            ctx_.ELEVATOR_TRIGGER = false;
            elevator_self_exit_.reset();
        }
    } else if (!ctx_.elevator_zupt_enable) {
        ctx_.ELEVATOR_TRIGGER = false;
        elevator_self_exit_.reset();
    }
}

bool LidarPipeline::handleElevatorExit(State& post_state) {
    if (!ctx_.elevator_enable) return false;
    if (!exit_from_elevator_) return false;
    exit_from_elevator_ = false;
    ctx_.EXIT_FROM_ELEVATOR = false;
    elevator_self_exit_.reset();

    // Commit position/velocity and their complete covariance once, returning
    // to the historical building map rather than discarding revisitable floors.
    imu_process_.elev_process.ElevatorModeExit(post_state);
    estimator_->set_cur_state(post_state);
    return true;
}

void LidarPipeline::commitFrame(const FrameData& frame, const State& post_state) {
    imu_process_.set_state_at_t(post_state, frame.end_time);
    ctx_.frames.pop_front();
    const auto& insertion_cloud = ctx_.scale_aware_sampling_enabled ? *mapping_cloud_ : *downsampled_cloud_;
    if (!insertion_cloud.empty() && shouldInsertMap(post_state))
        ctx_.ikd_map->add(estimator_->transLidar2World(insertion_cloud),
                          estimator_->mapPointCovariances(insertion_cloud));
}

bool LidarPipeline::shouldInsertMap(const State& state) {
    if (ctx_.stationary_thresh <= 0.0) return true;
    // Rotation changes the observed surfaces even at a stationary IMU origin.
    // Express its effect at the configured detection range in metres.
    const bool moved = !map_insert_pose_valid_ ||
        (state.p - last_map_position_).norm() >= ctx_.stationary_thresh ||
        state.q.angularDistance(last_map_orientation_) * ctx_.map_detect_range >= ctx_.stationary_thresh;
    if (moved) {
        last_map_position_ = state.p;
        last_map_orientation_ = state.q;
        map_insert_pose_valid_ = true;
    }
    return moved;
}

LidarPipeline::Result LidarPipeline::process(const std::function<void(State&)>& before_commit) {
    Result result;
    last_mapping_points_ = 0;
    last_sampling_leaf_size_ = 0.0;
    last_scale_indicator_ = 0.0;
    initAdaptiveVoxel();

    if (!ctx_.elevator_enable) {
        ctx_.ELEVATOR_TRIGGER = false;
        ctx_.EXIT_FROM_ELEVATOR = false;
    }
    exit_from_elevator_ = ctx_.elevator_enable && ctx_.EXIT_FROM_ELEVATOR;
    FrameData frame;
    if (!dequeueFrame(frame)) {
        return result;
    }
    updateAdaptiveConfig(frame.end_time);
    if (handleFirstLidarInit(frame)) {
        return result;
    }
    State lidar_end_state;
    bool in_elevator = false;
    resolveFrameState(frame, lidar_end_state, in_elevator);
    PointCloudXYZI::Ptr deskewed_cloud = frame.raw_cloud;
    if (!in_elevator || exit_from_elevator_) {
        if (!undistortFrame(frame, lidar_end_state, deskewed_cloud)) {
            ctx_.frames.pop_front();
            return result;
        }
    }
    downsampleFrame(deskewed_cloud, frame.end_time);
    State post_state = lidar_end_state;
    runIeskfUpdate(post_state);
    if (!estimator_->lastUpdateAccepted()) {
        // A rejected observation must not enter either the IMU history or
        // the matching map under a new timestamp.
        ctx_.frames.pop_front();
        result.processed = true;
        result.post_state = post_state;
        result.dedistorted_cloud = std::move(deskewed_cloud);
        return result;
    }
    handleElevatorStop(post_state);
    const bool insert_exit_cloud = handleElevatorExit(post_state);
    if (before_commit) {
        before_commit(post_state);
        estimator_->set_cur_state(post_state);
    }
    if (insert_exit_cloud) {
        if (ctx_.scale_aware_sampling_enabled)
            *cloud_init_lidar_ = *mapping_cloud_;
        else
            applyVoxelFilter(deskewed_cloud, cloud_init_lidar_, ctx_.blind);
        cloud_init_world_ = estimator_->transLidar2World(*cloud_init_lidar_);
        // Retain historical floor geometry for subsequent revisits.
        ikd_map_->removeFar(post_state.p);
        ikd_map_->add(cloud_init_world_, estimator_->mapPointCovariances(*cloud_init_lidar_));
        map_insert_pose_valid_ = false;
    }
    commitFrame(frame, post_state);
    result.processed = true;
    result.post_state = post_state;
    result.dedistorted_cloud = std::move(deskewed_cloud);
    return result;
}

} // namespace lingtu::ltlio::detail
