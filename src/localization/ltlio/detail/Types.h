#pragma once

#include "../frontend.hpp"
namespace lingtu::ltlio::detail {
/*
 * Copyright (c) 2026 xiaofan
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Common state, sensor, and point-cloud data types.
 */


enum StateIndex : int {
    R = 0,                   // (3 dimention) rotation in world frame
    P = 3,                   // (3 dimensions) position in the current matching frame
    V = 6,                   // (3 dimensions) velocity excluding active transport
    BW = 9,                 // (3 dimention) IMU gyroscope bias
    BA = 12,                 // (3 dimention) IMU acceleration bias
    G = 15,                 // (3 dimention) Gravity in world frame
    // Elevator 1D substate (world gravity axis)  (scalars)
    Z  = 18,  // current elevator transport height (1)
    VZ = 19,  // z velocity (1)
    AZ = 20,  // z acceleration (1)

    // ---- Total state dimension ----
    STATE_TOTAL = 21
};

enum StateNoiseIndex : int {
    GYRO_NOISE = 0,        // angular velocity change
    ACC_NOISE = 3,         // linear acceleration change
    GYRO_RANDOM_WALK = 6,  // IMU gyroscope bias random walk
    ACC_RANDOM_WALK = 9,   // IMU aceleration bias random walk
    GRAVITY_NOISE = 12,
    // Elevator 1D noise (scalar)
    ELEVATOR_ACC_NOISE = 15,       // az jerk noise (1)  (dot(az) = w_j)
    // Total noise dimension
    NOISE_TOTAL = 16
};

// imu frame
struct State {
    // ------------ Nominal (world imu) ------------
    Eigen::Quaterniond q;  // w_q_imu
    Eigen::Vector3d p; // Local matching position; world position is p + z * UnitZ.
    Eigen::Vector3d v; // w_v_imu
    Eigen::Vector3d bw;
    Eigen::Vector3d ba;
    Eigen::Vector3d g; // world
    // ------------ Elevator 1D substate (world z-axis) -----------
    // World +Z points upward; displacement is absorbed into p on exit.
    double z  = 0.0;   // Current transport height.
    double vz = 0.0;   // Active transport velocity.
    double az = 0.0;   // Active transport acceleration.
    // ------------ Book-keeping / flags ------------
    bool in_elevator = false;   // mode flag (enter/exit elevator)
    // Full error-state covariance (fixed 21x21 to avoid per-IMU heap allocations).
    Eigen::Matrix<double, STATE_TOTAL, STATE_TOTAL> P =
        Eigen::Matrix<double, STATE_TOTAL, STATE_TOTAL>::Zero();
    double time = 0.0;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};


// 对于 IMU 预积分中的 IMU_POSE 来说，offset_time 是相对于 lidar_begin_time 的偏移时间，可能为负值
struct Pose {
    Eigen::Quaterniond q; // world
    Eigen::Vector3d p; // world
    Eigen::Vector3d v; // world
    Eigen::Vector3d gyr; // body
    Eigen::Vector3d acc; // world
    double offset_time;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};


/* =====  常用点云类型别名 ===== */
using PointType = pcl::PointXYZINormal;
using PointCloudXYZI = pcl::PointCloud<PointType>;
using PointCloudXYZIPtr = PointCloudXYZI::Ptr;
using PointVector = std::vector<PointType, Eigen::aligned_allocator<PointType>>;

} // namespace lingtu::ltlio::detail
