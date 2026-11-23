#pragma once

#include <array>
#include <cmath>
#include <limits>

#include "localization/map_optimization/poses.hpp"

namespace lingtu::localization::map_optimization {

inline double square(double value) {
  return value * value;
}

inline double wrap_angle(double angle) {
  constexpr double kPi = 3.14159265358979323846;
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

inline Pose normalize_pose(Pose pose) {
  const double norm =
      std::sqrt(square(pose.qw) + square(pose.qx) + square(pose.qy) + square(pose.qz));
  if (!std::isfinite(norm) || norm <= std::numeric_limits<double>::epsilon()) {
    pose.qw = 1.0;
    pose.qx = 0.0;
    pose.qy = 0.0;
    pose.qz = 0.0;
    return pose;
  }
  pose.qw /= norm;
  pose.qx /= norm;
  pose.qy /= norm;
  pose.qz /= norm;
  return pose;
}

inline std::array<double, 3> rotate_vector(const Pose &pose, double x, double y, double z) {
  return {(1.0 - 2.0 * (pose.qy * pose.qy + pose.qz * pose.qz)) * x +
              2.0 * (pose.qx * pose.qy - pose.qz * pose.qw) * y +
              2.0 * (pose.qx * pose.qz + pose.qy * pose.qw) * z,
          2.0 * (pose.qx * pose.qy + pose.qz * pose.qw) * x +
              (1.0 - 2.0 * (pose.qx * pose.qx + pose.qz * pose.qz)) * y +
              2.0 * (pose.qy * pose.qz - pose.qx * pose.qw) * z,
          2.0 * (pose.qx * pose.qz - pose.qy * pose.qw) * x +
              2.0 * (pose.qy * pose.qz + pose.qx * pose.qw) * y +
              (1.0 - 2.0 * (pose.qx * pose.qx + pose.qy * pose.qy)) * z};
}

struct RigidTransform {
  double r00 = 1.0, r01 = 0.0, r02 = 0.0;
  double r10 = 0.0, r11 = 1.0, r12 = 0.0;
  double r20 = 0.0, r21 = 0.0, r22 = 1.0;
  double tx = 0.0, ty = 0.0, tz = 0.0;

  static RigidTransform from_pose(const Pose &input) {
    const Pose p = normalize_pose(input);
    const double xx = p.qx * p.qx;
    const double yy = p.qy * p.qy;
    const double zz = p.qz * p.qz;
    const double xy = p.qx * p.qy;
    const double xz = p.qx * p.qz;
    const double yz = p.qy * p.qz;
    const double wx = p.qw * p.qx;
    const double wy = p.qw * p.qy;
    const double wz = p.qw * p.qz;
    return {
        1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz),       2.0 * (xz + wy),
        2.0 * (xy + wz),       1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx),
        2.0 * (xz - wy),       2.0 * (yz + wx),       1.0 - 2.0 * (xx + yy),
        p.x,                   p.y,                   p.z,
    };
  }

  std::array<double, 3> apply(double x, double y, double z) const {
    return {
        r00 * x + r01 * y + r02 * z + tx,
        r10 * x + r11 * y + r12 * z + ty,
        r20 * x + r21 * y + r22 * z + tz,
    };
  }
};

inline Pose inverse_pose(const Pose &input) {
  const Pose pose = normalize_pose(input);
  Pose out;
  out.qw = pose.qw;
  out.qx = -pose.qx;
  out.qy = -pose.qy;
  out.qz = -pose.qz;
  const auto translated = rotate_vector(out, -pose.x, -pose.y, -pose.z);
  out.x = translated[0];
  out.y = translated[1];
  out.z = translated[2];
  return normalize_pose(out);
}

inline Pose compose_pose(const Pose &lhs_input, const Pose &rhs_input) {
  const Pose lhs = normalize_pose(lhs_input);
  const Pose rhs = normalize_pose(rhs_input);
  Pose out;
  out.qw = lhs.qw * rhs.qw - lhs.qx * rhs.qx - lhs.qy * rhs.qy - lhs.qz * rhs.qz;
  out.qx = lhs.qw * rhs.qx + lhs.qx * rhs.qw + lhs.qy * rhs.qz - lhs.qz * rhs.qy;
  out.qy = lhs.qw * rhs.qy - lhs.qx * rhs.qz + lhs.qy * rhs.qw + lhs.qz * rhs.qx;
  out.qz = lhs.qw * rhs.qz + lhs.qx * rhs.qy - lhs.qy * rhs.qx + lhs.qz * rhs.qw;
  const auto translated = rotate_vector(lhs, rhs.x, rhs.y, rhs.z);
  out.x = lhs.x + translated[0];
  out.y = lhs.y + translated[1];
  out.z = lhs.z + translated[2];
  return normalize_pose(out);
}

inline Pose between_poses(const Pose &from, const Pose &to) {
  return compose_pose(inverse_pose(from), to);
}

inline std::array<double, 3> pose_rpy(const Pose &input) {
  const Pose pose = normalize_pose(input);
  const double sinr = 2.0 * (pose.qw * pose.qx + pose.qy * pose.qz);
  const double cosr = 1.0 - 2.0 * (pose.qx * pose.qx + pose.qy * pose.qy);
  const double roll = std::atan2(sinr, cosr);
  const double sinp = 2.0 * (pose.qw * pose.qy - pose.qz * pose.qx);
  const double pitch =
      std::abs(sinp) >= 1.0 ? std::copysign(1.57079632679489661923, sinp) : std::asin(sinp);
  const double siny = 2.0 * (pose.qw * pose.qz + pose.qx * pose.qy);
  const double cosy = 1.0 - 2.0 * (pose.qy * pose.qy + pose.qz * pose.qz);
  const double yaw = std::atan2(siny, cosy);
  return {roll, pitch, yaw};
}

inline Pose pose_with_rpy(Pose pose, double roll, double pitch, double yaw) {
  const double cr = std::cos(roll * 0.5);
  const double sr = std::sin(roll * 0.5);
  const double cp = std::cos(pitch * 0.5);
  const double sp = std::sin(pitch * 0.5);
  const double cy = std::cos(yaw * 0.5);
  const double sy = std::sin(yaw * 0.5);
  pose.qw = cr * cp * cy + sr * sp * sy;
  pose.qx = sr * cp * cy - cr * sp * sy;
  pose.qy = cr * sp * cy + sr * cp * sy;
  pose.qz = cr * cp * sy - sr * sp * cy;
  return normalize_pose(pose);
}

inline double pose_xy_distance(const Pose &lhs, const Pose &rhs) {
  return std::hypot(lhs.x - rhs.x, lhs.y - rhs.y);
}

// Align an anchor's position and heading without rotating the world's gravity.
inline Pose gravity_preserving_alignment(const Pose& target, const Pose& source) {
  Pose alignment = pose_with_rpy({}, 0, 0,
      wrap_angle(pose_rpy(target)[2] - pose_rpy(source)[2]));
  const auto position = rotate_vector(alignment, source.x, source.y, source.z);
  alignment.x = target.x - position[0];
  alignment.y = target.y - position[1];
  alignment.z = target.z - position[2];
  return alignment;
}

inline double pose_translation_distance(const Pose &lhs, const Pose &rhs) {
  return std::sqrt(square(lhs.x - rhs.x) + square(lhs.y - rhs.y) + square(lhs.z - rhs.z));
}

inline double pose_yaw_difference(const Pose &lhs, const Pose &rhs) {
  return std::abs(wrap_angle(pose_rpy(lhs)[2] - pose_rpy(rhs)[2]));
}

}  // namespace lingtu::localization::map_optimization
