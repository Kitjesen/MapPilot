#include "core/evidence.hpp"

#include <cmath>

namespace lingtu::map_cleaning {

PoseTransform PoseTransform::fromPose(const Pose &pose) noexcept {
  const double norm =
      std::sqrt(pose.qw * pose.qw + pose.qx * pose.qx + pose.qy * pose.qy + pose.qz * pose.qz);
  const double qw = norm > 1e-12 ? pose.qw / norm : 1.0;
  const double qx = norm > 1e-12 ? pose.qx / norm : 0.0;
  const double qy = norm > 1e-12 ? pose.qy / norm : 0.0;
  const double qz = norm > 1e-12 ? pose.qz / norm : 0.0;

  const double xx = qx * qx;
  const double yy = qy * qy;
  const double zz = qz * qz;
  const double xy = qx * qy;
  const double xz = qx * qz;
  const double yz = qy * qz;
  const double wx = qw * qx;
  const double wy = qw * qy;
  const double wz = qw * qz;

  PoseTransform t;
  t.r00 = 1.0 - 2.0 * (yy + zz);
  t.r01 = 2.0 * (xy - wz);
  t.r02 = 2.0 * (xz + wy);
  t.tx = pose.tx;
  t.r10 = 2.0 * (xy + wz);
  t.r11 = 1.0 - 2.0 * (xx + zz);
  t.r12 = 2.0 * (yz - wx);
  t.ty = pose.ty;
  t.r20 = 2.0 * (xz - wy);
  t.r21 = 2.0 * (yz + wx);
  t.r22 = 1.0 - 2.0 * (xx + yy);
  t.tz = pose.tz;
  return t;
}

PointXYZI transformPoint(const PointXYZI &pt, const Pose &pose) {
  return PoseTransform::fromPose(pose).apply(pt);
}

}  // namespace lingtu::map_cleaning
