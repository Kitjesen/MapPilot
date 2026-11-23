#pragma once

#include "core/types.hpp"

namespace lingtu::map_cleaning {

struct PoseTransform {
  double r00{1.0}, r01{0.0}, r02{0.0}, tx{0.0};
  double r10{0.0}, r11{1.0}, r12{0.0}, ty{0.0};
  double r20{0.0}, r21{0.0}, r22{1.0}, tz{0.0};

  static PoseTransform fromPose(const Pose &pose) noexcept;

  PointXYZI apply(const PointXYZI &pt) const noexcept {
    PointXYZI out;
    out.x = static_cast<float>(r00 * pt.x + r01 * pt.y + r02 * pt.z + tx);
    out.y = static_cast<float>(r10 * pt.x + r11 * pt.y + r12 * pt.z + ty);
    out.z = static_cast<float>(r20 * pt.x + r21 * pt.y + r22 * pt.z + tz);
    out.intensity = pt.intensity;
    return out;
  }
};

PointXYZI transformPoint(const PointXYZI &pt, const Pose &pose);

}  // namespace lingtu::map_cleaning
