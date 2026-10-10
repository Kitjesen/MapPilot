#pragma once

#include <cmath>
#include <optional>

#include "slam.hpp"

namespace lingtu::slam {

// Planar travel in continuous SLAM odom, before global map/GNSS corrections.
// The total belongs to this localization process; a reset only changes its anchor.
class TravelDistance {
 public:
  void update(const SlamOutputs& out) {
    if (!out.odometry_odom_body || !std::isfinite(out.stamp_s) ||
        !std::isfinite(out.odometry_odom_body->x) ||
        !std::isfinite(out.odometry_odom_body->y)) {
      previous_.reset();
      return;
    }
    const auto& pose = *out.odometry_odom_body;
    if (previous_ && epoch_ == out.source_epoch) {
      if (out.stamp_s == stamp_s_) return;
      const double dt = out.stamp_s - stamp_s_;
      if (dt > 0.0 && dt <= 2.0) {
        meters_ += std::hypot(pose.x - previous_->x, pose.y - previous_->y);
      }
    }
    previous_ = pose;
    stamp_s_ = out.stamp_s;
    epoch_ = out.source_epoch;
  }

  [[nodiscard]] std::optional<double> meters() const {
    return previous_ ? std::optional<double>{meters_} : std::nullopt;
  }

 private:
  std::optional<Pose3d> previous_;
  double stamp_s_{0.0};
  std::uint64_t epoch_{0};
  double meters_{0.0};
};

}  // namespace lingtu::slam
