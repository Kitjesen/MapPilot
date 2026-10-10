#ifdef NDEBUG
#undef NDEBUG
#endif
#include "distance.hpp"

#include <cassert>
#include <limits>

using namespace lingtu::slam;

int main() {
  TravelDistance distance;
  assert(!distance.meters());
  SlamOutputs out;
  out.source_epoch = 1;
  out.stamp_s = 1.0;
  out.odometry_odom_body = Pose3d{};
  distance.update(out);
  assert(*distance.meters() == 0.0);

  out.stamp_s = 1.1;
  out.odometry_odom_body = Pose3d{0.3, 0.4, 0.5};
  distance.update(out);
  assert(std::abs(*distance.meters() - 0.5) < 1e-12);
  distance.update(out);  // A repeated snapshot contributes nothing.
  assert(std::abs(*distance.meters() - 0.5) < 1e-12);

  // Global corrections, including small loop closures, are not travel.
  out.stamp_s = 1.2;
  out.map_odom_tf = Transform3d{"map", "odom", {0.4, 0, 0}};
  distance.update(out);
  out.stamp_s = 1.3;
  out.map_odom_tf = Transform3d{"map", "odom", {10, -2, 3}};
  distance.update(out);
  assert(std::abs(*distance.meters() - 0.5) < 1e-12);

  out.stamp_s = 1.4;
  out.odometry_odom_body = Pose3d{0.3, 0.9, 0.5};
  distance.update(out);
  assert(std::abs(*distance.meters() - 1.0) < 1e-12);

  // Discontinuities reanchor without inventing a connecting journey.
  out.source_epoch = 2;
  out.odometry_odom_body = Pose3d{100, 100, 0};
  distance.update(out);
  out.stamp_s = 5.0;
  out.odometry_odom_body = Pose3d{200, 200, 0};
  distance.update(out);
  out.stamp_s = 2.0;
  out.odometry_odom_body = Pose3d{300, 300, 0};
  distance.update(out);
  assert(std::abs(*distance.meters() - 1.0) < 1e-12);

  out.odometry_odom_body.reset();
  distance.update(out);
  assert(!distance.meters());
  out.stamp_s = 2.1;
  out.odometry_odom_body = Pose3d{};
  distance.update(out);
  assert(std::abs(*distance.meters() - 1.0) < 1e-12);
  out.stamp_s = 2.2;
  out.odometry_odom_body->x = std::numeric_limits<double>::quiet_NaN();
  distance.update(out);
  assert(!distance.meters());

  TravelDistance restarted;
  out.odometry_odom_body = Pose3d{};
  restarted.update(out);
  assert(*restarted.meters() == 0.0);
}
