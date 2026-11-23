#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "dds/frame.hpp"
#include "traversability/transform_buffer.hpp"

namespace {

void require(bool condition, const char *message) {
  if (!condition) {
    std::fprintf(stderr, "test_transform_buffer failed: %s\n", message);
    std::exit(1);
  }
}

lingtu::nav::endpoint::RigidTransform transform(double x, double roll_rad, double stamp_s) {
  lingtu::nav::endpoint::RigidTransform value;
  value.translation.x = x;
  value.rotation.x = std::sin(roll_rad * 0.5);
  value.rotation.w = std::cos(roll_rad * 0.5);
  value.stamp_s = stamp_s;
  value.valid = true;
  return value;
}

lingtu::nav::endpoint::RigidTransform yawTransform(double x, double yaw_rad, double stamp_s) {
  auto value = transform(x, 0.0, stamp_s);
  value.rotation = {};
  value.rotation.z = std::sin(yaw_rad * 0.5);
  value.rotation.w = std::cos(yaw_rad * 0.5);
  return value;
}

}  // namespace

int main() {
  lingtu_dds_Odometry invalid_odom{};
  invalid_odom.pose.pose.position.x = 1.0;
  require(!lingtu::nav::endpoint::rigidTransformFromOdometry(invalid_odom).valid,
          "zero quaternion odometry must fail closed instead of becoming identity");
  invalid_odom.pose.pose.orientation.w = 1.0;
  require(lingtu::nav::endpoint::rigidTransformFromOdometry(invalid_odom).valid,
          "finite unit quaternion odometry must remain valid");

  lingtu::nav::endpoint::TransformBuffer buffer;
  buffer.push(10.0, transform(0.0, 0.0, 10.0));
  buffer.push(10.2, transform(0.2, 0.4, 10.2));

  const auto sample = buffer.sample(10.1, 0.2);
  require(sample.has_value(), "bracketed source timestamp must interpolate");
  require(std::abs(sample->translation.x - 0.1) < 1e-9, "translation must interpolate");
  const auto rotated = lingtu::nav::endpoint::rotatePoint(sample->rotation, {0.0, 1.0, 0.0});
  require(std::abs(rotated.z) > 0.1, "roll/pitch information must survive interpolation");
  require(!buffer.sample(9.0, 0.05).has_value(), "large source-time gap must be rejected");

  const auto source_time_tf = buffer.sample(10.0, 0.2);
  require(source_time_tf.has_value(), "source-time transform must be available");
  const auto source_time_point =
      lingtu::nav::endpoint::transformPoint(*source_time_tf, {1.0, 0.0, 0.0});
  require(std::abs(source_time_point.x - 1.0) < 1e-9,
          "a source-time point transform must not use the latest buffered translation");

  const auto small_delta = transform(0.49, 0.0, 10.3);
  require(!lingtu::nav::endpoint::transformJumpExceeds(transform(0.0, 0.0, 10.0), small_delta, 0.50,
                                                       0.25),
          "sub-threshold map-frame correction must preserve the current epoch");
  const auto large_translation = transform(0.51, 0.0, 10.3);
  require(lingtu::nav::endpoint::transformJumpExceeds(transform(0.0, 0.0, 10.0), large_translation,
                                                      0.50, 0.25),
          "large map-frame translation must start a new epoch");
  const auto large_yaw = yawTransform(0.0, 0.26, 10.3);
  require(
      lingtu::nav::endpoint::transformJumpExceeds(transform(0.0, 0.0, 10.0), large_yaw, 0.50, 0.25),
      "large map-frame rotation must start a new epoch");

  // Unnormalized quaternion yaw must be scale-invariant and handle zero cleanly.
  constexpr double kHalfPi = 1.57079632679489661923;
  const lingtu::nav::endpoint::Quaternion q90{0.0, 0.0, std::sin(kHalfPi * 0.5),
                                              std::cos(kHalfPi * 0.5)};
  for (const double scale : {0.5, 1.0, 1.01, 2.0, -3.0}) {
    const lingtu::nav::endpoint::Quaternion scaled{q90.x * scale, q90.y * scale, q90.z * scale,
                                                   q90.w * scale};
    require(std::abs(lingtu::nav::endpoint::quaternionYaw(scaled) - kHalfPi) < 1e-12,
            "quaternionYaw must be invariant to non-unit quaternion scaling");
  }
  const lingtu::nav::endpoint::Quaternion tilted_unit{0.15, -0.25, 0.65, 0.7017834423809099};
  const double expected_tilted_yaw = lingtu::nav::endpoint::quaternionYaw(tilted_unit);
  const lingtu::nav::endpoint::Quaternion tilted_scaled{
      tilted_unit.x * 2.5, tilted_unit.y * 2.5, tilted_unit.z * 2.5, tilted_unit.w * 2.5};
  require(std::abs(lingtu::nav::endpoint::quaternionYaw(tilted_scaled) - expected_tilted_yaw) <
              1e-12,
          "quaternionYaw must match for scaled 3D orientations");
  require(lingtu::nav::endpoint::quaternionYaw({0.0, 0.0, 0.0, 0.0}) == 0.0,
          "zero quaternion yaw must return 0.0");

  // Precomputed RotationMatrix must match quaternion rotatePoint to < 1e-12.
  const lingtu::nav::endpoint::Quaternion test_quats[] = {
      {0.0, 0.0, 0.0, 1.0},
      q90,
      tilted_unit,
      tilted_scaled,
      {-tilted_unit.x * 0.4, -tilted_unit.y * 0.4, -tilted_unit.z * 0.4, -tilted_unit.w * 0.4},
      {0.0, 0.0, 0.0, 0.0},
  };
  const nav_kernel::Vec3 test_vecs[] = {
      {1.0, 0.0, 0.0},
      {0.0, -2.5, 0.75},
      {-3.2, 4.1, -1.9},
  };
  for (const auto &q : test_quats) {
    const auto mat = lingtu::nav::endpoint::rotationMatrixFromQuaternion(q);
    for (const auto &v : test_vecs) {
      const auto ref = lingtu::nav::endpoint::rotatePoint(q, v);
      const auto fast = lingtu::nav::endpoint::rotatePoint(mat, v);
      require(std::abs(fast.x - ref.x) < 1e-12 && std::abs(fast.y - ref.y) < 1e-12 &&
                  std::abs(fast.z - ref.z) < 1e-12,
              "RotationMatrix rotatePoint must match Quaternion rotatePoint to < 1e-12");
    }
  }

  std::puts("test_transform_buffer passed");
  return 0;
}
