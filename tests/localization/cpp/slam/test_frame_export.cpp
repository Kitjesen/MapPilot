#ifdef NDEBUG
#undef NDEBUG
#endif
// Test the production JSON and DDS projections from one SLAM snapshot.
#define main lingtu_slam_runtime_entry
#include "cyclone_runtime.cpp"
#undef main

#include <cassert>
#include <iostream>

int main() {
  SlamOutputs out;
  out.stamp_s = 123;
  out.source_epoch = 1;
  out.observation_sequence = 1;
  out.odometry_odom_body = Pose3d{2, 1, 0.5};
  out.state_estimation_at_scan = *out.odometry_odom_body;
  out.map_odom_tf = Transform3d{"map", "odom", {10, -2, 3, 0, 0, std::sqrt(0.5), std::sqrt(0.5)}};
  out.odometry_twist_body = lingtu::slam::BodyTwist{0.5, 0.1, 0.2, 0.3, 0.4, 0.7};
  auto cloud = std::make_shared<Cloud>();
  cloud->stamp_s = out.stamp_s;
  cloud->frame_id = "body";
  out.registered_cloud_body = cloud;
  const Pose3d mount{0.16, 0, 0.12};
  lingtu::slam::TravelDistance distance;
  SlamOutputs previous = out;
  previous.stamp_s -= 0.1;
  previous.odometry_odom_body->x -= 0.3;
  previous.odometry_odom_body->y -= 0.4;
  distance.update(previous);
  distance.update(out);
  auto json = statusSnapshotJson(out, "fastlio2", "localization", {}, {}, {}, mount, distance);
  assert(json.find("\"map_odometry\":{\"frame_id\":\"map\"") != std::string::npos);
  assert(json.find("\"vx\":0.500000") != std::string::npos);
  assert(json.find("\"wz\":0.700000") != std::string::npos);
  assert(json.find("\"session_distance_m\":0.500000") != std::string::npos);
  assert(json.find("\"session_distance_source\":\"slam_odom\"") != std::string::npos);
  const auto observation = toDdsMapObservation(out, mount, SlamMode::Localization);
  assert(observation);
  assert(std::abs(observation->msg.map_sensor.translation.x - 9) < 1e-12);
  assert(std::abs(observation->msg.sensor_origin.y - 0.16) < 1e-12);
  assert(std::abs(observation->msg.sensor_origin.z - 3.62) < 1e-12);
  std::cout << json << '\n';
  out.map_odom_tf.reset();
  json = statusSnapshotJson(out, "fastlio2", "localization", {}, {}, {}, mount, distance);
  assert(json.find("\"map_odometry\":null") != std::string::npos);
  assert(json.find("\"map_scan_pose\":null") != std::string::npos);
  assert(!toDdsMapObservation(out, mount, SlamMode::Localization));
}
