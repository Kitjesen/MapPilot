#include "input/samples.hpp"

#include <cstdio>
#include <stdexcept>
#include <string>
#include <utility>

namespace {

using lingtu::nav::endpoint::InputSample;
using lingtu::nav::endpoint::OdometrySample;
using lingtu::nav::endpoint::PlannerClearSample;
using lingtu::nav::endpoint::SensorBatch;
using lingtu::nav::endpoint::TransformSample;

void require(bool condition, const char *message) {
  if (!condition) throw std::runtime_error(message);
}

SensorBatch batch(double receive_steady_s, double transform_stamp_s,
                 double odometry_stamp_s, std::string health) {
  SensorBatch result;
  result.receive_steady_s = receive_steady_s;
  result.receive_wall_s = receive_steady_s + 100.0;
  result.simulation_time_s = receive_steady_s;
  result.transforms.push_back(InputSample<TransformSample>{{}, {}});
  result.transforms.back().value.map_odom.stamp_s = transform_stamp_s;
  result.odometry.push_back(InputSample<OdometrySample>{{}, {}});
  result.odometry.back().value.header.stamp_s = odometry_stamp_s;
  result.clears.push_back(PlannerClearSample{});
  result.localization_health = std::move(health);
  return result;
}

void test_merge_preserves_events_and_replaces_latest_values() {
  auto accumulated = batch(1.0, 10.0, 11.0, "first");
  auto incoming = batch(2.0, 20.0, 21.0, "second");
  incoming.simulation_time_s = 2.5;
  lingtu::nav::endpoint::mergeSensorBatch(accumulated, std::move(incoming));

  require(accumulated.receive_steady_s == 2.0, "merge must use newest receive time");
  require(accumulated.receive_wall_s == 102.0, "merge must use newest wall time");
  require(accumulated.simulation_time_s && *accumulated.simulation_time_s == 2.5,
          "merge must use newest simulation time");
  require(accumulated.transforms.size() == 2 &&
              accumulated.transforms[0].value.map_odom.stamp_s == 10.0 &&
              accumulated.transforms[1].value.map_odom.stamp_s == 20.0,
          "merge must retain transform events in order");
  require(accumulated.odometry.size() == 2 &&
              accumulated.odometry[0].value.header.stamp_s == 11.0 &&
              accumulated.odometry[1].value.header.stamp_s == 21.0,
          "merge must retain odometry events in order");
  require(accumulated.clears.size() == 2, "merge must retain clear events");
  require(accumulated.localization_health && *accumulated.localization_health == "second",
          "merge must replace latest-value inputs");
}

void test_merge_keeps_latest_value_when_incoming_has_none() {
  auto accumulated = batch(1.0, 10.0, 11.0, "first");
  SensorBatch incoming;
  incoming.receive_steady_s = 2.0;
  incoming.receive_wall_s = 102.0;
  lingtu::nav::endpoint::mergeSensorBatch(accumulated, std::move(incoming));

  require(accumulated.simulation_time_s && *accumulated.simulation_time_s == 1.0,
          "missing simulation time must not erase the latest value");
  require(accumulated.localization_health && *accumulated.localization_health == "first",
          "missing latest-value input must not erase the prior value");
}

}  // namespace

int main() {
  try {
    test_merge_preserves_events_and_replaces_latest_values();
    test_merge_keeps_latest_value_when_incoming_has_none();
    return 0;
  } catch (const std::exception &error) {
    return std::fprintf(stderr, "test_sensor_batch_merge failed: %s\n", error.what());
  }
}
