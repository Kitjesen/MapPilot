#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <thread>
#include <vector>
#include <filesystem>
#include <fstream>
#include <limits>
#include "lingtu/maps/io/pcd.hpp"

#include "lingtu/maps/mapd/engine.hpp"
#include "lingtu/maps/mapd/region_update.hpp"

namespace {

using lingtu::maps::CloudLayout;
using lingtu::maps::OwnedPointCloud;
using lingtu::maps::mapd::Config;
using lingtu::maps::mapd::LiveMapEngine;
using lingtu::maps::mapd::Observation;
using lingtu::maps::mapd::SnapshotDetail;
using lingtu::maps::mapd::SubmitCode;
using lingtu::maps::mapd::BuildRegionUpdate;

std::int64_t WallTimeNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

Config TestConfig() {
  Config config;
  config.max_points_per_observation = 1000U;
  config.min_range_m = 0.0F;
  config.max_range_m = 50.0F;
  config.min_height_from_sensor_m = -10.0F;
  config.max_height_from_sensor_m = 10.0F;
  config.occupancy_min_height_from_sensor_m = -2.0F;
  config.occupancy_max_height_from_sensor_m = 2.0F;
  config.decay_period = std::chrono::milliseconds(20);
  config.stale_after = std::chrono::seconds(1);
  config.accumulated_decay_factor = 1.0F;
  config.voxel.voxel_size_m = 0.5F;
  config.voxel.decay_rate = 0.0F;
  config.voxel.prune_below_count = 0.5F;
  config.occupancy.size_x = 16;
  config.occupancy.size_y = 16;
  config.occupancy.size_z = 8;
  config.occupancy.resolution_m = 0.5F;
  config.occupancy.hit_log_odds = 4.0F;
  config.occupancy.miss_log_odds = 2.0F;
  config.occupancy.inflation_radius_m = 0.01F;
  config.occupancy.inflation_z_up_m = 0.0F;
  config.occupancy.inflation_z_down_m = 0.0F;
  config.occupancy.roll_margin_x = 2;
  config.occupancy.roll_margin_y = 2;
  config.occupancy.roll_margin_z = 1;
  config.occupancy.max_ray_range_m = 50.0F;
  config.accumulated.cell_size_m = 0.5F;
  config.accumulated.block_size = 8;
  return config;
}

void TestRegionUpdateContract() {
  lingtu::maps::mapd::Snapshot snapshot;
  snapshot.frame_id = "map";
  snapshot.reset_epoch = 4U;
  snapshot.sequence = 12U;
  snapshot.generation = 31U;
  auto &collision = snapshot.collision;
  collision.complete = true;
  collision.resolution_m = 0.5;
  collision.min_x_m = -1.0;
  collision.min_y_m = 2.0;
  collision.min_z_m = -0.5;
  collision.size_x = 2;
  collision.size_y = 2;
  collision.size_z = 2;
  collision.measured_occupied_bits = {0b00000001U};
  collision.known_free_bits = {0b00000010U};
  collision.occupied_cells = 1U;

  const auto update = BuildRegionUpdate(snapshot, 101);
  assert(update.has_value());
  assert(update->resolution_m == 0.5);
  assert(update->origin_x_m == -1.0 && update->origin_y_m == 2.0);
  assert(update->map_content_epoch == 101);
  assert(update->reset_epoch == 4U && update->sequence == 12U && update->generation == 31U);
  assert((update->occupied ==
          std::vector<lingtu::maps::mapd::RegionCell>{{0, 0, 0}}));
  assert((update->known_free ==
          std::vector<lingtu::maps::mapd::RegionCell>{{1, 0, 0}}));

  collision.measured_occupied_bits.clear();
  assert(!BuildRegionUpdate(snapshot, 101).has_value());
}

Observation MakeObservation(
    std::uint64_t epoch,
    std::uint64_t sequence,
    double x,
    double y,
    double yaw,
    const std::vector<float>& points) {
  Observation observation;
  observation.reset_epoch = epoch;
  observation.sequence = sequence;
  observation.stamp_ns = WallTimeNs();
  observation.map_frame = "map";
  observation.sensor_frame = "lidar";
  observation.map_sensor.x = x;
  observation.map_sensor.y = y;
  observation.map_sensor.qz = std::sin(yaw * 0.5);
  observation.map_sensor.qw = std::cos(yaw * 0.5);
  observation.sensor_origin_x_m = static_cast<float>(x);
  observation.sensor_origin_y_m = static_cast<float>(y);
  observation.pose_quality = 1.0F;
  observation.pose_state = "TRACKING";
  observation.scan.frame_id = "lidar";
  observation.scan.stamp_ns = observation.stamp_ns;
  observation.scan.layout = CloudLayout::kXyzF32Interleaved;
  observation.scan.point_count = points.size() / 3U;
  observation.scan.interleaved = points;
  return observation;
}

void TestLiveSnapshot() {
  auto config = TestConfig();
  config.build_extended_layers = false;
  config.occupancy.hit_log_odds = .01;
  LiveMapEngine engine(config);
  engine.Start();
  const auto bit = [](const auto& bits, std::size_t index) {
    return (bits[index / 8U] >> (index % 8U)) & 1U;
  };
  const std::size_t old_cell = (4U * 16U + 8U) * 16U + 10U;
  const std::size_t new_cell = (4U * 16U + 10U) * 16U + 10U;
  assert(engine.Submit(MakeObservation(1, 1, 0, 0, 0, {1.25F, .25F, .25F})).accepted());
  assert(engine.WaitUntilProcessed(1, 1, std::chrono::seconds(2)));
  const auto first = engine.GetSnapshot();
  assert(bit(first.collision.measured_occupied_bits, old_cell));
  assert(!bit(first.collision.known_free_bits, old_cell));
  const auto invalid = std::numeric_limits<float>::quiet_NaN();
  assert(engine.Submit(MakeObservation(1, 2, 0, 0, 0, {invalid, invalid, invalid})).accepted());
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (engine.GetState().last_error != "map_observation_has_no_valid_points") {
    assert(std::chrono::steady_clock::now() < deadline);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  assert(engine.GetState().invalid_observations == 1U);
  const auto retained = engine.GetSnapshot();
  assert(retained.sequence == first.sequence && retained.stamp_ns == first.stamp_ns);
  assert(retained.collision.measured_occupied_bits == first.collision.measured_occupied_bits);
  assert(retained.collision.known_free_bits == first.collision.known_free_bits);
  assert(engine.Submit(MakeObservation(1, 3, 0, 0, 0, {1.25F, 1.25F, .25F})).accepted());
  assert(engine.WaitUntilProcessed(1, 3, std::chrono::seconds(2)));
  const auto next = engine.GetSnapshot();
  assert(bit(next.collision.measured_occupied_bits, old_cell));
  assert(!bit(next.collision.known_free_bits, old_cell));
  assert(bit(next.collision.measured_occupied_bits, new_cell));
  assert(next.live_cloud.point_count == 1U);
  assert(std::fabs(next.live_cloud.interleaved[1] - 1.25F) < 1e-6F);
  assert(engine.GetState().last_error.empty());
  assert(engine.Submit(MakeObservation(1, 4, 0, 0, 0, {2.25F, .25F, .25F})).accepted());
  assert(engine.WaitUntilProcessed(1, 4, std::chrono::seconds(2)));
  const auto cleared = engine.GetSnapshot();
  assert(!bit(cleared.collision.measured_occupied_bits, old_cell));
  assert(bit(cleared.collision.known_free_bits, old_cell));
  assert(bit(cleared.collision.measured_occupied_bits, new_cell));
  engine.Stop();
}

void TestExactPoseTransformAndDerivedLayers() {
  Config config = TestConfig();
  config.max_accumulated_snapshot_cells = 2U;
  LiveMapEngine engine(config);
  engine.Start();
  auto observation = MakeObservation(
      1U,
      1U,
      10.0,
      2.0,
      3.14159265358979323846 / 2.0,
      {1.0F, 0.0F, 0.0F});
  assert(engine.Submit(std::move(observation)).accepted());
  assert(engine.WaitUntilProcessed(1U, 1U, std::chrono::seconds(2)));

  const auto snapshot = engine.GetSnapshot();
  assert(snapshot.reset_epoch == 1U);
  assert(snapshot.sequence == 1U);
  assert(snapshot.live_cloud.point_count == 1U);
  assert(std::fabs(snapshot.live_cloud.interleaved[0] - 10.0F) < 1.0e-4F);
  assert(std::fabs(snapshot.live_cloud.interleaved[1] - 3.0F) < 1.0e-4F);
  assert(snapshot.voxel_cloud.point_count == 1U);
  assert(snapshot.accumulated_cloud.Size() > 0U);
  assert(snapshot.accumulated_cloud.Size() <= 2U);
  assert(!snapshot.occupancy.empty());
  assert(!snapshot.esdf.distance.empty());
  const auto state = engine.GetState();
  assert(state.live);
  assert(state.accumulated_cells >= state.accumulated_snapshot_cells);
  engine.Stop();
}

void TestScanOccupancyReceivesPointsBeforeGenericMapFilters() {
  Config config = TestConfig();
  config.min_range_m = 1.0F;
  LiveMapEngine engine(config);
  engine.Start();
  assert(engine.Submit(
      MakeObservation(1U, 1U, 0.0, 0.0, 0.0, {0.5F, 0.0F, 0.0F}))
             .accepted());
  assert(engine.WaitUntilProcessed(1U, 1U, std::chrono::seconds(2)));

  const auto snapshot = engine.GetSnapshot();
  assert(snapshot.live_cloud.point_count == 0U);
  assert(snapshot.voxel_cloud.point_count == 0U);
  assert(snapshot.collision.occupied_cells == 1U);
  engine.Stop();
}

void TestIdentityGateAndEpochReset() {
  LiveMapEngine engine(TestConfig());
  engine.Start();
  assert(engine.Submit(
      MakeObservation(7U, 10U, 0.0, 0.0, 0.0, {2.0F, 0.0F, 0.0F}))
             .accepted());
  assert(engine.WaitUntilProcessed(7U, 10U, std::chrono::seconds(2)));

  const auto duplicate = engine.Submit(
      MakeObservation(7U, 10U, 0.0, 0.0, 0.0, {3.0F, 0.0F, 0.0F}));
  assert(duplicate.code == SubmitCode::kStale);

  assert(engine.Submit(
      MakeObservation(8U, 1U, 20.0, 0.0, 0.0, {1.0F, 0.0F, 0.0F}))
             .accepted());
  assert(engine.WaitUntilProcessed(8U, 1U, std::chrono::seconds(2)));
  const auto snapshot = engine.GetSnapshot();
  assert(snapshot.reset_epoch == 8U);
  assert(snapshot.sequence == 1U);
  assert(snapshot.voxel_cloud.point_count == 1U);
  assert(snapshot.voxel_cloud.x.front() > 19.0F);
  for (const float x : snapshot.accumulated_cloud.center_x_m) {
    assert(x > 19.0F);
  }
  const auto state = engine.GetState();
  assert(state.epoch_resets == 2U);
  assert(state.stale_observations == 1U);
  engine.Stop();
}

void TestIndependentDecayWithoutNewObservations() {
  Config config = TestConfig();
  config.voxel.decay_rate = 0.75F;
  config.voxel.prune_below_count = 0.9F;
  config.occupancy.decay_after_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::milliseconds(30))
          .count();
  config.occupancy.decay_factor = 0.0F;
  config.accumulated_decay_factor = 0.0F;
  LiveMapEngine engine(config);
  engine.Start();
  assert(engine.Submit(
      MakeObservation(1U, 1U, 0.0, 0.0, 0.0, {2.0F, 0.0F, 0.0F}))
             .accepted());
  assert(engine.WaitUntilProcessed(1U, 1U, std::chrono::seconds(2)));
  // Processing completion does not pause the independent decay worker. Check
  // one coherent state whether this reader runs before or after the first tick.
  const auto initial = engine.GetState();
  assert(initial.processed_observations == 1U);
  assert((initial.generation == 1U && initial.voxel_cells == 1U &&
          initial.accumulated_cells > 0U) ||
         (initial.generation > 1U && initial.voxel_cells == 0U &&
          initial.accumulated_cells == 0U));

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < deadline) {
    const auto state = engine.GetState();
    if (state.voxel_cells == 0U && state.accumulated_cells == 0U) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  const auto state = engine.GetState();
  assert(state.voxel_cells == 0U);
  assert(state.accumulated_cells == 0U);
  assert(state.generation > 1U);
  assert(state.processed_observations == 1U);
  assert(state.last_error.empty());
  engine.Stop();
}

void TestMalformedObservationRejectedBeforeQueue() {
  LiveMapEngine engine(TestConfig());
  engine.Start();
  Observation invalid;
  const auto result = engine.Submit(std::move(invalid));
  assert(result.code == SubmitCode::kInvalid);
  assert(engine.GetState().invalid_observations == 1U);
  engine.Stop();
}

void TestUnsafePoseStateRejected() {
  LiveMapEngine engine(TestConfig());
  engine.Start();
  for (const char* state : {"LOCALIZING", "DEGRADED", "LOST"}) {
    auto observation =
        MakeObservation(1U, 1U, 0.0, 0.0, 0.0, {1.0F, 0.0F, 0.0F});
    observation.pose_state = state;
    assert(engine.Submit(std::move(observation)).code == SubmitCode::kInvalid);
  }
  const auto state = engine.GetState();
  assert(state.invalid_observations == 3U);
  assert(state.accepted_observations == 0U);
  assert(state.processed_observations == 0U);
  engine.Stop();
}

void TestVoxelSnapshotHasHardPointAndRoiBounds() {
  Config config = TestConfig();
  config.max_voxel_snapshot_points = 2U;
  config.voxel_snapshot_radius_m = 3.0F;
  config.voxel_snapshot_min_z_from_sensor_m = -1.0F;
  config.voxel_snapshot_max_z_from_sensor_m = 1.0F;
  LiveMapEngine engine(config);
  engine.Start();
  assert(engine.Submit(MakeObservation(
      1U,
      1U,
      0.0,
      0.0,
      0.0,
      {
          1.0F, 0.0F, 0.0F,
          1.5F, 0.0F, 0.0F,
          2.0F, 0.0F, 0.0F,
          0.5F, 0.0F, 2.0F,
      })).accepted());
  assert(engine.WaitUntilProcessed(1U, 1U, std::chrono::seconds(2)));
  const auto snapshot = engine.GetSnapshot();
  const auto state = engine.GetState();
  assert(snapshot.voxel_cloud.point_count == 2U);
  assert(state.voxel_points == 2U);
  assert(state.voxel_cells == 3U);
  assert(state.voxel_snapshot_omitted_cells == 1U);
  engine.Stop();
}

void TestSurfaceRetentionAndCapacityRecovery() {
  Config config = TestConfig();
  config.voxel = Config{}.voxel;
  config.voxel.max_voxels = 2U;
  config.voxel_snapshot_radius_m = 3.0F;
  LiveMapEngine engine(config);
  engine.Start();
  assert(engine.Submit(MakeObservation(1U, 1U, 0, 0, 0,
      {1.0F, 0.0F, -0.4F, 1.5F, 0.0F, -0.4F, 2.0F, 0.0F, -0.4F})).accepted());
  assert(engine.WaitUntilProcessed(1U, 1U, std::chrono::seconds(2)));
  assert(engine.GetState().capacity_limited);
  // Several maintenance ticks must not erase single-hit observed surfaces.
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  assert(engine.GetState().voxel_cells == 2U);
  assert(engine.GetState().capacity_limited);
  // Fully range-filtered observations do not prove geometry recovered.
  assert(engine.Submit(MakeObservation(1U, 2U, 0, 0, 0, {100, 0, 0})).accepted());
  assert(engine.WaitUntilProcessed(1U, 2U, std::chrono::seconds(2)));
  assert(engine.GetState().capacity_limited);
  assert(engine.Submit(MakeObservation(1U, 3U, 10, 0, 0,
      {1.0F, 0.0F, -0.4F})).accepted());
  assert(engine.WaitUntilProcessed(1U, 3U, std::chrono::seconds(2)));
  auto state = engine.GetState();
  assert(!state.capacity_limited);
  assert(state.voxel_capacity_rejections == 1U);
  auto snapshot = engine.GetSnapshot();
  assert(snapshot.voxel_cloud.point_count == 1U);
  assert(snapshot.voxel_cloud.x.front() > 10.0F);
  // An old cell outside the window must not reappear when revisiting it.
  assert(engine.Submit(MakeObservation(1U, 4U, 0, 0, 0,
      {0.5F, 0.0F, -0.4F})).accepted());
  assert(engine.WaitUntilProcessed(1U, 4U, std::chrono::seconds(2)));
  snapshot = engine.GetSnapshot();
  assert(snapshot.voxel_cloud.point_count == 1U);
  assert(snapshot.voxel_cloud.x.front() < 0.6F);
  engine.Stop();
}

void TestColumnCarvingDoesNotClearAdjacentFloorHeight() {
  Config config = TestConfig();
  config.voxel.column_carving = true;
  config.column_carving_min_height_from_sensor_m = -0.7F;
  config.column_carving_max_height_from_sensor_m = 1.8F;
  LiveMapEngine engine(config);
  engine.Start();
  assert(engine.Submit(MakeObservation(
      1U, 1U, 0.0, 0.0, 0.0, {1.0F, 0.0F, 3.0F})).accepted());
  assert(engine.WaitUntilProcessed(1U, 1U, std::chrono::seconds(2)));
  assert(engine.Submit(MakeObservation(
      1U, 2U, 0.0, 0.0, 0.0, {1.0F, 0.0F, 0.0F})).accepted());
  assert(engine.WaitUntilProcessed(1U, 2U, std::chrono::seconds(2)));

  const auto snapshot = engine.GetSnapshot();
  bool saw_current_floor = false;
  bool saw_adjacent_floor = false;
  for (std::size_t index = 0U;
       index < snapshot.voxel_cloud.point_count;
       ++index) {
    saw_current_floor =
        saw_current_floor || snapshot.voxel_cloud.z[index] < 1.0F;
    saw_adjacent_floor =
        saw_adjacent_floor || snapshot.voxel_cloud.z[index] > 2.5F;
  }
  assert(saw_current_floor);
  assert(saw_adjacent_floor);
  assert(engine.GetState().voxel_cells == 2U);
  engine.Stop();
}

void TestSurfaceAndAccumulatedHitsDoNotClearUnobservedHeights() {
  // A return in the same XY cell does not observe the lower surface. Cover
  // returns both inside and above the height band used by column carving.
  for (const float upper_z : {1.2F, 2.2F}) {
    Config config = TestConfig();
    config.voxel.voxel_size_m = 0.05F;
    config.occupancy.size_z = 16;
    Config carved_config = config;
    carved_config.voxel.column_carving = true;
    LiveMapEngine engine(config);
    LiveMapEngine carved_engine(carved_config);
    engine.Start();
    carved_engine.Start();
    for (const auto& observation : {
             MakeObservation(1U, 1U, 0.0, 0.0, 0.0, {1.0F, 0.0F, -0.4F}),
             MakeObservation(1U, 2U, 0.0, 0.0, 0.0, {1.0F, 0.0F, upper_z})}) {
      assert(engine.Submit(observation).accepted());
      assert(carved_engine.Submit(observation).accepted());
      assert(engine.WaitUntilProcessed(
          1U, observation.sequence, std::chrono::seconds(2)));
      assert(carved_engine.WaitUntilProcessed(
          1U, observation.sequence, std::chrono::seconds(2)));
    }

    const auto snapshot = engine.GetSnapshot();
    const auto carved = carved_engine.GetSnapshot();
    assert(snapshot.voxel_cloud.point_count == 2U);
    assert(std::any_of(snapshot.voxel_cloud.z.begin(),
                       snapshot.voxel_cloud.z.end(),
                       [](float z) { return z < 0.0F; }));
    assert(carved.voxel_cloud.point_count == 1U);
    assert(carved.voxel_cloud.z.front() > 1.0F);

    // Surface retention must not change the independent ray occupancy.
    assert(snapshot.collision.occupied_cells > 0U);
    assert(snapshot.collision.occupied_bits == carved.collision.occupied_bits);
    assert(snapshot.occupancy.data == carved.occupancy.data);
    assert(snapshot.accumulated_cloud.ix == carved.accumulated_cloud.ix);
    assert(snapshot.accumulated_cloud.iy == carved.accumulated_cloud.iy);
    assert(snapshot.accumulated_cloud.iz == carved.accumulated_cloud.iz);
    assert(snapshot.accumulated_cloud.occupancy_probability ==
           carved.accumulated_cloud.occupancy_probability);
    const auto has_accumulated_hit = [](const auto& cloud, const auto& height) {
      for (std::size_t index = 0U; index < cloud.Size(); ++index) {
        if (cloud.hit_count[index] > 0U && height(cloud.center_z_m[index])) {
          return true;
        }
      }
      return false;
    };
    assert(has_accumulated_hit(
        snapshot.accumulated_cloud, [](float z) { return z < 0.0F; }));
    assert(has_accumulated_hit(
        snapshot.accumulated_cloud, [](float z) { return z > 1.0F; }));
    engine.Stop();
    carved_engine.Stop();
  }
}

void TestRayClearedSurfaceDoesNotLeaveGhosts() {
  Config config = TestConfig();
  LiveMapEngine engine(config);
  engine.Start();
  const auto submit = [&](std::uint64_t seq, const std::vector<float>& points) {
    assert(engine.Submit(MakeObservation(1U, seq, 0, 0, 0, points)).accepted());
    assert(engine.WaitUntilProcessed(1U, seq, std::chrono::seconds(2)));
  };
  submit(1U, {1.25F, .25F, .25F, 1.25F, .25F, -.25F, 1.25F, .25F, 2.25F});
  for (std::uint64_t seq = 2; seq <= 6; ++seq) {
    submit(seq, {2.75F, .25F, .25F});
  }
  const auto cloud = engine.GetSnapshot().voxel_cloud;
  bool ghost = false, floor = false, upper = false, endpoint = false;
  for (std::size_t i = 0; i < cloud.point_count; ++i) {
    ghost |= cloud.x[i] < 1.5F && cloud.z[i] > 0 && cloud.z[i] < .5F;
    floor |= cloud.z[i] < 0;
    upper |= cloud.z[i] > 2;
    endpoint |= cloud.x[i] > 2.5F;
  }
  assert(!ghost);
  assert(floor && upper && endpoint);
  // A new return inside old free space stays until a later ray clears it.
  submit(7U, {1.25F, .25F, .25F});
  submit(8U, {1.25F, .25F, 2.25F});
  const auto reoccupied = engine.GetSnapshot().voxel_cloud;
  bool new_hit = false;
  for (std::size_t i = 0; i < reoccupied.point_count; ++i) {
    new_hit |= reoccupied.x[i] < 1.5F && reoccupied.z[i] > 0 && reoccupied.z[i] < .5F;
  }
  assert(new_hit);
  engine.Stop();
}

void TestRuntimeMapCapacityLimitsFailClosed() {
  Config voxel_config = TestConfig();
  voxel_config.voxel.max_voxels = 2U;
  LiveMapEngine voxel_engine(voxel_config);
  voxel_engine.Start();
  assert(voxel_engine.Submit(MakeObservation(
      1U,
      1U,
      0.0,
      0.0,
      0.0,
      {
          1.0F, 0.0F, 0.0F,
          2.0F, 0.0F, 0.0F,
          3.0F, 0.0F, 0.0F,
      })).accepted());
  assert(voxel_engine.WaitUntilProcessed(
      1U, 1U, std::chrono::seconds(2)));
  auto state = voxel_engine.GetState();
  assert(state.voxel_cells == 2U);
  assert(state.voxel_capacity_rejections == 1U);
  assert(state.capacity_limited);
  voxel_engine.Stop();

  Config accumulated_config = TestConfig();
  accumulated_config.accumulated.max_runtime_cells = 2U;
  accumulated_config.accumulated.max_runtime_blocks = 2U;
  LiveMapEngine accumulated_engine(accumulated_config);
  accumulated_engine.Start();
  assert(accumulated_engine.Submit(MakeObservation(
      1U, 1U, 0.0, 0.0, 0.0, {2.0F, 0.0F, 0.0F})).accepted());
  assert(accumulated_engine.WaitUntilProcessed(
      1U, 1U, std::chrono::seconds(2)));
  state = accumulated_engine.GetState();
  // A ray that cannot fit is rejected atomically. Publishing only its misses
  // would manufacture free space without the corresponding occupied hit.
  assert(state.accumulated_cells == 0U);
  assert(state.accumulated_capacity_rejections > 0U);
  assert(state.capacity_limited);
  accumulated_engine.Stop();
}

void TestCollisionSnapshotCompletenessAndAabb() {
  Config complete_config = TestConfig();
  LiveMapEngine complete_engine(complete_config);
  complete_engine.Start();
  assert(complete_engine.Submit(MakeObservation(
      1U,
      1U,
      0.0,
      0.0,
      0.0,
      {1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F})).accepted());
  assert(complete_engine.WaitUntilProcessed(
      1U, 1U, std::chrono::seconds(2)));
  auto snapshot = complete_engine.GetSnapshot();
  const auto first_stamp = snapshot.stamp_ns;
  assert(snapshot.collision.complete);
  assert(snapshot.collision.occupied_cells == 2U);
  const auto collision_generation = snapshot.collision.generation;
  assert(collision_generation > 0U);
  assert(snapshot.collision.size_x == complete_config.occupancy.size_x);
  assert(snapshot.collision.size_y == complete_config.occupancy.size_y);
  assert(snapshot.collision.size_z == complete_config.occupancy.size_z);
  assert(snapshot.collision.occupied_bits.size() ==
         (static_cast<std::size_t>(snapshot.collision.size_x) *
              static_cast<std::size_t>(snapshot.collision.size_y) *
              static_cast<std::size_t>(snapshot.collision.size_z) +
          7U) /
             8U);
  assert(std::fabs(
      snapshot.collision.max_x_m - snapshot.collision.min_x_m -
      complete_config.occupancy.size_x *
          complete_config.occupancy.resolution_m) < 1.0e-5F);
  assert(std::fabs(
      snapshot.collision.max_y_m - snapshot.collision.min_y_m -
      complete_config.occupancy.size_y *
          complete_config.occupancy.resolution_m) < 1.0e-5F);
  assert(std::fabs(
      snapshot.collision.max_z_m - snapshot.collision.min_z_m -
      complete_config.occupancy.size_z *
          complete_config.occupancy.resolution_m) < 1.0e-5F);
  assert(!complete_engine.GetState().capacity_limited);
  assert(complete_engine.GetState().collision_snapshot_builds == 1U);

  assert(complete_engine.Submit(MakeObservation(
      1U,
      2U,
      0.0,
      0.0,
      0.0,
      {1.0F, 0.0F, 0.0F, 0.0F, 1.0F, 0.0F})).accepted());
  assert(complete_engine.WaitUntilProcessed(
      1U, 2U, std::chrono::seconds(2)));
  snapshot = complete_engine.GetSnapshot();
  assert(snapshot.collision.generation == collision_generation);
  assert(snapshot.sequence == 2U);
  assert(snapshot.stamp_ns >= first_stamp);
  assert(complete_engine.GetState().collision_snapshot_builds == 1U);

  // New occupancy must invalidate the cached bitmap.
  assert(complete_engine.Submit(MakeObservation(
      1U, 3U, 0.0, 0.0, 0.0, {-1.0F, 0.0F, 0.0F})).accepted());
  assert(complete_engine.WaitUntilProcessed(1U, 3U, std::chrono::seconds(2)));
  snapshot = complete_engine.GetSnapshot();
  assert(snapshot.collision.generation > collision_generation);
  assert(snapshot.collision.occupied_cells == 3U);
  assert(complete_engine.GetState().collision_snapshot_builds == 2U);

  // A new epoch cannot reuse the old epoch's bitmap, even if generation repeats.
  assert(complete_engine.Submit(MakeObservation(
      2U, 1U, 0.0, 0.0, 0.0, {0.0F, -1.0F, 0.0F})).accepted());
  assert(complete_engine.WaitUntilProcessed(2U, 1U, std::chrono::seconds(2)));
  snapshot = complete_engine.GetSnapshot();
  assert(snapshot.reset_epoch == 2U);
  assert(snapshot.collision.occupied_cells == 1U);
  assert(complete_engine.GetState().collision_snapshot_builds == 3U);

  const auto previous_min_x = snapshot.collision.min_x_m;
  assert(complete_engine.Submit(MakeObservation(
      2U, 2U, 3.0, 0.0, 0.0, {1.0F, 0.0F, 0.0F})).accepted());
  assert(complete_engine.WaitUntilProcessed(2U, 2U, std::chrono::seconds(2)));
  snapshot = complete_engine.GetSnapshot();
  assert(snapshot.collision.min_x_m > previous_min_x);
  assert(complete_engine.GetState().collision_snapshot_builds == 4U);
  complete_engine.Stop();
}

void TestCollisionSnapshotKeepsNearbyGroundInNearbyCells() {
  Config config;
  config.max_points_per_observation = 1000U;
  config.min_range_m = 0.0F;
  config.max_range_m = 12.0F;
  config.accumulated_decay_factor = 1.0F;
  LiveMapEngine engine(config);
  engine.Start();

  std::vector<float> ground;
  for (int ix = -5; ix <= 20; ++ix) {
    for (int iy = -9; iy <= 9; ++iy) {
      ground.push_back(static_cast<float>(ix) * 0.2F);
      ground.push_back(static_cast<float>(iy) * 0.2F);
      ground.push_back(-0.48F);
    }
  }
  auto observation = MakeObservation(1U, 1U, 0.0, 0.0, 0.0, ground);
  observation.map_sensor.z = 0.48;
  observation.sensor_origin_z_m = 0.48F;
  assert(engine.Submit(std::move(observation)).accepted());
  assert(engine.WaitUntilProcessed(1U, 1U, std::chrono::seconds(2)));
  observation = MakeObservation(1U, 2U, 0.0, 0.0, 0.0, ground);
  observation.map_sensor.z = 0.48;
  observation.sensor_origin_z_m = 0.48F;
  assert(engine.Submit(std::move(observation)).accepted());
  assert(engine.WaitUntilProcessed(1U, 2U, std::chrono::seconds(2)));

  const auto snapshot = engine.GetSnapshot();
  assert(snapshot.collision.complete);
  assert(snapshot.collision.occupied_cells > 0U);
  assert(snapshot.live_cloud.point_count == ground.size() / 3U);
  for (std::size_t index = 0U; index < snapshot.live_cloud.point_count; ++index) {
    const std::size_t offset = index * 3U;
    assert(snapshot.live_cloud.interleaved[offset] >= -1.01F &&
           snapshot.live_cloud.interleaved[offset] <= 4.01F);
    assert(snapshot.live_cloud.interleaved[offset + 1U] >= -1.81F &&
           snapshot.live_cloud.interleaved[offset + 1U] <= 1.81F);
    assert(std::fabs(snapshot.live_cloud.interleaved[offset + 2U]) < 1.0e-4F);
  }
  const std::size_t plane = static_cast<std::size_t>(snapshot.collision.size_x) *
                            static_cast<std::size_t>(snapshot.collision.size_y);
  for (std::size_t index = 0U;
       index < plane * static_cast<std::size_t>(snapshot.collision.size_z); ++index) {
    if ((snapshot.collision.occupied_bits[index / 8U] &
         static_cast<std::uint8_t>(1U << (index % 8U))) == 0U) {
      continue;
    }
    const std::size_t z_index = index / plane;
    const std::size_t remainder = index % plane;
    const std::size_t y_index = remainder / static_cast<std::size_t>(snapshot.collision.size_x);
    const std::size_t x_index = remainder % static_cast<std::size_t>(snapshot.collision.size_x);
    const float x = snapshot.collision.min_x_m +
                    (static_cast<float>(x_index) + 0.5F) * snapshot.collision.resolution_m;
    const float y = snapshot.collision.min_y_m +
                    (static_cast<float>(y_index) + 0.5F) * snapshot.collision.resolution_m;
    const float z = snapshot.collision.min_z_m +
                    (static_cast<float>(z_index) + 0.5F) * snapshot.collision.resolution_m;
    assert(x >= -1.5F && x <= 4.5F);
    assert(y >= -2.25F && y <= 2.25F);
    assert(z >= -0.25F && z <= 0.5F);
  }
  engine.Stop();
}

void TestRealtimeAndCompleteSnapshotsAreBuiltOnDemand() {
  LiveMapEngine engine(TestConfig());
  engine.Start();
  assert(engine.Submit(MakeObservation(
      1U, 1U, 0.0, 0.0, 0.0, {1.0F, 0.0F, 0.0F})).accepted());
  assert(engine.WaitUntilProcessed(1U, 1U, std::chrono::seconds(2)));

  auto state = engine.GetState();
  assert(state.process_timing.samples == 1U);
  assert(state.process_timing.last_ms > 0.0);
  assert(state.process_timing.max_sequence == 1U);
  assert(state.process_timing.max_generation == state.generation);
  assert(state.occupancy_update_timing.samples == state.processed_observations);
  assert(state.occupancy_update_timing.last_ms <= state.process_timing.last_ms);
  assert(state.realtime_snapshot_builds == 0U);
  assert(state.complete_snapshot_builds == 0U);
  assert(state.realtime_snapshot_generation == 0U);
  assert(state.complete_snapshot_generation == 0U);

  const auto realtime = engine.GetView(SnapshotDetail::kRealtime);
  assert(realtime.state.view_timing.samples == 1U);
  assert(realtime.state.view_timing.last_ms > 0.0);
  assert(realtime.state.collision_build_timing.samples == 1U);
  assert(realtime.snapshot.generation == state.generation);
  assert(realtime.snapshot.voxel_cloud.point_count == 1U);
  assert(realtime.snapshot.collision.occupied_cells == 1U);
  assert(realtime.snapshot.accumulated_cloud.Size() == 0U);
  assert(realtime.snapshot.occupancy.empty());
  assert(realtime.snapshot.elevation.valid.empty());
  assert(realtime.snapshot.esdf.distance.empty());
  assert(realtime.state.realtime_snapshot_builds == 1U);
  assert(realtime.state.complete_snapshot_builds == 0U);
  assert(
      realtime.state.realtime_snapshot_generation ==
      realtime.state.generation);
  assert(realtime.state.complete_snapshot_generation == 0U);

  const auto repeated_realtime = engine.GetView(SnapshotDetail::kRealtime);
  assert(repeated_realtime.state.view_timing.samples == 2U);
  assert(repeated_realtime.state.collision_build_timing.samples == 1U);
  assert(repeated_realtime.state.realtime_snapshot_builds == 1U);
  assert(repeated_realtime.state.complete_snapshot_builds == 0U);

  const auto complete = engine.GetView(SnapshotDetail::kComplete);
  assert(complete.snapshot.generation == realtime.snapshot.generation);
  assert(complete.snapshot.accumulated_cloud.Size() > 0U);
  assert(!complete.snapshot.occupancy.empty());
  assert(!complete.snapshot.esdf.distance.empty());
  assert(complete.state.realtime_snapshot_builds == 1U);
  assert(complete.state.complete_snapshot_builds == 1U);
  assert(
      complete.state.complete_snapshot_generation ==
      complete.state.generation);

  const auto repeated_complete = engine.GetView(SnapshotDetail::kComplete);
  assert(repeated_complete.state.realtime_snapshot_builds == 1U);
  assert(repeated_complete.state.complete_snapshot_builds == 1U);

  assert(engine.Submit(MakeObservation(
      1U, 2U, 0.0, 0.0, 0.0, {2.0F, 0.0F, 0.0F})).accepted());
  assert(engine.WaitUntilProcessed(1U, 2U, std::chrono::seconds(2)));
  state = engine.GetState();
  assert(state.generation > complete.state.generation);
  assert(state.realtime_snapshot_builds == 1U);
  assert(state.complete_snapshot_builds == 1U);
  assert(state.realtime_snapshot_generation < state.generation);
  assert(state.complete_snapshot_generation < state.generation);

  const auto next_realtime = engine.GetView(SnapshotDetail::kRealtime);
  assert(next_realtime.state.realtime_snapshot_builds == 2U);
  assert(next_realtime.state.complete_snapshot_builds == 1U);
  assert(next_realtime.snapshot.occupancy.empty());
  engine.Stop();
}

void TestCollisionOnlyRuntimeSkipsExtendedLayers() {
  Config config = TestConfig();
  config.build_extended_layers = false;
  LiveMapEngine engine(config);
  engine.Start();
  assert(engine.Submit(MakeObservation(
      1U, 1U, 0.0, 0.0, 0.0, {1.0F, 0.0F, 0.0F})).accepted());
  assert(engine.WaitUntilProcessed(1U, 1U, std::chrono::seconds(2)));

  const auto realtime = engine.GetView(SnapshotDetail::kRealtime);
  assert(realtime.snapshot.live_cloud.point_count == 1U);
  assert(realtime.snapshot.collision.complete);
  assert(realtime.snapshot.collision.occupied_cells == 1U);
  assert(realtime.snapshot.voxel_cloud.point_count == 0U);

  const auto complete = engine.GetView(SnapshotDetail::kComplete);
  assert(complete.snapshot.accumulated_cloud.Size() == 0U);
  assert(complete.snapshot.occupancy.empty());
  assert(complete.snapshot.elevation.valid.empty());
  assert(complete.snapshot.esdf.distance.empty());
  assert(complete.state.voxel_cells == 0U);
  assert(complete.state.accumulated_cells == 0U);
  engine.Stop();
}

void TestDisabledLocalCollisionSkipsOccupancyAndCollisionLayer() {
  // Control-mode mapd (no extended layers, no local_collision) skips occupancy
  // updates and inflated collision snapshots while remaining live and ready.
  {
    Config config = TestConfig();
    config.build_extended_layers = false;
    config.publish_local_collision = false;
    LiveMapEngine engine(config);
    engine.Start();
    assert(engine.Submit(MakeObservation(
        1U, 1U, 0.0, 0.0, 0.0, {1.0F, 0.0F, 0.0F})).accepted());
    assert(engine.WaitUntilProcessed(1U, 1U, std::chrono::seconds(2)));

    const auto realtime = engine.GetView(SnapshotDetail::kRealtime);
    assert(realtime.state.live);
    assert(!realtime.state.extended_layers_enabled);
    assert(!realtime.state.local_collision_enabled);
    assert(!realtime.state.capacity_limited);
    assert(realtime.state.occupancy_update_timing.samples == 0U);
    assert(realtime.state.collision_build_timing.samples == 0U);
    assert(realtime.state.collision_snapshot_builds == 0U);
    assert(!realtime.snapshot.collision.complete);
    assert(realtime.snapshot.collision.occupied_bits.empty());
    assert(realtime.snapshot.live_cloud.point_count == 1U);

    const auto complete = engine.GetView(SnapshotDetail::kComplete);
    assert(!complete.state.capacity_limited);
    assert(complete.snapshot.occupancy.empty());
    assert(complete.snapshot.collision.occupied_bits.empty());
    engine.Stop();
  }

  // Mapping-mode mapd (extended layers on, local_collision off) still updates
  // occupancy for 2D projections and voxel clearing without building the
  // inflated 3D collision bitmap.
  {
    Config config = TestConfig();
    config.build_extended_layers = true;
    config.publish_local_collision = false;
    LiveMapEngine engine(config);
    engine.Start();
    assert(engine.Submit(MakeObservation(
        1U, 1U, 0.0, 0.0, 0.0, {1.0F, 0.0F, 0.0F})).accepted());
    assert(engine.WaitUntilProcessed(1U, 1U, std::chrono::seconds(2)));

    const auto complete = engine.GetView(SnapshotDetail::kComplete);
    assert(complete.state.live);
    assert(complete.state.extended_layers_enabled);
    assert(!complete.state.local_collision_enabled);
    assert(!complete.state.capacity_limited);
    assert(complete.state.occupancy_update_timing.samples == 1U);
    assert(complete.state.collision_build_timing.samples == 0U);
    assert(complete.state.collision_snapshot_builds == 0U);
    assert(complete.snapshot.collision.occupied_bits.empty());
    assert(!complete.snapshot.occupancy.empty());
    assert(complete.snapshot.voxel_cloud.point_count == 1U);
    engine.Stop();
  }
}

void TestDefaultOccupancyDoesNotDecayOutsideOfficialRayUpdates() {
  Config config;
  assert(config.occupancy.decay_after_ns == 0);
}

void TestOccupancyProjectionUsesPhysicalSensorHeight() {
  Config config = TestConfig();
  config.occupancy_min_height_from_sensor_m = -0.3F;
  config.occupancy_max_height_from_sensor_m = 0.3F;
  LiveMapEngine engine(config);
  engine.Start();

  auto observation = MakeObservation(
      1U, 1U, 0.0, 0.0, 0.0, {0.5F, 0.0F, 1.0F});
  observation.map_sensor.z = 0.0;
  observation.sensor_origin_z_m = 1.0F;
  assert(engine.Submit(std::move(observation)).accepted());
  assert(engine.WaitUntilProcessed(1U, 1U, std::chrono::seconds(2)));

  const auto snapshot = engine.GetSnapshot();
  assert(snapshot.sensor_origin_z_m == 1.0F);
  assert(std::find(snapshot.occupancy.data.begin(), snapshot.occupancy.data.end(),
                   100.0F) != snapshot.occupancy.data.end());
  engine.Stop();
}

void TestOccupancyKeepsDoublePrecisionThroughPoseTransform() {
  Config config = TestConfig();
  LiveMapEngine engine(config);
  engine.Start();

  auto observation = MakeObservation(
      1U, 1U, 0.09999998, 0.0, 0.0, {0.4F, 0.0F, 0.0F});
  observation.sensor_origin_x_m = 0.09999998F;
  assert(engine.Submit(std::move(observation)).accepted());
  assert(engine.WaitUntilProcessed(1U, 1U, std::chrono::seconds(2)));

  const auto collision = engine.GetView(SnapshotDetail::kRealtime).snapshot.collision;
  const auto occupied = [&collision](int x, int y, int z) {
    const std::size_t linear =
        (static_cast<std::size_t>(z) * static_cast<std::size_t>(collision.size_y) +
         static_cast<std::size_t>(y)) *
            static_cast<std::size_t>(collision.size_x) +
        static_cast<std::size_t>(x);
    return (collision.occupied_bits[linear / 8U] &
            static_cast<std::uint8_t>(1U << (linear % 8U))) != 0U;
  };
  assert(occupied(8, 8, 4));
  assert(!occupied(9, 8, 4));
  engine.Stop();
}

void TestSavedMapDoesNotSeedLiveCollision() {
  const auto directory = std::filesystem::temp_directory_path() /
      ("lingtu-reference-" + std::to_string(WallTimeNs()));
  std::filesystem::create_directories(directory / "patches");
  std::ofstream(directory / "scan_origin.txt") << "lidar_origin_in_patch 0 0 0\n";
  std::ofstream(directory / ".content_epoch") << "101\n";
  std::ofstream(directory / "poses.txt") << "0.pcd 0 0 0 1 0 0 0\n";
  std::string error;
  assert(lingtu::maps::WriteBinaryXyzPcd(directory / "patches/0.pcd",
      {{1.25F,.25F,-.75F}}, &error));
  assert(lingtu::maps::WriteBinaryXyzPcd(directory / "map.pcd",
      {{1.25F,.25F,-.75F}}, &error));
  auto config = TestConfig();
  config.build_extended_layers = false;
  LiveMapEngine engine(config);
  lingtu::maps::mapd::MapIdentity identity;
  identity.present = true;
  identity.map_id = "room";
  identity.content_epoch = 101;
  identity.frame_id = "map";
  engine.SetReferenceMap(identity);
  engine.Start();
  const auto observation = [](std::uint64_t epoch, std::uint64_t sequence) {
    auto value = MakeObservation(epoch,sequence,0,0,0,{-1.25F,.25F,.25F});
    value.reference_map_id = "room";
    value.reference_map_content_epoch = 101;
    return value;
  };
  auto wrong = observation(1,1);
  wrong.reference_map_content_epoch = 100;
  assert(engine.Submit(wrong).accepted());
  assert(!engine.WaitUntilProcessed(1,1,std::chrono::milliseconds(80)));
  assert(engine.GetSnapshot().sequence == 0);
  assert(engine.Submit(observation(1,2)).accepted());
  assert(engine.WaitUntilProcessed(1,2,std::chrono::seconds(2)));
  const auto historical_hit = [](const auto& snapshot) {
    const auto& c = snapshot.collision;
    const int x = int(std::floor((1.25-c.min_x_m)/c.resolution_m));
    const int y = int(std::floor((.25-c.min_y_m)/c.resolution_m));
    const int z = int(std::floor((-.75-c.min_z_m)/c.resolution_m));
    const auto i = (std::size_t(z)*c.size_y+y)*c.size_x+x;
    return (c.measured_occupied_bits[i/8] & (1U<<(i%8))) != 0;
  };
  assert(!historical_hit(engine.GetSnapshot()));
  assert(engine.Submit(observation(2,1)).accepted());
  assert(engine.WaitUntilProcessed(2,1,std::chrono::seconds(2)));
  assert(!historical_hit(engine.GetSnapshot()));
  // Saved scan files do not participate in local collision, even on reset.
  std::ofstream(directory / "poses.txt",std::ios::app) << "missing.pcd 0 0 0 1 0 0 0\n";
  assert(engine.Submit(observation(3,1)).accepted());
  assert(engine.WaitUntilProcessed(3,1,std::chrono::seconds(2)));
  assert(!historical_hit(engine.GetSnapshot()));
  assert(engine.GetState().last_error.empty());
  // The same coordinate must block when a live scan actually hits it.
  auto live_hit = observation(3,2);
  live_hit.scan.interleaved = {1.25F,.25F,-.75F};
  assert(engine.Submit(live_hit).accepted());
  assert(engine.WaitUntilProcessed(3,2,std::chrono::seconds(2)));
  assert(historical_hit(engine.GetSnapshot()));
  // A new mapping session must not use the previously selected saved map.
  auto mapping = MakeObservation(4,1,0,0,0,{-1.25F,.25F,.25F});
  mapping.pose_state = "MAPPING";
  assert(engine.Submit(mapping).accepted());
  assert(engine.WaitUntilProcessed(4,1,std::chrono::seconds(2)));
  assert(!historical_hit(engine.GetSnapshot()));
  engine.SetReferenceMap({});
  assert(!engine.GetState().live);
  assert(engine.Submit(observation(4,2)).accepted());
  assert(engine.WaitUntilProcessed(4,2,std::chrono::seconds(2)));
  assert(!historical_hit(engine.GetSnapshot()));
  engine.Stop();
  std::filesystem::remove_all(directory);
}

}  // namespace

void TestCorrectedGeometryReplacesHistoryAndRequiresFreshScan() {
  using lingtu::maps::mapd::GeometrySnapshot;
  const auto directory =
      std::filesystem::temp_directory_path() / ("lingtu-geometry-" + std::to_string(WallTimeNs()));
  std::filesystem::create_directories(directory / "patches");
  std::ofstream(directory / "scan_origin.txt") << "lidar_origin_in_patch 1.25 .25 .25\n";
  std::string error;
  for (const auto *name : {"a.pcd", "b.pcd"})
    assert(lingtu::maps::WriteBinaryXyzPcd(directory / "patches" / name, {{3.25F, .25F, .25F}},
                                           &error));
  std::ofstream(directory / "poses.txt") << "a.pcd 0 0 0 1 0 0 0\nb.pcd 4 0 0 1 0 0 0\n";
  auto config = TestConfig();
  config.occupancy_update_period = std::chrono::milliseconds(5);
  LiveMapEngine engine(config);
  engine.Start();
  assert(engine.Submit(MakeObservation(101, 1, 0, 0, 0, {3.25F, .25F, .25F})).accepted());
  assert(engine.WaitUntilProcessed(101, 1, std::chrono::seconds(2)));
  const auto await_ack = [&](std::uint64_t revision) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    do {
      for (const auto &ack : engine.TakeGeometryAcks()) {
        assert(ack.success);
        if (ack.graph_revision == revision)
          return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    } while (std::chrono::steady_clock::now() < deadline);
    assert(false && "geometry installation timeout");
  };
  GeometrySnapshot geometry{101, 1, 1, "map", directory.string(), 2};
  assert(engine.SubmitGeometry(geometry).accepted());
  await_ack(1);
  const auto has = [](const auto &snapshot, float x, float y) {
    const auto &cells = snapshot.accumulated_cloud;
    for (std::size_t i = 0; i < cells.Size(); ++i)
      if (std::abs(cells.center_x_m[i] - x) < .01F && std::abs(cells.center_y_m[i] - y) < .01F)
        return true;
    return false;
  };
  assert(has(engine.GetSnapshot(), 3.25F, .25F));
  assert(has(engine.GetSnapshot(), 7.25F, .25F));
  // Independent historical pose changes cannot be represented by a rigid map shift.
  std::ofstream(directory / "poses.txt") << "a.pcd 0 8 0 0 0 0 1\nb.pcd 8 0 0 1 0 0 0\n";
  geometry.graph_revision = 2;
  assert(engine.Submit(MakeObservation(101, 2, 0, 0, 0, {2.25F, .25F, .25F})).accepted());
  const auto before = engine.GetState().generation;
  assert(engine.SubmitGeometry(geometry).accepted());
  await_ack(2);
  const auto view = engine.GetView();
  assert(view.state.generation > before);
  assert(view.state.generation == view.snapshot.generation);
  assert(!view.state.live && view.state.voxel_cells == 0);
  assert(view.snapshot.live_cloud.point_count == 0);
  assert(view.snapshot.collision.occupied_cells == 0);
  assert(!has(view.snapshot, 3.25F, .25F));
  assert(!has(view.snapshot, 7.25F, .25F));
  assert(has(view.snapshot, -3.25F, 7.75F));
  assert(has(view.snapshot, 11.25F, .25F));
  assert(has(view.snapshot, -1.25F, 7.75F));  // rotated physical ray origin
  assert(!has(view.snapshot, -.25F, 7.75F));  // unobserved space before that origin
  assert(engine.Submit(MakeObservation(101, 2, 0, 0, 0, {2.25F, .25F, .25F})).code ==
         SubmitCode::kStale);
  assert(!engine.GetState().live);
  geometry.graph_revision = 1;
  assert(engine.SubmitGeometry(geometry).code == SubmitCode::kStale);
  assert(engine.Submit(MakeObservation(101, 3, 0, 0, 0, {1.25F, .25F, .25F})).accepted());
  assert(engine.WaitUntilProcessed(101, 3, std::chrono::seconds(2)));
  assert(engine.GetState().live);
  assert(engine.GetSnapshot().collision.occupied_cells > 0);
  assert(engine.Submit(MakeObservation(102, 1, 0, 0, 0, {1.25F, .25F, .25F})).accepted());
  assert(engine.WaitUntilProcessed(102, 1, std::chrono::seconds(2)));
  assert(engine.SubmitGeometry(geometry).code == SubmitCode::kStale);
  assert(!has(engine.GetSnapshot(), -3.25F, 7.75F));
  engine.Stop();
  std::filesystem::remove_all(directory);
}

void TestGeometryBuildDoesNotBlockLiveScansAndRejectsLateEpoch() {
  const auto directory = std::filesystem::temp_directory_path() /
                         ("lingtu-geometry-background-" + std::to_string(WallTimeNs()));
  std::filesystem::create_directories(directory / "patches");
  std::ofstream(directory / "scan_origin.txt") << "lidar_origin_in_patch .25 .25 .25\n";
  std::ofstream(directory / "poses.txt") << "a.pcd 0 0 0 1 0 0 0\n";
  std::string error;
  // Use enough rays so background DDA reconstruction outlasts the 20 ms concurrency probe.
  std::vector<lingtu::maps::PointXyz> points(400000, {20.25F, .25F, .25F});
  assert(lingtu::maps::WriteBinaryXyzPcd(directory / "patches/a.pcd", points, &error));
  auto config = TestConfig();
  config.occupancy_update_period = std::chrono::milliseconds(5);
  LiveMapEngine engine(config);
  engine.Start();
  assert(engine.Submit(MakeObservation(201, 1, 0, 0, 0, {1.25F, .25F, .25F})).accepted());
  assert(engine.WaitUntilProcessed(201, 1, std::chrono::seconds(2)));
  assert(engine.SubmitGeometry({201, 1, 1, "map", directory.string(), 1}).accepted());
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  assert(engine.Submit(MakeObservation(201, 2, 0, 0, 0, {4.25F, 3.25F, .25F})).accepted());
  assert(engine.WaitUntilProcessed(201, 2, std::chrono::milliseconds(500)));
  assert(engine.TakeGeometryAcks().empty());  // Local integration advances during reconstruction.
  bool applied = false;
  const auto first_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!applied && std::chrono::steady_clock::now() < first_deadline) {
    for (const auto &ack : engine.TakeGeometryAcks()) {
      assert(ack.success);
      applied = true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  assert(applied && !engine.GetState().live);
  const auto rebuilt = engine.GetSnapshot();
  bool unique_hit = false;
  for (std::size_t i = 0; i < rebuilt.accumulated_cloud.Size(); ++i)
    unique_hit |= std::abs(rebuilt.accumulated_cloud.center_x_m[i] - 4.25F) < .01F &&
                  std::abs(rebuilt.accumulated_cloud.center_y_m[i] - 3.25F) < .01F;
  assert(unique_hit);  // A one-time surface seen during reconstruction survives installation.
  assert(engine.SubmitGeometry({201, 2, 2, "map", directory.string(), 1}).accepted());
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  assert(engine.Submit(MakeObservation(202, 1, 0, 0, 0, {1.25F, .25F, .25F})).accepted());
  assert(engine.WaitUntilProcessed(202, 1, std::chrono::milliseconds(500)));
  assert(engine.GetState().live);
  const auto generation = engine.GetState().generation;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  bool rejected = false;
  while (!rejected && std::chrono::steady_clock::now() < deadline) {
    for (const auto &ack : engine.TakeGeometryAcks()) {
      assert(ack.reset_epoch == 201 && !ack.success && ack.message == "geometry_source_superseded");
      rejected = true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  // The scan's one-second freshness may expire while the old reconstruction finishes.
  assert(rejected && engine.GetState().reset_epoch == 202);
  assert(engine.GetState().generation == generation);
  engine.Stop();
  std::filesystem::remove_all(directory);
}

void TestGeometryFiltersOutOfRangeAndInactiveSavedMapReceivesTerminalAck() {
  const auto directory = std::filesystem::temp_directory_path() /
                         ("lingtu-geometry-filter-" + std::to_string(WallTimeNs()));
  std::filesystem::create_directories(directory / "patches");
  std::ofstream(directory / "scan_origin.txt") << "lidar_origin_in_patch .25 .25 .25\n";
  std::ofstream(directory / "poses.txt") << "a.pcd 0 0 0 1 0 0 0\n";
  std::string error;
  assert(lingtu::maps::WriteBinaryXyzPcd(
      directory / "patches/a.pcd",
      {{20.25F, .25F, .25F}, {.25F, 1.25F, 20.25F}, {1.25F, .25F, .25F}}, &error));
  auto config = TestConfig();
  config.max_range_m = 5;
  config.max_height_from_sensor_m = 2;
  config.occupancy_update_period = std::chrono::milliseconds(5);
  LiveMapEngine engine(config);
  engine.Start();
  lingtu::maps::mapd::MapIdentity saved;
  saved.present = true;
  saved.map_id = "old-map";
  saved.content_epoch = 1;
  engine.SetReferenceMap(saved);
  const lingtu::maps::mapd::GeometrySnapshot geometry{301, 1, 1, "map", directory.string(), 1};
  assert(engine.SubmitGeometry(geometry).code == SubmitCode::kInvalid);
  auto acks = engine.TakeGeometryAcks();
  assert(acks.size() == 1 && !acks[0].success && acks[0].message == "saved_map_active");
  auto mapping = MakeObservation(301, 1, 0, 0, 0, {1.25F, .25F, .25F});
  mapping.pose_state = "MAPPING";
  assert(engine.Submit(mapping).accepted());
  assert(engine.WaitUntilProcessed(301, 1, std::chrono::seconds(2)));
  assert(
      engine.SubmitGeometry(geometry).accepted());  // Mapping can supersede an old activated map.
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (acks.empty() || !acks.back().success) {
    acks = engine.TakeGeometryAcks();
    assert(std::chrono::steady_clock::now() < deadline);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  const auto snapshot = engine.GetSnapshot();
  for (std::size_t i = 0; i < snapshot.accumulated_cloud.Size(); ++i) {
    assert(snapshot.accumulated_cloud.center_x_m[i] < 2);
    assert(snapshot.accumulated_cloud.center_z_m[i] < 2);
  }
  engine.Stop();
  std::filesystem::remove_all(directory);
}

void TestGeometryLateReaderUsesCapturedStampAndAnchor() {
  const auto directory = std::filesystem::temp_directory_path() /
                         ("lingtu-geometry-anchor-" + std::to_string(WallTimeNs()));
  std::filesystem::create_directories(directory / "patches");
  std::ofstream(directory / "scan_origin.txt") << "lidar_origin_in_patch .25 .25 .25\n";
  std::ofstream(directory / "poses.txt") << "a.pcd 100 0 0 1 0 0 0\n";
  std::string error;
  assert(
      lingtu::maps::WriteBinaryXyzPcd(directory / "patches/a.pcd", {{1.25F, .25F, .25F}}, &error));
  auto config = TestConfig();
  config.occupancy_update_period = std::chrono::milliseconds(5);
  LiveMapEngine engine(config);
  engine.Start();
  lingtu::maps::mapd::GeometrySnapshot geometry{401, 1, 20, "map", directory.string(), 1};
  geometry.captured_stamp_ns = 123456789000LL;
  geometry.map_body.x = 100;
  geometry.sensor_origin_z_m = .25;
  assert(engine.SubmitGeometry(geometry).accepted());
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  bool applied = false;
  while (!applied) {
    for (const auto &ack : engine.TakeGeometryAcks())
      applied = ack.success;
    assert(std::chrono::steady_clock::now() < deadline);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  const auto snapshot = engine.GetSnapshot();
  assert(snapshot.stamp_ns == geometry.captured_stamp_ns && snapshot.map_sensor.x == 100);
  assert(snapshot.sensor_origin_z_m == .25 && snapshot.sequence == 20);
  assert(snapshot.accumulated_cloud.Size() > 0 && !engine.GetState().live);
  assert(snapshot.accumulated_cloud.stamp_ns == geometry.captured_stamp_ns);
  engine.Stop();
  std::filesystem::remove_all(directory);
}

void TestRecentGeometrySuffixCoversExportDelayAndFailsOnEviction() {
  const auto directory = std::filesystem::temp_directory_path() /
                         ("lingtu-geometry-recent-" + std::to_string(WallTimeNs()));
  std::filesystem::create_directories(directory / "patches");
  std::ofstream(directory / "scan_origin.txt") << "lidar_origin_in_patch .25 .25 .25\n";
  std::ofstream(directory / "poses.txt") << "a.pcd 0 0 0 1 0 0 0\n";
  std::string error;
  assert(
      lingtu::maps::WriteBinaryXyzPcd(directory / "patches/a.pcd", {{1.25F, .25F, .25F}}, &error));
  auto config = TestConfig();
  config.occupancy_update_period = std::chrono::milliseconds(5);
  LiveMapEngine engine(config);
  engine.Start();
  for (std::uint64_t seq = 1; seq <= 2; ++seq) {
    // Sequence 2 is processed before the frozen descriptor arrives.
    assert(engine.Submit(MakeObservation(501, seq, 0, 0, 0, {seq == 1 ? 1.25F : 4.25F, .25F, .25F}))
               .accepted());
    assert(engine.WaitUntilProcessed(501, seq, std::chrono::seconds(2)));
  }
  const lingtu::maps::mapd::GeometrySnapshot geometry{501, 1, 1, "map", directory.string(), 1};
  assert(engine.SubmitGeometry(geometry).accepted());
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  bool applied = false;
  while (!applied) {
    for (const auto &ack : engine.TakeGeometryAcks()) {
      assert(ack.success);
      applied = true;
    }
    assert(std::chrono::steady_clock::now() < deadline);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  const auto snapshot = engine.GetSnapshot();
  bool suffix_present = false;
  for (std::size_t i = 0; i < snapshot.accumulated_cloud.Size(); ++i)
    suffix_present |= std::abs(snapshot.accumulated_cloud.center_x_m[i] - 4.25F) < .01F;
  assert(suffix_present && !engine.GetState().live);
  std::vector<float> dense;
  for (int i = 0; i < 1000; ++i)
    dense.insert(dense.end(), {2.25F, .25F, .25F});
  for (std::uint64_t seq = 3; seq <= 7; ++seq) {
    assert(engine.Submit(MakeObservation(501, seq, 0, 0, 0, dense)).accepted());
    assert(engine.WaitUntilProcessed(501, seq, std::chrono::seconds(2)));
  }
  auto too_old = geometry;
  too_old.graph_revision = 2;
  assert(engine.SubmitGeometry(geometry).accepted());
  auto already = engine.TakeGeometryAcks();
  assert(already.size() == 1 && already[0].success && already[0].message == "already_applied");
  assert(engine.GetState().last_error.empty());
  const auto generation = engine.GetState().generation;
  assert(engine.SubmitGeometry(too_old).code == SubmitCode::kInvalid);
  auto acks = engine.TakeGeometryAcks();
  assert(acks.size() == 1 && !acks[0].success &&
         acks[0].message.find("recent processed scans unavailable") != std::string::npos);
  assert(engine.GetState().generation == generation && engine.GetState().live);
  // A duplicate failed immutable revision receives its cached terminal result.
  assert(engine.SubmitGeometry(too_old).code == SubmitCode::kInvalid);
  assert(engine.TakeGeometryAcks().size() == 1);
  assert(!engine.GetState().last_error.empty());
  engine.Stop();
  std::filesystem::remove_all(directory);
}

int main() {
  TestLiveSnapshot();
  lingtu::maps::mapd::Timing timing;
  timing.Observe(5.0, 12U, 8U);
  timing.Observe(2.0, 13U, 9U);
  assert(timing.samples == 2U && timing.last_ms == 2.0 && timing.total_ms == 7.0);
  assert(timing.max_ms == 5.0 && timing.max_sequence == 12U && timing.max_generation == 8U);
  TestRecentGeometrySuffixCoversExportDelayAndFailsOnEviction();
  TestGeometryLateReaderUsesCapturedStampAndAnchor();
  TestGeometryBuildDoesNotBlockLiveScansAndRejectsLateEpoch();
  TestGeometryFiltersOutOfRangeAndInactiveSavedMapReceivesTerminalAck();
  TestCorrectedGeometryReplacesHistoryAndRequiresFreshScan();
  TestSavedMapDoesNotSeedLiveCollision();
  TestExactPoseTransformAndDerivedLayers();
  TestScanOccupancyReceivesPointsBeforeGenericMapFilters();
  TestIdentityGateAndEpochReset();
  TestIndependentDecayWithoutNewObservations();
  TestMalformedObservationRejectedBeforeQueue();
  TestSurfaceAndAccumulatedHitsDoNotClearUnobservedHeights();
  TestUnsafePoseStateRejected();
  TestVoxelSnapshotHasHardPointAndRoiBounds();
  TestColumnCarvingDoesNotClearAdjacentFloorHeight();
  TestSurfaceRetentionAndCapacityRecovery();
  TestRuntimeMapCapacityLimitsFailClosed();
  TestRayClearedSurfaceDoesNotLeaveGhosts();
  TestCollisionSnapshotCompletenessAndAabb();
  TestCollisionSnapshotKeepsNearbyGroundInNearbyCells();
  TestRealtimeAndCompleteSnapshotsAreBuiltOnDemand();
  TestCollisionOnlyRuntimeSkipsExtendedLayers();
  TestDisabledLocalCollisionSkipsOccupancyAndCollisionLayer();
  TestDefaultOccupancyDoesNotDecayOutsideOfficialRayUpdates();
  TestOccupancyProjectionUsesPhysicalSensorHeight();
  TestOccupancyKeepsDoublePrecisionThroughPoseTransform();
  TestRegionUpdateContract();
  return 0;
}
