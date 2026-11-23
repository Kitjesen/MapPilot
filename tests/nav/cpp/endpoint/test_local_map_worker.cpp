#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <vector>

#include "app/time.hpp"
#include "collision/terrain.hpp"
#include "input/local_map_worker.hpp"
#include "input/projector.hpp"

using namespace lingtu::nav::endpoint;

namespace {

void require(bool condition, const char *message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

LocalMapResult waitForResult(LocalMapWorker &worker) {
  const auto deadline = SteadyClock::now() + std::chrono::seconds(5);
  while (SteadyClock::now() < deadline) {
    if (auto result = worker.poll()) {
      require(result->error.empty(), "local map worker processing failed");
      return std::move(*result);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  throw std::runtime_error("local map worker timed out");
}

bool waitForProjectorObstacles(InputProjector &projector, TimingDiagnostics &timing) {
  const auto deadline = SteadyClock::now() + std::chrono::seconds(5);
  while (SteadyClock::now() < deadline) {
    if (projector.pollObstacles(timing)) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return false;
}

bool occupiedAt(const LocalCollisionMap &map, double x, double y, double z) {
  const auto view = map.view();
  if (!view.valid()) {
    return false;
  }
  const int ix = static_cast<int>(std::floor((x - view.aabbMin.x) / view.resolution));
  const int iy = static_cast<int>(std::floor((y - view.aabbMin.y) / view.resolution));
  const int iz = static_cast<int>(std::floor((z - view.aabbMin.z) / view.resolution));
  if (ix < 0 || ix >= view.sizeX || iy < 0 || iy >= view.sizeY || iz < 0 || iz >= view.sizeZ) {
    return false;
  }
  const std::size_t linear =
      (static_cast<std::size_t>(iz) * static_cast<std::size_t>(view.sizeY) +
       static_cast<std::size_t>(iy)) *
          static_cast<std::size_t>(view.sizeX) +
      static_cast<std::size_t>(ix);
  return view.occupiedLinear(linear);
}

void testWorkerMapAndTerrain() {
  LocalMapWorkerConfig cfg;
  cfg.resolution_m = 0.05;
  cfg.size_x = 120;
  cfg.size_y = 120;
  cfg.size_z = 60;
  cfg.max_ray_range_m = 4.0;
  cfg.min_range_m = 0.20;
  cfg.inflation_radius_m = 0.35;
  cfg.inflate_z_min_m = -0.35;
  cfg.inflate_z_max_m = 0.25;
  cfg.roll_slide_m = 0.20;

  LocalMapWorker worker(cfg);
  std::vector<float> cloud;
  for (int ix = -8; ix <= 8; ++ix) {
    cloud.insert(cloud.end(), {ix * 0.2f, 0.0f, 0.01f, 0.0f});
  }
  cloud.insert(cloud.end(), {2.025f, 0.025f, 0.475f, 0.0f});

  worker.submit(LocalMapObservation{cloud, {0.025, 0.025, 0.525, true}, 10.0, 100.0});
  const auto res = waitForResult(worker);
  require(res.map.view().valid(), "snapshot view must be valid");
  require(res.map.complete && res.map.live, "snapshot must be complete and live");
  require(res.map.reset_epoch == 1U && res.map.generation == 1U, "initial epoch/generation");
  require(res.map.terrain != nullptr && res.map.terrain->hitBounds() != nullptr &&
              !res.map.terrain->hitBounds()->empty(),
          "hit_bounds terrain must be populated for exact body contact checks");
  require(!occupiedAt(res.map, 1.0, 0.0, 0.475), "floor must not collide at standing body height");
  require(occupiedAt(res.map, 2.025, 0.025, 0.475), "body-height obstacle must block");

  // Background ray passing through (2.025, 0.025, 0.475) clears the obstacle.
  std::vector<float> clear_cloud;
  const double z_far = 0.525 + (0.475 - 0.525) * ((3.525 - 0.025) / (2.025 - 0.025));
  clear_cloud.insert(clear_cloud.end(), {3.525f, 0.025f, static_cast<float>(z_far), 0.0f});
  for (int i = 0; i < 3; ++i) {
    worker.submit(LocalMapObservation{clear_cloud, {0.025, 0.025, 0.525, true}, 10.1 + i * 0.1,
                                      100.1 + i * 0.1});
    (void)waitForResult(worker);
  }
  worker.submit(LocalMapObservation{clear_cloud, {0.025, 0.025, 0.525, true}, 10.5, 100.5});
  const auto cleared = waitForResult(worker);
  require(!occupiedAt(cleared.map, 2.025, 0.025, 0.475),
          "background rays must clear transient obstacle");

  worker.clear();
  worker.submit(LocalMapObservation{{1.5f, 0.0f, 0.45f, 0.0f}, {0.0, 0.0, 0.50, true}, 1.0, 200.0});
  const auto after_clear = waitForResult(worker);
  require(after_clear.map.reset_epoch == 2U, "clear must advance reset_epoch");
}

void testProjectorFeedsGate() {
  EndpointState state;
  InputGateConfig gate_cfg;
  gate_cfg.require_odom = true;
  gate_cfg.require_cloud = false;
  gate_cfg.require_traversability = false;
  gate_cfg.require_localization_health = false;
  gate_cfg.require_local_collision = true;
  gate_cfg.local_collision_max_age_s = 1.0;
  InputGate gate(gate_cfg);
  TransformBuffer pose_buffer;
  TransformBuffer map_odom_buffer;

  InputConfig cfg;
  cfg.check_obstacle = true;
  LocalMapWorkerConfig local_cfg;
  local_cfg.resolution_m = 0.05;
  local_cfg.size_x = 80;
  local_cfg.size_y = 80;
  local_cfg.size_z = 40;
  cfg.local_map = local_cfg;

  InputProjector projector(state, gate, pose_buffer, map_odom_buffer, MotionLayer{}, cfg,
                           InputActions{});

  OdometrySample odom;
  odom.header = {10.0, "map"};
  odom.child_frame_id = "body";
  odom.body.translation = {0.0, 0.0, 0.45};
  odom.body.rotation = {0.0, 0.0, 0.0, 1.0};
  odom.body.valid = true;
  odom.pose.position = odom.body.translation;
  projector.projectOdometry({odom, {}}, 100.0);

  PointCloudSample cloud;
  cloud.header = {10.0, "map"};
  cloud.xyzh = {1.5f, 0.0f, 0.45f, 0.0f};
  TimingDiagnostics timing;
  projector.projectCloud({std::move(cloud), {}}, 100.0, 100.0, timing);

  require(waitForProjectorObstacles(projector, timing), "in-process local map must complete");
  require(state.local_collision_count == 1U, "local_collision_count must advance");
  require(state.local_collision_map.view().valid(), "state local_collision_map must be valid");
  const auto gate_state = projector.evaluateGate(100.1, SteadyClock::now());
  require(gate_state.ready, "input gate must become ready without mapd DDS local_collision");
}

void testClearBoxesKeepFloor() {
  LocalMapWorkerConfig cfg;
  cfg.resolution_m = 0.05;
  cfg.size_x = 120;
  cfg.size_y = 120;
  cfg.size_z = 60;
  cfg.max_ray_range_m = 5.0;
  cfg.min_range_m = 0.20;
  cfg.inflation_radius_m = 0.40;
  cfg.inflate_z_min_m = -0.35;
  cfg.inflate_z_max_m = 0.25;
  cfg.roll_slide_m = 0.20;

  LocalMapWorker worker(cfg);
  std::vector<float> frame1;
  for (int ix = -4; ix <= 12; ++ix) {
    frame1.insert(frame1.end(), {ix * 0.2f, 0.025f, 0.01f, 0.0f});
  }
  for (int iz = 0; iz < 8; ++iz) {
    frame1.insert(frame1.end(), {2.025f, 0.025f, 0.45f + iz * 0.12f, 0.0f});
  }
  worker.submit(LocalMapObservation{frame1, {0.025, 0.025, 0.50, true}, 1.0, 10.0});
  const auto res1 = waitForResult(worker);
  require(occupiedAt(res1.map, 2.025, 0.025, 0.45), "initial torso must block body height");

  // Vacated open-sky upper torso without background rays: clear box clears old wake while
  // floor stays intact and shifted live hits immediately block.
  std::vector<float> frame2;
  for (int ix = -4; ix <= 12; ++ix) {
    frame2.insert(frame2.end(), {ix * 0.2f, 0.025f, 0.01f, 0.0f});
  }
  frame2.insert(frame2.end(), {2.725f, 0.025f, 0.475f, 0.0f});
  worker.submit(LocalMapObservation{
      frame2,
      {0.025, 0.025, 0.50, true},
      1.1,
      10.1,
      {LocalMapClearBox{1.60f, -0.30f, 0.10f, 2.40f, 0.35f, 1.80f}},
  });
  const auto res2 = waitForResult(worker);
  require(!occupiedAt(res2.map, 2.025, 0.025, 0.45), "vacated wake must be cleared");
  require(occupiedAt(res2.map, 2.725, 0.025, 0.475), "live shifted hits must remain occupied");
  require(!occupiedAt(res2.map, 1.0, 0.025, 0.45), "floor must stay clear at body height");
}

void testExcludeDynamicPoints() {
  EndpointState state;
  InputGateConfig gate_cfg;
  gate_cfg.require_odom = true;
  gate_cfg.require_cloud = false;
  gate_cfg.require_traversability = false;
  gate_cfg.require_localization_health = false;
  gate_cfg.require_local_collision = true;
  gate_cfg.local_collision_max_age_s = 1.0;
  gate_cfg.cloud_max_age_s = 1.5;
  InputGate gate(gate_cfg);
  TransformBuffer pose_buffer;
  TransformBuffer map_odom_buffer;

  InputConfig cfg;
  cfg.check_obstacle = true;
  cfg.support_height_m = 0.45;
  LocalMapWorkerConfig local_cfg;
  local_cfg.resolution_m = 0.05;
  local_cfg.size_x = 160;
  local_cfg.size_y = 120;
  local_cfg.size_z = 60;
  local_cfg.max_ray_range_m = 5.0;
  local_cfg.min_range_m = 0.20;
  local_cfg.inflation_radius_m = 0.35;
  local_cfg.inflate_z_min_m = -0.35;
  local_cfg.inflate_z_max_m = 0.25;
  local_cfg.roll_slide_m = 0.20;
  cfg.local_map = local_cfg;

  InputProjector projector(state, gate, pose_buffer, map_odom_buffer, MotionLayer{}, cfg,
                           InputActions{});

  OdometrySample odom;
  odom.header = {10.0, "map"};
  odom.child_frame_id = "body";
  odom.body.translation = {0.0, 0.0, 0.45};
  odom.body.rotation = {0.0, 0.0, 0.0, 1.0};
  odom.body.valid = true;
  odom.pose.position = odom.body.translation;
  projector.projectOdometry({odom, {}}, 100.0);

  state.predicted_obstacles = {
      nav_kernel::PredictedObstacle{{2.0, 0.0, 0.80}, {2.0, 1.0, 0.80}, 0.30, 0.20, 1.40},
  };
  state.prediction_receive_s = 99.9;

  PointCloudSample cloud;
  cloud.header = {10.0, "map"};
  for (int ix = -4; ix <= 14; ++ix) {
    cloud.xyzh.insert(cloud.xyzh.end(), {ix * 0.2f, 0.025f, 0.01f, 0.0f});
  }
  for (int iz = 0; iz <= 6; ++iz) {
    cloud.xyzh.insert(cloud.xyzh.end(), {3.225f, 0.025f, 0.45f + iz * 0.12f, 0.0f});
    cloud.xyzh.insert(cloud.xyzh.end(), {2.025f, 0.125f, 0.45f + iz * 0.12f, 0.0f});
  }

  TimingDiagnostics timing;
  projector.projectCloud({cloud, {}}, 100.0, 100.0, timing);
  require(waitForProjectorObstacles(projector, timing), "filtered local map must complete");
  require(occupiedAt(state.local_collision_map, 3.225, 0.025, 0.45),
          "static pillar must stay occupied");
  require(!occupiedAt(state.local_collision_map, 2.025, 0.125, 0.45),
          "confirmed dynamic obstacle must be excluded from static local map");
  require(!occupiedAt(state.local_collision_map, 1.0, 0.025, 0.45),
          "floor must remain clear at body height");

  // Once dynamic predictions expire (> 1.5 s), fall back fail-closed to static occupancy.
  odom.header.stamp_s = 12.0;
  projector.projectOdometry({odom, {}}, 102.0);
  cloud.header.stamp_s = 12.0;
  projector.projectCloud({cloud, {}}, 102.0, 102.0, timing);
  require(waitForProjectorObstacles(projector, timing), "fallback local map must complete");
  require(occupiedAt(state.local_collision_map, 2.025, 0.125, 0.45),
          "expired dynamic prediction must fall back to static occupancy");
}

void testBoundaryVoxelIndexingMatchesScanGridAxis() {
  LocalMapWorkerConfig cfg;
  cfg.resolution_m = 0.05;
  cfg.size_x = 120;
  cfg.size_y = 120;
  cfg.size_z = 60;
  cfg.max_ray_range_m = 4.0;
  cfg.min_range_m = 0.20;
  cfg.inflation_radius_m = 0.0;
  cfg.inflate_z_min_m = 0.0;
  cfg.inflate_z_max_m = 0.0;
  cfg.roll_slide_m = 0.20;

  LocalMapWorker worker(cfg);
  // Sensor origin at x=0.15 tests origin_cell consistency; hit at x=0.125 occupies cell 2,
  // whose upper face x=0.15 maps to cell 2 under floor(x / 0.05) in both Rust and SCAN GridAxis.
  const std::vector<float> cloud{0.125f, 0.025f, 0.475f, 0.0f};
  worker.submit(LocalMapObservation{cloud, {0.15, 1.025, 0.475, true}, 10.0, 100.0});
  const auto res = waitForResult(worker);
  const auto view = res.map.view();
  require(view.valid(), "boundary test snapshot view must be valid");
  // floor(0.15 / 0.05) = 2 -> origin_cell = 2 - 60 = -58 -> aabbMin.x = -2.90
  // (whereas floor(0.15 * 20.0) = 3 would shift aabbMin.x by +5 cm to -2.85).
  require(std::abs(view.aabbMin.x - (-2.90)) < 1e-12,
          "0.15 m sensor origin must derive aabbMin.x using floor(x / res)");
  require(view.occupied({0.125, 0.025, 0.475}), "hit cell center must be occupied in SCAN view");
  require(view.occupied({0.15, 0.025, 0.475}),
          "0.15 m boundary must match LocalObstacleMap and SCAN GridAxis indexing");
  require(!view.occupied({0.175, 0.025, 0.475}), "adjacent cell 3 must remain unoccupied");
}

// Verify pooled bitmap buffers never alias retained snapshots and leave no stale bits on reuse.
void testSnapshotImmutabilityAndBufferReuse() {
  LocalMapWorkerConfig cfg;
  cfg.resolution_m = 0.05;
  cfg.size_x = 120;
  cfg.size_y = 120;
  cfg.size_z = 60;
  cfg.max_ray_range_m = 4.0;
  cfg.min_range_m = 0.20;
  cfg.inflation_radius_m = 0.35;
  cfg.inflate_z_min_m = -0.35;
  cfg.inflate_z_max_m = 0.25;
  cfg.roll_slide_m = 0.20;

  LocalMapResult held;
  std::vector<std::uint8_t> held_inf_copy;
  std::vector<std::uint8_t> held_meas_copy;
  std::vector<std::uint8_t> held_free_copy;
  {
    LocalMapWorker worker(cfg);
    std::vector<float> cloud1{1.525f, 0.025f, 0.475f, 0.0f, 1.525f, 0.025f, 0.625f, 0.0f};
    worker.submit(LocalMapObservation{cloud1, {0.025, 0.025, 0.525, true}, 1.0, 10.0});
    held = waitForResult(worker);
    require(held.map.inflated_occupied_bits != nullptr &&
                held.map.measured_occupied_bits != nullptr &&
                held.map.known_free_bits != nullptr,
            "initial snapshot bitmaps must be populated");

    held_inf_copy = *held.map.inflated_occupied_bits;
    held_meas_copy = *held.map.measured_occupied_bits;
    held_free_copy = *held.map.known_free_bits;

    // Roll through byte-aligned and unaligned ring[0] offsets while replacing obstacles.
    for (int step = 1; step <= 12; ++step) {
      const double ox = 0.025 + step * 0.20;
      std::vector<float> next_cloud{
          static_cast<float>(ox + 1.20),
          static_cast<float>(0.025 + (step % 3) * 0.15),
          0.475f,
          0.0f,
      };
      worker.submit(LocalMapObservation{
          std::move(next_cloud), {ox, 0.025, 0.525, true}, 1.0 + step * 0.1, 10.0 + step * 0.1});
      const auto cur = waitForResult(worker);
      require(occupiedAt(cur.map, ox + 1.20, 0.025 + (step % 3) * 0.15, 0.475),
              "current frame obstacle must be occupied");
    }

    require(*held.map.inflated_occupied_bits == held_inf_copy,
            "retained inflated bitmap must never be mutated by subsequent frames");
    require(*held.map.measured_occupied_bits == held_meas_copy,
            "retained measured bitmap must never be mutated by subsequent frames");
    require(*held.map.known_free_bits == held_free_copy,
            "retained known_free bitmap must never be mutated by subsequent frames");

    // Clear and submit empty scan: recycled buffers must contain zero stale bits.
    worker.clear();
    worker.submit(LocalMapObservation{{}, {0.025, 0.025, 0.525, true}, 5.0, 20.0});
    const auto empty = waitForResult(worker);
    for (std::uint8_t b : *empty.map.inflated_occupied_bits) {
      require(b == 0U, "recycled inflated buffer must have no stale bits after clear");
    }
    for (std::uint8_t b : *empty.map.measured_occupied_bits) {
      require(b == 0U, "recycled measured buffer must have no stale bits after clear");
    }
    for (std::uint8_t b : *empty.map.known_free_bits) {
      require(b == 0U, "recycled known_free buffer must have no stale bits after clear");
    }
  }
  // Snapshot must stay valid and cleanly destroy even after LocalMapWorker exits.
  require(*held.map.inflated_occupied_bits == held_inf_copy,
          "retained snapshot must stay valid after worker destruction");
}

}  // namespace

int main() {
  try {
    testWorkerMapAndTerrain();
    testProjectorFeedsGate();
    testClearBoxesKeepFloor();
    testExcludeDynamicPoints();
    testBoundaryVoxelIndexingMatchesScanGridAxis();
    testSnapshotImmutabilityAndBufferReuse();
    std::cout << "test_local_map_worker passed\n";
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "test_local_map_worker failed: " << error.what() << '\n';
    return 1;
  }
}
