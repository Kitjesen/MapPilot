#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

#include "lingtu/maps/layers/rolling_occupancy.hpp"
#include "lingtu/maps/layers/exploration_projection.hpp"

namespace {

using lingtu::maps::CloudLayout;
using lingtu::maps::MapCloudFrame;
using lingtu::maps::PointCloudView;
using lingtu::maps::layers::OccupancyState;
using lingtu::maps::layers::RollingOccupancyConfig;
using lingtu::maps::layers::RollingOccupancyGrid;

RollingOccupancyConfig TestConfig() {
  RollingOccupancyConfig config;
  config.size_x = 8;
  config.size_y = 8;
  config.size_z = 4;
  config.resolution_m = 1.0F;
  config.max_ray_range_m = 20.0F;
  config.hit_log_odds = 4.0F;
  config.miss_log_odds = 2.0F;
  config.inflation_radius_m = 0.01F;
  config.inflation_z_up_m = 0.0F;
  config.inflation_z_down_m = 0.0F;
  config.roll_margin_x = 1;
  config.roll_margin_y = 1;
  config.roll_margin_z = 1;
  config.auto_roll = true;
  return config;
}

MapCloudFrame Frame(
    const std::vector<float>& xyz,
    std::int64_t stamp_ns,
    float origin_x = 0.0F,
    float origin_y = 0.0F,
    float origin_z = 0.0F) {
  PointCloudView cloud;
  cloud.frame_id = "map";
  cloud.stamp_ns = stamp_ns;
  cloud.layout = CloudLayout::kXyzF32Interleaved;
  cloud.point_count = xyz.size() / 3U;
  cloud.interleaved = {xyz.data(), xyz.size()};
  MapCloudFrame frame;
  frame.cloud = cloud;
  frame.sensor_origin_x_m = origin_x;
  frame.sensor_origin_y_m = origin_y;
  frame.sensor_origin_z_m = origin_z;
  return frame;
}

void TestRayProducesFreeAndOccupiedEvidence() {
  RollingOccupancyGrid grid(TestConfig());
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);
  const std::vector<float> points{3.2F, 0.1F, 0.1F};
  const auto stats = grid.Update(Frame(points, 10));
  assert(stats.input_points == 1U);
  assert(stats.accepted_points == 1U);
  assert(stats.hit_updates == 1U);
  assert(stats.free_updates == 2U);
  assert(grid.StateAt(3.2F, 0.1F, 0.1F) == OccupancyState::kOccupied);
  assert(grid.StateAt(0.1F, 0.1F, 0.1F) == OccupancyState::kUnknown);
  assert(grid.OccupancyProbability(3.2F, 0.1F, 0.1F) > 0.8F);
  const auto occupied = grid.InflatedSnapshot();
  assert(occupied.occupied_cells == 1U);
  assert(occupied.Occupied(7, 4, 2));
}

void TestDenseFrameDoesNotOverweightDuplicateVoxels() {
  RollingOccupancyGrid grid(TestConfig());
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);
  std::vector<float> points;
  for (int index = 0; index < 100; ++index) {
    points.insert(points.end(), {2.2F, 0.1F, 0.1F});
  }
  const auto stats = grid.Update(Frame(points, 10));
  assert(stats.input_points == 100U);
  assert(stats.hit_updates == 1U);
  const auto observed = grid.ObservedCells();
  bool found_hit = false;
  for (std::size_t index = 0U; index < observed.Size(); ++index) {
    if (std::fabs(observed.center_x_m[index] - 2.5F) < 0.01F) {
      assert(observed.hit_count[index] == 1U);
      found_hit = true;
    }
  }
  assert(found_hit);
}

void TestOfficialUnknownPriorRequiresRepeatedHits() {
  auto config = TestConfig();
  config.auto_roll = false;
  config.hit_log_odds = std::log(0.85F / 0.15F);
  config.miss_log_odds = -std::log(0.30F / 0.70F);
  config.min_log_odds = std::log(0.12F / 0.88F);
  config.max_log_odds = std::log(0.98F / 0.02F);
  config.occupied_probability = 0.80F;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);

  const std::vector<float> point{2.2F, 0.1F, 0.1F};
  grid.Update(Frame(point, 10));
  assert(grid.StateAt(2.2F, 0.1F, 0.1F) == OccupancyState::kOccupied);
  assert(grid.Contains(2.2F, 0.1F, 0.1F));
  assert(grid.OccupancyProbability(2.2F, 0.1F, 0.1F) < 0.8);
  assert(grid.InflatedContains(2.2F, 0.1F, 0.1F));
  const auto first_generation = grid.Generation();

  grid.Update(Frame(point, 20));
  assert(grid.StateAt(2.2F, 0.1F, 0.1F) == OccupancyState::kOccupied);
  assert(grid.InflatedContains(2.2F, 0.1F, 0.1F));
  assert(grid.Generation() == first_generation);
  grid.Update(Frame({}, 30));
  assert(grid.Contains(2.2F, 0.1F, 0.1F));
  assert(grid.InflatedContains(2.2F, 0.1F, 0.1F));
  assert(grid.Generation() == first_generation);
}

void TestRayFusionMatchesOfficialEndpointAndTraversalVotes() {
  auto config = TestConfig();
  config.auto_roll = false;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);

  grid.Update(Frame({
      2.2F, 0.1F, 0.1F,
      3.2F, 0.1F, 0.1F,
      3.2F, 0.1F, 0.1F,
      3.2F, 0.1F, 0.1F,
  }, 10));

  assert(grid.StateAt(1.2F, 0.1F, 0.1F) == OccupancyState::kFree);
  assert(grid.StateAt(2.2F, 0.1F, 0.1F) == OccupancyState::kOccupied);
  assert(grid.StateAt(3.2F, 0.1F, 0.1F) == OccupancyState::kOccupied);
  // The current endpoint blocks even when traversal votes keep history free.
  assert(grid.InflatedContains(2.2F, 0.1F, 0.1F));
  grid.Update(Frame({}, 20));
  assert(grid.InflatedContains(2.2F, 0.1F, 0.1F));
  grid.Update(Frame({3.2F, 0.1F, 0.1F}, 30));
  assert(!grid.InflatedContains(2.2F, 0.1F, 0.1F));
  assert(grid.InflatedContains(3.2F, 0.1F, 0.1F));
}

void TestRayCornerContactLeavesSideCellsUnknown() {
  auto config = TestConfig();
  config.auto_roll = false;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);

  grid.Update(Frame({2.2F, 2.2F, 0.1F}, 10, 0.1F, 0.1F, 0.1F));

  assert(grid.StateAt(0.1F, 1.1F, 0.1F) == OccupancyState::kUnknown);
  assert(grid.StateAt(1.1F, 0.1F, 0.1F) == OccupancyState::kUnknown);
  assert(grid.StateAt(1.1F, 1.1F, 0.1F) == OccupancyState::kFree);
}

void TestObliqueRayClearsOnlyMeasuredSegment() {
  auto config = TestConfig();
  config.auto_roll = false;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);

  // The new ray crosses (1, 1) and (1, 0), but never (2, 0). Using cell
  // deltas instead of endpoint positions reverses those first/last facts.
  grid.Update(Frame({1.5F, 1.5F, 0.1F, 2.5F, 0.5F, 0.1F}, 10,
                    0.1F, 0.9F, 0.1F));
  assert(grid.InflatedContains(1.5F, 1.5F, 0.1F));
  assert(grid.InflatedContains(2.5F, 0.5F, 0.1F));
  for (int scan = 0; scan < 3; ++scan) {
    grid.Update(Frame({2.9F, 1.1F, 0.1F}, 20 + scan,
                      0.1F, 0.9F, 0.1F));
  }

  assert(grid.StateAt(1.5F, 1.5F, 0.1F) == OccupancyState::kFree);
  assert(!grid.InflatedContains(1.5F, 1.5F, 0.1F));
  assert(grid.StateAt(1.5F, 0.5F, 0.1F) == OccupancyState::kFree);
  assert(grid.StateAt(2.5F, 0.5F, 0.1F) == OccupancyState::kOccupied);
  assert(grid.InflatedContains(2.5F, 0.5F, 0.1F));
}

void TestHitInFreeSpace() {
  auto config = TestConfig();
  config.auto_roll = false;
  config.hit_log_odds = std::log(0.85 / 0.15);
  config.miss_log_odds = -std::log(0.30 / 0.70);
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0, 0.0, 0.0, 1);
  for (int scan = 0; scan < 3; ++scan) {
    grid.Update(Frame({3.2F, 0.1F, 0.1F}, 10 + scan));
  }
  assert(!grid.InflatedContains(2.2, 0.1, 0.1));

  grid.Update(Frame({2.2F, 0.1F, 0.1F}, 20));
  assert(grid.Contains(2.2, 0.1, 0.1));
  assert(grid.OccupancyProbability(2.2, 0.1, 0.1) < config.occupied_probability);
  assert(grid.InflatedContains(2.2, 0.1, 0.1));
  for (int scan = 0; scan < 3; ++scan) {
    grid.Update(Frame({0.1F, 2.2F, 0.1F}, 30 + scan));
    assert(grid.InflatedContains(2.2, 0.1, 0.1));
  }
  grid.Update(Frame({}, 40));
  assert(grid.InflatedContains(2.2, 0.1, 0.1));

  // Later free observations continue updating the unchanged probability model.
  grid.Update(Frame({3.2F, 0.1F, 0.1F}, 50));
  assert(!grid.InflatedContains(2.2, 0.1, 0.1));
}

void TestEndpointMajorityPreservesHistoryUntilObservedFree() {
  auto config = TestConfig();
  config.auto_roll = false;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);

  // Three distinct returns hit one voxel; one farther ray crosses that voxel.
  // Each measured endpoint casts a hit, not an additional miss of its own.
  grid.Update(Frame({2.2F, 0.1F, 0.1F, 2.3F, 0.2F, 0.1F,
                     2.4F, 0.3F, 0.1F, 3.5F, 0.8F, 0.1F}, 10));
  assert(grid.Contains(2.5, 0.5, 0.1));
  assert(grid.InflatedContains(2.5, 0.5, 0.1));

  // An unrelated scan cannot erase the endpoint or its historical occupancy.
  grid.Update(Frame({0.1F, 2.2F, 0.1F}, 20));
  assert(grid.Contains(2.5, 0.5, 0.1));
  assert(grid.InflatedContains(2.5, 0.5, 0.1));

  grid.Update(Frame({3.5F, 0.8F, 0.1F}, 30));
  assert(!grid.Contains(2.5, 0.5, 0.1));
  assert(!grid.InflatedContains(2.5, 0.5, 0.1));
  assert(grid.InflatedContains(3.5, 0.8, 0.1));
}

void TestEvidenceStates() {
  auto config = TestConfig();
  config.auto_roll = false;
  config.hit_log_odds = .01;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0, 0, 0, 1);
  const auto check = [&](OccupancyState expected) {
    assert(grid.StateAt(2.2, .1, .1) == expected);
    assert(grid.Contains(2.2, .1, .1) == (expected == OccupancyState::kOccupied));
    const auto raw = grid.Snapshot();
    const auto index = raw.Index(6, 4, 2);
    assert(raw.state[index] == static_cast<std::uint8_t>(expected));
    const auto packed = grid.InflatedSnapshot();
    const auto bit = [index](const auto& bits) { return (bits[index / 8U] >> (index % 8U)) & 1U; };
    assert(bit(packed.measured_occupied_bits) == (expected == OccupancyState::kOccupied));
    assert(bit(packed.known_free_bits) == (expected == OccupancyState::kFree));
    const auto observed = grid.ObservedCells();
    bool found = false;
    for (std::size_t i = 0; i < observed.Size(); ++i) {
      if (observed.center_x_m[i] == 2.5F && observed.center_y_m[i] == .5F &&
          observed.center_z_m[i] == .5F) {
        assert(observed.state[i] == static_cast<std::uint8_t>(expected));
        found = true;
      }
    }
    assert(found);
    lingtu::maps::layers::ExplorationProjectionConfig projection;
    projection.inflation_radius_m = 0;
    const auto exploration = lingtu::maps::layers::ProjectExplorationGrid(raw, projection);
    const auto xy = exploration.grid.index(4, 6);
    assert(exploration.observed[xy] == (expected != OccupancyState::kUnknown));
    if (expected != OccupancyState::kUnknown)
      assert(exploration.grid.data[xy] == (expected == OccupancyState::kOccupied ? 100 : 0));
  };
  grid.Update(Frame({2.2F, .1F, .1F}, 10));
  check(OccupancyState::kOccupied);
  const auto probability = grid.OccupancyProbability(2.2, .1, .1);
  grid.Update(Frame({}, 20));
  check(OccupancyState::kOccupied);
  grid.Update(Frame({.1F, 2.2F, .1F}, 30));
  check(OccupancyState::kOccupied);
  assert(grid.OccupancyProbability(2.2, .1, .1) == probability);
  grid.Update(Frame({3.2F, .1F, .1F}, 40));
  check(OccupancyState::kFree);
}

void TestUnobservedHitIsRetained() {
  RollingOccupancyConfig config;
  config.auto_roll = false;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0, 0, 0, 1);
  grid.Update(Frame({1.025F, .025F, .525F}, 100000000, .025F, .025F, .525F));
  assert(grid.Contains(1.025, .025, .525));
  assert(grid.InflatedContains(1.025, .025, .525));
  const auto probability = grid.OccupancyProbability(1.025, .025, .525);
  grid.Update(Frame({1.025F, 1.025F, .525F}, 200000000, .025F, .025F, .525F));
  assert(grid.InflatedContains(1.025, .025, .525));
  assert(grid.OccupancyProbability(1.025, .025, .525) == probability);
  const std::vector<float> old_position{1.025F, .025F, .525F};
  assert(grid.ObservedFreeVoxels(Frame(old_position, 1).cloud, .05F).front() == 0U);
  const auto snapshot = grid.InflatedSnapshot();
  const auto x = static_cast<std::size_t>(std::floor((1.025 - snapshot.origin_x_m) / snapshot.resolution_m));
  const auto y = static_cast<std::size_t>(std::floor((.025 - snapshot.origin_y_m) / snapshot.resolution_m));
  const auto z = static_cast<std::size_t>(std::floor((.525 - snapshot.origin_z_m) / snapshot.resolution_m));
  const auto index = (z * snapshot.size_y + y) * snapshot.size_x + x;
  assert((snapshot.measured_occupied_bits[index / 8U] & (1U << (index % 8U))) != 0U);
  assert((snapshot.known_free_bits[index / 8U] & (1U << (index % 8U))) == 0U);
  assert(grid.InflatedContains(1.025, 1.025, .525));
  assert(grid.StateAt(-1.025, -.025, .525) == OccupancyState::kUnknown);
  grid.Update(Frame({1.025F, 1.025F, .525F}, 300000000, .025F, .025F, .525F));
  assert(grid.Contains(1.025, 1.025, .525));
  grid.Update(Frame({}, 400000000, .025F, .025F, .525F));
  assert(grid.InflatedContains(1.025, 1.025, .525));
  grid.Update(Frame({2.025F, .025F, .525F}, 500000000, .025F, .025F, .525F));
  assert(!grid.InflatedContains(1.025, .025, .525));
  assert(grid.InflatedContains(1.025, 1.025, .525));
}

void TestMovingObstacleTrail() {
  for (const bool observe_old_positions : {true, false}) {
    RollingOccupancyConfig config;
    config.auto_roll = false;
    RollingOccupancyGrid grid(config);
    grid.Reset("map", 0, 0, 0, 1);
    std::int64_t stamp = 1;
    const float lanes[]{-0.975F, 0.025F, 1.025F};
    int longest_clear = 0;
    for (int position = 0; position < 3; ++position) {
      int cleared_after = 0;
      for (int scan = 1; scan <= 6; ++scan) {
        std::vector<float> points{
            1.025F, lanes[position], 0.525F, 4.025F, 2.025F, 0.525F};
        if (observe_old_positions) {
          for (int old = 0; old < position; ++old) {
            points.insert(points.end(),
                {3.025F, 0.025F + 3.0F * (lanes[old] - 0.025F), 0.525F});
          }
        }
        stamp += 100000000;
        grid.Update(Frame(points, stamp, 0.025F, 0.025F, 0.525F));
        assert(grid.InflatedContains(1.025, lanes[position], 0.525));
        assert(grid.InflatedContains(4.025, 2.025, 0.525));
        if (position > 0 && cleared_after == 0 &&
            !grid.InflatedContains(1.025, lanes[position - 1], 0.525)) {
          cleared_after = scan;
        }
      }
      if (observe_old_positions && position > 0) {
        assert(cleared_after > 0);
        longest_clear = std::max(longest_clear, cleared_after);
      }
      for (int old = 0; old < position; ++old) {
        assert(grid.Contains(1.025, lanes[old], 0.525) != observe_old_positions);
        assert(grid.InflatedContains(1.025, lanes[old], 0.525) != observe_old_positions);
        assert(grid.InflatedContains(1.125, lanes[old], 0.525) != observe_old_positions);
      }
    }

    // Six seconds of unrelated observations cannot establish that old cells are free.
    for (int scan = 0; scan < 60; ++scan) {
      stamp += 100000000;
      grid.Update(Frame({4.025F, 2.025F, 0.525F}, stamp, 0.025F, 0.025F, 0.525F));
      grid.Decay(stamp);
    }
    for (int old = 0; old < 3; ++old) {
      assert(grid.InflatedContains(1.025, lanes[old], 0.525) ==
             (!observe_old_positions || old == 2));
    }
    for (int scan = 0; scan < 6; ++scan) {
      std::vector<float> points{4.025F, 2.025F, 0.525F};
      for (const auto lane : lanes) {
        points.insert(points.end(), {3.025F, 0.025F + 3.0F * (lane - 0.025F), 0.525F});
      }
      stamp += 100000000;
      grid.Update(Frame(points, stamp, 0.025F, 0.025F, 0.525F));
    }
    for (const auto lane : lanes) {
      assert(grid.StateAt(1.025, lane, 0.525) == OccupancyState::kFree);
      assert(!grid.InflatedContains(1.025, lane, 0.525));
      assert(!grid.InflatedContains(1.125, lane, 0.525));
    }
    assert(grid.Contains(4.025, 2.025, 0.525));
    assert(grid.InflatedContains(4.025, 2.025, 0.525));
    if (observe_old_positions) {
      std::printf("Moving obstacle: old occupancy/inflation cleared after %d scans at 10 Hz\n",
                  longest_clear);
    } else {
      std::puts("Moving obstacle: 3 unobserved positions retained for 6 s, then ray-cleared; static control retained");
    }
  }
}

void TestClippedEndpointContributesOneFreeVote() {
  auto config = TestConfig();
  config.auto_roll = false;
  config.max_ray_range_m = 1.5;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);

  // The clipped far return and the real hit end in the same voxel. One hit
  // and one miss retain the declared hit-wins-ties probability update.
  grid.Update(Frame({1.2F, 0.1F, 0.1F, 3.2F, 0.4F, 0.1F}, 10));
  assert(grid.Contains(1.5, 0.5, 0.1));
  assert(grid.InflatedContains(1.5, 0.5, 0.1));
  grid.Update(Frame({3.2F, 0.4F, 0.1F}, 20));
  assert(!grid.InflatedContains(1.5, 0.5, 0.1));
}

void TestSharedEndpointRaysRetainDistinctFreeSegments() {
  auto config = TestConfig();
  config.auto_roll = false;
  RollingOccupancyGrid forward(config);
  RollingOccupancyGrid reverse(config);
  const std::vector<float> points{2.9F, 1.1F, 0.1F, 2.1F, 1.9F, 0.1F};
  const std::vector<float> reversed{2.1F, 1.9F, 0.1F, 2.9F, 1.1F, 0.1F};
  const auto stats = forward.Update(Frame(points, 10, 0.1F, 0.1F, 0.1F));
  reverse.Update(Frame(reversed, 10, 0.1F, 0.1F, 0.1F));
  assert(stats.unique_rays == 1U);
  assert(forward.StateAt(1.5, 1.5, 0.1) == OccupancyState::kFree);
  assert(forward.StateAt(2.5, 0.5, 0.1) == OccupancyState::kFree);
  assert(forward.InflatedContains(2.5, 1.5, 0.1));
  assert(forward.Snapshot().state == reverse.Snapshot().state);
  assert(forward.Snapshot().log_odds_q8 == reverse.Snapshot().log_odds_q8);
}

void TestIntersectingRaysClearOnlyObservedHistory() {
  auto config = TestConfig();
  config.auto_roll = false;
  RollingOccupancyGrid forward(config);
  RollingOccupancyGrid reverse(config);
  const std::vector<float> points{3.9F, 1.1F, 0.1F, 2.9F, 1.9F, 0.1F};
  const std::vector<float> reversed{2.9F, 1.9F, 0.1F, 3.9F, 1.1F, 0.1F};
  // The rays share (2, 1) but only the second crosses (1, 1).
  // The control cell (1, -1) is never observed by either clearing segment.
  const std::vector<float> seed{1.5F, 1.5F, 0.1F, 1.5F, -0.5F, 0.1F};
  for (auto* grid : {&forward, &reverse}) {
    for (int scan = 0; scan < 3; ++scan)
      grid->Update(Frame(seed, 10 + scan, 0.1F, 0.9F, 0.1F));
    assert(grid->Contains(1.5, 1.5, 0.1));
    assert(grid->Contains(1.5, -0.5, 0.1));
  }
  for (int scan = 0; scan < 4; ++scan) {
    forward.Update(Frame(points, 20 + scan, 0.1F, 0.9F, 0.1F));
    reverse.Update(Frame(reversed, 20 + scan, 0.1F, 0.9F, 0.1F));
  }
  assert(!forward.InflatedContains(1.5, 1.5, 0.1));
  assert(forward.InflatedContains(1.5, -0.5, 0.1));
  assert(forward.InflatedContains(2.9, 1.9, 0.1));
  assert(forward.InflatedContains(3.9, 1.1, 0.1));
  assert(forward.Snapshot().state == reverse.Snapshot().state);
  assert(forward.Snapshot().log_odds_q8 == reverse.Snapshot().log_odds_q8);
}

void TestWeakHitIsOccupied() {
  auto config = TestConfig();
  config.auto_roll = false;
  config.hit_log_odds =
      std::log(config.occupied_probability / (1.0F - config.occupied_probability));
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);

  grid.Update(Frame({2.2F, 0.1F, 0.1F}, 10));

  assert(grid.StateAt(2.2F, 0.1F, 0.1F) == OccupancyState::kOccupied);
  assert(grid.OccupancyProbability(2.2, .1, .1) < config.occupied_probability);
  assert(grid.InflatedSnapshot().occupied_cells == 1U);
}

void TestRayStopsAtSensorBoundary() {
  auto config = TestConfig();
  config.auto_roll = false;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0, 0.0, 0.0, 1);
  grid.Update(Frame({0.5F, 1.5F, 0.1F, 1.5F, 0.5F, 0.1F}, 10,
                    1.0F, 1.0F, 0.1F));
  assert(grid.InflatedContains(0.5F, 1.5F, 0.1F));
  assert(grid.InflatedContains(1.5F, 0.5F, 0.1F));
  for (int scan = 0; scan < 3; ++scan)
    grid.Update(Frame({0.25F, 2.75F, 0.1F}, 20 + scan,
                      1.0F, 1.0F, 0.1F));
  assert(!grid.InflatedContains(0.5F, 1.5F, 0.1F));
  assert(grid.InflatedContains(1.5F, 0.5F, 0.1F));
  assert(grid.StateAt(-0.5F, 0.5F, 0.1F) == OccupancyState::kUnknown);
}

void TestRayCornerContactDoesNotClearNeighbor() {
  auto config = TestConfig();
  config.auto_roll = false;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0, 0.0, 0.0, 1);
  grid.Update(Frame({1.5F, 0.5F, 0.1F, 0.5F, 1.5F, 0.1F,
                    1.5F, 1.5F, 0.1F}, 10, 2.75F, 2.75F, 0.1F));
  for (int scan = 0; scan < 3; ++scan)
    grid.Update(Frame({0.25F, 0.25F, 0.1F}, 20 + scan,
                      2.75F, 2.75F, 0.1F));
  assert(!grid.InflatedContains(1.5F, 1.5F, 0.1F));
  assert(grid.InflatedContains(1.5F, 0.5F, 0.1F));
  assert(grid.InflatedContains(0.5F, 1.5F, 0.1F));
}

void TestLiveHitHistory() {
  auto config = TestConfig();
  config.auto_roll = false;
  config.hit_log_odds = 0.01;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0, 0.0, 0.0, 1);
  grid.Update(Frame({2.2F, 0.1F, 0.1F}, 10));
  const auto first = grid.Generation();
  assert(grid.InflatedContains(2.2, 0.1, 0.1));
  assert(grid.Contains(2.2, 0.1, 0.1));
  const auto stored = grid.ObservedCells();
  assert(std::count(stored.state.begin(), stored.state.end(),
                   static_cast<std::uint8_t>(OccupancyState::kOccupied)) == 1);
  assert(grid.OccupancyProbability(2.2, .1, .1) < config.occupied_probability);
  grid.Update(Frame({2.2F, 0.1F, 0.1F, 2.2F, 0.1F, 0.1F}, 20));
  assert(grid.Generation() == first);
  grid.Update(Frame({0.1F, 2.2F, 0.1F}, 30));
  assert(grid.InflatedContains(2.2, 0.1, 0.1));
  assert(grid.InflatedContains(0.1, 2.2, 0.1));
  assert(grid.Generation() == first + 1U);
  grid.Update(Frame({}, 40));
  assert(grid.InflatedSnapshot().occupied_cells == 2U);
  assert(grid.Generation() == first + 1U);
  grid.Update(Frame({3.2F, 0.1F, 0.1F, 0.1F, 3.2F, 0.1F}, 50));
  assert(!grid.InflatedContains(2.2, 0.1, 0.1));
  assert(!grid.InflatedContains(0.1, 2.2, 0.1));
}

void TestCurrentHitRollResetAndSharedInflation() {
  auto config = TestConfig();
  config.auto_roll = false;
  config.hit_log_odds = 0.01;
  config.inflation_radius_m = 2.0;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0, 0.0, 0.0, 1);
  grid.Update(Frame({-1.2F, 0.1F, 0.1F, -0.2F, 0.1F, 0.1F}, 10));
  assert(grid.InflatedContains(-0.2, 0.1, 0.1));
  const auto rolled = grid.RollToCenter(3.2, 0.0, 0.0, 20);
  assert(!rolled.Empty());
  assert(std::count(rolled.state.begin(), rolled.state.end(),
                   static_cast<std::uint8_t>(OccupancyState::kOccupied)) == 1);
  assert(grid.InflatedContains(-0.2, 0.1, 0.1));
  assert(!grid.InflatedContains(6.2, 0.1, 0.1));
  grid.Update(Frame({}, 30, 3.2F));
  assert(grid.InflatedContains(-0.2, 0.1, 0.1));
  // A clipped return cannot create a new hit outside the rolled window.
  grid.Update(Frame({-2.2F, 0.1F, 0.1F}, 35, 1.2F));
  assert(grid.InflatedSnapshot().occupied_cells == 0U);
  grid.Update(Frame({5.2F, 0.1F, 0.1F}, 40, 3.2F));
  assert(grid.InflatedContains(5.2, 0.1, 0.1));
  grid.RollToCenter(20.0, 0.0, 0.0, 50);
  assert(grid.InflatedSnapshot().occupied_cells == 0U);
  grid.Update(Frame({21.2F, 0.1F, 0.1F}, 60, 20.0F));
  assert(grid.InflatedContains(21.2, 0.1, 0.1));
  grid.Reset("map", 0.0, 0.0, 0.0, 70);
  grid.Update(Frame({}, 80));
  assert(grid.InflatedSnapshot().occupied_cells == 0U);
}

void TestRangeClippingDoesNotCreateCurrentCollisionHit() {
  auto config = TestConfig();
  config.auto_roll = false;
  config.max_ray_range_m = 1.5;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0, 0.0, 0.0, 1);
  const auto stats = grid.Update(Frame({3.2F, 0.1F, 0.1F}, 10));
  assert(stats.accepted_points == 1U);
  assert(stats.hit_updates == 0U);
  assert(grid.InflatedSnapshot().occupied_cells == 0U);
}

void TestInflationExcludesExactRadiusBoundary() {
  auto config = TestConfig();
  config.auto_roll = false;
  config.inflation_radius_m = config.resolution_m;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);

  grid.Update(Frame({0.1F, 0.1F, 0.1F}, 10));

  assert(grid.InflatedContains(0.1F, 0.1F, 0.1F));
  assert(!grid.InflatedContains(1.1F, 0.1F, 0.1F));
}

void TestCollisionGenerationAdvancesOnlyWhenEvidenceChanges() {
  auto config = TestConfig();
  config.auto_roll = false;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);
  const std::uint64_t reset_generation = grid.Generation();

  grid.Update(Frame({2.2F, 0.1F, 0.1F}, 10));
  const std::uint64_t occupied_generation = grid.Generation();
  assert(occupied_generation == reset_generation + 1U);
  assert(grid.InflatedSnapshot().generation == occupied_generation);

  grid.Update(Frame({2.2F, 0.1F, 0.1F}, 20));
  assert(grid.Generation() == occupied_generation);
  for (std::int64_t stamp = 21; stamp < 30; ++stamp) {
    grid.Update(Frame({2.2F, 0.1F, 0.1F}, stamp));
    assert(grid.Generation() == occupied_generation);
  }

  grid.Update(Frame({3.2F, 0.1F, 0.1F}, 30));
  assert(grid.Generation() == occupied_generation + 1U);
}

void TestEvidenceChangesWithoutInflationChangeAdvanceGeneration() {
  auto config = TestConfig();
  config.auto_roll = false;
  config.max_ray_range_m = 1.0;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0, 0, 0, 1);
  const auto before = grid.InflatedSnapshot();
  grid.Update(Frame({4.2F, 0.1F, 0.1F}, 10)); // Clipped ray observes only free space.
  const auto after = grid.InflatedSnapshot();
  assert(before.occupied_bits == after.occupied_bits);
  assert(after.generation == before.generation + 1);
  assert(before.known_free_bits != after.known_free_bits);
  assert(before.measured_occupied_bits == after.measured_occupied_bits);
  const auto check = [&] {
    const auto snapshot = grid.Snapshot();
    const auto packed = grid.InflatedSnapshot();
    for (std::size_t i = 0; i < snapshot.state.size(); ++i) {
      const bool occupied = (packed.measured_occupied_bits[i/8] & (1U << (i%8))) != 0;
      const bool free = (packed.known_free_bits[i/8] & (1U << (i%8))) != 0;
      const int x = static_cast<int>(i % static_cast<std::size_t>(packed.size_x));
      const int y = static_cast<int>((i / static_cast<std::size_t>(packed.size_x)) %
                                     static_cast<std::size_t>(packed.size_y));
      const int z = static_cast<int>(i / (static_cast<std::size_t>(packed.size_x) *
                                          static_cast<std::size_t>(packed.size_y)));
      const float center_x = packed.origin_x_m + (static_cast<float>(x) + 0.5F) * packed.resolution_m;
      const float center_y = packed.origin_y_m + (static_cast<float>(y) + 0.5F) * packed.resolution_m;
      const float center_z = packed.origin_z_m + (static_cast<float>(z) + 0.5F) * packed.resolution_m;
      assert(packed.Occupied(x, y, z) == grid.InflatedContains(center_x, center_y, center_z));
      assert(occupied == (snapshot.state[i] == static_cast<std::uint8_t>(OccupancyState::kOccupied)));
      assert(!free || snapshot.state[i] == static_cast<std::uint8_t>(OccupancyState::kFree));
      assert(!occupied || !free);
    }
  };
  check();
  grid.RollToCenter(3.2, 0, 0, 20);
  check();
  grid.RollToCenter(-3.2, 0, 0, 30);
  check();
  grid.Reset("map", 0, 0, 0, 40);
  check();
}

void TestWindowRollEmitsOutgoingAndPreservesOverlap() {
  RollingOccupancyGrid grid(TestConfig());
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);
  const std::vector<float> points{
      -3.2F, 0.1F, 0.1F,
      2.2F, 0.1F, 0.1F,
  };
  grid.Update(Frame(points, 10));
  assert(grid.StateAt(-3.2F, 0.1F, 0.1F) == OccupancyState::kOccupied);
  assert(grid.StateAt(2.2F, 0.1F, 0.1F) == OccupancyState::kOccupied);

  const auto rolled = grid.RollToCenter(3.2F, 0.0F, 0.0F, 20);
  assert(!rolled.Empty());
  bool outgoing_hit = false;
  for (std::size_t index = 0U; index < rolled.Size(); ++index) {
    if (rolled.state[index] == static_cast<std::uint8_t>(OccupancyState::kOccupied) &&
        rolled.center_x_m[index] < -3.0F) {
      outgoing_hit = true;
    }
  }
  assert(outgoing_hit);
  assert(grid.StateAt(-3.2F, 0.1F, 0.1F) == OccupancyState::kUnknown);
  assert(grid.StateAt(2.2F, 0.1F, 0.1F) == OccupancyState::kOccupied);
  const auto occupied = grid.InflatedSnapshot();
  assert(occupied.occupied_cells == 1U);

  const auto snapshot = grid.Snapshot();
  assert(std::fabs(snapshot.origin_x_m - -1.0F) < 0.01F);
  assert(snapshot.CellCount() == 8U * 8U * 4U);
}

void TestSlidingThresholdIsSymmetricLikeUpstream() {
  auto positive_config = TestConfig();
  RollingOccupancyGrid positive(positive_config);
  positive.Reset("map", 0.0F, 0.0F, 0.0F, 1);
  const float positive_origin = positive.Snapshot().origin_x_m;
  positive.RollToCenter(3.2F, 0.0F, 0.0F, 2);
  assert(positive.Snapshot().origin_x_m != positive_origin);

  auto negative_config = TestConfig();
  RollingOccupancyGrid negative(negative_config);
  negative.Reset("map", 0.0F, 0.0F, 0.0F, 1);
  const float negative_origin = negative.Snapshot().origin_x_m;
  negative.RollToCenter(-2.8F, 0.0F, 0.0F, 2);
  assert(negative.Snapshot().origin_x_m != negative_origin);
}

void TestShortPointOutsideUpstreamLocalRangeIsIgnored() {
  auto config = TestConfig();
  config.auto_roll = false;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);

  const auto stats = grid.Update(
      Frame({2.2F, 0.1F, 0.1F}, 10, -2.8F, 0.1F, 0.1F));

  assert(stats.accepted_points == 0U);
  assert(stats.rejected_points == 1U);
  assert(grid.StateAt(2.2F, 0.1F, 0.1F) == OccupancyState::kUnknown);
}

void TestWindowRollClearsInflationFromEveryReusedCell() {
  auto config = TestConfig();
  config.auto_roll = false;
  config.inflation_radius_m = 2.0F;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);
  grid.Update(Frame({-0.8F, 0.1F, 0.1F}, 10));

  grid.RollToCenter(3.2F, 0.0F, 0.0F, 20);

  assert(grid.InflatedContains(-0.8F, 0.1F, 0.1F));
  assert(!grid.InflatedContains(6.2F, 0.1F, 0.1F));
}

void TestAutoRollAndCellMutationCommitOneGeneration() {
  RollingOccupancyGrid grid(TestConfig());
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);
  const std::uint64_t before = grid.Generation();
  const std::vector<float> points{5.2F, 0.1F, 0.1F};

  const auto stats = grid.Update(Frame(points, 10, 3.2F, 0.1F, 0.1F));

  assert(stats.rolled);
  assert(stats.free_updates > 0U || stats.hit_updates > 0U);
  assert(stats.generation == before + 1U);
  assert(grid.Generation() == before + 1U);
}

void TestDecayAndOutOfOrderGate() {
  auto config = TestConfig();
  config.decay_after_ns = 100;
  config.decay_factor = 0.0F;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);
  const std::vector<float> points{2.2F, 0.1F, 0.1F};
  grid.Update(Frame(points, 10));
  assert(grid.StateAt(2.2F, 0.1F, 0.1F) == OccupancyState::kOccupied);
  assert(grid.Decay(200) > 0U);
  assert(grid.StateAt(2.2F, 0.1F, 0.1F) == OccupancyState::kUnknown);
  assert(grid.InflatedSnapshot().occupied_cells == 0U);

  // Decay uses the runtime clock and must not advance the sensor observation
  // cursor. A newer observation remains valid even when its stamp is below the
  // latest decay tick.
  grid.Update(Frame(points, 100));
  assert(grid.StateAt(2.2F, 0.1F, 0.1F) == OccupancyState::kOccupied);

  bool rejected = false;
  try {
    grid.Update(Frame(points, 99));
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  assert(rejected);
}

void TestFrameMismatchFailsClosed() {
  RollingOccupancyGrid grid(TestConfig());
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);
  const std::vector<float> points{1.2F, 0.1F, 0.1F};
  auto frame = Frame(points, 10);
  frame.cloud.frame_id = "odom";
  bool rejected = false;
  try {
    grid.Update(frame);
  } catch (const std::invalid_argument&) {
    rejected = true;
  }
  assert(rejected);
}

void TestSaturatedHitRefreshesDecayClock() {
  auto config = TestConfig();
  config.decay_after_ns = 100;
  config.decay_factor = 0;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0, 0, 0, 1);
  const std::vector<float> points{2.2F, .1F, .1F};
  grid.Update(Frame(points, 10));
  grid.Update(Frame(points, 20));
  grid.Update(Frame(points, 90));
  grid.Decay(150);
  assert(grid.StateAt(2.2F, .1F, .1F) == OccupancyState::kOccupied);
  grid.Decay(200);
  assert(grid.StateAt(2.2F, .1F, .1F) == OccupancyState::kUnknown);
}

void TestIncrementalInflationKeepsSharedCoverageUntilLastSourceClears() {
  auto config = TestConfig();
  config.inflation_radius_m = 2.0F;
  config.decay_after_ns = 50;
  config.decay_factor = 0.0F;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);

  grid.Update(Frame({2.2F, 0.1F, 0.1F}, 10));
  grid.Update(Frame({0.1F, 2.2F, 0.1F}, 40));
  assert(grid.InflatedContains(1.1F, 1.1F, 0.1F));

  assert(grid.Decay(70) > 0U);
  assert(grid.StateAt(2.2F, 0.1F, 0.1F) == OccupancyState::kUnknown);
  assert(grid.StateAt(0.1F, 2.2F, 0.1F) == OccupancyState::kOccupied);
  assert(grid.InflatedContains(1.1F, 1.1F, 0.1F));

  assert(grid.Decay(100) > 0U);
  assert(!grid.InflatedContains(1.1F, 1.1F, 0.1F));
}

void AssertInflationMatchesFullRebuild(
    const RollingOccupancyGrid& grid, const std::vector<float>& current_hits = {}) {
  const auto config = grid.Config();
  const auto source = grid.Snapshot();
  const auto inflated = grid.InflatedSnapshot();
  std::vector<std::uint8_t> expected(source.CellCount(), 0U);
  std::vector<std::uint8_t> live_hits(source.CellCount(), 0U);
  for (std::size_t i = 0; i < current_hits.size(); i += 3U) {
    const int x = static_cast<int>(std::floor(
        (current_hits[i] - source.origin_x_m) / source.resolution_m));
    const int y = static_cast<int>(std::floor(
        (current_hits[i + 1U] - source.origin_y_m) / source.resolution_m));
    const int z = static_cast<int>(std::floor(
        (current_hits[i + 2U] - source.origin_z_m) / source.resolution_m));
    if (x >= 0 && x < source.size_x && y >= 0 && y < source.size_y &&
        z >= 0 && z < source.size_z) {
      live_hits[source.Index(x, y, z)] = 1U;
    }
  }
  const int xy_cells = static_cast<int>(
      std::ceil(config.inflation_radius_m / config.resolution_m));
  const int down_cells = static_cast<int>(
      std::ceil(config.inflation_z_down_m / config.resolution_m));
  const int up_cells = static_cast<int>(
      std::ceil(config.inflation_z_up_m / config.resolution_m));
  const float radius_squared =
      config.inflation_radius_m * config.inflation_radius_m;
  for (int z = 0; z < source.size_z; ++z) {
    for (int y = 0; y < source.size_y; ++y) {
      for (int x = 0; x < source.size_x; ++x) {
        if (source.state[source.Index(x, y, z)] !=
            static_cast<std::uint8_t>(OccupancyState::kOccupied) &&
            live_hits[source.Index(x, y, z)] == 0U) {
          continue;
        }
        for (int dz = -down_cells; dz <= up_cells; ++dz) {
          const float world_dz = static_cast<float>(dz) * config.resolution_m;
          if ((dz > 0 && world_dz > config.inflation_z_up_m + 1.0e-6F) ||
              (dz < 0 && -world_dz > config.inflation_z_down_m + 1.0e-6F)) {
            continue;
          }
          for (int dy = -xy_cells; dy <= xy_cells; ++dy) {
            for (int dx = -xy_cells; dx <= xy_cells; ++dx) {
              const float world_dx = static_cast<float>(dx) * config.resolution_m;
              const float world_dy = static_cast<float>(dy) * config.resolution_m;
              const int target_x = x + dx;
              const int target_y = y + dy;
              const int target_z = z + dz;
              const bool inside_radius =
                  (dx == 0 && dy == 0) ||
                  world_dx * world_dx + world_dy * world_dy < radius_squared;
              if (!inside_radius ||
                  target_x < 0 || target_x >= source.size_x || target_y < 0 ||
                  target_y >= source.size_y || target_z < 0 ||
                  target_z >= source.size_z) {
                continue;
              }
              expected[source.Index(target_x, target_y, target_z)] = 1U;
            }
          }
        }
      }
    }
  }
  std::size_t count = 0U;
  for (int z = 0; z < source.size_z; ++z) {
    for (int y = 0; y < source.size_y; ++y) {
      for (int x = 0; x < source.size_x; ++x) {
        const bool occupied = expected[source.Index(x, y, z)] != 0U;
        assert(inflated.Occupied(x, y, z) == occupied);
        count += occupied ? 1U : 0U;
      }
    }
  }
  assert(inflated.occupied_cells == count);
}

void TestIncrementalInflationMatchesFullRebuildAcrossUpdates() {
  auto config = TestConfig();
  config.auto_roll = false;
  config.inflation_radius_m = 1.5F;
  config.inflation_z_up_m = 1.0F;
  config.inflation_z_down_m = 1.0F;
  config.decay_after_ns = 25;
  config.decay_factor = 0.0F;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);

  std::uint32_t random = 0x6d2b79f5U;
  for (int step = 1; step <= 30; ++step) {
    const auto snapshot = grid.Snapshot();
    std::vector<float> points;
    for (int point = 0; point < 3; ++point) {
      random = random * 1664525U + 1013904223U;
      const int x = 1 + static_cast<int>(random %
                                         static_cast<std::uint32_t>(snapshot.size_x - 2));
      random = random * 1664525U + 1013904223U;
      const int y = 1 + static_cast<int>(random %
                                         static_cast<std::uint32_t>(snapshot.size_y - 2));
      random = random * 1664525U + 1013904223U;
      const int z = 1 + static_cast<int>(random %
                                         static_cast<std::uint32_t>(snapshot.size_z - 2));
      points.insert(points.end(), {
          static_cast<float>(snapshot.origin_x_m +
                             (static_cast<double>(x) + 0.5) * snapshot.resolution_m),
          static_cast<float>(snapshot.origin_y_m +
                             (static_cast<double>(y) + 0.5) * snapshot.resolution_m),
          static_cast<float>(snapshot.origin_z_m +
                             (static_cast<double>(z) + 0.5) * snapshot.resolution_m),
      });
    }
    const std::int64_t stamp = static_cast<std::int64_t>(step) * 10;
    const float center_x = snapshot.origin_x_m +
                           0.5F * static_cast<float>(snapshot.size_x) * snapshot.resolution_m;
    const float center_y = snapshot.origin_y_m +
                           0.5F * static_cast<float>(snapshot.size_y) * snapshot.resolution_m;
    const float center_z = snapshot.origin_z_m +
                           0.5F * static_cast<float>(snapshot.size_z) * snapshot.resolution_m;
    grid.Update(Frame(points, stamp, center_x, center_y, center_z));
    AssertInflationMatchesFullRebuild(grid, points);
    if (step % 7 == 0) {
      grid.Decay(stamp + 30);
      AssertInflationMatchesFullRebuild(grid);
    }
    if (step == 15) {
      grid.RollToCenter(2.0F, 1.0F, 0.0F, stamp + 1);
      AssertInflationMatchesFullRebuild(grid, points);
    }
  }
}

void TestSubVoxelVerticalInflationUsesOfficialCeil() {
  auto config = TestConfig();
  config.resolution_m = 0.25F;
  config.inflation_z_up_m = 0.10F;
  config.inflation_z_down_m = 0.10F;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0F, 0.0F, 0.0F, 1);

  grid.Update(Frame({0.1F, 0.1F, 0.1F}, 10));
  assert(grid.InflatedContains(0.1F, 0.1F, 0.1F));
  assert(grid.InflatedContains(0.1F, 0.1F, 0.35F));
}

void TestBodyClearancesCoverLowShelfAndOverheadButNotRoad() {
  for (const bool body_envelope : {false, true}) {
    auto config = TestConfig();
    config.size_x = 40;
    config.size_y = 20;
    config.size_z = 40;
    config.resolution_m = 0.05;
    config.auto_roll = false;
    config.inflation_z_up_m = body_envelope ? 0.25 : 0.10;
    config.inflation_z_down_m = body_envelope ? 0.35 : 0.10;
    RollingOccupancyGrid grid(config);
    grid.Reset("map", 0.0, 0.0, 0.5, 1);
    grid.Update(Frame({0.725F, -0.225F, 0.275F,
                       0.725F, 0.225F, 0.775F,
                       -0.725F, 0.0F, 0.025F}, 10, 0.0F, 0.0F, 0.475F));

    assert(grid.InflatedContains(0.725, -0.225, 0.475) == body_envelope);
    assert(grid.InflatedContains(0.725, 0.225, 0.475) == body_envelope);
    assert(!grid.InflatedContains(-0.725, 0.0, 0.475));
  }
}

void TestOddWindowUsesOfficialInitialVoxelOrigin() {
  auto config = TestConfig();
  config.size_x = 5;
  config.size_y = 5;
  config.size_z = 5;
  config.roll_margin_x = 1;
  config.roll_margin_y = 1;
  config.roll_margin_z = 1;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0, 0.0, 0.0, 1);

  const auto snapshot = grid.Snapshot();
  assert(snapshot.origin_x_m == -3.0);
  assert(snapshot.origin_y_m == -3.0);
  assert(snapshot.origin_z_m == -3.0);
}

void TestZeroLengthReturnIsAnOfficialEndpointHit() {
  auto config = TestConfig();
  config.auto_roll = false;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0, 0.0, 0.0, 1);

  const auto stats = grid.Update(Frame({0.0F, 0.0F, 0.0F}, 10));
  assert(stats.accepted_points == 1U);
  assert(stats.hit_updates == 1U);
  assert(grid.StateAt(0.0, 0.0, 0.0) == OccupancyState::kOccupied);
}

void TestConfiguredLocalUpdateRangeMatchesUpstreamFilter() {
  auto config = TestConfig();
  config.auto_roll = false;
  config.local_update_range_x_m = 0.5;
  config.local_update_range_y_m = 0.5;
  config.local_update_range_z_m = 0.5;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0, 0.0, 0.0, 1);

  const auto stats = grid.Update(Frame({1.2F, 0.0F, 0.0F}, 10));
  assert(stats.accepted_points == 0U);
  assert(stats.rejected_points == 1U);
}

void TestHitBoundsFollowTheRollingOccupancy() {
  auto config = TestConfig();
  config.auto_roll = false;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0, 0, 0, 1);
  grid.Update(Frame({2.2F, .1F, .1F}, 10));
  auto snapshot = grid.InflatedSnapshot();
  assert(snapshot.hit_bounds.size() == 1U);
  const auto initial = snapshot.hit_bounds.front();
  assert(std::fabs(initial.min_z - .1) < 1e-6);
  const auto generation = snapshot.generation;
  grid.Update(Frame({2.4F, .3F, .8F}, 20));
  snapshot = grid.InflatedSnapshot();
  assert(snapshot.generation > generation);
  assert(snapshot.hit_bounds.size() == 1U);
  assert(snapshot.hit_bounds.front().cell_index == initial.cell_index);
  assert(std::fabs(snapshot.hit_bounds.front().min_z - .1) < 1e-6);
  assert(std::fabs(snapshot.hit_bounds.front().max_z - .8) < 1e-6);
  grid.Update(Frame({3.2F, .1F, .1F}, 30));
  grid.Update(Frame({3.2F, .1F, .1F}, 40));
  snapshot = grid.InflatedSnapshot();
  assert(std::none_of(snapshot.hit_bounds.begin(), snapshot.hit_bounds.end(),
                      [&](const auto &item) { return item.cell_index == initial.cell_index; }));
  grid.Reset("map", 0, 0, 0, 50);
  assert(grid.InflatedSnapshot().hit_bounds.empty());
  grid.Update(Frame({2.2F,.1F,.1F}, 60));
  const auto before_roll = grid.InflatedSnapshot();
  grid.RollToCenter(3.2, 0, 0, 70);
  const auto after_roll = grid.InflatedSnapshot();
  assert(after_roll.hit_bounds.size() == 1U);
  assert(after_roll.hit_bounds.front().cell_index != before_roll.hit_bounds.front().cell_index);
  assert(std::fabs(after_roll.hit_bounds.front().min_x - 2.2) < 1e-6);
  grid.RollToCenter(20.0, 0, 0, 80);
  assert(grid.InflatedSnapshot().hit_bounds.empty());
}

void TestNewHitIsMeasuredEvenWithFreeSpaceHistory() {
  auto config = TestConfig();
  config.auto_roll = false;
  config.hit_log_odds = 1.0;
  config.miss_log_odds = 1.0;
  config.min_log_odds = -5.0;
  config.max_log_odds = 5.0;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0, 0, 0, 1);
  for (int stamp = 2; stamp < 10; ++stamp) grid.Update(Frame({3.2F,.1F,.1F}, stamp));
  grid.Update(Frame({2.2F,.1F,.1F}, 10));
  assert(grid.StateAt(2.2, .1, .1) == OccupancyState::kOccupied);
  assert(grid.OccupancyProbability(2.2, .1, .1) < config.occupied_probability);
  const auto snapshot = grid.InflatedSnapshot();
  const auto found = std::find_if(snapshot.hit_bounds.begin(), snapshot.hit_bounds.end(),
      [](const auto &item) { return std::fabs(item.min_x - 2.2) < 1e-6; });
  assert(found != snapshot.hit_bounds.end());
  assert(snapshot.measured_occupied_bits[found->cell_index / 8U] &
         (1U << (found->cell_index % 8U)));
}

void TestExactMultipleVerticalInflationDoesNotOvershootByOneVoxel() {
  auto config = TestConfig();
  config.size_x = 16;
  config.size_y = 16;
  config.size_z = 24;
  config.resolution_m = 0.15;
  config.auto_roll = false;
  config.inflation_radius_m = 0.01;
  // 1.05 / 0.15 == 7.000000000000001 in IEEE-754 double; bare ceil() would inflate 8 cells.
  config.inflation_z_up_m = 1.05;
  config.inflation_z_down_m = 1.05;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0, 0.0, 0.0, 1);

  grid.Update(Frame({0.075F, 0.075F, 0.075F}, 10));
  assert(grid.InflatedContains(0.075, 0.075, 0.075 + 7.0 * 0.15));
  assert(!grid.InflatedContains(0.075, 0.075, 0.075 + 8.0 * 0.15));
  assert(grid.InflatedContains(0.075, 0.075, 0.075 - 7.0 * 0.15));
  assert(!grid.InflatedContains(0.075, 0.075, 0.075 - 8.0 * 0.15));
  AssertInflationMatchesFullRebuild(grid);
}

void TestOffsetDiagonalRayCornerContactDoesNotClearNeighbor() {
  auto config = TestConfig();
  config.size_x = 32;
  config.size_y = 32;
  config.size_z = 8;
  config.resolution_m = 0.10;
  config.auto_roll = false;
  config.inflation_radius_m = 0.01;
  config.inflation_z_up_m = 0.0;
  config.inflation_z_down_m = 0.0;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0, 1.0, 0.0, 1);

  // Seed diagonal cells (1,11),(2,12),(3,13) and corner neighbors from z=0.25 so seed rays
  // only touch z=0.05 at their endpoints.
  const std::vector<float> seed{
      0.15F, 1.15F, 0.05F,
      0.25F, 1.25F, 0.05F,
      0.35F, 1.35F, 0.05F,
      0.35F, 1.45F, 0.05F,
      0.45F, 1.35F, 0.05F,
      0.25F, 1.35F, 0.05F,
      0.35F, 1.25F, 0.05F,
      0.15F, 1.25F, 0.05F,
      0.25F, 1.15F, 0.05F,
  };
  grid.Update(Frame(seed, 10, 0.03F, 1.03F, 0.25F));
  assert(grid.InflatedContains(0.25, 1.25, 0.05));
  assert(grid.InflatedContains(0.35, 1.45, 0.05));
  assert(grid.InflatedContains(0.45, 1.35, 0.05));

  // Exact 45-degree ray in double precision with non-identical integer offsets:
  // 0.43/0.10 = 4.3 vs 1.43/0.10 = 14.299999999999999 produces a ~2e-16 t_max difference.
  const std::vector<float> endpoint_f32{0.43F, 1.43F, 0.05F};
  const std::vector<double> endpoint_f64{0.43, 1.43, 0.05};
  for (int scan = 0; scan < 3; ++scan) {
    auto frame = Frame(endpoint_f32, 20 + scan);
    frame.sensor_origin_x_m = 0.03;
    frame.sensor_origin_y_m = 1.03;
    frame.sensor_origin_z_m = 0.05;
    frame.precise_xyz = {endpoint_f64.data(), endpoint_f64.size()};
    grid.Update(frame);
  }
  assert(grid.StateAt(0.15, 1.15, 0.05) == OccupancyState::kFree);
  assert(grid.StateAt(0.25, 1.25, 0.05) == OccupancyState::kFree);
  assert(grid.StateAt(0.35, 1.35, 0.05) == OccupancyState::kFree);
  assert(grid.InflatedContains(0.35, 1.45, 0.05));
  assert(grid.InflatedContains(0.45, 1.35, 0.05));
  assert(grid.InflatedContains(0.25, 1.35, 0.05));
  assert(grid.InflatedContains(0.35, 1.25, 0.05));
  assert(grid.InflatedContains(0.15, 1.25, 0.05));
  assert(grid.InflatedContains(0.25, 1.15, 0.05));
}

void TestProject2DMatchesSnapshot() {
  auto config = TestConfig();
  config.size_x = 16;
  config.size_y = 14;
  config.size_z = 10;
  config.resolution_m = 0.25;
  config.roll_margin_x = 7;
  config.roll_margin_y = 6;
  config.roll_margin_z = 4;
  config.auto_roll = false;
  config.decay_after_ns = 50;
  config.decay_factor = 0.0;
  RollingOccupancyGrid grid(config);
  grid.Reset("map", 0.0, 0.0, 0.0, 1);

  const auto assert_parity = [&](double min_z, double max_z) {
    const auto snap = grid.Snapshot();
    const auto got = grid.Project2D(min_z, max_z);
    assert(got.rows == snap.size_y);
    assert(got.cols == snap.size_x);
    assert(got.resolution == snap.resolution_m);
    assert(got.originX == snap.origin_x_m);
    assert(got.originY == snap.origin_y_m);
    const double inv_res = 1.0 / snap.resolution_m;
    const std::int32_t min_layer = std::clamp(
        static_cast<std::int32_t>(std::ceil((min_z - snap.origin_z_m) * inv_res - 0.5)),
        0, snap.size_z);
    const std::int32_t max_layer_exclusive = std::clamp(
        static_cast<std::int32_t>(std::floor((max_z - snap.origin_z_m) * inv_res - 0.5)) + 1,
        0, snap.size_z);
    for (std::int32_t y = 0; y < snap.size_y; ++y) {
      for (std::int32_t x = 0; x < snap.size_x; ++x) {
        bool free_seen = false;
        bool occ_seen = false;
        for (std::int32_t z = min_layer; z < max_layer_exclusive; ++z) {
          const auto st = static_cast<OccupancyState>(snap.state[snap.Index(x, y, z)]);
          occ_seen = occ_seen || st == OccupancyState::kOccupied;
          free_seen = free_seen || st == OccupancyState::kFree;
        }
        const float expected = occ_seen ? 100.0F : (free_seen ? 0.0F : -1.0F);
        assert(got.data[static_cast<std::size_t>(got.index(y, x))] == expected);
      }
    }
  };

  grid.Update(Frame({
      1.30F, 0.10F, -0.80F,
      1.30F, 0.10F, 0.10F,
      1.30F, 0.85F, 0.85F,
      -1.10F, -0.60F, 0.35F,
      0.85F, -0.85F, -0.10F,
  }, 10, 0.05F, 0.05F, 0.05F));
  assert_parity(-0.5, 0.5);
  assert_parity(0.0, 0.25);
  assert_parity(5.0, 6.0);
  assert_parity(1.0, -1.0);

  // Exercise non-zero ring offsets on all three axes (including negative Y wrap).
  const auto before_roll = grid.Snapshot();
  grid.RollToCenter(0.75, -0.50, 0.50, 20);
  const auto after_roll = grid.Snapshot();
  assert(after_roll.origin_x_m != before_roll.origin_x_m);
  assert(after_roll.origin_y_m != before_roll.origin_y_m);
  assert(after_roll.origin_z_m != before_roll.origin_z_m);
  grid.Update(Frame({
      2.10F, -0.40F, 0.60F,
      -0.40F, 0.60F, 0.20F,
  }, 30, 0.75F, -0.50F, 0.50F));
  assert_parity(-0.25, 1.0);
  assert_parity(-2.0, 2.0);

  grid.Decay(100);
  assert_parity(-0.25, 1.0);
}

}  // namespace

int main() {
  TestEvidenceStates();
  TestUnobservedHitIsRetained();
  TestHitBoundsFollowTheRollingOccupancy();
  TestNewHitIsMeasuredEvenWithFreeSpaceHistory();
  TestHitInFreeSpace();
  TestEndpointMajorityPreservesHistoryUntilObservedFree();
  TestMovingObstacleTrail();
  TestClippedEndpointContributesOneFreeVote();
  TestSharedEndpointRaysRetainDistinctFreeSegments();
  TestIntersectingRaysClearOnlyObservedHistory();
  TestOfficialUnknownPriorRequiresRepeatedHits();
  TestRayProducesFreeAndOccupiedEvidence();
  TestDenseFrameDoesNotOverweightDuplicateVoxels();
  TestRayFusionMatchesOfficialEndpointAndTraversalVotes();
  TestRayCornerContactLeavesSideCellsUnknown();
  TestObliqueRayClearsOnlyMeasuredSegment();
  TestRayStopsAtSensorBoundary();
  TestRayCornerContactDoesNotClearNeighbor();
  TestWeakHitIsOccupied();
  TestLiveHitHistory();
  TestCurrentHitRollResetAndSharedInflation();
  TestRangeClippingDoesNotCreateCurrentCollisionHit();
  TestInflationExcludesExactRadiusBoundary();
  TestCollisionGenerationAdvancesOnlyWhenEvidenceChanges();
  TestEvidenceChangesWithoutInflationChangeAdvanceGeneration();
  TestWindowRollEmitsOutgoingAndPreservesOverlap();
  TestSlidingThresholdIsSymmetricLikeUpstream();
  TestShortPointOutsideUpstreamLocalRangeIsIgnored();
  TestWindowRollClearsInflationFromEveryReusedCell();
  TestAutoRollAndCellMutationCommitOneGeneration();
  TestDecayAndOutOfOrderGate();
  TestSaturatedHitRefreshesDecayClock();
  TestFrameMismatchFailsClosed();
  TestIncrementalInflationKeepsSharedCoverageUntilLastSourceClears();
  TestIncrementalInflationMatchesFullRebuildAcrossUpdates();
  TestSubVoxelVerticalInflationUsesOfficialCeil();
  TestBodyClearancesCoverLowShelfAndOverheadButNotRoad();
  TestOddWindowUsesOfficialInitialVoxelOrigin();
  TestZeroLengthReturnIsAnOfficialEndpointHit();
  TestConfiguredLocalUpdateRangeMatchesUpstreamFilter();
  TestExactMultipleVerticalInflationDoesNotOvershootByOneVoxel();
  TestOffsetDiagonalRayCornerContactDoesNotClearNeighbor();
  TestProject2DMatchesSnapshot();
  return 0;
}
