#include <gtest/gtest.h>

#include "nav_kernel/terrain_core.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <vector>

using namespace nav_kernel;

namespace {

TerrainParams smallTerrainParams() {
  TerrainParams p;
  EXPECT_EQ(p.workerThreads, 2);
  p.terrainVoxelHalfWidth = 2;
  p.planarVoxelHalfWidth = 2;
  p.terrainVoxelSize = 1.0;
  p.planarVoxelSize = 0.5;
  p.decayTime = 100.0;
  p.noDecayDis = 0.25;
  p.voxelPointUpdateThre = 1000;
  p.voxelTimeUpdateThre = 100.0;
  p.minRelZ = -1.0;
  p.maxRelZ = 1.0;
  p.disRatioZ = 0.0;
  p.minBlockPointNum = 1;
  p.vehicleHeight = 1.5;
  return p;
}

}  // namespace

TEST(TerrainCore, ClearDynamicObstacleDropsStaleUnconfirmedVoxel) {
  TerrainParams p = smallTerrainParams();
  p.clearDyObs = true;
  p.minDyObsPointNum = 1;
  p.minDyObsDis = 0.3;
  p.minDyObsAngle = 0.0;
  p.minDyObsRelZ = -0.5;
  p.absDyObsRelZThre = 0.2;
  p.minDyObsVFOV = -16.0;
  p.maxDyObsVFOV = 16.0;

  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  std::vector<float> first_scan = {
      1.0f, 0.0f, 0.0f, 0.0f,
  };
  TerrainResult first = terrain.process(first_scan.data(), 1, 0.0);
  EXPECT_GT(first.n_points, 0);

  std::vector<float> empty_scan;
  TerrainResult second = terrain.process(empty_scan.data(), 0, 0.1);
  EXPECT_EQ(second.n_points, 0);
}

TEST(TerrainCore, NoDataObstacleEmitsSyntheticBlockingCellsAfterMotion) {
  TerrainParams p = smallTerrainParams();
  p.noDataObstacle = true;
  p.noDataBlockSkipNum = 0;
  p.minBlockPointNum = 1;
  p.vehicleHeight = 1.25;

  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
  std::vector<float> empty_scan;
  TerrainResult before_motion = terrain.process(empty_scan.data(), 0, 0.0);
  EXPECT_EQ(before_motion.n_points, 0);

  terrain.updateVehicle(0.5, 0.0, 0.0, 0.0, 0.0, 0.0);
  TerrainResult after_motion = terrain.process(empty_scan.data(), 0, 0.1);
  EXPECT_GT(after_motion.n_points, 0);
  ASSERT_GE(after_motion.terrain_points.size(), 4u);
  EXPECT_FLOAT_EQ(after_motion.terrain_points[3], 1.25f);
}

void appendPoint(
    std::vector<float>& scan,
    float x,
    float y,
    float z,
    float intensity = 1.0f) {
  scan.insert(scan.end(), {x, y, z, intensity});
}

TEST(TerrainCore, RepeatedStationaryScansKeepRollingStorageBounded) {
  TerrainParams p = smallTerrainParams();
  p.terrainVoxelHalfWidth = 6;
  p.planarVoxelHalfWidth = 30;
  p.planarVoxelSize = 0.2;
  p.scanVoxelSize = 0.05;
  p.maxPointsPerVoxel = 192;
  p.maxStoredPoints = 200;
  p.noDecayDis = 4.0;
  p.voxelPointUpdateThre = 1;
  p.voxelTimeUpdateThre = 0.0;

  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  std::vector<float> scan;
  scan.reserve(4000 * 4);
  for (int i = 0; i < 4000; ++i) {
    const float angle = static_cast<float>(i) * 0.0174532925f;
    const float radius = 0.5f + static_cast<float>(i % 60) * 0.08f;
    scan.push_back(std::cos(angle) * radius);
    scan.push_back(std::sin(angle) * radius);
    scan.push_back(static_cast<float>(i % 7) * 0.04f);
    scan.push_back(1.0f);
  }

  for (int frame = 0; frame < 120; ++frame) {
    terrain.process(scan.data(), static_cast<int>(scan.size() / 4), frame * 0.1);
  }

  EXPECT_LE(terrain.storedPointCount(), p.maxStoredPoints);

  const auto start = std::chrono::steady_clock::now();
  const TerrainResult result =
      terrain.process(scan.data(), static_cast<int>(scan.size() / 4), 12.1);
  const double elapsed_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - start)
                                .count();
  EXPECT_LE(result.terrain_points.size() / 4, terrain.storedPointCount());
  EXPECT_LT(elapsed_ms, 250.0);
}

TEST(TerrainCore, CompactionPreservesHighObstacleEvidence) {
  TerrainParams p = smallTerrainParams();
  p.scanVoxelSize = 0.01;
  p.maxPointsPerVoxel = 1;
  p.maxStoredPoints = 25;
  p.voxelPointUpdateThre = 1;
  p.voxelTimeUpdateThre = 0.0;

  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  std::vector<float> scan;
  for (int i = 0; i < 100; ++i) {
    scan.insert(scan.end(), {
        0.001f * static_cast<float>(i % 10),
        0.001f * static_cast<float>(i / 10),
        0.0f,
        1.0f,
    });
  }
  scan.insert(scan.end(), {0.005f, 0.005f, 0.8f, 1.0f});

  const TerrainResult result =
      terrain.process(scan.data(), static_cast<int>(scan.size() / 4), 0.0);
  float max_z = -1000.0f;
  for (std::size_t i = 0; i < result.terrain_points.size() / 4; ++i) {
    max_z = std::max(max_z, result.terrain_points[i * 4 + 2]);
  }
  EXPECT_GE(max_z, 0.79f);
  EXPECT_LE(terrain.storedPointCount(), p.maxStoredPoints);
}

TEST(TerrainCore, ConnectivityRejectsDisconnectedOverheadSurface) {
  TerrainParams p = smallTerrainParams();
  p.planarVoxelHalfWidth = 10;
  p.terrainVoxelHalfWidth = 5;
  p.planarVoxelSize = 0.25;
  p.terrainVoxelSize = 1.0;
  p.minRelZ = -1.5;
  p.maxRelZ = 3.5;
  p.vehicleHeight = 4.0;
  p.checkTerrainConnectivity = true;
  p.terrainUnderVehicle = -0.5;
  p.terrainConnectionHeight = 0.35;
  p.ceilingFilteringHeight = 1.5;
  p.terrainConnectivityRadiusCells = 2;
  p.groundSeedSearchRadiusCells = 2;
  p.maxGroundSeedError = 0.5;

  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  std::vector<float> scan;
  for (int ix = -4; ix <= 4; ++ix) {
    for (int iy = -4; iy <= 4; ++iy) {
      for (const float dx : {-0.06f, 0.06f}) {
        for (const float dy : {-0.06f, 0.06f}) {
          appendPoint(scan, ix * 0.2f + dx, iy * 0.2f + dy, -0.5f);
        }
      }
    }
  }
  for (int ix = 7; ix <= 9; ++ix) {
    for (int iy = -1; iy <= 1; ++iy) {
      appendPoint(scan, ix * 0.25f, iy * 0.25f, 2.3f);
    }
  }

  const TerrainResult result = terrain.process(
      scan.data(), static_cast<int>(scan.size() / 4), 0.0);

  EXPECT_GT(result.connected_cells, 0);
  ASSERT_EQ(
      result.connectivity_map.size(),
      static_cast<std::size_t>(result.map_width * result.map_width));
  for (std::size_t i = 0; i < result.terrain_points.size() / 4; ++i) {
    EXPECT_LT(result.terrain_points[i * 4 + 2], 2.0f);
  }
}

TEST(TerrainCore, ConnectivityKeepsGradualGroundRamp) {
  TerrainParams p = smallTerrainParams();
  p.planarVoxelHalfWidth = 12;
  p.terrainVoxelHalfWidth = 5;
  p.planarVoxelSize = 0.25;
  p.terrainVoxelSize = 1.0;
  p.minRelZ = -1.5;
  p.maxRelZ = 1.5;
  p.vehicleHeight = 2.0;
  p.checkTerrainConnectivity = true;
  p.terrainUnderVehicle = -0.5;
  p.terrainConnectionHeight = 0.30;
  p.ceilingFilteringHeight = 1.5;
  p.terrainConnectivityRadiusCells = 2;
  p.groundSeedSearchRadiusCells = 2;
  p.maxGroundSeedError = 0.5;

  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  std::vector<float> scan;
  for (int step = 0; step <= 8; ++step) {
    const float x = step * 0.25f;
    const float z = -0.5f + step * 0.08f;
    for (int iy = -2; iy <= 2; ++iy) {
      for (const float dx : {-0.06f, 0.06f}) {
        for (const float dy : {-0.06f, 0.06f}) {
          appendPoint(scan, x + dx, iy * 0.2f + dy, z + 0.32f * dx);
        }
      }
    }
  }

  const TerrainResult result = terrain.process(
      scan.data(), static_cast<int>(scan.size() / 4), 0.0);

  EXPECT_GT(result.connected_cells, 0);
  bool retained_far_ramp = false;
  for (std::size_t i = 0; i < result.terrain_points.size() / 4; ++i) {
    retained_far_ramp = retained_far_ramp || result.terrain_points[i * 4] > 1.75f;
  }
  EXPECT_TRUE(retained_far_ramp);
}

TEST(TerrainCore, RobustGroundRejectsSparseLowGhostAndKeepsObstacleHeight) {
  TerrainParams p = smallTerrainParams();
  p.checkTerrainConnectivity = true;
  p.terrainUnderVehicle = -0.5;
  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  std::vector<float> scan;
  for (int x = -3; x <= 3; ++x) {
    for (int y = -3; y <= 3; ++y) {
      appendPoint(scan, x * 0.06f, y * 0.06f, -0.5f);
    }
  }
  appendPoint(scan, 0.0f, 0.0f, -0.9f);
  appendPoint(scan, 0.12f, 0.12f, 0.2f);
  const TerrainResult result = terrain.process(scan.data(), static_cast<int>(scan.size() / 4), 0.0);
  const int center = result.map_width * p.planarVoxelHalfWidth + p.planarVoxelHalfWidth;
  ASSERT_TRUE(std::isfinite(result.elevation_map[center]));
  EXPECT_NEAR(result.elevation_map[center], -0.5f, 0.01f);
  bool kept_obstacle = false;
  for (std::size_t i = 0; i < result.terrain_points.size(); i += 4) {
    EXPECT_GT(result.terrain_points[i + 2], -0.8f);
    if (result.terrain_points[i + 2] > 0.19f) {
      kept_obstacle = true;
      EXPECT_NEAR(result.terrain_points[i + 3], 0.7f, 0.02f);
    }
  }
  EXPECT_TRUE(kept_obstacle);
}

TEST(TerrainCore, FittedRampUsesPointPositionAndCorrectGridAxes) {
  TerrainParams p = smallTerrainParams();
  p.planarVoxelSize = 0.25;
  p.planarVoxelHalfWidth = 4;
  p.checkTerrainConnectivity = true;
  p.terrainUnderVehicle = -0.5;
  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(2.0, -1.0, 0.0, 0.0, 0.0, 0.0);

  std::vector<float> scan;
  for (int x = -2; x <= 2; ++x) {
    for (int y = -2; y <= 2; ++y) {
      for (const float dx : {-0.07f, 0.07f}) {
        for (const float dy : {-0.07f, 0.07f}) {
          const float rx = x * 0.25f + dx;
          const float ry = y * 0.25f + dy;
          appendPoint(scan, 2.0f + rx, -1.0f + ry, -0.5f + 0.30f * rx + 0.15f * ry);
        }
      }
    }
  }
  const TerrainResult result = terrain.process(scan.data(), static_cast<int>(scan.size() / 4), 0.0);
  ASSERT_EQ(result.n_points, static_cast<int>(scan.size() / 4));
  for (std::size_t i = 3; i < result.terrain_points.size(); i += 4) {
    EXPECT_NEAR(result.terrain_points[i], 0.0f, 1e-5f);
  }
  const int cell = result.map_width * (p.planarVoxelHalfWidth + 1) + p.planarVoxelHalfWidth - 1;
  EXPECT_NEAR(result.elevation_map[cell], -0.4625f, 1e-5f);
}

TEST(TerrainCore, NeighborEvidenceDoesNotFillUnobservedSupportHole) {
  TerrainParams p = smallTerrainParams();
  p.checkTerrainConnectivity = true;
  p.terrainUnderVehicle = -0.5;
  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  std::vector<float> scan;
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      if (x == 0 && y == 0) continue;
      for (const float dx : {-0.06f, 0.06f}) {
        for (const float dy : {-0.06f, 0.06f}) {
          appendPoint(scan, x * 0.5f + dx, y * 0.5f + dy, -0.5f);
        }
      }
    }
  }
  const TerrainResult result = terrain.process(scan.data(), static_cast<int>(scan.size() / 4), 0.0);
  const int center = result.map_width * p.planarVoxelHalfWidth + p.planarVoxelHalfWidth;
  EXPECT_GT(result.connected_cells, 0);
  EXPECT_TRUE(std::isnan(result.elevation_map[center]));
  EXPECT_EQ(result.connectivity_map[center], 0);
}

TEST(TerrainCore, IsolatedObstacleRemainsEvidenceWithoutInventingGround) {
  TerrainParams p = smallTerrainParams();
  p.checkTerrainConnectivity = true;
  p.terrainUnderVehicle = -0.5;
  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  const std::vector<float> scan{0.0f, 0.0f, 0.3f, 0.0f};
  const TerrainResult result = terrain.process(scan.data(), 1, 0.0);
  const int center = result.map_width * p.planarVoxelHalfWidth + p.planarVoxelHalfWidth;
  EXPECT_EQ(result.connected_cells, 0);
  EXPECT_TRUE(std::isnan(result.elevation_map[center]));
  ASSERT_EQ(result.n_points, 1);
  EXPECT_FLOAT_EQ(result.terrain_points[2], 0.3f);
  EXPECT_GE(result.terrain_points[3], p.obstacleHeightThre);
}

TEST(TerrainCore, ObservedFloorOutsideLidarBlindRegionSeedsConnectivity) {
  TerrainParams p = smallTerrainParams();
  p.planarVoxelSize = 0.20;
  p.planarVoxelHalfWidth = 15;
  p.terrainVoxelHalfWidth = 4;
  p.checkTerrainConnectivity = true;
  p.terrainUnderVehicle = -0.5;
  EXPECT_EQ(p.groundSeedSearchRadiusCells, 10);
  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  std::vector<float> scan;
  for (int x = -10; x <= 10; ++x) {
    for (int y = -10; y <= 10; ++y) {
      for (const float dx : {-0.06f, 0.06f}) {
        for (const float dy : {-0.06f, 0.06f}) {
          const float px = x * 0.20f + dx;
          const float py = y * 0.20f + dy;
          const double radius = std::hypot(px, py);
          if (radius >= 1.3 && radius <= 2.0) appendPoint(scan, px, py, -0.5f);
        }
      }
    }
  }
  const TerrainResult result = terrain.process(scan.data(), static_cast<int>(scan.size() / 4), 0.0);
  const int center = result.map_width * p.planarVoxelHalfWidth + p.planarVoxelHalfWidth;
  EXPECT_GT(result.connected_cells, 0);
  EXPECT_TRUE(std::isnan(result.elevation_map[center]));
  EXPECT_EQ(result.connectivity_map[center], 0);
  EXPECT_GT(result.n_points, 0);
}

TEST(TerrainCore, FiveCentimeterGridFitsObservedFloorAndPreservesFineHole) {
  TerrainParams p = smallTerrainParams();
  p.planarVoxelSize = 0.05;
  p.planarVoxelHalfWidth = 10;
  p.checkTerrainConnectivity = true;
  p.terrainUnderVehicle = -0.5;
  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  std::vector<float> scan;
  for (int x = -8; x <= 8; ++x) {
    for (int y = -8; y <= 8; ++y) {
      if (x == 0 && y == 0) continue;
      const float px = x * 0.05f;
      const float py = y * 0.05f;
      appendPoint(scan, px, py, -0.5f + 0.20f * px - 0.10f * py);
    }
  }
  const TerrainResult result = terrain.process(scan.data(), static_cast<int>(scan.size() / 4), 0.0);
  const int center = result.map_width * p.planarVoxelHalfWidth + p.planarVoxelHalfWidth;
  EXPECT_TRUE(std::isnan(result.elevation_map[center]));
  EXPECT_EQ(result.connectivity_map[center], 0);
  EXPECT_EQ(result.connected_cells, static_cast<int>(scan.size() / 4));
  ASSERT_EQ(result.n_points, static_cast<int>(scan.size() / 4));
  for (std::size_t i = 3; i < result.terrain_points.size(); i += 4) {
    EXPECT_NEAR(result.terrain_points[i], 0.0f, 1e-5f);
  }
  const int observed = result.map_width * (p.planarVoxelHalfWidth + 1) + p.planarVoxelHalfWidth - 1;
  EXPECT_NEAR(result.elevation_map[observed], -0.485f, 1e-5f);
}

// Obstacle at x=+4.6 m observed at vx=-0.99 m must stay in the +/-5 voxel merge
// window after moving to vx=+0.50 m, both from cenX=0 and from frame-0 snap.
TEST(TerrainCore, RollingVoxelKeepsOffsetObstacle) {
  auto makeParams = []() {
    TerrainParams p = smallTerrainParams();
    p.terrainVoxelHalfWidth = 10;
    p.terrainVoxelSize = 1.0;
    p.planarVoxelHalfWidth = 25;
    p.planarVoxelSize = 0.2;
    p.decayTime = 100.0;
    p.noDecayDis = 10.0;
    p.minBlockPointNum = 1;
    p.checkTerrainConnectivity = false;
    return p;
  };
  const std::vector<float> obstacle_scan = {4.6f, 0.0f, 0.2f, 0.0f};
  const std::vector<float> empty_scan;
  auto hasObstacle = [](const TerrainResult& result) {
    for (std::size_t i = 0; i < result.terrain_points.size(); i += 4) {
      if (std::fabs(result.terrain_points[i] - 4.6f) < 1e-3f) return true;
    }
    return false;
  };

  {
    TerrainAnalysisCore terrain(makeParams());
    terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    terrain.process(empty_scan.data(), 0, 0.0);
    terrain.updateVehicle(-0.99, 0.0, 0.0, 0.0, 0.0, 0.0);
    terrain.process(obstacle_scan.data(), 1, 0.1);
    terrain.updateVehicle(0.50, 0.0, 0.0, 0.0, 0.0, 0.0);
    EXPECT_TRUE(hasObstacle(terrain.process(empty_scan.data(), 0, 0.2)));
  }

  {
    TerrainAnalysisCore terrain(makeParams());
    terrain.updateVehicle(-0.99, 0.0, 0.0, 0.0, 0.0, 0.0);
    terrain.process(obstacle_scan.data(), 1, 0.0);
    terrain.updateVehicle(0.50, 0.0, 0.0, 0.0, 0.0, 0.0);
    EXPECT_TRUE(hasObstacle(terrain.process(empty_scan.data(), 0, 0.1)));
  }
}

// shiftGrid must move UpdateTime and UpdateNum with terrainVoxelCloud_ in all
// four directions and zero newly exposed edge slices.
TEST(TerrainCore, ShiftGridMovesUpdateState) {
  const std::array<std::array<int, 2>, 4> dirs = {{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
  const std::vector<float> empty_scan;

  for (const auto& dir : dirs) {
    const float dx = static_cast<float>(dir[0]);
    const float dy = static_cast<float>(dir[1]);
    SCOPED_TRACE(testing::Message() << "dir=(" << dir[0] << "," << dir[1] << ")");

    // Shifted cell retains its older UpdateTime so stale points decay on schedule.
    {
      TerrainParams p = smallTerrainParams();
      p.terrainVoxelHalfWidth = 3;
      p.terrainVoxelSize = 1.0;
      p.planarVoxelHalfWidth = 10;
      p.planarVoxelSize = 0.5;
      p.decayTime = 1.0;
      p.noDecayDis = 0.0;
      p.voxelPointUpdateThre = 100;
      p.voxelTimeUpdateThre = 2.0;
      p.minBlockPointNum = 1;
      p.checkTerrainConnectivity = false;

      TerrainAnalysisCore terrain(p);
      terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
      const std::vector<float> stale_scan = {dx, dy, 0.0f, 0.0f};
      terrain.process(stale_scan.data(), 1, 0.0);

      std::vector<float> fresh_center_scan;
      fresh_center_scan.reserve(100 * 4);
      for (int i = 0; i < 100; ++i) appendPoint(fresh_center_scan, 0.0f, 0.0f, 0.0f);
      terrain.process(fresh_center_scan.data(), 100, 1.5);

      terrain.updateVehicle(dir[0] * 1.1, dir[1] * 1.1, 0.0, 0.0, 0.0, 0.0);
      const TerrainResult result = terrain.process(empty_scan.data(), 0, 2.1);
      EXPECT_EQ(terrain.storedPointCount(), 1u);
      ASSERT_EQ(result.n_points, 1);
      EXPECT_NEAR(result.terrain_points[0], 0.0f, 1e-4f);
      EXPECT_NEAR(result.terrain_points[1], 0.0f, 1e-4f);
    }

    // Shifted cell retains UpdateNum while newly exposed edge slice starts at zero.
    {
      TerrainParams p = smallTerrainParams();
      p.terrainVoxelHalfWidth = 1;
      p.terrainVoxelSize = 1.0;
      p.scanVoxelSize = 0.05;
      p.decayTime = 1.0;
      p.noDecayDis = 0.0;
      p.voxelPointUpdateThre = 4;
      p.voxelTimeUpdateThre = 100.0;
      p.maxPointsPerVoxel = 512;

      TerrainAnalysisCore terrain(p);
      terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
      std::vector<float> seed_scan;
      appendPoint(seed_scan, dx, dy, 0.0f);
      appendPoint(seed_scan, dx, dy, 0.1f);
      appendPoint(seed_scan, dx, dy, 0.2f);
      terrain.process(seed_scan.data(), 3, 0.0);
      ASSERT_EQ(terrain.storedPointCount(), 3u);

      terrain.updateVehicle(dir[0] * 1.1, dir[1] * 1.1, 0.0, 0.0, 0.0, 0.0);
      std::vector<float> edge_scan;
      appendPoint(edge_scan, 2.0f * dx + 0.01f, 2.0f * dy, 0.0f);
      appendPoint(edge_scan, 2.0f * dx + 0.02f, 2.0f * dy, 0.0f);
      terrain.process(edge_scan.data(), 2, 2.0);
      // Edge UpdateNum was zeroed (2 < 4), so both close edge points remain uncompacted.
      EXPECT_EQ(terrain.storedPointCount(), 5u);

      const std::vector<float> trigger_scan = {dx, dy, 0.0f, 0.0f};
      terrain.process(trigger_scan.data(), 1, 2.1);
      // Center inherited UpdateNum=3, so +1 hits threshold 4 and decays the 3 stale points.
      EXPECT_EQ(terrain.storedPointCount(), 3u);
    }
  }
}

// Exact negative cell boundaries (e.g. -0.5 at 0.2 m or -5.5 at 1.0 m) must use
// std::floor rather than truncating toward zero and subtracting one again.
TEST(TerrainCore, NegativeBoundaryAvoidsDoubleStep) {
  {
    TerrainParams p = smallTerrainParams();
    p.planarVoxelSize = 0.2;
    p.planarVoxelHalfWidth = 5;
    p.terrainVoxelSize = 1.0;
    p.terrainVoxelHalfWidth = 5;
    p.minBlockPointNum = 1;
    p.checkTerrainConnectivity = false;

    TerrainAnalysisCore terrain(p);
    terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

    std::vector<float> scan;
    for (int ix = -4; ix <= 1; ++ix) {
      for (int iy = -4; iy <= 1; ++iy) {
        if ((iy == 0 && (ix == -3 || ix == -2)) || (ix == 0 && (iy == -3 || iy == -2))) {
          continue;
        }
        appendPoint(scan, ix * 0.2f, iy * 0.2f, -0.5f);
      }
    }
    appendPoint(scan, -0.5f, 0.0f, -0.5f);
    appendPoint(scan, 0.0f, -0.5f, -0.5f);

    const TerrainResult result =
        terrain.process(scan.data(), static_cast<int>(scan.size() / 4), 0.0);
    const int w = result.map_width;
    const int hw = p.planarVoxelHalfWidth;
    EXPECT_TRUE(std::isfinite(result.elevation_map[w * (hw - 2) + hw]));
    EXPECT_TRUE(std::isnan(result.elevation_map[w * (hw - 3) + hw]));
    EXPECT_TRUE(std::isfinite(result.elevation_map[w * hw + (hw - 2)]));
    EXPECT_TRUE(std::isnan(result.elevation_map[w * hw + (hw - 3)]));
  }

  {
    TerrainParams p = smallTerrainParams();
    p.terrainVoxelSize = 1.0;
    p.terrainVoxelHalfWidth = 10;
    p.planarVoxelSize = 0.2;
    p.planarVoxelHalfWidth = 30;
    p.minBlockPointNum = 1;
    p.checkTerrainConnectivity = false;

    TerrainAnalysisCore terrain(p);
    terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

    std::vector<float> scan;
    appendPoint(scan, -5.5f, 0.0f, 0.0f);
    appendPoint(scan, 0.0f, -5.5f, 0.0f);
    const TerrainResult result = terrain.process(scan.data(), 2, 0.0);
    EXPECT_EQ(result.n_points, 2);
  }
}

// Verify zero-alloc plane fitting keeps exact tilted gradient, excludes above-threshold
// obstacle returns from the fit, and rejects sparse cells with fewer than 3 samples.
TEST(TerrainCore, GroundPlaneFitParity) {
  TerrainParams p = smallTerrainParams();
  p.planarVoxelSize = 0.25;
  p.planarVoxelHalfWidth = 6;
  p.terrainVoxelHalfWidth = 4;
  p.obstacleHeightThre = 0.20;
  p.minBlockPointNum = 1;
  p.checkTerrainConnectivity = false;

  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(1.0, -0.5, 0.0, 0.0, 0.0, 0.0);

  std::vector<float> scan;
  // Tilted ground patch with a missing corner neighbor and a vertical obstacle return.
  for (int gx = -1; gx <= 1; ++gx) {
    for (int gy = -1; gy <= 1; ++gy) {
      if (gx == 1 && gy == 1) continue;
      for (const float dx : {-0.06f, 0.06f}) {
        for (const float dy : {-0.06f, 0.06f}) {
          const float rx = gx * 0.25f + dx;
          const float ry = gy * 0.25f + dy;
          appendPoint(scan, 1.0f + rx, -0.5f + ry, -0.4f + 0.24f * rx - 0.16f * ry);
        }
      }
    }
  }
  // Two center anchor points keep the cell median at -0.4 with the obstacle present.
  appendPoint(scan, 1.0f, -0.5f, -0.4f);
  appendPoint(scan, 1.0f, -0.5f, -0.4f);
  // High obstacle return inside center cell (must not pull fitted plane).
  appendPoint(scan, 1.04f, -0.46f, 0.35f);
  // Isolated single-point cell far from patch (< 3 fit samples -> NaN elevation).
  appendPoint(scan, 2.25f, -0.5f, -0.4f);

  const TerrainResult result =
      terrain.process(scan.data(), static_cast<int>(scan.size() / 4), 0.0);
  const int w = result.map_width;
  const int hw = p.planarVoxelHalfWidth;
  EXPECT_NEAR(result.elevation_map[w * hw + hw], -0.4f, 1e-4f);
  EXPECT_TRUE(std::isnan(result.elevation_map[w * (hw + 5) + hw]));

  bool found_obstacle = false;
  for (std::size_t i = 0; i < result.terrain_points.size(); i += 4) {
    const float px = result.terrain_points[i];
    const float py = result.terrain_points[i + 1];
    const float pz = result.terrain_points[i + 2];
    const float h = result.terrain_points[i + 3];
    if (std::fabs(px - 1.04f) < 1e-4f && std::fabs(py + 0.46f) < 1e-4f && pz > 0.3f) {
      found_obstacle = true;
      const float expected_ground = -0.4f + 0.24f * 0.04f - 0.16f * 0.04f;
      EXPECT_NEAR(h, 0.35f - expected_ground, 1e-4f);
    } else if (px < 1.5f) {
      EXPECT_NEAR(h, 0.0f, 1e-4f);
    }
  }
  EXPECT_TRUE(found_obstacle);
}

// Points in the 1-cell halo outside [0, pw) must contribute to border cell 3x3 counts.
TEST(TerrainCore, PlanarCountBorderParity) {
  TerrainParams p = smallTerrainParams();
  p.terrainVoxelHalfWidth = 4;
  p.terrainVoxelSize = 1.0;
  p.planarVoxelHalfWidth = 2;  // pw = 5, indices 0..4 cover [-1.25, +1.25)
  p.planarVoxelSize = 0.5;
  p.minBlockPointNum = 3;
  p.checkTerrainConnectivity = false;

  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  std::vector<float> scan;
  // One point inside border cell ix=4 (x=1.0) plus two points in outer halo ix=5 (x=1.5).
  appendPoint(scan, 1.0f, 0.0f, 0.0f);
  appendPoint(scan, 1.5f, 0.0f, 0.0f);
  appendPoint(scan, 1.5f, 0.05f, 0.0f);
  // Isolated interior cell with only 2 points (< minBlockPointNum=3 -> excluded).
  appendPoint(scan, -1.0f, 0.0f, 0.0f);
  appendPoint(scan, -1.0f, 0.05f, 0.0f);

  const TerrainResult result =
      terrain.process(scan.data(), static_cast<int>(scan.size() / 4), 0.0);
  ASSERT_EQ(result.n_points, 1);
  EXPECT_NEAR(result.terrain_points[0], 1.0f, 1e-5f);
}

// Sort-based compaction must keep highest z, prefer newer timestamp on <=1e-4f ties,
// and enforce per-voxel and global point limits safely across OpenMP worker threads.
TEST(TerrainCore, CompactTieBreakAndLimit) {
  TerrainParams p = smallTerrainParams();
  p.terrainVoxelHalfWidth = 6;  // 169 voxels >= 100 exercises OpenMP parallel filterVoxels
  p.planarVoxelHalfWidth = 10;
  p.planarVoxelSize = 0.5;
  p.scanVoxelSize = 0.1;
  p.decayTime = 1.0;
  p.noDecayDis = 0.0;
  p.voxelPointUpdateThre = 1;
  p.voxelTimeUpdateThre = 0.0;
  p.maxPointsPerVoxel = 4;
  p.maxStoredPoints = 32;
  p.workerThreads = 2;
  p.checkTerrainConnectivity = false;

  TerrainAnalysisCore terrain(p);
  terrain.updateVehicle(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

  // Frame 0: seed point at (0.01, 0.01, 0.20) with t=0.0.
  std::vector<float> frame0;
  appendPoint(frame0, 0.01f, 0.01f, 0.20f);
  terrain.process(frame0.data(), 1, 0.0);

  // Frame 1 at t=0.8: near-equal height (within 1e-4f) in same scan voxel must refresh timestamp,
  // plus many spread points across voxels to trigger leaf coarsening and global limit.
  std::vector<float> frame1;
  appendPoint(frame1, 0.02f, 0.02f, 0.20005f);
  for (int vx = -4; vx <= 4; ++vx) {
    for (int vy = -4; vy <= 4; ++vy) {
      if (vx == 0 && vy == 0) continue;
      for (int k = 0; k < 12; ++k) {
        appendPoint(frame1, vx + 0.15f * (k % 4) - 0.2f, vy + 0.15f * (k / 4) - 0.2f,
                    0.05f * k - 0.2f);
      }
    }
  }
  terrain.process(frame1.data(), static_cast<int>(frame1.size() / 4), 0.8);
  EXPECT_LE(terrain.storedPointCount(), p.maxStoredPoints);

  // Frame 2 at t=1.2: t=0.0 would have decayed (1.2 - 0.0 >= 1.0), whereas refreshed t=0.8 survives.
  const std::vector<float> empty_scan;
  const TerrainResult after_decay = terrain.process(empty_scan.data(), 0, 1.2);
  bool refreshed_survived = false;
  for (std::size_t i = 0; i < after_decay.terrain_points.size(); i += 4) {
    if (std::fabs(after_decay.terrain_points[i] - 0.02f) < 1e-4f &&
        std::fabs(after_decay.terrain_points[i + 1] - 0.02f) < 1e-4f) {
      refreshed_survived = true;
    }
  }
  EXPECT_TRUE(refreshed_survived);
}
