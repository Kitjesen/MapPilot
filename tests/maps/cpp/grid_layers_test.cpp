#include "lingtu/maps/layers/cost.hpp"
#include "lingtu/maps/layers/elevation.hpp"
#include "lingtu/maps/layers/esdf.hpp"
#include "lingtu/maps/layers/terrain.hpp"
#include "lingtu/maps/layers/exploration.hpp"
#include "lingtu/maps/layers/grid.hpp"

#include <cassert>
#include <cmath>
#include <limits>
#include <random>
#include <utility>
#include <vector>

using namespace lingtu::maps::layers;

static void testElevationUsesRowYColX() {
  const std::vector<float> xyz = {
      2.0f, 1.0f, 0.5f,
      2.0f, 1.0f, 1.5f,
  };

  auto result = buildElevationMap(xyz, 0.0, 0.0, 1.0, 5.0, -1.0, 3.0);

  assert(result.maxZ.rows == 10);
  assert(result.maxZ.cols == 10);
  assert(result.valid[static_cast<size_t>(6 * 10 + 7)] == 1);
  assert(result.valid[static_cast<size_t>(7 * 10 + 6)] == 0);
  assert(result.minZ.data[static_cast<size_t>(6 * 10 + 7)] == 0.5f);
  assert(result.maxZ.data[static_cast<size_t>(6 * 10 + 7)] == 1.5f);
  assert(result.clearance.data[static_cast<size_t>(6 * 10 + 7)] == 1.0f);
}

static void testEsdfGradientAxesMatchXY() {
  Grid2D occ = makeGrid2D(5, 5, 1.0, 0.0, 0.0, 0.0f);
  for (int row = 0; row < 5; ++row) {
    occ.data[static_cast<size_t>(occ.index(row, 0))] = 100.0f;
  }

  auto esdf = computeEsdf(occ, 50.0f);

  assert(std::fabs(esdf.gradX.data[static_cast<size_t>(esdf.gradX.index(2, 2))]) > 0.5f);
  assert(std::fabs(esdf.gradY.data[static_cast<size_t>(esdf.gradY.index(2, 2))]) < 0.1f);
  assert(esdf.distance.data[static_cast<size_t>(esdf.distance.index(2, 2))] > 0.0f);
  assert(esdf.distance.data[static_cast<size_t>(esdf.distance.index(2, 0))] < 0.0f);
}

static void testTerrainRiskCombinesSlopeStepAndRoughness() {
  ElevationMapResult elevation;
  elevation.minZ = makeGrid2D(3, 3, 1.0, 0.0, 0.0, 0.0f);
  elevation.maxZ = makeGrid2D(3, 3, 1.0, 0.0, 0.0, 0.0f);
  elevation.clearance = makeGrid2D(3, 3, 1.0, 0.0, 0.0, 0.0f);
  elevation.valid.assign(9, 1);

  elevation.maxZ.data[static_cast<size_t>(elevation.maxZ.index(1, 1))] = 0.4f;

  TerrainRiskParams params;
  params.maxSlopeDeg = 30.0f;
  params.criticalStepM = 0.25f;
  params.roughnessCriticalM = 0.1f;

  auto risk = computeTerrainRisk(elevation, params);

  assert(risk.risk.data[static_cast<size_t>(risk.risk.index(1, 1))] >= 99.0f);
  assert(risk.stepHeight.data[static_cast<size_t>(risk.stepHeight.index(1, 1))] >= 0.39f);
  assert(risk.roughness.data[static_cast<size_t>(risk.roughness.index(1, 1))] > 0.0f);
}

static void testFusedCostPreservesHardCellsAndUsesRiskLayers() {
  Grid2D cost = makeGrid2D(3, 3, 1.0, 0.0, 0.0, 0.0f);
  cost.data[static_cast<size_t>(cost.index(0, 0))] = 100.0f;

  Grid2D slope = makeGrid2D(3, 3, 1.0, 0.0, 0.0, 0.0f);
  slope.data[static_cast<size_t>(slope.index(1, 1))] = 40.0f;

  Grid2D esdf = makeGrid2D(3, 3, 1.0, 0.0, 0.0, 2.0f);
  esdf.data[static_cast<size_t>(esdf.index(1, 2))] = 0.25f;

  Grid2D terrain = makeGrid2D(3, 3, 1.0, 0.0, 0.0, 0.0f);
  terrain.data[static_cast<size_t>(terrain.index(2, 2))] = 80.0f;

  TraversabilityParams params;
  params.maxSlopeDeg = 35.0f;
  params.safeDistance = 1.0f;
  params.proximityCap = 50.0f;

  auto fused = fuseTraversabilityCost(cost, slope, esdf, terrain, params);

  assert(fused.data[static_cast<size_t>(fused.index(0, 0))] == 100.0f);
  assert(fused.data[static_cast<size_t>(fused.index(1, 1))] == 100.0f);
  assert(fused.data[static_cast<size_t>(fused.index(1, 2))] >= 37.0f);
  assert(fused.data[static_cast<size_t>(fused.index(2, 2))] == 80.0f);
}

static void testExplorationEncodingPreservesUnknownSpace() {
  Grid2D cost = makeGrid2D(2, 3, 0.2, -1.0, -1.0, 0.0f);
  cost.data = {0.0F, 20.0F, 65.0F, 100.0F, 0.0F, 90.0F};
  const std::vector<std::uint8_t> observed = {1, 1, 1, 1, 0, 0};

  const auto encoded = encodeExplorationOccupancy(cost, observed);

  assert((encoded == std::vector<std::int8_t>{0, 0, 100, 100, -1, -1}));
}

static std::vector<float> bruteForceEdt1D(const std::vector<float>& f) {
  const int n = static_cast<int>(f.size());
  const float inf = 1e20f;
  std::vector<float> out(static_cast<size_t>(n), inf);
  for (int q = 0; q < n; ++q) {
    double best = std::numeric_limits<double>::infinity();
    for (int p = 0; p < n; ++p) {
      const float fp = f[static_cast<size_t>(p)];
      if (!std::isfinite(fp) || fp >= inf * 0.5f) {
        continue;
      }
      const double diff = static_cast<double>(q - p);
      const double val = diff * diff + static_cast<double>(fp);
      if (val < best) {
        best = val;
      }
    }
    if (std::isfinite(best)) {
      out[static_cast<size_t>(q)] = static_cast<float>(best);
    }
  }
  return out;
}

static std::vector<float> bruteForceEsdf2D(const Grid2D& occ, float threshold) {
  const int n = occ.rows * occ.cols;
  std::vector<float> out(static_cast<size_t>(n), 0.0f);
  for (int r = 0; r < occ.rows; ++r) {
    for (int c = 0; c < occ.cols; ++c) {
      const bool isObs = occ.data[static_cast<size_t>(occ.index(r, c))] >= threshold;
      double bestSq = std::numeric_limits<double>::infinity();
      for (int r2 = 0; r2 < occ.rows; ++r2) {
        for (int c2 = 0; c2 < occ.cols; ++c2) {
          const bool otherObs = occ.data[static_cast<size_t>(occ.index(r2, c2))] >= threshold;
          if (otherObs == isObs) {
            continue;
          }
          const double dr = static_cast<double>(r - r2);
          const double dc = static_cast<double>(c - c2);
          bestSq = std::min(bestSq, dr * dr + dc * dc);
        }
      }
      const double dist = std::sqrt(bestSq) * occ.resolution;
      out[static_cast<size_t>(occ.index(r, c))] = static_cast<float>(isObs ? -dist : dist);
    }
  }
  return out;
}

// Verifies Felzenszwalb-Huttenlocher 1D EDT on multi-pop regressions, edge
// cases (empty, single-cell, inf/NaN), and 80 seeded random arrays.
static void testEdt1DReference() {
  const auto check = [](const std::vector<float>& input) {
    const auto got = distanceTransform1D(input);
    const auto ref = bruteForceEdt1D(input);
    assert(got.size() == ref.size());
    for (size_t i = 0; i < ref.size(); ++i) {
      assert(std::fabs(got[i] - ref[i]) < 1e-5f);
    }
  };

  {
    const auto got = distanceTransform1D({0.0f, 10.0f, 0.0f});
    assert(got.size() == 3U);
    assert(std::fabs(got[0] - 0.0f) < 1e-5f);
    assert(std::fabs(got[1] - 1.0f) < 1e-5f);
    assert(std::fabs(got[2] - 0.0f) < 1e-5f);
  }
  check({0.0f, 2.0f, 5.0f, 9.0f, 0.0f});
  check({});
  check({0.0f});
  check({1e20f});
  check({1e20f, 1e20f, 1e20f});
  check({0.0f, 0.0f, 0.0f, 0.0f});
  check({1e20f, 0.0f, 1e20f, 1e20f, 5.0f, 1e20f});
  check({
      std::numeric_limits<float>::infinity(),
      0.0f,
      std::numeric_limits<float>::quiet_NaN(),
      5.0f,
  });

  std::mt19937 rng(20261122U);
  std::uniform_int_distribution<int> lenDist(1, 64);
  std::uniform_int_distribution<int> kindDist(0, 3);
  std::uniform_real_distribution<float> valDist(0.0f, 50.0f);
  for (int trial = 0; trial < 80; ++trial) {
    const int len = lenDist(rng);
    std::vector<float> f(static_cast<size_t>(len), 1e20f);
    for (int i = 0; i < len; ++i) {
      const int kind = kindDist(rng);
      if (kind == 0) {
        f[static_cast<size_t>(i)] = 0.0f;
      } else if (kind == 1 || kind == 2) {
        f[static_cast<size_t>(i)] = valDist(rng);
      }
    }
    check(f);
  }
}

// Verifies 2D signed ESDF on 5x5 asymmetric grid and 25x25 indoor room with
// perimeter walls, doorway partition, and interior pillars against O(N^2) ref.
static void testEsdfReference() {
  const auto checkGrid = [](const Grid2D& occ) {
    const auto esdf = computeEsdf(occ, 50.0f);
    const auto ref = bruteForceEsdf2D(occ, 50.0f);
    assert(esdf.distance.data.size() == ref.size());
    for (size_t i = 0; i < ref.size(); ++i) {
      assert(std::fabs(esdf.distance.data[i] - ref[i]) < 1e-5f);
    }
  };

  // Edge cases: all-free, all-occupied, and 1x1 grids.
  {
    const auto allFree = computeEsdf(makeGrid2D(3, 3, 0.2, 0.0, 0.0, 0.0f), 50.0f);
    for (float d : allFree.distance.data) {
      assert(std::isinf(d) && d > 0.0f);
    }
    const auto allObs = computeEsdf(makeGrid2D(3, 3, 0.2, 0.0, 0.0, 100.0f), 50.0f);
    for (float d : allObs.distance.data) {
      assert(std::isinf(d) && d < 0.0f);
    }
    const auto singleFree = computeEsdf(makeGrid2D(1, 1, 0.2, 0.0, 0.0, 0.0f), 50.0f);
    assert(std::isinf(singleFree.distance.data[0]) && singleFree.distance.data[0] > 0.0f);
  }

  // 5x5 asymmetric obstacle layout.
  {
    Grid2D occ = makeGrid2D(5, 5, 0.25, 0.0, 0.0, 0.0f);
    occ.data[static_cast<size_t>(occ.index(0, 0))] = 100.0f;
    occ.data[static_cast<size_t>(occ.index(0, 1))] = 100.0f;
    occ.data[static_cast<size_t>(occ.index(1, 0))] = 100.0f;
    occ.data[static_cast<size_t>(occ.index(3, 3))] = 100.0f;
    occ.data[static_cast<size_t>(occ.index(4, 2))] = 100.0f;
    checkGrid(occ);
  }

  // 25x25 indoor room with perimeter walls, doorway partition, and pillars.
  {
    Grid2D room = makeGrid2D(25, 25, 0.20, 0.0, 0.0, 0.0f);
    for (int r = 0; r < 25; ++r) {
      for (int c = 0; c < 25; ++c) {
        if (r == 0 || r == 24 || c == 0 || c == 24) {
          room.data[static_cast<size_t>(room.index(r, c))] = 100.0f;
        }
      }
    }
    for (int r = 1; r < 24; ++r) {
      if (r < 10 || r > 14) {
        room.data[static_cast<size_t>(room.index(r, 12))] = 100.0f;
      }
    }
    for (int r = 5; r <= 7; ++r) {
      for (int c = 5; c <= 7; ++c) {
        room.data[static_cast<size_t>(room.index(r, c))] = 100.0f;
      }
    }
    for (int r = 17; r <= 19; ++r) {
      for (int c = 18; c <= 20; ++c) {
        room.data[static_cast<size_t>(room.index(r, c))] = 100.0f;
      }
    }
    checkGrid(room);
  }

  // Non-square rectangular grids exercise hoisted 1D scratch reuse across row/col sizes.
  std::mt19937 rng(20261123U);
  std::bernoulli_distribution obstacleDist(0.18);
  for (const auto [rows, cols] : std::vector<std::pair<int, int>>{{13, 29}, {29, 13}, {7, 41}}) {
    Grid2D rect = makeGrid2D(rows, cols, 0.15, -1.0, 2.0, 0.0f);
    for (int i = 0; i < rows * cols; ++i) {
      rect.data[static_cast<size_t>(i)] = obstacleDist(rng) ? 100.0f : 0.0f;
    }
    rect.data[0] = 100.0f;
    rect.data[static_cast<size_t>(rows * cols - 1)] = 0.0f;
    checkGrid(rect);
  }
}

int main() {
  testElevationUsesRowYColX();
  testEsdfGradientAxesMatchXY();
  testTerrainRiskCombinesSlopeStepAndRoughness();
  testFusedCostPreservesHardCellsAndUsesRiskLayers();
  testExplorationEncodingPreservesUnknownSpace();
  testEdt1DReference();
  testEsdfReference();
  return 0;
}
