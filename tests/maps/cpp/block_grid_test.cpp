#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <tuple>
#include <vector>

#include "lingtu/maps/layers/block_grid.hpp"

namespace {

using lingtu::maps::BlockGridConfig;
using lingtu::maps::BlockGridRoi;
using lingtu::maps::PersistentBlockGrid;

std::filesystem::path TempDir() {
  const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
  auto path = std::filesystem::temp_directory_path() /
              ("lingtu_block_grid_test_" + std::to_string(stamp));
  std::filesystem::create_directories(path);
  return path;
}

BlockGridConfig TestConfig() {
  BlockGridConfig config;
  config.cell_size_m = 1.0F;
  config.block_size = 4;
  config.hit_log_odds = 1.0F;
  config.miss_log_odds = 1.0F;
  config.prune_abs_log_odds_below = 0.01F;
  return config;
}

void TestRayFreeSpaceAndPersistenceRoundTrip() {
  auto root = TempDir();
  const auto artifact = root / "grid.ltbg";

  PersistentBlockGrid grid(TestConfig());
  grid.SetFrame("map");
  grid.SetStampNs(1234);
  grid.InsertRay(0.0F, 0.0F, 0.0F, 3.2F, 0.0F, 0.0F);
  assert(grid.CellCount() >= 4U);
  assert(grid.OccupancyProbability(0.1F, 0.0F, 0.0F) < 0.5F);
  assert(grid.Contains(3.2F, 0.0F, 0.0F));

  grid.SaveBinary(artifact);
  std::string error;
  assert(PersistentBlockGrid::ValidateBinary(artifact, &error));
  assert(error.empty());

  const auto loaded = PersistentBlockGrid::LoadBinary(artifact);
  assert(loaded.CellCount() == grid.CellCount());
  assert(loaded.Contains(3.2F, 0.0F, 0.0F));
  assert(loaded.OccupancyProbability(0.1F, 0.0F, 0.0F) < 0.5F);

  std::filesystem::remove_all(root);
}

void TestColumnClearDecayAndRoiSnapshot() {
  PersistentBlockGrid grid(TestConfig());
  grid.InsertHit(1.2F, 1.2F, 0.2F);
  grid.InsertHit(1.2F, 1.2F, 2.2F);
  grid.InsertHit(5.2F, 1.2F, 0.2F);
  assert(grid.CellCount() == 3U);

  const std::size_t cleared = grid.ClearColumn(1.2F, 1.2F);
  assert(cleared == 2U);
  assert(grid.CellCount() == 1U);
  assert(!grid.Contains(1.2F, 1.2F, 0.2F));
  assert(grid.Contains(5.2F, 1.2F, 0.2F));

  BlockGridRoi roi;
  roi.enabled = true;
  roi.min_x_m = 5.0F;
  roi.max_x_m = 6.0F;
  roi.min_y_m = 1.0F;
  roi.max_y_m = 2.0F;
  roi.min_z_m = 0.0F;
  roi.max_z_m = 1.0F;
  roi.max_cells = 1U;
  const auto snapshot = grid.Snapshot(roi);
  assert(snapshot.Size() == 1U);
  assert(snapshot.center_x_m[0] > 5.0F);

  const auto generation = grid.Generation();
  assert(grid.Decay(0.9F) == 0U);
  assert(grid.Generation() == generation + 1U);
  const std::size_t pruned = grid.Decay(0.0F);
  assert(pruned == 1U);
  assert(grid.CellCount() == 0U);
}

void TestBatchedBandClearAndDeterministicCap() {
  PersistentBlockGrid grid(TestConfig());
  grid.InsertHit(1.2F, 1.2F, 0.2F);
  grid.InsertHit(1.2F, 1.2F, 4.2F);
  grid.InsertHit(2.2F, 1.2F, 0.2F);
  const float columns[] = {1.2F, 1.2F, 2.2F, 1.2F};
  assert(grid.ClearColumns(columns, 2U, -1.0F, 2.0F) == 2U);
  assert(grid.Contains(1.2F, 1.2F, 4.2F));
  assert(grid.CellCount() == 1U);

  PersistentBlockGrid capped(TestConfig());
  capped.InsertHit(9.2F, 0.2F, 0.2F);
  capped.InsertHit(2.2F, 0.2F, 0.2F);
  capped.InsertHit(1.2F, 0.2F, 0.2F);
  BlockGridRoi roi;
  roi.enabled = true;
  roi.min_x_m = -10.0F;
  roi.max_x_m = 10.0F;
  roi.min_y_m = -1.0F;
  roi.max_y_m = 1.0F;
  roi.min_z_m = -1.0F;
  roi.max_z_m = 1.0F;
  roi.max_cells = 2U;
  const auto first = capped.Snapshot(roi);
  const auto second = capped.Snapshot(roi);
  assert(first.ix == second.ix);
  assert(first.Size() == 2U);
  assert(first.ix[0] == 1);
  assert(first.ix[1] == 2);
}

void TestMalformedBinaryRejected() {
  auto root = TempDir();
  const auto artifact = root / "bad.ltbg";
  {
    std::ofstream file(artifact, std::ios::binary | std::ios::trunc);
    file << "not a block grid";
  }
  std::string error;
  assert(!PersistentBlockGrid::ValidateBinary(artifact, &error));
  assert(!error.empty());
  bool threw = false;
  try {
    static_cast<void>(PersistentBlockGrid::LoadBinary(artifact));
  } catch (...) {
    threw = true;
  }
  assert(threw);
  std::filesystem::remove_all(root);
}

void TestRayCapacityRejectionIsAtomic() {
  auto config = TestConfig();
  config.max_runtime_cells = 3U;
  config.max_runtime_blocks = 8U;
  PersistentBlockGrid grid(config);

  const float origins[] = {0.0F, 0.0F, 0.0F};
  const float hits[] = {3.2F, 0.0F, 0.0F};
  const auto stats = grid.InsertRays(origins, hits, 1U);

  assert(stats.rays == 1U);
  assert(stats.capacity_rejections > 0U);
  assert(stats.free_updates == 0U);
  assert(stats.hit_updates == 0U);
  assert(grid.CellCount() == 0U);
  assert(grid.OccupancyProbability(0.1F, 0.0F, 0.0F) == 0.5F);
  assert(grid.OccupancyProbability(3.2F, 0.0F, 0.0F) == 0.5F);
}

void TestRayMissesClearPreviouslyOccupiedCell() {
  PersistentBlockGrid grid;
  grid.InsertHit(1.25F, 0.05F, 0.05F);
  assert(grid.Contains(1.25F, 0.05F, 0.05F));

  // One miss is weaker than one hit under the production log-odds. A second
  // observed-free ray crossing the same voxel moves it below the threshold.
  grid.InsertRay(0.05F, 0.05F, 0.05F, 2.25F, 0.05F, 0.05F);
  assert(grid.Contains(1.25F, 0.05F, 0.05F));
  grid.InsertRay(0.05F, 0.05F, 0.05F, 2.25F, 0.05F, 0.05F);
  assert(!grid.Contains(1.25F, 0.05F, 0.05F));
}

void TestSaveRejectsArtifactAbovePersistedLimit() {
  auto root = TempDir();
  const auto artifact = root / "too_large.ltbg";
  auto config = TestConfig();
  config.max_runtime_cells = 8U;
  config.max_persisted_cells = 1U;
  PersistentBlockGrid grid(config);
  grid.InsertHit(0.2F, 0.2F, 0.2F);
  grid.InsertHit(1.2F, 0.2F, 0.2F);
  assert(grid.CellCount() == 2U);

  bool threw = false;
  try {
    grid.SaveBinary(artifact);
  } catch (const std::runtime_error &) {
    threw = true;
  }
  assert(threw);
  assert(!std::filesystem::exists(artifact));
  std::filesystem::remove_all(root);
}

// Verifies single-origin DDA matches multi-origin, corner-safe clearing, and ROI snapshot parity.
void TestSingleOriginDdaAndRoiParity() {
  BlockGridConfig config = TestConfig();
  config.cell_size_m = 0.25F;
  config.block_size = 4;
  PersistentBlockGrid multi(config);
  PersistentBlockGrid single(config);

  const float ox = -0.30F;
  const float oy = 0.40F;
  const float oz = 0.15F;
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const std::vector<float> hits{
      2.10F, 0.40F, 0.15F,
      -2.40F, -1.35F, 0.90F,
      0.85F, 1.95F, -0.60F,
      5.50F, 2.20F, 0.40F,  // clipped by max_range_m
      ox, oy, oz,           // zero-length skipped
      nan, 0.0F, 0.0F,      // non-finite skipped
  };
  const std::size_t ray_count = hits.size() / 3U;
  std::vector<float> origins(hits.size());
  for (std::size_t i = 0U; i < ray_count; ++i) {
    origins[i * 3U] = ox;
    origins[i * 3U + 1U] = oy;
    origins[i * 3U + 2U] = oz;
  }

  const auto stats_multi = multi.InsertRays(origins.data(), hits.data(), ray_count, 3.0F);
  const auto stats_single = single.InsertRays(ox, oy, oz, hits.data(), ray_count, 3.0F);
  assert(stats_multi.rays == stats_single.rays);
  assert(stats_multi.free_updates == stats_single.free_updates);
  assert(stats_multi.hit_updates == stats_single.hit_updates);
  assert(stats_multi.total_cells == stats_single.total_cells);

  const auto snap_multi = multi.Snapshot();
  const auto snap_single = single.Snapshot();
  assert(snap_multi.ix == snap_single.ix);
  assert(snap_multi.iy == snap_single.iy);
  assert(snap_multi.iz == snap_single.iz);
  assert(snap_multi.occupancy_probability == snap_single.occupancy_probability);
  assert(snap_multi.hit_count == snap_single.hit_count);
  assert(snap_multi.miss_count == snap_single.miss_count);

  // Corner-safe 45-degree diagonal ray clears (1,1,0) without clearing (1,0,0) or (0,1,0).
  PersistentBlockGrid corner(TestConfig());
  corner.InsertHit(1.5F, 0.5F, 0.5F);
  corner.InsertHit(0.5F, 1.5F, 0.5F);
  corner.InsertHit(1.5F, 1.5F, 0.5F);
  const float diag_hit[3] = {2.1F, 2.1F, 0.1F};
  for (int i = 0; i < 3; ++i) {
    corner.InsertRays(0.1F, 0.1F, 0.1F, diag_hit, 1U);
  }
  assert(!corner.Contains(1.5F, 1.5F, 0.5F));
  assert(corner.Contains(1.5F, 0.5F, 0.5F));
  assert(corner.Contains(0.5F, 1.5F, 0.5F));

  // Verify ROI block-cull + nth_element snapshot matches brute-force full snapshot filtering.
  BlockGridRoi roi;
  roi.enabled = true;
  roi.min_x_m = -1.25F;
  roi.max_x_m = 1.50F;
  roi.min_y_m = -0.50F;
  roi.max_y_m = 1.50F;
  roi.min_z_m = -0.50F;
  roi.max_z_m = 0.75F;
  roi.max_cells = 7U;
  const auto got_roi = single.Snapshot(roi);

  const double cx0 = 0.5 * (roi.min_x_m + roi.max_x_m);
  const double cy0 = 0.5 * (roi.min_y_m + roi.max_y_m);
  const double cz0 = 0.5 * (roi.min_z_m + roi.max_z_m);
  struct RefEntry {
    double dist2;
    std::size_t idx;
  };
  std::vector<RefEntry> ref;
  for (std::size_t i = 0U; i < snap_single.Size(); ++i) {
    const float x = snap_single.center_x_m[i];
    const float y = snap_single.center_y_m[i];
    const float z = snap_single.center_z_m[i];
    if (x < roi.min_x_m || x > roi.max_x_m || y < roi.min_y_m || y > roi.max_y_m ||
        z < roi.min_z_m || z > roi.max_z_m) {
      continue;
    }
    const double dx = static_cast<double>(x) - cx0;
    const double dy = static_cast<double>(y) - cy0;
    const double dz = static_cast<double>(z) - cz0;
    ref.push_back({dx * dx + dy * dy + dz * dz, i});
  }
  std::sort(ref.begin(), ref.end(), [&](const RefEntry &a, const RefEntry &b) {
    return std::tie(a.dist2, snap_single.ix[a.idx], snap_single.iy[a.idx], snap_single.iz[a.idx]) <
           std::tie(b.dist2, snap_single.ix[b.idx], snap_single.iy[b.idx], snap_single.iz[b.idx]);
  });
  if (ref.size() > roi.max_cells) {
    ref.resize(roi.max_cells);
  }
  std::sort(ref.begin(), ref.end(), [&](const RefEntry &a, const RefEntry &b) {
    return std::tie(snap_single.ix[a.idx], snap_single.iy[a.idx], snap_single.iz[a.idx]) <
           std::tie(snap_single.ix[b.idx], snap_single.iy[b.idx], snap_single.iz[b.idx]);
  });
  assert(got_roi.Size() == ref.size());
  for (std::size_t i = 0U; i < ref.size(); ++i) {
    const std::size_t r = ref[i].idx;
    assert(got_roi.ix[i] == snap_single.ix[r]);
    assert(got_roi.iy[i] == snap_single.iy[r]);
    assert(got_roi.iz[i] == snap_single.iz[r]);
    assert(got_roi.occupancy_probability[i] == snap_single.occupancy_probability[r]);
    assert(got_roi.hit_count[i] == snap_single.hit_count[r]);
    assert(got_roi.miss_count[i] == snap_single.miss_count[r]);
  }
}

}  // namespace

int main() {
  TestRayFreeSpaceAndPersistenceRoundTrip();
  TestColumnClearDecayAndRoiSnapshot();
  TestBatchedBandClearAndDeterministicCap();
  TestMalformedBinaryRejected();
  TestRayCapacityRejectionIsAtomic();
  TestRayMissesClearPreviouslyOccupiedCell();
  TestSaveRejectsArtifactAbovePersistedLimit();
  TestSingleOriginDdaAndRoiParity();
  return 0;
}
