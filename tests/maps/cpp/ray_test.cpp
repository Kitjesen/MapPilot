#include "lingtu/maps/io/pcd.hpp"
#include "lingtu/maps/layers/surface.hpp"
#include "lingtu/maps/octomap/rays.hpp"
#include "lingtu/maps/octomap/sampled.hpp"

#include <octomap/OcTree.h>

#include <cassert>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace {

using lingtu::maps::PointXyz;

class TempDirectory {
 public:
  explicit TempDirectory(const std::string& label) {
    const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
    path_ = std::filesystem::temp_directory_path() /
            ("lingtu_maps_ray_test_" + label + "_" + std::to_string(stamp));
    std::filesystem::create_directories(path_ / "patches");
  }

  ~TempDirectory() { std::filesystem::remove_all(path_); }

  const std::filesystem::path& path() const { return path_; }

 private:
  std::filesystem::path path_;
};

void WriteText(const std::filesystem::path& path, const std::string& text) {
  std::ofstream stream(path, std::ios::binary | std::ios::trunc);
  stream << text;
  assert(stream.good());
}

void WriteBundle(const std::filesystem::path& directory,
                 const std::vector<PointXyz>& retained,
                 const std::vector<std::vector<PointXyz>>& scans) {
  std::string error;
  assert(lingtu::maps::WriteBinaryXyzPcd(directory / "map.pcd", retained, &error));
  std::string poses;
  for (std::size_t index = 0; index < scans.size(); ++index) {
    const auto name = std::to_string(index) + ".pcd";
    assert(lingtu::maps::WriteBinaryXyzPcd(
        directory / "patches" / name, scans[index], &error));
    poses += name + " 0 0 0 1 0 0 0\n";
  }
  WriteText(directory / "poses.txt", poses);
  WriteText(directory / "scan_origin.txt", "lidar_origin_in_patch 0.05 0.05 0.05\n");
}

const octomap::OcTreeNode* NodeAt(const octomap::OcTree& tree, const PointXyz& point) {
  return tree.search(point.x, point.y, point.z);
}

void TestDroppedEndpointKeepsMeasuredPrefix() {
  TempDirectory directory("dropped_prefix");
  const PointXyz dropped{2.05F, 0.05F, 0.05F};
  const PointXyz retained{0.05F, 2.05F, 0.05F};
  WriteBundle(directory.path(), {retained}, {{dropped, retained}});

  octomap::OcTree tree(0.1);
  const auto stats = lingtu::maps::PopulateSavedRayOctomap(tree, directory.path());
  assert(stats.valid_endpoints == 2U);
  assert(stats.retained_endpoints == 1U);
  assert(stats.dropped_endpoints == 1U);
  assert(stats.valid_endpoints == stats.retained_endpoints + stats.dropped_endpoints);
  assert(stats.inserted_points() == stats.retained_endpoints);
  const auto* prefix = tree.search(0.55, 0.05, 0.05);
  assert(prefix != nullptr && !tree.isNodeOccupied(prefix));
  assert(NodeAt(tree, dropped) == nullptr);
  assert(NodeAt(tree, retained) != nullptr && tree.isNodeOccupied(NodeAt(tree, retained)));
}

void TestNearbyRetainedPointKeepsMeasuredEndpoint() {
  TempDirectory directory("nearby_retained_endpoint");
  const PointXyz retained{0.087589838F, 0.103406139F, -0.328530699F};
  const PointXyz measured{0.099648373F, 0.097906159F, -0.310658816F};
  WriteBundle(directory.path(), {retained}, {{measured}});

  octomap::OcTree tree(0.05);
  const auto stats = lingtu::maps::PopulateSavedRayOctomap(tree, directory.path());
  assert(stats.valid_endpoints == 1U);
  assert(stats.retained_endpoints == 1U);
  assert(stats.dropped_endpoints == 0U);
  assert(NodeAt(tree, measured) != nullptr && tree.isNodeOccupied(NodeAt(tree, measured)));
  assert(NodeAt(tree, retained) == nullptr);
}

void TestRetainedPointBeyondFiveCentimetresDoesNotMatch() {
  TempDirectory directory("retained_endpoint_too_far");
  const PointXyz retained{1.101F, 0.05F, 0.05F};
  const PointXyz measured{1.05F, 0.05F, 0.05F};
  const PointXyz anchor{0.05F, 2.05F, 0.05F};
  WriteBundle(directory.path(), {retained, anchor}, {{measured, anchor}});

  octomap::OcTree tree(0.02);
  const auto stats = lingtu::maps::PopulateSavedRayOctomap(tree, directory.path());
  assert(stats.valid_endpoints == 2U);
  assert(stats.retained_endpoints == 1U);
  assert(stats.dropped_endpoints == 1U);
  const auto* measured_node = NodeAt(tree, measured);
  assert(measured_node == nullptr || !tree.isNodeOccupied(measured_node));
}

void TestRetainedEndpointMatchUsesThreeDimensionalDistance() {
  TempDirectory directory("retained_endpoint_3d_distance");
  const PointXyz retained{1.08F, 0.08F, 0.08F};
  const PointXyz measured{1.05F, 0.05F, 0.05F};
  const PointXyz anchor{0.05F, 2.05F, 0.05F};
  WriteBundle(directory.path(), {retained, anchor}, {{measured, anchor}});

  octomap::OcTree tree(0.02);
  const auto stats = lingtu::maps::PopulateSavedRayOctomap(tree, directory.path());
  assert(stats.retained_endpoints == 1U);
  assert(stats.dropped_endpoints == 1U);
  const auto* measured_node = NodeAt(tree, measured);
  assert(measured_node == nullptr || !tree.isNodeOccupied(measured_node));
}

void TestSameFrameHitWinsOverMiss() {
  TempDirectory directory("hit_wins");
  const PointXyz hit{1.05F, 0.05F, 0.05F};
  const PointXyz anchor{0.05F, 2.05F, 0.05F};
  const PointXyz crossing_endpoint{2.55F, 0.05F, 0.05F};
  WriteBundle(directory.path(), {hit, anchor}, {{hit, crossing_endpoint, anchor}});

  octomap::OcTree tree(0.1);
  const auto stats = lingtu::maps::PopulateSavedRayOctomap(tree, directory.path());
  const auto* hit_node = NodeAt(tree, hit);
  assert(hit_node != nullptr && tree.isNodeOccupied(hit_node));
  assert(std::abs(hit_node->getLogOdds() - tree.getProbHitLog()) < 1e-6F);
  assert(stats.hit_updates == 2U);
  assert(stats.dropped_endpoints == 1U);
}

void TestPerFrameDedupAndCrossFrameAccumulation() {
  TempDirectory duplicate_directory("dedup_duplicate");
  TempDirectory single_directory("dedup_single");
  TempDirectory cross_frame_directory("dedup_cross_frame");
  const PointXyz hit{1.05F, 0.05F, 0.05F};
  WriteBundle(duplicate_directory.path(), {hit}, {{hit, hit}});
  WriteBundle(single_directory.path(), {hit}, {{hit}});
  WriteBundle(cross_frame_directory.path(), {hit}, {{hit}, {hit}});

  octomap::OcTree duplicate_tree(0.1);
  octomap::OcTree single_tree(0.1);
  octomap::OcTree cross_frame_tree(0.1);
  const auto duplicate =
      lingtu::maps::PopulateSavedRayOctomap(duplicate_tree, duplicate_directory.path());
  const auto single =
      lingtu::maps::PopulateSavedRayOctomap(single_tree, single_directory.path());
  const auto cross_frame =
      lingtu::maps::PopulateSavedRayOctomap(cross_frame_tree, cross_frame_directory.path());
  assert(duplicate.valid_endpoints == 2U);
  assert(duplicate.retained_endpoints == 2U);
  assert(duplicate.hit_updates == single.hit_updates);
  assert(duplicate.free_updates == single.free_updates);
  assert(cross_frame.hit_updates == 2U * single.hit_updates);
  assert(cross_frame.free_updates == 2U * single.free_updates);
  const auto* hit_node = NodeAt(cross_frame_tree, hit);
  assert(hit_node != nullptr && cross_frame_tree.isNodeOccupied(hit_node));
  assert(std::abs(hit_node->getLogOdds() - 2.0F * cross_frame_tree.getProbHitLog()) < 1e-6F);
}

void TestDiagonalGuardUsesMetricDistance() {
  TempDirectory directory("diagonal_guard");
  const PointXyz endpoint{2.05F, 2.05F, 0.05F};
  const PointXyz protected_surface{1.45F, 1.45F, 0.05F};
  const PointXyz clearable_surface{1.25F, 1.25F, 0.05F};
  WriteBundle(directory.path(), {endpoint, protected_surface, clearable_surface}, {{endpoint}});

  octomap::OcTree tree(0.1);
  const auto stats = lingtu::maps::PopulateSavedRayOctomap(tree, directory.path());
  assert(NodeAt(tree, protected_surface) == nullptr);
  const auto* clearable = NodeAt(tree, clearable_surface);
  assert(clearable != nullptr && !tree.isNodeOccupied(clearable));
  assert(NodeAt(tree, endpoint) != nullptr && tree.isNodeOccupied(NodeAt(tree, endpoint)));
  assert(stats.guarded_miss_suppressions > 0U);
}

void TestNoRetainedEndpointFails() {
  TempDirectory directory("no_retained_endpoint");
  const PointXyz retained_but_unmeasured{3.05F, 3.05F, 0.05F};
  const PointXyz dropped{2.05F, 0.05F, 0.05F};
  WriteBundle(directory.path(), {retained_but_unmeasured}, {{dropped}});

  octomap::OcTree tree(0.1);
  bool threw = false;
  try {
    (void)lingtu::maps::PopulateSavedRayOctomap(tree, directory.path());
  } catch (const std::runtime_error&) {
    threw = true;
  }
  assert(threw);
}

void TestLongGrazingMissUsesMeasuredSurface() {
  TempDirectory directory("long_grazing_floor");
  const PointXyz floor{2.45F,-.75F,-.489F};
  const PointXyz end{6.05F,-.75F,-.489F};
  std::vector<PointXyz> retained{floor,end};
  // Reduced measured Corridor geometry: normal approximately
  // [0.002985, 0.007853, 0.999965], with the surface inside a 10 cm voxel.
  for (int x=-6;x<=6;++x) for (int y=-6;y<=6;++y) {
    if(x==3 && y==2)continue;
    const float px=floor.x+.05F*x,py=floor.y+.05F*y;
    retained.push_back({px,py,static_cast<float>(floor.z-.002985*(px-floor.x)-.007853*(py-floor.y))});
  }
  retained.push_back({floor.x+.15F,floor.y+.10F,floor.z-.12F});
  std::vector<std::vector<PointXyz>> scans{{floor}};
  for(int i=0;i<6;++i) scans.push_back({end});
  WriteBundle(directory.path(),retained,scans);
  WriteText(directory.path()/"scan_origin.txt","lidar_origin_in_patch -24 -0.75 0.05\n");
  octomap::OcTree tree(.1);
  const auto stats=lingtu::maps::PopulateSavedRayOctomap(tree,directory.path());
  const auto* node=NodeAt(tree,floor);
  assert(node!=nullptr && tree.isNodeOccupied(node));
  assert(std::abs(node->getLogOdds()-tree.getProbHitLog())<1e-6F);
  assert(stats.surface_guarded_miss_suppressions>=6U);
  // A retained PCD sample with no scan hit is never promoted to occupancy.
  const auto* unhit=tree.search(2.25,-.75,-.489);
  assert(unhit!=nullptr && !tree.isNodeOccupied(unhit));
  assert(tree.search(2.25,-.95,-.489)==nullptr);
}

void TestCrossingRayStillClearsStableSurface(bool other_level) {
  TempDirectory directory(other_level?"other_level_crossing":"stable_surface_crossing");
  const float height=other_level?-.289F:-.489F;
  const PointXyz hit{2.45F,-.75F,height};
  // Arrange a genuine plane crossing at the centre of the measured voxel.
  const float origin_z=height+.30F;
  const PointXyz end{6.05F,-.75F,origin_z+(height-origin_z)*30.05F/26.45F};
  std::vector<PointXyz> retained{hit,end};
  for(int x=-6;x<=6;++x) for(int y=-6;y<=6;++y) {
    retained.push_back({hit.x+.05F*x,hit.y+.05F*y,height});
    if(other_level)retained.push_back({hit.x+.05F*x,hit.y+.05F*y,height-.20F});
  }
  std::vector<std::vector<PointXyz>> scans{{hit}};
  for(int i=0;i<6;++i)scans.push_back({end});
  WriteBundle(directory.path(),retained,scans);
  WriteText(directory.path()/"scan_origin.txt",
    "lidar_origin_in_patch -24 -0.75 "+std::to_string(origin_z)+"\n");
  octomap::OcTree tree(.1);
  lingtu::maps::PopulateSavedRayOctomap(tree,directory.path());
  const auto* node=NodeAt(tree,hit);
  assert(node!=nullptr && !tree.isNodeOccupied(node));
}

void TestLineDoesNotEstablishProtectedSurface() {
  TempDirectory directory("line_is_not_surface");
  const PointXyz hit{2.45F,-.75F,-.489F},end{6.05F,-.75F,-.489F};
  std::vector<PointXyz> retained{hit,end};
  for(int x=-6;x<=6;++x)retained.push_back({hit.x+.05F*x,hit.y,hit.z});
  std::vector<std::vector<PointXyz>> scans{{hit}};
  for(int i=0;i<6;++i)scans.push_back({end});
  WriteBundle(directory.path(),retained,scans);
  WriteText(directory.path()/"scan_origin.txt","lidar_origin_in_patch -24 -0.75 0.05\n");
  octomap::OcTree tree(.1);
  const auto stats=lingtu::maps::PopulateSavedRayOctomap(tree,directory.path());
  const auto* node=NodeAt(tree,hit);
  assert(node!=nullptr && !tree.isNodeOccupied(node));
  assert(stats.surface_guarded_miss_suppressions==0U);
}

// Verify batched markFreeEnvelopes matches per-key eager markFreeEnvelope
// leaf-for-leaf and log-odds-for-log-odds across overlapping envelopes.
void TestSampledEnvelopeParity() {
  using namespace lingtu::maps::sampled_octomap;
  std::vector<PointXyz> points;
  for (int x = 0; x < 14; ++x) {
    for (int y = 0; y < 10; ++y) {
      points.push_back({x * 0.1F + 0.05F, y * 0.1F + 0.05F, 0.05F});
    }
  }
  // Upper step and obstacle column to test dilation and occupied exclusion.
  for (int x = 2; x < 6; ++x) {
    for (int y = 2; y < 6; ++y) {
      points.push_back({x * 0.1F + 0.05F, y * 0.1F + 0.05F, 0.35F});
    }
  }
  points.push_back({0.55F, 0.55F, 0.25F});

  octomap::OcTree ref_tree(0.1);
  octomap::OcTree opt_tree(0.1);
  octomap::OcTree lazy_tree(0.1);
  std::unordered_set<VoxelKey, VoxelKeyHash> ref_supports;
  std::unordered_set<VoxelKey, VoxelKeyHash> opt_supports;
  const auto ref_occ = buildOccupiedKeys(points, ref_tree, 1, ref_supports);
  const auto opt_occ = buildOccupiedKeys(points, opt_tree, 1, opt_supports);
  assert(ref_occ == opt_occ && ref_supports == opt_supports && !ref_supports.empty());

  for (const auto& key : ref_occ) {
    octomap::OcTreeKey ok(static_cast<octomap::key_type>(key.x),
                          static_cast<octomap::key_type>(key.y),
                          static_cast<octomap::key_type>(key.z));
    ref_tree.updateNode(ref_tree.keyToCoord(ok), true);
    opt_tree.updateNode(ok, true, true);
    lazy_tree.updateNode(ok, true, true);
  }
  for (const auto& key : ref_supports) {
    markFreeEnvelope(ref_tree, key, 4, 2, ref_occ, false);
    markFreeEnvelope(lazy_tree, key, 4, 2, ref_occ, true);
  }
  ref_tree.updateInnerOccupancy();
  lazy_tree.updateInnerOccupancy();
  lazy_tree.prune();
  markFreeEnvelopes(opt_tree, opt_supports, 4, 2, opt_occ);

  using LeafKey = std::tuple<unsigned, unsigned, unsigned, unsigned>;
  const auto collect = [](const octomap::OcTree& t) {
    std::map<LeafKey, float> out;
    for (auto it = t.begin_leafs(), end = t.end_leafs(); it != end; ++it) {
      const auto k = it.getKey();
      out[{k[0], k[1], k[2], it.getDepth()}] = it->getLogOdds();
    }
    return out;
  };
  const auto assert_same_leaves = [&](const octomap::OcTree& other) {
    const auto ref_leaves = collect(ref_tree);
    const auto got_leaves = collect(other);
    assert(ref_leaves.size() == got_leaves.size());
    for (const auto& [k, ref_val] : ref_leaves) {
      const auto it = got_leaves.find(k);
      assert(it != got_leaves.end());
      assert(std::abs(it->second - ref_val) < 1e-6F);
    }
  };
  assert_same_leaves(opt_tree);
  assert_same_leaves(lazy_tree);

  // Also verify voxel-by-voxel search parity across occupied, free, and unknown space.
  for (int x = -3; x <= 17; ++x) {
    for (int y = -3; y <= 13; ++y) {
      for (int z = -1; z <= 9; ++z) {
        const octomap::point3d pt(x * 0.1F + 0.05F, y * 0.1F + 0.05F, z * 0.1F + 0.05F);
        const auto* rn = ref_tree.search(pt);
        const auto* on = opt_tree.search(pt);
        const auto* ln = lazy_tree.search(pt);
        assert((rn == nullptr) == (on == nullptr));
        assert((rn == nullptr) == (ln == nullptr));
        if (rn != nullptr) {
          assert(std::abs(rn->getLogOdds() - on->getLogOdds()) < 1e-6F);
          assert(std::abs(rn->getLogOdds() - ln->getLogOdds()) < 1e-6F);
        }
      }
    }
  }
}

// Verify SurfaceIndex active-Z pruning and exact 2D integer EDT on large 9x9
// holes across a wide empty vertical gap, including exact diagonal rim
// distances (hypot(4,2)*0.05 = 0.2236 m <= 0.225 m vs hypot(4,3)*0.05 = 0.25 m).
void TestSurfaceEdtAndMultiFloorGap() {
  const auto populate_floor = [](octomap::OcTree& tree, int pillar_x, int pillar_y,
                                 bool has_pillar) {
    const auto hit = [&](int x, int y, int z) {
      tree.updateNode((x + 0.5) * 0.05, (y + 0.5) * 0.05, (z + 0.5) * 0.05, true, true);
    };
    for (int x = -14; x <= 14; ++x) {
      for (int y = -14; y <= 14; ++y) {
        if (std::abs(x) <= 4 && std::abs(y) <= 4 &&
            !(has_pillar && x == pillar_x && y == pillar_y)) {
          continue;
        }
        hit(x, y, -1);
        hit(x, y, 119);
      }
    }
    tree.updateInnerOccupancy();
  };

  // Pure 9x9 hole (width = 0.45 m): radius = 0.25 m fills all 81 cells/floor,
  // while radius = 0.23 m (2*r = 0.46 m >= 0.45 m) excludes only center (0,0) at 0.25 m.
  octomap::OcTree square(0.05);
  populate_floor(square, 0, 0, false);
  lingtu::maps::layers::SurfaceIndex full(square, 0.6, 0.25, 1.0);
  assert(full.inferred(0, 0, -1, -1));
  assert(full.inferred(0, 0, 119, 119));
  assert(!full.inferred(0, 0, 10, 100));
  assert(full.inferredSurfaces() == 162U);

  lingtu::maps::layers::SurfaceIndex tight(square, 0.6, 0.23, 1.0);
  assert(!tight.inferred(0, 0, -1, -1));
  assert(!tight.inferred(0, 0, 119, 119));
  assert(tight.inferred(1, 0, -1, -1));
  assert(tight.inferred(0, 1, -1, -1));
  assert(tight.inferredSurfaces() == 160U);

  // Exact diagonal rim check at radius = 0.225 m (2*r = 0.45 m == hole width):
  // Pillar at (4,2) has Euclidean dist sqrt(20)*0.05 = 0.2236 m <= 0.225 m (L1=6 -> 0.30 m),
  // so (0,0) must be inferred. Pillar at (4,3) has Euclidean dist 5*0.05 = 0.25 m > 0.225 m
  // (Linf=4 -> 0.20 m), so (0,0) must remain uninferred.
  octomap::OcTree diag_in(0.05);
  populate_floor(diag_in, 4, 2, true);
  lingtu::maps::layers::SurfaceIndex diag_in_idx(diag_in, 0.6, 0.225, 1.0);
  assert(diag_in_idx.inferred(0, 0, -1, -1));
  assert(diag_in_idx.inferred(0, 0, 119, 119));
  assert(diag_in_idx.inferredSurfaces() == 160U);

  octomap::OcTree diag_out(0.05);
  populate_floor(diag_out, 4, 3, true);
  lingtu::maps::layers::SurfaceIndex diag_out_idx(diag_out, 0.6, 0.225, 1.0);
  assert(!diag_out_idx.inferred(0, 0, -1, -1));
  assert(!diag_out_idx.inferred(0, 0, 119, 119));
  assert(diag_out_idx.inferredSurfaces() == 158U);
}

// Verify generation-stamped GenKeySet clears cleanly across many scans,
// negative-coordinate CSR MatchBucket/SurfaceBucket lookups match exactly, and
// FitSurface scratch reuse preserves plane fits across multiple distinct hits.
void TestSavedRayMultiScanParity() {
  TempDirectory directory("multi_scan_flat_parity");
  std::vector<PointXyz> retained;
  // Two symmetric negative-X floor patches crossed by grazing rays from origin
  // (24.0, 0.0, 0.05) to (-6.05, +-1.75, -0.489): at x in [-2.5, -2.4], t in
  // [0.8785, 0.8819], y in [-1.543, -1.537] (or +), z in [-0.425, -0.424],
  // staying > 0.06 m above the flat surface at z = -0.489 inside the 0.1 m voxel.
  const PointXyz floor_a{-2.45F, -1.55F, -0.489F};
  const PointXyz floor_b{-2.45F, 1.55F, -0.489F};
  const PointXyz end_a{-6.05F, -1.75F, -0.489F};
  const PointXyz end_b{-6.05F, 1.75F, -0.489F};
  retained.push_back(floor_a);
  retained.push_back(floor_b);
  retained.push_back(end_a);
  retained.push_back(end_b);
  for (int x = -6; x <= 6; ++x) {
    for (int y = -6; y <= 6; ++y) {
      retained.push_back({floor_a.x + 0.05F * x, floor_a.y + 0.05F * y, floor_a.z});
      retained.push_back({floor_b.x + 0.05F * x, floor_b.y + 0.05F * y, floor_b.z});
      // Add symmetric upper/lower distractors on one column to exercise tie-breaking.
      if (x == 2 && y == 1) {
        retained.push_back({floor_a.x + 0.05F * x, floor_a.y + 0.05F * y, floor_a.z + 0.12F});
        retained.push_back({floor_a.x + 0.05F * x, floor_a.y + 0.05F * y, floor_a.z - 0.12F});
      }
    }
  }
  const PointXyz dynamic_drop{-1.05F, 0.05F, 0.05F};
  std::vector<std::vector<PointXyz>> scans;
  scans.push_back({floor_a, floor_b, dynamic_drop});
  for (int i = 0; i < 8; ++i) {
    scans.push_back({end_a, end_b});
  }
  WriteBundle(directory.path(), retained, scans);
  WriteText(directory.path() / "scan_origin.txt", "lidar_origin_in_patch 24.0 0.0 0.05\n");

  octomap::OcTree tree(0.1);
  const auto stats = lingtu::maps::PopulateSavedRayOctomap(tree, directory.path());
  assert(stats.valid_endpoints == 19U);
  assert(stats.retained_endpoints == 18U);
  assert(stats.dropped_endpoints == 1U);
  assert(stats.hit_updates == 18U);
  assert(stats.surface_guarded_miss_suppressions >= 16U);
  const auto* na = NodeAt(tree, floor_a);
  const auto* nb = NodeAt(tree, floor_b);
  assert(na != nullptr && tree.isNodeOccupied(na));
  assert(nb != nullptr && tree.isNodeOccupied(nb));
  assert(std::abs(na->getLogOdds() - tree.getProbHitLog()) < 1e-6F);
  assert(std::abs(nb->getLogOdds() - tree.getProbHitLog()) < 1e-6F);
  assert(NodeAt(tree, dynamic_drop) == nullptr);
}

}  // namespace

int main() {
  TestDroppedEndpointKeepsMeasuredPrefix();
  TestNearbyRetainedPointKeepsMeasuredEndpoint();
  TestRetainedPointBeyondFiveCentimetresDoesNotMatch();
  TestRetainedEndpointMatchUsesThreeDimensionalDistance();
  TestSameFrameHitWinsOverMiss();
  TestPerFrameDedupAndCrossFrameAccumulation();
  TestDiagonalGuardUsesMetricDistance();
  TestNoRetainedEndpointFails();
  TestLongGrazingMissUsesMeasuredSurface();
  TestCrossingRayStillClearsStableSurface(false);
  TestCrossingRayStillClearsStableSurface(true);
  TestLineDoesNotEstablishProtectedSurface();
  TestSampledEnvelopeParity();
  TestSurfaceEdtAndMultiFloorGap();
  TestSavedRayMultiScanParity();
  return 0;
}
