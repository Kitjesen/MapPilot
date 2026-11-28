#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <functional>

#include <memory>
#include <limits>
#include <iostream>
#include <cmath>
#include <chrono>
#include <thread>
#include <utility>
#include <vector>

#include "collision_bitmap.hpp"
#include "collision/body.hpp"
#include "planning/local/grid_axis.hpp"
#include "planning/local/scan/backend.hpp"
#include "planning/local/scan/grid.hpp"
#include "planning/local/scan/reference.hpp"
#include "planning/local/scan/task.hpp"
#include "planning/local/scan/upstream/path_searching/dyn_a_star.h"
#include "planning/local/scan/upstream/plan_env/grid_map.h"
#include "planning/local/scan/upstream/plan_manage/closed_loop_controller.h"
#include "planning/local/scan/upstream/plan_manage/planner_manager.h"
#include "trajectory/spline.hpp"
#include "tracking/follower.hpp"

namespace {

using lingtu::nav::tests::CollisionBitmap;
using nav_kernel::LocalPlan;
using nav_kernel::LocalPlannerBackend;
using nav_kernel::LocalPlannerParams;
using nav_kernel::LocalPlanRequest;
using nav_kernel::RouteTarget;
using nav_kernel::SplineTarget;
using nav_kernel::Vec3;

TEST(ScanGridAdapter, InflationUsesWholeCells) {
  CollisionBitmap bitmap;
  bitmap.occupyInflated({.5F, 0, .5F}, .4, .2, .2);
  LocalPlannerParams params;
  params.scan.voxelResolution = .1;
  params.scan.cylinderOffset = 0;
  LocalPlanRequest request;
  request.environment.collision = bitmap.view();
  const nav_kernel::local::scan::Grid grid(params, request);
  ASSERT_TRUE(grid.valid()) << grid.reason();
  EXPECT_EQ(grid.occupiedCellCount(), 245);
  for (int z = 2; z <= 8; ++z) {
    for (int y = -5; y <= 5; ++y) {
      for (int x = 0; x <= 10; ++x) {
        const Vec3 point{(x + .5) * .1, (y + .5) * .1, (z + .5) * .1};
        const bool occupied = z >= 3 && z <= 7 &&
                              (x - 5) * (x - 5) + y * y <= 16;
        EXPECT_EQ(grid.inflatedOccupancy(point, 0), occupied ? 1 : 0)
            << "cell " << x << ',' << y << ',' << z;
      }
    }
  }
}

TEST(ScanNoGo, PolicyActiveWhenObstaclesOffAnd3D) {
  LocalPlannerParams params;
  params.checkObstacle = false;
  params.scan.voxelResolution = .1;
  params.scan.cylinderRadius = .1;
  params.scan.cylinderOffset = .15;
  params.scan.bodyClearanceBelow = .1;
  params.scan.bodyClearanceAbove = .1;
  LocalPlanRequest request;
  request.environment.no_go_regions = std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(
      std::vector<lingtu::maps::NoGoRegion>{{"room", {.45,-.2,.2}, {.55,.2,.8}}});
  const nav_kernel::local::scan::Grid grid(params, request);
  ASSERT_TRUE(grid.valid()) << grid.reason();
  EXPECT_EQ(grid.cylinderOccupancy({.5,0,.5}, 0), 1);
  EXPECT_EQ(grid.cylinderOccupancy({.5,0,2}, 0), 0);
  EXPECT_EQ(grid.segmentInflatedOccupancy({0,0,.5},0,{1,0,.5},0), 1);
  EXPECT_EQ(grid.trajectoryOccupancy({0,0,.5},{1,0,0},{1,0,.5},{1,0,0},0,1), 1);
  EXPECT_FALSE(grid.boundaryDepartureFree({{.5,0,.5},0},{.8,0,.5}));
  request.environment.no_go_regions.reset();
  const nav_kernel::local::scan::Grid removed(params, request);
  EXPECT_EQ(removed.segmentInflatedOccupancy({0,0,.5},0,{1,0,.5},0), 0);
}

TEST(ScanNoGo, MapPolicyUsesPlanningTransformAndBrakingSweep) {
  LocalPlannerParams params;
  params.checkObstacle = false;
  params.scan.voxelResolution = .1;
  params.scan.cylinderRadius = .05;
  params.scan.cylinderOffset = 0;
  params.scan.bodyClearanceBelow = .1;
  params.scan.bodyClearanceAbove = .1;
  LocalPlanRequest request;
  request.environment.no_go_regions = std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(
      std::vector<lingtu::maps::NoGoRegion>{{"gate", {9.9,20.3,.3}, {10.1,20.35,.7}}});
  request.environment.collision.gridFromPlanningTranslation = {10,20,0};
  request.environment.collision.gridFromPlanningYaw = std::acos(-1.)*.5;
  const nav_kernel::local::scan::Grid grid(params, request);
  ASSERT_TRUE(grid.valid());
  EXPECT_EQ(grid.cylinderOccupancy({.32,0,.5},0), 1);
  EXPECT_EQ(grid.cylinderOccupancy({0,.32,.5},0), 0);
  EXPECT_EQ(grid.brakingOccupancy({{0,0,.5},0},{1,0,0},.1,1,1), 1);
  EXPECT_LT(grid.brakingScale({{0,0,.5},0},{1,0,0},.1,1,1), 1);
}

TEST(ScanNoGo, BodyCannotUseGroundContactExceptionForPolicy) {
  LocalPlannerParams params;
  params.scan.voxelResolution = .1;
  auto body = std::make_shared<lingtu::nav::collision::Body>();
  body->margin_m = 0;
  body->parts.push_back({"contact", {0,0,-.1}, {}, {.1,.1,.1}});
  body->parts.back().rotation = {1,0,0,0,1,0,0,0,1};
  body->parts.back().support_contact = true;
  CollisionBitmap bitmap({-2,-2,-1},{2,2,2},.1);
  LocalPlanRequest request;
  request.body = body;
  request.environment.collision = bitmap.view();
  request.environment.collision.measuredOccupiedStorage =
      std::make_shared<const std::vector<std::uint8_t>>(
          request.environment.collision.inflatedBytes, 0U);
  request.environment.no_go_regions = std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(
      std::vector<lingtu::maps::NoGoRegion>{{"floor", {-.05,-.05,.15}, {.05,.05,.3}}});
  const nav_kernel::local::scan::Grid grid(params, request);
  ASSERT_TRUE(grid.valid()) << grid.reason();
  EXPECT_EQ(grid.inflatedOccupancy({0,0,.4},0),1);
  EXPECT_FALSE(grid.boundaryDepartureFree({{0,0,.4},0},{.3,0,.4}));
}

TEST(ScanGridAdapter, InflationClipsOutsideSources) {
  CollisionBitmap bitmap({0, 0, 0}, {1, 1, 1}, .1);
  bitmap.occupyInflated({-.15F, .55F, .55F}, .3, 0, 0);
  const auto view = bitmap.view();
  EXPECT_TRUE(view.occupied({.05, .55, .55}));
  EXPECT_TRUE(view.occupied({.15, .55, .55}));
  EXPECT_FALSE(view.occupied({.25, .55, .55}));
  EXPECT_TRUE(view.occupied({.05, .35, .55}));
  EXPECT_TRUE(view.occupied({.05, .75, .55}));
  EXPECT_FALSE(view.occupied({.05, .85, .55}));
}

TEST(ScanGridAdapter, PointQueriesUseSnapshotOriginOnEveryAxis) {
  LocalPlannerParams params;
  params.scan.voxelResolution = .1;
  params.scan.cylinderOffset = 0;
  std::vector<std::uint8_t> bits(64, 0);
  bits[0] = 1;
  LocalPlanRequest request;
  auto &view = request.environment.collision;
  view.inflatedBits = bits.data();
  view.inflatedBytes = bits.size();
  view.sizeX = view.sizeY = view.sizeZ = 8;
  view.resolution = .1;
  for (double origin : {.03, .07, -.03, -.07}) {
    SCOPED_TRACE(origin);
    view.aabbMin = {origin, origin - .2, origin + .3};
    view.aabbMax = {origin + .8, origin + .6, origin + 1.1};
    const Vec3 occupied{origin + .075, origin - .125, origin + .375};
    const Vec3 clear{occupied.x + .1, occupied.y + .1, occupied.z + .1};
    ASSERT_TRUE(view.valid());
    ASSERT_TRUE(view.occupied(occupied));
    ASSERT_FALSE(view.occupied(clear));
    const nav_kernel::local::scan::Grid grid(params, request);
    ASSERT_TRUE(grid.valid()) << grid.reason();
    EXPECT_EQ(grid.inflatedOccupancy(occupied, 0), 1);
    EXPECT_EQ(grid.inflatedOccupancy(clear, 0), 0);
  }
}

TEST(ScanGridAdapter, SegmentsUseSnapshotOriginAndFrame) {
  LocalPlannerParams params;
  params.scan.voxelResolution = .1;
  params.scan.cylinderOffset = 0;
  std::vector<std::uint8_t> bits(9, 0);
  constexpr std::size_t blocked = (1 * 3 + 1) * 8 + 3;
  bits[blocked / 8] = static_cast<std::uint8_t>(1U << (blocked % 8));
  LocalPlanRequest request;
  auto &view = request.environment.collision;
  view.inflatedBits = bits.data();
  view.inflatedBytes = bits.size();
  view.sizeX = 8;
  view.sizeY = view.sizeZ = 3;
  view.resolution = .1;
  view.aabbMin = {.03, -.17, .23};
  view.aabbMax = {.83, .13, .53};
  const Vec3 start{.08, .005, .405}, end{.68, .005, .405};
  const auto toPlanning = [&](const Vec3 &point) {
    const double x = point.x - view.gridFromPlanningTranslation.x;
    const double y = point.y - view.gridFromPlanningTranslation.y;
    const double cosine = std::cos(view.gridFromPlanningYaw);
    const double sine = std::sin(view.gridFromPlanningYaw);
    return Vec3{cosine*x + sine*y, -sine*x + cosine*y,
                point.z - view.gridFromPlanningTranslation.z};
  };
  for (bool transformed : {false, true}) {
    SCOPED_TRACE(transformed);
    if (transformed) {
      view.gridFromPlanningTranslation = {.4, -.6, .2};
      view.gridFromPlanningYaw = std::acos(-1.) / 2;
    }
    const auto from = toPlanning(start), to = toPlanning(end);
    const nav_kernel::local::scan::Grid grid(params, request);
    ASSERT_TRUE(grid.valid()) << grid.reason();
    ASSERT_EQ(grid.inflatedOccupancy(from, 0), 0);
    ASSERT_EQ(grid.inflatedOccupancy(to, 0), 0);
    EXPECT_EQ(grid.segmentInflatedOccupancy(from, 0, to, 0), 1);
    EXPECT_EQ(grid.segmentInflatedOccupancy(to, 0, from, 0), 1);
    const auto clearFrom = toPlanning({start.x, start.y + .1, start.z});
    const auto clearTo = toPlanning({end.x, end.y + .1, end.z});
    EXPECT_EQ(grid.segmentInflatedOccupancy(clearFrom, 0, clearTo, 0), 0);
  }
}

TEST(ScanGridAdapter, TransportCountersKeepValidGeometry) {
  LocalPlannerParams params;
  params.scan.voxelResolution = .1;
  params.scan.cylinderOffset = 0;
  CollisionBitmap bitmap({-2,-2,-1}, {2,2,2}, .1);
  bitmap.occupy({.05,.05,.45});
  LocalPlanRequest request;
  request.environment.collision = bitmap.view();
  request.environment.collision.complete = false;
  request.environment.collision.resetEpoch = 0;
  request.environment.collision.observationSequence = 0;
  request.environment.collision.generation = 0;
  const nav_kernel::local::scan::Grid grid(params, request);
  ASSERT_TRUE(grid.valid()) << grid.reason();
  EXPECT_EQ(grid.inflatedOccupancy({.05,.05,.45},0),1);
  EXPECT_EQ(grid.inflatedOccupancy({1,1,.45},0),0);

  request.environment.collision.inflatedBytes = 0;
  const nav_kernel::local::scan::Grid malformed(params, request);
  EXPECT_FALSE(malformed.valid());
}

TEST(ScanGridAdapter, InvalidOptionalPredictionKeepsMeasuredObstacles) {
  LocalPlannerParams params;
  params.scan.voxelResolution = .1;
  params.scan.cylinderOffset = 0;
  CollisionBitmap bitmap({-2,-2,-1}, {2,2,2}, .1);
  bitmap.occupy({.05,.05,.45});
  const nav_kernel::PredictedObstacle predictions[] = {
      {{1,1,.4},{1,1,.4},-.1,.1,.8},
      {{1,0,.4},{1,0,.4},.1,.1,.8},
  };
  LocalPlanRequest request;
  request.clock.timestampS = 1;
  request.environment.collision = bitmap.view(1,1);
  request.environment.predictions = {predictions,2,2,1};
  const nav_kernel::local::scan::Grid grid(params, request);
  ASSERT_TRUE(grid.valid()) << grid.reason();
  EXPECT_EQ(grid.predictionCount(),1U);
  EXPECT_EQ(grid.inflatedOccupancy({.05,.05,.45},0),1);
  EXPECT_EQ(grid.inflatedOccupancy({1,0,.45},0),1);

  request.environment.predictions.horizonS = 0;
  const nav_kernel::local::scan::Grid invalid_time(params, request);
  ASSERT_TRUE(invalid_time.valid()) << invalid_time.reason();
  EXPECT_EQ(invalid_time.predictionCount(),0U);
  EXPECT_EQ(invalid_time.inflatedOccupancy({.05,.05,.45},0),1);
}

TEST(ScanGridAdapter, SparseGroundEvidenceDoesNotGateCollisionQueries) {
  LocalPlannerParams params;
  params.scan.voxelResolution = .05;
  params.scan.cylinderRadius = .25;
  params.scan.cylinderOffset = .19;
  CollisionBitmap inflated({-2,-2,-1}, {2,2,2}, .05);
  CollisionBitmap ground({-2,-2,-1}, {2,2,2}, .05);
  // A return under the centre, with no returns under the former corner probes.
  ground.occupy({.025,.025,-.325});
  LocalPlanRequest request;
  request.robot.pose.position = {.025,.025,.025};
  request.environment.collision = inflated.view();
  const auto evidence = ground.view();
  for (bool sparseEvidence : {false, true}) {
    SCOPED_TRACE(sparseEvidence);
    if (sparseEvidence) {
      request.environment.collision.measuredOccupiedStorage =
          std::make_shared<const std::vector<std::uint8_t>>(
              evidence.inflatedBits, evidence.inflatedBits + evidence.inflatedBytes);
    }
    ASSERT_FALSE(request.environment.collision.knownFreeStorage);
    const nav_kernel::local::scan::Grid grid(params, request);
    ASSERT_TRUE(grid.valid()) << grid.reason();
    EXPECT_EQ(grid.inflatedOccupancy(request.robot.pose.position, 0), 0);
    EXPECT_EQ(grid.segmentInflatedOccupancy(request.robot.pose.position, 0, {.5,.025,.025}, 0), 0);
    EXPECT_EQ(grid.brakingOccupancy(request.robot.pose, {.3,0,0}, .1, 1, 1), 0);
    EXPECT_TRUE(grid.boundaryDepartureFree(request.robot.pose, {.3,.025,.025}));
  }
  // Support removal must not disable the live double-cylinder collision query.
  inflated.occupy({.215,.025,.025});
  request.environment.collision = inflated.view();
  const nav_kernel::local::scan::Grid blocked(params, request);
  ASSERT_TRUE(blocked.valid());
  EXPECT_EQ(blocked.inflatedOccupancy(request.robot.pose.position, 0), 1);
  EXPECT_EQ(blocked.inflatedOccupancy(request.robot.pose.position, std::acos(-1.0)/2), 0);
  EXPECT_EQ(blocked.segmentInflatedOccupancy(request.robot.pose.position, 0, {.5,.025,.025}, 0), 1);
  EXPECT_EQ(blocked.brakingOccupancy(request.robot.pose, {.3,0,0}, .1, 1, 1), 1);
}

TEST(ScanPredictions, CrossingBlocksEmptyGridAndBraking) {
  auto params = LocalPlannerParams{};
  params.backend = LocalPlannerBackend::Scan;
  params.scan.voxelResolution = .1;
  params.scan.cylinderOffset = 0.0;
  params.scan.cylinderRadius = .1;
  CollisionBitmap bitmap({-3,-3,-1}, {3,3,2}, .1);
  const nav_kernel::PredictedObstacle crossing{{.4,-1,.4},{.4,1,.4},.1,.1,.8};
  LocalPlanRequest request;
  request.clock.timestampS = 1;
  request.environment.collision = bitmap.view(1, 1);
  request.environment.predictions = {&crossing, 1, 1.35, 1.0};
  nav_kernel::local::scan::Grid grid(params, request);
  ASSERT_TRUE(grid.valid());
  EXPECT_EQ(grid.inflatedOccupancy({.4,0,.4},0), 0);
  EXPECT_EQ(grid.segmentInflatedOccupancy({0,0,.4},0,{1,0,.4},0), 0);
  EXPECT_EQ(grid.brakingOccupancy({{0,0,.4},0},{.5,0,0},.35,.5,1), 1);
  EXPECT_LT(grid.brakingScale({{0,0,.4},0},{.5,0,0},.35,.5,1), 1);
  EXPECT_EQ(grid.segmentInflatedOccupancy({0,-2,.4},0,{1,-2,.4},0), 0);
  EXPECT_EQ(bitmap.view(1,1).occupiedCount(), 0U);
  request.clock.timestampS = 1.36;
  nav_kernel::local::scan::Grid expired(params, request);
  EXPECT_EQ(expired.predictionCount(), 0U);
  EXPECT_EQ(expired.brakingScale({{0,0,.4},0},{.5,0,0},.35,.5,1), 1);
  bitmap.occupy({.4,0,.4});
  request.environment.collision = bitmap.view(1.36,2);
  nav_kernel::local::scan::Grid measured(params, request);
  EXPECT_EQ(measured.inflatedOccupancy({.4,0,.4},0),1);
}

TEST(ScanPredictions, DoesNotTreatOverheadPredictionAsGroundObstacle) {
  LocalPlannerParams params;
  params.scan.voxelResolution = .1;
  params.scan.cylinderOffset = 0;
  CollisionBitmap bitmap({-3,-3,-1}, {3,3,3}, .1);
  const nav_kernel::PredictedObstacle overhead{{.4,-1,2},{.4,1,2},.2,1.8,2.2};
  LocalPlanRequest request;
  request.clock.timestampS = 1;
  request.environment.collision = bitmap.view(1,1);
  request.environment.predictions = {&overhead,1,2};
  const nav_kernel::local::scan::Grid grid(params,request);
  EXPECT_EQ(grid.inflatedOccupancy({.4,0,.4},0),0);
}

TEST(ScanPredictions, UpstreamUsesMeasuredControlKeepsPreds) {
  LocalPlannerParams params;
  params.scan.voxelResolution = .1;
  params.scan.cylinderOffset = 0;
  params.scan.cylinderRadius = .1;
  CollisionBitmap bitmap({-3,-3,-1}, {3,3,2}, .1);
  const nav_kernel::PredictedObstacle crossing{{0,-1,.4},{0,1,.4},.1,.1,.8};
  LocalPlanRequest request;
  request.robot.pose = {{0,0,.4},0};
  request.clock.timestampS = 1;
  request.environment.collision = bitmap.view(1,1);
  request.environment.predictions = {&crossing,1,2,1};
  const nav_kernel::local::scan::Grid grid(params,request);
  const nav_kernel::local::scan::upstream::GridMap adapter(grid);
  // Use the same snapshot queries as SCAN's target selection and A* search.
  EXPECT_EQ(adapter.getInflateOccupancy({0,0,.4},0),0);
  EXPECT_EQ(adapter.getInflateOccupancySegment({-.5,0,.4},0,{.5,0,.4},0),0);
  EXPECT_EQ(adapter.getInflateOccupancy({0,-1,.4},0),0);
  EXPECT_EQ(adapter.getInflateOccupancySegment({-.5,-1,.4},0,{.5,-1,.4},0),0);
  EXPECT_EQ(grid.trajectoryOccupancy({0,0,.4},{.8,0,0},{.8,0,.4},{.8,0,0},0,1),0);
  EXPECT_EQ(grid.trajectoryOccupancy({0,0,.4},{},{0,0,.4},{},.4,.6),1);
  EXPECT_EQ(grid.brakingOccupancy(request.robot.pose,{},.6,.5,1),1);
  request.clock.timestampS = 1.5;
  const nav_kernel::local::scan::Grid aged(params,request);
  EXPECT_EQ(aged.inflatedOccupancy({0,0,.4},0),1);
  EXPECT_EQ(aged.inflatedOccupancy({0,-1,.4},0),0);
  bitmap.occupy({0,-1,.4});
  request.environment.collision = bitmap.view(1.5,2);
  const nav_kernel::local::scan::Grid measured(params,request);
  EXPECT_EQ(measured.inflatedOccupancy({0,-1,.4},0),1);
}

TEST(ScanPredictions, StartSweepAllowsTimedExitBlocksHit) {
  LocalPlannerParams params;
  params.scan.voxelResolution = .1;
  params.scan.cylinderOffset = 0;
  params.scan.cylinderRadius = .1;
  CollisionBitmap bitmap({-3,-3,-1}, {3,3,2}, .1);
  const nav_kernel::PredictedObstacle crossing{{0,-1,.4},{0,1,.4},.1,.1,.8};
  LocalPlanRequest request;
  request.robot.pose = {{0,0,.4},0};
  request.clock.timestampS = 1;
  request.environment.collision = bitmap.view(1,1);
  request.environment.predictions = {&crossing,1,2,1};
  const nav_kernel::local::scan::Grid grid(params,request);
  EXPECT_EQ(grid.inflatedOccupancy({0,0,.4},0),0);
  EXPECT_EQ(grid.trajectoryOccupancy({0,0,.4},{.8,0,0},{.8,0,.4},{.8,0,0},0,1),0);
  EXPECT_EQ(grid.trajectoryOccupancy({0,0,.4},{},{0,0,.4},{},.4,.6),1);
  EXPECT_EQ(grid.trajectoryOccupancy({0,-2,.4},{0,2,0},{0,0,.4},{0,2,0},0,1),0);
  // Past the prediction horizon, retain its terminal obstacle rather than erase it.
  EXPECT_EQ(grid.trajectoryOccupancy({0,1,.4},{},{0,1,.4},{},1.2,1.3),1);
  bitmap.occupy({0,0,.4});
  request.environment.collision = bitmap.view(1,2);
  const nav_kernel::local::scan::Grid measured(params,request);
  EXPECT_EQ(measured.trajectoryOccupancy({0,0,.4},{.8,0,0},{.8,0,.4},{.8,0,0},0,1),1);
}

TEST(ScanPredictions, TimedChecksAccountForObservationAgeAndBrakingTime) {
  LocalPlannerParams params;
  params.scan.voxelResolution = .1;
  params.scan.cylinderOffset = 0;
  params.scan.cylinderRadius = .1;
  CollisionBitmap bitmap({-3,-3,-1}, {3,3,2}, .1);
  const nav_kernel::PredictedObstacle crossing{{0,-1,.4},{0,1,.4},.1,.1,.8};
  LocalPlanRequest request;
  request.robot.pose = {{0,0,.4},0};
  request.clock.timestampS = 1;
  request.environment.collision = bitmap.view(1,1);
  request.environment.predictions = {&crossing,1,2,1};
  const nav_kernel::local::scan::Grid fresh(params,request);
  EXPECT_EQ(fresh.brakingOccupancy(request.robot.pose,{},.1,.5,1),0);
  EXPECT_EQ(fresh.brakingOccupancy(request.robot.pose,{},.6,.5,1),1);
  request.clock.timestampS = 1.5;
  const nav_kernel::local::scan::Grid aged(params,request);
  EXPECT_EQ(aged.trajectoryOccupancy({0,0,.4},{},{0,0,.4},{},0,.01),1);
  EXPECT_EQ(aged.brakingOccupancy(request.robot.pose,{},.1,.5,1),1);
}

TEST(ScanPredictions, QuietTrajKeepsYawAndRealObstacles) {
  LocalPlannerParams params;
  params.scan.voxelResolution = .05;
  params.scan.cylinderOffset = .25;
  CollisionBitmap bitmap({-3,-3,-1}, {3,3,2}, .05);
  bitmap.occupy({.25,0,.4});
  LocalPlanRequest request;
  request.robot.pose = {{0,0,.4},std::acos(-1.0)*.5};
  request.clock.timestampS = 1;
  request.environment.collision = bitmap.view(1,1);
  const nav_kernel::local::scan::Grid grid(params,request);
  const Vec3 noise{.00025,0,0};
  EXPECT_EQ(grid.segmentInflatedOccupancy({0,0,.4},0,{0,0,.4},0),1);
  EXPECT_EQ(grid.trajectoryOccupancy({0,0,.4},noise,{0,0,.4},noise,0,.01),0);
  bitmap.occupy({0,.25,.4});
  request.environment.collision = bitmap.view(1,2);
  const nav_kernel::local::scan::Grid blocked(params,request);
  EXPECT_EQ(blocked.trajectoryOccupancy({0,0,.4},noise,{0,0,.4},noise,0,.01),1);
}

TEST(ScanPredictions, BoundaryDepartureCannotIgnorePredictionAtStart) {
  LocalPlannerParams params;
  params.scan.voxelResolution = .1;
  params.scan.cylinderOffset = 0;
  params.scan.cylinderRadius = .05;
  CollisionBitmap bitmap({-3,-3,-1}, {3,3,2}, .1);
  const nav_kernel::PredictedObstacle crossing{{0,-1,.4},{0,1,.4},.05,.1,.8};
  LocalPlanRequest request;
  request.clock.timestampS = 1;
  request.environment.collision = bitmap.view(1,1);
  request.environment.predictions = {&crossing,1,2,1};
  const nav_kernel::local::scan::Grid grid(params,request);
  EXPECT_FALSE(grid.boundaryDepartureFree({{0,0,.4},0},{.35,0,.4}));
}

LocalPlannerParams scanParams() {
  LocalPlannerParams params;
  params.backend = LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.maxSpeed = 0.5;
  params.scan.voxelResolution = 0.1;
  params.scan.controlPointSpacing = 0.2;
  params.scan.cylinderOffset = 0.0;
  params.scan.maxAcceleration = 0.5;
  return params;
}

struct RequestFixture {
  explicit RequestFixture(std::vector<Vec3> value, double resolution = 0.1)
      : route(std::move(value)), bitmap({-5.0, -5.0, -1.0}, {5.0, 5.0, 2.0}, resolution) {
    request.robot.pose = {route.front(), 0.0};
    request.objective = RouteTarget{{route.data(), static_cast<int>(route.size()), 1}};
    request.identity = {1, 1};
    request.clock.timestampS = 1.0;
    request.environment.collision = bitmap.view(1.0, 1);
  }

  void refreshCollision(std::uint64_t generation) {
    request.identity.obstacleGeneration = generation;
    request.environment.collision = bitmap.view(request.clock.timestampS, generation);
  }

  std::vector<Vec3> route;
  CollisionBitmap bitmap;
  LocalPlanRequest request;
};

}  // namespace

TEST(ScanPredictions, WorkerTakesPredictionsKeepsMeasuredMap) {
  RequestFixture fixture({{0, 0, .5}, {2, 0, .5}});
  const nav_kernel::PredictedObstacle crossing{{2,0,.5},{2,.1,.5},.15,.1,1.0};
  fixture.request.environment.predictions = {&crossing,1,100.0,1.0};
  nav_kernel::local::scan::Task task(scanParams());
  ASSERT_TRUE(task.configure());
  nav_kernel::local::scan::Update update;
  for (int tick = 0; tick < 400; ++tick) {
    fixture.request.clock.timestampS += .005;
    update = task.update(fixture.request);
    if (update.debug.predictedObstacleCount == 1) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_EQ(update.debug.predictedObstacleCount, 1U);
  EXPECT_EQ(fixture.bitmap.view(1,1).occupiedCount(), 0U);
  fixture.request.environment.predictions = {nullptr,0,100.0};
  for (int tick = 0; tick < 400; ++tick) {
    fixture.request.clock.timestampS += .005;
    update = task.update(fixture.request);
    if (update.plan.ready() && update.debug.predictedObstacleCount == 0) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_TRUE(update.plan.ready()) << update.debug.searchReason;
  EXPECT_EQ(update.debug.predictedObstacleCount, 0U);
  EXPECT_EQ(fixture.bitmap.view(1,1).occupiedCount(), 0U);
}

TEST(ScanPredictions, UpstreamCandidateUsesLiveMapWithoutForecastDetour) {
  RequestFixture fixture({{0, 0, .5}, {3, 0, .5}});
  const nav_kernel::PredictedObstacle crossing{{1.2,-.2,.5},{1.2,.2,.5},.1,.1,1.0};
  fixture.request.environment.predictions = {&crossing,1,100.0,1.0};
  auto params = scanParams();
  params.scan.cylinderRadius = .3;
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 100 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += .01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const nav_kernel::SplineView spline(*plan.spline());
  const nav_kernel::local::scan::Grid grid(params,fixture.request);
  auto previous = spline.position(0);
  double lateral = 0;
  for (double t = .01; t <= spline.duration(); t += .01) {
    const auto current = spline.position(t);
    EXPECT_EQ(grid.cylinderOccupancy(current,0),0);
    lateral = std::max(lateral,std::abs(current.y));
    previous = current;
  }
  EXPECT_LT(lateral,params.scan.voxelResolution);
  EXPECT_NE(grid.brakingOccupancy({{1.2,0,.5},0},{},.6,.5,1),0);
  EXPECT_GT(spline.position(spline.duration()).x,1.5);
}

TEST(ScanPredictions, CandidateTargetRecoversAfterAnObstacleHasCrossed) {
  RequestFixture fixture({{0, 0, .5}, {.3, 0, .5}});
  fixture.request.clock.timestampS = 1.25;
  const nav_kernel::PredictedObstacle crossing{{.3,-.25,.5},{.3,2.25,.5},.05,.1,1.0};
  fixture.request.environment.predictions = {&crossing,1,1.35,1.0,1.0};
  fixture.refreshCollision(1);
  auto params = scanParams();
  params.scan.cylinderRadius = .1;
  const nav_kernel::local::scan::Grid grid(params,fixture.request);
  // The object crossed y=0 at t=1.1. It is now at y=.375: its past
  // sweep is clear. Geometry sees only its current position; the timed
  // trajectory query remains responsible for the future position.
  EXPECT_EQ(grid.inflatedOccupancy({.3,0,.5},0),0);
  EXPECT_EQ(grid.inflatedOccupancy({.3,.375,.5},0),1);
  EXPECT_EQ(grid.inflatedOccupancy({.3,1,.5},0),0);
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 5 && !plan.ready(); ++tick) {
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const nav_kernel::SplineView spline(*plan.spline());
  for (double t = 0; t < spline.duration(); t += .01) {
    const double next = std::min(t + .01, spline.duration());
    EXPECT_EQ(grid.trajectoryOccupancy(spline.position(t), spline.velocity(t),
        spline.position(next), spline.velocity(next), t, next), 0);
  }
  EXPECT_NEAR(spline.position(spline.duration()).x, .3, .01);
  // Trimming prediction history must never clear independent measured occupancy.
  fixture.bitmap.occupy({.3,0,.5});
  fixture.refreshCollision(2);
  const nav_kernel::local::scan::Grid measured(params,fixture.request);
  EXPECT_EQ(measured.inflatedOccupancy({.3,0,.5},0),1);
}

TEST(ScanPredictions, PlansAfterCrossingBeforeExpiry) {
  RequestFixture fixture({{0, 0, .5}, {.3, 0, .5}});
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  // Cross at 0.1 s, before the robot can reach this target. The terminal
  // prediction remains away from the route throughout the final approach.
  const nav_kernel::PredictedObstacle crossing{{.3,-.25,.5},{.3,2.25,.5},.05,.1,1.0};
  fixture.request.environment.predictions = {&crossing,1,2.0,1.0,1.0};
  auto params = scanParams();
  params.scan.cylinderRadius = .1;
  const nav_kernel::local::scan::Grid grid(params,fixture.request);
  ASSERT_TRUE(grid.predictionIntersects(fixture.route.back(),0,fixture.route.back(),0));
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 5 && !plan.ready(); ++tick) {
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << ": "
      << backend.debugSnapshot().scanAttempt.reason;
  const nav_kernel::SplineView spline(*plan.spline());
  for (double t = 0; t < spline.duration(); t += .01) {
    const double next = std::min(t + .01, spline.duration());
    EXPECT_EQ(grid.trajectoryOccupancy(spline.position(t), spline.velocity(t),
        spline.position(next), spline.velocity(next), t, next), 0);
  }
  EXPECT_NEAR(spline.position(spline.duration()).x, .3, .01);
  EXPECT_NEAR(spline.position(spline.duration()).y, 0, .01);
  EXPECT_EQ(grid.predictionCount(), 1U);
}

TEST(ScanPredictions, CandidateKeepsForecastOutOfMeasured) {
  RequestFixture fixture({{0, 0, .5}, {.3, 0, .5}});
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  const nav_kernel::PredictedObstacle crossing{{.3,-1,.5},{.3,1,.5},.05,.1,1.0};
  // Cross at t=1 s, during the acceleration-feasible short-route approach.
  fixture.request.environment.predictions = {&crossing,1,3.0,1.0,2.0};
  auto params = scanParams();
  params.scan.cylinderRadius = .1;
  const nav_kernel::local::scan::Grid grid(params,fixture.request);
  ASSERT_EQ(grid.inflatedOccupancy(fixture.route.back(),0),0);
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 5; ++tick) plan = backend.tick(fixture.request);
  EXPECT_TRUE(plan.ready());
  EXPECT_FALSE(backend.debugSnapshot().scanAttempt.collisionValid)
      << backend.debugSnapshot().scanAttempt.reason;
}

TEST(ScanPredictions, StationaryRetryResumesAfterMeasuredObstacleClears) {
  RequestFixture fixture({{0, 0, .5}, {.3, 0, .5}});
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  const nav_kernel::PredictedObstacle crossing{{.3,-1,.5},{.3,1,.5},.05,.1,1.0};
  fixture.request.environment.predictions = {&crossing,1,3.0,1.0,2.0};
  auto params = scanParams();
  params.scan.cylinderRadius = .1;
  fixture.bitmap.occupyInflated({0,0,.5},.4,.2,.2);
  fixture.refreshCollision(2);
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 5; ++tick) plan = backend.tick(fixture.request);
  ASSERT_EQ(plan.status(), nav_kernel::LocalPlanStatus::Blocked);

  fixture.bitmap.clear();
  fixture.refreshCollision(3);
  fixture.request.clock.timestampS = 1.8;
  for (int tick = 0; tick < 5 && !plan.ready(); ++tick)
    plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << ": "
      << backend.debugSnapshot().scanAttempt.reason;
  const nav_kernel::local::scan::Grid aged(params,fixture.request);
  ASSERT_EQ(aged.predictionCount(), 1U);
  const nav_kernel::SplineView spline(*plan.spline());
  for (double t = 0; t < spline.duration(); t += .01) {
    const double next = std::min(t + .01, spline.duration());
    EXPECT_EQ(aged.trajectoryOccupancy(spline.position(t), spline.velocity(t),
        spline.position(next), spline.velocity(next), t, next), 0);
  }
  EXPECT_NEAR(spline.position(spline.duration()).x, .3, .01);
  EXPECT_EQ(fixture.request.environment.collision.generation, 3U);
  EXPECT_EQ(fixture.bitmap.view().occupiedCount(), 0U);
}

TEST(ScanPredictions, MovingEStopsOnImminentCrossThenResumes) {
  RequestFixture fixture({{-3.0, 0.0, 0.5}, {4.0, 0.0, 0.5}});
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  auto params = scanParams();
  params.scan.maxVelocity = 1.0;
  params.scan.maxAcceleration = 1.0;
  params.scan.cylinderOffset = 0.18;
  params.scan.cylinderRadius = 0.40;
  params.scan.replanDistance = 2.0;
  nav_kernel::local::scan::Backend backend(params);

  fixture.request.clock.timestampS = 1.0;
  LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const auto active = *plan.spline();
  const nav_kernel::SplineView view(active);
  // Use elapsed > 1.0 s so the check also covers lookahead timebase relative to nowS.
  const double elapsed = 1.2;
  ASSERT_LT(elapsed + 0.8, view.duration() * 2.0 / 3.0);

  nav_kernel::local::scan::ExecutionFeedback execution{
      active.startTimeS + elapsed, active.trajectoryId, active.startTimeS, false};
  backend.setExecutionFeedback([&execution] { return execution; });

  const Vec3 poseNow = view.position(elapsed);
  const Vec3 velNow = view.velocity(elapsed);
  ASSERT_GT(velNow.x, 0.5);
  const double crossingX = poseNow.x + 0.55 * velNow.x;
  fixture.request.clock.timestampS = execution.nowS;
  fixture.request.robot.pose.position = poseNow;
  fixture.request.robot.pose.yaw = 0.0;
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = velNow;
  // Clear at both t=0 (y=-0.95) and t=1s (y=+0.85), intersecting y=0 at t_ahead~=0.55 s.
  const nav_kernel::PredictedObstacle crossing{
      {crossingX, -0.95, 0.5}, {crossingX, 0.85, 0.5}, 0.25, 0.1, 1.0};
  fixture.request.environment.predictions = {
      &crossing, 1U, execution.nowS + 1.0, execution.nowS, 1.0};
  const nav_kernel::local::scan::Grid grid(params, fixture.request);
  ASSERT_EQ(grid.inflatedOccupancy({crossingX, 0.0, 0.5}, 0.0), 0);

  plan = backend.tick(fixture.request);
  EXPECT_EQ(plan.status(), nav_kernel::LocalPlanStatus::NearFieldStop);
  EXPECT_EQ(backend.debugSnapshot().searchReason, "aegis_estop");

  execution.nowS += 0.05;
  fixture.request.clock.timestampS = execution.nowS;
  fixture.request.robot.kinematics.linearVelocity = {0.3, 0.0, 0.0};
  fixture.request.environment.predictions = {nullptr, 0U, execution.nowS + 1.0};
  plan = backend.tick(fixture.request);
  EXPECT_EQ(plan.status(), nav_kernel::LocalPlanStatus::NearFieldStop);

  execution.nowS += 0.05;
  fixture.request.clock.timestampS = execution.nowS;
  fixture.request.robot.kinematics.linearVelocity = {0.0, 0.0, 0.0};
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  EXPECT_EQ(backend.debugSnapshot().searchReason, "scan_execute_trajectory");
}

TEST(ScanPredictions, ClearingPedestrianStaysStraight) {
  auto params = scanParams();
  params.scan.maxVelocity = 1.0;
  params.scan.maxAcceleration = 1.0;
  params.scan.cylinderOffset = 0.18;
  params.scan.cylinderRadius = 0.40;
  params.scan.replanDistance = 1.0;
  params.scan.noReplanDistance = 0.10;
  params.scan.planningHorizon = 3.5;

  // 1. Stopped robot facing a confirmed pedestrian already moving off the centerline:
  //    at t=0 it still overlaps y=0, but clears before robot arrival, so SCAN
  //    stays straight instead of generating a static t=0 detour.
  {
    RequestFixture fixture({{0.0, 0.0, 0.5}, {4.0, 0.0, 0.5}});
    fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
    nav_kernel::local::scan::ExecutionFeedback execution{1.0, 0, 0.0, true};
    nav_kernel::local::scan::Backend backend(params);
    backend.setExecutionFeedback([&execution] { return execution; });

    const nav_kernel::PredictedObstacle clearing{
        {1.3, 0.2, 0.5}, {1.3, 1.2, 0.5}, 0.30, 0.1, 1.2};
    fixture.request.clock.timestampS = 1.0;
    fixture.request.environment.predictions = {&clearing, 1U, 2.5, 1.0, 1.0};

    const LocalPlan plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << ": "
                              << backend.debugSnapshot().scanAttempt.reason;
    const nav_kernel::SplineView spline(*plan.spline());
    const nav_kernel::local::scan::Grid grid(params, fixture.request);
    double maxAbsY = 0.0;
    for (double t = 0.0; t < spline.duration(); t += 0.02) {
      const double next = std::min(t + 0.02, spline.duration());
      const Vec3 pos = spline.position(t);
      maxAbsY = std::max(maxAbsY, std::abs(pos.y));
      EXPECT_EQ(grid.trajectoryOccupancy(
          pos, spline.velocity(t), spline.position(next), spline.velocity(next), t, next), 0);
    }
    EXPECT_LT(maxAbsY, 0.10);
  }

  // 2. Empty static map + imminent moving crossing within kEmergencyTimeS still triggers aegis_estop.
  {
    RequestFixture fixture({{-1.0, 0.0, 0.5}, {4.0, 0.0, 0.5}});
    fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
    nav_kernel::local::scan::Backend backend(params);

    fixture.request.clock.timestampS = 1.0;
    LocalPlan plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
    const auto active = *plan.spline();
    const nav_kernel::SplineView view(active);
    const double elapsed = 1.2;
    nav_kernel::local::scan::ExecutionFeedback execution{
        active.startTimeS + elapsed, active.trajectoryId, active.startTimeS, false};
    backend.setExecutionFeedback([&execution] { return execution; });

    const Vec3 poseNow = view.position(elapsed);
    const Vec3 velNow = view.velocity(elapsed);
    ASSERT_GT(velNow.x, 0.5);
    const double crossingX = poseNow.x + 0.55 * velNow.x + params.scan.cylinderOffset;
    fixture.request.clock.timestampS = execution.nowS;
    fixture.request.robot.pose.position = poseNow;
    fixture.request.robot.kinematics.valid = true;
    fixture.request.robot.kinematics.linearVelocity = velNow;

    const nav_kernel::PredictedObstacle imminent{
        {crossingX, -0.4, 0.5}, {crossingX, 0.4, 0.5}, 0.30, 0.1, 1.2};
    fixture.request.environment.predictions = {
        &imminent, 1U, execution.nowS + 1.0, execution.nowS, 1.0};
    plan = backend.tick(fixture.request);
    EXPECT_EQ(plan.status(), nav_kernel::LocalPlanStatus::NearFieldStop);
    EXPECT_EQ(backend.debugSnapshot().searchReason, "aegis_estop");
  }
}

TEST(ScanPredictions, DynamicWaitDoesNotChurnReplans) {
  auto params = scanParams();
  params.scan.maxVelocity = 1.0;
  params.scan.maxAcceleration = 1.0;
  params.scan.cylinderOffset = 0.18;
  params.scan.cylinderRadius = 0.40;
  params.scan.replanDistance = 1.0;
  params.scan.noReplanDistance = 0.10;
  params.scan.planningHorizon = 3.5;

  // 1. Active spline with a dynamic crossing beyond kEmergencyTimeS (~1.35 s) must hold
  //    the existing trajectory without churning static replans.
  {
    RequestFixture fixture({{-2.0, 0.0, 0.5}, {4.0, 0.0, 0.5}});
    fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
    nav_kernel::local::scan::Backend backend(params);

    fixture.request.clock.timestampS = 1.0;
    LocalPlan plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
    const auto active = *plan.spline();
    const nav_kernel::SplineView view(active);
    const std::uint64_t initialAttemptId = backend.debugSnapshot().scanAttempt.attemptId;

    double elapsed = 1.2;
    ASSERT_LT(elapsed + 1.5, view.duration() * 2.0 / 3.0);
    nav_kernel::local::scan::ExecutionFeedback execution{
        active.startTimeS + elapsed, active.trajectoryId, active.startTimeS, false};
    backend.setExecutionFeedback([&execution] { return execution; });

    const Vec3 velAtTrigger = view.velocity(elapsed);
    ASSERT_GT(velAtTrigger.x, 0.5);
    const double crossingX = view.position(elapsed + 1.35).x + params.scan.cylinderOffset;
    const nav_kernel::PredictedObstacle distantCrossing{
        {crossingX, -2.0, 0.5}, {crossingX, 0.0, 0.5}, 0.30, 0.1, 1.2};

    for (int tick = 0; tick < 5; ++tick) {
      execution.nowS = active.startTimeS + elapsed;
      fixture.request.clock.timestampS = execution.nowS;
      fixture.request.robot.pose.position = view.position(elapsed);
      fixture.request.robot.kinematics.valid = true;
      fixture.request.robot.kinematics.linearVelocity = view.velocity(elapsed);
      fixture.request.environment.predictions = {
          &distantCrossing, 1U, execution.nowS + 1.5, active.startTimeS + 1.2, 2.0};
      plan = backend.tick(fixture.request);
      ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
      EXPECT_EQ(plan.spline()->trajectoryId, active.trajectoryId);
      EXPECT_TRUE(backend.debugSnapshot().continuityReused);
      EXPECT_EQ(backend.debugSnapshot().scanAttempt.attemptId, initialAttemptId);
      elapsed += 0.02;
    }
  }

  // 2. Stopped robot facing a near-field dynamic pedestrian (< kEmergencyTimeS) holds
  //    NearFieldStop without replanning, and resumes immediately when predictions clear.
  {
    RequestFixture fixture({{0.0, 0.0, 0.5}, {4.0, 0.0, 0.5}});
    fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
    nav_kernel::local::scan::Backend backend(params);
    nav_kernel::local::scan::ExecutionFeedback execution{1.0, 0, 0.0, true};
    backend.setExecutionFeedback([&execution] { return execution; });

    fixture.request.clock.timestampS = 1.0;
    LocalPlan plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
    const auto active = *plan.spline();

    execution = {active.startTimeS + 0.01, active.trajectoryId, active.startTimeS, false};
    fixture.request.clock.timestampS = execution.nowS;
    fixture.request.robot.kinematics.valid = true;
    fixture.request.robot.kinematics.linearVelocity = {0.0, 0.0, 0.0};
    const nav_kernel::PredictedObstacle nearBlocking{
        {0.45, -0.2, 0.5}, {0.45, 0.2, 0.5}, 0.30, 0.1, 1.2};
    fixture.request.environment.predictions = {
        &nearBlocking, 1U, execution.nowS + 1.5, execution.nowS, 1.0};

    plan = backend.tick(fixture.request);
    ASSERT_EQ(plan.status(), nav_kernel::LocalPlanStatus::NearFieldStop);
    EXPECT_EQ(backend.debugSnapshot().searchReason, "aegis_estop");
    const std::uint64_t holdAttemptId = backend.debugSnapshot().scanAttempt.attemptId;

    execution.trajectoryId = 0;
    execution.startTimeS = 0.0;
    execution.frozen = true;
    for (int tick = 0; tick < 5; ++tick) {
      execution.nowS += 0.02;
      fixture.request.clock.timestampS = execution.nowS;
      fixture.request.environment.predictions = {
          &nearBlocking, 1U, execution.nowS + 1.5, execution.nowS, 1.0};
      plan = backend.tick(fixture.request);
      EXPECT_EQ(plan.status(), nav_kernel::LocalPlanStatus::NearFieldStop);
      EXPECT_EQ(backend.debugSnapshot().searchReason, "aegis_estop");
      EXPECT_EQ(backend.debugSnapshot().scanAttempt.attemptId, holdAttemptId);
    }

    execution.nowS += 0.02;
    fixture.request.clock.timestampS = execution.nowS;
    fixture.request.environment.predictions = {nullptr, 0U, execution.nowS + 1.0};
    plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
    EXPECT_EQ(backend.debugSnapshot().searchReason, "scan_execute_trajectory");
    const nav_kernel::SplineView resumed(*plan.spline());
    double maxAbsY = 0.0;
    for (double t = 0.0; t <= resumed.duration(); t += 0.05) {
      maxAbsY = std::max(maxAbsY, std::abs(resumed.position(t).y));
    }
    EXPECT_LT(maxAbsY, 0.10);
  }
}

namespace {

struct ScanAttemptFixture {
  RequestFixture request{{{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}}};
  nav_kernel::local::scan::Grid grid{scanParams(), request.request};
  nav_kernel::local::scan::upstream::SCANPlannerManager manager;

  explicit ScanAttemptFixture(bool motion_intent = false) {
    using namespace nav_kernel::local::scan::upstream;
    PlanParameters plan;
    plan.max_vel_ = motion_intent ? 0.2 : 0.5;
    plan.max_acc_ = 0.5;
    plan.max_jerk_ = 4.0;
    plan.ctrl_pt_dist = 0.2;
    plan.motion_intent_ = motion_intent;
    BsplineOptimizerParams optimizer;
    optimizer.lambda_smooth = 1.0;
    optimizer.lambda_collision = 0.5;
    optimizer.lambda_feasibility = 0.1;
    optimizer.lambda_fitness = 1.0;
    optimizer.dist0 = 0.2;
    optimizer.max_vel = plan.max_vel_;
    optimizer.max_acc = plan.max_acc_;
    manager.initPlanModules(plan, optimizer, std::make_shared<GridMap>(grid));
  }

  bool replan(const Eigen::Vector3d &velocity = Eigen::Vector3d::Zero(),
              const Eigen::Vector3d &acceleration = Eigen::Vector3d::Zero()) {
    return manager.reboundReplan({0.0, 0.0, 0.5}, velocity, acceleration,
                                 {2.0, 0.0, 0.5}, Eigen::Vector3d::Zero(),
                                 true, false, 1.0);
  }
};

}  // namespace

TEST(ScanRouteContinuity, CruiseBoundaryKeepsMovingTimeProfile) {
  using namespace nav_kernel::local::scan::upstream;
  ScanAttemptFixture fixture;
  PlanParameters plan;
  plan.max_vel_ = .6;
  plan.max_acc_ = 2;
  plan.max_jerk_ = 4;
  plan.ctrl_pt_dist = .2;
  plan.preserve_boundary_ = true;
  BsplineOptimizerParams optimizer;
  optimizer.lambda_smooth = 1;
  optimizer.lambda_collision = .5;
  optimizer.lambda_feasibility = .1;
  optimizer.lambda_fitness = 1;
  optimizer.dist0 = .2;
  optimizer.max_vel = plan.max_vel_;
  optimizer.max_acc = plan.max_acc_;
  fixture.manager.updatePlanParameters(plan,optimizer);
  const Eigen::Vector3d start{0,0,.5}, velocity{.58,0,0}, acceleration{.005,0,0};
  const Eigen::Vector3d goal{3.5,0,.5}, terminal{.6,0,0};
  ASSERT_TRUE(fixture.manager.reboundReplan(start,velocity,acceleration,
      goal,terminal,true,false,1)) << fixture.manager.reboundDebug().reason;
  const auto &trajectory=fixture.manager.local_data_.position_traj_;
  const auto derivative=trajectory.getDerivative();
  const auto second=derivative.getDerivative();
  const double duration=trajectory.getTimeSum();
  EXPECT_LT((trajectory.evaluateDeBoorT(0)-start).norm(),1e-9);
  EXPECT_LT((derivative.evaluateDeBoorT(0)-velocity).norm(),1e-9);
  EXPECT_LT((second.evaluateDeBoorT(0)-acceleration).norm(),1e-9);
  EXPECT_LT((trajectory.evaluateDeBoorT(duration)-goal).norm(),1e-9);
  EXPECT_LT((derivative.evaluateDeBoorT(duration)-terminal).norm(),1e-9);
  double minimum=.6,maximum=0;
  for(double t=0;t<=duration;t+=.01) {
    const double speed=derivative.evaluateDeBoorT(t).norm();
    minimum=std::min(minimum,speed);
    maximum=std::max(maximum,speed);
  }
  std::cout << "CRUISE_REPLAN duration="<<duration<<" min_speed="<<minimum
            <<" max_speed="<<maximum<<'\n';
  // An already cruising robot should not lose more than 5% of the speed cap
  // solely because a replan preserves its small nonzero acceleration.
  EXPECT_GE(minimum,.57);
  EXPECT_LE(maximum,.6+1e-9);
}

TEST(ScanRouteContinuity, TinyVelocityAllowsStraightRoute) {
  using namespace nav_kernel::local::scan::upstream;
  ScanAttemptFixture fixture;
  PlanParameters plan;
  plan.max_vel_ = 1;
  plan.max_acc_ = 4;
  plan.max_jerk_ = 4;
  plan.ctrl_pt_dist = .2;
  plan.preserve_boundary_ = true;
  plan.max_body_vx_ = 1;
  plan.max_body_vy_ = 1;
  plan.body_yaw_ = -.00012878145854466894;
  BsplineOptimizerParams optimizer;
  optimizer.lambda_smooth = 1;
  optimizer.lambda_collision = 1;
  optimizer.lambda_feasibility = .1;
  optimizer.lambda_fitness = 1;
  optimizer.dist0 = .2;
  optimizer.max_vel = plan.max_vel_;
  optimizer.max_acc = plan.max_acc_;
  fixture.manager.updatePlanParameters(plan, optimizer);
  const Eigen::Vector3d start{1.503324777581161, -.00035954394675755287, .4451614209995494};
  const Eigen::Vector3d velocity{.00010550980882699271, -.000040096237653109774, -.0002806421528990183};
  const Eigen::Vector3d target{2.7, 0, .435};
  const std::vector<Eigen::Vector3d> waypoints{{1.5923230808036637, .00014264825003915135,
                                                .45185763203631735}, target};
  ASSERT_TRUE(fixture.manager.planGlobalTrajWaypoints(start, velocity,
      Eigen::Vector3d::Zero(), waypoints, Eigen::Vector3d::Zero(),
      Eigen::Vector3d::Zero(), 1));
  ASSERT_TRUE(fixture.manager.reboundReplan(start, velocity, Eigen::Vector3d::Zero(),
      target, Eigen::Vector3d::Zero(), true, false, 1,
      std::pair<double, double>{0, fixture.manager.global_data_.global_duration_}))
      << fixture.manager.reboundDebug().stage << ':' << fixture.manager.reboundDebug().reason;
  const auto &trajectory = fixture.manager.local_data_.position_traj_;
  const auto derivative = trajectory.getDerivative();
  const auto acceleration = derivative.getDerivative();
  ASSERT_LT((derivative.evaluateDeBoorT(0)-velocity).norm(), 1e-9);
  ASSERT_LT((trajectory.evaluateDeBoorT(trajectory.getTimeSum())-target).norm(), 1e-9);
  for (double t=0; t<=trajectory.getTimeSum(); t+=.01) {
    EXPECT_LE(plan.speedRatio(derivative.evaluateDeBoorT(t)), 1+1e-9);
    EXPECT_LE(acceleration.evaluateDeBoorT(t).norm(), plan.max_acc_+1e-9);
  }
}

TEST(ScanRouteContinuity,
     ReversingProjectionNoHandoffStretch) {
  using namespace nav_kernel::local::scan::upstream;
  ScanAttemptFixture fixture;
  PlanParameters plan;
  plan.max_vel_ = .6;
  plan.max_acc_ = 2;
  plan.max_jerk_ = 4;
  plan.ctrl_pt_dist = .2;
  plan.preserve_boundary_ = true;
  BsplineOptimizerParams optimizer;
  optimizer.lambda_smooth = 1;
  optimizer.lambda_collision = .5;
  optimizer.lambda_feasibility = .1;
  optimizer.lambda_fitness = 1;
  optimizer.dist0 = .2;
  optimizer.max_vel = plan.max_vel_;
  optimizer.max_acc = plan.max_acc_;
  fixture.manager.updatePlanParameters(plan, optimizer);

  const Eigen::Vector3d start{0, 0, .5};
  const Eigen::Vector3d goal{3.5, 0, .5};
  const Eigen::Vector3d start_velocity{.5, 0, 0};
  const Eigen::Vector3d reversing_terminal{-.1, 0, 0};
  ASSERT_TRUE(fixture.manager.reboundReplan(
      start, start_velocity, Eigen::Vector3d::Zero(), goal,
      reversing_terminal, true, false, 1));
  const double duration = fixture.manager.local_data_.position_traj_.getTimeSum();
  // The reverse terminal tangent must not be interpreted as extra forward
  // travel. The old projection extended this handoff beyond the baseline
  // stop-to-stop estimate and caused early measured braking in MuJoCo.
  EXPECT_LT(duration, 8.0);
}

TEST(ScanRouteContinuity, DiagonalUsesFollowerBodyAxisSpeeds) {
  using namespace nav_kernel::local::scan::upstream;
  for (double yaw : {0.0,.6}) {
    SCOPED_TRACE(yaw);
    ScanAttemptFixture fixture;
    PlanParameters plan;
    plan.max_vel_ = .6;
    plan.max_acc_ = 2;
    plan.max_jerk_ = 4;
    plan.ctrl_pt_dist = .2;
    plan.preserve_boundary_ = true;
    plan.max_body_vx_ = .6;
    plan.max_body_vy_ = .35;
    plan.body_yaw_ = yaw;
    BsplineOptimizerParams optimizer;
    optimizer.lambda_smooth = 1;
    optimizer.lambda_collision = .5;
    optimizer.lambda_feasibility = .1;
    optimizer.lambda_fitness = 1;
    optimizer.dist0 = .2;
    optimizer.max_vel = plan.max_vel_;
    optimizer.max_acc = plan.max_acc_;
    fixture.manager.updatePlanParameters(plan,optimizer);
    const Eigen::Matrix3d rotation = Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d start{0,0,.5};
    const Eigen::Vector3d goal = start + rotation * Eigen::Vector3d(1.5,-1.5,0);
    const Eigen::Vector3d terminal = rotation * Eigen::Vector3d(.35,-.35,0);
    ASSERT_TRUE(fixture.manager.reboundReplan(start,Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(),goal,terminal,true,false,1))
        << fixture.manager.reboundDebug().stage << ':' << fixture.manager.reboundDebug().reason;
    const auto &trajectory = fixture.manager.local_data_.position_traj_;
    const auto velocity = trajectory.getDerivative();
    const double duration = trajectory.getTimeSum();
    EXPECT_LT((trajectory.evaluateDeBoorT(duration)-goal).norm(),1e-9);
    EXPECT_LT((velocity.evaluateDeBoorT(duration)-terminal).norm(),1e-9);
    for(double t=0;t<=duration;t+=.01) {
      const Eigen::Vector3d body_velocity = rotation.transpose()*velocity.evaluateDeBoorT(t);
      EXPECT_LE(std::abs(body_velocity.x()),.6+1e-8);
      EXPECT_LE(std::abs(body_velocity.y()),.35+1e-8);
      EXPECT_LE(body_velocity.norm(),.6+1e-8);
    }
  }
}

TEST(ScanMotionIntentBoundary, KeepsNonzeroStartVelAccInBounds) {
  ScanAttemptFixture fixture(true);
  const Eigen::Vector3d start(0.0, 0.0, 0.5);
  const Eigen::Vector3d initial_velocity(0.1, 0.0, 0.0);
  const Eigen::Vector3d initial_acceleration(0.1, 0.0, 0.0);
  ASSERT_TRUE(fixture.replan(initial_velocity, initial_acceleration))
      << fixture.manager.reboundDebug().stage << ":" << fixture.manager.reboundDebug().reason;
  const auto &position = fixture.manager.local_data_.position_traj_;
  const auto velocity = position.getDerivative();
  const auto acceleration = velocity.getDerivative();
  const double duration = position.getTimeSum();
  EXPECT_LE((position.evaluateDeBoorT(0.0) - start).norm(), 1e-9);
  EXPECT_LE((velocity.evaluateDeBoorT(0.0) - initial_velocity).norm(), 1e-9);
  EXPECT_LE((acceleration.evaluateDeBoorT(0.0) - initial_acceleration).norm(), 1e-9);
  EXPECT_LE((position.evaluateDeBoorT(duration) - Eigen::Vector3d(2.0, 0.0, 0.5)).norm(), 1e-9);
  EXPECT_LE(velocity.evaluateDeBoorT(duration).norm(), 1e-9);
  EXPECT_LE(acceleration.evaluateDeBoorT(duration).norm(), 1e-9);
  EXPECT_LE(velocity.getControlPoint().colwise().norm().maxCoeff(), 0.2 + 1e-9);
  EXPECT_LE(acceleration.getControlPoint().colwise().norm().maxCoeff(), 0.5 + 1e-9);
}

TEST(ScanMotionIntentBoundary, Clear3DGuideRollsThroughRouteStops) {
  for (const double requestedSpeed : {0.2, 0.5}) {
    SCOPED_TRACE(requestedSpeed);
    for (const bool motionIntent : {true, false}) {
      SCOPED_TRACE(motionIntent ? "motion intent" : "route target");
      RequestFixture fixture({{0.0, 0.0, 0.5}, {1.6, 0.8, 1.1}});
      fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
      fixture.request.maxLinearSpeedMps = requestedSpeed;
      if (motionIntent) {
        fixture.request.objective = nav_kernel::MotionIntentTarget{
            {std::atan2(0.8, 1.6) * 180.0 / M_PI, 1.0, 3.5, 90.0},
            {fixture.route.data(), 2, 1}};
      }
      auto params = scanParams();
      params.scan.maxVelocity = 0.3;
      const double effectiveSpeed = std::min(requestedSpeed, params.scan.maxVelocity);
      nav_kernel::local::scan::Backend backend(params);
      LocalPlan plan;
      for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
        fixture.request.clock.timestampS += 0.01;
        plan = backend.tick(fixture.request);
      }
      ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << ": "
                               << backend.debugSnapshot().scanAttempt.reason;
      const auto &target = *plan.spline();
      EXPECT_DOUBLE_EQ(target.maxLinearSpeedMps, effectiveSpeed);
      const nav_kernel::SplineView spline(target);
      ASSERT_TRUE(spline.valid());
      EXPECT_LT(nav_kernel::distance3D(spline.position(spline.duration()),
                                      fixture.route.back()), 1e-3);
      const auto terminalVelocity = spline.velocity(spline.duration());
      if (motionIntent) {
        const Eigen::Vector3d tangent = Eigen::Vector3d(1.6, 0.8, 0.6).normalized();
        EXPECT_NEAR(terminalVelocity.x, effectiveSpeed * tangent.x(), 1e-3);
        EXPECT_NEAR(terminalVelocity.y, effectiveSpeed * tangent.y(), 1e-3);
        EXPECT_NEAR(terminalVelocity.z, effectiveSpeed * tangent.z(), 1e-3);
      } else {
        EXPECT_NEAR(terminalVelocity.x, 0.0, 1e-3);
        EXPECT_NEAR(terminalVelocity.y, 0.0, 1e-3);
        EXPECT_NEAR(terminalVelocity.z, 0.0, 1e-3);
      }
    }
  }
}

TEST(ScanMotionIntentBoundary, LateralGuideUsesBodyCapKeepsFreeHeading) {
  namespace collision = lingtu::nav::collision;
  for (double yaw : {0.0, .6}) {
    for (double side : {-1.0, 1.0}) {
      SCOPED_TRACE(::testing::Message() << "yaw=" << yaw << " side=" << side);
      const double c = std::cos(yaw), s = std::sin(yaw);
      RequestFixture fixture({{0,0,.5},{-s * side * 2,c * side * 2,.5}});
      fixture.request.robot.pose.yaw = yaw;
      fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
      fixture.request.maxLinearSpeedMps = .6;
      fixture.request.objective = nav_kernel::MotionIntentTarget{
          {side * 90,1,3.5,90},{fixture.route.data(),2,1}};
      auto body = std::make_shared<collision::Body>();
      body->margin_m = 0;
      collision::Part part;
      part.half_size = {.2,.1,.1};
      body->parts.push_back(part);
      fixture.request.body = body;
      const auto &map = fixture.request.environment.collision;
      fixture.request.environment.collision.measuredOccupiedStorage =
          std::make_shared<const std::vector<std::uint8_t>>(map.inflatedBytes,0U);
      fixture.request.environment.collision.knownFreeStorage =
          std::make_shared<const std::vector<std::uint8_t>>(map.inflatedBytes,255U);
      auto params = scanParams();
      params.scan.maxVelocity = .6;
      params.scan.maxAcceleration = 2;
      params.scan.maxBodyVx = .6;
      params.scan.maxBodyVy = .35;
      nav_kernel::local::scan::Backend backend(params);
      LocalPlan plan;
      for (int tick = 0; tick < 30 && !plan.ready(); ++tick) {
        fixture.request.clock.timestampS += .01;
        plan = backend.tick(fixture.request);
      }
      ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << ':'
                               << backend.debugSnapshot().scanAttempt.reason;
      ASSERT_FALSE(fixture.request.bodyHeading.has_value());
      const nav_kernel::SplineView spline(*plan.spline());
      ASSERT_TRUE(spline.valid());
      double maximumSideSpeed = 0;
      for (double t = 0; t <= spline.duration(); t += .01) {
        const auto velocity = spline.velocity(t);
        const double vx = c * velocity.x + s * velocity.y;
        const double vy = -s * velocity.x + c * velocity.y;
        maximumSideSpeed = std::max(maximumSideSpeed,side * vy);
        EXPECT_LE(std::abs(vx),.6 + 1e-8);
        EXPECT_LE(std::abs(vy),.35 + 1e-8);
        EXPECT_LE(std::hypot(vx,vy),.6 + 1e-8);
      }
      EXPECT_GT(maximumSideSpeed,.3);
      const auto terminal = spline.velocity(spline.duration());
      EXPECT_NEAR(side * (-s * terminal.x + c * terminal.y),.35,1e-8);
      EXPECT_LT(nav_kernel::distance3D(spline.position(spline.duration()),
                                      fixture.route.back()),1e-8);
    }
  }
}

TEST(ScanMotionIntentRetiming,
     KeepsMovingStartForShortLateralTarget) {
  using namespace nav_kernel::local::scan::upstream;
  const Eigen::Vector3d start(0.6034440286763203, -0.1933650899937829,
                              -0.0011775607026522361);
  const Eigen::Vector3d initial_acceleration = Eigen::Vector3d::Zero();
  const Eigen::Vector3d target(0.82179419696400013, 0.25643842712090337,
                               -0.0011775607026522361);
  const std::vector<Eigen::Vector3d> initial_velocities{
      {0.32530685229850964, -0.0578586930675915, -0.026038490671518016},
      {0.5, 0.0, 0.0}};
  for (const Eigen::Vector3d &initial_velocity : initial_velocities) {
    SCOPED_TRACE(::testing::Message() << "initial_velocity="
                                      << initial_velocity.transpose());
    RequestFixture request({{start.x(), start.y(), start.z()},
                            {target.x(), target.y(), target.z()}},
                           0.05);
    auto params = scanParams();
    params.scan.voxelResolution = 0.05;
    params.scan.maxVelocity = 0.5;
    params.scan.maxAcceleration = 0.5;
    nav_kernel::local::scan::Grid grid(params, request.request);

    PlanParameters plan;
    plan.max_vel_ = 0.5;
    plan.max_acc_ = 0.5;
    plan.max_jerk_ = 4.0;
    plan.ctrl_pt_dist = 0.2;
    plan.motion_intent_ = true;
    BsplineOptimizerParams optimizer;
    optimizer.lambda_smooth = 1.0;
    optimizer.lambda_collision = 1.0;
    optimizer.lambda_feasibility = 0.1;
    optimizer.lambda_fitness = 1.0;
    optimizer.dist0 = 0.2;
    optimizer.max_vel = plan.max_vel_;
    optimizer.max_acc = plan.max_acc_;
    SCANPlannerManager manager;
    manager.initPlanModules(plan, optimizer, std::make_shared<GridMap>(grid));

    ASSERT_TRUE(manager.reboundReplan(
        start, initial_velocity, initial_acceleration, target,
        Eigen::Vector3d::Zero(), true, false, 1.0))
        << manager.reboundDebug().stage << ":" << manager.reboundDebug().reason;
    const auto &position = manager.local_data_.position_traj_;
    const auto velocity = position.getDerivative();
    const auto acceleration = velocity.getDerivative();
    const double duration = position.getTimeSum();
    EXPECT_LE((position.evaluateDeBoorT(0.0) - start).norm(), 1e-9);
    EXPECT_LE((velocity.evaluateDeBoorT(0.0) - initial_velocity).norm(), 1e-9);
    EXPECT_LE((acceleration.evaluateDeBoorT(0.0) - initial_acceleration).norm(),
              1e-9);
    EXPECT_LE((position.evaluateDeBoorT(duration) - target).norm(), 1e-9);
    EXPECT_LE(velocity.evaluateDeBoorT(duration).norm(), 1e-9);
    EXPECT_LE(acceleration.evaluateDeBoorT(duration).norm(), 1e-9);
    EXPECT_LE(velocity.getControlPoint().colwise().norm().maxCoeff(),
              0.5 + 1e-9);
    EXPECT_LE(acceleration.getControlPoint().colwise().norm().maxCoeff(),
              0.5 + 1e-9);
  }
}

TEST(ScanMotionIntentRetiming, ConvergesWithNonzeroThreeAxisStartAcceleration) {
  using namespace nav_kernel::local::scan::upstream;
  // Physical boundary from a Go2 replan that exhausted three dilation passes.
  const Eigen::Vector3d start(1.2191940642, -0.2191074321, 0.0653090089);
  const Eigen::Vector3d initial_velocity(0.3141680282, -0.0369077086, 0.1247349412);
  const Eigen::Vector3d initial_acceleration(-0.1668969950, 0.0574541903, -0.1276989702);
  const Eigen::Vector3d target(4.0680212247, 0.1674350790, -0.0102147490);
  RequestFixture request({{start.x(), start.y(), start.z()},
                          {target.x(), target.y(), target.z()}}, 0.05);
  auto params = scanParams();
  params.scan.voxelResolution = 0.05;
  nav_kernel::local::scan::Grid grid(params, request.request);
  PlanParameters plan;
  plan.max_vel_ = 0.5;
  plan.max_acc_ = 0.5;
  plan.max_jerk_ = 4.0;
  plan.ctrl_pt_dist = 0.2;
  plan.motion_intent_ = true;
  BsplineOptimizerParams optimizer;
  optimizer.lambda_smooth = 1.0;
  optimizer.lambda_collision = 1.0;
  optimizer.lambda_feasibility = 0.1;
  optimizer.lambda_fitness = 1.0;
  optimizer.dist0 = 0.2;
  optimizer.max_vel = plan.max_vel_;
  optimizer.max_acc = plan.max_acc_;
  SCANPlannerManager manager;
  manager.initPlanModules(plan, optimizer, std::make_shared<GridMap>(grid));

  ASSERT_TRUE(manager.reboundReplan(start, initial_velocity, initial_acceleration,
                                  target, Eigen::Vector3d::Zero(), true, false, 1.0))
      << manager.reboundDebug().stage << ":" << manager.reboundDebug().reason;
  const auto &position = manager.local_data_.position_traj_;
  const auto velocity = position.getDerivative();
  const auto acceleration = velocity.getDerivative();
  const double duration = position.getTimeSum();
  EXPECT_LE((position.evaluateDeBoorT(0.0) - start).norm(), 1e-9);
  EXPECT_LE((velocity.evaluateDeBoorT(0.0) - initial_velocity).norm(), 1e-9);
  EXPECT_LE((acceleration.evaluateDeBoorT(0.0) - initial_acceleration).norm(), 1e-9);
  EXPECT_LE((position.evaluateDeBoorT(duration) - target).norm(), 1e-9);
  EXPECT_LE(velocity.evaluateDeBoorT(duration).norm(), 1e-9);
  EXPECT_LE(acceleration.evaluateDeBoorT(duration).norm(), 1e-9);
  EXPECT_LE(velocity.getControlPoint().colwise().norm().maxCoeff(), 0.5 + 1e-9);
  EXPECT_LE(acceleration.getControlPoint().colwise().norm().maxCoeff(), 0.5 + 1e-9);
}

TEST(ScanBsplineEvaluation, MatchesVectorRecurrence) {
  using nav_kernel::local::scan::upstream::UniformBspline;
  for (int dimension : {1, 3, 5}) {
    for (int degree = 0; degree <= 5; ++degree) {
      Eigen::MatrixXd controls(dimension, 10);
      for (int column = 0; column < controls.cols(); ++column)
        for (int row = 0; row < dimension; ++row)
          controls(row, column) = std::sin(.3 * column + .2 * row);
      UniformBspline spline(controls, degree, .2);
      auto knots = spline.getKnot();
      for (int index = 1; index < knots.size(); ++index)
        knots(index) = knots(index - 1) + .1 + .03 * (index % 3);
      spline.setKnot(knots);
      const double start = knots(degree);
      const double end = knots(controls.cols());
      for (int sample = -1; sample <= 21; ++sample) {
        const double time = start + (end - start) * sample / 20.0;
        const double bounded = std::clamp(time, start, end);
        int knot = degree;
        while (knots(knot + 1) < bounded) ++knot;
        std::vector<Eigen::VectorXd> values;
        for (int index = 0; index <= degree; ++index)
          values.push_back(controls.col(knot - degree + index));
        for (int level = 1; level <= degree; ++level)
          for (int index = degree; index >= level; --index) {
            const double alpha = (bounded - knots(index + knot - degree)) /
                (knots(index + 1 + knot - level) - knots(index + knot - degree));
            values[index] = (1 - alpha) * values[index - 1] + alpha * values[index];
          }
        EXPECT_LE((spline.evaluateDeBoor(time) - values.back()).norm(), 1e-12)
            << dimension << ',' << degree << ',' << sample;
      }
    }
  }
}

TEST(ScanBsplineFeasibility, SpeedOnlyViolationUsesActualSpeedRatio) {
  using nav_kernel::local::scan::upstream::UniformBspline;
  constexpr double interval = 0.2;
  Eigen::MatrixXd controls = Eigen::MatrixXd::Zero(3, 10);
  for (int index = 0; index < controls.cols(); ++index)
    controls(0, index) = 0.051 * index * interval;
  UniformBspline spline(controls, 3, interval);
  spline.setPhysicalLimits(0.05, 0.5, 0.0);
  double ratio = 0.0;
  EXPECT_FALSE(spline.checkFeasibility(ratio, false));
  EXPECT_NEAR(ratio, 1.02, 1e-12);
}

TEST(ScanBsplineParameterization, MatchesDenseLeastSquaresWithThreeAxisBoundaryData) {
  using nav_kernel::local::scan::upstream::UniformBspline;
  // Keep the original dense mathematical problem as a reference for the sparse
  // solver, including inconsistent observations that require least squares.
  for (const int count : {7, 93, 772}) {
    SCOPED_TRACE(count);
    const double interval = count == 772 ? 0.09128709291752769 : 0.2;
    Eigen::MatrixXd collocation = Eigen::MatrixXd::Zero(count + 4, count + 2);
    Eigen::MatrixXd observations(count + 4, 3);
    std::vector<Eigen::Vector3d> points;
    for (int index = 0; index < count; ++index) {
      const double phase = static_cast<double>(index) / (count - 1);
      points.emplace_back(3.5 * phase, 0.3 * std::sin(4.0 * phase),
                          0.5 - 0.1 * phase + 0.02 * std::sin(7.0 * phase));
      observations.row(index) = points.back().transpose();
      collocation.block<1, 3>(index, index) << 1.0 / 6.0, 4.0 / 6.0, 1.0 / 6.0;
    }
    const std::vector<Eigen::Vector3d> derivatives{
        {-0.05, 0.10, -0.01}, {0.03, -0.04, 0.02},
        {0.02, -0.03, 0.01}, {-0.01, 0.02, -0.03}};
    for (int end = 0; end < 2; ++end) {
      const int column = end * (count - 1);
      collocation.block<1, 3>(count + end, column) <<
          -0.5 / interval, 0.0, 0.5 / interval;
      collocation.block<1, 3>(count + 2 + end, column) <<
          1.0 / (interval * interval), -2.0 / (interval * interval),
          1.0 / (interval * interval);
    }
    for (int index = 0; index < 4; ++index)
      observations.row(count + index) = derivatives[index].transpose();

    const Eigen::MatrixXd dense =
        collocation.colPivHouseholderQr().solve(observations);
    Eigen::MatrixXd sparse;
    UniformBspline::parameterizeToBspline(interval, points, derivatives, sparse);
    ASSERT_EQ(sparse.rows(), 3);
    ASSERT_EQ(sparse.cols(), count + 2);
    ASSERT_TRUE(sparse.allFinite());
    const double control_error = (sparse.transpose() - dense).cwiseAbs().maxCoeff();
    const double residual_error =
        (collocation * sparse.transpose() - observations).squaredNorm() -
        (collocation * dense - observations).squaredNorm();
    EXPECT_LE(control_error, 1e-9);
    EXPECT_NEAR(residual_error, 0.0, 1e-10);
    RecordProperty("control_error_" + std::to_string(count), std::to_string(control_error));
    const UniformBspline dense_spline(dense.transpose(), 3, interval);
    const UniformBspline sparse_spline(sparse, 3, interval);
    for (const double time : {0.0, sparse_spline.getTimeSum()}) {
      EXPECT_LE((sparse_spline.evaluateDeBoorT(time) -
                 dense_spline.evaluateDeBoorT(time)).norm(), 1e-9);
      EXPECT_LE((sparse_spline.getDerivative().evaluateDeBoorT(time) -
                 dense_spline.getDerivative().evaluateDeBoorT(time)).norm(), 1e-8);
      EXPECT_LE((sparse_spline.getDerivative().getDerivative().evaluateDeBoorT(time) -
                 dense_spline.getDerivative().getDerivative().evaluateDeBoorT(time)).norm(), 1e-7);
    }
  }
}

TEST(ScanBsplineParameterization, MatchesNonzeroPosVelAccBoundaries) {
  using nav_kernel::local::scan::upstream::UniformBspline;
  const Eigen::Vector3d position(2.0, -1.0, 0.4);
  const Eigen::Vector3d velocity(-0.12, 0.08, -0.03);
  const Eigen::Vector3d acceleration(0.01, 0.02, -0.003);
  const Eigen::Vector3d jerk(0.001, -0.002, 0.0004);
  const auto point = [&](double time) {
    return Eigen::Vector3d(position + time * velocity +
        0.5 * time * time * acceleration + time * time * time * jerk / 6.0);
  };
  const auto speed = [&](double time) {
    return Eigen::Vector3d(velocity + time * acceleration + 0.5 * time * time * jerk);
  };
  constexpr double interval = 0.2;
  constexpr int count = 25;
  constexpr double duration = (count - 1) * interval;
  std::vector<Eigen::Vector3d> points;
  for (int index = 0; index < count; ++index) points.push_back(point(index * interval));
  const std::vector<Eigen::Vector3d> derivatives{
      velocity, speed(duration), acceleration, acceleration + duration * jerk};
  Eigen::MatrixXd controls;
  UniformBspline::parameterizeToBspline(interval, points, derivatives, controls);
  const UniformBspline spline(controls, 3, interval);
  EXPECT_NEAR(spline.getTimeSum(), duration, 1e-12);
  for (const double time : {0.0, duration / 2.0, duration}) {
    EXPECT_LE((spline.evaluateDeBoorT(time) - point(time)).norm(), 1e-10);
    EXPECT_LE((spline.getDerivative().evaluateDeBoorT(time) - speed(time)).norm(), 1e-10);
    EXPECT_LE((spline.getDerivative().getDerivative().evaluateDeBoorT(time) -
               (acceleration + time * jerk)).norm(), 1e-9);
  }
}

TEST(ScanAttemptDiagnostics, SplitsCollisionAndDynamicClearsOnPass) {
  ScanAttemptFixture fixture;
  for (double x = -0.25; x < 0.3; x += 0.1)
    for (double y = -0.25; y < 0.3; y += 0.1)
      for (double z = 0.25; z < 0.8; z += 0.1)
        fixture.request.bitmap.occupy({x, y, z});

  ASSERT_FALSE(fixture.replan());
  const auto failed = fixture.manager.reboundDebug();
  EXPECT_TRUE(failed.attempted);
  EXPECT_FALSE(failed.success);
  EXPECT_EQ(failed.attemptId, 1U);
  EXPECT_EQ(failed.stage, "rebound_optimization");
  EXPECT_EQ(failed.reason, "collision_at_trajectory_start");
  EXPECT_TRUE(failed.optimizerReturnCodeValid);
  EXPECT_TRUE(failed.collisionValid);
  EXPECT_EQ(failed.collisionState, 1);
  EXPECT_GE(failed.collisionTimeS, 0.0);
  EXPECT_EQ(fixture.grid.inflatedOccupancy(
                {failed.collisionPosition.x(), failed.collisionPosition.y(),
                 failed.collisionPosition.z()}, 0.0), 1);
  EXPECT_FALSE(failed.dynamicViolationValid);

  ASSERT_GT(failed.candidateControlPoints.cols(), 3);
  ASSERT_GT(failed.candidateIntervalS, 0.0);
  const nav_kernel::local::scan::upstream::UniformBspline rejected(
      failed.candidateControlPoints, 3, failed.candidateIntervalS);
  EXPECT_LT((rejected.evaluateDeBoorT(failed.collisionTimeS) -
             failed.collisionPosition).norm(), 1e-10);

  fixture.request.bitmap.clear();
  fixture.request.refreshCollision(2);
  fixture.grid = nav_kernel::local::scan::Grid(scanParams(), fixture.request.request);
  ASSERT_TRUE(fixture.replan()) << fixture.manager.reboundDebug().reason;
  const auto &ready = fixture.manager.reboundDebug();
  EXPECT_EQ(ready.attemptId, 2U);
  EXPECT_TRUE(ready.success);
  EXPECT_EQ(ready.stage, "complete");
  EXPECT_EQ(ready.reason, "accepted");
  EXPECT_FALSE(ready.collisionValid);
  EXPECT_FALSE(ready.dynamicViolationValid);
  EXPECT_EQ(ready.candidateControlPoints.size(), 0);

  EXPECT_FALSE(fixture.manager.reboundReplan(
      {0.0, 0.0, 0.5}, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
      {0.0, 0.0, 0.5}, Eigen::Vector3d::Zero(), true, false, 2.0));
  const auto &empty = fixture.manager.reboundDebug();
  EXPECT_EQ(empty.attemptId, 3U);
  EXPECT_EQ(empty.stage, "initialization");
  EXPECT_EQ(empty.reason, "target_too_close");
  EXPECT_FALSE(empty.optimizerReturnCodeValid);
  EXPECT_FALSE(empty.collisionValid);
  EXPECT_EQ(empty.candidateControlPoints.size(), 0);
}

TEST(ScanAttemptDiagnostics, RecordsBoundaryVelAccViolations) {
  for (const bool speed : {true, false}) {
    SCOPED_TRACE(speed ? "speed" : "acceleration");
    ScanAttemptFixture fixture;
    fixture.manager.pp_.vel_tolerance_ = 0.0;
    fixture.manager.pp_.acc_tolerance_ = 0.0;
    const Eigen::Vector3d velocity = speed ? Eigen::Vector3d{1.0, 0.0, 0.0}
                                          : Eigen::Vector3d::Zero();
    const Eigen::Vector3d acceleration = speed ? Eigen::Vector3d::Zero()
                                              : Eigen::Vector3d{2.0, 0.0, 0.0};
    ASSERT_FALSE(fixture.replan(velocity, acceleration));
    const auto &failed = fixture.manager.reboundDebug();
    EXPECT_EQ(failed.stage, "dynamic_feasibility");
    EXPECT_EQ(failed.reason, speed ? "speed_limit_exceeded" : "acceleration_limit_exceeded");
    EXPECT_EQ(failed.dynamicQuantity, speed ? "speed" : "acceleration");
    EXPECT_TRUE(failed.dynamicViolationValid);
    EXPECT_GT(failed.dynamicValue, failed.dynamicLimit);
    EXPECT_DOUBLE_EQ(failed.dynamicLimit, 0.5);
    EXPECT_GE(failed.dynamicTimeS, 0.0);
    EXPECT_TRUE(failed.optimizerReturnCodeValid);
    EXPECT_FALSE(failed.collisionValid);
    EXPECT_TRUE(failed.polyInit);
    EXPECT_FALSE(failed.randomPolyInit);
    EXPECT_EQ(failed.startVelocity, velocity);
    EXPECT_EQ(failed.startAcceleration, acceleration);
    ASSERT_GT(failed.candidateControlPoints.cols(), 3);
    const nav_kernel::local::scan::upstream::UniformBspline rejected(
        failed.candidateControlPoints, 3, failed.candidateIntervalS);
    const auto derivative = speed ? rejected.getDerivative()
                                  : rejected.getDerivative().getDerivative();
    EXPECT_NEAR(derivative.evaluateDeBoorT(failed.dynamicTimeS).norm(),
                failed.dynamicValue, 1e-10);
  }
}

TEST(ScanAttemptDiagnostics, FixedBodyAxisViolationNoTimeStretch) {
  using namespace nav_kernel::local::scan::upstream;
  for (const double yaw : {0.0, 1.5707963267948966}) {
    for (const bool atTarget : {false, true}) {
      SCOPED_TRACE(::testing::Message() << "yaw=" << yaw << " target=" << atTarget);
      ScanAttemptFixture fixture(true);
      auto plan = fixture.manager.pp_;
      plan.max_vel_ = 1.0;
      plan.max_body_vx_ = 1.0;
      plan.max_body_vy_ = .35;
      plan.body_yaw_ = yaw;
      BsplineOptimizerParams optimizer;
      optimizer.lambda_smooth = optimizer.lambda_collision = optimizer.lambda_fitness = 1;
      optimizer.lambda_feasibility = .1;
      optimizer.dist0 = .2;
      optimizer.max_vel = plan.max_vel_;
      optimizer.max_acc = plan.max_acc_;
      fixture.manager.updatePlanParameters(plan, optimizer);
      const Eigen::Vector3d lateral{-std::sin(yaw) * .4, std::cos(yaw) * .4, 0};
      const auto zero = Eigen::Vector3d::Zero().eval();
      ASSERT_LT(lateral.norm(), plan.max_vel_);
      ASSERT_GT(plan.speedRatio(lateral), 1.0);
      ASSERT_FALSE(fixture.manager.reboundReplan({0,0,.5}, atTarget ? zero : lateral,
          zero, {2,0,.5}, atTarget ? lateral : zero, true, false, 1));
      const auto &failed = fixture.manager.reboundDebug();
      EXPECT_EQ(failed.stage, "dynamic_feasibility");
      // This 20 cm / 1 m/s seed is below 0.25 s. Its fixed bad velocity
      // cannot be repaired by stretching the candidate's execution time.
      EXPECT_LT(failed.candidateIntervalS, .25);
      ASSERT_TRUE(fixture.manager.reboundReplan({0,0,.5}, zero, zero, {2,0,.5},
          zero, true, false, 2)) << fixture.manager.reboundDebug().reason;
    }
  }
}

TEST(ScanReferenceSeed, CollinearSamplesKeepStartConnector) {
  const std::vector<Eigen::Vector3d> route{{0,0,.5},{2,0,.5},{2,2,.5},{3,2,1}};
  std::vector<Eigen::Vector3d> sparseResult;
  for (bool dense : {false, true}) {
    SCOPED_TRACE(dense);
    ScanAttemptFixture fixture;
    std::vector<Eigen::Vector3d> waypoints;
    for (std::size_t i = 1; i < route.size(); ++i) {
      const int divisions = dense ? 10 : 1;
      for (int j = 1; j <= divisions; ++j)
        waypoints.push_back(route[i-1] + (route[i]-route[i-1])*j/divisions);
    }
    auto &manager = fixture.manager;
    const auto zero = Eigen::Vector3d::Zero().eval();
    ASSERT_TRUE(manager.planGlobalTrajWaypoints(route.front(), zero, zero,
        waypoints, zero, zero, 1));
    ASSERT_TRUE(manager.reboundReplan({.5,-.3,.5}, zero, zero, route.back(), zero,
        true, false, 1, std::pair<double,double>{0, manager.global_data_.global_duration_}))
        << manager.reboundDebug().reason;
    const auto &curve = manager.local_data_.position_traj_;
    for (int i = 0; i <= 100; ++i) {
      const auto point = curve.evaluateDeBoorT(curve.getTimeSum()*i/100);
      if (dense)
        EXPECT_LT((point-sparseResult[i]).norm(), 1e-6) << i;
      else
        sparseResult.push_back(point);
    }
  }
}

TEST(ScanReboundInitialization, UpstreamStopsGuidanceAtCheckedPrefix) {
  using namespace nav_kernel::local::scan::upstream;
  RequestFixture fixture({{0.0, 0.0, 0.5}, {4.0, 0.0, 0.5}});
  fixture.request.objective = nav_kernel::MotionIntentTarget{
      {0.0, 0.4, 4.0, 90.0}, {fixture.route.data(), 2, 1}};
  for (int x = 12; x <= 33; ++x)
    for (int y = -3; y <= 2; ++y)
      fixture.bitmap.occupy({x * 0.1 + 0.05, y * 0.1 + 0.05, 0.55});
  nav_kernel::local::scan::Grid grid(scanParams(), fixture.request);
  const auto map = std::make_shared<GridMap>(grid);
  BsplineOptimizer optimizer;
  BsplineOptimizerParams params;
  params.lambda_smooth = params.lambda_collision = params.lambda_fitness = 1.0;
  params.lambda_feasibility = 0.1;
  params.dist0 = 0.2;
  params.max_vel = params.max_acc = 0.5;
  optimizer.setParam(params);
  optimizer.setEnvironment(map);
  optimizer.a_star_ = std::make_shared<AStar>();
  optimizer.a_star_->initGridMap(map, {100, 100, 10});
  Eigen::MatrixXd controls(3, 43);
  for (int i = 0; i < controls.cols(); ++i)
    controls.col(i) = Eigen::Vector3d{0.1 * (i - 1), 0.0, 0.5};
  ASSERT_EQ(grid.inflatedOccupancy({2.7, 0.0, 0.5}, 0.0), 1);
  const auto guides = optimizer.initControlPoints(controls);
  EXPECT_TRUE(guides.empty());
}

TEST(ScanReboundInitialization, UpstreamSeedsFromSampledControls) {
  using namespace nav_kernel::local::scan::upstream;
  RequestFixture fixture({{0.0, -0.4, 0.5}, {2.0, -0.4, 0.5}});
  fixture.bitmap.occupy({0.65, -0.25, 0.55});
  nav_kernel::local::scan::Grid grid(scanParams(), fixture.request);
  const auto map = std::make_shared<GridMap>(grid);
  BsplineOptimizer optimizer;
  BsplineOptimizerParams params;
  params.lambda_smooth = params.lambda_collision = params.lambda_fitness = 1.0;
  params.lambda_feasibility = 0.1;
  params.dist0 = 0.2;
  params.max_vel = params.max_acc = 0.5;
  optimizer.setParam(params);
  optimizer.setEnvironment(map);
  optimizer.a_star_ = std::make_shared<AStar>();
  optimizer.a_star_->initGridMap(map, {100, 100, 10});
  Eigen::MatrixXd controls(3, 56);
  for (int i = 0; i < controls.cols(); ++i)
    controls.col(i) = Eigen::Vector3d{2.0 * i / 55.0, -0.4, 0.5};
  controls.col(16) = Eigen::Vector3d{0.538384, -0.221012, 0.5};
  controls.col(17) = Eigen::Vector3d{0.578548, -0.261720, 0.5};
  controls.col(18) = Eigen::Vector3d{0.618674, -0.302492, 0.5};
  for (int i = 0; i < controls.cols(); ++i)
    ASSERT_EQ(map->getInflateOccupancy(controls.col(i), 0.0), 0) << i;
  const auto guides = optimizer.initControlPoints(controls);
  EXPECT_TRUE(guides.empty());
}

// U-turn (chord 0.20 m, seg_len 0.22 m) and closed loop (chord 0.0 m) must
// sample each segment at <= resolution/2 so interior obstacles generate guides.
TEST(ScanReboundInitialization, DetectsObstacleOnUTurnAndLoop) {
  using namespace nav_kernel::local::scan::upstream;
  RequestFixture fixture({{0.0, 0.0, 0.5}, {0.0, 0.2, 0.5}});
  // Occupy x in [1.2, 1.3), y in [-0.1, 0.1), z in [0.5, 0.6) between col(5) and col(6).
  fixture.bitmap.occupy({1.25, -0.05, 0.55});
  fixture.bitmap.occupy({1.25, 0.05, 0.55});
  nav_kernel::local::scan::Grid grid(scanParams(), fixture.request);
  const auto map = std::make_shared<GridMap>(grid);

  auto initOptimizer = [&](BsplineOptimizer &optimizer) {
    BsplineOptimizerParams params;
    params.lambda_smooth = params.lambda_collision = params.lambda_fitness = 1.0;
    params.lambda_feasibility = 0.1;
    params.dist0 = 0.2;
    params.max_vel = params.max_acc = 0.5;
    optimizer.setParam(params);
    optimizer.setEnvironment(map);
    optimizer.a_star_ = std::make_shared<AStar>();
    optimizer.a_star_->initGridMap(map, {100, 100, 10});
  };

  Eigen::MatrixXd controls(3, 20);
  for (int i = 0; i <= 9; ++i)
    controls.col(i) = Eigen::Vector3d{0.22 * i, 0.0, 0.5};
  controls.col(10) = Eigen::Vector3d{1.98, 0.20, 0.5};
  for (int i = 11; i < 20; ++i)
    controls.col(i) = Eigen::Vector3d{0.22 * (19 - i), 0.20, 0.5};
  for (int i = 0; i < controls.cols(); ++i)
    ASSERT_EQ(map->getInflateOccupancy(controls.col(i), 0.0), 0) << i;

  {
    BsplineOptimizer optimizer;
    initOptimizer(optimizer);
    const auto guides = optimizer.initControlPoints(controls);
    ASSERT_EQ(guides.size(), 1U);
    ASSERT_GE(guides.front().size(), 2U);
    for (const auto &pt : guides.front()) {
      EXPECT_TRUE(pt.allFinite());
      EXPECT_EQ(map->getInflateOccupancy(pt, 0.0), 0);
    }
  }

  // Zero global chord (P_0 == P_{N-1}) must not divide by zero or skip interior obstacles.
  controls.col(19) = controls.col(0);
  {
    BsplineOptimizer optimizer;
    initOptimizer(optimizer);
    const auto guides = optimizer.initControlPoints(controls);
    ASSERT_EQ(guides.size(), 1U);
    ASSERT_GE(guides.front().size(), 2U);
    for (const auto &pt : guides.front()) {
      EXPECT_TRUE(pt.allFinite());
      EXPECT_EQ(map->getInflateOccupancy(pt, 0.0), 0);
    }
  }
}

TEST(ScanMotionIntentBoundary, UpstreamRejectsWhenPrefixHasNoCompleteDetour) {
  ScanAttemptFixture fixture(true);
  for (int x = 6; x <= 16; ++x)
    for (int y = -3; y <= 2; ++y)
      fixture.request.bitmap.occupy({x * 0.1 + 0.05, y * 0.1 + 0.05, 0.55});
  EXPECT_FALSE(fixture.replan());
  EXPECT_EQ(fixture.manager.reboundDebug().reason,"collision_restart_limit");
}

TEST(ScanAttemptDiagnostics, RefineReportsItsCollisionAndClearsItOnNextSuccess) {
  using namespace nav_kernel::local::scan::upstream;
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Grid grid(scanParams(), fixture.request);
  BsplineOptimizer optimizer;
  BsplineOptimizerParams params;
  params.lambda_smooth = 1.0;
  params.lambda_collision = 0.5;
  params.lambda_feasibility = 0.1;
  params.lambda_fitness = 1.0;
  params.dist0 = 0.2;
  params.max_vel = params.max_acc = 0.5;
  optimizer.setParam(params);
  optimizer.setEnvironment(std::make_shared<GridMap>(grid));
  Eigen::MatrixXd controls(3, 9);
  for (int i = 0; i < controls.cols(); ++i)
    controls.col(i) = Eigen::Vector3d{0.25 * (i - 1), 0.0, 0.5};
  const UniformBspline candidate(controls, 3, 0.5);
  const double sampleInterval = candidate.getTimeSum() / (controls.cols() - 3);
  for (double t = 0.0; t < candidate.getTimeSum() + 1e-4; t += sampleInterval)
    optimizer.ref_pts_.push_back(candidate.evaluateDeBoorT(t));
  for (double x = -0.25; x < 0.3; x += 0.1)
    for (double y = -0.25; y < 0.3; y += 0.1)
      for (double z = 0.25; z < 0.8; z += 0.1)
        fixture.bitmap.occupy({x, y, z});
  Eigen::MatrixXd output;
  ASSERT_FALSE(optimizer.BsplineOptimizeTrajRefine(controls, 0.5, output));
  const auto failed = optimizer.optimizationDebug();
  EXPECT_EQ(failed.reason, "collision_after_refine");
  EXPECT_TRUE(failed.optimizerReturnCodeValid);
  EXPECT_TRUE(failed.collisionValid);
  EXPECT_EQ(failed.collisionState, 1);
  EXPECT_GE(failed.collisionTimeS, 0.0);
  const UniformBspline rejected(output, 3, 0.5);
  EXPECT_LT((rejected.evaluateDeBoorT(failed.collisionTimeS) -
             failed.collisionPosition).norm(), 1e-10);
  fixture.bitmap.clear();
  ASSERT_TRUE(optimizer.BsplineOptimizeTrajRefine(controls, 0.5, output));
  const auto &ready = optimizer.optimizationDebug();
  EXPECT_EQ(ready.reason, "accepted");
  EXPECT_TRUE(ready.optimizerReturnCodeValid);
  EXPECT_FALSE(ready.collisionValid);
}

TEST(ScanTrajectoryCollision, RefinementLeavesFinalThirdToExecCheck) {
  using namespace nav_kernel::local::scan::upstream;
  RequestFixture fixture({{0.0, 0.0, 0.525}, {4.0, 0.0, 0.525}});
  nav_kernel::local::scan::Grid grid(scanParams(), fixture.request);
  BsplineOptimizer optimizer;
  optimizer.setEnvironment(std::make_shared<GridMap>(grid));
  Eigen::MatrixXd controls(3, 43);
  for (int i = 0; i < controls.cols(); ++i)
    controls.col(i) = Eigen::Vector3d{0.1 * (i - 1), 0.0, 0.525};
  const UniformBspline candidate(controls, 3, 0.2);
  fixture.bitmap.occupy({3.55, 0.025, 0.525});
  ASSERT_EQ(grid.inflatedOccupancy({3.55, 0.0, 0.525}, 0.0), 1);
  EXPECT_TRUE(optimizer.checkTrajectoryCollisionFree(candidate));
  EXPECT_FALSE(optimizer.optimizationDebug().collisionValid);
  fixture.bitmap.clear();
  EXPECT_TRUE(optimizer.checkTrajectoryCollisionFree(candidate));
  EXPECT_FALSE(optimizer.optimizationDebug().collisionValid);
}

TEST(ScanMotionIntentBoundary, UpstreamOptimizerDoesNotCertifyFinalApproach) {
  ScanAttemptFixture fixture(true);
  for (int x = 19; x <= 23; ++x)
    for (int y = -3; y <= 2; ++y)
      for (int z = 2; z <= 8; ++z)
        fixture.request.bitmap.occupy({x * 0.1 + 0.05, y * 0.1 + 0.05, z * 0.1 + 0.05});
  ASSERT_EQ(fixture.grid.inflatedOccupancy({2.0, 0.0, 0.5}, 0.0), 1);
  EXPECT_TRUE(fixture.replan());
  EXPECT_TRUE(fixture.manager.reboundDebug().success);
  EXPECT_FALSE(fixture.manager.reboundDebug().collisionValid);
}

TEST(ScanBackend, ResetUsesUpdatedMap) {
  RequestFixture fixture({{0, 0, .5}, {2, 0, .5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  const auto tick = [&] {
    fixture.request.clock.timestampS += .01;
    return backend.tick(fixture.request);
  };
  LocalPlan plan;
  for (int i = 0; i < 100 && !plan.ready(); ++i) plan = tick();
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;

  for (double x = -.25; x < .3; x += .1)
    for (double y = -.25; y < .3; y += .1)
      for (double z = .25; z < .8; z += .1)
        fixture.bitmap.occupy({x, y, z});
  fixture.refreshCollision(2);
  backend.reset();
  for (int i = 0; i < 20; ++i) {
    plan = tick();
    EXPECT_FALSE(plan.ready());
  }
  EXPECT_EQ(backend.debugSnapshot().scanAttempt.reason,
            "collision_at_trajectory_start");

  fixture.bitmap.clear();
  fixture.request.robot.pose.position.y = .3;
  fixture.refreshCollision(3);
  backend.reset();
  plan = tick();
  for (int i = 0; i < 100 && !plan.ready(); ++i) plan = tick();
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const nav_kernel::SplineView spline(*plan.spline());
  EXPECT_NEAR(spline.position(0).x, 0.0, 1e-6);
  EXPECT_NEAR(spline.position(0).y, .3, 1e-6);
  EXPECT_NEAR(spline.position(0).z, .5, 1e-6);
}

TEST(ScanTrajectoryValidation, SamplesFullTrajectoriesAcrossRoutesAndObstacles) {
  const std::vector<std::vector<Vec3>> routes{
      {{0, 0, 0.5}, {2, 0, 0.5}},
      {{0, 0, 0.5}, {0, 2, 0.5}},
      {{0, 0, 0.5}, {-2, -1, 0.5}},
      {{0, 0, 0.5}, {1, 0.75, 0.5}, {2, 0, 0.5}},
      {{0, 0, 0.5}, {1, 0, 0.5}, {2.5, 0, 0.5}},
  };
  for (std::size_t scene = 0; scene < routes.size(); ++scene) {
    SCOPED_TRACE(scene);
    RequestFixture fixture(routes[scene], 0.05);
    LocalPlannerParams params;
    params.backend = LocalPlannerBackend::Scan;
    params.scan.maxVelocity = 0.75;
    params.scan.maxAcceleration = 0.50;
    if (scene == 4) {
      // Already inflated Mapd cells: the core must detour, not inflate again.
      for (int x = 16; x <= 24; ++x)
        for (int y = -8; y <= 8; ++y)
          for (int z = -20; z < 40; ++z)
            fixture.bitmap.occupy({0.05 * x + 0.025, 0.05 * y + 0.025, 0.05 * z + 0.025});
    }
    fixture.refreshCollision(2);
    nav_kernel::local::scan::Backend backend(params);
    LocalPlan plan;
    for (int tick = 0; tick < 50 && !plan.ready(); ++tick) {
      fixture.request.clock.timestampS = 1.0 + tick * 0.01;
      plan = backend.tick(fixture.request);
    }
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
    nav_kernel::SplineView spline(*plan.spline());
    ASSERT_TRUE(spline.valid());
    ASSERT_GT(spline.duration(), 0.0);
    nav_kernel::local::scan::Grid grid(params, fixture.request);
    ASSERT_TRUE(grid.valid()) << grid.reason();
    const auto start = spline.position(0.0);
    EXPECT_NEAR(start.x, fixture.route.front().x, 0.02);
    EXPECT_NEAR(start.y, fixture.route.front().y, 0.02);
    const auto end = spline.position(spline.duration());
    EXPECT_NEAR(end.x, fixture.route.back().x, 0.15);
    EXPECT_NEAR(end.y, fixture.route.back().y, 0.15);
    const int samples = static_cast<int>(std::ceil(spline.duration() / 0.002));
    int occupiedSamples = 0;
    double maxVelocity = 0.0;
    double maxAcceleration = 0.0;
    for (int i = 0; i <= samples; ++i) {
      const double t = spline.duration() * i / samples;
      const auto position = spline.position(t);
      const auto velocity = spline.velocity(t);
      ASSERT_TRUE(std::isfinite(position.x) && std::isfinite(position.y) && std::isfinite(position.z));
      ASSERT_TRUE(std::isfinite(velocity.x) && std::isfinite(velocity.y) && std::isfinite(velocity.z));
      const double yaw = std::atan2(velocity.y, velocity.x);
      if (!grid.obstacleFree(position, yaw)) ++occupiedSamples;
      maxVelocity = std::max(maxVelocity, std::sqrt(velocity.x * velocity.x + velocity.y * velocity.y + velocity.z * velocity.z));
      // Finite differences audit the emitted trajectory independently of the optimizer's feasibility check.
      constexpr double delta = 0.0001;
      if (t >= delta && t <= spline.duration() - delta) {
        const auto before = spline.velocity(t - delta);
        const auto after = spline.velocity(t + delta);
        const double ax = (after.x - before.x) / (2 * delta);
        const double ay = (after.y - before.y) / (2 * delta);
        const double az = (after.z - before.z) / (2 * delta);
        maxAcceleration = std::max(maxAcceleration, std::sqrt(ax * ax + ay * ay + az * az));
      }
    }
    EXPECT_EQ(occupiedSamples, 0);
    EXPECT_LE(maxVelocity, params.scan.maxVelocity + params.scan.velocityTolerance + 0.001);
    EXPECT_LE(maxAcceleration, params.scan.maxAcceleration + params.scan.accelerationTolerance + 0.001);
    std::cout << "SCAN scene=" << scene << " samples=" << samples + 1
              << " max_velocity=" << maxVelocity << " max_acceleration=" << maxAcceleration
              << " occupied_samples=" << occupiedSamples << '\n';
  }
}

TEST(ScanDefaults, UsesOfficialGridAndSearchScale) {
  const nav_kernel::ScanPlannerParams params;
  EXPECT_DOUBLE_EQ(params.voxelResolution, 0.05);
  EXPECT_DOUBLE_EQ(params.cylinderOffset, 0.18);
  EXPECT_DOUBLE_EQ(nav_kernel::local::scan::Backend::fsmPeriodS(), 0.01);
  EXPECT_DOUBLE_EQ(nav_kernel::local::scan::Backend::collisionPeriodS(), 0.05);
}

TEST(ScanBackend, FailedInitReportsBlockedAndRecovers) {
  RequestFixture fixture({{0.025, 0.025, 0.525}, {2.025, 0.025, 0.525}}, 0.05);
  for (int x = -3; x <= 3; ++x)
    for (int y = -3; y <= 3; ++y)
      fixture.bitmap.occupy({x * 0.05 + 0.025, y * 0.05 + 0.025, 0.525});
  fixture.refreshCollision(2);
  auto params = scanParams();
  params.scan.voxelResolution = 0.05;
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 8; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
    if (plan.status() == nav_kernel::LocalPlanStatus::Blocked) break;
  }
  ASSERT_EQ(plan.status(), nav_kernel::LocalPlanStatus::Blocked);
  EXPECT_EQ(backend.debugSnapshot().searchReason, "aegis_init_failed");
  EXPECT_EQ(backend.checkCollision(fixture.request).status(), nav_kernel::LocalPlanStatus::Blocked);
  fixture.bitmap = CollisionBitmap({-5.0, -5.0, -1.0}, {5.0, 5.0, 2.0}, 0.05);
  fixture.refreshCollision(3);
  for (int tick = 0; tick < 30 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  EXPECT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
}

TEST(ScanBackend, BlockedTargetsAvoidPendingAndRecover) {
  // The distant goal is outside the rolling map, and every forward reference
  // target inside the map is occupied.
  RequestFixture fixture({{0, 0, 0.5}, {6, 0, 0.5}}, 0.05);
  for (int x = 0; x < 100; ++x)
    fixture.bitmap.occupy({x * 0.05 + 0.025, 0.025, 0.525});
  fixture.refreshCollision(2);
  auto params = scanParams();
  params.scan.voxelResolution = 0.05;
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 20; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  EXPECT_EQ(plan.status(), nav_kernel::LocalPlanStatus::Blocked);
  EXPECT_EQ(backend.debugSnapshot().searchReason, "aegis_goal_blocked");
  EXPECT_FALSE(plan.ready());
  fixture.bitmap.clear();
  fixture.refreshCollision(3);
  for (int tick = 0; tick < 30 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  EXPECT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
}

TEST(ScanBackend, ApproachesStopAtTheClosestClearGoalCells) {
  for (bool moving : {true, false}) {
    SCOPED_TRACE(moving);
    RequestFixture fixture({{1.5, 0, .44}, {2.6, 0, .435}}, .05);
    for (int x = 55; x < 80; ++x)
      for (int y = -8; y <= 8; ++y)
        for (int z = 4; z < 16; ++z)
          fixture.bitmap.occupy({(x+.5)*.05, (y+.5)*.05, (z+.5)*.05});
    fixture.refreshCollision(2);
    fixture.request.robot.pose.position = moving ? Vec3{2.2881, .00127, .44185}
                                                : Vec3{2.4202, .0091, .44866};
    fixture.request.robot.kinematics.valid = true;
    fixture.request.robot.kinematics.linearVelocity = moving ? Vec3{.61853, .00306, .09104}
                                                            : Vec3{};
    fixture.request.maxLinearSpeedMps = 1.0;
    auto params = scanParams();
    params.scan.voxelResolution = .05;
    params.scan.cylinderOffset = .25;
    params.scan.maxVelocity = std::sqrt(2.0);
    params.scan.maxAcceleration = 4.0;
    params.scan.accelerationTolerance = 1.2;
    nav_kernel::local::scan::Backend backend(params);
    LocalPlan plan;
    for (int i = 0; i < 20 && !plan.ready(); ++i) {
      fixture.request.clock.timestampS += .01;
      plan = backend.tick(fixture.request);
    }
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().scanAttempt.reason;
    const nav_kernel::SplineView spline(*plan.spline());
    EXPECT_LT(nav_kernel::distance3D(spline.position(0), fixture.request.robot.pose.position), 1e-8);
    EXPECT_LT(nav_kernel::distance3D(spline.velocity(0),
        fixture.request.robot.kinematics.linearVelocity), 1e-8);
    EXPECT_LT(nav_kernel::distance3D(spline.position(spline.duration()), fixture.route.back()), .15);
    EXPECT_LT(nav_kernel::distance3D(spline.velocity(spline.duration()), {}), 1e-8);
    const nav_kernel::local::scan::Grid grid(params, fixture.request);
    EXPECT_EQ(grid.cylinderOccupancy(spline.position(spline.duration()), 0), 0);
    for (double t = 0; t + .001 <= spline.duration(); t += .001)
      EXPECT_LE(nav_kernel::distance3D(spline.velocity(t + .001), spline.velocity(t)) / .001, 5.2);
  }
}

TEST(ScanBackend, StoppedBesideBoxSkipsBlockedReference) {
  RequestFixture fixture({{1.5, 0, .435}, {4.5, 0, .435}, {5.1, 0, .435}}, .05);
  fixture.bitmap = CollisionBitmap({-1, -2, -1}, {7, 2, 2}, .05);
  for (int x = 0; x < 140; ++x)
    for (int y = -40; y < 40; ++y)
      if (std::abs((y+.5)*.05) >= 1.05 ||
          (x >= 56 && x < 76 && std::abs((y+.5)*.05) < .6))
        fixture.bitmap.occupy({(x+.5)*.05, (y+.5)*.05, .435});
  fixture.refreshCollision(2);
  fixture.request.robot.pose = {{3.4132, -.8704, .435}, -.2132};
  fixture.request.robot.kinematics.valid = true;
  fixture.request.maxLinearSpeedMps = 1;
  auto params = scanParams();
  params.scan.voxelResolution = .05;
  params.scan.cylinderOffset = .25;
  params.scan.maxVelocity = std::sqrt(2.0);
  params.scan.maxAcceleration = 4;
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int i = 0; i < 30 && !plan.ready(); ++i) {
    fixture.request.clock.timestampS += .01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().scanAttempt.reason;
  const nav_kernel::SplineView spline(*plan.spline());
  const nav_kernel::local::scan::Grid grid(params, fixture.request);
  const auto start = fixture.request.robot.pose.position, end = fixture.route.back();
  const double yaw = std::atan2(end.y-start.y, end.x-start.x);
  double deviation = 0;
  for (double t = 0; t < spline.duration(); t += .005) {
    const auto position = spline.position(t), next = spline.position(t + .005);
    ASSERT_EQ(grid.cylinderOccupancy(position,
        std::atan2(next.y-position.y, next.x-position.x)), 0) << t;
    const double fraction = t / spline.duration();
    ASSERT_EQ(grid.cylinderOccupancy({start.x + fraction*(end.x-start.x),
        start.y + fraction*(end.y-start.y), start.z}, yaw), 0);
    deviation = std::max(deviation, std::abs((position.x-start.x)*std::sin(yaw) -
        (position.y-start.y)*std::cos(yaw)));
  }
  EXPECT_LT(deviation, .05);
  EXPECT_LT(nav_kernel::distance3D(spline.position(spline.duration()), fixture.route.back()), .15);
}

TEST(ScanBackend, SettledRestartPassesTheExecutionCollisionSampling) {
  // Recorded MID360 occupancy around the stair post, cropped without reinflation.
  RequestFixture fixture({{7.003047734271758,-0.7974033732901403,0.441843961866934},
      {7.002899398133565,-0.7973314393409831,0.441843961866934},
      {4.68550065731679,1.107836027329815,0.4595357234541344},
      {1.35,3.85,0.485},
      {1.359153810984217,3.929773517950581,0.485},
      {1.369512784922856,4.009078361418888,0.485},
      {1.381579444972146,4.087719104733054,0.485},
      {1.395246196450511,4.165737590269246,0.485},
      {1.40970389026566,4.24344848711891,0.485},
      {1.426477670881355,4.320258683546141,0.485},
      {1.457123137501822,4.391674335415958,0.485},
      {1.503309292322005,4.45704638631922,0.485},
      {1.552178702802601,4.5213749489101,0.485},
      {1.601079920371524,4.58569114207774,0.485},
      {1.65,4.65,0.485},
      {2.85,4.65,0.885},
      {3.75,4.65,1.285},
      {5.65,4.65,1.685},
      {6.65,4.65,2.085},
      {6.850000000000001,4.65,2.285},
      {6.944247358366724,4.641371037550083,2.285},
      {7.037833755824101,4.631750633736149,2.285},
      {7.130480230801153,4.620720346201725,2.285},
      {7.222170688112456,4.608256032168681,2.285},
      {7.313140999523471,4.594711499285205,2.285},
      {7.403798512239467,4.580697768359198,2.285},
      {7.481943023504682,4.54791453525702,2.285},
      {7.551613039881721,4.502419559822579,2.285},
      {7.617758558224743,4.451637837337113,2.285},
      {7.68388495049556,4.400827425743341,2.285},
      {7.75,4.350000000000001,2.285},
      {7.4,1.55,2.235}}, .05);
  const auto path = std::filesystem::path(__FILE__).parent_path() /
      "fixtures/scan_stair_post.bits";
  std::ifstream file(path, std::ios::binary);
  ASSERT_TRUE(file.is_open());
  const std::vector<std::uint8_t> bits((std::istreambuf_iterator<char>(file)), {});
  ASSERT_EQ(bits.size(), 15000U);
  auto &map = fixture.request.environment.collision;
  map.inflatedBits = bits.data();
  map.inflatedBytes = bits.size();
  map.sizeX = 80; map.sizeY = 50; map.sizeZ = 30;
  map.resolution = .05;
  map.aabbMin = {.5, 2.75, .25};
  map.aabbMax = {4.5, 5.25, 1.75};
  fixture.request.robot.pose = {{1.9792515135284106,3.4447798822858062,.44640039107286},2.418857814053};
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = {.007881182897,.008279941134,-.013874996858};
  fixture.request.maxLinearSpeedMps = 1;
  fixture.request.clock.executionFrozen = true;
  auto params = scanParams();
  params.scan.voxelResolution = .05;
  params.scan.cylinderOffset = .25;
  params.scan.cylinderRadius = .390512483795333;
  params.scan.maxVelocity = std::sqrt(2.0);
  params.scan.maxAcceleration = 4;
  params.scan.accelerationTolerance = 1.2;
  params.scan.velocityTolerance = 1;
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int i = 0; i < 8 && !plan.ready(); ++i) {
    fixture.request.clock.timestampS += .01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().scanAttempt.reason;
  const nav_kernel::SplineView spline(*plan.spline());
  const nav_kernel::local::scan::Grid grid(params, fixture.request);
  EXPECT_LT(nav_kernel::distance3D(spline.position(0),fixture.request.robot.pose.position), .005);
  for (double t = 0; t < spline.duration()*2/3; t += .01) {
    const auto position=spline.position(t), next=spline.position(t+.01);
    EXPECT_EQ(grid.cylinderOccupancy(position,
        std::atan2(next.y-position.y,next.x-position.x)),0) << t;
  }
}

TEST(ScanTrajectoryValidation, SmallNorthboundSamplesDoNotBecomeEastFacing) {
  using namespace nav_kernel::local::scan::upstream;
  RequestFixture fixture({{0,0,.5},{0,1,.5}}, .05);
  fixture.request.robot.pose.yaw = std::acos(-1.) / 2;
  fixture.bitmap.occupy({.225,.025,.525});
  fixture.refreshCollision(2);
  auto params = scanParams();
  params.scan.voxelResolution = .05;
  params.scan.cylinderOffset = .23;
  const nav_kernel::local::scan::Grid grid(params, fixture.request);
  ASSERT_EQ(grid.cylinderOccupancy({0,0,.5},0),1);
  ASSERT_EQ(grid.cylinderOccupancy({0,0,.5},std::acos(-1.)/2),0);
  BsplineOptimizer optimizer;
  optimizer.setEnvironment(std::make_shared<GridMap>(grid));
  Eigen::MatrixXd controls(3,7);
  controls.row(0).setZero();
  controls.row(1) << 0,0,0,.5,1,1,1;
  controls.row(2).setConstant(.5);
  // Slower timing changes displacement per sample, not the geometric heading.
  for (double interval : {.2, 1.0}) {
    const UniformBspline spline(controls,3,interval);
    EXPECT_TRUE(optimizer.checkTrajectoryCollisionFree(spline))
        << interval << ':' << optimizer.optimizationDebug().reason;
  }
}

TEST(ScanTrajectoryValidation, QuietKeepsYawWhileMovingTurnChecked) {
  using namespace nav_kernel::local::scan::upstream;
  RequestFixture fixture({{0,0,.5},{1,0,.5}}, .05);
  fixture.bitmap.occupy({.025,.225,.525});
  fixture.refreshCollision(2);
  auto params = scanParams();
  params.scan.voxelResolution = .05;
  params.scan.cylinderOffset = .23;
  const nav_kernel::local::scan::Grid grid(params, fixture.request);
  ASSERT_EQ(grid.cylinderOccupancy({0,0,.5},0),0);
  ASSERT_EQ(grid.cylinderOccupancy({0,0,.5},std::acos(-1.)/2),1);
  BsplineOptimizer optimizer;
  optimizer.setEnvironment(std::make_shared<GridMap>(grid));
  Eigen::MatrixXd controls(3,7);
  controls.row(0).setZero();
  controls.row(2).setConstant(.5);
  for (double step : {.0001, .004}) {
    controls.row(1) << 0,0,0,step,2*step,3*step,4*step;
    EXPECT_TRUE(optimizer.checkTrajectoryCollisionFree(UniformBspline(controls,3,.2)));
  }
  controls.row(1) << 0,0,0,.5,1,1.5,2;
  EXPECT_FALSE(optimizer.checkTrajectoryCollisionFree(UniformBspline(controls,3,.2)));
  EXPECT_GT(optimizer.optimizationDebug().collisionTimeS, 0);
}

TEST(ScanTrajectoryValidation, FutureMovingBoundaryUsesItsVelocityHeading) {
  using namespace nav_kernel::local::scan::upstream;
  RequestFixture fixture({{-1,0,.5},{0,1,.5}}, .05);
  fixture.bitmap.occupy({.225,.025,.525});
  fixture.refreshCollision(2);
  auto params = scanParams();
  params.scan.voxelResolution = .05;
  params.scan.cylinderOffset = .23;
  const nav_kernel::local::scan::Grid grid(params, fixture.request);
  const GridMap map(grid);
  ASSERT_EQ(grid.cylinderOccupancy({0,0,.5},0),1);
  EXPECT_EQ(map.getTrajectoryOccupancy({0,0,.5},{0,.2,0},
                                     {0,.002,.5},{0,.2,0},0,.01),0);
}

TEST(ScanBackend, RestToRestCornerKeepsAccLimits) {
  const auto directory = std::filesystem::path(__FILE__).parent_path() / "fixtures";
  std::ifstream routeFile(directory / "scan_rest_corner.route");
  ASSERT_TRUE(routeFile.is_open());
  std::vector<Vec3> route;
  Vec3 point;
  while (routeFile >> point.x >> point.y >> point.z) route.push_back(point);
  ASSERT_EQ(route.size(), 58U);
  RequestFixture fixture(route, .05);
  std::ifstream file(directory / "scan_rest_corner.bits", std::ios::binary);
  ASSERT_TRUE(file.is_open());
  const std::vector<std::uint8_t> bits((std::istreambuf_iterator<char>(file)), {});
  ASSERT_EQ(bits.size(), 18750U);
  auto &map = fixture.request.environment.collision;
  map.inflatedBits = bits.data();
  map.inflatedBytes = bits.size();
  map.sizeX = 100; map.sizeY = 50; map.sizeZ = 30;
  map.resolution = .05;
  map.aabbMin = {.5, 2.75, .25};
  map.aabbMax = {5.5, 5.25, 1.75};
  fixture.request.robot.pose = {{2.3879,3.37746,.428},2.4};
  fixture.request.robot.kinematics.valid = true;
  fixture.request.maxLinearSpeedMps = 1;
  fixture.request.clock.executionFrozen = true;
  auto params = scanParams();
  params.scan.voxelResolution = .05;
  params.scan.cylinderOffset = .23;
  params.scan.cylinderRadius = .32;
  params.scan.maxVelocity = std::sqrt(2.0);
  params.scan.maxAcceleration = 4;
  params.scan.accelerationTolerance = 1.2;
  params.scan.velocityTolerance = 1;
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int i = 0; i < 4; ++i) {
    fixture.request.clock.timestampS += .01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().scanAttempt.reason;
  EXPECT_EQ(backend.debugSnapshot().scanAttempt.attemptId, 1U);
  const nav_kernel::SplineView spline(*plan.spline());
  EXPECT_LT(nav_kernel::distance3D(spline.position(0), fixture.request.robot.pose.position), 1e-8);
  EXPECT_LT(nav_kernel::distance3D(spline.velocity(0), {}), 1e-8);
  EXPECT_LT(nav_kernel::distance3D(spline.velocity(spline.duration()), {}), 1e-8);
  const nav_kernel::local::scan::Grid grid(params, fixture.request);
  for (double t = 0; t < spline.duration(); t += .01) {
    EXPECT_LE(nav_kernel::distance3D(spline.velocity(t), spline.velocity(t+.001))/.001,
              params.scan.maxAcceleration + 1e-6);
    if (t < spline.duration()*2/3) {
      const auto position=spline.position(t), next=spline.position(t+.01);
      EXPECT_EQ(grid.cylinderOccupancy(position,
          std::atan2(next.y-position.y,next.x-position.x)),0) << t;
    }
  }
}

TEST(ScanBackend, BlockedRefReportsNowAndRecovers) {
  using nav_kernel::LocalPlanStatus;
  RequestFixture fixture({{0, 0, 0.5}, {6, 0, 0.5}}, 0.05);
  for (int x = 0; x < 100; ++x)
    fixture.bitmap.occupy({x * 0.05 + 0.025, 0.025, 0.525});
  fixture.refreshCollision(2);
  auto params = scanParams();
  params.scan.voxelResolution = 0.05;
  nav_kernel::local::scan::Backend backend(params);
  const auto tick = [&] {
    fixture.request.clock.timestampS += 0.01;
    return backend.tick(fixture.request);
  };
  LocalPlan plan = tick();
  ASSERT_EQ(plan.status(), LocalPlanStatus::Blocked);
  ASSERT_EQ(backend.debugSnapshot().searchReason, "aegis_goal_blocked");
  for (int round = 0; round < 20; ++round)
    ASSERT_EQ(tick().status(), LocalPlanStatus::Blocked) << round;

  fixture.bitmap.clear();
  fixture.refreshCollision(3);
  plan = tick();
  EXPECT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
}

TEST(ScanBackend, IntentFindsOpenSideWhenRefBlocked) {
  for (const int wallEnd : {18, 45}) {
    SCOPED_TRACE(wallEnd);
    for (const double openSide : {-1.0, 1.0}) {
      SCOPED_TRACE(openSide);
      RequestFixture fixture({{0.025, 0.025, 0.525}, {3.525, 0.025, 0.525}});
      for (int x = 1; x < wallEnd; ++x)
        for (int y = -2; y <= 2; ++y)
          for (int z = 1; z <= 9; ++z)
            fixture.bitmap.occupy({x * 0.1 + 0.025, y * 0.1 + 0.025, z * 0.1 + 0.025});
      for (int x = -45; x < 45; ++x)
        for (int y = 1; y < 45; ++y)
          for (int z = 1; z <= 9; ++z)
            fixture.bitmap.occupy({x * 0.1 + 0.025, -openSide * y * 0.1 + 0.025,
                                  z * 0.1 + 0.025});
      fixture.refreshCollision(2);
      fixture.request.objective = nav_kernel::MotionIntentTarget{
          {0.0, 1.0, 3.5, 90.0}, {fixture.route.data(), 2, 1}};
      fixture.request.maxLinearSpeedMps = 0.5;
      const auto params = scanParams();
      const nav_kernel::local::scan::Grid grid(params, fixture.request);
      ASSERT_EQ(grid.inflatedOccupancy(fixture.route.back(), 0.0), wallEnd == 45 ? 1 : 0);
      ASSERT_EQ(grid.segmentInflatedOccupancy(fixture.route.front(), 0.0,
                                            fixture.route.back(), 0.0), 1);
      nav_kernel::local::scan::Backend backend(params);
      LocalPlan plan;
      for (int tick = 0; tick < 30 && !plan.ready(); ++tick) {
        fixture.request.clock.timestampS += 0.01;
        plan = backend.tick(fixture.request);
      }
      ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
      const nav_kernel::SplineView spline(*plan.spline());
      const auto endpoint = spline.position(spline.duration());
      ASSERT_GT(openSide * (endpoint.y - 0.025), 0.5);
      EXPECT_GE(endpoint.x, 0.025 - 1e-8);
      const auto terminalVelocity = spline.velocity(spline.duration());
      EXPECT_NEAR(terminalVelocity.x, 0.0, 1e-6);
      EXPECT_NEAR(terminalVelocity.y, 0.0, 1e-6);
      EXPECT_NEAR(terminalVelocity.z, 0.0, 1e-6);
      for (double time = 0.0; time < spline.duration(); time += 0.01) {
        const auto position = spline.position(time);
        const auto next = spline.position(std::min(time + 0.01, spline.duration()));
        ASSERT_EQ(grid.segmentInflatedOccupancy(position, 0.0, next, 0.0), 0);
        const auto velocity = spline.velocity(time);
        const double nextTime = std::min(time + 0.01, spline.duration());
        const auto nextVelocity = spline.velocity(nextTime);
        EXPECT_LE(std::hypot(velocity.x, velocity.y), 0.5 + 1e-6);
        EXPECT_LE(std::hypot(nextVelocity.x - velocity.x, nextVelocity.y - velocity.y) /
                      (nextTime - time), 0.5 + 1e-6);
      }
    }
  }
}

TEST(ScanBackend, IntentShortensPathWhenSidesBlocked) {
  RequestFixture fixture({{0.025, 0.025, 0.525}, {3.525, 0.025, 0.525}});
  for (int x = -49; x < 49; ++x)
    for (int z = -9; z < 19; ++z) {
      for (const double y : {-0.175, 0.225})
        fixture.bitmap.occupy({x * 0.1 + 0.025, y, z * 0.1 + 0.025});
    }
  for (int y = -2; y <= 2; ++y)
    for (int z = -9; z < 19; ++z)
      fixture.bitmap.occupy({0.825, y * 0.1 + 0.025, z * 0.1 + 0.025});
  fixture.refreshCollision(2);
  fixture.request.objective = nav_kernel::MotionIntentTarget{
      {0.0, 1.0, 3.5, 90.0}, {fixture.route.data(), 2, 1}};
  fixture.request.maxLinearSpeedMps = 0.5;
  const auto params = scanParams();
  const nav_kernel::local::scan::Grid grid(params, fixture.request);
  ASSERT_EQ(grid.inflatedOccupancy(fixture.route.back(), 0.0), 0);
  ASSERT_EQ(grid.segmentInflatedOccupancy(fixture.route.front(), 0.0,
                                        fixture.route.back(), 0.0), 1);
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 30 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const nav_kernel::SplineView spline(*plan.spline());
  const auto endpoint = spline.position(spline.duration());
  EXPECT_GT(endpoint.x, 0.4);
  EXPECT_LT(endpoint.x, 0.8);
  EXPECT_NEAR(endpoint.y, 0.025, 1e-6);
  for (double t = 0.0; t < spline.duration(); t += 0.01) {
    ASSERT_EQ(grid.segmentInflatedOccupancy(spline.position(t), 0.0,
        spline.position(std::min(t + 0.01, spline.duration())), 0.0), 0);
    const auto velocity = spline.velocity(t);
    EXPECT_LE(std::hypot(velocity.x, velocity.y), 0.5 + 1e-6);
  }
}

TEST(ScanBackend, IntentPrefersRequestedDirOverSideDetour) {
  RequestFixture fixture({{0.025, 0.025, 0.525}, {0.025, 3.525, 0.525}}, 0.05);
  // Left has room for a shorter advance before the wall. Forward/backward
  // detours are longer, but should not override an immediately usable A input.
  for (int x = -99; x < 99; ++x)
    fixture.bitmap.occupy({x * 0.05 + 0.025, 1.025, 0.525});
  fixture.refreshCollision(2);
  fixture.request.objective = nav_kernel::MotionIntentTarget{
      {90.0, 1.0, 3.5, 90.0}, {fixture.route.data(), 2, 1}};
  fixture.request.maxLinearSpeedMps = 0.5;
  auto params = scanParams();
  params.scan.voxelResolution = 0.05;
  nav_kernel::local::scan::Grid grid(params, fixture.request);
  ASSERT_EQ(grid.segmentInflatedOccupancy(fixture.route.front(), 0.0,
                                        fixture.route.back(), 0.0), 1);
  ASSERT_EQ(grid.segmentInflatedOccupancy(fixture.route.front(), 0.0,
                                        {0.025, 0.900, 0.525}, 0.0), 0);
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 30 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const nav_kernel::SplineView spline(*plan.spline());
  const auto endpoint = spline.position(spline.duration());
  EXPECT_NEAR(endpoint.x, 0.025, 1e-6);
  EXPECT_GT(endpoint.y, 0.5);
  EXPECT_LT(endpoint.y, 1.025);
  for (double t = 0.0; t < spline.duration(); t += 0.01)
    ASSERT_EQ(grid.segmentInflatedOccupancy(spline.position(t), 0.0,
        spline.position(std::min(t + 0.01, spline.duration())), 0.0), 0);
}

TEST(ScanBackend, IntentFallsBackToShortSideTargets) {
  for (const double distance : {0.4, 0.3, 0.2}) {
    SCOPED_TRACE(distance);
    for (const double openSide : {-1.0, 1.0}) {
      SCOPED_TRACE(openSide);
      for (const bool referenceBlocked : {false, true}) {
        SCOPED_TRACE(referenceBlocked);
        RequestFixture fixture({{0.025, 1.025, 0.525}, {3.525, 1.025, 0.525}}, 0.05);
        // A narrow lateral pocket has room for this short target, while the
        // forward connection and all longer side targets cross a wall.
        for (int x = -99; x < 99; ++x) {
          fixture.bitmap.occupy({x * 0.05 + 0.025, 1.025 - openSide * 0.05, 0.525});
          fixture.bitmap.occupy({x * 0.05 + 0.025,
                                1.025 + openSide * (distance + 0.05), 0.525});
        }
        for (int y = -99; y < 99; ++y)
          fixture.bitmap.occupy({0.075, y * 0.05 + 0.025, 0.525});
        if (referenceBlocked) {
          for (int x = 2; x < 75; ++x)
            fixture.bitmap.occupy({x * 0.05 + 0.025, 1.025, 0.525});
        }
        fixture.refreshCollision(2);
        fixture.request.objective = nav_kernel::MotionIntentTarget{
            {0.0, 1.0, 3.5, 90.0}, {fixture.route.data(), 2, 1}};
        fixture.request.maxLinearSpeedMps = 0.5;
        auto params = scanParams();
        params.scan.voxelResolution = 0.05;
        const nav_kernel::local::scan::Grid grid(params, fixture.request);
        ASSERT_EQ(grid.segmentInflatedOccupancy(fixture.route.front(), 0.0,
                                              fixture.route.back(), 0.0), 1);
        ASSERT_EQ(grid.segmentInflatedOccupancy(fixture.route.front(), 0.0,
            {0.025, 1.025 + openSide * 0.5, 0.525}, 0.0), 1);
        nav_kernel::local::scan::Backend backend(params);
        LocalPlan plan;
        bool referenceAttempted = false;
        for (int tick = 0; tick < 100 && !plan.ready(); ++tick) {
          fixture.request.clock.timestampS += 0.01;
          plan = backend.tick(fixture.request);
          const auto debug = backend.debugSnapshot();
          if (!referenceBlocked && !referenceAttempted &&
              debug.scanAttempt.attempted && !debug.scanAttempt.success &&
              debug.localTargetValid) {
            // Preserve the existing reference optimizer before adding short
            // targets; some blocked straight guides still yield a safe curve.
            EXPECT_GT(debug.localTarget.x, 1.0);
            EXPECT_NEAR(debug.localTarget.y, 1.025, 1e-6);
            referenceAttempted = true;
          }
        }
        EXPECT_EQ(referenceAttempted, !referenceBlocked);
        ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
        const nav_kernel::SplineView spline(*plan.spline());
        const auto endpoint = spline.position(spline.duration());
        EXPECT_NEAR(endpoint.x, 0.025, 1e-6);
        EXPECT_NEAR(openSide * (endpoint.y - 1.025), distance, 1e-6);
        for (double t = 0.0; t < spline.duration(); t += 0.01) {
          const double nextTime = std::min(t + 0.01, spline.duration());
          ASSERT_EQ(grid.segmentInflatedOccupancy(spline.position(t), 0.0,
              spline.position(nextTime), 0.0), 0);
          const auto velocity = spline.velocity(t);
          const auto nextVelocity = spline.velocity(nextTime);
          EXPECT_LE(std::hypot(velocity.x, velocity.y), 0.5 + 1e-6);
          EXPECT_LE(std::hypot(nextVelocity.x - velocity.x, nextVelocity.y - velocity.y) /
                        (nextTime - t), 0.5 + 1e-6);
        }
      }
    }
  }
}

TEST(ScanBackend, MotionIntentDoesNotDetourOutsideAllowedDirection) {
  RequestFixture fixture({{0.025, 0.025, 0.525}, {3.525, 0.025, 0.525}});
  for (int x = 1; x < 45; ++x)
    for (int y = -2; y <= 2; ++y)
      for (int z = 1; z <= 9; ++z)
        fixture.bitmap.occupy({x * 0.1 + 0.025, y * 0.1 + 0.025, z * 0.1 + 0.025});
  fixture.refreshCollision(2);
  fixture.request.objective = nav_kernel::MotionIntentTarget{
      {0.0, 1.0, 3.5, 0.0}, {fixture.route.data(), 2, 1}};
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 10; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  EXPECT_EQ(plan.status(), nav_kernel::LocalPlanStatus::Blocked);
  EXPECT_EQ(backend.debugSnapshot().searchReason, "aegis_goal_blocked");
}

TEST(ScanBackend, FailedMotionIntentDetourAdvancesOnNextTick) {
  RequestFixture fixture({{0.025, 0.025, 0.525}, {3.525, 0.025, 0.525}});
  for (int x = 1; x < 45; ++x)
    for (int y = -2; y <= 2; ++y)
      for (int z = 1; z <= 9; ++z)
        fixture.bitmap.occupy(
            {x * 0.1 + 0.025, y * 0.1 + 0.025, z * 0.1 + 0.025});
  fixture.refreshCollision(2);
  auto params = scanParams();
  params.scan.maxVelocity = 0.05;
  params.scan.maxAcceleration = 0.5;
  fixture.request.robot.pose.position = {0.025, 0.025, 0.525};
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = {0.1, 0.0, 0.0};
  fixture.request.maxLinearSpeedMps = 0.05;
  fixture.request.objective = nav_kernel::MotionIntentTarget{
      {0.0, 1.0, 3.5, 90.0}, {fixture.route.data(), 2, 1}};
  nav_kernel::local::scan::Backend backend(params);

  fixture.request.clock.timestampS += 0.01;
  ASSERT_EQ(backend.tick(fixture.request).status(), nav_kernel::LocalPlanStatus::Blocked);
  const auto firstDebug = backend.debugSnapshot();
  ASSERT_TRUE(firstDebug.localTargetValid);
  const Vec3 firstTarget = firstDebug.localTarget;
  ASSERT_FALSE(firstDebug.scanAttempt.success);

  fixture.request.clock.timestampS += 0.01;
  ASSERT_EQ(backend.tick(fixture.request).status(), nav_kernel::LocalPlanStatus::Blocked);
  const auto retryDebug = backend.debugSnapshot();
  ASSERT_TRUE(retryDebug.localTargetValid);
  EXPECT_LE(nav_kernel::distance3D(retryDebug.localTarget, firstTarget), 1e-9);

  fixture.bitmap.occupyInflated(
      {static_cast<float>(firstTarget.x), static_cast<float>(firstTarget.y),
       static_cast<float>(firstTarget.z)},
      0.15, 0.3, 0.3);
  fixture.refreshCollision(3);
  fixture.request.clock.timestampS += 0.01;
  ASSERT_EQ(backend.tick(fixture.request).status(), nav_kernel::LocalPlanStatus::Blocked);
  const auto secondDebug = backend.debugSnapshot();
  ASSERT_TRUE(secondDebug.localTargetValid);
  const Vec3 secondTarget = secondDebug.localTarget;
  EXPECT_GT(std::hypot(secondTarget.x - firstTarget.x, secondTarget.y - firstTarget.y), 0.2);
  EXPECT_NEAR(std::hypot(secondTarget.x - 0.025, secondTarget.y - 0.025),
              std::hypot(firstTarget.x - 0.025, firstTarget.y - 0.025), 1e-6);
}

TEST(ScanBackend, IntentKeepsSideThenRejoinsClearedRef) {
  RequestFixture fixture({{0.025, 0.025, 0.525}, {3.525, 0.025, 0.525}});
  for (int x = 1; x < 45; ++x)
    for (int y = -2; y <= 2; ++y)
      for (int z = 1; z <= 9; ++z)
        fixture.bitmap.occupy({x * 0.1 + 0.025, y * 0.1 + 0.025, z * 0.1 + 0.025});
  fixture.refreshCollision(2);
  fixture.request.objective = nav_kernel::MotionIntentTarget{
      {0.0, 1.0, 3.5, 90.0}, {fixture.route.data(), 2, 1}};
  fixture.request.maxLinearSpeedMps = 0.5;
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 30 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const auto first = *plan.spline();
  const nav_kernel::SplineView firstView(first);
  const auto firstTarget = firstView.position(firstView.duration());
  fixture.request.robot.pose.position = firstView.position(firstView.duration() * 0.5);
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = firstView.velocity(firstView.duration() * 0.5);
  fixture.request.clock.timestampS = first.startTimeS + firstView.duration() * 0.5;
  for (int tick = 0; tick < 30; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
    if (plan.ready() && plan.spline()->trajectoryId > first.trajectoryId) break;
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const auto continued = *plan.spline();
  ASSERT_GT(continued.trajectoryId, first.trajectoryId);
  const nav_kernel::SplineView continuedView(continued);
  const auto continuedTarget = continuedView.position(continuedView.duration());
  EXPECT_NEAR(continuedTarget.x, firstTarget.x, 1e-6);
  EXPECT_NEAR(continuedTarget.y, firstTarget.y, 1e-6);

  fixture.bitmap.clear();
  fixture.refreshCollision(3);
  fixture.request.robot.kinematics.linearVelocity = {};
  fixture.request.clock.timestampS = continued.startTimeS + continuedView.duration() + 0.2;
  for (int tick = 0; tick < 30; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
    if (plan.ready() && plan.spline()->trajectoryId > continued.trajectoryId) break;
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const auto rejoined = *plan.spline();
  ASSERT_GT(rejoined.trajectoryId, continued.trajectoryId);
  const nav_kernel::SplineView rejoinedView(rejoined);
  const auto rejoinedTarget = rejoinedView.position(rejoinedView.duration());
  EXPECT_NEAR(rejoinedTarget.x, fixture.route.back().x, 0.02);
  EXPECT_NEAR(rejoinedTarget.y, fixture.route.back().y, 0.02);
}

TEST(ScanBackend, IntentRejectsSideBehindEnclosure) {
  RequestFixture fixture({{0.025, 0.025, 0.525}, {3.525, 0.025, 0.525}});
  for (int x = 1; x < 45; ++x)
    for (int y = -2; y <= 2; ++y)
      for (int z = 1; z <= 9; ++z)
        fixture.bitmap.occupy({x * 0.1 + 0.025, y * 0.1 + 0.025, z * 0.1 + 0.025});
  for (int i = -2; i <= 2; ++i)
    for (int z = 1; z <= 9; ++z)
      for (const double side : {-1.0, 1.0}) {
        fixture.bitmap.occupy({i * 0.1 + 0.025, side * 0.2 + 0.025, z * 0.1 + 0.025});
        fixture.bitmap.occupy({side * 0.2 + 0.025, i * 0.1 + 0.025, z * 0.1 + 0.025});
      }
  fixture.refreshCollision(2);
  fixture.request.objective = nav_kernel::MotionIntentTarget{
      {0.0, 1.0, 3.5, 90.0}, {fixture.route.data(), 2, 1}};
  const auto params = scanParams();
  const nav_kernel::local::scan::Grid grid(params, fixture.request);
  ASSERT_EQ(grid.inflatedOccupancy({0.025, 2.025, 0.525}, 0.0), 0);
  ASSERT_EQ(grid.inflatedOccupancy({0.025, -1.975, 0.525}, 0.0), 0);
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 10; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  EXPECT_EQ(plan.status(), nav_kernel::LocalPlanStatus::Blocked);
  EXPECT_EQ(backend.debugSnapshot().searchReason, "aegis_goal_blocked");
}

TEST(ScanBackend, FinalApproachUnder20cmPlansMotion) {
  RequestFixture fixture({{0, 0, 0.5}, {0.18, 0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 30 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const nav_kernel::SplineView spline(*plan.spline());
  EXPECT_NEAR(spline.position(spline.duration()).x, 0.18, 0.02);
}

TEST(ScanBackend, BodyPoseSegmentsPreserveExactTurnCentreAndStoppedEndpoint) {
  namespace collision = lingtu::nav::collision;
  const std::vector<std::vector<Vec3>> segments{
      {{-1.1,0,.35},{-.25,.1,.35}},
      {{-.268,.0979,.35},{-.25,.1,.35}},
      {{0,0,.35},{.18,0,.35}}};
  for (const auto &segment : segments) {
    SCOPED_TRACE(::testing::Message() << "target=" << segment.back().x << ',' << segment.back().y);
    RequestFixture fixture(segment);
    fixture.request.bodyHeading = 0;
    auto body = std::make_shared<collision::Body>();
    collision::Part part;
    part.link = "base";
    part.half_size = {.15,.08,.08};
    body->parts.push_back(part);
    fixture.request.body = body;
    const auto &map = fixture.request.environment.collision;
    fixture.request.environment.collision.measuredOccupiedStorage =
        std::make_shared<const std::vector<std::uint8_t>>(map.inflatedBytes,0U);
    fixture.request.environment.collision.knownFreeStorage =
        std::make_shared<const std::vector<std::uint8_t>>(map.inflatedBytes,255U);
    auto params = scanParams();
    params.scan.noReplanDistance = .001;
    nav_kernel::local::scan::Backend backend(params);
    LocalPlan plan;
    for (int tick = 0; tick < 30 && !plan.ready(); ++tick) {
      fixture.request.clock.timestampS += .01;
      plan = backend.tick(fixture.request);
    }
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << ':'
                             << backend.debugSnapshot().scanAttempt.reason;
    const nav_kernel::SplineView spline(*plan.spline());
    EXPECT_LE(nav_kernel::distance3D(spline.position(0),segment.front()),1e-8);
    EXPECT_LE(nav_kernel::distance3D(spline.position(spline.duration()),segment.back()),1e-8);
    EXPECT_LE(nav_kernel::distance3D(spline.velocity(spline.duration()),{}),1e-8);
    const nav_kernel::local::scan::Grid grid(params,fixture.request);
    for (double t = 0; t < spline.duration(); t += .01) {
      const double next = std::min(t + .01,spline.duration());
      EXPECT_EQ(grid.trajectoryOccupancy(spline.position(t),spline.velocity(t),
          spline.position(next),spline.velocity(next),t,next),0);
    }
  }
}

TEST(ScanBackend, BodyMetadataDoesNotChangeOrdinaryRouteFit) {
  namespace collision=lingtu::nav::collision;
  RequestFixture fixture({{0,0,.5},{1.1,0,.5}});
  auto body=std::make_shared<collision::Body>();body->margin_m=0;
  collision::Part part;part.half_size={.2,.2,.1};body->parts.push_back(part);
  fixture.request.body=body;
  fixture.request.supportHeightM=.5;
  fixture.request.supportHeightToleranceM=.01;
  fixture.request.robot.kinematics.valid=true;
  fixture.request.robot.kinematics.linearVelocity={.12,0,0};
  // Initial reference acquisition uses the upstream odometry P/V contract,
  // which has no acceleration observation. It starts with zero acceleration.
  // Running handoff is a different contract: it inherits the executing spline's
  // full P/V/A, covered by DelayedHandoffMatchesExecutingPositionVelocityAndAcceleration.
  fixture.request.robot.kinematics.linearAcceleration={.03,0,0};
  CollisionBitmap floor({-5,-5,-1},{5,5,2},.1);
  for(int y=-50;y<50;++y) for(int x=-50;x<50;++x)
    floor.occupy({(x+.5)*.1,(y+.5)*.1,-.05});
  const auto raw=floor.view();
  fixture.request.environment.collision.measuredOccupiedStorage=
      std::make_shared<const std::vector<std::uint8_t>>(raw.inflatedBits,raw.inflatedBits+raw.inflatedBytes);
  fixture.request.environment.collision.knownFreeStorage=
      std::make_shared<const std::vector<std::uint8_t>>(raw.inflatedBytes,255);
  auto params=scanParams();params.scan.noReplanDistance=.001;
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for(int tick=0;tick<30 && !plan.ready();++tick) {
    fixture.request.clock.timestampS+=.01;
    plan=backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << ':'
                           << backend.debugSnapshot().scanAttempt.reason;
  const auto withBody = *plan.spline();
  fixture.request.body.reset();
  fixture.request.supportHeightM.reset();
  fixture.request.supportHeightToleranceM.reset();
  nav_kernel::local::scan::Backend reference(params);
  plan = {};
  for (int tick=0; tick<30 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += .01;
    plan = reference.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const auto withoutBody = *plan.spline();
  ASSERT_EQ(withBody.controls.size(),withoutBody.controls.size());
  for (std::size_t i=0;i<withBody.controls.size();++i)
    EXPECT_LT(nav_kernel::distance3D(withBody.controls[i],withoutBody.controls[i]),1e-10);
}

TEST(ScanBackend, RemovesShortCollinearCorridorCutBeforeEndpoint) {
  RequestFixture fixture({{0, 0, 0.5}, {3.5, 0, 0.5}, {3.7, 0, 0.5}});
  fixture.request.robot.pose.yaw = M_PI;
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 30 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const nav_kernel::SplineView spline(*plan.spline());
  double minimumX = 0.0;
  for (double time = 0.0; time <= spline.duration(); time += 0.01)
    minimumX = std::min(minimumX, spline.position(time).x);
  EXPECT_GE(minimumX, -0.02);
  const auto debug = backend.debugSnapshot();
  ASSERT_TRUE(debug.localTargetValid);
  EXPECT_GT(debug.localTarget.x, 3.0);
  EXPECT_LE(debug.localTarget.x, 3.7);
  EXPECT_NEAR(spline.position(spline.duration()).x, debug.localTarget.x, 0.02);
}

TEST(ScanReferenceAdapter, FoldsOnlyShortCollinearCorridorCuts) {
  const std::vector<Vec3> collinear{
      {0, 0, 0.5}, {3.5, 0, 0.5}, {3.7, 0, 0.5}};
  const auto folded = nav_kernel::local::scan::detail::adaptReferencePath(
      {collinear.data(), static_cast<int>(collinear.size()), 1}, 0.4);
  ASSERT_EQ(folded.size(), 2U);
  EXPECT_DOUBLE_EQ(folded.back().x(), 3.7);
  EXPECT_NEAR(folded.back().z(), 0.1, 1e-12);

  const std::vector<Vec3> lateralBend{
      {0, 0, 0.5}, {3.5, 0, 0.5}, {3.5, 0.2, 0.5}, {4.0, 0.2, 0.5}};
  const auto lateral = nav_kernel::local::scan::detail::adaptReferencePath(
      {lateralBend.data(), static_cast<int>(lateralBend.size()), 1}, 0.4);
  ASSERT_EQ(lateral.size(), lateralBend.size());
  EXPECT_DOUBLE_EQ(lateral[2].y(), 0.2);
  EXPECT_DOUBLE_EQ(lateral.back().x(), 4.0);

  const std::vector<Vec3> elevationBend{
      {0, 0, 0.5}, {3.5, 0, 0.5}, {3.7, 0, 0.7}, {4.0, 0, 0.7}};
  const auto elevated = nav_kernel::local::scan::detail::adaptReferencePath(
      {elevationBend.data(), static_cast<int>(elevationBend.size()), 1}, 0.4);
  ASSERT_EQ(elevated.size(), elevationBend.size());
  EXPECT_NEAR(elevated[2].z(), 0.3, 1e-12);
  EXPECT_DOUBLE_EQ(elevated.back().x(), 4.0);
}

TEST(ScanBackend, OccupiedEndpointFallbackRetainsGoalForMapRecovery) {
  RequestFixture fixture({{0, 0, 0.5}, {2, 0, 0.5}}, 0.05);
  for (int x = 1; x < 50; ++x)
    fixture.bitmap.occupy({x * 0.05 + 0.025, 0.025, 0.525});
  fixture.refreshCollision(2);
  auto params = scanParams();
  params.scan.voxelResolution = 0.05;
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 20; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const nav_kernel::SplineView prefix(*plan.spline());
  ASSERT_GT(prefix.position(prefix.duration()).x, 0.001);
  ASSERT_LT(prefix.position(prefix.duration()).x, 0.05);
  fixture.request.robot.pose.position = prefix.position(prefix.duration());
  fixture.request.clock.timestampS += prefix.duration();
  fixture.bitmap.clear();
  fixture.refreshCollision(3);
  for (int tick = 0; tick < 30; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
    if (plan.ready()) {
      const nav_kernel::SplineView candidate(*plan.spline());
      if (std::abs(candidate.position(candidate.duration()).x - 2.0) < 0.02) break;
    }
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const nav_kernel::SplineView spline(*plan.spline());
  EXPECT_NEAR(spline.position(spline.duration()).x, 2.0, 0.02);
}

TEST(ScanTrajectoryValidation, TranslatedWallSafePrefixReplansTail) {
  RequestFixture fixture({{10.0, -3.0, 0.0}, {10.0, -2.2, 0.0},
                          {10.0, -1.4, 0.0}, {10.0, -0.6, 0.0}});
  fixture.bitmap = CollisionBitmap({5.0, -8.0, -2.0}, {15.0, 2.0, 2.0}, 0.1);
  for (int forward = 8; forward <= 16; ++forward)
    for (int lateral = -11; lateral <= 11; ++lateral)
      for (int vertical = -4; vertical <= 4; ++vertical)
        fixture.bitmap.occupy({static_cast<float>(10.0 - lateral * 0.1),
                               static_cast<float>(-3.0 + forward * 0.1),
                               static_cast<float>(vertical) * 0.1F});
  fixture.refreshCollision(2);
  fixture.request.robot.pose.yaw = std::acos(-1.0) * 0.5;
  fixture.request.maxLinearSpeedMps = 0.5;
  auto params = scanParams();
  params.scan.cylinderOffset = 0.18;
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 50 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const SplineTarget original = *plan.spline();
  const nav_kernel::SplineView spline(original);
  ASSERT_TRUE(spline.valid());
  nav_kernel::local::scan::Grid grid(params, fixture.request);
  const int samples = static_cast<int>(std::ceil(spline.duration() / 0.002));
  const double checkedPrefix = spline.duration() * 2.0 / 3.0;
  double firstUnsafeTail = spline.duration();
  for (int index = 0; index <= samples; ++index) {
    const double time = spline.duration() * index / samples;
    const Vec3 position = spline.position(time);
    const Vec3 velocity = spline.velocity(time);
    ASSERT_TRUE(std::isfinite(position.x) && std::isfinite(position.y) &&
                std::isfinite(position.z));
    ASSERT_TRUE(std::isfinite(velocity.x) && std::isfinite(velocity.y) &&
                std::isfinite(velocity.z));
    const bool free = grid.obstacleFree(position, std::atan2(velocity.y, velocity.x));
    if (time <= checkedPrefix) {
      EXPECT_TRUE(free) << "time=" << time << " fraction=" << time / spline.duration();
    } else if (!free) {
      firstUnsafeTail = std::min(firstUnsafeTail, time);
    }
  }
  if (firstUnsafeTail < spline.duration()) {
    // The upstream rolling-horizon contract checks the tail as execution enters it.
    double time = checkedPrefix + 0.01;
    bool replaced = false;
    for (int tick = 0; tick < 20 && time < firstUnsafeTail && !replaced; ++tick, time += 0.01) {
      fixture.request.clock.timestampS = original.startTimeS + time;
      fixture.request.robot.pose.position = spline.position(time);
      fixture.request.robot.kinematics.linearVelocity = spline.velocity(time);
      fixture.request.robot.kinematics.valid = true;
      const Vec3 velocity = fixture.request.robot.kinematics.linearVelocity;
      fixture.request.robot.pose.yaw = std::atan2(velocity.y, velocity.x);
      plan = tick == 0 ? backend.checkCollision(fixture.request) : backend.tick(fixture.request);
      replaced = plan.status() == nav_kernel::LocalPlanStatus::NearFieldStop ||
                 (plan.ready() && plan.spline()->trajectoryId != original.trajectoryId);
    }
    ASSERT_TRUE(replaced) << "the unsafe tail must be replaced or stopped before its first collision";
    if (plan.status() == nav_kernel::LocalPlanStatus::NearFieldStop) {
      EXPECT_FALSE(plan.ready());
      return;
    }
    const nav_kernel::SplineView replacement(*plan.spline());
    ASSERT_TRUE(replacement.valid());
    for (double time = 0.0; time < replacement.duration() * 2.0 / 3.0; time += 0.002) {
      const Vec3 position = replacement.position(time);
      const Vec3 velocity = replacement.velocity(time);
      EXPECT_TRUE(grid.obstacleFree(position, std::atan2(velocity.y, velocity.x)));
    }
  }
}

TEST(ScanTrajectoryValidation, EStopNotReadyAndRecoversWhenClear) {
  RequestFixture fixture({{0, 0, 0.5}, {2, 0, 0.5}}, 0.05);
  LocalPlannerParams params;
  params.backend = LocalPlannerBackend::Scan;
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS = 1.0 + tick * 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const auto firstId = plan.spline()->trajectoryId;
  // A wall fills the complete local volume ahead; there is no detour.
  for (int x = 7; x <= 17; ++x)
    for (int y = -100; y < 100; ++y)
      for (int z = -20; z < 40; ++z)
        fixture.bitmap.occupy({x * 0.05 + 0.025, y * 0.05 + 0.025, z * 0.05 + 0.025});
  fixture.refreshCollision(2);
  {
    const auto &target = *plan.spline();
    const nav_kernel::SplineView original(target);
    const nav_kernel::local::scan::Grid collision_grid(params, fixture.request);
    double first_collision = original.duration();
    for (double time = 0.0; time < original.duration(); time += .01) {
      const auto position = original.position(time);
      const auto velocity = original.velocity(time);
      if (!collision_grid.obstacleFree(position, std::atan2(velocity.y, velocity.x))) {
        first_collision = time;
        break;
      }
    }
    ASSERT_LT(first_collision, original.duration());
    // Exercise the same imminent collision even when seed timing changes.
    fixture.request.clock.timestampS = target.startTimeS +
        std::max(0.0, first_collision - .25);
  }
  plan = backend.checkCollision(fixture.request);
  ASSERT_EQ(plan.status(), nav_kernel::LocalPlanStatus::NearFieldStop);
  ASSERT_FALSE(plan.ready());
  EXPECT_TRUE(plan.previewPath().empty());
  EXPECT_EQ(backend.debugSnapshot().searchReason, "aegis_estop");
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = {0.0, 0.0, 0.12};
  for (int tick = 0; tick < 3; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
    EXPECT_FALSE(plan.ready());
  }

  fixture.bitmap.clear();
  fixture.refreshCollision(3);
  for (int tick = 0; tick < 3; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    EXPECT_EQ(backend.tick(fixture.request).status(), nav_kernel::LocalPlanStatus::NearFieldStop);
  }
  fixture.request.robot.kinematics.linearVelocity = {};
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const auto &target = *plan.spline();
  EXPECT_GT(target.trajectoryId, firstId);
  const nav_kernel::SplineView spline(target);
  ASSERT_TRUE(spline.valid());
  EXPECT_GT(spline.position(spline.duration()).x, 1.0);
}

TEST(ScanGridAdapter, RequiresTheConfiguredCollisionMapResolution) {
  const auto params = scanParams();
  const std::vector<Vec3> route{{0, 0, .5}, {2, 0, .5}};
  RequestFixture matching(route, .10);
  const nav_kernel::local::scan::Grid valid(params, matching.request);
  ASSERT_TRUE(valid.valid()) << valid.reason();
  EXPECT_DOUBLE_EQ(valid.resolution(), .10);

  RequestFixture mismatching(route, .05);
  const nav_kernel::local::scan::Grid invalid(params, mismatching.request);
  EXPECT_FALSE(invalid.valid());
  EXPECT_EQ(invalid.reason(), "collision_map_resolution_mismatch");
}

TEST(ScanGridAdapter, DisabledCollisionKeepsResolution) {
  auto params = scanParams();
  params.checkObstacle = false;
  LocalPlanRequest request;
  nav_kernel::local::scan::Grid grid(params, request);
  ASSERT_TRUE(grid.valid());
  EXPECT_DOUBLE_EQ(grid.resolution(), params.scan.voxelResolution);
  EXPECT_GT(grid.resolution(), 0.0);
  const nav_kernel::local::scan::upstream::GridMap map(grid);
  EXPECT_DOUBLE_EQ(map.getResolution(), params.scan.voxelResolution);
  EXPECT_EQ(map.getInflateOccupancy({0.0, 0.0, 0.5}, 0.0), 0);
  EXPECT_EQ(map.getInflateOccupancySegment({-100.0, 0.0, 0.5}, 0.0,
                                          {100.0, 0.0, 0.5}, 0.0), 0);

  params.scan.voxelResolution = 0.0;
  nav_kernel::local::scan::Grid invalid(params, request);
  EXPECT_FALSE(invalid.valid());
  EXPECT_EQ(invalid.reason(), "grid_resolution_invalid");
}

TEST(ScanGridAdapter, SegmentDetectsThinCellsBetweenBothCylinderCenters) {
  const Vec3 start{-0.45, 0.05, 0.55};
  const Vec3 end{0.65, 0.05, 0.55};
  const double yaw = std::acos(-1.0) * 0.5;
  auto params = scanParams();
  params.scan.cylinderOffset = 0.2;
  for (const double sign : {-1.0, 1.0}) {
    RequestFixture fixture({start, end});
    fixture.bitmap.occupy({0.05, 0.05 + sign * params.scan.cylinderOffset, 0.55});
    fixture.refreshCollision(2);
    nav_kernel::local::scan::Grid grid(params, fixture.request);
    ASSERT_EQ(grid.inflatedOccupancy(start, yaw), 0);
    ASSERT_EQ(grid.inflatedOccupancy(end, yaw), 0);
    EXPECT_EQ(grid.segmentInflatedOccupancy(start, yaw, end, yaw), 1);
    EXPECT_EQ(grid.segmentInflatedOccupancy(end, yaw, start, yaw), 1);
    EXPECT_EQ(grid.segmentInflatedOccupancy(start, yaw, start, yaw), 0);
    EXPECT_EQ(grid.segmentInflatedOccupancy({-5.1, 0.05, 0.55}, yaw, start, yaw), -1);
  }
}

TEST(ScanGridAdapter, SegmentTransformsPlanningCoordinatesOnce) {
  const Vec3 start{-0.45, 0.05, 0.55};
  const Vec3 end{0.65, 0.05, 0.55};
  RequestFixture fixture({start, end});
  fixture.bitmap.occupy({1.25, -0.55, 0.75});
  fixture.refreshCollision(2);
  fixture.request.environment.collision.gridFromPlanningTranslation = {1.3, -0.6, 0.2};
  fixture.request.environment.collision.gridFromPlanningYaw = std::acos(-1.0) * 0.5;
  nav_kernel::local::scan::Grid grid(scanParams(), fixture.request);
  const nav_kernel::local::scan::upstream::GridMap map(grid);
  ASSERT_EQ(map.getInflateOccupancy({start.x, start.y, start.z}, 0.0), 0);
  ASSERT_EQ(map.getInflateOccupancy({end.x, end.y, end.z}, 0.0), 0);
  EXPECT_EQ(map.getInflateOccupancySegment({start.x, start.y, start.z}, 0.0,
                                          {end.x, end.y, end.z}, 0.0), 1);
}

TEST(ScanGridAdapter, SegmentChecksVerticalCellsAndCornerContact) {
  RequestFixture fixture({{0.05, 0.05, 0.05}, {0.05, 0.05, 0.95}});
  fixture.bitmap.occupy({0.05, 0.05, 0.55});
  fixture.refreshCollision(2);
  nav_kernel::local::scan::Grid vertical(scanParams(), fixture.request);
  EXPECT_EQ(vertical.segmentInflatedOccupancy(fixture.route.front(), 0.0,
                                              fixture.route.back(), 0.0), 1);

  fixture.bitmap.clear();
  fixture.bitmap.occupy({0.15, 0.15, 0.55});
  fixture.refreshCollision(3);
  nav_kernel::local::scan::Grid corner(scanParams(), fixture.request);
  ASSERT_EQ(corner.inflatedOccupancy({0.15, 0.05, 0.55}, 0.0), 0);
  ASSERT_EQ(corner.inflatedOccupancy({0.05, 0.15, 0.55}, 0.0), 0);
  EXPECT_EQ(corner.segmentInflatedOccupancy({0.15, 0.05, 0.55}, 0.0,
                                           {0.05, 0.15, 0.55}, 0.0), 1);
}

TEST(ScanGridAdapter, LateralIntentUsesBodyFootprint) {
  RequestFixture fixture({{0.05, 0.05, 0.55}, {0.05, 2.05, 0.55}});
  auto params = scanParams();
  params.scan.cylinderOffset = 0.25;
  fixture.bitmap.occupy({0.30, 0.75, 0.55});
  fixture.refreshCollision(2);
  const Vec3 end{0.05, 1.05, 0.55};
  nav_kernel::local::scan::Grid autonomous(params, fixture.request);
  EXPECT_EQ(autonomous.segmentInflatedOccupancy(fixture.route.front(), M_PI / 2, end, M_PI / 2), 0);
  fixture.request.objective = nav_kernel::MotionIntentTarget{
      {90.0, 0.5, 2.0, 90.0}, {fixture.route.data(), 2, 1}};
  nav_kernel::local::scan::Grid lateral(params, fixture.request);
  EXPECT_EQ(lateral.segmentInflatedOccupancy(fixture.route.front(), M_PI / 2, end, M_PI / 2), 1);
  EXPECT_EQ(lateral.inflatedOccupancy({0.05, 0.75, 0.55}, M_PI / 2), 1);
}

TEST(ScanGridAdapter, RouteBodyHeadingKeeps3DFootprint) {
  RequestFixture fixture({{0.05, 0.05, 0.55}, {0.05, 2.05, 0.55}});
  auto params = scanParams();
  params.scan.cylinderOffset = 0.25;
  const Vec3 end{0.05, 1.05, 0.55};
  fixture.bitmap.occupy({0.30, 0.75, 0.55});
  fixture.refreshCollision(2);
  nav_kernel::local::scan::Grid ordinary(params, fixture.request);
  EXPECT_EQ(ordinary.segmentInflatedOccupancy(fixture.route.front(), M_PI / 2, end, M_PI / 2), 0);
  fixture.request.bodyHeading = 0.0;
  nav_kernel::local::scan::Grid fixed(params, fixture.request);
  EXPECT_EQ(fixed.segmentInflatedOccupancy(fixture.route.front(), M_PI / 2, end, M_PI / 2), 1);
  EXPECT_EQ(fixed.trajectoryOccupancy(fixture.route.front(), {0, .15, 0}, end, {0, .15, 0}, 1, 2), 1);
  EXPECT_EQ(fixed.inflatedOccupancy({0.05, 0.75, 0.55}, M_PI / 2), 1);
  EXPECT_EQ(fixed.segmentInflatedOccupancy({.05, .05, 1.55}, M_PI / 2,
                                          {.05, 1.05, 1.55}, M_PI / 2), 0);

  fixture.bitmap.clear();
  fixture.bitmap.occupy({0.05, 1.30, 0.55});
  fixture.refreshCollision(3);
  nav_kernel::local::scan::Grid sideStep(params, fixture.request);
  EXPECT_EQ(sideStep.segmentInflatedOccupancy(fixture.route.front(), M_PI / 2, end, M_PI / 2), 0);
  fixture.request.bodyHeading.reset();
  nav_kernel::local::scan::Grid tangent(params, fixture.request);
  EXPECT_EQ(tangent.segmentInflatedOccupancy(fixture.route.front(), M_PI / 2, end, M_PI / 2), 1);
}

TEST(ScanGridAdapter, RouteBodyHeadingChecksArcAndBrakeYaw) {
  RequestFixture fixture({{0.05, 0.05, 0.55}, {2.05, 0.05, 0.55}});
  auto params = scanParams();
  params.scan.cylinderOffset = 0.25;
  fixture.request.robot.pose.yaw = M_PI / 2;
  fixture.request.bodyHeading = 0.0;
  fixture.bitmap.occupy({0.22, 0.22, 0.55});
  fixture.refreshCollision(2);
  nav_kernel::local::scan::Grid turning(params, fixture.request);
  EXPECT_EQ(turning.inflatedOccupancy(fixture.route.front(), 0), 1);
  EXPECT_EQ(turning.trajectoryOccupancy(fixture.route.front(), {}, fixture.route.front(), {}, 0, 1), 1);
  // The final brake query follows actual twist, not a desired future heading.
  EXPECT_EQ(turning.brakingOccupancy(fixture.request.robot.pose, {}, .1, .5, 1), 0);
  EXPECT_EQ(turning.brakingOccupancy(fixture.request.robot.pose, {0, 0, -1}, .35, .5, 1), 1);

  fixture.request.robot.pose.yaw = 0;
  nav_kernel::local::scan::Grid aligned(params, fixture.request);
  EXPECT_EQ(aligned.inflatedOccupancy(fixture.route.front(), 0), 0);
  // A model that is already facing the flight must not inherit the previous turn.
  fixture.request.robot.pose.yaw = -M_PI + .12;
  fixture.request.bodyHeading = M_PI;
  nav_kernel::local::scan::Grid wrapped(params, fixture.request);
  EXPECT_EQ(wrapped.inflatedOccupancy(fixture.route.front(), 0), 0);
}

TEST(ScanGridAdapter, RouteBodyHeadingUsesPlanningFrame) {
  RequestFixture fixture({{0.05, 0.05, 0.55}, {0.05, 2.05, 0.55}});
  auto params = scanParams();
  params.scan.cylinderOffset = .24;
  fixture.request.bodyHeading = 0.0;
  fixture.bitmap.occupy({-.75, .25, .55});
  fixture.refreshCollision(2);
  fixture.request.environment.collision.gridFromPlanningYaw = M_PI / 2;
  nav_kernel::local::scan::Grid rotated(params, fixture.request);
  EXPECT_EQ(rotated.segmentInflatedOccupancy(fixture.route.front(), M_PI / 2,
                                            {.05, 1.05, .55}, M_PI / 2), 1);
  fixture.bitmap.clear();
  fixture.refreshCollision(3);
  fixture.request.robot.pose.yaw = M_PI / 2;
  params.scan.cylinderOffset = .25;
  params.scan.cylinderRadius = .001;
  const nav_kernel::PredictedObstacle obstacle{{.225, .225, .55}, {.225, .225, .55},
                                               .001, .50, .60};
  fixture.request.environment.predictions = {&obstacle, 1, 2, 1};
  nav_kernel::local::scan::Grid predicted(params, fixture.request);
  EXPECT_EQ(predicted.trajectoryOccupancy(fixture.route.front(), {}, fixture.route.front(), {}, 0, .2), 1);
  EXPECT_EQ(predicted.trajectoryOccupancy({.05, .05, 1.55}, {}, {.05, .05, 1.55}, {}, 0, .2), 0);
}

TEST(ScanGridAdapter, BrakingSweepUsesPoseAndLatency) {
  RequestFixture fixture({{0.05, 0.05, 0.55}, {2.05, 0.05, 0.55}});
  auto params = scanParams();
  params.scan.cylinderOffset = 0.25;
  fixture.bitmap.occupy({0.70, 0.45, 0.55});
  fixture.refreshCollision(2);
  nav_kernel::local::scan::Grid grid(params, fixture.request);
  const nav_kernel::Pose actual{{0.05, 0.45, 0.55}, 0.0};
  // The planned centreline is clear; the physical robot has deviated sideways.
  EXPECT_EQ(grid.brakingOccupancy(fixture.request.robot.pose, {0.5, 0, 0}, 0.35, 0.5, 1.0), 0);
  EXPECT_EQ(grid.brakingOccupancy(actual, {0.5, 0, 0}, 0.35, 0.5, 1.0), 1);
  EXPECT_EQ(grid.brakingOccupancy(actual, {0.5, 0, 0}, 0.0, 0.5, 1.0), 0);
  EXPECT_EQ(grid.brakingOccupancy(actual, {-0.5, 0, 0}, 0.35, 0.5, 1.0), 0);
  EXPECT_EQ(grid.brakingOccupancy(actual, {0, -0.5, 0}, 0.35, 0.5, 1.0), 0);
}

TEST(ScanGridAdapter, NarrowCorridorAllowsForwardBlocksTurn) {
  RequestFixture fixture({{.025, .025, .525}, {1.025, .025, .525}}, .05);
  auto params = scanParams();
  params.scan.voxelResolution = .05;
  params.scan.cylinderRadius = .25;
  params.scan.cylinderOffset = .19;
  params.scan.bodyClearanceBelow = .10;
  params.scan.bodyClearanceAbove = .25;
  std::vector<float> walls;
  // Source wall cells have inner faces at Y +/-0.30 m. The supplied bitmap
  // already contains their 0.25 m radial inflation, as a Mapd snapshot does.
  for (int x = -40; x <= 40; ++x)
    for (int z = 0; z <= 20; ++z)
      for (double y : {-.325, .325}) {
        walls.push_back(static_cast<float>((x + .5) * .05));
        walls.push_back(static_cast<float>(y));
        walls.push_back(static_cast<float>((z + .5) * .05));
      }
  fixture.bitmap.occupyInflated(walls, params.scan.cylinderRadius, 0, 0);
  fixture.refreshCollision(2);
  const nav_kernel::local::scan::Grid grid(params, fixture.request);
  ASSERT_TRUE(grid.valid()) << grid.reason();
  const auto body = fixture.request.robot.pose;
  const double pi = std::acos(-1.0);
  EXPECT_EQ(grid.inflatedOccupancy(body.position, 0), 0);
  EXPECT_EQ(grid.inflatedOccupancy(body.position, pi), 0);
  EXPECT_EQ(grid.segmentInflatedOccupancy(body.position, 0, fixture.route.back(), 0), 0);
  EXPECT_EQ(grid.brakingOccupancy(body, {.3, 0, 0}, .35, .5, 1), 0);
  EXPECT_DOUBLE_EQ(grid.brakingScale(body, {.3, 0, 0}, .35, .5, 1), 1);

  // Both ends of a half turn fit, but its intermediate perpendicular pose
  // does not. Actual-command braking must check the turning arc, not its ends.
  EXPECT_EQ(grid.inflatedOccupancy(body.position, pi / 2), 1);
  EXPECT_EQ(grid.brakingOccupancy(body, {0, 0, 1}, .35, .5, 1), 1);
  EXPECT_EQ(grid.brakingOccupancy(body, {0, 0, -1}, .35, .5, 1), 1);
  const double scale = grid.brakingScale(body, {0, 0, 1}, .35, .5, 1);
  EXPECT_LT(scale, 1);
  EXPECT_EQ(grid.brakingOccupancy(body, {0, 0, scale}, .35, .5, 1), 0);
  fixture.request.bodyHeading = pi;
  const nav_kernel::local::scan::Grid alignment(params, fixture.request);
  EXPECT_EQ(alignment.inflatedOccupancy(body.position, 0), 1);
}

TEST(ScanGridAdapter, GarageRearHitBlocksCommand) {
  auto params = scanParams();
  params.scan.voxelResolution = .05;
  params.scan.cylinderRadius = .25;
  params.scan.cylinderOffset = .19;
  params.scan.bodyClearanceBelow = .10;
  params.scan.bodyClearanceAbove = .25;
  CollisionBitmap bitmap({2, -2, -2}, {5, 2, 0}, .05);
  std::vector<float> leaf;
  // The fixed Garage witness is one original occupied 0.10 m leaf centred at
  // (3.45, -0.15, -1.25), represented by its eight 0.05 m lookup subcells.
  for (double x : {3.425, 3.475})
    for (double y : {-.175, -.125})
      for (double z : {-1.275, -1.225}) {
        leaf.push_back(static_cast<float>(x));
        leaf.push_back(static_cast<float>(y));
        leaf.push_back(static_cast<float>(z));
      }
  bitmap.occupyInflated(leaf, params.scan.cylinderRadius,
                       params.scan.bodyClearanceAbove, params.scan.bodyClearanceBelow);
  LocalPlanRequest request;
  request.robot.pose = {{3.675405740737915, -.20373751223087311, -1.1807905435562134},
                        -.090659887607880671};
  const std::vector<Vec3> guide{{4.0, -.20373751223087311, -1.1807905435562134},
                               {4.5, -.20373751223087311, -1.1807905435562134}};
  request.objective = RouteTarget{{guide.data(), static_cast<int>(guide.size()), 1}};
  request.environment.collision = bitmap.view();
  const nav_kernel::local::scan::Grid grid(params, request);
  ASSERT_TRUE(grid.valid()) << grid.reason();
  const auto body = request.robot.pose;
  ASSERT_EQ(grid.segmentInflatedOccupancy(guide.front(), body.yaw, guide.back(), body.yaw), 0);
  const Vec3 offset{params.scan.cylinderOffset * std::cos(body.yaw),
                    params.scan.cylinderOffset * std::sin(body.yaw), 0};
  params.scan.cylinderOffset = 0;
  const nav_kernel::local::scan::Grid single(params, request);
  EXPECT_EQ(single.inflatedOccupancy({body.position.x + offset.x,
                                      body.position.y + offset.y, body.position.z}, body.yaw), 0);
  EXPECT_EQ(single.inflatedOccupancy({body.position.x - offset.x,
                                      body.position.y - offset.y, body.position.z}, body.yaw), 1);
  EXPECT_EQ(grid.inflatedOccupancy(body.position, body.yaw), 1);
  // A clear reference ahead cannot replace the measured starting footprint.
  for (const nav_kernel::Twist command : {nav_kernel::Twist{.3, 0, 0},
                                          nav_kernel::Twist{0, 0, .8}}) {
    EXPECT_EQ(grid.brakingOccupancy(body, command, .35, .5, 1), 1);
    EXPECT_DOUBLE_EQ(grid.brakingScale(body, command, .35, .5, 1), 0);
  }
}

TEST(ScanGridAdapter, BrakingSweepChecksRotationAndMapBoundary) {
  RequestFixture fixture({{0.05, 0.05, 0.55}, {2.05, 0.05, 0.55}});
  auto params = scanParams();
  params.scan.cylinderOffset = 0.25;
  fixture.bitmap.occupy({0.20, 0.20, 0.55});
  fixture.refreshCollision(2);
  nav_kernel::local::scan::Grid grid(params, fixture.request);
  EXPECT_EQ(grid.brakingOccupancy(fixture.request.robot.pose, {0, 0, 1.0}, 0.35, 0.5, 1.0), 1);
  EXPECT_EQ(grid.brakingOccupancy(fixture.request.robot.pose, {0, 0, -1.0}, 0.35, 0.5, 1.0), 0);
  EXPECT_EQ(grid.brakingOccupancy({{4.55, 0.05, 0.55}, 0}, {0.5, 0, 0}, 0.35, 0.5, 1.0), -1);
}

TEST(ScanGridAdapter, BrakingLimitApproachesStairsNoFakeZ) {
  RequestFixture fixture({{0.05, 0.05, 0.47}, {2.05, 0.05, 1.47}}, 0.05);
  auto params = scanParams();
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderOffset = 0.25;
  // Inflated upper treads intersect a fast, level braking sweep even though
  // the robot can still approach the first step at a lower speed.
  for (int x = 18; x <= 40; ++x)
    for (int y = -10; y <= 10; ++y)
      fixture.bitmap.occupy({x * 0.05 + 0.025, y * 0.05 + 0.025, 0.475});
  fixture.refreshCollision(2);
  nav_kernel::local::scan::Grid grid(params, fixture.request);
  const auto body = fixture.request.robot.pose;
  ASSERT_EQ(grid.brakingOccupancy(body, {0.75, 0, 0}, 0.35, 0.5, 1.0), 1);
  const double scale = grid.brakingScale(body, {0.75, 0, 0}, 0.35, 0.5, 1.0);
  EXPECT_GT(scale, 0.3);
  EXPECT_LT(scale, 1.0);
  EXPECT_EQ(grid.brakingOccupancy(body, {0.75 * scale, 0, 0}, 0.35, 0.5, 1.0), 0);
  // Moving the real body into that tread must still stop. The ascending
  // reference endpoint cannot authorize lifting the safety footprint.
  EXPECT_DOUBLE_EQ(grid.brakingScale({{0.70, 0.05, 0.47}, 0},
                                      {0.75, 0, 0}, 0.35, 0.5, 1.0), 0.0);
  EXPECT_DOUBLE_EQ(grid.brakingScale(body, {-0.5, 0, 0}, 0.35, 0.5, 1.0), 1.0);
}

TEST(ScanGridAdapter, BrakingLimitRetainsCollisionCheckedTurningArc) {
  RequestFixture fixture({{0.05, 0.05, 0.55}, {2.05, 0.05, 0.55}});
  auto params = scanParams();
  params.scan.cylinderOffset = 0.25;
  fixture.bitmap.occupy({0.50, 0.25, 0.55});
  fixture.refreshCollision(2);
  nav_kernel::local::scan::Grid grid(params, fixture.request);
  const auto body = fixture.request.robot.pose;
  const nav_kernel::Twist command{0.5, 0, 1.0};
  ASSERT_NE(grid.brakingOccupancy(body, command, 0.35, 0.5, 1.0), 0);
  const double scale = grid.brakingScale(body, command, 0.35, 0.5, 1.0);
  EXPECT_GT(scale, 0.0);
  EXPECT_LT(scale, 1.0);
  EXPECT_EQ(grid.brakingOccupancy(body, {0.5 * scale, 0, scale}, 0.35, 0.5, 1.0), 0);
}

TEST(ScanGridAdapter, ReadsMapdInflatedBitsWithoutReinflating) {
  RequestFixture fixture({{-1.0, 0.0, 0.5}, {1.0, 0.0, 0.5}});
  fixture.bitmap.occupy({0.0, 0.0, 0.5});
  fixture.refreshCollision(2);
  nav_kernel::local::scan::Grid grid(scanParams(), fixture.request);
  ASSERT_TRUE(grid.valid()) << grid.reason();
  EXPECT_EQ(grid.occupiedCellCount(), 1);
  EXPECT_EQ(grid.collisionPointCount(), 1);

  auto map = std::make_shared<nav_kernel::local::scan::upstream::GridMap>(grid);
  EXPECT_EQ(map->getInflateOccupancy({0.0, 0.0, 0.5}, 0.0), 1);
  EXPECT_EQ(map->getInflateOccupancy({0.5, 0.0, 0.5}, 0.0), 0);
}

TEST(ScanGridAdapter, KeepsBoundaryAndTwinCylinderSemantics) {
  RequestFixture fixture({{-1.0, 0.0, 0.5}, {1.0, 0.0, 0.5}});
  fixture.refreshCollision(2);
  auto params = scanParams();
  params.scan.cylinderOffset = 0.25;
  nav_kernel::local::scan::Grid grid(params, fixture.request);
  ASSERT_TRUE(grid.valid()) << grid.reason();

  EXPECT_EQ(grid.inflatedOccupancy({-4.7501, 0.0, 0.5}, 3.14159265358979323846), -1);
  EXPECT_EQ(grid.inflatedOccupancy({-4.7498, 0.0, 0.5}, 3.14159265358979323846), 0);

  fixture.bitmap.occupy({0.25, 0.0, 0.5});
  fixture.refreshCollision(3);
  nav_kernel::local::scan::Grid occupiedGrid(params, fixture.request);
  EXPECT_EQ(occupiedGrid.inflatedOccupancy({0.0, 0.0, 0.5}, 0.0), 1);
}

TEST(ScanDynAStar, MovesOccupiedStartBackwardLikeUpstream) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {1.5, 0.0, 0.5}});
  fixture.bitmap.occupy({0.0, 0.0, 0.5});
  fixture.refreshCollision(2);
  nav_kernel::local::scan::Grid grid(scanParams(), fixture.request);
  ASSERT_TRUE(grid.valid()) << grid.reason();

  auto map = std::make_shared<nav_kernel::local::scan::upstream::GridMap>(grid);
  nav_kernel::local::scan::upstream::AStar search;
  search.initGridMap(map, {40, 40, 20});
  ASSERT_EQ(search.search(0.1, {0.0, 0.0, 0.5}, {1.5, 0.0, 0.5}),
            nav_kernel::local::scan::upstream::AStarResult::Success);
  const auto path = search.path();
  ASSERT_GE(path.size(), 2U);
  EXPECT_LT(path.front().x(), -0.05);
  EXPECT_NEAR(path.back().x(), 1.5, 0.11);
}

TEST(ScanDynAStar, AdjustsGuideEndToAnAdmissibleIncomingHeading) {
  using namespace nav_kernel::local::scan;
  using namespace upstream;
  const auto path = std::filesystem::path(__FILE__).parent_path() /
      "fixtures/scan_guide_endpoint.bits";
  std::ifstream file(path, std::ios::binary);
  ASSERT_TRUE(file.is_open());
  const std::vector<std::uint8_t> bits((std::istreambuf_iterator<char>(file)), {});
  ASSERT_EQ(bits.size(), 750U);
  LocalPlanRequest request;
  auto &view = request.environment.collision;
  view.inflatedBits = bits.data(); view.inflatedBytes = bits.size();
  view.sizeX = 60; view.sizeY = 50; view.sizeZ = 2;
  view.resolution = .05;
  view.aabbMin = {2, -1, .4}; view.aabbMax = {5, 1.5, .5};
  view.complete = true; view.live = true;
  auto params = scanParams();
  params.scan.voxelResolution = .05;
  params.scan.cylinderOffset = .23;
  Grid grid(params, request);
  ASSERT_TRUE(grid.valid()) << grid.reason();
  auto map = std::make_shared<GridMap>(grid);
  const Eigen::Vector3d start(3.1569167801104676, .69728865808315, .4386563541387469);
  const Eigen::Vector3d end(3.560668099140927, .6293777752508265, .4379328672213102);
  const Eigen::Vector3d center = .5 * (start + end);
  const Eigen::Vector3d snapped = center + ((end - center) / .05).array().round().matrix() * .05;
  const double yaw = std::atan2(end.y() - start.y(), end.x() - start.x());
  ASSERT_EQ(map->getInflateOccupancy(snapped, yaw), 0);
  // The recorded endpoint admits the chord heading, but none of the search directions.
  for (int dx = -1; dx <= 1; ++dx)
    for (int dy = -1; dy <= 1; ++dy)
      if (dx != 0 || dy != 0)
        ASSERT_EQ(map->getInflateOccupancy(snapped, std::atan2(double(dy), double(dx))), 1);
  AStar search;
  search.initGridMap(map, {80, 80, 6});
  ASSERT_EQ(search.search(.05, start, end), AStarResult::Success);
  const auto guide = search.path();
  ASSERT_GE(guide.size(), 2U);
  EXPECT_GT((guide.back() - snapped).norm(), .049);
  for (std::size_t i = 1; i < guide.size(); ++i) {
    const auto direction = guide[i] - guide[i - 1];
    EXPECT_EQ(map->getInflateOccupancy(guide[i], std::atan2(direction.y(), direction.x())), 0);
  }
}

TEST(ScanDynAStar, SearchReuseDoesNotHideAnAdmissibleDetour) {
  using namespace nav_kernel::local::scan;
  using namespace upstream;
  lingtu::nav::tests::CollisionBitmap bitmap({.8, 3., .45}, {3.3, 5.5, .5}, .05);
  // Recorded inflated post slice: 5 cm cells at Z = 0.475 m.
  const std::uint64_t rows[] = {
      0x0ULL, 0x0ULL, 0x0ULL, 0x0ULL, 0x0ULL,
      0x0ULL, 0x0ULL, 0x0ULL, 0x0ULL, 0x0ULL,
      0x0ULL, 0x0ULL, 0x0ULL, 0x3f80000ULL, 0x3fffffffe0000ULL,
      0x3ffffffff0000ULL, 0x3ffffffff8000ULL, 0x3ffffffff8000ULL, 0x3ffffffffc000ULL, 0x3ffffffffc000ULL,
      0x3ffffffffc000ULL, 0x3ffffffffc000ULL, 0x3ffffffffc000ULL, 0x3ffffffffc000ULL, 0x3ffffffffc000ULL,
      0x3ffffffffc000ULL, 0x3ffffffffc000ULL, 0x3ffffffff8000ULL, 0x3ffffffff8000ULL, 0x3ffffffff0000ULL,
      0x3fffffffc0000ULL, 0x3ffffc0000000ULL, 0x3ffffc0000000ULL, 0x3ffffc0000000ULL, 0x3ffffe0000000ULL,
      0x3ffffe0000000ULL, 0x3ffffe0000000ULL, 0x3ffffe0000000ULL, 0x3ffffe0000000ULL, 0x3ffffe0000000ULL,
      0x3ffffe0000000ULL, 0x3ffffc0000000ULL, 0x3ffffc0000000ULL, 0x3ffffc0000000ULL, 0x3ffffc0000000ULL,
      0x3ffffc0000000ULL, 0x3ffffc0000000ULL, 0x3ffffc0000000ULL, 0x3ffffc0000000ULL, 0x3ffffc0000000ULL};
  for (int y = 0; y < 50; ++y) {
    for (int x = 0; x < 50; ++x) {
      if (rows[y] & (1ULL << x))
        bitmap.occupy({.8 + (x+.5)*.05, 3. + (y+.5)*.05, .475});
    }
  }
  LocalPlannerParams params;
  params.scan.voxelResolution = .05;
  params.scan.cylinderOffset = .25;
  LocalPlanRequest request;
  request.environment.collision = bitmap.view();
  Grid grid(params, request);
  auto adapter = std::make_shared<GridMap>(grid);
  AStar reused;
  reused.initGridMap(adapter, {80, 80, 20});
  const Eigen::Vector3d points[] = {
      {1.90642277, 3.49869806, .47970177}, {1.56521229, 3.83470721, .48098684},
      {1.42603009, 4.18632639, .48381457}, {1.67962456, 4.5347187, .48430411},
      {1.8552175, 4.70102441, .48731245}};
  const int segments[][2] = {{0, 1}, {1, 2}, {3, 4}};
  for (const auto &segment : segments) {
    const auto &start = points[segment[0]], &end = points[segment[1]];
    AStar fresh;
    fresh.initGridMap(adapter, {80, 80, 20});
    ASSERT_EQ(fresh.search(.05, start, end), AStarResult::Success);
    ASSERT_EQ(reused.search(.05, start, end), AStarResult::Success);
    const auto expected = fresh.path(), actual = reused.path();
    ASSERT_EQ(actual.size(), expected.size()) << segment[0];
    for (std::size_t i = 0; i < actual.size(); ++i)
      EXPECT_LT((actual[i] - expected[i]).norm(), 1e-10) << segment[0] << ": " << i;
  }
}

TEST(ScanDynAStar, DoesNotPublishPartialProgressPath) {
  RequestFixture fixture({{-1.0, 0.0, 0.5}, {1.0, 0.0, 0.5}});
  for (int x = -5; x <= 5; ++x) {
    for (int y = -50; y <= 50; ++y)
      fixture.bitmap.occupy(
          {0.1 * static_cast<double>(x), 0.1 * static_cast<double>(y), 0.5});
  }
  fixture.refreshCollision(2);
  ASSERT_TRUE(fixture.request.environment.collision.occupied({0.0, 0.1, 0.5}));
  nav_kernel::local::scan::Grid grid(scanParams(), fixture.request);
  ASSERT_TRUE(grid.valid()) << grid.reason();

  auto map = std::make_shared<nav_kernel::local::scan::upstream::GridMap>(grid);
  ASSERT_EQ(map->getInflateOccupancy({0.0, 0.0, 0.5}, 0.0), 1);
  ASSERT_EQ(map->getInflateOccupancy({0.0, 0.1, 0.5}, 0.0), 1);
  ASSERT_EQ(map->getInflateOccupancy({0.0, 1.9, 0.5}, 0.0), 1);
  nav_kernel::local::scan::upstream::AStar search;
  search.initGridMap(map, {40, 40, 20});

  const auto result = search.search(0.1, {-1.0, 0.0, 0.5}, {1.0, 0.0, 0.5});
  const auto blockedPath = search.path();
  EXPECT_EQ(result, nav_kernel::local::scan::upstream::AStarResult::SearchError);
  EXPECT_TRUE(blockedPath.empty());
}

TEST(ScanBackend, EmitsOfficialBsplineAfterFsmTransitions) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());

  LocalPlan plan;
  for (int tick = 0; tick < 8 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS = 1.0 + 0.01 * tick;
    fixture.refreshCollision(1);
    plan = backend.tick(fixture.request);
  }

  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const auto *spline = plan.spline();
  ASSERT_NE(spline, nullptr);
  EXPECT_EQ(spline->order, 3);
  EXPECT_GT(spline->trajectoryId, 0);
  EXPECT_GT(spline->startTimeS, fixture.request.clock.timestampS);
  EXPECT_GE(spline->controls.size(), 4U);
  EXPECT_EQ(spline->knots.size(),
            spline->controls.size() + static_cast<std::size_t>(spline->order) + 1U);
  const auto &preview = plan.previewPath();
  ASSERT_FALSE(preview.empty());
  EXPECT_EQ(preview.data(), plan.previewPath().data());
  EXPECT_NEAR(preview.back().z, 0.5, 1e-6);
}

TEST(ScanBackend, StairBodyHeadingEntranceReportsPlanningCost) {
  for (bool fixedHeading : {false, true}) {
    RequestFixture fixture({{-.774514, -.004625, .452461},
                             {2.692723, -.000676, .719014}}, .05);
    auto params = scanParams();
    params.scan.voxelResolution = .05;
    params.scan.cylinderOffset = .25;
    params.scan.cylinderRadius = .4;
    params.scan.planningHorizon = 5.0;
    fixture.request.robot.pose.yaw = .5;
    fixture.request.robot.kinematics.valid = true;
    fixture.request.maxLinearSpeedMps = .15;
    if (fixedHeading) fixture.request.bodyHeading = 0.0;
    nav_kernel::local::scan::Backend backend(params);
    LocalPlan plan;
    double maxPlanningMs = 0.0, maxGridMs = 0.0;
    for (int tick = 0; tick < 12 && !plan.ready(); ++tick) {
      fixture.request.clock.timestampS = 1.0 + .01 * tick;
      plan = backend.tick(fixture.request);
      maxPlanningMs = std::max(maxPlanningMs, backend.debugSnapshot().planningTimeMs);
      maxGridMs = std::max(maxGridMs, backend.debugSnapshot().gridTimeMs);
    }
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
    std::cout << "[heading-cost] fixed=" << fixedHeading << " yaw=.5 speed=.15"
              << " distance=" << nav_kernel::distance3D(fixture.route.front(), fixture.route.back())
              << " max_planning_ms=" << maxPlanningMs << " max_grid_ms=" << maxGridMs << '\n';
    nav_kernel::local::scan::Grid grid(params, fixture.request);
    const auto& path = plan.previewPath();
    for (std::size_t i = 1; i < path.size(); ++i)
      EXPECT_EQ(grid.segmentInflatedOccupancy(path[i-1], 0.0, path[i], 0.0), 0);
  }
}

TEST(ScanBackend, KeepsCommittedTrajectoryWhileOfficialFsmReplans) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());

  LocalPlan ready;
  for (int tick = 0; tick < 8 && !ready.ready(); ++tick) {
    fixture.request.clock.timestampS = 1.0 + 0.01 * tick;
    ready = backend.tick(fixture.request);
  }
  ASSERT_TRUE(ready.ready());
  const auto firstId = ready.spline()->trajectoryId;

  fixture.request.clock.timestampS += 0.01;
  fixture.refreshCollision(2);
  const LocalPlan retained = backend.tick(fixture.request);

  ASSERT_TRUE(retained.ready());
  EXPECT_GE(retained.spline()->trajectoryId, firstId);
}

TEST(ScanBackend, CollisionTickReplacesOrStopsThePublishedSpline) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan ready;
  for (int tick = 0; tick < 8 && !ready.ready(); ++tick) {
    fixture.request.clock.timestampS = 1.0 + 0.01 * tick;
    ready = backend.tick(fixture.request);
  }
  ASSERT_TRUE(ready.ready());

  fixture.bitmap.occupyInflated({0.5F, 0.0F, 0.5F}, 0.4, 0.2, 0.2);
  fixture.request.clock.timestampS += 0.05;
  fixture.refreshCollision(2);
  const LocalPlan retained = backend.tick(fixture.request);
  ASSERT_TRUE(retained.ready());
  const auto retainedId =
      retained.spline()->trajectoryId;
  const LocalPlan updated = backend.checkCollision(fixture.request);

  if (!updated.ready()) {
    EXPECT_TRUE(updated.status() == nav_kernel::LocalPlanStatus::NearFieldStop ||
                updated.status() == nav_kernel::LocalPlanStatus::Blocked);
    return;
  }
  ASSERT_TRUE(updated.ready());
  const auto updatedId =
      updated.spline()->trajectoryId;
  EXPECT_GE(updatedId, retainedId);
  if (updatedId > retainedId) {
    nav_kernel::local::scan::Grid grid(scanParams(), fixture.request);
    ASSERT_TRUE(grid.valid()) << grid.reason();
    for (const Vec3 &point : updated.previewPath())
      EXPECT_TRUE(grid.obstacleFree(point, 0.0));
  }
}

TEST(ScanBackend, KeepsPublishedSplineUntilNewReferenceIsPlanned) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan ready;
  for (int tick = 0; tick < 8 && !ready.ready(); ++tick) {
    fixture.request.clock.timestampS = 1.0 + 0.01 * tick;
    ready = backend.tick(fixture.request);
  }
  ASSERT_TRUE(ready.ready());
  ASSERT_TRUE(backend.debugSnapshot().localTargetValid);
  EXPECT_GT(backend.debugSnapshot().localTarget.x, 0.0);
  const auto previousId = ready.spline()->trajectoryId;

  fixture.route = {{0.0, 0.0, 0.5}, {-2.0, 0.0, 0.5}};
  fixture.request.objective = RouteTarget{{
      fixture.route.data(), static_cast<int>(fixture.route.size()), 2}};
  fixture.request.clock.timestampS += 0.01;
  const LocalPlan changed = backend.tick(fixture.request);

  ASSERT_TRUE(changed.ready());
  LocalPlan replacement = changed;
  for (int tick = 0; tick < 8 &&
                     replacement.spline()->trajectoryId == previousId;
       ++tick) {
    fixture.request.clock.timestampS += 0.01;
    replacement = backend.tick(fixture.request);
  }
  ASSERT_TRUE(replacement.ready());
  EXPECT_GT(replacement.spline()->trajectoryId, previousId);
  ASSERT_TRUE(backend.debugSnapshot().localTargetValid);
  EXPECT_LT(backend.debugSnapshot().localTarget.x, 0.0);
}

TEST(ScanBackend, AcceptsChangedReferenceShapeWithANewGeneration) {
  RequestFixture fixture(
      {{0.0, 0.0, 0.5}, {1.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan ready;
  for (int tick = 0; tick < 8 && !ready.ready(); ++tick) {
    fixture.request.clock.timestampS = 1.0 + 0.01 * tick;
    ready = backend.tick(fixture.request);
  }
  ASSERT_TRUE(ready.ready());
  const auto previousId = ready.spline()->trajectoryId;

  fixture.route[1] = {1.0, 0.8, 0.5};
  fixture.request.objective = RouteTarget{{
      fixture.route.data(), static_cast<int>(fixture.route.size()), 2}};
  fixture.request.clock.timestampS += 0.01;
  LocalPlan replacement = backend.tick(fixture.request);
  for (int tick = 0; tick < 8 &&
                     replacement.spline()->trajectoryId == previousId;
       ++tick) {
    fixture.request.clock.timestampS += 0.01;
    replacement = backend.tick(fixture.request);
  }

  ASSERT_TRUE(replacement.ready());
  EXPECT_GT(replacement.spline()->trajectoryId, previousId);
}

TEST(ScanBackend, EmergencyStopWaitsForSettledVelocityThenReplans) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  fixture.request.clock.timestampS = 1.0;
  LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());

  // Occupy right ahead to force imminent future-collision NearFieldStop.
  for (double x = -0.25; x < 0.35; x += 0.1)
    for (double y = -0.25; y < 0.35; y += 0.1)
      for (double z = 0.25; z < 0.8; z += 0.1)
        fixture.bitmap.occupy({x, y, z});
  fixture.refreshCollision(2);
  fixture.request.clock.timestampS += 0.01;
  plan = backend.checkCollision(fixture.request);
  ASSERT_EQ(plan.status(), nav_kernel::LocalPlanStatus::NearFieldStop);
  ASSERT_EQ(backend.debugSnapshot().searchReason, "aegis_estop");

  fixture.bitmap.clear();
  fixture.refreshCollision(3);
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = {0.2, 0.0, 0.12};
  fixture.request.clock.timestampS += 0.01;
  EXPECT_EQ(backend.tick(fixture.request).status(), nav_kernel::LocalPlanStatus::NearFieldStop);

  fixture.request.robot.kinematics.linearVelocity = {0.0, 0.0, std::numeric_limits<double>::quiet_NaN()};
  fixture.request.clock.timestampS += 0.01;
  EXPECT_EQ(backend.tick(fixture.request).status(), nav_kernel::LocalPlanStatus::NearFieldStop);

  fixture.request.robot.kinematics.linearVelocity = {0.0, 0.0, 0.12};
  fixture.request.clock.timestampS += 0.01;
  EXPECT_EQ(backend.tick(fixture.request).status(), nav_kernel::LocalPlanStatus::NearFieldStop);

  fixture.request.robot.kinematics.linearVelocity = {0.0, 0.0, 0.0};
  fixture.request.clock.timestampS += 0.01;
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  EXPECT_LE(nav_kernel::distance3D(nav_kernel::SplineView(*plan.spline()).position(0.0),
                                   fixture.request.robot.pose.position), 1e-6);
}

TEST(ScanBackend, CurvedRefTargetUsesOwnTangent) {
  namespace geometry = lingtu::nav::collision;
  RequestFixture fixture({{0, 0, .5}, {0, 1, .5}, {1, 1, .5}});
  auto body = std::make_shared<geometry::Body>();
  body->margin_m = body->horizontal_margin_m = 0;
  geometry::Part part;
  part.link = "long_body";
  part.half_size = {.4, .08, .08};
  body->parts.push_back(part);
  fixture.request.body = body;
  fixture.request.bodyHeading.reset();
  fixture.request.robot.pose.yaw = M_PI / 2;
  fixture.bitmap.occupy({1.25, 1.25, .55});
  fixture.refreshCollision(2);
  auto &collision = fixture.request.environment.collision;
  collision.measuredOccupiedStorage = std::make_shared<const std::vector<std::uint8_t>>(
      collision.inflatedBits, collision.inflatedBits + collision.inflatedBytes);
  const nav_kernel::local::scan::Grid grid(scanParams(), fixture.request);
  ASSERT_TRUE(grid.valid()) << grid.reason();
  ASSERT_EQ(grid.inflatedOccupancy({1, 1, .5}, 0), 0);
  ASSERT_EQ(grid.inflatedOccupancy({1, 1, .5}, M_PI / 4), 1);

  nav_kernel::local::scan::Backend backend(scanParams());
  fixture.request.clock.timestampS = 1.01;
  const LocalPlan plan = backend.tick(fixture.request);
  const auto debug = backend.debugSnapshot();
  ASSERT_TRUE(debug.scanAttempt.attempted);
  EXPECT_NE(plan.status(), nav_kernel::LocalPlanStatus::Blocked);
  ASSERT_TRUE(debug.localTargetValid);
  EXPECT_LT(nav_kernel::distance3D(debug.localTarget, {1, 1, .5}), 1e-3);
}

TEST(ScanBackend, LongStraightRefIgnoresDistantBends) {
  namespace collision_geometry = lingtu::nav::collision;
  RequestFixture fixture({{0, 0, .5}, {8, 0, .5}, {10, 2, .5}, {12, 2, .5}});
  auto body = std::make_shared<collision_geometry::Body>();
  body->margin_m = 0;
  collision_geometry::Part part;
  part.link = "navigation_body";
  part.center.z = .07;
  part.half_size = {.48, .255, .17};
  body->parts.push_back(part);
  fixture.request.body = body;
  fixture.request.bodyHeading = 0;
  auto &collision = fixture.request.environment.collision;
  collision.measuredOccupiedStorage =
      std::make_shared<const std::vector<std::uint8_t>>(collision.inflatedBytes, 0U);
  collision.knownFreeStorage =
      std::make_shared<const std::vector<std::uint8_t>>(collision.inflatedBytes, 255U);
  nav_kernel::local::scan::Backend backend(scanParams());
  fixture.request.clock.timestampS = 1.01;
  const LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const auto debug = backend.debugSnapshot();
  ASSERT_TRUE(debug.localTargetValid);
  EXPECT_GT(debug.localTarget.x, 3.0);
  EXPECT_LT(std::abs(debug.localTarget.y), 0.001);
  const nav_kernel::SplineView spline(*plan.spline());
  for (double time = 0; time < spline.duration(); time += .01) {
    const auto point = spline.position(time);
    EXPECT_LT(std::abs(point.y), .005) << "time=" << time << " x=" << point.x;
    EXPECT_NEAR(point.z, .5, 1e-6);
  }
}

TEST(ScanBackend, SubmillimeterStartConnectorKeepsTheMeasuredDetourForward) {
  const std::vector<Vec3> path{
      {1.5033557708314125, 0.0024403008390908765, 0.4411855611030417},
      {1.5033557708314125, 0.0026039814110845327, 0.4411855611030417},
      {1.6031277179718018, 0.0026039814110845327, 0.44156184792518616},
      {1.7031277418136597, 0.0026039814110845327, 0.44156184792518616},
      {1.8031277656555176, 0.0026039814110845327, 0.44156184792518616},
      {1.9031277894973755, 0.0026039814110845327, 0.44156184792518616},
      {2.0031278133392334, 0.0026039814110845327, 0.44156184792518616},
      {2.1031277179718018, 0.0026039814110845327, 0.44156184792518616},
      {2.203127861022949, -0.09739601612091064, 0.44156184792518616},
      {2.3031277656555176, -0.19739602506160736, 0.44156184792518616},
      {2.403127670288086, -0.2973960041999817, 0.44156184792518616},
      {2.5031278133392334, -0.2973960041999817, 0.44156184792518616},
      {2.6031277179718018, -0.3973960280418396, 0.44156184792518616},
      {2.703127861022949, -0.4973960220813751, 0.44156184792518616},
      {2.8031277656555176, -0.5973960161209106, 0.44156184792518616},
      {2.903127670288086, -0.6973960399627686, 0.44156184792518616},
      {3.0031278133392334, -0.6973960399627686, 0.44156184792518616},
      {3.1031277179718018, -0.6973960399627686, 0.44156184792518616},
      {3.203127861022949, -0.6973960399627686, 0.44156184792518616},
      {3.3031277656555176, -0.6973960399627686, 0.44156184792518616},
      {3.403127670288086, -0.6973960399627686, 0.44156184792518616},
      {3.5031278133392334, -0.6973960399627686, 0.44156184792518616},
      {3.6031277179718018, -0.6973960399627686, 0.44156184792518616},
      {3.703127861022949, -0.5973960161209106, 0.44156184792518616},
      {3.8031277656555176, -0.5973960161209106, 0.44156184792518616},
      {3.903127670288086, -0.4973960220813751, 0.44156184792518616},
      {4.003127574920654, -0.4973960220813751, 0.44156184792518616},
      {4.103127956390381, -0.4973960220813751, 0.44156184792518616},
      {4.122527803141947, -0.4779961579849783, 0.44156184792518616},
      {4.203127861022949, -0.3973960280418396, 0.44156184792518616},
      {4.303127765655518, -0.3973960280418396, 0.44156184792518616},
      {4.403127670288086, -0.2973960041999817, 0.44156184792518616},
      {4.503127574920654, -0.2973960041999817, 0.44156184792518616},
      {4.603127956390381, -0.19739602506160736, 0.44156184792518616},
      {4.703127861022949, -0.19739602506160736, 0.44156184792518616},
      {4.803127765655518, -0.09739601612091064, 0.44156184792518616},
      {4.903127670288086, -0.09739601612091064, 0.44156184792518616},
      {5.003127574920654, 0.0026039814110845327, 0.44156184792518616},
      {5.103127956390381, 0.0026039814110845327, 0.44156184792518616}};
  RequestFixture fixture(path);
  auto params = scanParams();
  params.scan.maxVelocity = 1.0;
  params.scan.maxAcceleration = 2.0;
  params.scan.planningHorizon = 3.5;
  nav_kernel::local::scan::Backend backend(params);
  fixture.request.clock.timestampS = 1.01;
  const LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const auto debug = backend.debugSnapshot();
  ASSERT_TRUE(debug.localTargetValid);
  EXPECT_GT(debug.localTarget.x, path.front().x + 1.0);
  EXPECT_LT(debug.localTarget.y, -0.1);
  double routeDistance = std::numeric_limits<double>::infinity();
  const Eigen::Vector3d target(debug.localTarget.x, debug.localTarget.y, debug.localTarget.z);
  for (std::size_t i = 1; i < path.size(); ++i) {
    const Eigen::Vector3d a(path[i - 1].x, path[i - 1].y, path[i - 1].z);
    const Eigen::Vector3d b(path[i].x, path[i].y, path[i].z);
    const Eigen::Vector3d edge = b - a;
    const double fraction = std::clamp((target - a).dot(edge) / edge.squaredNorm(), 0.0, 1.0);
    routeDistance = std::min(routeDistance, (target - a - fraction * edge).norm());
  }
  EXPECT_LT(routeDistance, 0.05);
}

TEST(ScanBackend, ReferenceFitKeepsBendsAnd3DHeights) {
  const std::vector<Vec3> path{
      {0, 0, .5}, {.2, 0, .5}, {.2, .2, .7}, {.4, .2, .7}, {.4, .4, .9}, {2, .4, .9}};
  RequestFixture fixture(path);
  nav_kernel::local::scan::Backend backend(scanParams());
  fixture.request.clock.timestampS = 1.01;
  const LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const nav_kernel::SplineView spline(*plan.spline());
  EXPECT_NEAR(spline.position(0.0).z, 0.5, 0.02);
  EXPECT_NEAR(spline.position(spline.duration()).z, 0.9, 0.02);
}

TEST(ScanBackend, OccupiedRefTailAllowsClearPrefix) {
  RequestFixture fixture({{0, 0, .5}, {2, 0, .5}});
  for (double x = .25; x < 2.1; x += .1)
    fixture.bitmap.occupy({x, .05, .55});
  fixture.refreshCollision(2);
  const auto params = scanParams();
  const nav_kernel::local::scan::Grid grid(params, fixture.request);
  ASSERT_EQ(grid.inflatedOccupancy({2, 0, .5}, 0), 1);
  ASSERT_EQ(grid.segmentInflatedOccupancy({0, 0, .5}, 0, {.15, 0, .5}, 0), 0);
  nav_kernel::local::scan::Backend backend(params);
  fixture.request.clock.timestampS = 1.01;
  const LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const auto debug = backend.debugSnapshot();
  ASSERT_TRUE(debug.localTargetValid);
  EXPECT_GT(debug.localTarget.x, .001);
  EXPECT_LT(debug.localTarget.x, .2);
  EXPECT_EQ(grid.segmentInflatedOccupancy({0, 0, .5}, 0, debug.localTarget, 0), 0);
  const nav_kernel::SplineView spline(*plan.spline());
  for (double t = 0; t <= spline.duration(); t += .01) {
    EXPECT_EQ(grid.inflatedOccupancy(spline.position(t), 0), 0);
  }
}

TEST(ScanBackend, FutureCollisionKeepsHeadingInQuietTail) {
  namespace geometry = lingtu::nav::collision;
  RequestFixture fixture({{0, -4, .5}, {0, 2.01, .5}});
  auto body = std::make_shared<geometry::Body>();
  body->margin_m = body->horizontal_margin_m = 0;
  geometry::Part part;
  part.link = "long_body";
  part.half_size = {.2, .04, .04};
  body->parts.push_back(part);
  fixture.request.body = body;
  fixture.request.robot.pose = {{0, -4, .5}, M_PI / 2};
  fixture.bitmap.occupy({.125, 2.025, .55});
  const auto refresh = [&](std::uint64_t gen) {
    fixture.refreshCollision(gen);
    auto &collision = fixture.request.environment.collision;
    collision.measuredOccupiedStorage = std::make_shared<const std::vector<std::uint8_t>>(
        collision.inflatedBits, collision.inflatedBits + collision.inflatedBytes);
  };
  refresh(2);
  const nav_kernel::local::scan::Grid grid(scanParams(), fixture.request);
  ASSERT_EQ(grid.inflatedOccupancy({0, 2.01, .5}, M_PI / 2), 0);
  ASSERT_EQ(grid.inflatedOccupancy({0, 2.01, .5}, 0), 1);

  nav_kernel::local::scan::Backend backend(scanParams());
  fixture.request.clock.timestampS = 1.01;
  LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const nav_kernel::SplineView spline(*plan.spline());
  fixture.request.clock.timestampS = plan.spline()->startTimeS + 0.2 * spline.duration();
  fixture.request.robot.pose.position = spline.position(0.2 * spline.duration());
  plan = backend.checkCollision(fixture.request);
  EXPECT_TRUE(plan.ready());

  const Vec3 ahead = spline.position(std::min(spline.duration(), 0.2 * spline.duration() + 0.2));
  for (double dx = -0.3; dx <= 0.3; dx += 0.1)
    for (double dy = -0.3; dy <= 0.3; dy += 0.1)
      fixture.bitmap.occupy({ahead.x + dx, ahead.y + dy, .55});
  refresh(3);
  plan = backend.checkCollision(fixture.request);
  EXPECT_EQ(plan.status(), nav_kernel::LocalPlanStatus::NearFieldStop);
  EXPECT_EQ(backend.debugSnapshot().searchReason, "aegis_estop");
}

TEST(ScanBackend, ReferenceReplanUsesMeasuredState) {
  for (const double observed_x : {0.0, 0.1}) {
    SCOPED_TRACE(observed_x);
    RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
    nav_kernel::local::scan::Backend backend(scanParams());
    fixture.request.clock.timestampS = 1.01;
    LocalPlan plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready());
    const auto previous = *plan.spline();
    const nav_kernel::SplineView previousView(previous);
    fixture.request.robot.pose.position = {observed_x, 0.0, 0.5};
    fixture.request.robot.kinematics.valid = true;
    fixture.request.robot.kinematics.linearVelocity = {0.05, 0.0, 0.0};
    for (double time = 0.0; time < previousView.duration(); time += .01) {
      fixture.request.clock.timestampS = previous.startTimeS + time;
      if (nav_kernel::distance3D(previousView.position(time),
                                 fixture.request.robot.pose.position) > .3)
        break;
    }
    plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
    ASSERT_GT(plan.spline()->trajectoryId, previous.trajectoryId);
    const nav_kernel::SplineView next(*plan.spline());
    EXPECT_LE(nav_kernel::distance3D(next.position(0.0),
                                     fixture.request.robot.pose.position), 1e-3);
    EXPECT_LE(nav_kernel::distance3D(next.velocity(0.0),
                                     fixture.request.robot.kinematics.linearVelocity), 1e-3);
  }
}

TEST(ScanBackend, HeldIntentReplanUsesMeasuredOnLag) {
  for (const double observed_x : {0.0, 0.1}) {
    SCOPED_TRACE(observed_x);
    RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
    fixture.request.objective = nav_kernel::MotionIntentTarget{
        {0.0, 1.0, 2.0, 90.0}, {fixture.route.data(), 2, 1}};
    nav_kernel::local::scan::Backend backend(scanParams());
    fixture.request.clock.timestampS = 1.01;
    LocalPlan plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready());
    const auto previous = *plan.spline();
    const nav_kernel::SplineView previousView(previous);
    fixture.request.robot.pose.position = {observed_x, 0.0, 0.5};
    fixture.request.robot.kinematics.valid = true;
    fixture.request.robot.kinematics.linearVelocity = {0.05, 0.0, 0.0};
    for (double time = 0.0; time < previousView.duration(); time += .01) {
      fixture.request.clock.timestampS = previous.startTimeS + time;
      if (nav_kernel::distance3D(previousView.position(time),
                                 fixture.request.robot.pose.position) > .3)
        break;
    }
    plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
    ASSERT_GT(plan.spline()->trajectoryId, previous.trajectoryId);
    const nav_kernel::SplineView next(*plan.spline());
    EXPECT_LE(nav_kernel::distance3D(next.position(0.0),
                                     fixture.request.robot.pose.position), 1e-3);
    EXPECT_LE(nav_kernel::distance3D(next.velocity(0.0),
                                     fixture.request.robot.kinematics.linearVelocity), 1e-3);
  }
}

TEST(ScanController, ForwardClockGapsAdvanceExecutionTime) {
  using namespace nav_kernel::local::scan::upstream;
  ScanAttemptFixture fixture;
  ASSERT_TRUE(fixture.replan());
  const auto &spline = fixture.manager.local_data_.position_traj_;
  const BsplineTrajectory trajectory{spline.getControlPoint(), spline.getKnot(), 3, 1, 10.0};
  for (const double gap : {0.3, 0.5}) {
    SCOPED_TRACE(gap);
    ClosedLoopController controller;
    ASSERT_TRUE(controller.setTrajectory(trajectory, 10.0));
    ClosedLoopControllerState state;
    state.position = spline.evaluateDeBoorT(0.0);
    state.nowS = 10.05;
    state.desiredHeading = 0.0;
    const auto moving = controller.step(state, ClosedLoopControllerParams{});
    state.nowS += gap;
    const auto delayed = controller.step(state, ClosedLoopControllerParams{});

    EXPECT_TRUE(controller.hasTrajectory());
    EXPECT_EQ(controller.trajectoryId(), trajectory.trajectoryId);
    EXPECT_FALSE(delayed.executionFrozen);
    EXPECT_NEAR(delayed.executionTimeS - moving.executionTimeS, gap, 1e-12);
    EXPECT_GT(delayed.command.vx, 0.0);
  }
}

TEST(ScanBackend, ExplicitFreezeKeepsProgressAcrossGaps) {
  for (const double gap : {0.1, 0.3, 0.5}) {
    SCOPED_TRACE(gap);
    RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
    fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
    nav_kernel::local::scan::Backend backend(scanParams());
    fixture.request.clock.timestampS = 10.0;
    LocalPlan plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready());
    const auto first = *plan.spline();
    fixture.request.clock.executionFrozen = true;
    fixture.request.clock.timestampS += gap;
    plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready());
    EXPECT_EQ(plan.spline()->trajectoryId, first.trajectoryId);
    EXPECT_EQ(backend.debugSnapshot().searchReason, "scan_execute_trajectory");
  }
}

TEST(ScanBackend, LowerLimitKeepsFeasibleSplineUnchanged) {
  RequestFixture fixture({{0, 0, .5}, {.2, 0, .5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += .01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const SplineTarget original = *plan.spline();
  double bound = 0;
  for (std::size_t i = 0; i + 1 < original.controls.size(); ++i) {
    const auto& from = original.controls[i];
    const auto& to = original.controls[i + 1];
    bound = std::max(bound, original.order * nav_kernel::distance3D(from, to) /
        (original.knots[i + original.order + 1] - original.knots[i + 1]));
  }
  ASSERT_LT(bound, original.maxLinearSpeedMps);
  fixture.request.maxLinearSpeedMps = .5*(bound + original.maxLinearSpeedMps);
  const nav_kernel::SplineView view(original);
  const double elapsed = .25*view.duration();
  fixture.request.clock.timestampS = original.startTimeS + elapsed;
  fixture.request.robot.pose.position = view.position(elapsed);
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = view.velocity(elapsed);
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  const auto& retained = *plan.spline();
  EXPECT_EQ(retained.trajectoryId, original.trajectoryId);
  EXPECT_EQ(retained.knots, original.knots);
  EXPECT_DOUBLE_EQ(retained.startTimeS, original.startTimeS);
  EXPECT_DOUBLE_EQ(retained.maxLinearSpeedMps, original.maxLinearSpeedMps);
  fixture.request.robot.kinematics.linearVelocity = {.99*fixture.request.maxLinearSpeedMps, 0, .3};
  fixture.request.clock.timestampS += .01;
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << "Vertical balancing motion invalidated a planar speed limit";
  EXPECT_EQ(plan.spline()->trajectoryId, original.trajectoryId);
  fixture.request.robot.kinematics.linearVelocity = {fixture.request.maxLinearSpeedMps + .1, 0, 0};
  fixture.request.clock.timestampS += .01;
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  EXPECT_GT(plan.spline()->speedTransitionEndS, 0.0);
}

TEST(ScanSpeedTransition, CubicBridgeKeepsBoundaryAccAndJerk) {
  ScanAttemptFixture fixture;
  fixture.manager.pp_.max_vel_ = .2;
  const Eigen::Vector3d position{0,0,.5}, velocity{.6,.2,.02}, acceleration{.1,.05,0};
  double transition = 0;
  ASSERT_TRUE(fixture.manager.decelerate(position,velocity,acceleration,.2,1,transition));
  const auto &curve = fixture.manager.local_data_.position_traj_;
  const auto derivative = curve.getDerivative();
  const auto second = derivative.getDerivative();
  const auto third = second.getDerivative();
  EXPECT_LE((curve.evaluateDeBoorT(0)-position).norm(),1e-12);
  EXPECT_LE((derivative.evaluateDeBoorT(0)-velocity).norm(),1e-12);
  EXPECT_LE((second.evaluateDeBoorT(0)-acceleration).norm(),1e-12);
  EXPECT_NEAR(derivative.evaluateDeBoorT(transition).head<2>().norm(),.2,1e-12);
  EXPECT_NEAR(derivative.evaluateDeBoorT(transition).z(),0,1e-12);
  EXPECT_LE(second.evaluateDeBoorT(transition).norm(),1e-12);
  EXPECT_GT(curve.getTimeSum(),transition);
  for (double time=0; time<curve.getTimeSum(); time+=.005) {
    EXPECT_LE(second.evaluateDeBoorT(time).norm(),fixture.manager.pp_.max_acc_+1e-10);
    EXPECT_LE(third.evaluateDeBoorT(time).norm(),fixture.manager.pp_.max_jerk_+1e-10);
    if (time>=transition)
      EXPECT_LE(derivative.evaluateDeBoorT(time).head<2>().norm(),.2+1e-10);
  }
}

TEST(ScanSpeedTransition, RejectedBridgeKeepsExecutingTraj) {
  ScanAttemptFixture fixture;
  fixture.manager.pp_.max_vel_ = .2;
  fixture.manager.local_data_.traj_id_=17;
  fixture.request.bitmap.occupy({.55,.05,.55});
  double transition=0;
  EXPECT_FALSE(fixture.manager.decelerate({0,0,.5},{.6,0,0},
      Eigen::Vector3d::Zero(),.2,1,transition));
  EXPECT_EQ(fixture.manager.local_data_.traj_id_,17);
  EXPECT_EQ(transition,0);
}

TEST(ScanSpeedTransition, FixedHeadingTransitionMeetsLateralLimit) {
  ScanAttemptFixture fixture;
  fixture.manager.pp_.max_vel_=.4;
  fixture.manager.pp_.max_body_vx_=.6;
  fixture.manager.pp_.max_body_vy_=.25;
  fixture.manager.pp_.body_yaw_=0;
  double transition=0;
  ASSERT_TRUE(fixture.manager.decelerate({0,0,.5},{0,.5,0},
      Eigen::Vector3d::Zero(),.2,1,transition));
  const auto derivative=fixture.manager.local_data_.velocity_traj_;
  const Eigen::Vector3d finalVelocity=derivative.evaluateDeBoorT(transition);
  EXPECT_NEAR(finalVelocity.x(),0,1e-12);
  EXPECT_NEAR(finalVelocity.y(),.25,1e-12);
  EXPECT_LE(fixture.manager.pp_.speedRatio(finalVelocity),1+1e-10);
}

TEST(ScanSpeedTransition, ForecastRemainsAvailableToFinalMotionChecks) {
  for (bool crossesAtArrival : {false,true}) {
    SCOPED_TRACE(crossesAtArrival);
    ScanAttemptFixture fixture;
    fixture.manager.pp_.max_vel_=.2;
    double transition=0;
    ASSERT_TRUE(fixture.manager.decelerate({0,0,.5},{.6,0,0},
        Eigen::Vector3d::Zero(),.2,1,transition));
    const auto clearCurve=fixture.manager.local_data_.position_traj_;
    const nav_kernel::PredictedObstacle crossing = crossesAtArrival
        ? nav_kernel::PredictedObstacle{{.65,-1.7,.5},{.65,.3,.5},.05,.1,1}
        : nav_kernel::PredictedObstacle{{.65,-.2,.5},{.65,3.8,.5},.05,.1,1};
    fixture.request.request.environment.predictions={&crossing,1,3,1,2};
    const nav_kernel::local::scan::Grid grid(scanParams(),fixture.request.request);
    fixture.manager.grid_map_->setGrid(&grid);
    // Both people cross the same x=.65 line. The first is already clear
    // before arrival; the second meets the decelerating robot at t=1.7 s.
    const Eigen::Vector3d meetingPoint=clearCurve.evaluateDeBoorT(1.7);
    const Eigen::Vector3d meetingDerivative=clearCurve.getDerivative().evaluateDeBoorT(1.7);
    const Vec3 meeting{meetingPoint.x(),meetingPoint.y(),meetingPoint.z()};
    const Vec3 meetingVelocity{meetingDerivative.x(),meetingDerivative.y(),meetingDerivative.z()};
    EXPECT_EQ(grid.trajectoryOccupancy(meeting,meetingVelocity,meeting,meetingVelocity,
                                      1.7,1.7),crossesAtArrival ? 1 : 0);
    const bool accepted=fixture.manager.decelerate({0,0,.5},{.6,0,0},
        Eigen::Vector3d::Zero(),.2,1,transition);
    EXPECT_TRUE(accepted);
  }
}

TEST(ScanBackend, MovingSpeedReductionBridgesContinuously) {
  RequestFixture fixture({{0,0,.5},{4,0,.5}});
  fixture.request.clock.mode=nav_kernel::PlanClockMode::External;
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for(int tick=0;tick<20 && !plan.ready();++tick) {
    fixture.request.clock.timestampS+=.01;
    plan=backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  std::int64_t previousId=plan.spline()->trajectoryId;
  fixture.request.robot.kinematics.valid=true;
  fixture.request.robot.kinematics.linearVelocity={.6,0,.3};
  for (double cap : {.3,.2,.15}) {
    SCOPED_TRACE(cap);
    const Vec3 expectedPosition=fixture.request.robot.pose.position;
    const Vec3 expectedVelocity=fixture.request.robot.kinematics.linearVelocity;
    fixture.request.maxLinearSpeedMps=cap;
    plan=backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready())<<backend.debugSnapshot().searchReason;
    const SplineTarget target=*plan.spline();
    ASSERT_GT(target.speedTransitionEndS,0);
    ASSERT_GT(target.trajectoryId,previousId);
    EXPECT_DOUBLE_EQ(target.maxLinearSpeedMps,cap);
    const nav_kernel::SplineView curve(target);
    EXPECT_NEAR(curve.position(0).x,expectedPosition.x,1e-10);
    EXPECT_NEAR(curve.position(0).y,expectedPosition.y,1e-10);
    EXPECT_NEAR(curve.velocity(0).x,expectedVelocity.x,1e-10);
    EXPECT_NEAR(curve.velocity(0).y,expectedVelocity.y,1e-10);
    EXPECT_NEAR(curve.velocity(0).z,0,1e-10)<<"Base heave must not launch a vertical bridge";
    EXPECT_NEAR(std::hypot(curve.velocity(target.speedTransitionEndS).x,
                          curve.velocity(target.speedTransitionEndS).y),cap,1e-10);
    const double elapsed=.1*target.speedTransitionEndS;
    fixture.request.robot.pose.position=curve.position(elapsed);
    fixture.request.robot.kinematics.linearVelocity=curve.velocity(elapsed);
    fixture.request.clock.timestampS=target.startTimeS+elapsed;
    previousId=target.trajectoryId;
  }
}

TEST(ScanBackend, BlockedSpeedBridgeStopsSafely) {
  RequestFixture fixture({{0,0,.5},{4,0,.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for(int tick=0;tick<20 && !plan.ready();++tick) {
    fixture.request.clock.timestampS+=.01;
    plan=backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const auto oldId = plan.spline()->trajectoryId;
  fixture.request.robot.kinematics.valid=true;
  fixture.request.robot.kinematics.linearVelocity={.6,0,0};
  fixture.request.maxLinearSpeedMps=.2;
  fixture.bitmap.occupy({.55,.05,.55});
  fixture.refreshCollision(2);
  plan=backend.tick(fixture.request);
  EXPECT_EQ(plan.status(),nav_kernel::LocalPlanStatus::NearFieldStop);
  EXPECT_EQ(backend.debugSnapshot().searchReason,"aegis_speed_blocked");
  const auto replacement = backend.tick(fixture.request);
  if (replacement.ready()) {
    const auto target = *replacement.spline();
    EXPECT_GT(target.trajectoryId, oldId);
    const nav_kernel::SplineView curve(target);
    const nav_kernel::local::scan::Grid grid(scanParams(), fixture.request);
    EXPECT_LT(nav_kernel::distance3D(curve.position(0), fixture.request.robot.pose.position), .01);
    EXPECT_LT(nav_kernel::distance3D(curve.velocity(curve.duration()), {}), .01);
    for (double t = 0; t < curve.duration(); t += .005) {
      const auto position = curve.position(t), next = curve.position(t + .005);
      EXPECT_EQ(grid.cylinderOccupancy(position,
          std::atan2(next.y-position.y, next.x-position.x)), 0);
      EXPECT_LE(nav_kernel::distance3D(curve.velocity(t), {}), .601);
    }
  }
}

TEST(ScanBackend, LowerCapKeepsLegalSpeedDuringReplan) {
  RequestFixture fixture({{0,0,.5},{3,0,.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for(int tick=0;tick<20 && !plan.ready();++tick) {
    fixture.request.clock.timestampS+=.01;
    plan=backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const auto previousId=plan.spline()->trajectoryId;
  fixture.request.robot.kinematics.valid=true;
  fixture.request.robot.kinematics.linearVelocity={.1,0,0};
  fixture.request.maxLinearSpeedMps=.2;
  plan=backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready())<<backend.debugSnapshot().searchReason;
  const SplineTarget target=*plan.spline();
  ASSERT_GT(target.trajectoryId,previousId);
  EXPECT_GT(target.speedTransitionEndS,0);
  const nav_kernel::SplineView curve(target);
  EXPECT_NEAR(curve.position(0).x,fixture.request.robot.pose.position.x,1e-10);
  EXPECT_NEAR(curve.velocity(0).x,.1,1e-10);
  EXPECT_NEAR(curve.velocity(target.speedTransitionEndS).x,.1,1e-10);
  EXPECT_GT(curve.velocity(curve.duration()).x,0);
}

TEST(ScanSpeedTransition, ReplacementStartsAfterDecelContinuously) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  nav_kernel::local::scan::Backend backend(scanParams());
  fixture.request.clock.timestampS = 1.01;
  LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());

  fixture.request.maxLinearSpeedMps = 0.2;
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = {0.5, 0.0, 0.0};
  fixture.request.clock.timestampS += 0.01;
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  ASSERT_EQ(backend.debugSnapshot().searchReason, "scan_speed_transition");
  const SplineTarget bridge = *plan.spline();
  ASSERT_GT(bridge.speedTransitionEndS, 0.0);
  const nav_kernel::SplineView bridgeView(bridge);

  fixture.request.clock.timestampS = bridge.startTimeS + 0.5 * bridge.speedTransitionEndS;
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  EXPECT_EQ(plan.spline()->trajectoryId, bridge.trajectoryId);

  fixture.request.clock.timestampS = bridge.startTimeS + bridge.speedTransitionEndS;
  fixture.request.robot.pose.position = bridgeView.position(bridge.speedTransitionEndS);
  fixture.request.robot.kinematics.linearVelocity = bridgeView.velocity(bridge.speedTransitionEndS);
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  EXPECT_GT(plan.spline()->trajectoryId, bridge.trajectoryId);
  const nav_kernel::SplineView replacement(*plan.spline());
  EXPECT_LE(nav_kernel::distance3D(replacement.position(0.0),
                                   bridgeView.position(bridge.speedTransitionEndS)), 1e-6);
  EXPECT_LE(nav_kernel::distance3D(replacement.velocity(0.0),
                                   bridgeView.velocity(bridge.speedTransitionEndS)), 1e-6);
  EXPECT_LE(std::hypot(replacement.velocity(0.0).x, replacement.velocity(0.0).y), 0.2 + 1e-6);
}

TEST(ScanSpeedTransition, RejectedBridgeStopsNotFasterSpline) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  fixture.request.clock.timestampS = 1.01;
  LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());

  fixture.request.maxLinearSpeedMps = 0.1;
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = {0.5, 0.0, 0.0};
  fixture.bitmap.occupy({.55, .05, .55});
  fixture.refreshCollision(2);
  fixture.request.clock.timestampS += 0.01;
  plan = backend.tick(fixture.request);
  EXPECT_EQ(plan.status(), nav_kernel::LocalPlanStatus::NearFieldStop);
  EXPECT_EQ(backend.debugSnapshot().searchReason, "aegis_speed_blocked");
}

TEST(ScanBackend, StationarySpeedDropKeepsMonotonicIds) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const SplineTarget original = *plan.spline();
  EXPECT_DOUBLE_EQ(original.maxLinearSpeedMps, scanParams().scan.maxVelocity);

  fixture.request.maxLinearSpeedMps = 0.2;
  fixture.request.clock.timestampS += 0.01;
  plan = backend.tick(fixture.request);
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const SplineTarget slower = *plan.spline();
  EXPECT_GT(slower.trajectoryId, original.trajectoryId);
  EXPECT_DOUBLE_EQ(slower.maxLinearSpeedMps, 0.2);
  EXPECT_GT(nav_kernel::SplineView(slower).duration(),
            nav_kernel::SplineView(original).duration());
}

TEST(ScanBackend, ContinuousSpeedUpdatesDoNotStarveFsmTimers) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  std::int64_t lastId = 0;
  int publications = 0;
  for (int tick = 0; tick < 16; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    fixture.request.maxLinearSpeedMps = 0.2 + tick * 0.01;
    const LocalPlan plan = backend.tick(fixture.request);
    if (!plan.ready()) continue;
    const auto &spline = *plan.spline();
    if (spline.trajectoryId == lastId) continue;
    EXPECT_GT(spline.trajectoryId, lastId);
    EXPECT_DOUBLE_EQ(spline.maxLinearSpeedMps, fixture.request.maxLinearSpeedMps);
    lastId = spline.trajectoryId;
    ++publications;
  }
  EXPECT_GE(publications, 3);
}

TEST(ScanBackend, SpeedIncreaseKeepsCurrentUntilReady) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  fixture.request.maxLinearSpeedMps = 0.2;
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const auto oldId = plan.spline()->trajectoryId;
  fixture.request.maxLinearSpeedMps = 0.5;
  fixture.request.clock.timestampS += 0.01;
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  for (int tick = 0; tick < 20 &&
                     plan.spline()->trajectoryId == oldId; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready());
  }
  EXPECT_GT(plan.spline()->trajectoryId, oldId);
  EXPECT_DOUBLE_EQ(plan.spline()->maxLinearSpeedMps, 0.5);
}

TEST(ScanBackend, SpeedDropUsesStoppedOdomNotOldVel) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const SplineTarget original = *plan.spline();
  const nav_kernel::SplineView originalView(original);
  const double movingTime = 0.4 * originalView.duration();
  const Vec3 oldVelocity = originalView.velocity(movingTime);
  ASSERT_GT(std::hypot(oldVelocity.x, oldVelocity.y), 0.2);
  fixture.request.robot.pose.position = originalView.position(movingTime);
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = {};
  fixture.request.maxLinearSpeedMps = 0.1;
  fixture.request.clock.executionFrozen = true;
  fixture.request.clock.timestampS = original.startTimeS + movingTime;

  // The collision timer may receive the lower limit before the FSM timer.
  plan = backend.checkCollision(fixture.request);
  EXPECT_EQ(plan.status(), nav_kernel::LocalPlanStatus::Pending);
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const auto &slower = *plan.spline();
  ASSERT_GT(slower.trajectoryId, original.trajectoryId);
  EXPECT_DOUBLE_EQ(slower.maxLinearSpeedMps, 0.1);
  const nav_kernel::SplineView slowerView(slower);
  const Vec3 start = slowerView.position(0.0);
  const Vec3 velocity = slowerView.velocity(0.0);
  EXPECT_NEAR(start.x, fixture.request.robot.pose.position.x, 0.02);
  EXPECT_NEAR(start.y, fixture.request.robot.pose.position.y, 0.02);
  EXPECT_NEAR(velocity.x, 0.0, 0.01);
  EXPECT_NEAR(velocity.y, 0.0, 0.01);
}

TEST(ScanBackend, RepeatedSpeedDropsKeepPendingGen) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  std::int64_t lastId = plan.spline()->trajectoryId;
  int publications = 0;
  for (int tick = 0; tick < 16; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    fixture.request.maxLinearSpeedMps = 0.6 - tick * 0.01;
    plan = backend.tick(fixture.request);
    if (!plan.ready()) continue;
    const auto &spline = *plan.spline();
    if (spline.trajectoryId == lastId) continue;
    EXPECT_GT(spline.trajectoryId, lastId);
    EXPECT_DOUBLE_EQ(spline.maxLinearSpeedMps, fixture.request.maxLinearSpeedMps);
    lastId = spline.trajectoryId;
    ++publications;
  }
  EXPECT_GE(publications, 3);
}

TEST(ScanBackend, RestoringSpeedCannotReviveInvalidatedTrajectory) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  fixture.request.maxLinearSpeedMps = 0.5;
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const auto oldId = plan.spline()->trajectoryId;

  fixture.request.maxLinearSpeedMps = 0.1;
  fixture.request.clock.timestampS += 0.01;
  plan = backend.tick(fixture.request);
  if (plan.ready()) {
    EXPECT_GT(plan.spline()->trajectoryId, oldId);
    EXPECT_DOUBLE_EQ(plan.spline()->maxLinearSpeedMps, 0.1);
  }
  fixture.request.maxLinearSpeedMps = 0.5;
  fixture.request.clock.timestampS += 0.01;
  const LocalPlan collisionCheck = backend.checkCollision(fixture.request);
  if (collisionCheck.ready()) {
    EXPECT_GT(collisionCheck.spline()->trajectoryId, oldId);
  }
  for (int tick = 0; tick < 20; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
    if (plan.ready() && plan.spline()->maxLinearSpeedMps == 0.5) break;
  }
  ASSERT_TRUE(plan.ready());
  EXPECT_GT(plan.spline()->trajectoryId, oldId);
  EXPECT_DOUBLE_EQ(plan.spline()->maxLinearSpeedMps, 0.5);
}

TEST(ScanBackend, BlockedRefOnSpeedDropNoOldRevive) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  for (int x = -1; x <= 21; ++x)
    fixture.bitmap.occupyInflated({x * 0.1F, 0.0F, 0.5F}, 0.15, 0.1, 0.1);
  fixture.refreshCollision(2);
  fixture.request.maxLinearSpeedMps = 0.1;
  fixture.request.clock.timestampS += 0.01;
  plan = backend.tick(fixture.request);
  EXPECT_FALSE(plan.ready());
  fixture.request.maxLinearSpeedMps = 0.5;
  for (int tick = 0; tick < 10; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
    EXPECT_FALSE(plan.ready());
  }
  EXPECT_EQ(plan.status(), nav_kernel::LocalPlanStatus::Blocked);
}

TEST(ScanBackend, PreservesRequestedSpeedBelowConfigurationFloor) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {1.0, 0.0, 0.5}});
  fixture.request.maxLinearSpeedMps = 0.03;
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  EXPECT_DOUBLE_EQ(plan.spline()->maxLinearSpeedMps, 0.03);
}

TEST(ScanBackend, FinishedShortHorizonContinuesWithoutAnotherGoal) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {3.0, 0.0, 0.5}});
  auto params = scanParams();
  params.scan.planningHorizon = 0.5;
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const auto first = *plan.spline();
  const nav_kernel::SplineView firstView(first);
  const auto endpoint = firstView.position(firstView.duration());
  ASSERT_LT(endpoint.x, 1.0);
  fixture.request.robot.pose.position = endpoint;
  fixture.request.clock.timestampS = first.startTimeS + firstView.duration() + 0.03;
  for (int tick = 0; tick < 20; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
    if (plan.ready() && plan.spline()->trajectoryId > first.trajectoryId)
      break;
  }
  ASSERT_TRUE(plan.ready());
  const auto next = *plan.spline();
  EXPECT_GT(next.trajectoryId, first.trajectoryId);
  const nav_kernel::SplineView nextView(next);
  EXPECT_GT(nextView.position(nextView.duration()).x, endpoint.x + 0.1);
}

TEST(ScanBackend, ZeroMotionIntentCannotRepublishThePreviousSpline) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {3.0, 0.0, 0.5}});
  fixture.request.objective = nav_kernel::MotionIntentTarget{
      {0.0, 0.5, 3.0, 90.0}, {fixture.route.data(), 2, 1}};
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  std::get<nav_kernel::MotionIntentTarget>(fixture.request.objective)
      .intent.speedNormalized = 0.0;
  for (int tick = 0; tick < 20; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
    EXPECT_FALSE(plan.ready());
    EXPECT_EQ(plan.status(), nav_kernel::LocalPlanStatus::NoPath);
    EXPECT_EQ(backend.debugSnapshot().searchReason, "intent_idle");
  }
}

TEST(ScanBackend, HeldMotionIntentReplansBeforeShortSegmentStops) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {3.0, 0.0, 0.5}});
  // Keep planning completion at the input time to compare exact boundaries.
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  fixture.request.objective = nav_kernel::MotionIntentTarget{
      {0.0, 0.5, 3.0, 90.0}, {fixture.route.data(), 2, 1}};
  fixture.request.maxLinearSpeedMps = 0.5;
  auto params = scanParams();
  params.scan.planningHorizon = 0.5;
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const auto first = *plan.spline();
  const nav_kernel::SplineView firstView(first);
  const auto start = firstView.position(0.0);
  const auto endpoint = firstView.position(firstView.duration());
  const double segmentLength = nav_kernel::distance3D(start, endpoint);
  ASSERT_LT(segmentLength, params.scan.replanDistance);

  double continuationTime = 0.0;
  const double continuationDistance =
      std::min(params.scan.replanDistance,
               std::max(params.scan.noReplanDistance, 0.5 * segmentLength));
  for (int sample = 1; sample < 1000; ++sample) {
    const double time = firstView.duration() * sample / 1000.0;
    if (nav_kernel::distance3D(start, firstView.position(time)) >
        continuationDistance + 1e-3) {
      continuationTime = time;
      break;
    }
  }
  ASSERT_GT(continuationTime, 0.0);
  ASSERT_LT(continuationTime, firstView.duration() - 0.02);
  fixture.request.robot.pose.position = firstView.position(continuationTime);
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = firstView.velocity(continuationTime);
  fixture.request.clock.timestampS = first.startTimeS + continuationTime;

  LocalPlan replacement;
  for (int tick = 0; tick < 20; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    replacement = backend.tick(fixture.request);
    if (replacement.ready() &&
        replacement.spline()->trajectoryId > first.trajectoryId)
      break;
  }
  ASSERT_TRUE(replacement.ready()) << backend.debugSnapshot().searchReason;
  const auto continued = *replacement.spline();
  ASSERT_GT(continued.trajectoryId, first.trajectoryId);
  ASSERT_LT(continued.startTimeS, first.startTimeS + firstView.duration());

  const nav_kernel::SplineView continuedView(continued);
  // Continue before the horizon ends without substituting the old spline's
  // clock-driven state for the robot's observed position and velocity.
  EXPECT_LT(nav_kernel::distance3D(continuedView.position(0.0),
                                   fixture.request.robot.pose.position), 1e-3);
  EXPECT_LT(nav_kernel::distance3D(continuedView.velocity(0.0),
                                   fixture.request.robot.kinematics.linearVelocity), 1e-3);
  const auto initialVelocity = continuedView.velocity(0.0);
  EXPECT_GT(std::hypot(initialVelocity.x, initialVelocity.y), 0.05);
}

TEST(ScanBackend, HeldIntentKeepsSideUntilArrival) {
  for (const bool obstructTail : {false, true}) {
    SCOPED_TRACE(obstructTail);
    RequestFixture fixture({{0.025, 1.025, 0.525}, {3.525, 1.025, 0.525}}, 0.05);
    const auto setPocket = [&](bool oppositeOpen) {
      fixture.bitmap.clear();
      for (int x = -99; x < 99; ++x) {
        fixture.bitmap.occupy({x * 0.05 + 0.025, 0.675, 0.525});
        if (!oppositeOpen)
          fixture.bitmap.occupy({x * 0.05 + 0.025, 1.075, 0.525});
      }
      for (int y = -99; y < 99; ++y)
        fixture.bitmap.occupy({0.075, y * 0.05 + 0.025, 0.525});
      for (int x = 2; x < 75; ++x)
        fixture.bitmap.occupy({x * 0.05 + 0.025, 1.025, 0.525});
    };
    setPocket(false);
    fixture.refreshCollision(2);
    fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
    fixture.request.objective = nav_kernel::MotionIntentTarget{
        {0.0, 1.0, 3.5, 90.0}, {fixture.route.data(), 2, 1}};
    fixture.request.maxLinearSpeedMps = 0.5;
    auto params = scanParams();
    params.scan.voxelResolution = 0.05;
    nav_kernel::local::scan::Backend backend(params);
    LocalPlan plan;
    for (int tick = 0; tick < 100 && !plan.ready(); ++tick) {
      fixture.request.clock.timestampS += 0.01;
      plan = backend.tick(fixture.request);
    }
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
    const auto first = *plan.spline();
    const nav_kernel::SplineView firstView(first);
    const auto start = firstView.position(0.0);
    const auto endpoint = firstView.position(firstView.duration());
    ASSERT_NEAR(endpoint.x, start.x, 1e-6);
    ASSERT_NEAR(start.y - endpoint.y, 0.3, 1e-6);

    // The opposite side becomes free while W and its reference stay unchanged.
    setPocket(true);
    fixture.refreshCollision(3);
    double pastHalfTime = 0.0;
    for (int sample = 1; sample < 1000; ++sample) {
      const double time = firstView.duration() * sample / 1000.0;
      if (start.y - firstView.position(time).y > 0.16) {
        pastHalfTime = time;
        break;
      }
    }
    ASSERT_GT(pastHalfTime, 0.0);
    const auto plannedPosition = firstView.position(pastHalfTime);
    fixture.request.robot.pose.position = plannedPosition;
    fixture.request.robot.pose.position.y += 0.13;
    fixture.request.robot.kinematics.valid = true;
    fixture.request.robot.kinematics.linearVelocity = {0.0, -0.1, 0.0};
    ASSERT_LT(nav_kernel::distance3D(plannedPosition, endpoint), 0.2);
    ASSERT_GT(nav_kernel::distance3D(fixture.request.robot.pose.position, endpoint), 0.2);
    fixture.request.clock.timestampS = first.startTimeS + pastHalfTime;
    for (int tick = 0; tick < 3; ++tick) {
      fixture.request.clock.timestampS += 0.01;
      plan = backend.tick(fixture.request);
      ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
      EXPECT_EQ(backend.debugSnapshot().searchReason, "scan_execute_trajectory");
      EXPECT_EQ(plan.spline()->trajectoryId, first.trajectoryId);
      const nav_kernel::SplineView retained(*plan.spline());
      EXPECT_LT(nav_kernel::distance3D(retained.position(retained.duration()), endpoint), 1e-6);
    }

    if (obstructTail) {
      // Deferring the progress timer must not suppress collision-timer replans.
      for (int x = -99; x < 99; ++x)
        fixture.bitmap.occupy({x * 0.05 + 0.025, 0.825, 0.525});
      fixture.refreshCollision(4);
      fixture.request.clock.timestampS += 0.01;
      const nav_kernel::local::scan::Grid blockedGrid(params, fixture.request);
      ASSERT_EQ(blockedGrid.segmentInflatedOccupancy(
                    firstView.position(fixture.request.clock.timestampS - first.startTimeS),
                    0.0, endpoint, 0.0), 1);
      const auto priorAttemptId = backend.debugSnapshot().scanAttempt.attemptId;
      plan = backend.checkCollision(fixture.request);
      const auto collisionDebug = backend.debugSnapshot();
      EXPECT_TRUE(collisionDebug.scanAttempt.attemptId > priorAttemptId ||
                  (plan.status() == nav_kernel::LocalPlanStatus::NearFieldStop &&
                   collisionDebug.searchReason == "aegis_estop") ||
                  (plan.status() == nav_kernel::LocalPlanStatus::Blocked &&
                   collisionDebug.searchReason == "aegis_goal_blocked"))
          << collisionDebug.searchReason;
      if (plan.ready()) {
        ASSERT_NE(plan.spline()->trajectoryId, first.trajectoryId);
        const nav_kernel::SplineView replacement(*plan.spline());
        for (double t = 0.0; t < replacement.duration(); t += 0.01) {
          ASSERT_EQ(blockedGrid.segmentInflatedOccupancy(replacement.position(t), 0.0,
              replacement.position(std::min(t + 0.01, replacement.duration())), 0.0), 0);
        }
      }
      continue;
    }

    // Nominal completion is still 15 cm short in measured motion. Continue the
    // retained endpoint rather than treating the new-candidate 20 cm rule as arrival.
    fixture.request.robot.pose.position = endpoint;
    fixture.request.robot.pose.position.y += 0.15;
    fixture.request.clock.timestampS = first.startTimeS + firstView.duration() + 0.03;
    for (int tick = 0; tick < 30; ++tick) {
      fixture.request.clock.timestampS += 0.01;
      plan = backend.tick(fixture.request);
      if (plan.ready() && plan.spline()->trajectoryId > first.trajectoryId)
        break;
    }
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
    const auto continuation = *plan.spline();
    ASSERT_GT(continuation.trajectoryId, first.trajectoryId);
    const nav_kernel::SplineView continuedView(continuation);
    EXPECT_LT(nav_kernel::distance3D(continuedView.position(0.0),
                                    fixture.request.robot.pose.position), 1e-6);
    EXPECT_LT(nav_kernel::distance3D(continuedView.velocity(0.0),
                                    fixture.request.robot.kinematics.linearVelocity), 1e-6);
    EXPECT_LT(nav_kernel::distance3D(continuedView.position(continuedView.duration()), endpoint), 1e-6);

    fixture.request.robot.pose.position = endpoint;
    fixture.request.robot.kinematics.linearVelocity = {};
    fixture.request.clock.timestampS = continuation.startTimeS + continuedView.duration() + 0.03;
    for (int tick = 0; tick < 30; ++tick) {
      fixture.request.clock.timestampS += 0.01;
      plan = backend.tick(fixture.request);
      if (plan.ready() && plan.spline()->trajectoryId > continuation.trajectoryId)
        break;
    }
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
    ASSERT_GT(plan.spline()->trajectoryId, continuation.trajectoryId);
    const nav_kernel::SplineView afterArrival(*plan.spline());
    EXPECT_GT(afterArrival.position(afterArrival.duration()).y, endpoint.y + 0.2);
  }
}

TEST(ScanBackend, EndTimeAloneDoesNotFinishAnUnreachedReference) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const auto first = *plan.spline();
  fixture.request.robot.pose.position.x = 0.2;
  fixture.request.clock.timestampS = first.startTimeS + nav_kernel::SplineView(first).duration() + 0.3;
  for (int tick = 0; tick < 20; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
    if (plan.ready() && plan.spline()->trajectoryId > first.trajectoryId)
      break;
  }
  ASSERT_TRUE(plan.ready());
  EXPECT_GT(plan.spline()->trajectoryId, first.trajectoryId);
}

TEST(ScanBackend, ReachedRefWaitsWithoutNewTraj) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const auto first = *plan.spline();
  fixture.request.robot.pose.position = fixture.route.back();
  fixture.request.clock.timestampS = first.startTimeS + nav_kernel::SplineView(first).duration() + 0.3;
  for (int tick = 0; tick < 20; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  EXPECT_EQ(plan.spline()->trajectoryId, first.trajectoryId);
  EXPECT_EQ(backend.debugSnapshot().searchReason, "scan_wait_target");
}

TEST(ScanBackend, FreshExecFeedbackFinishesRef) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += .01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const auto first = *plan.spline();
  const double duration = nav_kernel::SplineView(first).duration();
  fixture.request.robot.pose.position = fixture.route.back();
  fixture.request.clock.timestampS = first.startTimeS + .5 * duration;
  const nav_kernel::local::scan::ExecutionFeedback execution{
      first.startTimeS + duration + .3, first.trajectoryId, first.startTimeS, false};
  backend.setExecutionFeedback([execution] { return execution; });

  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  EXPECT_EQ(plan.spline()->trajectoryId, first.trajectoryId);
  EXPECT_EQ(backend.debugSnapshot().searchReason, "scan_wait_target");
}

TEST(ScanBackend, ExecProgressOverridesWallClockAndFreeze) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += .01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const auto first = *plan.spline();
  const nav_kernel::SplineView view(first);
  nav_kernel::local::scan::ExecutionFeedback execution{
      first.startTimeS + view.duration() + .3, first.trajectoryId, first.startTimeS, false};
  execution.progress = nav_kernel::LocalExecutionProgress{
      first.trajectoryId, execution.nowS - .05, 0.0};
  fixture.request.robot.pose.position = view.position(.05);
  backend.setExecutionFeedback([&execution] { return execution; });
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  EXPECT_EQ(backend.debugSnapshot().searchReason, "scan_execute_trajectory");

  execution.nowS += .01;
  execution.frozen = true;
  execution.progress = nav_kernel::LocalExecutionProgress{
      first.trajectoryId, execution.nowS - .5, 0.0};
  fixture.request.robot.pose.position = view.position(0.0);
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  EXPECT_EQ(plan.spline()->trajectoryId, first.trajectoryId);
  EXPECT_EQ(backend.debugSnapshot().searchReason, "scan_execute_trajectory");

  execution.nowS += .01;
  execution.frozen = false;
  execution.progress = nav_kernel::LocalExecutionProgress{
      first.trajectoryId + 1, execution.nowS, view.duration()};
  fixture.request.robot.pose.position = view.position(.01);
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  EXPECT_EQ(backend.debugSnapshot().searchReason, "scan_execute_trajectory");

  execution.nowS += .01;
  execution.frozen = true;
  execution.progress = nav_kernel::LocalExecutionProgress{
      first.trajectoryId, execution.nowS, view.duration()};
  fixture.request.robot.pose.position = fixture.route.back();
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  EXPECT_EQ(backend.debugSnapshot().searchReason, "scan_wait_target");
}

TEST(ScanBackend, FailedContinuationDoesNotKeepFinishedSplineReady) {
  RequestFixture fixture({{0,0,.5},{5,0,.5}});
  auto params = scanParams();
  params.scan.planningHorizon = 1.5;
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick=0; tick<20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += .01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const auto first = *plan.spline();
  const nav_kernel::SplineView view(first);
  fixture.request.robot.pose.position = view.position(view.duration());
  const double barrier = fixture.request.robot.pose.position.x + .5;
  for (int y=-49; y<49; ++y)
    fixture.bitmap.occupyInflated({static_cast<float>(barrier),y*.1F,.5F},.15,.2,.2);
  fixture.refreshCollision(2);
  fixture.request.clock.timestampS = first.startTimeS + view.duration() + .1;
  for (int tick=0; tick<12; ++tick) {
    fixture.request.clock.timestampS += .01;
    plan = backend.tick(fixture.request);
  }
  EXPECT_FALSE(plan.ready()) << backend.debugSnapshot().searchReason;
  EXPECT_EQ(plan.status(),nav_kernel::LocalPlanStatus::Blocked);
  fixture.bitmap.clear();
  fixture.refreshCollision(3);
  for (int tick=0; tick<20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += .01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  EXPECT_GT(plan.spline()->trajectoryId,first.trajectoryId);
}

TEST(ScanBackend, BlockedReferenceDoesNotReplaceFsmTimerCallbacks) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const SplineTarget initial = *plan.spline();
  for (int x = -1; x <= 21; ++x)
    fixture.bitmap.occupyInflated({x * 0.1F, 0.0F, 0.5F}, 0.15, 0.1, 0.1);
  fixture.refreshCollision(2);
  fixture.request.objective = RouteTarget{{fixture.route.data(), 2, 2}};
  fixture.request.clock.timestampS += 0.01;
  plan = backend.tick(fixture.request);
  EXPECT_EQ(plan.status(), nav_kernel::LocalPlanStatus::Blocked);
  EXPECT_EQ(backend.debugSnapshot().searchReason, "aegis_goal_blocked");

  fixture.bitmap.clear();
  fixture.refreshCollision(3);
  fixture.request.objective = RouteTarget{{fixture.route.data(), 2, 3}};
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  EXPECT_GT(plan.spline()->trajectoryId, initial.trajectoryId);
}

TEST(ScanBackend, BlockedRefRecoversOnMapUpdate) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  for (int x = -1; x <= 21; ++x)
    fixture.bitmap.occupyInflated({x * 0.1F, 0.0F, 0.5F}, 0.15, 0.1, 0.1);
  fixture.refreshCollision(2);
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 10; ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  EXPECT_EQ(plan.status(), nav_kernel::LocalPlanStatus::Blocked);

  fixture.bitmap.clear();
  fixture.refreshCollision(3);
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  EXPECT_TRUE(plan.ready());
}

TEST(ScanGrid, BoundaryDepartureLeavesInitialChecksBoth) {
  RequestFixture f({{.025, .025, .525}, {.375, .025, .525}}, .05);
  auto params = scanParams();
  params.scan.voxelResolution = .05;
  params.scan.cylinderOffset = .25;
  f.bitmap.occupy({.275, .025, .525});
  f.refreshCollision(2);
  nav_kernel::local::scan::Grid grid(params, f.request);
  const auto pose = f.request.robot.pose;
  EXPECT_FALSE(grid.obstacleFree(pose.position, pose.yaw));
  EXPECT_TRUE(grid.boundaryDepartureFree(pose, {.025, -.325, .525}));
  EXPECT_FALSE(grid.boundaryDepartureFree(pose, {.025, .026, .525}));
  EXPECT_FALSE(grid.boundaryDepartureFree(pose, {.025, -.325, .725}));

  // A second occupied cell along the exit is forbidden, even if the endpoint is free.
  f.bitmap.occupy({.275, -.025, .525});
  EXPECT_FALSE(grid.boundaryDepartureFree(pose, {.025, -.325, .525}));
  f.bitmap.clear();
  f.bitmap.occupy({.275, .025, .525});
  f.bitmap.occupy({-.225, -.125, .525});
  EXPECT_FALSE(grid.boundaryDepartureFree(pose, {.025, -.325, .525}));
}

TEST(ScanCollisionEvidence, UsesMeasuredVoxelsAndClearsOnReset) {
  for (bool measured : {false, true}) {
    SCOPED_TRACE(measured);
    RequestFixture fixture({{0, 0, .5}, {2, 0, .5}});
    for (double x = -.25; x < .3; x += .1)
      for (double y = -.25; y < .3; y += .1)
        for (double z = .25; z < .8; z += .1)
          fixture.bitmap.occupy({x, y, z});
    fixture.refreshCollision(2);
    auto &collision = fixture.request.environment.collision;
    CollisionBitmap observed({-5,-5,-1}, {5,5,2}, .1);
    if (measured) observed.occupy({.05,.05,.55});
    const auto bits = observed.view();
    collision.measuredOccupiedStorage = std::make_shared<const std::vector<std::uint8_t>>(
        bits.inflatedBits, bits.inflatedBits + bits.inflatedBytes);
    nav_kernel::local::scan::Backend backend(scanParams());
    for (int i = 0; i < 20 && !backend.debugSnapshot().collisionEvidence; ++i) {
      fixture.request.clock.timestampS += .01;
      (void)backend.tick(fixture.request);
    }
    const auto evidence = backend.debugSnapshot().collisionEvidence;
    ASSERT_TRUE(evidence);
    ASSERT_TRUE(evidence->measuredPoints);
    EXPECT_EQ(evidence->measuredPoints->size(), measured ? 1U : 0U);
    EXPECT_EQ(evidence->collisionGeneration, 2U);
    EXPECT_EQ(evidence->collisionObservationSequence, 2U);
    if (measured) {
      EXPECT_NEAR(evidence->measuredPoints->front().x, .05, 1e-6);
      EXPECT_NEAR(evidence->measuredPoints->front().z, .55, 1e-6);
    }
    backend.reset();
    EXPECT_FALSE(backend.debugSnapshot().collisionEvidence);
  }
}

TEST(ScanCollisionEvidence, EvidenceUsesCylinderBoundsIndependentOfBodyParts) {
  namespace collision_geometry = lingtu::nav::collision;
  for (bool observed : {false, true}) {
    SCOPED_TRACE(observed);
    RequestFixture fixture({{0,0,.5},{2,0,.5}}, .05);
    auto body = std::make_shared<collision_geometry::Body>();
    body->margin_m = 0;
    collision_geometry::Part base;
    base.link = "base";
    base.center.z = .07;
    base.half_size = {.48,.255,.17};
    body->parts.push_back(base);
    collision_geometry::Part raised;
    raised.link = "raised";
    raised.center.z = .65;
    raised.half_size = {.05,.05,.05};
    body->parts.push_back(raised);
    if (observed) {
      auto configured = std::make_shared<collision_geometry::Body>();
      configured->margin_m = 0;
      base.center.z = 0;
      base.half_size = {.1,.1,.1};
      configured->parts.push_back(base);
      fixture.request.body = configured;
      fixture.request.observedBody = body;
    } else {
      fixture.request.body = body;
    }
    fixture.request.bodyHeading = 0;
    const Vec3 corner{.475,.225,.525};
    const Vec3 upper{.025,.025,1.175};
    const Vec3 front{.175,.025,.525};
    // Mirror across y=0 so the front cylinder at (0.19, 0, 0.5) cannot step
    // out of the single y>=0 voxel on t=0.01 when observedBody is decoupled.
    const Vec3 frontMirror{.175,-.025,.525};
    fixture.bitmap.occupy(front);
    fixture.bitmap.occupy(frontMirror);
    fixture.bitmap.occupy(corner);
    fixture.bitmap.occupy(upper);
    fixture.refreshCollision(2);
    auto &collision = fixture.request.environment.collision;
    collision.measuredOccupiedStorage =
        std::make_shared<const std::vector<std::uint8_t>>(
            collision.inflatedBits, collision.inflatedBits + collision.inflatedBytes);
    collision.knownFreeStorage =
        std::make_shared<const std::vector<std::uint8_t>>(collision.inflatedBytes,255U);
    auto params = scanParams();
    params.scan.voxelResolution = .05;
    params.scan.cylinderRadius = .25;
    params.scan.cylinderOffset = .19;
    const nav_kernel::local::scan::Grid grid(params,fixture.request);
    ASSERT_TRUE(grid.valid()) << grid.reason();
    ASSERT_EQ(grid.inflatedOccupancy(fixture.route.front(),0),1);
    nav_kernel::local::scan::Backend backend(params);
    for (int tick = 0; tick < 20 && !backend.debugSnapshot().collisionEvidence; ++tick) {
      fixture.request.clock.timestampS += .01;
      (void)backend.tick(fixture.request);
    }
    const auto evidence = backend.debugSnapshot().collisionEvidence;
    ASSERT_TRUE(evidence) << backend.debugSnapshot().searchReason << ':'
                          << backend.debugSnapshot().scanAttempt.reason;
    ASSERT_TRUE(evidence->measuredPoints);
    ASSERT_LE(nav_kernel::distance3D(evidence->rejectedPosition,fixture.route.front()),1e-8);
    const auto contains = [&](const Vec3 &expected) {
      return std::any_of(evidence->measuredPoints->begin(),evidence->measuredPoints->end(),
          [&](const Vec3 &point) { return nav_kernel::distance3D(point,expected)<1e-8; });
    };
    EXPECT_TRUE(contains(front));
    EXPECT_FALSE(contains(corner));
    EXPECT_FALSE(contains(upper));
  }
}

TEST(ScanBackend, RouteGuideKeepsCornerExitBrakeExecutable) {
  namespace collision = lingtu::nav::collision;
  // Translate the first wall of the native 30 m detour by -10 m. The guide
  // stays above it before turning down; the observed moving boundary comes
  // from the last unblocked handoff, before the benchmark lost tracking.
  RequestFixture fixture({{-2,1.4,.35},{.8,1.4,.35},{.9,1.4,.35},
                          {2.3,0,.35},{4,0,.35}});
  fixture.request.robot.pose = {{.325167823023051,1.2190217216502166,.35},0};
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = {.36381182176712357,.06597119654211449,0};
  fixture.request.bodyHeading = 0;
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  fixture.request.maxLinearSpeedMps = .6;
  fixture.request.supportHeightM = .35;
  fixture.request.supportHeightToleranceM = .01;
  auto body = std::make_shared<collision::Body>();
  body->margin_m = 0;
  collision::Part part;
  part.center = {0,0,.07};
  part.half_size = {.48,.255,.17};
  body->parts.push_back(part);
  fixture.request.body = body;
  for (int y = -50; y < 50; ++y)
    for (int x = -50; x < 50; ++x)
      fixture.bitmap.occupy({(x+.5)*.1,(y+.5)*.1,-.05});
  for (int z = 0; z < 14; ++z)
    for (int y = -40; y < 8; ++y)
      for (int x = 0; x < 6; ++x)
        fixture.bitmap.occupy({(x+.5)*.1,(y+.5)*.1,(z+.5)*.1});
  fixture.refreshCollision(2);
  const auto &map = fixture.request.environment.collision;
  fixture.request.environment.collision.measuredOccupiedStorage =
      std::make_shared<const std::vector<std::uint8_t>>(
          map.inflatedBits,map.inflatedBits+map.inflatedBytes);
  fixture.request.environment.collision.knownFreeStorage =
      std::make_shared<const std::vector<std::uint8_t>>(map.inflatedBytes,255U);
  auto params = scanParams();
  params.scan.maxVelocity = .6;
  params.scan.maxAcceleration = 2;
  params.scan.maxBodyVx = .6;
  params.scan.maxBodyVy = .35;
  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 30 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += .01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << ':'
                           << backend.debugSnapshot().scanAttempt.reason;
  const nav_kernel::SplineView spline(*plan.spline());
  ASSERT_TRUE(spline.valid());
  EXPECT_LE(nav_kernel::distance3D(spline.position(0),fixture.request.robot.pose.position),1e-8);
  EXPECT_LE(nav_kernel::distance3D(spline.velocity(0),
                                  fixture.request.robot.kinematics.linearVelocity),1e-8);
  const nav_kernel::local::scan::Grid grid(params,fixture.request);
  ASSERT_TRUE(grid.valid()) << grid.reason();
  int blockedBrakingStates = 0;
  double firstBlockedTime = -1;
  nav_kernel::Vec3 firstBlockedPosition{};
  for (double t = 0; t < spline.duration(); t += .02) {
    const auto position = spline.position(t);
    if (position.x > 1.4) break;
    const auto velocity = spline.velocity(t);
    ASSERT_EQ(grid.inflatedOccupancy(position,0),0);
    if (grid.brakingOccupancy({position,0},{velocity.x,velocity.y,0},.35,.5,3) != 0) {
      if (blockedBrakingStates == 0) {
        firstBlockedTime = t;
        firstBlockedPosition = position;
      }
      ++blockedBrakingStates;
    }
  }
  EXPECT_EQ(blockedBrakingStates,0)
      << "first blocked brake at t=" << firstBlockedTime << " position="
      << firstBlockedPosition.x << ',' << firstBlockedPosition.y;
}

TEST(ScanBackend, SimilarSafeReplacementKeepsExecutingTrajectory) {
  RequestFixture fixture({{0, 0, .5}, {2, 0, .5}});
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  auto params = scanParams();
  params.scan.replanDistance = .1;
  nav_kernel::local::scan::Backend backend(params);
  fixture.request.clock.timestampS = 1.01;
  LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  const auto previous = *plan.spline();
  const nav_kernel::SplineView previousView(previous);
  const double elapsed = .2 * previousView.duration();
  fixture.request.clock.timestampS = previous.startTimeS + elapsed;
  fixture.request.robot.pose.position = previousView.position(elapsed);
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = previousView.velocity(elapsed);
  backend.setExecutionFeedback([&] {
    return nav_kernel::local::scan::ExecutionFeedback{
        fixture.request.clock.timestampS, previous.trajectoryId, previous.startTimeS, false};
  });
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  EXPECT_EQ(plan.spline()->trajectoryId, previous.trajectoryId);
  EXPECT_DOUBLE_EQ(plan.spline()->startTimeS, previous.startTimeS);
  EXPECT_EQ(backend.debugSnapshot().searchReason, "scan_execute_trajectory");
}

TEST(ScanBackend, TrackingLagReplansFromMeasuredWithDelay) {
  for (const double solveDelay : {.05, .10}) {
    SCOPED_TRACE(solveDelay);
    RequestFixture fixture({{0, 0, .5}, {3, 0, .5}});
    fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
    fixture.request.bodyHeading = 0.0;
    auto params = scanParams();
    params.scan.replanDistance = 1.0;
    nav_kernel::local::scan::Backend backend(params);
    fixture.request.clock.timestampS = 1.01;
    LocalPlan plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready());
    const auto previous = *plan.spline();
    const nav_kernel::SplineView previousView(previous);
    const double elapsed = .5 * previousView.duration();
    const double requestTime = previous.startTimeS + elapsed;
    const Vec3 nominal = previousView.position(elapsed);
    const Vec3 observed{nominal.x - .3, nominal.y, nominal.z};
    fixture.request.clock.timestampS = requestTime;
    fixture.request.robot.pose.position = observed;
    fixture.request.robot.kinematics.valid = true;
    fixture.request.robot.kinematics.linearVelocity = {.1, 0, 0};
    int feedbackCalls = 0;
    backend.setExecutionFeedback([&] {
      const double now = (++feedbackCalls == 1) ? requestTime : requestTime + solveDelay;
      return nav_kernel::local::scan::ExecutionFeedback{
          now, previous.trajectoryId, previous.startTimeS, false};
    });
    plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
    const auto next = *plan.spline();
    ASSERT_GT(next.trajectoryId, previous.trajectoryId);
    EXPECT_DOUBLE_EQ(next.startTimeS, requestTime + solveDelay);
    const nav_kernel::SplineView nextView(next);
    EXPECT_LT(nav_kernel::distance3D(nextView.position(0.0), observed), 1e-6);
    EXPECT_LT(nav_kernel::distance3D(nextView.velocity(0.0), {.1, 0, 0}), 1e-6);
  }
}

TEST(ScanBackend, MeasuredMotionRebuildRespectsThePlannedSpeedAndAccelerationBudget) {
  for (const Vec3 velocity : {Vec3{.45, 0, 0}, Vec3{.3, .3, 0}, Vec3{.1, .4, 0}}) {
    RequestFixture fixture({{0, 0, .5}, {3, 0, .5}});
    fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
    auto params = scanParams();
    params.scan.replanDistance = 1.0;
    nav_kernel::local::scan::Backend backend(params);
    fixture.request.clock.timestampS = 1.01;
    LocalPlan plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready());
    const auto previous = *plan.spline();
    const nav_kernel::SplineView previousView(previous);
    const double elapsed = .5 * previousView.duration();
    const Vec3 nominal = previousView.position(elapsed);
    fixture.request.clock.timestampS = previous.startTimeS + elapsed;
    fixture.request.robot.pose.position = {nominal.x - .3, nominal.y, nominal.z};
    fixture.request.robot.kinematics.valid = true;
    fixture.request.robot.kinematics.linearVelocity = velocity;
    plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
    ASSERT_GT(plan.spline()->trajectoryId, previous.trajectoryId);
    const nav_kernel::SplineView next(*plan.spline());
    EXPECT_LE(next.speedBound(), params.scan.maxVelocity + 1e-6);
  }
}

TEST(ScanBackend, NewReferenceStillReplacesRetainedTrajectory) {
  RequestFixture fixture({{0, 0, .5}, {2, 0, .5}});
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  nav_kernel::local::scan::Backend backend(scanParams());
  fixture.request.clock.timestampS = 1.01;
  LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  const auto previous = *plan.spline();
  const nav_kernel::SplineView previousView(previous);
  const double elapsed = .2 * previousView.duration();
  fixture.request.clock.timestampS = previous.startTimeS + elapsed;
  fixture.request.robot.pose.position = previousView.position(elapsed);
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = previousView.velocity(elapsed);
  std::vector<Vec3> replacementRoute{fixture.request.robot.pose.position, {2, 0, .5}};
  fixture.request.objective = RouteTarget{{replacementRoute.data(), 2, 2}};
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  EXPECT_GT(plan.spline()->trajectoryId, previous.trajectoryId);
}

TEST(ScanBackend, NewObstacleInvalidatesEquivalentOldTail) {
  RequestFixture fixture({{0, 0, .5}, {2, 0, .5}});
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  auto params = scanParams();
  params.scan.replanDistance = .2;
  nav_kernel::local::scan::Backend backend(params);
  fixture.request.clock.timestampS = 1.01;
  LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready());
  const auto previous = *plan.spline();
  const nav_kernel::SplineView previousView(previous);
  const double elapsed = .4 * previousView.duration();
  fixture.request.clock.timestampS = previous.startTimeS + elapsed;
  fixture.request.robot.pose.position = previousView.position(elapsed);
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = previousView.velocity(elapsed);
  const Vec3 obstacle = previousView.position(.85 * previousView.duration());
  fixture.bitmap.occupyInflated({static_cast<float>(obstacle.x),
      static_cast<float>(obstacle.y), static_cast<float>(obstacle.z)}, .1, .1, .1);
  fixture.refreshCollision(2);
  plan = backend.tick(fixture.request);
  if (plan.ready()) {
    EXPECT_GT(plan.spline()->trajectoryId, previous.trajectoryId);
  }
}

TEST(ScanTask, NewRecoveryGoalDoesNotInheritPreviousFailure) {
  RequestFixture fixture({{0,0,.5}, {1.6,0,.5}});
  for (int y=-50; y<50; ++y)
    for (int z=-10; z<20; ++z)
      fixture.bitmap.occupy({.85,(y+.5)*.1,(z+.5)*.1});
  fixture.refreshCollision(2);
  fixture.request.bodyHeading = 0;
  auto body = std::make_shared<lingtu::nav::collision::Body>();
  body->margin_m = 0;
  lingtu::nav::collision::Part part;
  part.half_size = {.3,.15,.1};
  body->parts.push_back(part);
  fixture.request.body = body;
  auto &collision = fixture.request.environment.collision;
  collision.measuredOccupiedStorage = std::make_shared<const std::vector<std::uint8_t>>(
      collision.inflatedBits, collision.inflatedBits + collision.inflatedBytes);
  nav_kernel::local::scan::Task task(scanParams());
  ASSERT_TRUE(task.configure());
  nav_kernel::LocalPlan plan;
  nav_kernel::local::scan::Update update;
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  do {
    fixture.request.clock.timestampS += .005;
    update = task.update(fixture.request);
    plan = update.plan;
    if (plan.status() == nav_kernel::LocalPlanStatus::Blocked ||
        plan.status() == nav_kernel::LocalPlanStatus::NoPath) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  } while (std::chrono::steady_clock::now() < deadline);
  ASSERT_TRUE(plan.status() == nav_kernel::LocalPlanStatus::Blocked ||
              plan.status() == nav_kernel::LocalPlanStatus::NoPath);

  fixture.route.back() = {-1.2,0,.5};
  fixture.request.objective = nav_kernel::RouteTarget{{fixture.route.data(), 2, 2}};
  plan = task.update(fixture.request).plan;
  EXPECT_TRUE(plan.status() == nav_kernel::LocalPlanStatus::Pending || plan.ready());
  const auto recoveryDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (!plan.ready() && std::chrono::steady_clock::now() < recoveryDeadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
    fixture.request.clock.timestampS += .005;
    update = task.update(fixture.request);
    plan = update.plan;
  }
  EXPECT_TRUE(plan.ready()) << update.debug.searchReason << ':' << update.debug.scanAttempt.reason;
  if (plan.ready()) {
    const nav_kernel::SplineView spline(*plan.spline());
    EXPECT_NEAR(spline.position(spline.duration()).x, -1.2, .01);
    EXPECT_NEAR(spline.velocity(spline.duration()).x, 0.0, .01);
  }
}

namespace {

bool hasStrictPlanarSelfIntersection(const std::vector<Eigen::Vector3d> &points) {
  const auto cross = [](const Eigen::Vector3d &a, const Eigen::Vector3d &b,
                        const Eigen::Vector3d &c) {
    return (b.x() - a.x()) * (c.y() - a.y()) -
           (b.y() - a.y()) * (c.x() - a.x());
  };
  for (std::size_t i = 1; i < points.size(); ++i) {
    for (std::size_t j = i + 2; j < points.size(); ++j) {
      const auto &a = points[i - 1], &b = points[i];
      const auto &c = points[j - 1], &d = points[j];
      if (cross(a, b, c) * cross(a, b, d) < 0 &&
          cross(c, d, a) * cross(c, d, b) < 0) return true;
    }
  }
  return false;
}

}  // namespace

TEST(ScanRouteContinuity, RecordedMovingRetimeKeepsFlatCurveSimple) {
  using namespace nav_kernel::local::scan::upstream;
  ASSERT_TRUE(hasStrictPlanarSelfIntersection({{0,0,0},{1,1,0},{0,1,0},{1,0,0}}));
  ASSERT_FALSE(hasStrictPlanarSelfIntersection({{0,0,0},{1,0,0},{1,1,0},{2,1,0}}));
  const auto directory = std::filesystem::path(__FILE__).parent_path() / "fixtures";
  // Original begin inputs from tora-curve-upstream-20261106/stages/stages.jsonl.
  std::ifstream routeFile(directory / "tora_retime.route");
  ASSERT_TRUE(routeFile.is_open());
  std::vector<Eigen::Vector3d> route;
  Eigen::Vector3d point;
  while (routeFile >> point.x() >> point.y() >> point.z()) route.push_back(point);
  ASSERT_GE(route.size(), 2U);
  std::ifstream attempts(directory / "tora_retime.attempts");
  ASSERT_TRUE(attempts.is_open());
  for (const int expectedAttempt : {22, 23, 50}) {
    int attempt;
    double now;
    ASSERT_TRUE(attempts >> attempt >> now);
    SCOPED_TRACE(attempt);
    ASSERT_EQ(attempt, expectedAttempt);
    Eigen::Vector3d start, initialVelocity, initialAcceleration, target, targetVelocity;
    for (auto *value : {&start, &initialVelocity, &initialAcceleration, &target,
                        &targetVelocity}) {
      ASSERT_TRUE(attempts >> value->x() >> value->y() >> value->z());
    }
    std::pair<double, double> referenceWindow;
    ASSERT_TRUE(attempts >> referenceWindow.first >> referenceWindow.second);

    auto params = scanParams();
    params.checkObstacle = false;
    const nav_kernel::local::scan::Grid grid(params, LocalPlanRequest{});
    ASSERT_TRUE(grid.valid()) << grid.reason();
    PlanParameters plan;
    plan.max_vel_ = std::sqrt(2.0);
    plan.max_acc_ = .5;
    plan.max_jerk_ = 4;
    plan.ctrl_pt_dist = .2;
    plan.preserve_boundary_ = true;
    // The capture omitted body yaw, so use explicit fixed body-axis bounds.
    plan.max_body_vx_ = 1;
    plan.max_body_vy_ = 1;
    plan.body_yaw_ = 0;
    BsplineOptimizerParams optimizer;
    optimizer.lambda_smooth = 1;
    optimizer.lambda_collision = 1;
    optimizer.lambda_feasibility = .1;
    optimizer.lambda_fitness = 1;
    optimizer.dist0 = .2;
    optimizer.max_vel = plan.max_vel_;
    optimizer.max_acc = plan.max_acc_;
    SCANPlannerManager manager;
    manager.initPlanModules(plan, optimizer, std::make_shared<GridMap>(grid));
    const auto zero = Eigen::Vector3d::Zero().eval();
    const std::vector<Eigen::Vector3d> waypoints(route.begin() + 1, route.end());
    ASSERT_TRUE(manager.planGlobalTrajWaypoints(route.front(), zero, zero,
        waypoints, zero, zero, now));
    ASSERT_TRUE(manager.reboundReplan(start, initialVelocity, initialAcceleration,
        target, targetVelocity, true, false, now, referenceWindow))
        << manager.reboundDebug().stage << ':' << manager.reboundDebug().reason;
    const auto &position = manager.local_data_.position_traj_;
    const auto velocity = position.getDerivative();
    const auto acceleration = velocity.getDerivative();
    const double duration = position.getTimeSum();
    EXPECT_LT((position.evaluateDeBoorT(0) - start).norm(), 1e-9);
    EXPECT_LT((velocity.evaluateDeBoorT(0) - initialVelocity).norm(), 1e-9);
    EXPECT_LT((acceleration.evaluateDeBoorT(0) - initialAcceleration).norm(), 1e-9);
    EXPECT_LT((position.evaluateDeBoorT(duration) - target).norm(), 1e-9);
    EXPECT_LT((velocity.evaluateDeBoorT(duration) - targetVelocity).norm(), 1e-9);
    EXPECT_LT(acceleration.evaluateDeBoorT(duration).norm(), 1e-9);
    const Eigen::Vector3d chord = (target - start).normalized();
    std::vector<Eigen::Vector3d> samples;
    const int intervals = static_cast<int>(std::ceil(duration / .01));
    double maximumProgress = 0, maximumBacktrack = 0;
    for (int i = 0; i <= intervals; ++i) {
      const double t = duration * i / intervals;
      samples.push_back(position.evaluateDeBoorT(t));
      EXPECT_LE(plan.speedRatio(velocity.evaluateDeBoorT(t)), 1 + 1e-8) << t;
      EXPECT_LE(acceleration.evaluateDeBoorT(t).norm(), plan.max_acc_ + 1e-8) << t;
      const double progress = (samples.back() - start).dot(chord);
      maximumProgress = std::max(maximumProgress, progress);
      maximumBacktrack = std::max(maximumBacktrack, maximumProgress - progress);
    }
    EXPECT_FALSE(hasStrictPlanarSelfIntersection(samples));
    // These forward flat bends have no reversing objective.
    EXPECT_LE(maximumBacktrack, .02);
  }
}

namespace {

TEST(ScanBlockedReference, UnobservedRouteBeyondTheWindowIsNotBlocked) {
  RequestFixture fixture({{0.0, 0.0, 0.4}, {8.0, 0.0, 0.4}});
  fixture.request.reference = {fixture.route.data(), static_cast<int>(fixture.route.size()), 1};
  const nav_kernel::LocalPlanner planner(scanParams());
  EXPECT_FALSE(planner.blockedReferenceSpan(fixture.request));
}

TEST(ScanBlockedReference, ClustersWideObstacleIntoSingleSpan) {
  RequestFixture fixture({{0.0, 0.0, 0.4}, {4.0, 0.0, 0.4}});
  fixture.request.reference = {fixture.route.data(), static_cast<int>(fixture.route.size()), 1};
  const nav_kernel::LocalPlanner planner(scanParams());
  for (double x = 1.6; x <= 2.601; x += 0.1) {
    fixture.bitmap.occupy({x, 0.0, 0.4});
  }
  fixture.refreshCollision(2);
  const auto span = planner.blockedReferenceSpan(fixture.request);
  ASSERT_TRUE(span);
  EXPECT_GT(span->center.x, 1.5);
  EXPECT_LT(span->center.x, 2.7);
  EXPECT_GT(span->radiusM, 0.6);
}

TEST(ScanClearanceDeparture, EscapesWallCornerHaloMovingAndStatic) {
  auto makeParams = [] {
    LocalPlannerParams params;
    params.backend = LocalPlannerBackend::Scan;
    params.checkObstacle = true;
    params.scan.voxelResolution = 0.05;
    params.scan.cylinderRadius = 0.40;
    params.scan.cylinderOffset = 0.25;
    params.scan.bodyClearanceBelow = 0.25;
    params.scan.bodyClearanceAbove = 0.35;
    params.scan.maxVelocity = 1.0;
    params.scan.maxAcceleration = 1.0;
    params.scan.planningHorizon = 3.5;
    return params;
  };

  auto buildWallCorner = [](CollisionBitmap &inflated, CollisionBitmap &measured,
                            double xMin, double xMax, double yMin, double yMax) {
    std::vector<float> pts;
    for (double z = 0.225; z <= 0.925; z += 0.05) {
      for (double y = yMin + 0.025; y <= yMax; y += 0.05) {
        for (double x = xMin + 0.025; x <= xMax; x += 0.05) {
          pts.push_back(static_cast<float>(x));
          pts.push_back(static_cast<float>(y));
          pts.push_back(static_cast<float>(z));
        }
      }
    }
    measured.occupyPoints(pts);
    inflated.occupyInflated(pts, 0.40, 0.35, 0.25);
  };

  struct Case {
    const char *name;
    double wallXMin;
    double wallXMax;
    double wallYMin;
    double wallYMax;
    Vec3 start;
    double yaw;
    Vec3 velocity;
    bool velocityValid;
    Vec3 goal;
  };
  const std::vector<Case> cases{
      // Reproduces IndustrialPark partition_east_high moving graze (id=210).
      {"moving_corner_graze", 0.0, 0.20, 0.30, 2.50,
       {-0.29, -0.10, 0.45}, 0.22, {0.78, 0.18, 0.0}, true, {3.5, 3.2, 0.45}},
      // Reproduces IndustrialPark partition_east_high stopped stall (id=225).
      {"stationary_corner_stall", 0.0, 0.20, 0.30, 2.50,
       {0.12, 0.02, 0.43}, 0.417, {0.0, 0.0, 0.0}, true, {3.5, 3.2, 0.43}},
      // Parallel wall halo where backing along -direction hits the A* pool edge.
      {"parallel_long_wall", -2.5, 1.5, 0.30, 0.45,
       {0.0, -0.05, 0.43}, 0.0, {0.0, 0.0, 0.0}, true, {3.0, -0.05, 0.43}},
  };

  for (const auto &c : cases) {
    SCOPED_TRACE(c.name);
    const LocalPlannerParams params = makeParams();
    CollisionBitmap inflated({-3.0, -2.5, 0.0}, {4.5, 4.0, 1.5}, 0.05);
    CollisionBitmap measured({-3.0, -2.5, 0.0}, {4.5, 4.0, 1.5}, 0.05);
    buildWallCorner(inflated, measured, c.wallXMin, c.wallXMax, c.wallYMin, c.wallYMax);

    std::vector<Vec3> route{c.start, c.goal};
    LocalPlanRequest request;
    request.robot.pose = {c.start, c.yaw};
    request.robot.kinematics.valid = c.velocityValid;
    request.robot.kinematics.linearVelocity = c.velocity;
    request.objective = RouteTarget{{route.data(), static_cast<int>(route.size()), 1U}};
    request.reference = {route.data(), static_cast<int>(route.size()), 1U};
    request.identity = {1U, 2U};
    request.clock = {1.0, false, nav_kernel::PlanClockMode::Steady};
    request.environment.collision = inflated.view(1.0, 2U);
    const auto rawView = measured.view(1.0, 2U);
    request.environment.collision.measuredOccupiedStorage =
        std::make_shared<const std::vector<std::uint8_t>>(
            rawView.inflatedBits, rawView.inflatedBits + rawView.inflatedBytes);

    const nav_kernel::local::scan::Grid grid(params, request);
    ASSERT_TRUE(grid.valid()) << grid.reason();
    ASSERT_EQ(grid.inflatedOccupancy(c.start, c.yaw), 1);

    nav_kernel::local::scan::Backend backend(params);
    LocalPlan plan;
    for (int tick = 0; tick < 10 && !plan.ready(); ++tick) {
      request.clock.timestampS += 0.01;
      plan = backend.tick(request);
    }
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << " / "
                              << backend.debugSnapshot().scanAttempt.reason;

    const nav_kernel::SplineView spline(*plan.spline());
    bool exitedHalo = false;
    double firstClearTimeS = -1.0;
    double firstClearYaw = c.yaw;
    double bodyYaw = c.yaw;
    for (double t = 0.0; t <= spline.duration(); t += 0.01) {
      const Vec3 pos = spline.position(t);
      const Vec3 vel = spline.velocity(t);
      const double tangentYaw =
          std::hypot(vel.x, vel.y) > 0.03 ? std::atan2(vel.y, vel.x) : bodyYaw;
      if (!exitedHalo && grid.inflatedOccupancy(pos, tangentYaw) == 0) {
        exitedHalo = true;
        firstClearTimeS = t;
        firstClearYaw = bodyYaw;
        EXPECT_LE(std::hypot(pos.x - c.start.x, pos.y - c.start.y), 0.85);
      }
      const double yawError = std::atan2(std::sin(tangentYaw - bodyYaw),
                                         std::cos(tangentYaw - bodyYaw));
      if (!exitedHalo) {
        const double maxTurn = 1.0 * 0.01;
        bodyYaw += std::abs(yawError) > maxTurn ? std::copysign(maxTurn, yawError) : yawError;
      } else {
        bodyYaw = tangentYaw;
      }
      // Physical robot cylinders must never penetrate the raw wall.
      for (const double sign : {-1.0, 1.0}) {
        const double cx = pos.x + sign * params.scan.cylinderOffset * std::cos(bodyYaw);
        const double cy = pos.y + sign * params.scan.cylinderOffset * std::sin(bodyYaw);
        const double dx = std::max({c.wallXMin - cx, 0.0, cx - c.wallXMax});
        const double dy = std::max({c.wallYMin - cy, 0.0, cy - c.wallYMax});
        EXPECT_GE(std::hypot(dx, dy), 0.19) << "t=" << t;
      }
    }
    EXPECT_TRUE(exitedHalo);

    // Active collision monitoring while still inside the departure prefix,
    // including across any twin-cylinder straddle gap before the rear cylinder
    // clears the corner, must not emergency-stop the valid escape trajectory.
    request.clock.timestampS = plan.spline()->startTimeS + 0.05;
    request.robot.pose.position = spline.position(0.05);
    const LocalPlan monitored = backend.checkCollision(request);
    EXPECT_TRUE(monitored.ready()) << backend.debugSnapshot().searchReason;
    if (firstClearTimeS > 0.05 && firstClearTimeS < spline.duration()) {
      request.clock.timestampS = plan.spline()->startTimeS + firstClearTimeS;
      request.robot.pose = {spline.position(firstClearTimeS), firstClearYaw};
      const LocalPlan midGap = backend.checkCollision(request);
      EXPECT_TRUE(midGap.ready()) << backend.debugSnapshot().searchReason;
    }
  }
}

TEST(ScanClearanceDeparture, RejectsContactNoGoPredictionNoEvidence) {
  LocalPlannerParams params;
  params.backend = LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderRadius = 0.40;
  params.scan.cylinderOffset = 0.25;
  params.scan.bodyClearanceBelow = 0.25;
  params.scan.bodyClearanceAbove = 0.35;

  const auto makeRequest = [&](CollisionBitmap &inflated, const CollisionBitmap *measured,
                               const Vec3 &start, double yaw) {
    LocalPlanRequest request;
    request.robot.pose = {start, yaw};
    request.clock = {1.0, false, nav_kernel::PlanClockMode::Steady};
    request.environment.collision = inflated.view(1.0, 2U);
    if (measured != nullptr) {
      const auto rawView = measured->view(1.0, 2U);
      request.environment.collision.measuredOccupiedStorage =
          std::make_shared<const std::vector<std::uint8_t>>(
              rawView.inflatedBits, rawView.inflatedBits + rawView.inflatedBytes);
    }
    return request;
  };

  // 1. Missing raw measured evidence must never allow clearance departure.
  {
    CollisionBitmap inflated({-2.0, -2.0, 0.0}, {2.0, 2.0, 1.5}, 0.05);
    inflated.occupyInflated({0.25F, 0.32F, 0.45F}, 0.40, 0.35, 0.25);
    const auto req = makeRequest(inflated, nullptr, {0.0, 0.0, 0.45}, 0.0);
    const nav_kernel::local::scan::Grid grid(params, req);
    ASSERT_EQ(grid.inflatedOccupancy({0.0, 0.0, 0.45}, 0.0), 1);
    EXPECT_FALSE(grid.beginClearanceDeparture({0.0, 0.0, 0.45}, 0.0).has_value());
  }

  // 2. Physical contact (< 0.5 * cylinderRadius = 0.20 m) must be rejected.
  {
    CollisionBitmap inflated({-2.0, -2.0, 0.0}, {2.0, 2.0, 1.5}, 0.05);
    CollisionBitmap measured({-2.0, -2.0, 0.0}, {2.0, 2.0, 1.5}, 0.05);
    const std::vector<float> hit{0.25F, 0.14F, 0.45F};
    measured.occupyPoints(hit);
    inflated.occupyInflated(hit, 0.40, 0.35, 0.25);
    const auto req = makeRequest(inflated, &measured, {0.0, 0.0, 0.45}, 0.0);
    const nav_kernel::local::scan::Grid grid(params, req);
    EXPECT_FALSE(grid.beginClearanceDeparture({0.0, 0.0, 0.45}, 0.0).has_value());
  }

  // 3. Clearance-only start (d0 ~= 0.30 m) is accepted, but no-go and dynamic
  // predictions overlapping the start or exit are strictly rejected.
  {
    CollisionBitmap inflated({-2.0, -2.0, 0.0}, {2.0, 2.0, 1.5}, 0.05);
    CollisionBitmap measured({-2.0, -2.0, 0.0}, {2.0, 2.0, 1.5}, 0.05);
    const std::vector<float> hit{0.25F, 0.32F, 0.45F};
    measured.occupyPoints(hit);
    inflated.occupyInflated(hit, 0.40, 0.35, 0.25);
    auto req = makeRequest(inflated, &measured, {0.0, 0.0, 0.45}, 0.0);
    const nav_kernel::local::scan::Grid clearGrid(params, req);
    auto dep = clearGrid.beginClearanceDeparture({0.0, 0.0, 0.45}, 0.0);
    ASSERT_TRUE(dep.has_value());
    EXPECT_TRUE(clearGrid.clearanceDepartureStep(
        *dep, {0.0, 0.0, 0.45}, 0.0, {0.0, -0.05, 0.45}, 0.0, 0.0, 0.05));
    // Moving deeper toward the obstacle is rejected.
    EXPECT_FALSE(clearGrid.clearanceDepartureStep(
        *dep, {0.0, 0.0, 0.45}, 0.0, {0.0, 0.10, 0.45}, 0.0, 0.0, 0.05));
    // An in-place heading alignment that swings a cylinder into the wall is rejected.
    EXPECT_FALSE(clearGrid.beginClearanceDeparture(
        {0.0, 0.0, 0.45}, 0.0, 0.0, true, 1.57).has_value());

    // No-go region overlapping start blocks departure.
    auto noGoReq = req;
    noGoReq.environment.no_go_regions =
        std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(
            std::vector<lingtu::maps::NoGoRegion>{{"keepout", {-0.5, -0.5, 0.0}, {0.5, 0.5, 1.0}}});
    const nav_kernel::local::scan::Grid noGoGrid(params, noGoReq);
    EXPECT_FALSE(noGoGrid.beginClearanceDeparture({0.0, 0.0, 0.45}, 0.0).has_value());

    // Dynamic obstacle prediction overlapping start blocks departure.
    auto predReq = req;
    const nav_kernel::PredictedObstacle ped{{0.25, -0.1, 0.45}, {0.25, 0.1, 0.45}, 0.20, 0.1, 1.0};
    predReq.environment.predictions = {&ped, 1U, 2.0, 1.0, 1.0};
    const nav_kernel::local::scan::Grid predGrid(params, predReq);
    EXPECT_FALSE(predGrid.beginClearanceDeparture({0.0, 0.0, 0.45}, 0.0).has_value());

    // 4. Configured headingErrorThresholdRad and maxYawRateRadS govern alignment and yaw tracking.
    EXPECT_TRUE(clearGrid.beginClearanceDeparture(
        {0.0, 0.0, 0.45}, 0.0, 0.0, true, 0.75).has_value());
    LocalPlannerParams tightAlignParams = params;
    tightAlignParams.scan.headingErrorThresholdRad = 0.15;
    const nav_kernel::local::scan::Grid tightAlignGrid(tightAlignParams, req);
    EXPECT_FALSE(tightAlignGrid.beginClearanceDeparture(
        {0.0, 0.0, 0.45}, 0.0, 0.0, true, 0.75).has_value());

    LocalPlannerParams slowYawParams = params;
    slowYawParams.scan.maxYawRateRadS = 0.25;
    const nav_kernel::local::scan::Grid slowYawGrid(slowYawParams, req);
    auto slowDep = slowYawGrid.beginClearanceDeparture({0.0, 0.0, 0.45}, 0.0);
    ASSERT_TRUE(slowDep.has_value());
    ASSERT_TRUE(slowYawGrid.clearanceDepartureStep(
        *slowDep, {0.0, 0.0, 0.45}, 0.0, {0.0, -0.05, 0.45}, 1.0, 0.0, 0.40));
    EXPECT_NEAR(slowDep->currentYaw, 0.10, 1e-9);
  }
}

TEST(ScanMeasuredClearance, OpenCornerMarginCorridorCenter3DBands) {
  auto makeParams = [] {
    LocalPlannerParams params;
    params.backend = LocalPlannerBackend::Scan;
    params.checkObstacle = true;
    params.scan.voxelResolution = 0.05;
    params.scan.cylinderRadius = 0.40;
    params.scan.cylinderOffset = 0.25;
    params.scan.bodyClearanceBelow = 0.25;
    params.scan.bodyClearanceAbove = 0.35;
    params.scan.maxVelocity = 1.0;
    params.scan.maxAcceleration = 1.0;
    params.scan.planningHorizon = 3.5;
    params.scan.collisionDistance = 0.20;
    return params;
  };

  auto minExecCylinderClearance = [&](const nav_kernel::SplineView &spline,
                                      double startYaw,
                                      const std::function<double(double, double)> &distFn) {
    double minTan = std::numeric_limits<double>::infinity();
    double minExec = std::numeric_limits<double>::infinity();
    double bodyYaw = startYaw;
    constexpr double dt = 0.01;
    const double dur = spline.duration();
    for (double t = 0.0; t <= dur; t += dt) {
      const Vec3 p = spline.position(t);
      const Vec3 v = spline.velocity(t);
      const Vec3 pf = spline.position(std::min(dur, t + 0.8));
      const double dfx = pf.x - p.x;
      const double dfy = pf.y - p.y;
      const double tanYaw =
          std::hypot(v.x, v.y) > 0.03 ? std::atan2(v.y, v.x) : bodyYaw;
      const double desYaw =
          std::hypot(dfx, dfy) > 0.03 ? std::atan2(dfy, dfx) : tanYaw;
      const double yawErr = std::atan2(std::sin(desYaw - bodyYaw),
                                       std::cos(desYaw - bodyYaw));
      const double wz = std::clamp(1.5 * yawErr, -0.8, 0.8);
      bodyYaw = std::atan2(std::sin(bodyYaw + wz * dt),
                           std::cos(bodyYaw + wz * dt));
      const auto cylDist = [&](double yw) {
        const double c = std::cos(yw);
        const double s = std::sin(yw);
        return std::min(distFn(p.x + 0.25 * c, p.y + 0.25 * s),
                        distFn(p.x - 0.25 * c, p.y - 0.25 * s));
      };
      minTan = std::min(minTan, cylDist(tanYaw));
      minExec = std::min(minExec, cylDist(bodyYaw));
    }
    return std::pair<double, double>{minTan, minExec};
  };

  // 1. Barrel curve preservation (local_scan_pcd.json barrel_b2 geometry):
  // an already-free curved reference around a r=0.32m cylinder must not be
  // shaved down to the 0.40m inflated boundary by L-BFGS smoothing.
  {
    const LocalPlannerParams params = makeParams();
    CollisionBitmap inflated({-3.0, -3.0, 0.0}, {4.0, 4.0, 1.5}, 0.05);
    CollisionBitmap measured({-3.0, -3.0, 0.0}, {4.0, 4.0, 1.5}, 0.05);
    std::vector<float> pts;
    for (double z = 0.175; z <= 1.075; z += 0.05) {
      for (double y = -0.35; y <= 0.35; y += 0.05) {
        for (double x = -0.35; x <= 0.35; x += 0.05) {
          if (std::hypot(x, y) <= 0.32) {
            pts.push_back(static_cast<float>(x));
            pts.push_back(static_cast<float>(y));
            pts.push_back(static_cast<float>(z));
          }
        }
      }
    }
    measured.occupyPoints(pts);
    inflated.occupyInflated(pts, 0.40, 0.35, 0.25);

    std::vector<Vec3> route{{-2.2, -1.0, 0.45}, {-1.1, 0.25, 0.45}, {0.6, 1.25, 0.45}};
    LocalPlanRequest req;
    req.robot.pose = {{-2.2, -1.0, 0.45}, std::atan2(1.25, 1.1)};
    req.robot.kinematics.valid = true;
    req.robot.kinematics.linearVelocity = {0.66, 0.75, 0.0};
    req.objective = RouteTarget{{route.data(), static_cast<int>(route.size()), 1U}};
    req.reference = {route.data(), static_cast<int>(route.size()), 1U};
    req.identity = {1U, 2U};
    req.clock = {1.0, false, nav_kernel::PlanClockMode::Steady};
    req.environment.collision = inflated.view(1.0, 2U);
    const auto rawView = measured.view(1.0, 2U);
    req.environment.collision.measuredOccupiedStorage =
        std::make_shared<const std::vector<std::uint8_t>>(
            rawView.inflatedBits, rawView.inflatedBits + rawView.inflatedBytes);

    nav_kernel::local::scan::Backend backend(params);
    LocalPlan plan;
    for (int tick = 0; tick < 10 && !plan.ready(); ++tick) {
      req.clock.timestampS += 0.01;
      plan = backend.tick(req);
    }
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << " / "
                              << backend.debugSnapshot().scanAttempt.reason;
    const auto [minTan, minExec] = minExecCylinderClearance(
        nav_kernel::SplineView(*plan.spline()), req.robot.pose.yaw,
        [](double x, double y) { return std::hypot(x, y) - 0.32; });
    EXPECT_GE(minTan, 0.50);
    EXPECT_GE(minExec, 0.48);
  }

  // 2. Convex corner (local_scan.json rack_c6 NW corner geometry):
  // both an A*-detoured corner route and an already-curved replan around the
  // open-side corner must retain comfortable clearance beyond 0.40m across the
  // checked prefix.
  {
    const LocalPlannerParams params = makeParams();
    CollisionBitmap inflated({-3.5, -3.5, 0.0}, {4.5, 3.0, 1.5}, 0.05);
    CollisionBitmap measured({-3.5, -3.5, 0.0}, {4.5, 3.0, 1.5}, 0.05);
    std::vector<float> pts;
    // Shifted so rack_c6 NW corner (52.55, 31.30) is at (0.0, 0.0):
    // box x in [0.0, 0.90], y in [-3.0, 0.0].
    for (double z = 0.175; z <= 1.075; z += 0.05) {
      for (double y = -2.975; y <= -0.025; y += 0.05) {
        for (double x = 0.025; x <= 0.875; x += 0.05) {
          pts.push_back(static_cast<float>(x));
          pts.push_back(static_cast<float>(y));
          pts.push_back(static_cast<float>(z));
        }
      }
    }
    measured.occupyPoints(pts);
    inflated.occupyInflated(pts, 0.40, 0.35, 0.25);

    const auto rackDist = [](double x, double y) {
      const double dx = std::max({0.0 - x, 0.0, x - 0.90});
      const double dy = std::max({-3.0 - y, 0.0, y - 0.0});
      return std::hypot(dx, dy);
    };

    // 2a. Route cutting through the corner with local target well past the corner.
    {
      std::vector<Vec3> route{
          {-1.30, -1.30, 0.45}, {0.126, 0.373, 0.45}, {0.431, 0.594, 0.45}, {2.00, 0.75, 0.45}};
      LocalPlanRequest req;
      req.robot.pose = {{-1.30, -1.30, 0.45}, std::atan2(1.673, 1.426)};
      req.robot.kinematics.valid = true;
      req.robot.kinematics.linearVelocity = {0.62, 0.72, 0.0};
      req.objective = RouteTarget{{route.data(), static_cast<int>(route.size()), 1U}};
      req.reference = {route.data(), static_cast<int>(route.size()), 1U};
      req.identity = {1U, 2U};
      req.clock = {1.0, false, nav_kernel::PlanClockMode::Steady};
      req.environment.collision = inflated.view(1.0, 2U);
      const auto rawView = measured.view(1.0, 2U);
      req.environment.collision.measuredOccupiedStorage =
          std::make_shared<const std::vector<std::uint8_t>>(
              rawView.inflatedBits, rawView.inflatedBits + rawView.inflatedBytes);

      nav_kernel::local::scan::Backend backend(params);
      LocalPlan plan;
      for (int tick = 0; tick < 10 && !plan.ready(); ++tick) {
        req.clock.timestampS += 0.01;
        plan = backend.tick(req);
      }
      ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << " / "
                                << backend.debugSnapshot().scanAttempt.reason;
      const auto [minTan, minExec] = minExecCylinderClearance(
          nav_kernel::SplineView(*plan.spline()), req.robot.pose.yaw, rackDist);
      EXPECT_GE(minTan, 0.50);
      EXPECT_GE(minExec, 0.48);
    }

    // 2b. Already-curved free replan (occ == 0, unguided control points) must
    // not be smoothed back toward the corner inside the 0.20m clearance buffer.
    {
      std::vector<Vec3> route{{-1.35, -1.10, 0.45}, {-0.65, 0.10, 0.45}, {1.65, 0.75, 0.45}};
      LocalPlanRequest req;
      req.robot.pose = {{-1.35, -1.10, 0.45}, std::atan2(1.20, 0.70)};
      req.robot.kinematics.valid = true;
      req.robot.kinematics.linearVelocity = {0.50, 0.86, 0.0};
      req.objective = RouteTarget{{route.data(), static_cast<int>(route.size()), 1U}};
      req.reference = {route.data(), static_cast<int>(route.size()), 1U};
      req.identity = {1U, 2U};
      req.clock = {1.0, false, nav_kernel::PlanClockMode::Steady};
      req.environment.collision = inflated.view(1.0, 2U);
      const auto rawView = measured.view(1.0, 2U);
      req.environment.collision.measuredOccupiedStorage =
          std::make_shared<const std::vector<std::uint8_t>>(
              rawView.inflatedBits, rawView.inflatedBits + rawView.inflatedBytes);

      nav_kernel::local::scan::Backend backend(params);
      LocalPlan plan;
      for (int tick = 0; tick < 10 && !plan.ready(); ++tick) {
        req.clock.timestampS += 0.01;
        plan = backend.tick(req);
      }
      ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << " / "
                                << backend.debugSnapshot().scanAttempt.reason;
      const auto [minTan, minExec] = minExecCylinderClearance(
          nav_kernel::SplineView(*plan.spline()), req.robot.pose.yaw, rackDist);
      EXPECT_GE(minTan, 0.50);
      EXPECT_GE(minExec, 0.48);
    }
  }

  // 3. Narrow 1.0m corridor (walls at y = +-0.50m, 0.10m gap per side):
  // opposing soft walls must remain feasible and center the trajectory.
  {
    const LocalPlannerParams params = makeParams();
    CollisionBitmap inflated({-1.0, -1.5, 0.0}, {4.5, 1.5, 1.5}, 0.05);
    CollisionBitmap measured({-1.0, -1.5, 0.0}, {4.5, 1.5, 1.5}, 0.05);
    std::vector<float> pts;
    for (double z = 0.225; z <= 0.875; z += 0.05) {
      for (double x = -0.5; x <= 4.0; x += 0.05) {
        pts.push_back(static_cast<float>(x));
        pts.push_back(0.525F);
        pts.push_back(static_cast<float>(z));
        pts.push_back(static_cast<float>(x));
        pts.push_back(-0.525F);
        pts.push_back(static_cast<float>(z));
      }
    }
    measured.occupyPoints(pts);
    inflated.occupyInflated(pts, 0.40, 0.35, 0.25);

    std::vector<Vec3> route{{0.0, 0.05, 0.45}, {3.0, 0.05, 0.45}};
    LocalPlanRequest req;
    req.robot.pose = {{0.0, 0.05, 0.45}, 0.0};
    req.robot.kinematics.valid = true;
    req.robot.kinematics.linearVelocity = {0.5, 0.0, 0.0};
    req.objective = RouteTarget{{route.data(), static_cast<int>(route.size()), 1U}};
    req.reference = {route.data(), static_cast<int>(route.size()), 1U};
    req.identity = {1U, 2U};
    req.clock = {1.0, false, nav_kernel::PlanClockMode::Steady};
    req.environment.collision = inflated.view(1.0, 2U);
    const auto rawView = measured.view(1.0, 2U);
    req.environment.collision.measuredOccupiedStorage =
        std::make_shared<const std::vector<std::uint8_t>>(
            rawView.inflatedBits, rawView.inflatedBits + rawView.inflatedBytes);

    nav_kernel::local::scan::Backend backend(params);
    LocalPlan plan;
    for (int tick = 0; tick < 10 && !plan.ready(); ++tick) {
      req.clock.timestampS += 0.01;
      plan = backend.tick(req);
    }
    ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << " / "
                              << backend.debugSnapshot().scanAttempt.reason;
    const nav_kernel::SplineView spline(*plan.spline());
    const Vec3 mid = spline.position(spline.duration() * 0.5);
    EXPECT_LT(std::abs(mid.y), 0.03);
  }

  // 4. 3D vertical band filtering: overhead and below-floor obstacles outside
  // [-bodyClearanceBelow, +bodyClearanceAbove] must produce zero hits.
  {
    const LocalPlannerParams params = makeParams();
    CollisionBitmap inflated({-2.0, -2.0, 0.0}, {2.0, 2.0, 1.8}, 0.05);
    CollisionBitmap measured({-2.0, -2.0, 0.0}, {2.0, 2.0, 1.8}, 0.05);
    // Robot at z = 0.45 -> vertical band [0.20, 0.80]. Place hits at z = 0.05 and z = 1.25.
    measured.occupyPoints({0.25F, 0.35F, 0.05F, 0.25F, 0.35F, 1.25F});
    LocalPlanRequest req;
    req.robot.pose = {{0.0, 0.0, 0.45}, 0.0};
    req.clock = {1.0, false, nav_kernel::PlanClockMode::Steady};
    req.environment.collision = inflated.view(1.0, 2U);
    const auto rawView = measured.view(1.0, 2U);
    req.environment.collision.measuredOccupiedStorage =
        std::make_shared<const std::vector<std::uint8_t>>(
            rawView.inflatedBits, rawView.inflatedBits + rawView.inflatedBytes);
    const nav_kernel::local::scan::Grid grid(params, req);
    std::array<nav_kernel::local::scan::Grid::ClearanceSample, 4> hits{};
    EXPECT_EQ(grid.measuredClearanceHits({0.0, 0.0, 0.45}, 0.0, 0.20, hits), 0);
  }

  // 5. Analytic 3D no-go AABB clearance contributes soft repulsion even without
  // measuredOccupiedStorage, while respecting the 3D vertical body band.
  {
    const LocalPlannerParams params = makeParams();
    CollisionBitmap inflated({-2.0, -2.0, 0.0}, {3.0, 3.0, 1.8}, 0.05);
    LocalPlanRequest req;
    req.robot.pose = {{0.0, 0.0, 0.45}, 0.0};
    req.clock = {1.0, false, nav_kernel::PlanClockMode::Steady};
    req.environment.collision = inflated.view(1.0, 2U);
    req.environment.no_go_regions =
        std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(
            std::vector<lingtu::maps::NoGoRegion>{
                {"glass_wall", {0.25, 0.50, 0.10}, {2.0, 1.0, 1.20}}});
    const nav_kernel::local::scan::Grid grid(params, req);
    std::array<nav_kernel::local::scan::Grid::ClearanceSample, 4> hits{};
    const int count = grid.measuredClearanceHits({0.0, 0.0, 0.45}, 0.0, 0.20, hits);
    ASSERT_EQ(count, 1);
    EXPECT_NEAR(hits[0].distanceM, 0.10, 1e-6);
    EXPECT_NEAR(hits[0].normalX, 0.0, 1e-6);
    EXPECT_NEAR(hits[0].normalY, -1.0, 1e-6);

    req.environment.no_go_regions =
        std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(
            std::vector<lingtu::maps::NoGoRegion>{
                {"overhead_keepout", {0.25, 0.50, 1.10}, {2.0, 1.0, 1.60}}});
    const nav_kernel::local::scan::Grid overheadGrid(params, req);
    EXPECT_EQ(overheadGrid.measuredClearanceHits({0.0, 0.0, 0.45}, 0.0, 0.20, hits), 0);
  }
}

// Reproduces the south tip of recovery_trap_left: A*-guided hairpin detour
// must receive measured 3D + preview-yaw clearance on collision-free points.
TEST(ScanMeasuredClearance, HairpinCornerDetour) {
  LocalPlannerParams params;
  params.backend = LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderRadius = 0.40;
  params.scan.cylinderOffset = 0.25;
  params.scan.bodyClearanceBelow = 0.25;
  params.scan.bodyClearanceAbove = 0.35;
  params.scan.maxVelocity = 1.0;
  params.scan.maxAcceleration = 1.0;
  params.scan.planningHorizon = 3.5;
  params.scan.collisionDistance = 0.20;

  CollisionBitmap inflated({-3.0, -2.5, 0.0}, {3.0, 4.5, 1.5}, 0.05);
  CollisionBitmap measured({-3.0, -2.5, 0.0}, {3.0, 4.5, 1.5}, 0.05);
  std::vector<float> pts;
  for (double z = 0.175; z <= 1.075; z += 0.05) {
    for (double y = 0.025; y <= 3.325 + 1e-6; y += 0.05) {
      for (double x = -0.075; x <= 0.025 + 1e-6; x += 0.05) {
        pts.push_back(static_cast<float>(x));
        pts.push_back(static_cast<float>(y));
        pts.push_back(static_cast<float>(z));
      }
    }
  }
  measured.occupyPoints(pts);
  inflated.occupyInflated(pts, 0.40, 0.35, 0.25);

  std::vector<Vec3> route{{1.30, 0.97, 0.45}, {-0.90, 2.20, 0.45}};
  LocalPlanRequest req;
  req.robot.pose = {{1.30, 0.97, 0.45}, -2.45};
  req.robot.kinematics.valid = true;
  req.robot.kinematics.linearVelocity = {-0.58, -0.48, 0.0};
  req.objective = RouteTarget{{route.data(), static_cast<int>(route.size()), 1U}};
  req.reference = {route.data(), static_cast<int>(route.size()), 1U};
  req.identity = {1U, 2U};
  req.clock = {1.0, false, nav_kernel::PlanClockMode::Steady};
  req.environment.collision = inflated.view(1.0, 2U);
  const auto rawView = measured.view(1.0, 2U);
  req.environment.collision.measuredOccupiedStorage =
      std::make_shared<const std::vector<std::uint8_t>>(
          rawView.inflatedBits, rawView.inflatedBits + rawView.inflatedBytes);

  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 10 && !plan.ready(); ++tick) {
    req.clock.timestampS += 0.01;
    plan = backend.tick(req);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << " / "
                            << backend.debugSnapshot().scanAttempt.reason;

  const auto wallDist = [](double x, double y) {
    const double dx = std::max({-0.10 - x, 0.0, x - 0.05});
    const double dy = std::max({0.0 - y, 0.0, y - 3.35});
    return std::hypot(dx, dy);
  };
  const nav_kernel::SplineView spline(*plan.spline());
  double minTan = std::numeric_limits<double>::infinity();
  double minExec = std::numeric_limits<double>::infinity();
  double minTanT = 0.0;
  double minExecT = 0.0;
  Vec3 minTanPos{};
  Vec3 minExecPos{};
  double bodyYaw = req.robot.pose.yaw;
  constexpr double dt = 0.01;
  const double dur = spline.duration();
  for (double t = 0.0; t <= dur; t += dt) {
    const Vec3 p = spline.position(t);
    const Vec3 v = spline.velocity(t);
    const Vec3 pf = spline.position(std::min(dur, t + 0.8));
    const double dfx = pf.x - p.x;
    const double dfy = pf.y - p.y;
    const double tanYaw = std::hypot(v.x, v.y) > 0.03 ? std::atan2(v.y, v.x) : bodyYaw;
    const double desYaw = std::hypot(dfx, dfy) > 0.03 ? std::atan2(dfy, dfx) : tanYaw;
    const double yawErr = std::atan2(std::sin(desYaw - bodyYaw), std::cos(desYaw - bodyYaw));
    const double wz = std::clamp(1.5 * yawErr, -0.8, 0.8);
    bodyYaw = std::atan2(std::sin(bodyYaw + wz * dt), std::cos(bodyYaw + wz * dt));
    const auto cylDist = [&](double yw) {
      const double c = std::cos(yw);
      const double s = std::sin(yw);
      return std::min(wallDist(p.x + 0.25 * c, p.y + 0.25 * s),
                      wallDist(p.x - 0.25 * c, p.y - 0.25 * s));
    };
    const double dTan = cylDist(tanYaw);
    if (dTan < minTan) {
      minTan = dTan;
      minTanT = t;
      minTanPos = p;
    }
    const double dExec = cylDist(bodyYaw);
    if (dExec < minExec) {
      minExec = dExec;
      minExecT = t;
      minExecPos = p;
    }
  }
  EXPECT_GE(minTan, 0.48) << "minTanT=" << minTanT << " pos=(" << minTanPos.x << "," << minTanPos.y
                          << ") dur=" << dur;
  EXPECT_GE(minExec, 0.45) << "minExecT=" << minExecT << " pos=(" << minExecPos.x << ","
                           << minExecPos.y << ") dur=" << dur;
}

TEST(ScanRouteContinuity, VerticalOffsetIgnoresPlanarSeparation) {
  RequestFixture fixture({{0.0, 0.0, 0.435}, {3.0, 0.0, 1.435}});
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  auto params = scanParams();
  params.scan.controlPointSpacing = 0.2;
  params.scan.voxelResolution = 0.1;
  params.scan.replanDistance = 2.0;
  params.scan.noReplanDistance = 0.2;
  params.scan.planningHorizon = 5.0;
  params.scan.maxVelocity = 0.5;
  params.scan.maxAcceleration = 0.5;
  nav_kernel::local::scan::Backend backend(params);

  fixture.request.clock.timestampS = 1.0;
  LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const auto initial = *plan.spline();
  const nav_kernel::SplineView view(initial);
  const double elapsed = 0.5;
  ASSERT_GT(view.duration(), elapsed + 1.0);

  nav_kernel::local::scan::ExecutionFeedback execution{
      initial.startTimeS + elapsed, initial.trajectoryId, initial.startTimeS, false};
  backend.setExecutionFeedback([&execution] { return execution; });
  const Vec3 expected = view.position(elapsed);

  // Z-only offset exceeding ctrl_pt_dist (0.20 m) while planar XY error stays
  // small (0.02 m) must reuse the executing spline instead of replanning.
  fixture.request.clock.timestampS = execution.nowS;
  fixture.request.robot.pose.position = {expected.x - 0.02, expected.y, expected.z - 0.28};
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = view.velocity(elapsed);
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  EXPECT_EQ(plan.spline()->trajectoryId, initial.trajectoryId);
  EXPECT_TRUE(backend.debugSnapshot().continuityReused);

  // Planar XY separation exceeding ctrl_pt_dist (0.20 m) still triggers replan.
  fixture.request.robot.pose.position = {expected.x - 0.30, expected.y, expected.z};
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  EXPECT_GT(plan.spline()->trajectoryId, initial.trajectoryId);
  EXPECT_FALSE(backend.debugSnapshot().continuityReused);
}

TEST(ScanRouteContinuity, ShortensClearedDetour) {
  RequestFixture fixture({{0.0, 0.0, 0.45}, {4.0, 0.0, 0.45}}, 0.05);
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  // Block direct corridor at x in [1.7, 2.3], y in [-0.55, +0.30] so SCAN detours to +Y.
  fixture.bitmap.occupyInflated({2.0F, -0.15F, 0.45F}, 0.55, 0.25, 0.25);
  fixture.refreshCollision(1U);

  auto params = scanParams();
  params.scan.voxelResolution = 0.05;
  params.scan.controlPointSpacing = 0.20;
  params.scan.replanDistance = 1.0;
  params.scan.noReplanDistance = 0.10;
  params.scan.planningHorizon = 5.0;
  params.scan.maxVelocity = 0.8;
  params.scan.maxAcceleration = 0.8;
  nav_kernel::local::scan::Backend backend(params);

  fixture.request.clock.timestampS = 1.0;
  LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const auto initial = *plan.spline();
  const nav_kernel::SplineView initialView(initial);
  const auto maxLatDev = [](const nav_kernel::SplineView &view, double beginS) {
    double maxY = 0.0;
    for (double t = beginS; t <= view.duration(); t += 0.05) {
      maxY = std::max(maxY, std::abs(view.position(t).y));
    }
    return maxY;
  };
  ASSERT_GT(maxLatDev(initialView, 0.0), 0.35);

  // Advance ~0.45 m while the obstacle still blocks the reference corridor: tail must be retained.
  double blockedElapsed = 0.0;
  for (double t = 0.1; t < initialView.duration(); t += 0.05) {
    if (std::hypot(initialView.position(t).x - initialView.position(0.0).x,
                   initialView.position(t).y - initialView.position(0.0).y) >= 0.45) {
      blockedElapsed = t;
      break;
    }
  }
  ASSERT_GT(blockedElapsed, 0.0);
  nav_kernel::local::scan::ExecutionFeedback execution{
      initial.startTimeS + blockedElapsed, initial.trajectoryId, initial.startTimeS, false};
  backend.setExecutionFeedback([&execution] { return execution; });
  fixture.request.clock.timestampS = execution.nowS;
  fixture.request.robot.pose.position = initialView.position(blockedElapsed);
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = initialView.velocity(blockedElapsed);
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  EXPECT_EQ(plan.spline()->trajectoryId, initial.trajectoryId);
  EXPECT_TRUE(backend.debugSnapshot().continuityReused);

  // Clear the dynamic obstacle from the reference corridor and step slightly forward (< 1.0 m):
  // SCAN must unlock the wide detour tail and shorten toward the straight reference.
  fixture.bitmap = lingtu::nav::tests::CollisionBitmap({-5.0, -5.0, -1.0}, {5.0, 5.0, 2.0}, 0.05);
  fixture.request.clock.timestampS += 0.05;
  execution.nowS = fixture.request.clock.timestampS;
  fixture.refreshCollision(2U);
  const double clearedElapsed = blockedElapsed + 0.05;
  fixture.request.robot.pose.position = initialView.position(clearedElapsed);
  fixture.request.robot.kinematics.linearVelocity = initialView.velocity(clearedElapsed);
  plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  EXPECT_GT(plan.spline()->trajectoryId, initial.trajectoryId);
  EXPECT_FALSE(backend.debugSnapshot().continuityReused);
  const nav_kernel::SplineView shortenedView(*plan.spline());
  EXPECT_LT(maxLatDev(shortenedView, 0.0), maxLatDev(initialView, clearedElapsed) - 0.15);
}

// Reproduces a fine-grid (0.05 m) wall extending > 2.5 m past (in + out)/2 so
// only a full 10 m XY A* pool reaches the south exit inside the local map.
TEST(ScanDynAStar, ScalesPoolAtFineGrid) {
  using namespace nav_kernel::local::scan::upstream;
  RequestFixture fixture({{1.2, -2.5, 0.45}, {-1.2, 2.9, 0.45}}, 0.05);
  for (double z = 0.175; z <= 0.825; z += 0.05) {
    for (int iy = 47; iy <= 199; ++iy) {
      const double y = -5.0 + (iy + 0.5) * 0.05;
      for (int ix = 97; ix <= 102; ++ix) {
        const double x = -5.0 + (ix + 0.5) * 0.05;
        fixture.bitmap.occupy({static_cast<float>(x), static_cast<float>(y),
                               static_cast<float>(z)});
      }
    }
  }
  fixture.refreshCollision(1U);

  auto params = scanParams();
  params.scan.voxelResolution = 0.05;
  params.scan.controlPointSpacing = 0.20;
  params.scan.planningHorizon = 7.0;
  params.scan.smoothWeight = 1.0;
  params.scan.collisionWeight = 1.0;
  params.scan.feasibilityWeight = 0.1;
  params.scan.fitnessWeight = 1.0;
  params.scan.collisionDistance = 0.20;
  params.scan.maxVelocity = 1.2;
  params.scan.maxAcceleration = 1.0;
  fixture.request.robot.pose.yaw = -2.8;

  const nav_kernel::local::scan::Grid grid(params, fixture.request);
  ASSERT_TRUE(grid.valid()) << grid.reason();
  {
    auto map = std::make_shared<GridMap>(grid);
    AStar smallPool;
    smallPool.initGridMap(map, {100, 100, 100});
    EXPECT_EQ(smallPool.search(0.05, {0.25, -0.25, 0.45}, {-0.25, 0.65, 0.45}),
              AStarResult::SearchError);
  }

  nav_kernel::local::scan::Backend backend(params);
  LocalPlan plan;
  for (int tick = 0; tick < 20 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS += 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason << ": "
                            << backend.debugSnapshot().scanAttempt.reason;
  double minY = std::numeric_limits<double>::infinity();
  for (const Vec3 &pt : plan.previewPath()) {
    minY = std::min(minY, pt.y);
  }
  EXPECT_LT(minY, -2.65);
  const auto &path = plan.previewPath();
  for (std::size_t i = 1; i < path.size(); ++i) {
    const double yaw = std::atan2(path[i].y - path[i - 1].y,
                                  path[i].x - path[i - 1].x);
    EXPECT_EQ(grid.inflatedOccupancy(path[i], yaw), 0);
  }
}

// Stops immediately when A* adds zero guides instead of burning 21 restarts.
TEST(ScanReboundInitialization, StopsWhenNoGuideFound) {
  using namespace nav_kernel::local::scan::upstream;
  RequestFixture fixture({{-1.0, 0.0, 0.5}, {2.0, 0.0, 0.5}}, 0.1);
  for (double z = 0.15; z <= 0.851; z += 0.1) {
    for (int iy = 0; iy < 100; ++iy) {
      const double y = -5.0 + (iy + 0.5) * 0.1;
      for (double x = 0.35; x <= 0.651; x += 0.1) {
        fixture.bitmap.occupy({static_cast<float>(x), static_cast<float>(y),
                               static_cast<float>(z)});
      }
    }
  }
  fixture.refreshCollision(1U);

  nav_kernel::local::scan::Grid grid(scanParams(), fixture.request);
  ASSERT_EQ(grid.inflatedOccupancy({0.5, 0.0, 0.5}, 0.0), 1);
  const auto map = std::make_shared<GridMap>(grid);
  BsplineOptimizer optimizer;
  BsplineOptimizerParams params;
  params.lambda_smooth = params.lambda_collision = params.lambda_fitness = 1.0;
  params.lambda_feasibility = 0.1;
  params.dist0 = 0.2;
  params.max_vel = params.max_acc = 5.0;
  optimizer.setParam(params);
  optimizer.setEnvironment(map);
  optimizer.a_star_ = std::make_shared<AStar>();
  optimizer.a_star_->initGridMap(map, {100, 100, 10});

  Eigen::MatrixXd controls(3, 16);
  for (int i = 0; i < controls.cols(); ++i) {
    controls.col(i) = Eigen::Vector3d{-1.0 + 0.2 * i, 0.0, 0.5};
  }
  controls(1, 7) = 0.4;
  controls(1, 8) = 0.4;
  optimizer.initControlPoints(controls, true);
  EXPECT_FALSE(optimizer.BsplineOptimizeTrajRebound(controls, 0.2));
  EXPECT_EQ(optimizer.optimizationDebug().reason, "a_star_search_failed");
}

// Withdraws a frozen wall-piercing spline instead of unfreezing into the wall.
TEST(ScanBackend, FrozenSplineDropsOnWall) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {4.0, 0.0, 0.5}}, 0.1);
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  auto params = scanParams();
  params.scan.voxelResolution = 0.1;
  params.scan.controlPointSpacing = 0.2;
  params.scan.planningHorizon = 5.0;
  params.scan.replanDistance = 2.0;
  params.scan.maxVelocity = 0.8;
  params.scan.maxAcceleration = 0.8;

  nav_kernel::local::scan::ExecutionFeedback execution{1.0, 0, 0.0, true};
  nav_kernel::local::scan::Backend backend(params);
  backend.setExecutionFeedback([&execution] { return execution; });

  fixture.request.clock.timestampS = execution.nowS;
  LocalPlan plan = backend.tick(fixture.request);
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const auto initial = *plan.spline();
  const nav_kernel::SplineView view(initial);
  ASSERT_GT(view.duration(), 2.5);
  ASSERT_LT(1.5, view.duration() * 2.0 / 3.0);

  execution.trajectoryId = initial.trajectoryId;
  execution.startTimeS = initial.startTimeS;
  execution.nowS = 1.05;
  execution.frozen = true;
  fixture.request.clock.timestampS = execution.nowS;
  // Sealed wall beyond kEmergencyTimeS (1.0 s) on the frozen trajectory.
  const double wallX = view.position(1.5).x;
  for (double z = 0.15; z <= 0.851; z += 0.1) {
    for (double y = -4.95; y <= 4.951; y += 0.1) {
      for (double x = wallX - 0.15; x <= wallX + 0.151; x += 0.1) {
        fixture.bitmap.occupy({static_cast<float>(x), static_cast<float>(y),
                               static_cast<float>(z)});
      }
    }
  }
  fixture.refreshCollision(2U);

  const LocalPlan checked = backend.checkCollision(fixture.request);
  EXPECT_FALSE(checked.ready());
  EXPECT_EQ(checked.status(), nav_kernel::LocalPlanStatus::Blocked);
  EXPECT_EQ(backend.debugSnapshot().searchReason, "aegis_init_failed");
}

// Verifies 2D OR-projected bitmask clearance matches direct 3D voxel scans bit-for-bit
// across non-multiple-of-64 grid sizes, unaligned plane bit offsets, and >4 Z bands.
TEST(ScanMeasuredClearance, BandBitmaskMatchesDirect3DScan) {
  struct GridShape {
    int sx, sy, sz;
  };
  for (const GridShape shape : {GridShape{9, 7, 11}, GridShape{17, 19, 15}, GridShape{37, 41, 18}}) {
    SCOPED_TRACE(std::to_string(shape.sx) + "x" + std::to_string(shape.sy) + "x" +
                 std::to_string(shape.sz));
    const double res = 0.05;
    const Vec3 aabbMin{-0.5 * shape.sx * res, -0.5 * shape.sy * res, 0.0};
    const Vec3 aabbMax{0.5 * shape.sx * res, 0.5 * shape.sy * res, shape.sz * res};
    const std::size_t planeBits =
        static_cast<std::size_t>(shape.sx) * static_cast<std::size_t>(shape.sy);
    const std::size_t totalCells = planeBits * static_cast<std::size_t>(shape.sz);
    const std::size_t totalBytes = (totalCells + 7U) / 8U;

    auto inflated = std::make_shared<std::vector<std::uint8_t>>(totalBytes, 0U);
    auto measured = std::make_shared<std::vector<std::uint8_t>>(totalBytes, 0U);
    std::uint64_t rng = 0x9e3779b97f4a7c15ULL ^ (static_cast<std::uint64_t>(shape.sx) << 16U) ^
                        static_cast<std::uint64_t>(shape.sy);
    const auto nextRand = [&rng]() {
      rng ^= rng << 13U;
      rng ^= rng >> 7U;
      rng ^= rng << 17U;
      return rng;
    };
    // Populate sparse measured voxels across every Z plane (including z = 0 and z = sz - 1).
    for (int z = 0; z < shape.sz; ++z) {
      for (int y = 0; y < shape.sy; ++y) {
        for (int x = 0; x < shape.sx; ++x) {
          if ((nextRand() % 37U) == 0U) {
            const std::size_t lin =
                static_cast<std::size_t>(z) * planeBits +
                static_cast<std::size_t>(y) * static_cast<std::size_t>(shape.sx) +
                static_cast<std::size_t>(x);
            (*measured)[lin >> 3U] |= static_cast<std::uint8_t>(1U << (lin & 7U));
          }
        }
      }
    }

    LocalPlannerParams params;
    params.backend = LocalPlannerBackend::Scan;
    params.checkObstacle = true;
    params.scan.voxelResolution = res;
    params.scan.cylinderRadius = 0.12;
    params.scan.cylinderOffset = 0.08;
    params.scan.bodyClearanceBelow = 0.07;
    params.scan.bodyClearanceAbove = 0.12;

    LocalPlanRequest req;
    req.robot.pose = {{0.0, 0.0, 0.25}, 0.0};
    req.clock = {1.0, false, nav_kernel::PlanClockMode::Steady};
    auto &col = req.environment.collision;
    col.inflatedStorage = inflated;
    col.inflatedBits = inflated->data();
    col.inflatedBytes = inflated->size();
    col.measuredOccupiedStorage = measured;
    col.sizeX = shape.sx;
    col.sizeY = shape.sy;
    col.sizeZ = shape.sz;
    col.resolution = res;
    col.aabbMin = aabbMin;
    col.aabbMax = aabbMax;
    col.gridFromPlanningYaw = 0.31;
    col.gridFromPlanningTranslation = {0.02, -0.03, 0.01};
    col.generation = 1U;
    col.resetEpoch = 1U;
    col.observationSequence = 1U;

    const nav_kernel::local::scan::Grid grid(params, req);
    ASSERT_TRUE(grid.valid()) << grid.reason();

    const double clearanceM = 0.16;
    const double searchR = params.scan.cylinderRadius + clearanceM;
    const double searchRSq = searchR * searchR;
    const double halfRes = 0.5 * res;
    const double gc = std::cos(col.gridFromPlanningYaw);
    const double gs = std::sin(col.gridFromPlanningYaw);

    auto direct3D = [&](const Vec3 &center, double yaw,
                        std::array<nav_kernel::local::scan::Grid::ClearanceSample, 4> &outHits) {
      const Vec3 gCenter{
          col.gridFromPlanningTranslation.x + gc * center.x - gs * center.y,
          col.gridFromPlanningTranslation.y + gs * center.x + gc * center.y,
          col.gridFromPlanningTranslation.z + center.z,
      };
      const double gYaw = yaw + col.gridFromPlanningYaw;
      const double ox = params.scan.cylinderOffset * std::cos(gYaw);
      const double oy = params.scan.cylinderOffset * std::sin(gYaw);
      struct Oct {
        double distSq{std::numeric_limits<double>::infinity()};
        double rx{0.0}, ry{0.0};
      };
      int count = 0;
      for (const double sign : {1.0, -1.0}) {
        const Vec3 cyl{gCenter.x + sign * ox, gCenter.y + sign * oy, gCenter.z};
        std::array<Oct, 8> octs{};
        bool inside = false;
        const nav_kernel::local::GridAxis axisX(aabbMin.x, res);
        const nav_kernel::local::GridAxis axisY(aabbMin.y, res);
        const nav_kernel::local::GridAxis axisZ(aabbMin.z, res);
        const int x0 = std::max<int>(0, static_cast<int>(axisX.index(cyl.x - searchR)));
        const int x1 = std::min<int>(shape.sx - 1,
                                     static_cast<int>(axisX.index(cyl.x + searchR)));
        const int y0 = std::max<int>(0, static_cast<int>(axisY.index(cyl.y - searchR)));
        const int y1 = std::min<int>(shape.sy - 1,
                                     static_cast<int>(axisY.index(cyl.y + searchR)));
        const int z0 = std::max<int>(
            0, static_cast<int>(axisZ.index(cyl.z - params.scan.bodyClearanceBelow - halfRes)));
        const int z1 = std::min<int>(
            shape.sz - 1,
            static_cast<int>(axisZ.index(cyl.z + params.scan.bodyClearanceAbove + halfRes)));
        for (int z = z0; z <= z1 && !inside; ++z) {
          for (int y = y0; y <= y1 && !inside; ++y) {
            const double vy = aabbMin.y + (y + 0.5) * res;
            const double ry = cyl.y - std::clamp(cyl.y, vy - halfRes, vy + halfRes);
            const double rySq = ry * ry;
            if (rySq >= searchRSq) continue;
            for (int x = x0; x <= x1; ++x) {
              const std::size_t lin =
                  static_cast<std::size_t>(z) * planeBits +
                  static_cast<std::size_t>(y) * static_cast<std::size_t>(shape.sx) +
                  static_cast<std::size_t>(x);
              if (((*measured)[lin >> 3U] & static_cast<std::uint8_t>(1U << (lin & 7U))) == 0U)
                continue;
              const double vx = aabbMin.x + (x + 0.5) * res;
              const double rx = cyl.x - std::clamp(cyl.x, vx - halfRes, vx + halfRes);
              const double distSq = rx * rx + rySq;
              if (distSq <= 1e-12) {
                inside = true;
                break;
              }
              if (distSq < searchRSq) {
                const int oct = (ry < 0.0 ? 4 : 0) | (rx < 0.0 ? 2 : 0) |
                                (std::abs(ry) > std::abs(rx) ? 1 : 0);
                if (distSq < octs[static_cast<std::size_t>(oct)].distSq) {
                  octs[static_cast<std::size_t>(oct)] = {distSq, rx, ry};
                }
              }
            }
          }
        }
        if (inside) continue;
        int best1 = -1;
        double best1Sq = std::numeric_limits<double>::infinity();
        for (int k = 0; k < 8; ++k) {
          if (octs[static_cast<std::size_t>(k)].distSq < best1Sq) {
            best1Sq = octs[static_cast<std::size_t>(k)].distSq;
            best1 = k;
          }
        }
        if (best1 >= 0) {
          const auto &h1 = octs[static_cast<std::size_t>(best1)];
          const double d1 = std::sqrt(h1.distSq);
          const double nx1 = h1.rx / d1, ny1 = h1.ry / d1;
          outHits[static_cast<std::size_t>(count++)] = {
              d1 - params.scan.cylinderRadius, gc * nx1 + gs * ny1, -gs * nx1 + gc * ny1};
          int best2 = -1;
          double best2Sq = std::numeric_limits<double>::infinity();
          for (int k = 0; k < 8; ++k) {
            if (k == best1) continue;
            const auto &hk = octs[static_cast<std::size_t>(k)];
            if (!std::isfinite(hk.distSq) || hk.distSq >= best2Sq) continue;
            if (hk.rx * nx1 + hk.ry * ny1 <= 1e-6) {
              best2Sq = hk.distSq;
              best2 = k;
            }
          }
          if (best2 >= 0) {
            const auto &h2 = octs[static_cast<std::size_t>(best2)];
            const double d2 = std::sqrt(h2.distSq);
            const double nx2 = h2.rx / d2, ny2 = h2.ry / d2;
            outHits[static_cast<std::size_t>(count++)] = {
                d2 - params.scan.cylinderRadius, gc * nx2 + gs * ny2, -gs * nx2 + gc * ny2};
          }
        }
      }
      return count;
    };

    // Query > 4 distinct Z bands (exercises cache misses, hits, and ring eviction)
    // including bands touching z = 0 and z = shape.sz - 1.
    for (int zi = 1; zi < shape.sz - 1; ++zi) {
      const double z = aabbMin.z + (zi + 0.37) * res - col.gridFromPlanningTranslation.z;
      for (int qi = 0; qi < 6; ++qi) {
        const Vec3 center{-0.05 + 0.02 * qi, -0.04 + 0.015 * (qi % 3), z};
        const double yaw = 0.45 * qi;
        std::array<nav_kernel::local::scan::Grid::ClearanceSample, 4> fastHits{};
        std::array<nav_kernel::local::scan::Grid::ClearanceSample, 4> refHits{};
        const int fastCount = grid.measuredClearanceHits(center, yaw, clearanceM, fastHits);
        const int refCount = direct3D(center, yaw, refHits);
        ASSERT_EQ(fastCount, refCount) << "zi=" << zi << " qi=" << qi;
        for (int h = 0; h < fastCount; ++h) {
          EXPECT_NEAR(fastHits[static_cast<std::size_t>(h)].distanceM,
                      refHits[static_cast<std::size_t>(h)].distanceM, 1e-12);
          EXPECT_NEAR(fastHits[static_cast<std::size_t>(h)].normalX,
                      refHits[static_cast<std::size_t>(h)].normalX, 1e-12);
          EXPECT_NEAR(fastHits[static_cast<std::size_t>(h)].normalY,
                      refHits[static_cast<std::size_t>(h)].normalY, 1e-12);
        }
      }
    }
  }
}

// Verifies O(N) width-3 banded Givens QR matches dense ColPivHouseholderQR to < 1e-11
// across N = 4..100 and interval = 0.05, 0.2, 1.0, and satisfies cubic B-spline derivatives.
TEST(ScanBsplineParameterization, BandedGivensQrMatchesDenseAcrossCounts) {
  using nav_kernel::local::scan::upstream::UniformBspline;
  for (const int count : {4, 7, 15, 40, 100}) {
    for (const double interval : {0.05, 0.2, 1.0}) {
      SCOPED_TRACE("count=" + std::to_string(count) + ",dt=" + std::to_string(interval));
      Eigen::MatrixXd collocation = Eigen::MatrixXd::Zero(count + 4, count + 2);
      Eigen::MatrixXd observations(count + 4, 3);
      std::vector<Eigen::Vector3d> points;
      points.reserve(static_cast<std::size_t>(count));
      for (int i = 0; i < count; ++i) {
        const double t = i * interval;
        points.emplace_back(0.7 * t + 0.15 * std::sin(1.3 * t),
                            -0.4 * std::cos(0.9 * t) + 0.05 * t * t,
                            0.3 + 0.1 * std::sin(2.1 * t));
        observations.row(i) = points.back().transpose();
        collocation.block<1, 3>(i, i) << 1.0 / 6.0, 4.0 / 6.0, 1.0 / 6.0;
      }
      const std::vector<Eigen::Vector3d> derivatives{
          {0.85, 0.12, -0.05}, {0.42, -0.31, 0.08},
          {0.18, -0.22, 0.04}, {-0.14, 0.19, -0.06}};
      for (int end = 0; end < 2; ++end) {
        const int col = end * (count - 1);
        collocation.block<1, 3>(count + end, col) << -0.5 / interval, 0.0, 0.5 / interval;
        collocation.block<1, 3>(count + 2 + end, col)
            << 1.0 / (interval * interval), -2.0 / (interval * interval),
            1.0 / (interval * interval);
      }
      for (int i = 0; i < 4; ++i) {
        observations.row(count + i) = derivatives[static_cast<std::size_t>(i)].transpose();
      }
      const Eigen::MatrixXd dense = collocation.colPivHouseholderQr().solve(observations);
      Eigen::MatrixXd banded;
      UniformBspline::parameterizeToBspline(interval, points, derivatives, banded);
      ASSERT_EQ(banded.rows(), 3);
      ASSERT_EQ(banded.cols(), count + 2);
      ASSERT_TRUE(banded.allFinite());
      EXPECT_LE((banded.transpose() - dense).cwiseAbs().maxCoeff(), 1e-11);

      // Verify O(1) uniform and O(log N) lengthened evaluation parity.
      UniformBspline spline(banded, 3, interval);
      const double dur = spline.getTimeSum();
      EXPECT_LE((spline.evaluateDeBoorT3d(0.0) - spline.evaluateDeBoorT(0.0)).norm(), 1e-13);
      EXPECT_LE((spline.evaluateDeBoorT3d(0.5 * dur) - spline.evaluateDeBoorT(0.5 * dur)).norm(),
                1e-13);
      EXPECT_LE((spline.evaluateDeBoorT3d(dur) - spline.evaluateDeBoorT(dur)).norm(), 1e-13);
      if (count >= 15) {
        spline.lengthenTime(1.35);
        const double stretched = spline.getTimeSum();
        EXPECT_GT(stretched, dur);
        EXPECT_LE(
            (spline.evaluateDeBoorT3d(0.5 * stretched) - spline.evaluateDeBoorT(0.5 * stretched))
                .norm(),
            1e-13);
      }
    }
  }

  // Constant axes with zero derivatives must remain bit-for-bit exact so flat
  // trajectories on voxel faces never drift 1 ULP into the lower voxel layer.
  for (const double zConst : {0.35, 0.45, 0.50}) {
    SCOPED_TRACE(zConst);
    std::vector<Eigen::Vector3d> flatPts;
    flatPts.reserve(30U);
    for (int i = 0; i < 30; ++i) {
      flatPts.emplace_back(0.067 * i, 0.0, zConst);
    }
    const std::vector<Eigen::Vector3d> flatDeriv{
        {0.5, 0.0, 0.0}, {0.5, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}};
    Eigen::MatrixXd flatControls;
    UniformBspline::parameterizeToBspline(0.134, flatPts, flatDeriv, flatControls);
    ASSERT_EQ(flatControls.rows(), 3);
    ASSERT_EQ(flatControls.cols(), 32);
    for (int col = 0; col < flatControls.cols(); ++col) {
      EXPECT_EQ(flatControls(1, col), 0.0);
      EXPECT_EQ(flatControls(2, col), zConst);
    }
    UniformBspline flatSpline(flatControls, 3, 0.134);
    const double dur = flatSpline.getTimeSum();
    for (int i = 0; i <= 40; ++i) {
      const double t = dur * (static_cast<double>(i) / 40.0);
      EXPECT_EQ(flatSpline.evaluateDeBoorT3d(t).z(), zConst);
      EXPECT_EQ(flatSpline.evaluateDeBoorT(t).z(), zConst);
    }
    flatSpline.lengthenTime(1.35);
    const double stretched = flatSpline.getTimeSum();
    for (int i = 0; i <= 40; ++i) {
      const double t = stretched * (static_cast<double>(i) / 40.0);
      EXPECT_EQ(flatSpline.evaluateDeBoorT3d(t).z(), zConst);
      EXPECT_EQ(flatSpline.evaluateDeBoorT(t).z(), zConst);
    }
  }
}

// Verifies Terrain's immutable CSR index preserves exact multi-level surface fits,
// explains(), hitBoundsClear(), and race-free concurrent queries across threads.
TEST(ScanTerrainIndex, CsrIndexMatchesMultiLevelSurfaceFits) {
  namespace c = lingtu::nav::collision;
  std::vector<c::Aabb> hitBounds;
  for (int ix = -12; ix <= 12; ++ix) {
    for (int iy = -12; iy <= 12; ++iy) {
      const double x = (ix + 0.5) * 0.05;
      const double y = (iy + 0.5) * 0.05;
      const double zLow = 0.13 + 0.08 * x - 0.05 * y;
      const double zHigh = 1.63 - 0.04 * x + 0.06 * y;
      hitBounds.push_back({{x, y, zLow}, {0.0, 0.0, 0.0}});
      hitBounds.push_back({{x, y, zHigh}, {0.0, 0.0, 0.0}});
    }
  }
  const auto terrain = std::make_shared<const c::Terrain>(std::move(hitBounds), 0.05);
  const auto checkQueries = [&]() {
    const auto lower = terrain->surface({-0.025, 0.075, 0.125}, 0.15, 0.18);
    const auto upper = terrain->surface({-0.025, 0.075, 1.638}, 0.15, 0.18);
    ASSERT_TRUE(lower.has_value());
    ASSERT_TRUE(upper.has_value());
    EXPECT_NEAR(lower->heightAt(-0.025, 0.075), 0.13 + 0.08 * (-0.025) - 0.05 * 0.075, 1e-12);
    EXPECT_NEAR(upper->heightAt(-0.025, 0.075), 1.63 - 0.04 * (-0.025) + 0.06 * 0.075, 1e-12);
    EXPECT_LT(lower->rms_m, 1e-12);
    EXPECT_LT(upper->rms_m, 1e-12);
    EXPECT_FALSE(terrain->surface({-0.025, 0.075, 0.85}, 0.20, 0.18).has_value());

    const c::Aabb lowerCell{{0.025, 0.025, 0.125}, {0.025, 0.025, 0.025}};
    const c::Aabb upperCell{{0.025, 0.025, 1.625}, {0.025, 0.025, 0.025}};
    EXPECT_TRUE(terrain->explains(lowerCell, *lower));
    EXPECT_FALSE(terrain->explains(upperCell, *lower));
    EXPECT_TRUE(terrain->explains(upperCell, *upper));
    EXPECT_FALSE(terrain->explains(lowerCell, *upper));

    const auto classified = terrain->classificationSurface({0.025, -0.025, 0.133}, 0.15, 0.18);
    ASSERT_TRUE(classified.has_value());
    EXPECT_NEAR(classified->heightAt(0.025, -0.025), 0.13 + 0.08 * 0.025 + 0.05 * 0.025, 1e-12);

    c::Part probe;
    probe.shape = c::Shape::Box;
    probe.center = {0.025, 0.025, 0.145};
    probe.half_size = {0.01, 0.01, 0.005};
    const auto prepared = c::preparePart(probe, {}, 0.0, 0.0);
    EXPECT_TRUE(terrain->hitBoundsClear(prepared, lowerCell));
    probe.center.z = 0.13 + 0.08 * 0.025 - 0.05 * 0.025;
    EXPECT_FALSE(terrain->hitBoundsClear(c::preparePart(probe, {}, 0.0, 0.0), lowerCell));
  };

  // Run concurrently from 4 reader threads to verify race-free immutability.
  std::vector<std::thread> workers;
  workers.reserve(4U);
  for (int t = 0; t < 4; ++t) {
    workers.emplace_back(checkQueries);
  }
  for (auto &worker : workers) {
    worker.join();
  }
}

// Moving lateral detours skip blocked planar reference bends instead of
// snapping into the wall and stretching spline duration.
TEST(ScanReferenceSeed, SkipsBlockedDetourSeed) {
  using namespace nav_kernel::local::scan::upstream;
  const std::vector<Vec3> route{
      {2.10, -1.30, 0.45}, {0.52, -0.98, 0.45}, {0.33, -0.78, 0.45},
      {0.32, 2.21, 0.45},  {0.35, 2.57, 0.45}};
  RequestFixture fixture(route, 0.05);
  for (double z = 0.25; z <= 0.751; z += 0.05) {
    for (double y = -2.40; y <= 1.001; y += 0.05) {
      for (double x = 0.15; x <= 0.751; x += 0.05) {
        fixture.bitmap.occupy({static_cast<float>(x), static_cast<float>(y),
                               static_cast<float>(z)});
      }
    }
  }
  fixture.refreshCollision(1U);

  auto params = scanParams();
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderRadius = 0.32;
  params.scan.cylinderOffset = 0.23;
  params.scan.maxVelocity = 1.0;
  params.scan.maxAcceleration = 0.75;
  const nav_kernel::local::scan::Grid grid(params, fixture.request);
  ASSERT_TRUE(grid.valid()) << grid.reason();

  PlanParameters plan;
  plan.max_vel_ = 1.0;
  plan.max_acc_ = 0.75;
  plan.max_jerk_ = 4.0;
  plan.ctrl_pt_dist = 0.2;
  plan.planning_horizon_ = 5.0;
  plan.preserve_boundary_ = true;
  BsplineOptimizerParams optParams;
  optParams.lambda_smooth = 1.0;
  optParams.lambda_collision = 1.0;
  optParams.lambda_feasibility = 0.1;
  optParams.lambda_fitness = 1.0;
  optParams.dist0 = 0.2;
  optParams.max_vel = plan.max_vel_;
  optParams.max_acc = plan.max_acc_;

  SCANPlannerManager manager;
  manager.initPlanModules(plan, optParams, std::make_shared<GridMap>(grid));
  std::vector<Eigen::Vector3d> waypoints;
  for (std::size_t i = 1; i < route.size(); ++i) {
    waypoints.emplace_back(route[i].x, route[i].y, route[i].z);
  }
  const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
  ASSERT_TRUE(manager.planGlobalTrajWaypoints(
      {route[0].x, route[0].y, route[0].z}, zero, zero, waypoints, zero, zero,
      1.0));

  const Eigen::Vector3d start{-0.34, -1.75, 0.45};
  const Eigen::Vector3d startVel{-0.22, 0.82, 0.0};
  const Eigen::Vector3d target{0.33, 2.54, 0.45};
  const Eigen::Vector3d targetVel{0.08, 0.85, 0.0};
  ASSERT_TRUE(manager.reboundReplan(
      start, startVel, zero, target, targetVel, true, false, 2.0,
      std::pair<double, double>{0.0, manager.global_data_.global_duration_}))
      << manager.reboundDebug().stage << ':' << manager.reboundDebug().reason;

  const auto &pos = manager.local_data_.position_traj_;
  const auto vel = pos.getDerivative();
  const double duration = pos.getTimeSum();
  EXPECT_LT(duration, 6.5);
  double minSpeed = 1e9;
  double minTanDeg = 180.0;
  for (double t = 0.0; t <= duration; t += 0.05) {
    const Eigen::Vector3d v = vel.evaluateDeBoorT(std::min(t, duration));
    minSpeed = std::min(minSpeed, v.head<2>().norm());
    if (t <= 0.7 * duration) {
      minTanDeg = std::min(minTanDeg, std::atan2(v.y(), v.x()) * 180.0 / M_PI);
    }
  }
  EXPECT_GT(minSpeed, 0.55);
  EXPECT_GT(minTanDeg, 70.0);
}

// Random polynomial retries inside a U-pocket do not get overwritten by a
// wall-piercing static reference seed and escape around the open south end.
TEST(ScanReferenceSeed, RandomRetrySkipsRefSeed) {
  const std::vector<Vec3> route{
      {42.105, 6.197, 0.45}, {40.515, 6.517, 0.45}, {40.327, 6.724, 0.45},
      {40.315, 9.710, 0.45}, {40.345, 10.065, 0.45}, {42.100, 10.600, 0.45}};
  RequestFixture fixture(route, 0.05);
  CollisionBitmap bitmap({37.1, 1.6, -0.5}, {47.1, 11.6, 1.5}, 0.05);
  CollisionBitmap measured({37.1, 1.6, -0.5}, {47.1, 11.6, 1.5}, 0.05);
  std::vector<float> wallPts;
  const auto addBox = [&](double x0, double x1, double y0, double y1) {
    for (double z = 0.20; z <= 0.75 + 1e-6; z += 0.05) {
      for (double y = y0; y <= y1 + 1e-6; y += 0.05) {
        for (double x = x0; x <= x1 + 1e-6; x += 0.05) {
          wallPts.push_back(static_cast<float>(x));
          wallPts.push_back(static_cast<float>(y));
          wallPts.push_back(static_cast<float>(z));
        }
      }
    }
  };
  addBox(40.52, 43.68, 8.32, 8.48);
  addBox(40.52, 40.68, 5.12, 8.48);
  addBox(43.52, 43.68, 5.12, 8.48);
  measured.occupyPoints(wallPts);
  bitmap.occupyInflated(wallPts, 0.40, 0.25, 0.35);
  fixture.request.environment.collision = bitmap.view(10.0, 2U);
  const auto rawView = measured.view(10.0, 2U);
  fixture.request.environment.collision.measuredOccupiedStorage =
      std::make_shared<const std::vector<std::uint8_t>>(
          rawView.inflatedBits, rawView.inflatedBits + rawView.inflatedBytes);

  fixture.request.robot.pose = {{42.090, 6.220, 0.45}, 1.571};
  fixture.request.robot.kinematics.valid = true;
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  fixture.request.clock.timestampS = 10.0;
  fixture.request.clock.executionFrozen = true;
  fixture.request.maxLinearSpeedMps = 1.0;

  auto params = scanParams();
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderRadius = 0.40;
  params.scan.cylinderOffset = 0.25;
  params.scan.controlPointSpacing = 0.20;
  params.scan.planningHorizon = 5.0;
  params.scan.maxVelocity = 1.0;
  params.scan.maxAcceleration = 1.0;

  std::srand(1U);
  {
    const std::vector<Vec3> deadEndRoute{
        {42.100, 6.200, 0.45}, {42.100, 10.600, 0.45}};
    LocalPlanRequest deadReq = fixture.request;
    deadReq.objective = RouteTarget{
        {deadEndRoute.data(), static_cast<int>(deadEndRoute.size()), 1U}};
    deadReq.reference = {
        deadEndRoute.data(), static_cast<int>(deadEndRoute.size()), 1U};
    nav_kernel::local::scan::Backend deadBackend(params);
    for (int tick = 0; tick < 25; ++tick) {
      deadReq.clock.timestampS += 0.05;
      EXPECT_FALSE(deadBackend.tick(deadReq).ready()) << "tick=" << tick;
    }
  }
  for (double yaw : {1.571, 2.246}) {
    LocalPlanRequest escapeReq = fixture.request;
    escapeReq.robot.pose.yaw = yaw;
    nav_kernel::local::scan::Backend backend(params);
    LocalPlan plan;
    for (int tick = 0; tick < 15 && !plan.ready(); ++tick) {
      escapeReq.clock.timestampS += 0.05;
      plan = backend.tick(escapeReq);
    }
    ASSERT_TRUE(plan.ready())
        << "yaw=" << yaw << ' ' << backend.debugSnapshot().searchReason << ':'
        << backend.debugSnapshot().scanAttempt.reason << " at ("
        << backend.debugSnapshot().scanAttempt.collisionPosition.x << ", "
        << backend.debugSnapshot().scanAttempt.collisionPosition.y << ")";
  }
}

// Verifies 8-connected boundary bitmask + 3x3 center scan + outward row scan in
// measuredClearanceHits and measuredCylinderClearance (via beginClearanceDeparture)
// match direct full-band 3D reference bit-for-bit on solid racks, walls, corners,
// perimeter blobs, cylinder-inside-obstacle, fractional/face centers, and no-go overlays.
TEST(ScanMeasuredClearance, BoundaryMaskParity) {
  struct GridShape {
    int sx, sy, sz;
    double res;
  };
  for (const GridShape shape : {GridShape{19, 17, 7, 0.05}, GridShape{37, 29, 9, 0.08}}) {
    SCOPED_TRACE(std::to_string(shape.sx) + "x" + std::to_string(shape.sy));
    const double res = shape.res;
    const double halfRes = 0.5 * res;
    const Vec3 aabbMin{-0.5 * shape.sx * res + 0.013, -0.5 * shape.sy * res - 0.017, 0.0};
    const Vec3 aabbMax{aabbMin.x + shape.sx * res, aabbMin.y + shape.sy * res, shape.sz * res};
    const std::size_t planeBits =
        static_cast<std::size_t>(shape.sx) * static_cast<std::size_t>(shape.sy);
    const std::size_t totalCells = planeBits * static_cast<std::size_t>(shape.sz);
    const std::size_t totalBytes = (totalCells + 7U) / 8U;

    auto inflated = std::make_shared<std::vector<std::uint8_t>>(totalBytes, 0U);
    auto measured = std::make_shared<std::vector<std::uint8_t>>(totalBytes, 0U);
    const auto fillBox = [&](int x0, int x1, int y0, int y1, int z0, int z1) {
      for (int z = std::max(0, z0); z <= std::min(shape.sz - 1, z1); ++z) {
        for (int y = std::max(0, y0); y <= std::min(shape.sy - 1, y1); ++y) {
          for (int x = std::max(0, x0); x <= std::min(shape.sx - 1, x1); ++x) {
            const std::size_t lin =
                static_cast<std::size_t>(z) * planeBits +
                static_cast<std::size_t>(y) * static_cast<std::size_t>(shape.sx) +
                static_cast<std::size_t>(x);
            (*measured)[lin >> 3U] |= static_cast<std::uint8_t>(1U << (lin & 7U));
          }
        }
      }
    };
    // Solid rack touching perimeter, thick interior wall, L-corner, and 3x3 knight-move block.
    fillBox(0, 4, 0, 5, 1, shape.sz - 2);
    fillBox(shape.sx - 5, shape.sx - 1, 2, shape.sy - 3, 2, shape.sz - 1);
    fillBox(6, 12, 11, 14, 0, shape.sz - 2);
    fillBox(10, 12, 6, 11, 1, shape.sz - 2);
    fillBox(7, 9, 4, 6, 2, 4);

    LocalPlannerParams params;
    params.backend = LocalPlannerBackend::Scan;
    params.checkObstacle = true;
    params.scan.voxelResolution = res;
    params.scan.cylinderRadius = 0.22;
    params.scan.cylinderOffset = 0.09;
    params.scan.bodyClearanceBelow = 0.08;
    params.scan.bodyClearanceAbove = 0.14;

    LocalPlanRequest req;
    req.robot.pose = {{0.0, 0.0, 0.20}, 0.0};
    req.clock = {1.0, false, nav_kernel::PlanClockMode::Steady};
    auto &col = req.environment.collision;
    col.inflatedStorage = inflated;
    col.inflatedBits = inflated->data();
    col.inflatedBytes = inflated->size();
    col.measuredOccupiedStorage = measured;
    col.sizeX = shape.sx;
    col.sizeY = shape.sy;
    col.sizeZ = shape.sz;
    col.resolution = res;
    col.aabbMin = aabbMin;
    col.aabbMax = aabbMax;
    col.gridFromPlanningYaw = 0.23;
    col.gridFromPlanningTranslation = {0.01, -0.02, 0.0};
    col.generation = 1U;
    col.resetEpoch = 1U;
    col.observationSequence = 1U;

    const auto noGoList = std::make_shared<const std::vector<lingtu::maps::NoGoRegion>>(
        std::vector<lingtu::maps::NoGoRegion>{
            {"box", {aabbMin.x + 5.2 * res, aabbMin.y + 6.1 * res, -1.0},
             {aabbMin.x + 5.8 * res, aabbMin.y + 6.9 * res, 2.0}}});

    const double clearanceM = 0.28;
    const double searchR = params.scan.cylinderRadius + clearanceM;
    const double searchRSq = searchR * searchR;
    const double gc = std::cos(col.gridFromPlanningYaw);
    const double gs = std::sin(col.gridFromPlanningYaw);
    const auto toPlanning = [&](double gx, double gy, double gz) {
      const double rx = gx - col.gridFromPlanningTranslation.x;
      const double ry = gy - col.gridFromPlanningTranslation.y;
      return Vec3{gc * rx + gs * ry, -gs * rx + gc * ry, gz - col.gridFromPlanningTranslation.z};
    };

    const auto directClearance = [&](const Vec3 &center, double yaw) {
      const Vec3 gCenter{
          col.gridFromPlanningTranslation.x + gc * center.x - gs * center.y,
          col.gridFromPlanningTranslation.y + gs * center.x + gc * center.y,
          col.gridFromPlanningTranslation.z + center.z,
      };
      const double gYaw = yaw + col.gridFromPlanningYaw;
      const double ox = params.scan.cylinderOffset * std::cos(gYaw);
      const double oy = params.scan.cylinderOffset * std::sin(gYaw);
      const double clrSearchR = params.scan.cylinderRadius + res;
      const nav_kernel::local::GridAxis axisX(aabbMin.x, res);
      const nav_kernel::local::GridAxis axisY(aabbMin.y, res);
      const nav_kernel::local::GridAxis axisZ(aabbMin.z, res);
      double minDistSq = std::numeric_limits<double>::infinity();
      for (const double sign : {1.0, -1.0}) {
        const Vec3 cyl{gCenter.x + sign * ox, gCenter.y + sign * oy, gCenter.z};
        const int x0 = std::max<int>(0, static_cast<int>(axisX.index(cyl.x - clrSearchR)));
        const int x1 = std::min<int>(shape.sx - 1,
                                     static_cast<int>(axisX.index(cyl.x + clrSearchR)));
        const int y0 = std::max<int>(0, static_cast<int>(axisY.index(cyl.y - clrSearchR)));
        const int y1 = std::min<int>(shape.sy - 1,
                                     static_cast<int>(axisY.index(cyl.y + clrSearchR)));
        const int z0 = std::max<int>(
            0, static_cast<int>(axisZ.index(cyl.z - params.scan.bodyClearanceBelow - halfRes)));
        const int z1 = std::min<int>(
            shape.sz - 1,
            static_cast<int>(axisZ.index(cyl.z + params.scan.bodyClearanceAbove + halfRes)));
        for (int z = z0; z <= z1; ++z) {
          for (int y = y0; y <= y1; ++y) {
            const double vy = aabbMin.y + (y + 0.5) * res;
            const double dy = std::max(0.0, std::abs(cyl.y - vy) - halfRes);
            const double dySq = dy * dy;
            if (dySq >= minDistSq) continue;
            for (int x = x0; x <= x1; ++x) {
              const std::size_t lin =
                  static_cast<std::size_t>(z) * planeBits +
                  static_cast<std::size_t>(y) * static_cast<std::size_t>(shape.sx) +
                  static_cast<std::size_t>(x);
              if (((*measured)[lin >> 3U] & static_cast<std::uint8_t>(1U << (lin & 7U))) == 0U)
                continue;
              const double vx = aabbMin.x + (x + 0.5) * res;
              const double dx = std::max(0.0, std::abs(cyl.x - vx) - halfRes);
              minDistSq = std::min(minDistSq, dx * dx + dySq);
            }
          }
        }
      }
      return std::sqrt(minDistSq);
    };

    const auto directHits = [&](const Vec3 &center, double yaw, bool withNoGo,
                                std::array<nav_kernel::local::scan::Grid::ClearanceSample, 4> &out) {
      const Vec3 gCenter{
          col.gridFromPlanningTranslation.x + gc * center.x - gs * center.y,
          col.gridFromPlanningTranslation.y + gs * center.x + gc * center.y,
          col.gridFromPlanningTranslation.z + center.z,
      };
      const double gYaw = yaw + col.gridFromPlanningYaw;
      const double ox = params.scan.cylinderOffset * std::cos(gYaw);
      const double oy = params.scan.cylinderOffset * std::sin(gYaw);
      struct Oct {
        double distSq{std::numeric_limits<double>::infinity()};
        double rx{0.0}, ry{0.0};
      };
      int count = 0;
      const nav_kernel::local::GridAxis axisX(aabbMin.x, res);
      const nav_kernel::local::GridAxis axisY(aabbMin.y, res);
      const nav_kernel::local::GridAxis axisZ(aabbMin.z, res);
      for (const double sign : {1.0, -1.0}) {
        const Vec3 cyl{gCenter.x + sign * ox, gCenter.y + sign * oy, gCenter.z};
        std::array<Oct, 8> octs{};
        bool inside = false;
        const int x0 = std::max<int>(0, static_cast<int>(axisX.index(cyl.x - searchR)));
        const int x1 = std::min<int>(shape.sx - 1, static_cast<int>(axisX.index(cyl.x + searchR)));
        const int y0 = std::max<int>(0, static_cast<int>(axisY.index(cyl.y - searchR)));
        const int y1 = std::min<int>(shape.sy - 1, static_cast<int>(axisY.index(cyl.y + searchR)));
        const int z0 = std::max<int>(
            0, static_cast<int>(axisZ.index(cyl.z - params.scan.bodyClearanceBelow - halfRes)));
        const int z1 = std::min<int>(
            shape.sz - 1,
            static_cast<int>(axisZ.index(cyl.z + params.scan.bodyClearanceAbove + halfRes)));
        for (int z = z0; z <= z1 && !inside; ++z) {
          for (int y = y0; y <= y1 && !inside; ++y) {
            const double vy = aabbMin.y + (y + 0.5) * res;
            const double ry = cyl.y - std::clamp(cyl.y, vy - halfRes, vy + halfRes);
            const double rySq = ry * ry;
            if (rySq >= searchRSq) continue;
            for (int x = x0; x <= x1; ++x) {
              const std::size_t lin =
                  static_cast<std::size_t>(z) * planeBits +
                  static_cast<std::size_t>(y) * static_cast<std::size_t>(shape.sx) +
                  static_cast<std::size_t>(x);
              if (((*measured)[lin >> 3U] & static_cast<std::uint8_t>(1U << (lin & 7U))) == 0U)
                continue;
              const double vx = aabbMin.x + (x + 0.5) * res;
              const double rx = cyl.x - std::clamp(cyl.x, vx - halfRes, vx + halfRes);
              const double d2 = rx * rx + rySq;
              if (d2 <= 1e-12) {
                inside = true;
                break;
              }
              if (d2 < searchRSq) {
                const int oct = (ry < 0.0 ? 4 : 0) | (rx < 0.0 ? 2 : 0) |
                                (std::abs(ry) > std::abs(rx) ? 1 : 0);
                if (d2 < octs[static_cast<std::size_t>(oct)].distSq) {
                  octs[static_cast<std::size_t>(oct)] = {d2, rx, ry};
                }
              }
            }
          }
        }
        if (withNoGo && !inside) {
          for (const auto &region : *noGoList) {
            if (cyl.z + params.scan.bodyClearanceAbove < region.min[2] ||
                cyl.z - params.scan.bodyClearanceBelow > region.max[2]) continue;
            const double rx = cyl.x - std::clamp(cyl.x, region.min[0], region.max[0]);
            const double ry = cyl.y - std::clamp(cyl.y, region.min[1], region.max[1]);
            const double d2 = rx * rx + ry * ry;
            if (d2 <= 1e-12) {
              inside = true;
              break;
            }
            if (d2 < searchRSq) {
              const int oct = (ry < 0.0 ? 4 : 0) | (rx < 0.0 ? 2 : 0) |
                              (std::abs(ry) > std::abs(rx) ? 1 : 0);
              if (d2 < octs[static_cast<std::size_t>(oct)].distSq) {
                octs[static_cast<std::size_t>(oct)] = {d2, rx, ry};
              }
            }
          }
        }
        if (inside) continue;
        int best1 = -1;
        double best1Sq = std::numeric_limits<double>::infinity();
        for (int k = 0; k < 8; ++k) {
          if (octs[static_cast<std::size_t>(k)].distSq < best1Sq) {
            best1Sq = octs[static_cast<std::size_t>(k)].distSq;
            best1 = k;
          }
        }
        if (best1 >= 0) {
          const auto &h1 = octs[static_cast<std::size_t>(best1)];
          const double d1 = std::sqrt(h1.distSq);
          const double nx1 = h1.rx / d1, ny1 = h1.ry / d1;
          out[static_cast<std::size_t>(count++)] = {
              d1 - params.scan.cylinderRadius, gc * nx1 + gs * ny1, -gs * nx1 + gc * ny1};
          int best2 = -1;
          double best2Sq = std::numeric_limits<double>::infinity();
          for (int k = 0; k < 8; ++k) {
            if (k == best1) continue;
            const auto &hk = octs[static_cast<std::size_t>(k)];
            if (!std::isfinite(hk.distSq) || hk.distSq >= best2Sq) continue;
            if (hk.rx * nx1 + hk.ry * ny1 <= 1e-6) {
              best2Sq = hk.distSq;
              best2 = k;
            }
          }
          if (best2 >= 0) {
            const auto &h2 = octs[static_cast<std::size_t>(best2)];
            const double d2 = std::sqrt(h2.distSq);
            const double nx2 = h2.rx / d2, ny2 = h2.ry / d2;
            out[static_cast<std::size_t>(count++)] = {
                d2 - params.scan.cylinderRadius, gc * nx2 + gs * ny2, -gs * nx2 + gc * ny2};
          }
        }
      }
      return count;
    };

    // Grid-frame probes: inside solid rack, knight-move offset from 3x3 block,
    // exact voxel faces/corners, corridor near thick wall, and L-corner pocket.
    const std::vector<std::pair<double, double>> gridProbes{
        {2.5, 2.5},    // deep inside perimeter solid rack
        {6.8, 4.2},    // knight-move octant-flip near 3x3 solid block
        {6.0, 5.0},    // exact voxel corner
        {10.0, 8.37},  // exact X cell face touching L-corner
        {5.5, 8.5},    // open corridor between rack and L-corner
        {8.23, 8.79},  // inside L-corner pocket
        {13.4, 9.6},   // between L-corner and thick east wall
    };

    for (const bool withNoGo : {false, true}) {
      req.environment.no_go_regions = withNoGo ? noGoList : nullptr;
      const nav_kernel::local::scan::Grid grid(params, req);
      ASSERT_TRUE(grid.valid()) << grid.reason();
      const double gz = aabbMin.z + 3.4 * res;
      for (std::size_t pi = 0; pi < gridProbes.size(); ++pi) {
        const Vec3 center = toPlanning(
            aabbMin.x + gridProbes[pi].first * res,
            aabbMin.y + gridProbes[pi].second * res, gz);
        for (const double yaw : {0.0, 0.61, 1.57, -1.13}) {
          std::array<nav_kernel::local::scan::Grid::ClearanceSample, 4> fastHits{};
          std::array<nav_kernel::local::scan::Grid::ClearanceSample, 4> refHits{};
          const int fastCount = grid.measuredClearanceHits(center, yaw, clearanceM, fastHits);
          const int refCount = directHits(center, yaw, withNoGo, refHits);
          ASSERT_EQ(fastCount, refCount)
              << "withNoGo=" << withNoGo << " pi=" << pi << " yaw=" << yaw;
          // ARM64 C++ -O3 emits fused fmadd in directHits while Rust nav_core uses
          // strict IEEE-754 unfused ops, yielding 1-2 ULP (~2e-16) differences.
          constexpr double kFmaParityEps = 1e-14;
          for (int h = 0; h < fastCount; ++h) {
            EXPECT_NEAR(fastHits[static_cast<std::size_t>(h)].distanceM,
                        refHits[static_cast<std::size_t>(h)].distanceM, kFmaParityEps);
            EXPECT_NEAR(fastHits[static_cast<std::size_t>(h)].normalX,
                        refHits[static_cast<std::size_t>(h)].normalX, kFmaParityEps);
            EXPECT_NEAR(fastHits[static_cast<std::size_t>(h)].normalY,
                        refHits[static_cast<std::size_t>(h)].normalY, kFmaParityEps);
          }

          if (!withNoGo) {
            const auto dep = grid.beginClearanceDeparture(center, yaw);
            const double d0 = directClearance(center, yaw);
            const double floorM = std::max(0.5 * params.scan.cylinderRadius, res);
            const bool expectValid = std::isfinite(d0) && d0 >= floorM &&
                                     d0 <= params.scan.cylinderRadius + res;
            ASSERT_EQ(dep.has_value(), expectValid)
                << "pi=" << pi << " yaw=" << yaw << " d0=" << d0;
            if (dep) {
              EXPECT_NEAR(dep->minClearanceM, std::max(floorM, d0 - res), kFmaParityEps);
            }
          }
        }
      }
    }
  }
}

// Verifies separable 2D disk + Z-OR CollisionBitmap::occupyInflated matches the
// direct triple-loop bit-for-bit across unaligned widths and outside-clipped points.
TEST(ScanGridAdapter, SeparableInflateParity) {
  const Vec3 lo{-1.15, -0.85, -0.35};
  const Vec3 hi{1.70, 1.40, 0.85};
  const double res = 0.05;  // 57 x 45 x 24 (non-multiple-of-64)
  CollisionBitmap fast(lo, hi, res);
  CollisionBitmap ref(lo, hi, res);

  const std::vector<float> pts{
      -1.30F, 0.25F, 0.15F,   // clipped outside -X
      1.85F,  1.50F, -0.45F,  // clipped outside +X/+Y/-Z
      0.02F,  -0.11F, 0.22F,
      0.02F,  -0.11F, 0.22F,  // duplicate voxel
      0.64F,  0.47F,  0.53F,
      -0.43F, 0.91F,  0.79F,
  };
  const double radius = 0.23;
  const double below = 0.12;
  const double above = 0.17;
  fast.occupyInflated(pts, radius, below, above);

  const int xyCells = static_cast<int>(std::ceil(radius / res));
  const int downCells = static_cast<int>(std::ceil(below / res));
  const int upCells = static_cast<int>(std::ceil(above / res));
  const nav_kernel::local::GridAxis ax(lo.x, res);
  const nav_kernel::local::GridAxis ay(lo.y, res);
  const nav_kernel::local::GridAxis az(lo.z, res);
  for (std::size_t i = 0; i + 2U < pts.size(); i += 3U) {
    const auto cx = ax.index(pts[i]);
    const auto cy = ay.index(pts[i + 1U]);
    const auto cz = az.index(pts[i + 2U]);
    for (int z = -downCells; z <= upCells; ++z) {
      for (int y = -xyCells; y <= xyCells; ++y) {
        for (int x = -xyCells; x <= xyCells; ++x) {
          const double dx = x * res;
          const double dy = y * res;
          if (dx * dx + dy * dy <= radius * radius + 1e-9) {
            ref.occupy({lo.x + (cx + x + 0.5) * res, lo.y + (cy + y + 0.5) * res,
                        lo.z + (cz + z + 0.5) * res});
          }
        }
      }
    }
  }

  const auto fv = fast.view();
  const auto rv = ref.view();
  ASSERT_EQ(fv.inflatedBytes, rv.inflatedBytes);
  EXPECT_TRUE(std::equal(fv.inflatedBits, fv.inflatedBits + fv.inflatedBytes, rv.inflatedBits));
}

}  // namespace
