#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <vector>

#include "collision_bitmap.hpp"
#include "planning/local/scan/backend.hpp"
#include "planning/local/scan/grid.hpp"
#include "planning/local/scan/upstream/path_searching/dyn_a_star.h"
#include "planning/local/scan/upstream/plan_env/grid_map.h"
#include "planning/local/scan/upstream/plan_manage/scan_replan_fsm.h"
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

LocalPlannerParams scanParams() {
  LocalPlannerParams params;
  params.backend = LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.useTraversabilityCost = false;
  params.autonomySpeed = 0.5;
  params.maxSpeed = 0.5;
  params.adjacentRange = 2.5;
  params.scan.voxelResolution = 0.1;
  params.scan.controlPointSpacing = 0.2;
  params.scan.cylinderOffset = 0.0;
  params.scan.maxAcceleration = 0.5;
  return params;
}

struct RequestFixture {
  explicit RequestFixture(std::vector<Vec3> value)
      : route(std::move(value)), bitmap({-5.0, -5.0, -1.0}, {5.0, 5.0, 2.0}, 0.1) {
    request.robot.pose = {route.front(), 0.0};
    request.objective = RouteTarget{{route.data(), static_cast<int>(route.size()), 1, false}};
    request.identity = {1, 1, 0};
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

TEST(ScanDefaults, UsesOfficialGridAndSearchScale) {
  const nav_kernel::ScanPlannerParams params;
  EXPECT_DOUBLE_EQ(params.voxelResolution, 0.05);
  EXPECT_DOUBLE_EQ(params.cylinderOffset, 0.18);
  EXPECT_DOUBLE_EQ(nav_kernel::local::scan::Backend::fsmPeriodS(), 0.01);
  EXPECT_DOUBLE_EQ(nav_kernel::local::scan::Backend::collisionPeriodS(), 0.05);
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

TEST(ScanGridAdapter, PreservesOfficialBoundaryAndDoubleCylinderSemantics) {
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
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = {0.2, -0.05, 0.0};
  nav_kernel::local::scan::Backend backend(scanParams());

  LocalPlan plan;
  for (int tick = 0; tick < 8 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS = 1.0 + 0.01 * tick;
    fixture.refreshCollision(1);
    plan = backend.tick(fixture.request);
  }

  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
  const auto *spline = std::get_if<SplineTarget>(&plan.target());
  ASSERT_NE(spline, nullptr);
  const Vec3 initialVelocity = nav_kernel::SplineView(*spline).velocity(0.0);
  EXPECT_NEAR(initialVelocity.x, 0.2, 0.02);
  EXPECT_NEAR(initialVelocity.y, -0.05, 0.02);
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

TEST(ScanBackend, KeepsCommittedTrajectoryWhileOfficialFsmReplans) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {2.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());

  LocalPlan ready;
  for (int tick = 0; tick < 8 && !ready.ready(); ++tick) {
    fixture.request.clock.timestampS = 1.0 + 0.01 * tick;
    ready = backend.tick(fixture.request);
  }
  ASSERT_TRUE(ready.ready());
  const auto firstId = std::get<SplineTarget>(ready.target()).trajectoryId;

  fixture.request.clock.timestampS += 0.01;
  fixture.refreshCollision(2);
  const LocalPlan retained = backend.tick(fixture.request);

  ASSERT_TRUE(retained.ready());
  EXPECT_GE(std::get<SplineTarget>(retained.target()).trajectoryId, firstId);
}

TEST(ScanBackend, DoesNotRunAheadOfExecutedTrajectoryPhase) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {4.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 8 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS = 1.0 + 0.01 * tick;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  const auto firstId = std::get<SplineTarget>(plan.target()).trajectoryId;
  nav_kernel::Follower follower;
  nav_kernel::FollowerState state;
  state.vehicleRelative = fixture.request.robot.pose.position;
  state.currentTime = 1.2;
  (void)follower.follow(plan, state);
  state.currentTime = 1.3;
  (void)follower.follow(plan, state);
  follower.stopLinear();
  // The controller has only executed 0.1 s, despite delayed installation,
  // heading alignment and a long pause in the outer control loop.
  fixture.request.clock.trajectoryProgress = follower.trajectoryProgress();
  ASSERT_TRUE(fixture.request.clock.trajectoryProgress);
  ASSERT_NEAR(fixture.request.clock.trajectoryProgress->timeS, 0.1, 1e-9);
  for (int tick = 0; tick < 5; ++tick) {
    fixture.request.clock.timestampS = 4.0 + tick * 0.01;
    fixture.refreshCollision(2);
    plan = backend.tick(fixture.request);
    ASSERT_TRUE(plan.ready());
    EXPECT_EQ(std::get<SplineTarget>(plan.target()).trajectoryId, firstId);
  }
}

TEST(ScanReplanFsm, BothTimersUseExecutedPhaseWithoutExtrapolatingDuringAControlGap) {
  using namespace nav_kernel::local::scan::upstream;
  SCANPlannerManager manager;
  SCANReplanFSM fsm(manager);
  manager.local_data_.start_time_ = 1.0;
  manager.local_data_.duration_ = 10.0;
  FsmInput input;
  input.nowS = 4.0;
  input.trajectoryTimeS = 0.1;
  (void)fsm.tick(input);
  EXPECT_NEAR(input.nowS - manager.local_data_.start_time_, 0.1, 1e-9);
  input.nowS = 8.0;
  (void)fsm.checkFutureCollision(input);
  EXPECT_NEAR(input.nowS - manager.local_data_.start_time_, 0.1, 1e-9);
  input.nowS += 0.01;
  input.trajectoryTimeS = 0.11;
  (void)fsm.tick(input);
  EXPECT_NEAR(input.nowS - manager.local_data_.start_time_, 0.11, 1e-9);
}

TEST(ScanBackend, ReplanDerivativesUseExecutedPhaseAndIgnoreReplacedTrajectoryFeedback) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {4.0, 0.0, 0.5}});
  fixture.request.clock.mode = nav_kernel::PlanClockMode::External;
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 8 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS = 1.0 + tick * 0.01;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready());
  fixture.request.robot.pose.position = {0.2, 0.4, 0.5};
  for (int replan = 0; replan < 2; ++replan) {
    const auto previous = std::get<SplineTarget>(plan.target());
    double executedTime = 0.0;
    for (int tick = 0; tick < 800; ++tick) {
      executedTime += 0.01;
      fixture.request.clock.timestampS += 0.03;
      fixture.request.clock.trajectoryProgress =
          nav_kernel::TrajectoryProgress{previous.trajectoryId, executedTime};
      fixture.refreshCollision(1);
      plan = backend.tick(fixture.request);
      ASSERT_TRUE(plan.ready());
      if (std::get<SplineTarget>(plan.target()).trajectoryId != previous.trajectoryId)
        break;
    }
    const auto replacement = std::get<SplineTarget>(plan.target());
    ASSERT_GT(replacement.trajectoryId, previous.trajectoryId);
    const nav_kernel::SplineView before(previous), after(replacement);
    const auto expected = before.velocity(executedTime);
    const auto actual = after.velocity(0.0);
    EXPECT_NEAR(actual.x, expected.x, 0.02);
    EXPECT_NEAR(actual.y, expected.y, 0.02);
    const auto beforeNext = before.velocity(executedTime + 0.001);
    const auto afterNext = after.velocity(0.001);
    EXPECT_NEAR((afterNext.x - actual.x) / 0.001,
                (beforeNext.x - expected.x) / 0.001, 0.05);
    EXPECT_NEAR((afterNext.y - actual.y) / 0.001,
                (beforeNext.y - expected.y) / 0.001, 0.05);
    // A late report from the old spline must not advance the new one.
    fixture.request.clock.trajectoryProgress->timeS = 100.0;
    for (int tick = 0; tick < 3; ++tick) {
      fixture.request.clock.timestampS += 0.01;
      plan = backend.tick(fixture.request);
      ASSERT_TRUE(plan.ready());
      EXPECT_EQ(std::get<SplineTarget>(plan.target()).trajectoryId, replacement.trajectoryId);
    }
  }
}

class ScanMeasuredStart : public testing::TestWithParam<Vec3> {};

TEST_P(ScanMeasuredStart, ReanchorsPositionWithoutInjectingVelocityOscillation) {
  RequestFixture fixture({{0.0, 0.0, 0.5}, {4.0, 0.0, 0.5}});
  nav_kernel::local::scan::Backend backend(scanParams());
  LocalPlan plan;
  for (int tick = 0; tick < 8 && !plan.ready(); ++tick) {
    fixture.request.clock.timestampS = 1.0 + 0.01 * tick;
    plan = backend.tick(fixture.request);
  }
  ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;

  // Time advances while the physical robot remains behind and off the route.
  const Vec3 measuredPosition{0.2, 0.4, 0.5};
  const Vec3 measuredVelocity = GetParam();
  fixture.request.robot.pose.position = measuredPosition;
  fixture.request.robot.kinematics.valid = true;
  fixture.request.robot.kinematics.linearVelocity = measuredVelocity;
  for (int replan = 0; replan < 2; ++replan) {
    const auto previous = std::get<SplineTarget>(plan.target());
    const auto previousId = previous.trajectoryId;
    for (int tick = 0; tick < 800; ++tick) {
      fixture.request.clock.timestampS += 0.01;
      fixture.refreshCollision(1);
      plan = backend.tick(fixture.request);
      ASSERT_TRUE(plan.ready()) << backend.debugSnapshot().searchReason;
      if (std::get<SplineTarget>(plan.target()).trajectoryId != previousId)
        break;
    }
    ASSERT_GT(std::get<SplineTarget>(plan.target()).trajectoryId, previousId);
    const nav_kernel::SplineView spline(std::get<SplineTarget>(plan.target()));
    const Vec3 position = spline.position(0.0);
    const Vec3 velocity = spline.velocity(0.0);
    const nav_kernel::SplineView previousSpline(previous);
    const double previousTime = std::max(0.0,
        fixture.request.clock.timestampS - previous.startTimeS);
    const Vec3 expectedVelocity = previousSpline.velocity(previousTime);
    const auto accelerationAt = [](const nav_kernel::SplineView &value, double time) {
      const Vec3 a = value.velocity(time);
      const Vec3 b = value.velocity(time + 0.001);
      return Vec3{(b.x - a.x) / 0.001, (b.y - a.y) / 0.001, (b.z - a.z) / 0.001};
    };
    const Vec3 expectedAcceleration = accelerationAt(previousSpline, previousTime);
    const Vec3 acceleration = accelerationAt(spline, 0.0);
    EXPECT_NEAR(position.x, measuredPosition.x, 0.02);
    EXPECT_NEAR(position.y, measuredPosition.y, 0.02);
    EXPECT_NEAR(position.z, measuredPosition.z, 0.02);
    EXPECT_NEAR(velocity.x, expectedVelocity.x, 0.05);
    EXPECT_NEAR(velocity.y, expectedVelocity.y, 0.05);
    EXPECT_NEAR(acceleration.x, expectedAcceleration.x, 0.05);
    EXPECT_NEAR(acceleration.y, expectedAcceleration.y, 0.05);
    const auto &preview = plan.previewPath();
    ASSERT_FALSE(preview.empty());
    EXPECT_DOUBLE_EQ(preview.front().x, position.x);
    EXPECT_DOUBLE_EQ(preview.front().y, position.y);
    EXPECT_GT(preview.back().x, position.x);
  }
}

INSTANTIATE_TEST_SUITE_P(StoppedAndMoving, ScanMeasuredStart,
                        testing::Values(Vec3{}, Vec3{0.12, -0.04, 0.0},
                                        Vec3{0.4, 0.55, 0.0}));

TEST(ScanBackend, CollisionTickRetainsPublishedSplineUntilReplacement) {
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
      std::get<SplineTarget>(retained.target()).trajectoryId;
  const LocalPlan updated = backend.checkCollision(fixture.request);

  ASSERT_TRUE(updated.ready());
  const auto updatedId =
      std::get<SplineTarget>(updated.target()).trajectoryId;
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
  const auto previousId = std::get<SplineTarget>(ready.target()).trajectoryId;

  fixture.route = {{0.0, 0.0, 0.5}, {-2.0, 0.0, 0.5}};
  fixture.request.objective = RouteTarget{{
      fixture.route.data(), static_cast<int>(fixture.route.size()), 2, false}};
  fixture.request.clock.timestampS += 0.01;
  const LocalPlan changed = backend.tick(fixture.request);

  ASSERT_TRUE(changed.ready());
  EXPECT_EQ(std::get<SplineTarget>(changed.target()).trajectoryId, previousId);

  LocalPlan replacement = changed;
  for (int tick = 0; tick < 8 &&
                     std::get<SplineTarget>(replacement.target()).trajectoryId == previousId;
       ++tick) {
    fixture.request.clock.timestampS += 0.01;
    replacement = backend.tick(fixture.request);
  }
  ASSERT_TRUE(replacement.ready());
  EXPECT_GT(std::get<SplineTarget>(replacement.target()).trajectoryId, previousId);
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
  const auto previousId = std::get<SplineTarget>(ready.target()).trajectoryId;

  fixture.route[1] = {1.0, 0.8, 0.5};
  fixture.request.objective = RouteTarget{{
      fixture.route.data(), static_cast<int>(fixture.route.size()), 2, false}};
  fixture.request.clock.timestampS += 0.01;
  LocalPlan replacement = backend.tick(fixture.request);
  for (int tick = 0; tick < 8 &&
                     std::get<SplineTarget>(replacement.target()).trajectoryId == previousId;
       ++tick) {
    fixture.request.clock.timestampS += 0.01;
    replacement = backend.tick(fixture.request);
  }

  ASSERT_TRUE(replacement.ready());
  EXPECT_GT(std::get<SplineTarget>(replacement.target()).trajectoryId, previousId);
}

TEST(ScanReplanFsm, ReferenceCallbackDoesNotAdvanceFrozenTrajectoryTime) {
  using nav_kernel::local::scan::upstream::FsmInput;
  using nav_kernel::local::scan::upstream::FsmOdometry;
  using nav_kernel::local::scan::upstream::SCANPlannerManager;
  using nav_kernel::local::scan::upstream::SCANReplanFSM;
  using nav_kernel::local::scan::upstream::ScanNavigationMode;
  using nav_kernel::local::scan::upstream::ScanReplanParams;

  SCANPlannerManager manager;
  manager.pp_.max_vel_ = 0.75;
  ScanReplanParams params;
  params.navigationMode = ScanNavigationMode::REFERENCE_PATH;
  params.bodyHeight = 0.4;
  SCANReplanFSM fsm(manager, params);

  FsmInput timer;
  timer.nowS = 9.95;
  timer.executionFrozen = true;
  timer.odometry = FsmOdometry{};
  (void)fsm.tick(timer);

  manager.local_data_.start_time_ = 5.0;
  FsmInput pathCallback;
  pathCallback.nowS = 10.0;
  pathCallback.executionFrozen = true;
  pathCallback.odometry = FsmOdometry{};
  pathCallback.referencePath = std::vector<Eigen::Vector3d>{
      {0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}};
  const auto output = fsm.tick(pathCallback);

  ASSERT_TRUE(output.targetAccepted);
  EXPECT_DOUBLE_EQ(manager.local_data_.start_time_, 5.0);
}
