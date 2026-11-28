#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <gtest/gtest.h>
#include <limits>
#include <thread>
#include <vector>

#include "collision_bitmap.hpp"
#include "navigation/executor.hpp"
#include "planning/local/scan/grid.hpp"
#include "trajectory/spline.hpp"

namespace {

lingtu::nav::navigation::Executor makeConfiguredExecutor(
    lingtu::nav::navigation::ExecutorConfig config,
    nav_kernel::LocalPlannerParams planner_params) {
  nav_kernel::LocalPlanner planner(planner_params);
  EXPECT_TRUE(planner.configure());
  return lingtu::nav::navigation::Executor(std::move(config), std::move(planner));
}

lingtu::nav::navigation::Executor makeLoop(bool = false,
                                            double corridor_lookahead_m = 2.0,
                                            double teleop_max_deviation_deg = 55.0) {
  lingtu::nav::navigation::ExecutorConfig config;
  nav_kernel::LocalPlannerParams planner;
  config.corridor_lookahead_m = corridor_lookahead_m;
  config.max_speed = 0.5;
  config.teleop_intent_max_deviation_deg = teleop_max_deviation_deg;
  planner.checkObstacle = true;
  planner.maxSpeed = 1.0;
  config.follower.maxSpeed = 0.5;
  config.follower.maxAccel = 10.0;
  config.follower.nominalDt = 0.05;
  config.follower.baseLookAheadDis = 0.25;
  config.follower.lookAheadRatio = 0.2;
  planner.backend = nav_kernel::LocalPlannerBackend::Scan;
  return makeConfiguredExecutor(std::move(config), planner);
}

lingtu::nav::navigation::Executor makeScanExecutor(
    double corridor_lookahead_m = 3.0, double = 0.6,
    double yaw_acceleration = nav_kernel::FollowerParams{}.maxYawAccelRadS2) {
  lingtu::nav::navigation::ExecutorConfig config;
  nav_kernel::LocalPlannerParams planner;
  config.corridor_lookahead_m = corridor_lookahead_m;
  config.max_speed = 0.5;
  planner.backend = nav_kernel::LocalPlannerBackend::Scan;
  planner.checkObstacle = true;
  planner.maxSpeed = 1.0;
  planner.scan.voxelResolution = 0.10;
  config.follower.maxSpeed = 0.5;
  config.follower.maxAccel = 2.0;
  config.follower.maxYawAccelRadS2 = yaw_acceleration;
  config.follower.nominalDt = 0.05;
  return makeConfiguredExecutor(std::move(config), planner);
}

lingtu::nav::navigation::ExecutionObservation observation(std::uint64_t frame_epoch,
                                                          std::uint64_t cloud_generation,
                                                          double odom_stamp_s, double cloud_stamp_s) {
  lingtu::nav::navigation::ExecutionObservation view;
  view.frame_epoch = frame_epoch;
  view.cloud_generation = cloud_generation;
  view.odom_stamp_s = odom_stamp_s;
  view.cloud_stamp_s = cloud_stamp_s;
  return view;
}

lingtu::nav::navigation::ExecutionObservation emptyScanObservation(double stamp_s,
                                                                   std::uint64_t generation = 1) {
  auto view = observation(1, generation, stamp_s, stamp_s);
  static thread_local lingtu::nav::tests::CollisionBitmap bitmap(
      {-10.0, -10.0, -2.0}, {10.0, 10.0, 2.0}, 0.10);
  bitmap.clear();
  view.collision = bitmap.view(stamp_s, generation);
  return view;
}

void setScanCollision(lingtu::nav::navigation::ExecutionObservation &observation,
                      const std::vector<float> &xyz) {
  // ponytail: executor copies the view on submission, so serial gtest needs one owner.
  static thread_local lingtu::nav::tests::CollisionBitmap bitmap;
  const auto previous = observation.collision;
  bitmap = lingtu::nav::tests::CollisionBitmap(
      previous.aabbMin, previous.aabbMax, previous.resolution);
  bitmap.occupyInflated(xyz, 0.40, 0.10, 0.10);
  observation.collision = bitmap.view(previous.stampS, previous.generation);
  observation.collision.resetEpoch = previous.resetEpoch;
  observation.collision.observationSequence = previous.observationSequence;
  observation.collision.receiveStampS = previous.receiveStampS;
  observation.collision.complete = previous.complete;
  observation.collision.live = previous.live;
}

nav_kernel::Pose pose(double x, double y, double z, double yaw) {
  nav_kernel::Pose p;
  p.position = {x, y, z};
  p.yaw = yaw;
  return p;
}

lingtu::nav::navigation::Route route(
    std::vector<nav_kernel::Vec3> points, std::optional<double> = std::nullopt,
    std::optional<double> goal_tolerance_m = std::nullopt,
    std::optional<double> = std::nullopt) {
  return {std::move(points), goal_tolerance_m};
}

lingtu::nav::navigation::ExecutionInput routeInput(
    const nav_kernel::Pose &body, const float *, int, double timestamp_s,
    lingtu::nav::navigation::ExecutionObservation observation = {}) {
  lingtu::nav::navigation::ExecutionInput input;
  input.mapBody = body;
  input.timestampS = timestamp_s;
  input.observation = observation;
  return input;
}

lingtu::nav::navigation::ExecutionInput intentInput(
    const nav_kernel::Pose &body, const nav_kernel::Twist &intent,
    const float *obstacle_xyzh, int obstacle_count, double timestamp_s,
    lingtu::nav::navigation::ExecutionObservation observation = {}) {
  auto input = routeInput(body, obstacle_xyzh, obstacle_count, timestamp_s, observation);
  input.mode = lingtu::nav::navigation::ExecutionMode::MotionIntent;
  input.motionIntent = intent;
  return input;
}

template <typename Tick>
lingtu::nav::navigation::ExecutionOutput awaitScanOutput(Tick tick) {
  auto output = tick();
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < deadline &&
         (output.reason == "local_plan_pending" || output.reason == "local_plan_stale" ||
          output.reason == "local_intent_pending" || output.reason == "local_intent_stale" ||
          output.reason == "scan_trajectory_expired" ||
          output.reason == "scan_init" || output.reason == "scan_wait_target" ||
          output.reason == "scan_generate_trajectory" || output.reason == "scan_replan_trajectory" ||
          output.reason == "teleop_assist_pending" ||
          (output.reason == "local_blocked" &&
           output.local_planner_debug.searchReason == "aegis_init_failed"))) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    output = tick();
  }
  return output;
}

lingtu::nav::navigation::ExecutionOutput tickAtRest(
    lingtu::nav::navigation::Executor &executor,
    lingtu::nav::navigation::ExecutionInput input) {
  input.observation.odom_stamp_s = input.timestampS;
  input.observation.body_velocity_valid = true;
  input.observation.body_linear_velocity = {};
  input.observation.body_yaw_rate = 0.0;
  auto result = executor.tick(input);
  // Supply distinct stopped observations after the final command is zero.
  for (int i = 0; i < 3 && result.reason == "settling_at_goal"; ++i) {
    input.timestampS += .11;
    input.observation.odom_stamp_s = input.timestampS;
    result = executor.tick(input);
  }
  return result;
}

}  // namespace

TEST(Executor, ExplicitResumeRetainsPositionToleranceAndSpeed) {
  auto loop = makeLoop(false, 1.0);
  auto retained = route({{0.0, 0.0, 0.0}, {5.0, 0.0, 0.0}}, 1.0, 0.05, 0.03);
  retained.maxSpeedMps = 0.2;
  loop.setRoute(std::move(retained));
  (void)loop.tick(routeInput(pose(3.0, 0.0, 0.0, 0.0), nullptr, 0, 1.0));
  loop.resumeRoute();
  EXPECT_DOUBLE_EQ(loop.activeMaxSpeedMps(), 0.2);
  const auto near = loop.tick(routeInput(pose(4.8, 0.0, 0.0, 0.0), nullptr, 0, 2.0));
  EXPECT_FALSE(near.goal_reached);
  const auto arrived = loop.tick(routeInput(pose(5, 0, 0, -.8), nullptr, 0, 2.1));
  EXPECT_TRUE(arrived.goal_reached);
  EXPECT_DOUBLE_EQ(arrived.cmd_vel.wz, 0);
}

TEST(Executor, StopsWhenGoalReached) {
  auto loop = makeLoop();
  loop.setRoute(route({
      {0.0, 0.0, 0.0},
      {0.2, 0.0, 0.0},
  }));

  const auto out = tickAtRest(loop, routeInput(pose(0.2, 0.0, 0.0, 0.0), nullptr, 0, 1.0));

  EXPECT_FALSE(out.active);
  EXPECT_TRUE(out.goal_reached);
  EXPECT_EQ(out.target_index, 1u);
  EXPECT_DOUBLE_EQ(out.target.x, 0.2);
  EXPECT_EQ(out.cmd_vel.vx, 0.0);
  EXPECT_EQ(out.cmd_vel.wz, 0.0);
}

TEST(Executor, SinglePointBackendPathUsesItsPointAsTheGoal) {
  auto loop = makeLoop();
  loop.setRoute(route({{0.2, 0.0, 0.0}}));

  const auto out =
      tickAtRest(loop, routeInput(pose(0.2, 0.0, 0.0, 0.0), nullptr, 0, 1.0));

  EXPECT_FALSE(out.active);
  EXPECT_TRUE(out.goal_reached);
  EXPECT_EQ(out.target_index, 0U);
  EXPECT_DOUBLE_EQ(out.target.x, 0.2);
}

TEST(Executor, PositionArrivalLeavesStopConfirmationToTheTask) {
  for (double speed : {0., .06}) {
    auto loop = makeLoop();
    loop.setRoute(route({{0, 0, 0}, {1, 0, 0}}, std::nullopt, .12));
    auto input = routeInput(pose(.95, 0, 0, .7), nullptr, 0, 1);
    input.observation.body_velocity_valid = true;
    input.observation.body_linear_velocity = {speed, 0, .04};
    input.observation.body_yaw_rate = .2;
    const auto output = loop.tick(input);
    EXPECT_TRUE(output.goal_reached);
    EXPECT_DOUBLE_EQ(output.cmd_vel.vx, 0);
    EXPECT_DOUBLE_EQ(output.cmd_vel.wz, 0);
    input.mapBody.position.x = .83;
    EXPECT_FALSE(loop.tick(input).goal_reached);
  }
}

TEST(Executor, RequestedGoalAvoidsDoubleTolerance) {
  auto loop = makeScanExecutor();
  auto target = route({{0.0, 0.0, 0.0}, {0.85, 0.0, 0.0}}, std::nullopt, 0.15);
  target.requestedGoal = nav_kernel::Vec3{1.0, 0.0, 0.0};
  loop.setRoute(target);
  auto input = routeInput(pose(0.70, 0.0, 0.0, 0.0), nullptr, 0, 1.0, emptyScanObservation(1.0));
  EXPECT_FALSE(tickAtRest(loop, input).goal_reached);
  loop.resetMotion();
  input.mapBody.position.x = 0.86;
  input.timestampS = 2.0;
  EXPECT_TRUE(tickAtRest(loop, input).goal_reached);

  target.points.back().x = 0.90;
  loop.setRoute(target);
  input.mapBody.position.x = 0.76;
  input.timestampS = 3.0;
  EXPECT_FALSE(tickAtRest(loop, input).goal_reached) << "replacement routes keep the requested goal";
  loop.resetMotion();
  input.mapBody.position.x = 0.86;
  input.timestampS = 4.0;
  EXPECT_TRUE(tickAtRest(loop, input).goal_reached);

  loop.setRoute(route({{0.0, 0.0, 0.0}, {0.5, 0.0, 0.0}}, std::nullopt, 0.1));
  input.mapBody.position.x = 0.5;
  input.timestampS = 5.0;
  EXPECT_TRUE(tickAtRest(loop, input).goal_reached) << "ordinary routes do not inherit a previous task goal";
}

TEST(Executor, RequestedGoalKeepsAbsoluteHeightWithoutTerminalYaw) {
  auto loop = makeScanExecutor();
  auto target = route({{0.0, 0.0, 0.0}, {0.90, 0.0, 0.0}}, 0.6, 0.15);
  target.requestedGoal = nav_kernel::Vec3{1.0, 0.0, 0.0};
  loop.setRoute(target);
  auto input = routeInput(pose(0.90, 0.0, 0.50, 0.6), nullptr, 0, 1.0, emptyScanObservation(1.0));
  EXPECT_FALSE(tickAtRest(loop, input).goal_reached) << "route calibration must not move the absolute task goal";
  loop.setRoute(target);
  input.mapBody = pose(0.90, 0.0, 0.0, 0.0);
  input.timestampS = 2.0;
  input.observation = emptyScanObservation(2.0);
  const auto arrived = loop.tick(input);
  EXPECT_TRUE(arrived.goal_reached);
  EXPECT_DOUBLE_EQ(arrived.cmd_vel.wz, 0);
}

TEST(Executor, ScanFeedbackEntersRequestedGoalRegionWithAdjustedEndpoint) {
  for (const double endpoint : {0.85, 0.90, 1.0}) {
    SCOPED_TRACE(endpoint);
    auto loop = makeScanExecutor();
    auto target = route({{0.0, 0.0, 0.0}, {endpoint, 0.0, 0.0}}, std::nullopt, 0.15);
    target.requestedGoal = nav_kernel::Vec3{1.0, 0.0, 0.0};
    loop.setRoute(target);
    double x = 0.70;
    nav_kernel::Twist velocity{};
    bool reached = false;
    for (int tick = 0; tick < 600 && !reached; ++tick) {
      const double time = 1.0 + tick * 0.05;
      auto observed = emptyScanObservation(time);
      observed.body_velocity_valid = true;
      observed.body_linear_velocity = {velocity.vx, velocity.vy, 0.0};
      auto input = routeInput(pose(x, 0.0, 0.0, 0.0), nullptr, 0, time, observed);
      const auto out = awaitScanOutput([&] { return loop.tick(input); });
      if (out.goal_reached) {
        EXPECT_LE(std::abs(1.0 - x), 0.15);
        reached = true;
      }
      velocity = out.cmd_vel;
      x += velocity.vx * 0.05;
    }
    EXPECT_TRUE(reached) << "software feedback stalled at x=" << x;
  }
}

TEST(Executor, ScanArrivalBeforeEnd) {
  for (double height_error : {0., .11}) {
    SCOPED_TRACE(height_error);
    lingtu::nav::navigation::ExecutorConfig config;
    config.goal_height_tolerance_m = .10;
    config.max_speed = config.follower.maxSpeed = 1.0;
    config.follower.maxAccel = .75;
    config.follower.nominalDt = .02;
    nav_kernel::LocalPlannerParams params;
    params.backend = nav_kernel::LocalPlannerBackend::Scan;
    params.scan.voxelResolution = .1;
    auto executor = makeConfiguredExecutor(config, params);
    auto target = route({{0, 0, .5}, {2, 0, .5}}, std::nullopt, .15);
    target.requestedGoal = nav_kernel::Vec3{2, 0, .5};
    executor.setRoute(target);
    auto observed = emptyScanObservation(1);
    observed.clock_mode = nav_kernel::PlanClockMode::External;
    const auto moving = awaitScanOutput([&] {
      return executor.tick(routeInput(pose(0, 0, .5, 0), nullptr, 0, 1, observed));
    });
    ASSERT_TRUE(moving.tracking.active) << moving.reason;
    ASSERT_LT(moving.tracking.executionTimeS, moving.tracking.durationS);
    observed = emptyScanObservation(1.02);
    observed.clock_mode = nav_kernel::PlanClockMode::External;
    observed.body_velocity_valid = true;
    observed.body_linear_velocity = {.37, 0, 0};
    const auto arrived = executor.tick(routeInput(
        pose(1.90, 0, .5 + height_error, 1.2), nullptr, 0, 1.02, observed));
    if (height_error == 0) {
      EXPECT_TRUE(arrived.goal_reached) << arrived.reason;
      EXPECT_EQ(arrived.reason, "goal_reached");
      EXPECT_DOUBLE_EQ(arrived.cmd_vel.vx, 0);
      EXPECT_DOUBLE_EQ(arrived.cmd_vel.vy, 0);
      EXPECT_DOUBLE_EQ(arrived.cmd_vel.wz, 0);
    } else {
      EXPECT_FALSE(arrived.goal_reached);
    }
  }
}

TEST(Executor, PointArrivalStopsAtGoalBoundary) {
  using namespace lingtu::nav::navigation;
  for (const double tolerance : {.15, .6}) {
    SCOPED_TRACE(tolerance);
    ExecutorConfig config;
    config.max_speed = config.follower.maxSpeed = 1.0;
    config.follower.maxAccel = 2.0;
    config.follower.nominalDt = .02;
    nav_kernel::LocalPlannerParams params;
    params.backend = nav_kernel::LocalPlannerBackend::Scan;
    params.scan.voxelResolution = .1;
    auto executor = makeConfiguredExecutor(config, params);
    executor.setRoute(route({{0, 0, .5}, {2, 0, .5}}, std::nullopt, tolerance));
    nav_kernel::Pose body = pose(0, 0, .5, 0);
    nav_kernel::Twist applied;
    bool crossed_moving = false;
    bool arrived = false;
    for (int tick = 0; tick < 600; ++tick) {
      const double time = 1 + .02 * tick;
      auto observed = emptyScanObservation(time);
      observed.clock_mode = nav_kernel::PlanClockMode::External;
      observed.body_velocity_valid = true;
      observed.body_linear_velocity = {applied.vx, applied.vy, 0};
      observed.body_yaw_rate = applied.wz;
      const auto output = awaitScanOutput([&] {
        return executor.tick(routeInput(body, nullptr, 0, time, observed));
      });
      const double distance = std::abs(2 - body.position.x);
      if (distance <= tolerance &&
          std::hypot(applied.vx, applied.vy) > config.follower.maxAccel * .02) {
        crossed_moving = true;
        EXPECT_TRUE(output.goal_reached) << output.reason;
        EXPECT_DOUBLE_EQ(output.cmd_vel.vx, 0);
        EXPECT_DOUBLE_EQ(output.cmd_vel.vy, 0);
        EXPECT_DOUBLE_EQ(output.cmd_vel.wz, 0);
      }
      applied = output.cmd_vel;
      body.position.x += applied.vx * .02;
      body.position.y += applied.vy * .02;
      body.yaw += applied.wz * .02;
      if (output.goal_reached) {
        arrived = true;
        EXPECT_LE(std::hypot(2 - body.position.x, body.position.y), tolerance);
        EXPECT_NEAR(body.yaw, 0, 1e-6);
        break;
      }
    }
    EXPECT_TRUE(crossed_moving);
    EXPECT_TRUE(arrived) << "final x=" << body.position.x;
  }
}

TEST(Executor, ScanSettlingDriftRetainsTerminalSplineWithoutTurningBack) {
  using namespace lingtu::nav::navigation;
  ExecutorConfig config;
  config.max_speed = config.follower.maxSpeed = .5;
  config.follower.nominalDt = .02;
  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.scan.voxelResolution = .1;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{0, 0, .5}, {2, 0, .5}}, std::nullopt, .15));
  auto body = pose(0, 0, .5, 0);
  nav_kernel::Twist applied;
  double time = 1;
  const auto tick = [&](double measured_speed) {
    auto observed = emptyScanObservation(time);
    observed.clock_mode = nav_kernel::PlanClockMode::External;
    observed.body_velocity_valid = true;
    observed.body_linear_velocity = {measured_speed, 0, 0};
    auto input = routeInput(body, nullptr, 0, time, observed);
    return awaitScanOutput([&] { return executor.tick(input); });
  };
  bool arrived = false;
  for (int i = 0; i < 800; ++i) {
    const auto out = tick(std::abs(applied.vx));
    if (out.goal_reached) { arrived = true; break; }
    applied = out.cmd_vel;
    body.position.x += applied.vx * .02;
    time += .02;
  }
  ASSERT_TRUE(arrived);
  // Recorded failure: settling at 14 cm, then drifting 2 cm past the arrival boundary.
  body.position.x = 2.14;
  time += .02;
  ASSERT_TRUE(tick(0).goal_reached);
  body.position.x = 2.16;
  time += .02;
  auto correction = tick(.02);
  ASSERT_TRUE(correction.tracking.active) << correction.reason;
  EXPECT_FALSE(correction.goal_reached);
  EXPECT_FALSE(correction.tracking.executionFrozen);
  EXPECT_LT(std::abs(correction.tracking.headingErrorRad), .1);
  EXPECT_LT(std::abs(correction.cmd_vel.wz), .1);
  bool returned = false;
  for (int i = 0; i < 150; ++i) {
    applied = correction.cmd_vel;
    body.position.x += applied.vx * .02;
    time += .02;
    correction = tick(applied.vx);
    ASSERT_LT(std::abs(correction.cmd_vel.wz), .1) << correction.reason;
    if (correction.goal_reached) { returned = true; break; }
  }
  EXPECT_TRUE(returned);
  EXPECT_LE(std::abs(body.position.x - 2), .15);
}

TEST(Executor, ScanAcceptsHeightMetadataWithoutLocalFloorEvidence) {
  auto loop=makeScanExecutor();
  auto target=route({{0,0,.35},{2,0,.35}},std::nullopt,.15);
  target.requestedGoal=nav_kernel::Vec3{2,0,.35};
  target.supportHeightM=.35;
  target.supportHeightToleranceM=.05;
  loop.setRoute(std::move(target));
  auto input=routeInput(pose(0,0,.35,0),nullptr,0,1.0,emptyScanObservation(1.0));
  const auto output=awaitScanOutput([&] { return loop.tick(input); });
  EXPECT_TRUE(output.path_found)<<output.reason;
}

TEST(Executor, ScanUsesSeparatePlanarAndHeightGoalTolerances) {
  auto loop = makeScanExecutor();
  loop.setRoute(route(
      {
          {0.0, 0.0, 0.0},
          {1.0, 0.0, 0.20},
      },
      std::nullopt, 0.10));

  loop.tick(routeInput(pose(0.0, 0.0, 0.0, 0.0), nullptr, 0, 1.0));
  const auto reached = tickAtRest(loop, routeInput(pose(0.95, 0.0, 0.0, 0.0), nullptr, 0, 1.1));

  EXPECT_FALSE(reached.active);
  EXPECT_TRUE(reached.goal_reached);
  EXPECT_EQ(reached.reason, "goal_reached");
}

TEST(Executor, ScanReceivesPrediction) {
  auto executor = makeScanExecutor(3.0, .6);
  executor.setRoute({{{0, 0, .5}, {3, 0, .5}}});
  const nav_kernel::PredictedObstacle crossing{{1.0, -.2, .5},
                                                {1.0, .2, .5}, .05, .1, 1};
  const auto tick = [&] {
    constexpr double stamp = 1.0;
    auto obs = emptyScanObservation(stamp);
    obs.predictions = {&crossing, 1, stamp + .35, stamp, .35};
    return executor.tick(routeInput({{0, 0, .5}, 0}, nullptr, 0, stamp, obs));
  };

  const auto out = awaitScanOutput(tick);

  EXPECT_TRUE(out.path_found) << out.reason << ": " << out.local_planner_debug.searchReason;
  ASSERT_FALSE(out.local_path_body.empty());
  EXPECT_EQ(out.prediction_count, 1U);
}

TEST(Executor, ScanAnchorsRouteHeight) {
  auto executor = makeScanExecutor();
  executor.setRoute(route({
      {0.0, 0.0, 0.30},
      {1.0, 1.0, 0.50},
      {4.0, 1.0, 0.50},
  }));
  (void)executor.tick(routeInput(pose(0.0, 0.0, 0.30, 0.0), nullptr, 0, 1.0,
                       emptyScanObservation(1.0)));
  const auto observation = emptyScanObservation(2.0, 2);

  const auto output = awaitScanOutput([&]() {
    return executor.tick(routeInput(pose(1.05, 1.0, 0.30, 0.0), nullptr, 0, 2.0, observation));
  });

  EXPECT_TRUE(output.path_found) << output.reason;
  EXPECT_NE(output.reason, "boundary_hypothesis_failed");
}

TEST(Executor, UsesPerLegInspectionArrivalTolerance) {
  auto loop = makeLoop();
  loop.setRoute(route(
      {
          {0.0, 0.0, 0.0},
          {1.0, 0.0, 0.0},
      },
      std::nullopt, 0.1));

  const auto outside = loop.tick(routeInput(pose(0.7, 0.0, 0.0, 0.0), nullptr, 0, 1.0));
  EXPECT_TRUE(outside.active);
  EXPECT_FALSE(outside.goal_reached);

  const auto inside = tickAtRest(loop, routeInput(pose(0.92, 0.0, 0.0, 0.0), nullptr, 0, 1.1));
  EXPECT_FALSE(inside.active);
  EXPECT_TRUE(inside.goal_reached);
}



TEST(Executor, ScanTeleopDiagonalUsesAxisCapacityWithinFiniteTotalSpeed) {
  for (const double total_limit : {std::sqrt(2.0), 1.2, 0.6}) {
    for (const nav_kernel::Twist intent :
         {nav_kernel::Twist{1, 1, 0}, nav_kernel::Twist{1, 0, 0}}) {
      SCOPED_TRACE("total=" + std::to_string(total_limit) +
                   " vy=" + std::to_string(intent.vy));
      lingtu::nav::navigation::ExecutorConfig config;
      config.max_speed = total_limit;
      config.follower.spline.maxVx = 1.0;
      config.follower.spline.maxVy = 1.0;
      nav_kernel::LocalPlannerParams planner;
      planner.backend = nav_kernel::LocalPlannerBackend::Scan;
      planner.scan.maxVelocity = std::sqrt(2.0);
      planner.scan.voxelResolution = 0.1;
      auto executor = makeConfiguredExecutor(config, planner);
      auto observation = emptyScanObservation(100.0);
      observation.clock_mode = nav_kernel::PlanClockMode::External;
      const auto output = awaitScanOutput([&] {
        return executor.tick(intentInput(pose(0, 0, 0.4, 0), intent, nullptr, 0,
                                         100.0, observation));
      });
      ASSERT_TRUE(output.tracking.active) << output.reason;
      const double expected = std::min(total_limit, std::hypot(intent.vx, intent.vy));
      EXPECT_NEAR(output.tracking.speedLimitMps, expected, 1e-9);
      EXPECT_LE(output.tracking.speedLimitMps, total_limit + 1e-9);
    }
  }
}

TEST(Executor, ScanTeleopIntentPublishesTelemetryAndTracksSpline) {
  auto executor = makeScanExecutor();
  nav_kernel::Twist intent;
  intent.vx = 0.25;
  double now = 1.0;
  const auto tick = [&]() {
    return executor.tick(intentInput(pose(0.0, 0.0, 0.0, 0.0), intent, nullptr, 0,
                                     now, emptyScanObservation(now)));
  };
  auto out = awaitScanOutput(tick);
  ASSERT_TRUE(out.tracking.active) << out.reason;
  EXPECT_DOUBLE_EQ(out.tracking.executionTimeS, 0.0);
  EXPECT_NEAR(out.cmd_vel.vx, 0.0, 1e-9);
  now += 0.05;
  out = tick();

  EXPECT_TRUE(out.active);
  EXPECT_TRUE(out.path_found) << out.reason;
  EXPECT_GE(out.local_path_body.size(), 2U);
  EXPECT_GE(out.local_planner_debug.trajectoryPointCount, 2);
  EXPECT_GT(out.cmd_vel.vx, 0.0);
  EXPECT_LE(std::hypot(out.cmd_vel.vx, out.cmd_vel.vy), 0.25 + 1e-6);
  EXPECT_EQ(out.reason, "teleop_assist_spline_ready");
}

void checkScanHeldLowSpeedIntent(double requested_speed) {
  // Product teleop_avoid limits, with ideal command integration instead of a robot.
  // Require 90% of the requested speed after one second, without exceeding it.
  // The planner acceleration limit constrains spline derivatives, not the
  // follower's position-feedback command; record that command slope separately.
  lingtu::nav::navigation::ExecutorConfig config;
  config.max_speed = 0.75;
  config.teleop_intent_horizon_m = 3.5;
  config.follower.maxAccel = 0.5;
  config.follower.nominalDt = 0.01;
  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.scan.maxVelocity = 0.75;
  params.scan.maxAcceleration = 0.5;
  params.scan.planningHorizon = 3.5;
  params.scan.voxelResolution = 0.10;
  auto executor = makeConfiguredExecutor(config, params);
  auto body = pose(0.0, 0.0, 0.4, 0.0);
  nav_kernel::Twist measured;
  double now = 100.0;
  const auto tick = [&]() {
    auto observation = emptyScanObservation(now);
    observation.clock_mode = nav_kernel::PlanClockMode::External;
    observation.body_velocity_valid = true;
    observation.body_linear_velocity = {measured.vx, measured.vy, 0.0};
    observation.body_yaw_rate = measured.wz;
    return executor.tick(intentInput(body, {requested_speed, 0.0, 0.0}, nullptr, 0, now, observation));
  };
  const auto initializing = std::chrono::steady_clock::now();
  auto output = awaitScanOutput(tick);
  const double initialization_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - initializing).count();
  ASSERT_TRUE(output.tracking.active) << output.reason;
  std::printf("SCAN_LOW_SPEED requested_mps=%.6f initialization_ms=%.6f initial_duration_s=%.6f controls=%d\n",
              requested_speed, initialization_ms, output.tracking.durationS,
              output.local_planner_debug.trajectoryPointCount);
  testing::Test::RecordProperty("requested_speed_mps", std::to_string(requested_speed));
  testing::Test::RecordProperty("initialization_ms", std::to_string(initialization_ms));
  testing::Test::RecordProperty("initial_duration_s", std::to_string(output.tracking.durationS));
  double preview_speed = 0.0;
  double preview_acceleration = 0.0;
  const auto &preview = output.local_path_map;
  ASSERT_GE(preview.size(), 3U);
  const double preview_dt = output.tracking.durationS / (preview.size() - 1U);
  nav_kernel::Vec3 previous_preview_velocity;
  for (std::size_t index = 1; index < preview.size(); ++index) {
    const nav_kernel::Vec3 velocity{
        (preview[index].x - preview[index - 1U].x) / preview_dt,
        (preview[index].y - preview[index - 1U].y) / preview_dt,
        (preview[index].z - preview[index - 1U].z) / preview_dt};
    preview_speed = std::max(preview_speed,
        std::sqrt(velocity.x * velocity.x + velocity.y * velocity.y + velocity.z * velocity.z));
    if (index > 1U) {
      const double ax = (velocity.x - previous_preview_velocity.x) / preview_dt;
      const double ay = (velocity.y - previous_preview_velocity.y) / preview_dt;
      const double az = (velocity.z - previous_preview_velocity.z) / preview_dt;
      preview_acceleration = std::max(preview_acceleration, std::sqrt(ax * ax + ay * ay + az * az));
    }
    previous_preview_velocity = velocity;
  }
  // Preview differences describe this sampling resolution, not an analytic bound.
  std::printf("SCAN_LOW_SPEED preview_dt_s=%.6f preview_max_speed=%.9f "
              "preview_max_acceleration=%.9f\n", preview_dt, preview_speed, preview_acceleration);
  testing::Test::RecordProperty("preview_sampled_max_speed_mps", std::to_string(preview_speed));
  testing::Test::RecordProperty("preview_sampled_max_acceleration_mps2", std::to_string(preview_acceleration));

  const auto first_id = output.tracking.trajectoryId;
  const auto started = std::chrono::steady_clock::now();
  double max_speed = 0.0;
  double max_acceleration = 0.0;
  int max_acceleration_step = 0;
  nav_kernel::Twist max_acceleration_previous_cmd, max_acceleration_cmd;
  nav_kernel::Pose max_acceleration_pose;
  nav_kernel::FollowerTracking max_acceleration_tracking;
  double speed_at_one_second = 0.0;
  for (int step = 1; step <= 400; ++step) {
    constexpr double dt = 0.01;
    measured = output.cmd_vel;
    const double c = std::cos(body.yaw);
    const double s = std::sin(body.yaw);
    body.position.x += (c * measured.vx - s * measured.vy) * dt;
    body.position.y += (s * measured.vx + c * measured.vy) * dt;
    body.yaw += measured.wz * dt;
    now = 100.0 + step * dt;
    std::this_thread::sleep_until(started + std::chrono::milliseconds(step * 10));
    output = tick();
    ASSERT_TRUE(output.tracking.active) << "step=" << step << " " << output.reason;
    const double speed = std::hypot(output.cmd_vel.vx, output.cmd_vel.vy);
    max_speed = std::max(max_speed, speed);
    const double acceleration = std::hypot(
        output.cmd_vel.vx - measured.vx, output.cmd_vel.vy - measured.vy) / dt;
    if (acceleration > max_acceleration) {
      max_acceleration = acceleration;
      max_acceleration_step = step;
      max_acceleration_previous_cmd = measured;
      max_acceleration_cmd = output.cmd_vel;
      max_acceleration_pose = body;
      max_acceleration_tracking = output.tracking;
    }
    if (step == 100) speed_at_one_second = speed;
    if (step == 50 || step == 100 || step == 200 || step == 400) {
      std::printf("SCAN_LOW_SPEED elapsed_s=%.2f speed_mps=%.9f x_m=%.9f "
                  "trajectory_id=%lld execution_s=%.6f duration_s=%.6f frozen=%d\n",
                  step * dt, speed, body.position.x,
                  static_cast<long long>(output.tracking.trajectoryId),
                  output.tracking.executionTimeS, output.tracking.durationS,
                  output.tracking.executionFrozen ? 1 : 0);
      testing::Test::RecordProperty("speed_at_" + std::to_string(step * 10) + "ms", std::to_string(speed));
    }
  }
  testing::Test::RecordProperty("maximum_speed_mps", std::to_string(max_speed));
  testing::Test::RecordProperty("maximum_command_acceleration_mps2", std::to_string(max_acceleration));
  testing::Test::RecordProperty("maximum_command_acceleration_time_s", std::to_string(max_acceleration_step * 0.01));
  std::printf("SCAN_LOW_SPEED max_command_acceleration=%.9f at_elapsed_s=%.2f\n",
              max_acceleration, max_acceleration_step * 0.01);
  std::printf("SCAN_LOW_SPEED peak_acceleration previous_cmd=(%.9f,%.9f,%.9f) "
              "command=(%.9f,%.9f,%.9f) pose=(%.9f,%.9f,%.9f,%.9f) "
              "trajectory_id=%lld execution_s=%.9f position_error_m=%.9f speed_limit_mps=%.9f\n",
              max_acceleration_previous_cmd.vx, max_acceleration_previous_cmd.vy,
              max_acceleration_previous_cmd.wz, max_acceleration_cmd.vx,
              max_acceleration_cmd.vy, max_acceleration_cmd.wz,
              max_acceleration_pose.position.x, max_acceleration_pose.position.y,
              max_acceleration_pose.position.z, max_acceleration_pose.yaw,
              static_cast<long long>(max_acceleration_tracking.trajectoryId),
              max_acceleration_tracking.executionTimeS,
              max_acceleration_tracking.positionErrorM, max_acceleration_tracking.speedLimitMps);
  EXPECT_LE(max_speed, requested_speed + 1e-6);
  EXPECT_GE(speed_at_one_second, requested_speed * 0.9);
  EXPECT_EQ(output.tracking.trajectoryId, first_id)
      << "Less than one metre of travel must not restart the stable reference";
  EXPECT_NEAR(output.tracking.executionTimeS, 4.0, 1e-8);
  measured = output.cmd_vel;
  now += 0.01;
  auto stopped = executor.tick(intentInput(body, {}, nullptr, 0, now, emptyScanObservation(now)));
  EXPECT_FALSE(stopped.tracking.active);
  EXPECT_DOUBLE_EQ(stopped.cmd_vel.vx, 0.0);
  EXPECT_DOUBLE_EQ(stopped.cmd_vel.vy, 0.0);
}

TEST(Executor, ScanOneMeterPerSecondIntentResponseWithIdealFeedback) {
  struct ResponseCase {
    nav_kernel::Twist intent;
    double commandAcceleration;
    double plannerAcceleration;
    const char *name;
  };
  for (const auto &scenario_case : std::vector<ResponseCase>{
           {{1, 0, 0}, 1.0, 1.0, "baseline_forward_a1"},
           {{1, 1, 0}, 1.0, 1.0, "baseline_diagonal_a1"},
           {{1, 0, 0}, 2.0, 2.0, "current_forward_a2"},
           {{1, 1, 0}, 2.0, 2.0, "current_diagonal_a2"}}) {
    const auto intent = scenario_case.intent;
    const char *scenario = scenario_case.name;
    SCOPED_TRACE(scenario);
    const double requested_norm = std::hypot(intent.vx, intent.vy);
    lingtu::nav::navigation::ExecutorConfig config;
    config.max_speed = std::sqrt(2.0);
    config.teleop_intent_horizon_m = 3.5;
    config.follower.maxAccel = scenario_case.commandAcceleration;
    config.follower.maxYawAccelRadS2 = 2.0;
    config.follower.nominalDt = 0.01;
    config.follower.spline.maxVx = 1.0;
    config.follower.spline.maxVy = 1.0;
    nav_kernel::LocalPlannerParams params;
    params.backend = nav_kernel::LocalPlannerBackend::Scan;
    params.scan.maxVelocity = std::sqrt(2.0);
    params.scan.maxAcceleration = scenario_case.plannerAcceleration;
    params.scan.planningHorizon = 3.5;
    params.scan.voxelResolution = 0.1;
    auto executor = makeConfiguredExecutor(config, params);
    auto body = pose(0, 0, 0.4, 0);
    nav_kernel::Twist measured;
    double now = 100.0;
    const auto tick = [&](nav_kernel::Twist request) {
      auto observation = emptyScanObservation(now);
      observation.clock_mode = nav_kernel::PlanClockMode::External;
      observation.body_velocity_valid = true;
      observation.body_linear_velocity = {measured.vx, measured.vy, 0};
      observation.body_yaw_rate = measured.wz;
      return executor.tick(intentInput(body, request, nullptr, 0, now, observation));
    };
    const auto initializing = std::chrono::steady_clock::now();
    auto output = awaitScanOutput([&] { return tick(intent); });
    const double initialization_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - initializing).count();
    ASSERT_TRUE(output.tracking.active) << output.reason;
    std::printf("SCAN_RESPONSE scenario=%s requested_norm=%.9f command_acceleration=%.3f "
                "planner_acceleration=%.3f initialization_ms=%.3f "
                "initial_duration_s=%.6f\n", scenario, requested_norm,
                config.follower.maxAccel, params.scan.maxAcceleration,
                initialization_ms, output.tracking.durationS);
    double first_ninety_s = -1.0;
    double first_ninety_distance_m = -1.0;
    double distance = 0.0;
    double max_speed = 0.0;
    double max_lateral_speed = 0.0;
    double max_lateral_distance = 0.0;
    double min_post_cruise_progress_speed = std::numeric_limits<double>::infinity();
    int frozen_frames = 0;
    int no_trajectory_frames = 0;
    auto previous_trajectory_id = output.tracking.trajectoryId;
    const auto started = std::chrono::steady_clock::now();
    for (int step = 1; step <= 300; ++step) {
      constexpr double dt = 0.01;
      measured = output.cmd_vel;
      const double c = std::cos(body.yaw);
      const double s = std::sin(body.yaw);
      body.position.x += (c * measured.vx - s * measured.vy) * dt;
      body.position.y += (s * measured.vx + c * measured.vy) * dt;
      body.yaw += measured.wz * dt;
      distance += std::hypot(measured.vx, measured.vy) * dt;
      now = 100.0 + step * dt;
      std::this_thread::sleep_until(started + std::chrono::milliseconds(step * 10));
      output = tick(intent);
      const double speed = std::hypot(output.cmd_vel.vx, output.cmd_vel.vy);
      max_speed = std::max(max_speed, speed);
      const double lateral_speed = std::abs(
          output.cmd_vel.vx * intent.vy - output.cmd_vel.vy * intent.vx) / requested_norm;
      max_lateral_speed = std::max(max_lateral_speed, lateral_speed);
      max_lateral_distance = std::max(max_lateral_distance, std::abs(
          body.position.x * intent.vy - body.position.y * intent.vx) / requested_norm);
      if (first_ninety_s < 0.0 && speed >= 0.9 * requested_norm) {
        first_ninety_s = step * dt;
        first_ninety_distance_m = distance;
      }
      frozen_frames += output.trajectory_frozen ? 1 : 0;
      no_trajectory_frames += output.tracking.active ? 0 : 1;
      if (output.tracking.trajectoryId != previous_trajectory_id) {
        previous_trajectory_id = output.tracking.trajectoryId;
        const auto &points = output.local_path_map;
        std::printf("SCAN_RESPONSE_REPLAN scenario=%s elapsed_s=%.2f trajectory_id=%lld "
                    "body_x=%.9f body_y=%.9f duration_s=%.9f execution_s=%.9f position_error=%.9f "
                    "first_x=%.9f first_y=%.9f next_x=%.9f next_y=%.9f last_x=%.9f last_y=%.9f\n",
                    scenario, step * dt, static_cast<long long>(output.tracking.trajectoryId),
                    body.position.x, body.position.y, output.tracking.durationS,
                    output.tracking.executionTimeS, output.tracking.positionErrorM,
                    points.empty() ? 0.0 : points.front().x,
                    points.empty() ? 0.0 : points.front().y,
                    points.size() < 2 ? 0.0 : points[1].x,
                    points.size() < 2 ? 0.0 : points[1].y,
                    points.empty() ? 0.0 : points.back().x,
                    points.empty() ? 0.0 : points.back().y);
      }
      const double progress_speed =
          (output.cmd_vel.vx * intent.vx + output.cmd_vel.vy * intent.vy) / requested_norm;
      EXPECT_GE(progress_speed, -1e-6) << "empty-world held input reversed at step=" << step;
      if (first_ninety_s >= 0.0) {
        min_post_cruise_progress_speed = std::min(min_post_cruise_progress_speed, progress_speed);
        EXPECT_GE(progress_speed, 0.5 * requested_norm)
            << "empty-world held input collapsed after reaching cruise at step=" << step;
      }
      EXPECT_LE(speed, requested_norm + 1e-6) << "step=" << step;
      EXPECT_LE(std::abs(output.cmd_vel.vx), 1.0 + 1e-6);
      EXPECT_LE(std::abs(output.cmd_vel.vy), 1.0 + 1e-6);
      if (step == 50 || step == 100 || step == 150 || step == 200 || step == 300) {
        std::printf("SCAN_RESPONSE scenario=%s elapsed_s=%.2f vx=%.9f vy=%.9f "
                    "speed=%.9f distance_m=%.9f trajectory_id=%lld frozen=%d active=%d reason=%s\n",
                    scenario, step * dt, output.cmd_vel.vx, output.cmd_vel.vy,
                    speed, distance, static_cast<long long>(output.tracking.trajectoryId),
                    output.trajectory_frozen ? 1 : 0, output.tracking.active ? 1 : 0,
                    output.reason.c_str());
      }
    }
    std::printf("SCAN_RESPONSE_SUMMARY scenario=%s first_90pct_s=%.3f first_90pct_distance_m=%.9f max_speed=%.9f "
                "distance_m=%.9f min_post_cruise_progress_speed=%.9f max_lateral_speed=%.9f "
                "max_lateral_distance=%.9f frozen_frames=%d no_trajectory_frames=%d\n",
                scenario, first_ninety_s, first_ninety_distance_m, max_speed, distance,
                min_post_cruise_progress_speed, max_lateral_speed, max_lateral_distance,
                frozen_frames, no_trajectory_frames);
    const std::string prefix = std::string(scenario) + "_";
    testing::Test::RecordProperty(prefix + "first_90pct_s", std::to_string(first_ninety_s));
    testing::Test::RecordProperty(prefix + "first_90pct_distance_m", std::to_string(first_ninety_distance_m));
    testing::Test::RecordProperty(prefix + "distance_m", std::to_string(distance));
    testing::Test::RecordProperty(prefix + "min_post_cruise_progress_speed",
                                  std::to_string(min_post_cruise_progress_speed));
    testing::Test::RecordProperty(prefix + "max_lateral_speed", std::to_string(max_lateral_speed));
    testing::Test::RecordProperty(prefix + "max_lateral_distance", std::to_string(max_lateral_distance));
    testing::Test::RecordProperty(prefix + "frozen_frames", frozen_frames);
    testing::Test::RecordProperty(prefix + "no_trajectory_frames", no_trajectory_frames);
    EXPECT_GE(first_ninety_s, 0.0) << "did not reach 90% within the observed three seconds";
    EXPECT_LE(first_ninety_s, 3.0);
    EXPECT_LE(max_lateral_speed, 1e-6)
        << "a straight empty-world request must retain its direction after replanning";
    EXPECT_LE(max_lateral_distance, 1e-6);
    now += 0.01;
    measured = output.cmd_vel;
    const auto stopped = tick({});
    std::printf("SCAN_RESPONSE_RELEASE scenario=%s vx=%.9f vy=%.9f wz=%.9f active=%d reason=%s\n",
                scenario, stopped.cmd_vel.vx, stopped.cmd_vel.vy, stopped.cmd_vel.wz,
                stopped.tracking.active ? 1 : 0, stopped.reason.c_str());
    EXPECT_DOUBLE_EQ(stopped.cmd_vel.vx, 0.0);
    EXPECT_DOUBLE_EQ(stopped.cmd_vel.vy, 0.0);
    EXPECT_DOUBLE_EQ(stopped.cmd_vel.wz, 0.0);
    EXPECT_FALSE(stopped.tracking.active);
  }
}

namespace {

struct PreviewMotionEstimate {
  nav_kernel::Vec3 position{}, velocity{}, acceleration{};
};

// Public Executor previews are uniform-time samples. These finite differences
// aid handoff diagnosis; exact spline derivative checks live in planner tests.
PreviewMotionEstimate previewMotionEstimate(
    const lingtu::nav::navigation::ExecutionOutput &output, double time) {
  PreviewMotionEstimate estimate;
  const auto &points = output.local_path_map;
  if (points.size() < 3U || output.tracking.durationS <= 0.0) return estimate;
  const double dt = output.tracking.durationS / (points.size() - 1U);
  const double sample = std::clamp(time / dt, 0.0, static_cast<double>(points.size() - 1U));
  const std::size_t index = std::clamp(static_cast<std::size_t>(sample),
                                     std::size_t{1}, points.size() - 2U);
  const double offset = sample - static_cast<double>(index);
  const auto component = [&](double before, double center, double after,
                             double &position, double &velocity, double &acceleration) {
    const double first = (after - before) * 0.5;
    const double second = after - 2.0 * center + before;
    position = center + offset * first + 0.5 * offset * offset * second;
    velocity = (first + offset * second) / dt;
    acceleration = second / (dt * dt);
  };
  component(points[index - 1U].x, points[index].x, points[index + 1U].x,
            estimate.position.x, estimate.velocity.x, estimate.acceleration.x);
  component(points[index - 1U].y, points[index].y, points[index + 1U].y,
            estimate.position.y, estimate.velocity.y, estimate.acceleration.y);
  component(points[index - 1U].z, points[index].z, points[index + 1U].z,
            estimate.position.z, estimate.velocity.z, estimate.acceleration.z);
  return estimate;
}

void checkScanSustainedIntentContinuity(const char *scenario, nav_kernel::Twist initial,
                                      nav_kernel::Twist next, bool change_direction,
                                      bool use_product_motion_limits = false) {
  SCOPED_TRACE(scenario);
  lingtu::nav::navigation::ExecutorConfig config;
  config.max_speed = std::sqrt(2.0);
  config.teleop_intent_horizon_m = 3.5;
  config.follower.maxAccel = 2.0;
  config.follower.maxYawAccelRadS2 = 2.0;
  config.follower.nominalDt = 0.01;
  config.follower.spline.maxVx = 1.0;
  config.follower.spline.maxVy = 1.0;
  if (use_product_motion_limits) {
    const nav_kernel::FollowerParams shared_limits;
    config.follower.maxAccel = shared_limits.maxAccel;
    config.follower.maxYawAccelRadS2 = shared_limits.maxYawAccelRadS2;
    config.follower.maxYawRateRadS =
        lingtu::settings::teleop::native_nav::teleop::max_yaw_rate_rad_s;
    config.follower.spline.maxYawRateRadS = config.follower.maxYawRateRadS;
  }
  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.scan.maxVelocity = std::sqrt(2.0);
  params.scan.maxAcceleration = config.follower.maxAccel;
  params.scan.planningHorizon = 3.5;
  params.scan.voxelResolution = 0.1;
  auto executor = makeConfiguredExecutor(config, params);
  // Ten seconds of diagonal travel plus the moving intent horizon stays inside
  // this fixture's observed collision volume.
  lingtu::nav::tests::CollisionBitmap empty_world({-30, -30, -2}, {30, 30, 3}, 0.1);
  auto body = pose(0, 0, 0.4, 0);
  nav_kernel::Twist measured;
  double now = 100.0;
  const auto tick = [&](nav_kernel::Twist request) {
    auto observation = emptyScanObservation(now);
    observation.collision = empty_world.view(now);
    observation.clock_mode = nav_kernel::PlanClockMode::External;
    observation.body_velocity_valid = true;
    observation.body_linear_velocity = {measured.vx, measured.vy, 0};
    observation.body_yaw_rate = measured.wz;
    return executor.tick(intentInput(body, request, nullptr, 0, now, observation));
  };
  auto output = awaitScanOutput([&] { return tick(initial); });
  ASSERT_TRUE(output.tracking.active) << output.reason;
  constexpr double dt = 0.01;
  double first_ninety = -1.0, distance = 0.0;
  double steady_min = std::numeric_limits<double>::infinity(), steady_max = 0.0;
  double steady_error_squared = 0.0, max_handoff_command_delta = 0.0;
  double max_steady_lateral = 0.0;
  int steady_frames = 0, frozen_frames = 0, inactive_frames = 0, handoffs = 0;
  int below_ninetyfive_frames = 0;
  const auto started = std::chrono::steady_clock::now();
  for (int step = 1; step <= 1000; ++step) {
    const double elapsed = step * dt;
    const auto request = change_direction && step >= 500 ? next : initial;
    const double requested_norm = std::hypot(request.vx, request.vy);
    const auto previous = std::move(output);
    measured = previous.cmd_vel;
    const double c = std::cos(body.yaw), s = std::sin(body.yaw);
    body.position.x += (c * measured.vx - s * measured.vy) * dt;
    body.position.y += (s * measured.vx + c * measured.vy) * dt;
    body.yaw += measured.wz * dt;
    distance += std::hypot(measured.vx, measured.vy) * dt;
    now = 100.0 + elapsed;
    std::this_thread::sleep_until(started + std::chrono::milliseconds(step * 10));
    output = tick(request);
    const double speed = std::hypot(output.cmd_vel.vx, output.cmd_vel.vy);
    const double progress = (output.cmd_vel.vx * request.vx + output.cmd_vel.vy * request.vy) /
                            requested_norm;
    if (first_ninety < 0.0 && progress >= 0.9 * requested_norm) first_ninety = elapsed;
    frozen_frames += output.trajectory_frozen ? 1 : 0;
    inactive_frames += output.tracking.active ? 0 : 1;
    if (output.tracking.active && previous.tracking.active &&
        output.tracking.trajectoryId != previous.tracking.trajectoryId) {
      ++handoffs;
      const auto outgoing = previewMotionEstimate(previous, previous.tracking.executionTimeS + dt);
      const auto incoming = previewMotionEstimate(output, output.tracking.executionTimeS);
      const auto boundary = previewMotionEstimate(output, 0.0);
      const double command_delta = std::hypot(output.cmd_vel.vx - measured.vx,
                                               output.cmd_vel.vy - measured.vy);
      max_handoff_command_delta = std::max(max_handoff_command_delta, command_delta);
      std::printf("SCAN_CONTINUITY_HANDOFF scenario=%s elapsed_s=%.3f old_id=%lld new_id=%lld "
                  "old_time=%.6f new_time=%.6f duration=%.6f body_p=(%.9f,%.9f) "
                  "old_cmd=(%.9f,%.9f) new_cmd=(%.9f,%.9f) command_delta=%.9f "
                  "preview_estimated_old_p=(%.9f,%.9f) old_v=(%.9f,%.9f) old_a=(%.9f,%.9f) "
                  "preview_estimated_new_p=(%.9f,%.9f) new_v=(%.9f,%.9f) new_a=(%.9f,%.9f) "
                  "preview_estimated_boundary_p=(%.9f,%.9f) boundary_v=(%.9f,%.9f) boundary_a=(%.9f,%.9f)\n",
                  scenario, elapsed, static_cast<long long>(previous.tracking.trajectoryId),
                  static_cast<long long>(output.tracking.trajectoryId), previous.tracking.executionTimeS,
                  output.tracking.executionTimeS, output.tracking.durationS, body.position.x, body.position.y,
                  measured.vx, measured.vy, output.cmd_vel.vx, output.cmd_vel.vy, command_delta,
                  outgoing.position.x, outgoing.position.y, outgoing.velocity.x, outgoing.velocity.y,
                  outgoing.acceleration.x, outgoing.acceleration.y, incoming.position.x, incoming.position.y,
                  incoming.velocity.x, incoming.velocity.y, incoming.acceleration.x, incoming.acceleration.y,
                  boundary.position.x, boundary.position.y, boundary.velocity.x, boundary.velocity.y,
                  boundary.acceleration.x, boundary.acceleration.y);
    }
    const double steady_start = use_product_motion_limits ? 6.0 : 3.0;
    const bool steady = elapsed >= steady_start &&
                        (!change_direction || elapsed < 5.0 || elapsed >= 7.0);
    if (steady) {
      const double ratio = progress / requested_norm;
      steady_min = std::min(steady_min, ratio);
      steady_max = std::max(steady_max, ratio);
      steady_error_squared += (ratio - 1.0) * (ratio - 1.0);
      max_steady_lateral = std::max(max_steady_lateral,
          std::abs(output.cmd_vel.vx * request.vy - output.cmd_vel.vy * request.vx) / requested_norm);
      ++steady_frames;
      below_ninetyfive_frames += ratio < 0.95 ? 1 : 0;
    }
    EXPECT_LE(speed, requested_norm + 1e-6) << "elapsed=" << elapsed;
    EXPECT_LE(std::abs(output.cmd_vel.vx), 1.0 + 1e-6);
    EXPECT_LE(std::abs(output.cmd_vel.vy), 1.0 + 1e-6);
    if (step % 10 == 0 || step == 499 || step == 500 || step == 501) {
      std::printf("SCAN_CONTINUITY_SAMPLE scenario=%s elapsed_s=%.3f request=(%.6f,%.6f) "
                  "cmd=(%.9f,%.9f) progress=%.9f speed=%.9f trajectory_id=%lld "
                  "execution_s=%.6f frozen=%d active=%d reason=%s\n", scenario, elapsed,
                  request.vx, request.vy, output.cmd_vel.vx, output.cmd_vel.vy, progress, speed,
                  static_cast<long long>(output.tracking.trajectoryId), output.tracking.executionTimeS,
                  output.trajectory_frozen ? 1 : 0, output.tracking.active ? 1 : 0, output.reason.c_str());
    }
  }
  const double rms = std::sqrt(steady_error_squared / std::max(1, steady_frames));
  std::printf("SCAN_CONTINUITY_SUMMARY scenario=%s duration_s=10.000 first_90pct_s=%.3f "
              "distance_m=%.9f steady_min_ratio=%.9f steady_max_ratio=%.9f "
              "steady_peak_to_peak_ratio=%.9f steady_rms_error_ratio=%.9f "
              "below_95pct_frames=%d steady_frames=%d max_steady_lateral=%.9f "
              "handoffs=%d max_handoff_command_delta=%.9f frozen_frames=%d inactive_frames=%d\n",
              scenario, first_ninety, distance, steady_min, steady_max, steady_max - steady_min, rms,
              below_ninetyfive_frames, steady_frames, max_steady_lateral, handoffs,
              max_handoff_command_delta, frozen_frames, inactive_frames);
  EXPECT_GE(first_ninety, 0.0);
  EXPECT_LE(first_ninety, use_product_motion_limits ? 4.0 : 3.0);
  EXPECT_GT(handoffs, 1) << "the fixture must exercise repeated trajectory replacement";
  const double minimumSteadyRatio = use_product_motion_limits ? 0.85 : 0.95;
  EXPECT_GE(steady_min, minimumSteadyRatio)
      << "held empty-world intent must not brake periodically after settling";
  EXPECT_EQ(frozen_frames, 0);
  if (!change_direction) {
    EXPECT_EQ(inactive_frames, 0);
    EXPECT_LE(max_steady_lateral, 1e-6);
  }
  now += dt;
  measured = output.cmd_vel;
  const auto stopped = tick({});
  EXPECT_DOUBLE_EQ(stopped.cmd_vel.vx, 0.0);
  EXPECT_DOUBLE_EQ(stopped.cmd_vel.vy, 0.0);
  EXPECT_DOUBLE_EQ(stopped.cmd_vel.wz, 0.0);
  EXPECT_FALSE(stopped.tracking.active);
}

}  // namespace

TEST(Executor, ScanSustainedIntentDoesNotBrakeAtReplansWithIdealFeedback) {
  checkScanSustainedIntentContinuity("forward", {1, 0, 0}, {}, false);
  checkScanSustainedIntentContinuity("diagonal", {1, 1, 0}, {}, false);
}

TEST(Executor, ScanProductMotionLimitsKeepSustainedIntentAcrossReplans) {
  checkScanSustainedIntentContinuity("product_forward", {1, 0, 0}, {}, false, true);
  checkScanSustainedIntentContinuity("product_diagonal", {1, 1, 0}, {}, false, true);
}

TEST(Executor, ScanDirChangeRecoversCruiseAcrossReplans) {
  const double diagonal = std::sqrt(0.5);
  checkScanSustainedIntentContinuity("turn_left", {1, 0, 0}, {diagonal, diagonal, 0}, true);
  checkScanSustainedIntentContinuity("turn_right", {1, 0, 0}, {diagonal, -diagonal, 0}, true);
}

TEST(Executor, ScanHeldLowSpeedIntentAcceleratesWithoutRepeatedRestart) {
  checkScanHeldLowSpeedIntent(0.2);
}

TEST(Executor, ScanHeldVeryLowSpeedIntentReportsPlanningCostAndResponse) {
  checkScanHeldLowSpeedIntent(0.05);
}

TEST(Executor, ScanMotionIntentPublishedSplineHonorsExactDerivativeLimits) {
  struct Scenario {
    double speed;
    nav_kernel::Vec3 initial_velocity;
    double direction_rad{0.0};
  };
  for (const auto &scenario : std::vector<Scenario>{
           {0.2, {}}, {0.05, {}}, {0.2, {0.1, 0.0, 0.0}},
           {0.2, {-0.1, 0.0, 0.0}}, {0.2, {0.0, 0.1, 0.0}},
           {0.2, {}, M_PI * 0.25}}) {
    SCOPED_TRACE("speed=" + std::to_string(scenario.speed) +
                 " initial_vx=" + std::to_string(scenario.initial_velocity.x) +
                 " initial_vy=" + std::to_string(scenario.initial_velocity.y));
    nav_kernel::LocalPlannerParams params;
    params.backend = nav_kernel::LocalPlannerBackend::Scan;
    params.scan.maxVelocity = 0.75;
    params.scan.maxAcceleration = 0.5;
    params.scan.planningHorizon = 3.5;
    params.scan.voxelResolution = 0.10;
    nav_kernel::LocalPlanner planner(params);
    ASSERT_TRUE(planner.configure());
    const std::vector<nav_kernel::Vec3> route{
        {0.0, 0.0, 0.4},
        {3.5 * std::cos(scenario.direction_rad), 3.5 * std::sin(scenario.direction_rad), 0.4}};
    nav_kernel::LocalPlanRequest request;
    request.robot.pose = {route.front(), 0.0};
    request.robot.kinematics.valid = true;
    request.robot.kinematics.linearVelocity = scenario.initial_velocity;
    request.objective = nav_kernel::MotionIntentTarget{
        {scenario.direction_rad * 180.0 / M_PI, scenario.speed / 0.75, 3.5, 90.0},
        {route.data(), static_cast<int>(route.size()), 1U}};
    request.maxLinearSpeedMps = scenario.speed;
    request.identity = {1U, 1U};
    request.clock = {100.0, false, nav_kernel::PlanClockMode::External};
    request.environment.collision = emptyScanObservation(100.0).collision;
    auto plan = planner.plan(request);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (!plan.ready() && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      plan = planner.plan(request);
    }
    EXPECT_TRUE(plan.ready()) << planner.debugSnapshot().searchReason;
    if (!plan.ready()) continue;
    const auto *target = plan.spline();
    ASSERT_NE(target, nullptr);
    ASSERT_GT(target->knots.size(), 1U);
    Eigen::MatrixXd points(3, static_cast<Eigen::Index>(target->controls.size()));
    for (std::size_t index = 0; index < target->controls.size(); ++index) {
      const auto &point = target->controls[index];
      points.col(static_cast<Eigen::Index>(index)) << point.x, point.y, point.z;
    }
    Eigen::VectorXd knots(static_cast<Eigen::Index>(target->knots.size()));
    for (std::size_t index = 0; index < target->knots.size(); ++index)
      knots[static_cast<Eigen::Index>(index)] = target->knots[index];
    nav_kernel::local::scan::upstream::UniformBspline position(
        points, target->order, target->knots[1] - target->knots[0]);
    position.setKnot(knots);
    const auto velocity = position.getDerivative();
    const auto acceleration = velocity.getDerivative();
    const double duration = position.getTimeSum();
    const int samples = std::max(1, static_cast<int>(std::ceil(duration / 0.005)));
    double maximum_speed = 0.0;
    double maximum_acceleration = 0.0;
    double maximum_speed_time = 0.0;
    double maximum_acceleration_time = 0.0;
    for (int index = 0; index <= samples; ++index) {
      const double time = duration * static_cast<double>(index) / samples;
      const double speed = velocity.evaluateDeBoorT(time).norm();
      const double accel = acceleration.evaluateDeBoorT(time).norm();
      if (speed > maximum_speed) {
        maximum_speed = speed;
        maximum_speed_time = time;
      }
      if (accel > maximum_acceleration) {
        maximum_acceleration = accel;
        maximum_acceleration_time = time;
      }
    }
    const Eigen::Vector3d initial_position = position.evaluateDeBoorT(0.0);
    const Eigen::Vector3d initial_velocity = velocity.evaluateDeBoorT(0.0);
    const Eigen::Vector3d initial_acceleration = acceleration.evaluateDeBoorT(0.0);
    const Eigen::Vector3d source_position(route.front().x, route.front().y, route.front().z);
    const Eigen::Vector3d source_velocity(scenario.initial_velocity.x,
                                         scenario.initial_velocity.y,
                                         scenario.initial_velocity.z);
    const double initial_position_error = (initial_position - source_position).norm();
    const double initial_velocity_error = (initial_velocity - source_velocity).norm();
    std::printf("SCAN_EXACT_DERIVATIVES request=%.6f direction_rad=%.6f source_v=(%.6f,%.6f,%.6f) "
                "duration=%.9f controls=%zu max_v=%.9f max_a=%.9f max_v_t=%.9f max_a_t=%.9f "
                "v0=(%.9f,%.9f,%.9f) a0=(%.9f,%.9f,%.9f)\n",
                scenario.speed, scenario.direction_rad, scenario.initial_velocity.x, scenario.initial_velocity.y,
                scenario.initial_velocity.z, duration, target->controls.size(),
                maximum_speed, maximum_acceleration, maximum_speed_time,
                maximum_acceleration_time, initial_velocity.x(),
                initial_velocity.y(), initial_velocity.z(), initial_acceleration.x(),
                initial_acceleration.y(), initial_acceleration.z());
    std::printf("SCAN_EXACT_BOUNDARY initial_position_error_m=%.12f "
                "initial_velocity_error_mps=%.12f initial_acceleration_norm=%.12f\n",
                initial_position_error, initial_velocity_error, initial_acceleration.norm());
    // Evaluate the actual derivative splines, not differences of the preview.
    EXPECT_LE(maximum_speed, scenario.speed + 1e-6);
    EXPECT_LE(maximum_acceleration, 0.5 + 1e-5);
    // MotionIntent restores its measured initial P/V/A analytically after time
    // scaling; this tolerance covers floating-point arithmetic, not retiming loss.
    EXPECT_LE(initial_position_error, 1e-8);
    EXPECT_LE(initial_velocity_error, 1e-8);
    EXPECT_LE(initial_acceleration.norm(), 1e-8);
  }
}

TEST(Executor, ScanExtClockPausesSyncPlannerFollower) {
  auto executor = makeScanExecutor();
  double now = 1.0;
  auto tick = [&]() {
    auto observation = emptyScanObservation(now);
    observation.clock_mode = nav_kernel::PlanClockMode::External;
    return executor.tick(intentInput(pose(0, 0, 0, 0), {0.25, 0, 0}, nullptr, 0,
                                     now, observation));
  };
  auto output = awaitScanOutput(tick);
  ASSERT_TRUE(output.tracking.active);
  now += 0.05;
  output = tick();
  const auto trajectory_id = output.tracking.trajectoryId;
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  auto held = tick();
  EXPECT_DOUBLE_EQ(held.local_planner_debug.timestampS, now);
  EXPECT_DOUBLE_EQ(held.tracking.executionTimeS, output.tracking.executionTimeS);
  for (const double gap : {0.1, 0.3, 0.5}) {
    SCOPED_TRACE(gap);
    const double before_gap = output.tracking.executionTimeS;
    executor.pauseLinearMotion();
    now += gap;
    const auto resumed = tick();
    EXPECT_EQ(resumed.tracking.trajectoryId, trajectory_id);
    EXPECT_NEAR(resumed.tracking.executionTimeS,
                std::min(resumed.tracking.durationS, before_gap + gap), 1e-12);
    EXPECT_GT(resumed.cmd_vel.vx, 0.0);
    now += 0.01;
    output = tick();
    EXPECT_NEAR(output.tracking.executionTimeS,
                std::min(output.tracking.durationS, resumed.tracking.executionTimeS + 0.01),
                1e-12);
  }
}

TEST(Executor, ScanForwardClockGapsKeepExecutingSpline) {
  for (const double gap : {0.3, 0.5}) {
    SCOPED_TRACE(gap);
    auto executor = makeScanExecutor();
    double now = 1.0;
    auto body = pose(0, 0, 0, 0);
    auto tick = [&]() {
      auto observation = emptyScanObservation(now);
      observation.clock_mode = nav_kernel::PlanClockMode::External;
      return executor.tick(intentInput(body, {0.25, 0, 0}, nullptr, 0,
                                       now, observation));
    };
    ASSERT_TRUE(awaitScanOutput(tick).tracking.active);
    now += 0.05;
    const auto moving = tick();
    ASSERT_TRUE(moving.tracking.active) << moving.reason;
    ASSERT_GT(moving.cmd_vel.vx, 0.0);
    now += gap;
    const auto delayed = tick();
    ASSERT_TRUE(delayed.tracking.active) << delayed.reason;
    EXPECT_EQ(delayed.tracking.trajectoryId, moving.tracking.trajectoryId);
    EXPECT_NEAR(delayed.tracking.executionTimeS - moving.tracking.executionTimeS, gap, 1e-12);
    EXPECT_GT(delayed.cmd_vel.vx, 0.0);
  }
}

TEST(Executor, ScanTeleopReplanDiscardsOldSplineBeforeFollowerRestart) {
  auto executor = makeScanExecutor();
  double now = 1.0;
  auto body = pose(0.0, 0.0, 0.0, 0.0);
  auto tick = [&]() {
    return executor.tick(intentInput(body, {0.25, 0, 0}, nullptr, 0, now,
                                     emptyScanObservation(now)));
  };
  const auto initial = awaitScanOutput(tick);
  ASSERT_TRUE(initial.tracking.active) << initial.reason;
  executor.stopLinearMotion();
  const auto stopped = tick();
  EXPECT_FALSE(stopped.tracking.active);
  EXPECT_DOUBLE_EQ(stopped.cmd_vel.vx, 0.0);
}

TEST(Executor, ScanTeleopSpeedDecreaseWaitsForSlowerPlanAndResumes) {
  auto executor = makeScanExecutor();
  double speed = 0.5;
  double now = 1.0;
  auto tick = [&]() {
    return executor.tick(intentInput(pose(0, 0, 0, 0), {speed, 0, 0}, nullptr, 0, now,
                                     emptyScanObservation(now)));
  };
  const auto initial = awaitScanOutput(tick);
  ASSERT_TRUE(initial.tracking.active) << initial.reason;
  const auto initial_id = initial.tracking.trajectoryId;
  speed = 0.1;
  now += 0.05;
  auto output = tick();
  ASSERT_EQ(output.reason, "teleop_assist_spline_ready");
  EXPECT_FALSE(output.tracking.executionFrozen);
  EXPECT_LE(std::hypot(output.cmd_vel.vx, output.cmd_vel.vy), speed + 1e-9);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (std::chrono::steady_clock::now() < deadline &&
         (!output.tracking.active || output.tracking.trajectoryId == initial_id)) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    output = tick();
  }
  ASSERT_TRUE(output.tracking.active) << output.reason;
  EXPECT_NE(output.tracking.trajectoryId, initial_id);
  EXPECT_FALSE(output.tracking.executionFrozen) << output.reason;
  EXPECT_LE(std::hypot(output.cmd_vel.vx, output.cmd_vel.vy), speed + 1e-9);
  now += 0.05;
  output = tick();
  ASSERT_TRUE(output.tracking.active) << output.reason;
  EXPECT_FALSE(output.tracking.executionFrozen) << output.reason;
  EXPECT_GT(output.cmd_vel.vx, 0.0);
  EXPECT_LE(std::hypot(output.cmd_vel.vx, output.cmd_vel.vy), speed + 1e-9);
  EXPECT_NEAR(output.tracking.speedLimitMps, speed, 1e-9);
}

TEST(Executor, ScanLateralIntentPreservesBodyHeading) {
  auto executor = makeScanExecutor();
  nav_kernel::Twist intent;
  intent.vy = 0.25;
  double now = 1.0;
  const auto tick = [&]() {
    return executor.tick(intentInput(pose(0.0, 0.0, 0.0, 0.0), intent, nullptr, 0,
                                     now, emptyScanObservation(now)));
  };
  auto out = awaitScanOutput(tick);
  ASSERT_TRUE(out.tracking.active) << out.reason;
  EXPECT_DOUBLE_EQ(out.tracking.executionTimeS, 0.0);
  EXPECT_NEAR(out.cmd_vel.vy, 0.0, 1e-9);
  now += 0.05;
  out = tick();

  ASSERT_TRUE(out.path_found) << out.reason;
  EXPECT_FALSE(out.trajectory_frozen);
  EXPECT_NEAR(out.cmd_vel.vx, 0.0, 1e-6);
  EXPECT_GT(out.cmd_vel.vy, 0.0);
  EXPECT_NEAR(out.cmd_vel.wz, 0.0, 1e-6);
  EXPECT_NEAR(out.target_distance_m, 3.5, 1e-6);
}

TEST(Executor, ScanDiagonalIntentPreservesBodyHeading) {
  auto executor = makeScanExecutor();
  nav_kernel::Twist intent;
  intent.vx = 0.25;
  intent.vy = 0.25;
  const auto observation = emptyScanObservation(1.0);

  auto out = awaitScanOutput([&]() {
    return executor.tick(intentInput(pose(0.0, 0.0, 0.0, 0.0), intent, nullptr, 0,
                                     1.0, observation));
  });

  for (int step = 1; step <= 10; ++step) {
    const double now = 1.0 + step * 0.05;
    out = executor.tick(intentInput(pose(0, 0, 0, 0), intent, nullptr, 0, now,
                                    emptyScanObservation(now)));
  }

  ASSERT_TRUE(out.path_found) << out.reason;
  EXPECT_FALSE(out.trajectory_frozen);
  EXPECT_GT(out.cmd_vel.vx, 0.0);
  EXPECT_GT(out.cmd_vel.vy, 0.0);
  EXPECT_NEAR(out.cmd_vel.wz, 0.0, 1e-6);
  EXPECT_LE(std::hypot(out.cmd_vel.vx, out.cmd_vel.vy), std::hypot(intent.vx, intent.vy) + 1e-9);
}

TEST(Executor, ScanReverseIntentDoesNotTurnAround) {
  auto executor = makeScanExecutor();
  nav_kernel::Twist intent;
  intent.vx = -0.25;
  double now = 1.0;
  const auto tick = [&]() {
    return executor.tick(intentInput(pose(0.0, 0.0, 0.0, 0.0), intent, nullptr, 0,
                                     now, emptyScanObservation(now)));
  };
  auto out = awaitScanOutput(tick);
  ASSERT_TRUE(out.tracking.active) << out.reason;
  EXPECT_DOUBLE_EQ(out.tracking.executionTimeS, 0.0);
  EXPECT_NEAR(out.cmd_vel.vx, 0.0, 1e-9);
  now += 0.05;
  out = tick();

  ASSERT_TRUE(out.path_found) << out.reason;
  EXPECT_FALSE(out.trajectory_frozen);
  EXPECT_LT(out.cmd_vel.vx, 0.0);
  EXPECT_NEAR(out.cmd_vel.vy, 0.0, 1e-6);
  EXPECT_NEAR(out.cmd_vel.wz, 0.0, 1e-6);
}

TEST(Executor, ScanDirectionChangeNeverExecutesThePreviousIntentSpline) {
  auto executor = makeScanExecutor();
  nav_kernel::Twist forward;
  forward.vx = 0.25;
  double now = 1.0;
  const auto forward_tick = [&]() {
    return executor.tick(intentInput(pose(0.0, 0.0, 0.0, 0.0), forward, nullptr, 0,
                                     now, emptyScanObservation(now)));
  };
  auto moving = awaitScanOutput(forward_tick);
  ASSERT_TRUE(moving.tracking.active) << moving.reason;
  EXPECT_DOUBLE_EQ(moving.tracking.executionTimeS, 0.0);
  EXPECT_NEAR(moving.cmd_vel.vx, 0.0, 1e-9);
  now += 0.05;
  moving = forward_tick();
  ASSERT_TRUE(moving.path_found) << moving.reason;
  ASSERT_GT(moving.cmd_vel.vx, 0.0);

  nav_kernel::Twist lateral;
  lateral.vy = 0.25;
  now += 0.05;
  const auto transition = executor.tick(intentInput(
      pose(0.0, 0.0, 0.0, 0.0), lateral, nullptr, 0, now, emptyScanObservation(now)));

  EXPECT_LE(std::abs(transition.cmd_vel.vx), 1e-9)
      << "a new intent must not execute the previous forward spline";

  const auto lateral_tick = [&]() {
    return executor.tick(intentInput(pose(0.0, 0.0, 0.0, 0.0), lateral, nullptr, 0,
                                     now, emptyScanObservation(now, 2)));
  };
  auto switched = awaitScanOutput(lateral_tick);
  ASSERT_TRUE(switched.tracking.active) << switched.reason;
  EXPECT_DOUBLE_EQ(switched.tracking.executionTimeS, 0.0);
  EXPECT_NEAR(switched.cmd_vel.vx, 0.0, 1e-9);
  EXPECT_NEAR(switched.cmd_vel.vy, 0.0, 1e-9);
  now += 0.05;
  switched = lateral_tick();
  ASSERT_TRUE(switched.path_found) << switched.reason;
  EXPECT_FALSE(switched.trajectory_frozen);
  EXPECT_NEAR(switched.cmd_vel.vx, 0.0, 1e-6);
  EXPECT_GT(switched.cmd_vel.vy, 0.0);
  EXPECT_NEAR(switched.cmd_vel.wz, 0.0, 1e-6);
}

TEST(Executor, ScanLeftAndRightRemainBodyRelativeAtDifferentHeadings) {
  for (const double yaw : {0.0, 1.2, -2.4}) {
    for (const double lateral : {-0.25, 0.25}) {
      SCOPED_TRACE("yaw=" + std::to_string(yaw) + " lateral=" + std::to_string(lateral));
      auto executor = makeScanExecutor();
      const auto body = pose(0.0, 0.0, 0.0, yaw);
      double now = 1.0;
      const auto tick = [&]() {
        return executor.tick(intentInput(body, {0.0, lateral, 0.0}, nullptr, 0,
                                         now, emptyScanObservation(now)));
      };
      auto out = awaitScanOutput(tick);
      ASSERT_TRUE(out.tracking.active) << out.reason;
      EXPECT_DOUBLE_EQ(out.tracking.executionTimeS, 0.0);
      EXPECT_NEAR(out.cmd_vel.vx, 0.0, 1e-9);
      EXPECT_NEAR(out.cmd_vel.vy, 0.0, 1e-9);
      // Exact stationary boundary conditions imply zero command at first ready.
      now += 0.05;
      out = tick();
      ASSERT_TRUE(out.path_found) << out.reason;
      EXPECT_FALSE(out.trajectory_frozen);
      EXPECT_NEAR(out.tracking.executionTimeS, 0.05, 1e-9);
      const double direction_error = std::atan2(std::abs(out.cmd_vel.vx), std::abs(out.cmd_vel.vy));
      std::printf("SCAN_BODY_DIRECTION yaw=%.6f request_vy=%.6f elapsed_s=%.6f "
                  "vx=%.12f vy=%.12f wz=%.12f direction_error_deg=%.9f\n",
                  yaw, lateral, out.tracking.executionTimeS, out.cmd_vel.vx,
                  out.cmd_vel.vy, out.cmd_vel.wz, direction_error * 180.0 / M_PI);
      // Verify the body-frame mapping within one degree; an optimized spline
      // need not be an exact straight line at every sample after the boundary.
      EXPECT_LE(direction_error, M_PI / 180.0);
      EXPECT_GT(out.cmd_vel.vy * lateral, 0.0);
      EXPECT_LE(std::hypot(out.cmd_vel.vx, out.cmd_vel.vy), std::abs(lateral) + 1e-9);
      EXPECT_NEAR(out.cmd_vel.wz, 0.0, 1e-6);
    }
  }
}

TEST(Executor, ScanTeleopHonorsExplicitYawWhileTranslating) {
  for (const double yaw_acceleration : {0.0, nav_kernel::FollowerParams{}.maxYawAccelRadS2}) {
    SCOPED_TRACE(yaw_acceleration);
    auto executor = makeScanExecutor(3.0, 0.6, yaw_acceleration);
    double now = 1.0;
    const auto tick = [&]() {
      return executor.tick(intentInput(pose(0.0, 0.0, 0.0, 0.0), {0.25, 0.0, -0.3},
                                       nullptr, 0, now, emptyScanObservation(now)));
    };
    auto out = awaitScanOutput(tick);
    ASSERT_TRUE(out.tracking.active) << out.reason;
    EXPECT_DOUBLE_EQ(out.tracking.executionTimeS, 0.0);
    EXPECT_NEAR(out.cmd_vel.vx, 0.0, 1e-9);
    EXPECT_NEAR(out.cmd_vel.wz, -0.3, 1e-6);
    now += 0.05;
    out = tick();
    ASSERT_TRUE(out.path_found) << out.reason;
    EXPECT_GT(out.cmd_vel.vx, 0.0);
    EXPECT_NEAR(out.cmd_vel.wz, -0.3, 1e-6);
  }
}

TEST(Executor, ScanExplicitYawRateResumesTranslationAfterHeadingHold) {
  auto executor = makeScanExecutor();
  auto body = pose(0, 0, 0.4, 0);
  nav_kernel::Twist request{0.25, 0, 0};
  nav_kernel::Twist measured;
  double now = 100.0;
  const auto tick = [&] {
    auto observation = emptyScanObservation(now);
    observation.clock_mode = nav_kernel::PlanClockMode::External;
    observation.body_velocity_valid = true;
    observation.body_linear_velocity = {measured.vx, measured.vy, 0};
    observation.body_yaw_rate = measured.wz;
    return executor.tick(intentInput(body, request, nullptr, 0, now, observation));
  };
  auto output = awaitScanOutput(tick);
  ASSERT_TRUE(output.tracking.active) << output.reason;

  // Keep the same forward intent/reference, but observe a real heading error.
  body.yaw = -1.0;
  now += 0.05;
  output = tick();
  ASSERT_TRUE(output.trajectory_frozen) << output.reason;
  ASSERT_GT(std::abs(output.tracking.headingErrorRad), 0.8);
  ASSERT_DOUBLE_EQ(output.cmd_vel.vx, 0.0);
  ASSERT_DOUBLE_EQ(output.cmd_vel.vy, 0.0);

  // W+Q is an angular-rate request, not a perpetually moving yaw target.
  // The former yaw+wz/yawGain target kept its error at 2/3 rad, so an
  // alignment latch requiring <0.35 rad could never release translation.
  request.wz = 1.0;
  int translating_frames = 0;
  const auto started = std::chrono::steady_clock::now();
  for (int step = 1; step <= 100; ++step) {
    constexpr double dt = 0.01;
    measured = output.cmd_vel;
    const double c = std::cos(body.yaw);
    const double s = std::sin(body.yaw);
    body.position.x += (c * measured.vx - s * measured.vy) * dt;
    body.position.y += (s * measured.vx + c * measured.vy) * dt;
    body.yaw += measured.wz * dt;
    now = 100.05 + step * dt;
    std::this_thread::sleep_until(started + std::chrono::milliseconds(step * 10));
    output = tick();
    if (std::hypot(output.cmd_vel.vx, output.cmd_vel.vy) > 1e-4)
      ++translating_frames;
    EXPECT_LE(std::hypot(output.cmd_vel.vx, output.cmd_vel.vy), 0.25 + 1e-6);
    EXPECT_LE(std::abs(output.cmd_vel.wz), 1.0 + 1e-6);
  }
  EXPECT_GT(translating_frames, 50);
  ASSERT_TRUE(output.tracking.active) << output.reason;
  EXPECT_FALSE(output.trajectory_frozen) << output.reason;
  EXPECT_GT(output.cmd_vel.vx, 0.0);
  EXPECT_GT(output.cmd_vel.wz, 0.0);
}

TEST(Executor, ScanCruiseHeadingIgnoresMeasuredProjectionConnector) {
  using namespace lingtu::nav::navigation;
  ExecutorConfig config;
  auto model = std::make_shared<lingtu::nav::collision::Body>();
  model->margin_m = 0;
  lingtu::nav::collision::Part part;
  part.half_size = {.3, .1, .1};
  model->parts.push_back(part);
  config.body = model;
  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = false;
  params.scan.voxelResolution = .1;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{0, 0, .5}, {.1, 0, .5}, {1, 0, .5}, {3, 0, .5}}));
  auto input = routeInput(pose(0, -.00016368, .5, 0), nullptr, 0, 1, emptyScanObservation(1));
  input.observation.collision.measuredOccupiedStorage =
      std::make_shared<const std::vector<std::uint8_t>>(
          input.observation.collision.inflatedBytes, 0U);
  input.observation.collision.knownFreeStorage =
      std::make_shared<const std::vector<std::uint8_t>>(
          input.observation.collision.inflatedBytes, 255U);
  const auto output = awaitScanOutput([&] { return executor.tick(input); });
  ASSERT_TRUE(output.path_found) << output.reason << ":" << output.local_planner_debug.searchReason;
  ASSERT_TRUE(output.tracking.active) << output.reason;
  EXPECT_LT(std::abs(output.tracking.headingErrorRad), .4);
  EXPECT_FALSE(output.tracking.executionFrozen);
}

TEST(Executor, ScanOrdinaryBodyGuideUsesSplineHeadingAcrossGridCorners) {
  using namespace lingtu::nav::navigation;
  ExecutorConfig config;
  auto model = std::make_shared<lingtu::nav::collision::Body>();
  model->margin_m = 0;
  lingtu::nav::collision::Part part;
  part.half_size = {.3,.1,.1};
  model->parts.push_back(part);
  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = false;
  params.scan.voxelResolution = .1;
  auto tangent = makeConfiguredExecutor(config,params);
  config.body = model;
  auto compound = makeConfiguredExecutor(config,params);
  std::vector<nav_kernel::Vec3> points{{0,0,.5}};
  for (int i = 0; i < 15; ++i) {
    points.push_back({.2*i+.1,.1*i+.1,.5});
    points.push_back({.2*i+.2,.1*i+.1,.5});
  }
  tangent.setRoute(route(points));
  compound.setRoute(route(points));
  auto input = routeInput(pose(0,0,.5,.45),nullptr,0,1,emptyScanObservation(1));
  input.observation.clock_mode = nav_kernel::PlanClockMode::External;
  input.observation.collision.measuredOccupiedStorage =
      std::make_shared<const std::vector<std::uint8_t>>(input.observation.collision.inflatedBytes,0U);
  input.observation.collision.knownFreeStorage =
      std::make_shared<const std::vector<std::uint8_t>>(input.observation.collision.inflatedBytes,255U);
  auto ordinary = awaitScanOutput([&] {return compound.tick(input);});
  auto control = awaitScanOutput([&] {return tangent.tick(input);});
  ASSERT_TRUE(ordinary.tracking.active) << ordinary.reason;
  ASSERT_TRUE(control.tracking.active) << control.reason;
  const auto initialId = ordinary.tracking.trajectoryId;
  const std::vector<nav_kernel::Vec3> observations{{.05,.05,.5},{.15,.1,.5},{.25,.15,.5},{.35,.2,.5}};
  for (std::size_t i = 0; i < observations.size(); ++i) {
    input.timestampS = 1.05+.05*i;
    input.mapBody.position = observations[i];
    ordinary = compound.tick(input);
    control = tangent.tick(input);
    SCOPED_TRACE(i);
    ASSERT_TRUE(ordinary.tracking.active) << ordinary.reason;
    ASSERT_TRUE(control.tracking.active) << control.reason;
    EXPECT_EQ(ordinary.tracking.trajectoryId,initialId);
    EXPECT_FALSE(ordinary.tracking.executionFrozen);
    EXPECT_NEAR(ordinary.tracking.headingErrorRad,control.tracking.headingErrorRad,.02);
  }
}



TEST(Executor, ScanControllerFreezesClockDuringAlign) {
  auto executor = makeScanExecutor();
  executor.setRoute(route({
      {0.0, 0.0, 0.0},
      {0.0, 1.0, 0.0},
      {0.0, 2.0, 0.0},
      {0.0, 3.0, 0.0},
  }));
  const auto observation = emptyScanObservation(1.0);

  double now = 1.0;
  const auto first = awaitScanOutput(
      [&]() { return executor.tick(routeInput(pose(0.0, 0.0, 0.0, 0.0), nullptr, 0, now, observation)); });
  ASSERT_TRUE(first.path_found) << first.reason;
  ASSERT_GE(first.local_planner_debug.trajectoryPointCount, 2);
  ASSERT_TRUE(first.trajectory_frozen);
  EXPECT_DOUBLE_EQ(first.cmd_vel.vx, 0.0);
  EXPECT_DOUBLE_EQ(first.cmd_vel.vy, 0.0);
  EXPECT_GT(first.cmd_vel.wz, 0.0);

  now += 0.05;
  auto aligned_observation = emptyScanObservation(now);
  auto aligned = executor.tick(routeInput(pose(0.0, 0.0, 0.0, 0.5 * M_PI), nullptr, 0, now,
                                aligned_observation));
  for (int tick = 0; tick < 20 && aligned.cmd_vel.vx <= 0.0; ++tick) {
    EXPECT_GE(aligned.cmd_vel.vx, 0.0) << "tick=" << tick;
    now += 0.05;
    aligned_observation = emptyScanObservation(now);
    aligned = executor.tick(routeInput(pose(0.0, 0.0, 0.0, 0.5 * M_PI), nullptr, 0, now,
                             aligned_observation));
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_TRUE(aligned.path_found) << aligned.reason;
  EXPECT_FALSE(aligned.trajectory_frozen);
  EXPECT_GT(aligned.cmd_vel.vx, 0.0);
}

TEST(Executor, ScanTeleopIntentReceivesCollisionSnapshot) {
  auto executor = makeScanExecutor();
  nav_kernel::Twist intent;
  intent.vx = 0.25;
  const std::vector<float> occupied_xyz{1.0F, 0.0F, 0.0F};
  lingtu::nav::navigation::ExecutionObservation observation;
  observation.frame_epoch = 1;
  observation.cloud_generation = 1;
  lingtu::nav::tests::CollisionBitmap collision(
      {-4.0, -4.0, -1.0}, {4.0, 4.0, 1.0}, 0.1);
  collision.occupyPoints(occupied_xyz);
  observation.collision = collision.view();
  observation.collision.complete = false;

  const auto out = awaitScanOutput([&]() {
    return executor.tick(intentInput(pose(0.0, 0.0, 0.0, 0.0), intent, nullptr, 0, 1.0, observation));
  });

  EXPECT_NE(out.local_planner_debug.searchReason, "collision_map_incomplete");
}

TEST(Executor, ScanFreeStartPlannerFailureDoesNotBecomeDepartureRecovery) {
  auto executor = makeScanExecutor(3.0, 0.6);
  lingtu::nav::tests::CollisionBitmap collision({-1, -1, -1}, {1, 1, 1}, 0.1);
  for (int x = -10; x < 10; ++x) {
    for (int y = -10; y < 10; ++y) {
      // Leave only the current fixed-heading front and rear cells free.
      if (y == 0 && (x == -2 || x == 1)) continue;
      collision.occupy({(x + 0.5) * 0.1, (y + 0.5) * 0.1, 0.05});
    }
  }
  auto observation = emptyScanObservation(1.0);
  observation.collision = collision.view(1.0, 1);
  const auto output = awaitScanOutput([&] {
    return executor.tick(intentInput(pose(0.0, 0.0, 0.0, 0.0),
                                     {0.25, 0.0, 0.0}, nullptr, 0,
                                     1.0, observation));
  });
  EXPECT_EQ(output.reason, "local_blocked");
  EXPECT_EQ(output.local_planner_debug.searchReason, "aegis_goal_blocked");
  EXPECT_FALSE(output.path_found);
  EXPECT_DOUBLE_EQ(std::hypot(output.cmd_vel.vx, output.cmd_vel.vy), 0.0);
}

TEST(Executor, ScanEnclosedLateralIntentNeverStartsUnrequestedRecoveryTurn) {
  auto executor = makeScanExecutor();
  lingtu::nav::tests::CollisionBitmap collision({-4, -4, -1}, {4, 4, 1}, 0.1);
  for (int x = -40; x < 40; ++x)
    for (int y = -40; y < 40; ++y)
      if (std::abs(x) > 12 || std::abs(y) > 12)
        for (int z = -10; z < 10; ++z)
          collision.occupy({(x + .5) * .1, (y + .5) * .1, (z + .5) * .1});
  auto observation = emptyScanObservation(1.0);
  observation.collision = collision.view(1.0, 1);
  auto out = awaitScanOutput([&] {
    return executor.tick(intentInput(pose(0, 0, 0, 0), {0, .25, 0}, nullptr, 0,
                                     1.0, observation));
  });
  // A safe prefix or braking spline may still be published inside the room.
  EXPECT_DOUBLE_EQ(out.cmd_vel.wz, 0.0);
}

TEST(Executor, ScanGoalJustBeyondCorridorDoesNotCreateReverseExcursion) {
  auto executor = makeScanExecutor(3.5);
  executor.setRoute(route({{0.0, 0.0, 0.0}, {3.7, 0.0, 0.0}}));
  const auto out = awaitScanOutput([&]() {
    return executor.tick(routeInput(pose(0, 0, 0.5, M_PI), nullptr, 0, 1.0,
                                    emptyScanObservation(1.0)));
  });
  ASSERT_TRUE(out.path_found) << out.reason;
  ASSERT_GE(out.local_path_map.size(), 2);
  double minimum_x = 0.0;
  for (const auto &point : out.local_path_map)
    minimum_x = std::min(minimum_x, point.x);
  EXPECT_GE(minimum_x, -0.02)
      << "A corridor cut is not a new waypoint in the full reference route";
  EXPECT_TRUE(out.trajectory_frozen);
  EXPECT_DOUBLE_EQ(out.cmd_vel.vx, 0.0);
  EXPECT_DOUBLE_EQ(out.cmd_vel.vy, 0.0);
}

TEST(Executor, ScanKeepsSafeIntentOnMapChange) {
  auto executor = makeScanExecutor();
  nav_kernel::Twist intent;
  intent.vx = 0.25;
  auto observation = emptyScanObservation(1.0);

  const auto ready = awaitScanOutput([&]() {
    return executor.tick(intentInput(pose(0.0, 0.0, 0.0, 0.0), intent, nullptr, 0, 1.0, observation));
  });
  ASSERT_TRUE(ready.path_found) << ready.reason;

  observation.collision.observationSequence = 2;
  observation.collision.generation = 2;
  observation.collision.stampS = 1.05;
  observation.collision.receiveStampS = 1.05;
  const auto during_replan =
      executor.tick(intentInput(pose(0.0, 0.0, 0.0, 0.0), intent, nullptr, 0, 1.05, observation));

  EXPECT_TRUE(during_replan.path_found) << during_replan.reason;
  EXPECT_FALSE(during_replan.near_field_stop) << during_replan.reason;
  EXPECT_NE(during_replan.reason, "local_intent_pending");
  EXPECT_GT(during_replan.cmd_vel.vx, 0.0);
}

TEST(Executor, TeleopGuideFollowsExplicitSteeringAndKeepsReleasedHeading) {
  auto executor = makeScanExecutor();
  const auto initial = executor.tick(intentInput(
      pose(0.0, 0.0, 0.0, 0.0), {0.25, 0.0, 0.0}, nullptr, 0, 1.0,
      emptyScanObservation(1.0)));
  const double horizon = initial.target.x;
  ASSERT_GT(horizon, 0.0);

  // Steering must move the guide even before travelling the advance distance.
  const auto turning = executor.tick(intentInput(
      pose(0.0, 0.0, 0.0, 0.20), {0.25, 0.0, 0.25}, nullptr, 0, 1.1,
      emptyScanObservation(1.1)));
  EXPECT_NEAR(turning.target.x, horizon * std::cos(0.20), 1e-9);
  EXPECT_NEAR(turning.target.y, horizon * std::sin(0.20), 1e-9);

  // Release before another angular update: retain the final measured heading.
  const auto released = executor.tick(intentInput(
      pose(0.1, 0.0, 0.0, 0.26), {0.25, 0.0, 0.0}, nullptr, 0, 1.2,
      emptyScanObservation(1.2)));
  EXPECT_NEAR(released.target.x, 0.1 + horizon * std::cos(0.26), 1e-9);
  EXPECT_NEAR(released.target.y, horizon * std::sin(0.26), 1e-9);

  // An avoidance-induced turn must not keep rotating the operator's guide.
  const auto detouring = executor.tick(intentInput(
      pose(0.1, 0.0, 0.0, 0.50), {0.25, 0.0, 0.0}, nullptr, 0, 1.3,
      emptyScanObservation(1.3)));
  EXPECT_DOUBLE_EQ(detouring.target.x, released.target.x);
  EXPECT_DOUBLE_EQ(detouring.target.y, released.target.y);
}

TEST(Executor, ScanReleasedSteeringDoesNotPullBackToOldHeading) {
  auto executor = makeScanExecutor();
  auto out = awaitScanOutput([&]() {
    return executor.tick(intentInput(pose(0.0, 0.0, 0.0, 0.0), {0.25, 0.0, 0.25},
                                     nullptr, 0, 1.0, emptyScanObservation(1.0)));
  });
  ASSERT_TRUE(out.path_found) << out.reason;
  out = awaitScanOutput([&]() {
    return executor.tick(intentInput(pose(0.0, 0.0, 0.0, 0.12), {0.25, 0.0, 0.0},
                                     nullptr, 0, 1.1, emptyScanObservation(1.1)));
  });
  ASSERT_TRUE(out.path_found) << out.reason;
  EXPECT_NEAR(out.cmd_vel.wz, 0.0, 1e-6);
}

TEST(Executor, ScanHeldIntentPublishesStableReferenceSegments) {
  auto executor = makeScanExecutor();
  nav_kernel::Twist intent;
  intent.vx = 0.25;
  auto observation = emptyScanObservation(1.0);

  const auto initial = awaitScanOutput([&]() {
    return executor.tick(
        intentInput(pose(0.0, 0.0, 0.0, 0.0), intent, nullptr, 0, 1.0, observation));
  });
  ASSERT_TRUE(initial.path_found) << initial.reason;

  observation = emptyScanObservation(1.05, 2);
  intent.vx = 0.45;
  const auto within_segment = executor.tick(
      intentInput(pose(0.2, 0.0, 0.0, 0.0), intent, nullptr, 0, 1.05, observation));
  EXPECT_DOUBLE_EQ(within_segment.target.x, initial.target.x);
  EXPECT_DOUBLE_EQ(within_segment.target.y, initial.target.y);

  observation = emptyScanObservation(1.10, 3);
  const auto advanced = executor.tick(
      intentInput(pose(1.0, 0.0, 0.0, 0.0), intent, nullptr, 0, 1.10, observation));
  EXPECT_GT(advanced.target.x, initial.target.x + 0.5);
  EXPECT_DOUBLE_EQ(advanced.target.y, initial.target.y);
}

TEST(Executor, ScanKeepsSafeIntentAcrossBodyHeightOscillation) {
  auto executor = makeScanExecutor();
  nav_kernel::Twist intent;
  intent.vx = 0.25;
  auto observation = emptyScanObservation(1.0);

  const auto ready = awaitScanOutput([&]() {
    return executor.tick(
        intentInput(pose(0.0, 0.0, 0.34, 0.0), intent, nullptr, 0, 1.0, observation));
  });
  ASSERT_TRUE(ready.path_found) << ready.reason;

  observation = emptyScanObservation(1.05, 2);
  const auto during_replan = executor.tick(
      intentInput(pose(0.0, 0.0, 0.39, 0.0), intent, nullptr, 0, 1.05, observation));

  EXPECT_TRUE(during_replan.path_found) << during_replan.reason;
  EXPECT_NE(during_replan.reason, "local_intent_pending");
}

TEST(Executor, ScanKeepsSafeIntentAcrossMillimeterPoseNoise) {
  auto executor = makeScanExecutor();
  nav_kernel::Twist intent;
  intent.vx = 0.25;
  auto observation = emptyScanObservation(1.0);

  const auto ready = awaitScanOutput([&]() {
    return executor.tick(
        intentInput(pose(0.0, 0.0, 0.34, 0.0), intent, nullptr, 0, 1.0, observation));
  });
  ASSERT_TRUE(ready.path_found) << ready.reason;

  const std::vector<float> occupied_xyz{0.0F, 0.65F, 0.34F};
  observation = emptyScanObservation(1.05, 2);
  setScanCollision(observation, occupied_xyz);
  const auto during_replan = executor.tick(
      intentInput(pose(0.0, -0.006, 0.34, 0.0), intent, nullptr, 0, 1.05, observation));

  EXPECT_TRUE(during_replan.path_found) << during_replan.reason;
  EXPECT_NE(during_replan.reason, "local_intent_pending");
}

TEST(Executor, ScanKeepsSafeIntentWhileBodyTurnsAlongDetour) {
  auto executor = makeScanExecutor();
  nav_kernel::Twist intent;
  intent.vx = 0.25;
  auto observation = emptyScanObservation(1.0);

  const auto ready = awaitScanOutput([&]() {
    return executor.tick(
        intentInput(pose(0.0, 0.0, 0.0, 0.0), intent, nullptr, 0, 1.0, observation));
  });
  ASSERT_TRUE(ready.path_found) << ready.reason;

  const auto turning = executor.tick(
      intentInput(pose(0.0, 0.0, 0.0, -0.20), intent, nullptr, 0, 1.05, observation));

  EXPECT_TRUE(turning.path_found) << turning.reason;
  EXPECT_FALSE(turning.near_field_stop) << turning.reason;
  EXPECT_NE(turning.reason, "local_intent_pending");
}

TEST(Executor, ScanKeepsSafeIntentWhileReturningToTeleopCorridor) {
  auto executor = makeScanExecutor();
  nav_kernel::Twist intent;
  intent.vx = 0.25;
  const auto observation = emptyScanObservation(1.0);

  const auto ready = awaitScanOutput([&]() {
    return executor.tick(
        intentInput(pose(0.0, 0.0, 0.0, 0.0), intent, nullptr, 0, 1.0, observation));
  });
  ASSERT_TRUE(ready.path_found) << ready.reason;

  const auto detouring = executor.tick(
      intentInput(pose(0.2, 0.8, 0.0, -0.20), intent, nullptr, 0, 1.05, observation));

  EXPECT_TRUE(detouring.path_found) << detouring.reason;
  EXPECT_FALSE(detouring.near_field_stop) << detouring.reason;
  EXPECT_NE(detouring.reason, "local_intent_pending");
  EXPECT_LT(detouring.target.x, 2.0);
  EXPECT_NEAR(detouring.target.y, 0.0, 1e-6);

  const auto rejoining = executor.tick(intentInput(
      pose(0.6, 0.5, 0.0, -0.20), intent, nullptr, 0, 1.10, observation));
  EXPECT_DOUBLE_EQ(rejoining.target.x, detouring.target.x);
}

TEST(Executor, ScanCollisionStopsOrReplans) {
  auto executor = makeScanExecutor();
  nav_kernel::Twist intent;
  intent.vx = 0.25;
  auto observation = emptyScanObservation(1.0);

  const auto ready = awaitScanOutput([&]() {
    return executor.tick(intentInput(pose(0.0, 0.0, 0.0, 0.0), intent, nullptr, 0, 1.0, observation));
  });
  ASSERT_TRUE(ready.path_found) << ready.reason;

  std::vector<float> occupied_xyz;
  for (int x = 4; x <= 8; ++x) {
    for (int y = -4; y <= 4; ++y) {
      for (int z = -3; z <= 3; ++z) {
        occupied_xyz.push_back(0.10F * static_cast<float>(x));
        occupied_xyz.push_back(0.10F * static_cast<float>(y));
        occupied_xyz.push_back(0.10F * static_cast<float>(z));
      }
    }
  }
  observation.cloud_generation = 2;
  observation.cloud_stamp_s = 1.05;
  setScanCollision(observation, occupied_xyz);
  observation.collision.observationSequence = 2;
  observation.collision.generation = 2;
  observation.collision.stampS = 1.05;
  observation.collision.receiveStampS = 1.05;

  auto updated = executor.tick(
      intentInput(pose(0.0, 0.0, 0.0, 0.0), intent, nullptr, 0, 1.05, observation));
  const auto path_is_safe = [&](const auto &output) {
    for (std::size_t index = 0; index < output.local_path_body.size(); ++index) {
      const auto &point = output.local_path_body[index];
      const auto &next = output.local_path_body[
          std::min(index + 1U, output.local_path_body.size() - 1U)];
      const double yaw = std::atan2(next.y - point.y, next.x - point.x);
      for (const double sign : {-1.0, 1.0}) {
        const nav_kernel::Vec3 cylinder{
            point.x + sign * 0.25 * std::cos(yaw),
            point.y + sign * 0.25 * std::sin(yaw), point.z};
        if (observation.collision.occupied(cylinder))
          return false;
      }
    }
    return true;
  };
  const auto stopped = [](const auto &output) {
    return std::abs(output.cmd_vel.vx) < 1e-6 &&
           std::abs(output.cmd_vel.vy) < 1e-6 &&
           std::abs(output.cmd_vel.wz) < 1e-6;
  };
  for (int tick = 1; tick <= 300 && updated.path_found &&
                     !path_is_safe(updated) && !stopped(updated); ++tick) {
    const double now = 1.05 + 0.01 * static_cast<double>(tick);
    updated = executor.tick(
        intentInput(pose(0.0, 0.0, 0.0, 0.0), intent, nullptr, 0, now, observation));
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  EXPECT_TRUE(!updated.path_found || path_is_safe(updated) || stopped(updated))
      << updated.reason;
}

TEST(Executor, SpeedLimitOverridesActiveRouteCap) {
  auto executor = makeScanExecutor();
  auto guide = route({{0, 0, .5}, {2, 0, .5}});
  guide.maxSpeedMps = .4;
  executor.setRoute(guide);
  EXPECT_DOUBLE_EQ(executor.activeMaxSpeedMps(), .4);
  executor.setSpeedLimit(.2);
  EXPECT_DOUBLE_EQ(executor.activeMaxSpeedMps(), .2);
  auto observed = emptyScanObservation(1.0);
  observed.body_velocity_valid = true;
  (void)executor.tick(routeInput(pose(0, 0, .5, 0), nullptr, 0, 1.0, observed));
  EXPECT_DOUBLE_EQ(executor.activeMaxSpeedMps(), .2);
}

TEST(Executor, PositionOnlyGoalDoesNotAddTerminalYawAlignment) {
  for (const bool scan : {false, true}) {
    for (const double yaw : {-3.05, -1.0, 0.06, 1.0, 3.05}) {
      SCOPED_TRACE(scan);
      SCOPED_TRACE(yaw);
      auto loop = scan ? makeScanExecutor() : makeLoop();
      loop.setRoute(route({{0, 0, 0}, {0.2, 0, 0}}, std::nullopt, 0.15));
      const auto settling = loop.tick(routeInput(pose(0.2, 0, 0, yaw), nullptr, 0, 1.0));
      EXPECT_TRUE(settling.goal_reached);
      EXPECT_EQ(settling.reason, "goal_reached");
      EXPECT_DOUBLE_EQ(settling.cmd_vel.wz, 0.0);
      const auto reached = tickAtRest(loop, routeInput(pose(0.2, 0, 0, yaw), nullptr, 0, 1.1));
      EXPECT_TRUE(reached.goal_reached);
      EXPECT_FALSE(reached.active);
      EXPECT_EQ(reached.reason, "goal_reached");
      EXPECT_DOUBLE_EQ(reached.cmd_vel.wz, 0.0);
    }
  }
}



TEST(Executor, RelocalizationJumpSelectsPathAheadOfRobot) {
  auto loop = makeLoop();
  std::vector<nav_kernel::Vec3> path;
  for (int i = 0; i <= 100; ++i) {
    path.push_back({0.1 * static_cast<double>(i), 0.0, 0.0});
  }
  loop.setRoute(route(path));

  const auto out = loop.tick(routeInput(pose(8.0, 0.0, 0.0, 0.0), nullptr, 0, 1.0));

  EXPECT_GE(out.target_index, 80u);
  EXPECT_GE(out.target.x, 8.0);
}

TEST(Executor, AutonomousCmuTurnsInsteadOfDrivingBackward) {
  auto loop = makeLoop(false, 3.0);
  loop.setRoute(route({
      {0.0, 0.0, 0.0},
      {-1.0, 0.0, 0.0},
      {-3.0, 0.0, 0.0},
  }));

  loop.tick(routeInput(pose(0.0, 0.0, 0.0, 0.0), nullptr, 0, 1.1));
  const auto output = loop.tick(routeInput(pose(0.0, 0.0, 0.0, 0.0), nullptr, 0, 1.15));
  EXPECT_GE(output.cmd_vel.vx, 0.0)
      << "autonomous CMU must use the Go2 forward-drive contract";
}

TEST(Executor, ScanOccupiedStartHoldsWithoutRecovery) {
  lingtu::nav::navigation::ExecutorConfig config;
  auto model = std::make_shared<lingtu::nav::collision::Body>();
  model->margin_m = 0;
  lingtu::nav::collision::Part part;
  part.half_size = {.3, .1, .1};
  model->parts.push_back(part);
  config.body = model;
  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = .1;
  auto executor = makeConfiguredExecutor(config, params);
  const auto body = pose(0, .05, .5, 0);
  executor.setRoute(route({body.position, {3, .05, .5}}));
  lingtu::nav::tests::CollisionBitmap bitmap({-4, -4, -1}, {4, 4, 2}, .1);
  for (int x = -10; x < 10; ++x) for (int y = -5; y < 5; ++y)
    bitmap.occupy({(x + .5) * .1, (y + .5) * .1, .55});
  auto observed = emptyScanObservation(1);
  observed.collision = bitmap.view(1, 1);
  observed.collision.measuredOccupiedStorage =
      std::make_shared<const std::vector<std::uint8_t>>(
          observed.collision.inflatedBits,
          observed.collision.inflatedBits + observed.collision.inflatedBytes);
  observed.collision.knownFreeStorage =
      std::make_shared<const std::vector<std::uint8_t>>(observed.collision.inflatedBytes, 255U);
  const auto tick = [&](double now) {
    observed.odom_stamp_s = now;
    return executor.tick(routeInput(body, nullptr, 0, now, observed));
  };
  auto output = tick(1.0);
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (output.reason == "local_plan_pending" && std::chrono::steady_clock::now() < deadline) {
    EXPECT_DOUBLE_EQ(output.cmd_vel.vx, 0);
    EXPECT_DOUBLE_EQ(output.cmd_vel.vy, 0);
    EXPECT_DOUBLE_EQ(output.cmd_vel.wz, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    output = tick(1.0);
  }
  EXPECT_NE(output.reason, "local_plan_pending");
  EXPECT_FALSE(output.path_found);
  EXPECT_DOUBLE_EQ(output.cmd_vel.vx, 0);
  EXPECT_DOUBLE_EQ(output.cmd_vel.vy, 0);
  EXPECT_DOUBLE_EQ(output.cmd_vel.wz, 0);
}

TEST(Executor, ScanKeepsSafeTrajectoryWhileNewCollisionGenerationPlans) {
  auto executor = makeScanExecutor();
  executor.setRoute(route({{0.0, 0.0, 0.0}, {3.0, 0.0, 0.0}}));

  nav_kernel::Pose body;
  auto observation = emptyScanObservation(1.0);
  observation.odom_stamp_s = 1.0;
  observation.cloud_stamp_s = 1.0;

  const auto initial =
      awaitScanOutput([&]() { return executor.tick(routeInput(body, nullptr, 0, 1.0, observation)); });
  ASSERT_TRUE(initial.path_found) << initial.reason;

  observation.cloud_generation = 2;
  observation.odom_stamp_s = 1.05;
  observation.cloud_stamp_s = 1.05;
  observation.collision.observationSequence = 2;
  observation.collision.generation = 2;
  observation.collision.stampS = 1.05;
  observation.collision.receiveStampS = 1.05;

  const auto during_replan = executor.tick(routeInput(body, nullptr, 0, 1.05, observation));

  EXPECT_TRUE(during_replan.path_found) << during_replan.reason;
  EXPECT_FALSE(during_replan.near_field_stop) << during_replan.reason;
  EXPECT_NE(during_replan.reason, "local_plan_pending");
}

TEST(Executor, ScanKeepsMovingDuringReplan) {
  auto executor = makeScanExecutor();
  executor.setRoute(route({{0.0, 0.0, 0.0}, {3.0, 0.0, 0.0}}));

  nav_kernel::Pose body;
  auto observation = emptyScanObservation(1.0, 1U);
  const auto initial =
      awaitScanOutput([&]() { return executor.tick(routeInput(body, nullptr, 0, 1.0, observation)); });
  ASSERT_TRUE(initial.path_found) << initial.reason;

  // Receiving a rest-to-motion spline starts its reference clock at zero.
  auto moving = initial;
  for (int step = 1; step <= 3; ++step) {
    const double now = 1.0 + step * .05;
    observation = emptyScanObservation(now, 1U);
    moving = executor.tick(routeInput(body, nullptr, 0, now, observation));
  }
  ASSERT_TRUE(moving.path_found) << moving.reason;
  ASSERT_GT(moving.cmd_vel.vx, 0.0) << moving.reason;

  std::vector<float> occupied_xyz{1.40F, 0.0F, 0.0F};
  observation = emptyScanObservation(1.20, 2U);
  setScanCollision(observation, occupied_xyz);

  const auto handoff = executor.tick(routeInput(body, nullptr, 0, 1.20, observation));

  EXPECT_TRUE(handoff.path_found) << handoff.reason;
  EXPECT_FALSE(handoff.near_field_stop) << handoff.reason;
  EXPECT_NE(handoff.reason, "local_plan_pending");
  EXPECT_GT(handoff.cmd_vel.vx, 0.0);
}

TEST(Executor, ScanAcceptsSafeCompletionWhileCollisionMapKeepsAdvancing) {
  auto executor = makeScanExecutor();
  executor.setRoute(route({
      {0.0, 0.0, 0.0},
      {0.8, 0.5, 0.0},
      {1.6, 0.5, 0.0},
      {2.4, 0.0, 0.0},
  }));

  nav_kernel::Pose body;
  auto current = emptyScanObservation(1.0, 1U);
  auto output = executor.tick(routeInput(body, nullptr, 0, 1.0, current));
  for (std::uint64_t generation = 2U;
       generation < 500U && !output.path_found; ++generation) {
    const double timestamp = 1.0 + 0.002 * static_cast<double>(generation);
    current = emptyScanObservation(timestamp, generation);
    output = executor.tick(routeInput(body, nullptr, 0, timestamp, current));
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  ASSERT_TRUE(output.path_found) << output.reason;
  EXPECT_FALSE(output.near_field_stop);
}

TEST(Executor, ScanReferencePathPreservesEndpointAndElevation) {
  auto executor = makeScanExecutor();
  executor.setRoute(route({
      {0.0, 0.0, 0.0},
      {0.8, 0.6, 0.15},
      {1.6, 0.6, 0.35},
      {2.4, 0.0, 0.55},
  }));
  auto observation = emptyScanObservation(1.0);
  observation.body_velocity_valid = true;

  const auto output = awaitScanOutput(
      [&]() { return executor.tick(routeInput(pose(0.0, 0.0, 0.0, 0.0), nullptr, 0, 1.0, observation)); });

  ASSERT_TRUE(output.path_found) << output.reason;
  ASSERT_GE(output.local_path_map.size(), 3U);
  ASSERT_GE(output.local_planner_debug.trajectoryPointCount, 3);
  const auto elevated = std::max_element(output.local_path_map.begin(), output.local_path_map.end(),
                                         [](const auto &a, const auto &b) { return a.z < b.z; });
  EXPECT_GT(elevated->z, 0.40);
  EXPECT_NEAR(output.target.x, 2.4, 1e-6);
  EXPECT_NEAR(output.target.y, 0.0, 1e-6);
  EXPECT_NEAR(output.target.z, 0.55, 1e-6);
  EXPECT_EQ(output.reason, "spline_control_ready");
}

TEST(Executor, ScanEpochDiscardsOldReferenceAndSpline) {
  auto executor = makeScanExecutor();
  executor.setRoute(route({{0.0, 0.0, 0.0}, {3.0, 0.0, 0.0}}));
  auto body = pose(0.0, 0.0, 0.5, 0.0);
  auto observation = emptyScanObservation(1.0);
  const auto initial = awaitScanOutput([&]() {
    return executor.tick(routeInput(body, nullptr, 0, 1.0, observation));
  });
  ASSERT_TRUE(initial.path_found) << initial.reason;
  ++observation.frame_epoch;
  body.position.x = 0.5;
  const auto reset = executor.tick(routeInput(body, nullptr, 0, 1.1, observation));
  EXPECT_FALSE(reset.path_found);
  EXPECT_DOUBLE_EQ(reset.cmd_vel.vx, 0.0);
  EXPECT_DOUBLE_EQ(reset.cmd_vel.vy, 0.0);
  EXPECT_DOUBLE_EQ(reset.cmd_vel.wz, 0.0);
  const auto resumed = awaitScanOutput([&]() {
    return executor.tick(routeInput(body, nullptr, 0, 1.1, observation));
  });
  ASSERT_TRUE(resumed.path_found) << resumed.reason;
  ASSERT_FALSE(resumed.local_path_map.empty());
  EXPECT_NEAR(resumed.local_path_map.front().x, body.position.x, 0.01);
  executor.clear();
  const auto cancelled = executor.tick(routeInput(body, nullptr, 0, 1.2, observation));
  EXPECT_FALSE(cancelled.path_found);
  EXPECT_DOUBLE_EQ(cancelled.cmd_vel.vx, 0.0);
}

TEST(Executor, ScanPreservesRouteHeight) {
  auto executor = makeScanExecutor();
  executor.setRoute(route({
      {0.1, 0.1, 0.30},
      {1.0, 0.1, 0.30},
      {2.0, 0.1, 0.30},
      {3.0, 0.1, 0.30},
  }));
  const auto observation = emptyScanObservation(1.0);

  const auto output = awaitScanOutput([&]() {
    return executor.tick(routeInput(pose(0.0, 0.0, 0.48, 0.0), nullptr, 0, 1.0, observation));
  });

  ASSERT_TRUE(output.path_found) << output.reason;
  EXPECT_EQ(output.reason, "spline_control_ready");
  EXPECT_NEAR(output.target.z, 0.30, 1e-6);
}

TEST(Executor, ScanReconnectsSmallHeightDifference) {
  for (const double body_z : {0.47, 0.53}) {
    SCOPED_TRACE(body_z);
    auto executor = makeScanExecutor();
    auto guide = route({{0, 0, .50}, {.10, 0, .50}, {.20, 0, .50}, {3, 0, .50}});
    guide.requestedGoal = nav_kernel::Vec3{3, 0, .50};
    executor.setRoute(guide);
    const auto output = awaitScanOutput([&] {
      return executor.tick(routeInput(pose(0, 0, body_z, 0), nullptr, 0, 1.0,
                                      emptyScanObservation(1.0)));
    });
    ASSERT_TRUE(output.path_found) << output.reason;
    ASSERT_FALSE(output.local_path_map.empty());
    double min_x = 0, min_z = body_z, max_z = body_z;
    for (const auto &point : output.local_path_map) {
      min_x = std::min(min_x, point.x);
      min_z = std::min(min_z, point.z);
      max_z = std::max(max_z, point.z);
    }
    std::printf("HEIGHT_RECONNECT body_z=%.3f min_x=%.9f z=[%.9f,%.9f] reason=%s\n",
                body_z, min_x, min_z, max_z, output.reason.c_str());
    EXPECT_GE(min_x, -0.01);
    EXPECT_GE(min_z, std::min(body_z, .50) - .01);
    EXPECT_LE(max_z, std::max(body_z, .50) + .01);
    EXPECT_NEAR(output.target.z, .50, 1e-6);
  }
}

TEST(Executor, ScanInitializationFailureReportsCauseAndStops) {
  auto executor = makeScanExecutor();
  executor.setRoute(route({{0.05, 0.05, 0.55}, {2.05, 0.05, 0.55}}));
  auto observation = emptyScanObservation(1.0);
  setScanCollision(observation, {0.05f, 0.05f, 0.55f});
  const auto output = awaitScanOutput([&]() {
    return executor.tick(routeInput(pose(0.05, 0.05, 0.55, 0.0), nullptr, 0,
                                    1.0, observation));
  });
  EXPECT_EQ(output.reason, "local_blocked");
  EXPECT_EQ(output.local_planner_debug.searchReason, "aegis_init_failed");
  EXPECT_FALSE(output.path_found);
  EXPECT_DOUBLE_EQ(output.cmd_vel.vx, 0.0);
  EXPECT_DOUBLE_EQ(output.cmd_vel.vy, 0.0);
  EXPECT_DOUBLE_EQ(output.cmd_vel.wz, 0.0);
}

TEST(Executor, ScanDoesNotAddAnExecutorStallLatch) {
  lingtu::nav::navigation::ExecutorConfig config;
  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.scan.voxelResolution = 0.10;
  auto executor = makeConfiguredExecutor(config, params);
  const auto guide = route({{0.0, 0.0, 0.5}, {3.0, 0.0, 0.5}});
  executor.setRoute(guide);
  auto run = [&](double time) {
    return executor.tick(routeInput(pose(0, 0, .5, 0), nullptr, 0, time,
                                    emptyScanObservation(time)));
  };
  auto output = awaitScanOutput([&]() { return run(1.0); });
  ASSERT_TRUE(output.path_found) << output.reason;
  bool moving = false;
  for (int tick = 1; tick <= 40; ++tick) {
    output = run(1.0 + tick * .05);
    moving = moving || output.cmd_vel.vx > 0.0;
    EXPECT_NE(output.reason, "execution_stalled");
  }
  ASSERT_TRUE(moving);
  executor.setRoute(guide);
  output = awaitScanOutput([&]() { return run(4.0); });
  EXPECT_TRUE(output.path_found) << output.reason;
  EXPECT_NE(output.reason, "execution_stalled");
}

TEST(Executor, StairHeadingFollowsFlightInBothDirections) {
  using namespace lingtu::nav::navigation;
  constexpr double axis_yaw = .6;
  constexpr double body_error = .08;
  for (const bool descending : {false, true}) {
    SCOPED_TRACE(descending);
    auto executor = makeScanExecutor(3, .6);
    StairFlight flight;
    flight.id = "diagonal-stairs";
    flight.axis = {std::cos(axis_yaw), std::sin(axis_yaw), 0};
    flight.lateralMin = -1;
    flight.lateralMax = 1;
    flight.treads = {{-2, 0, 0}, {0, .3, .15}, {.3, .6, .3},
                     {.6, .9, .45}, {.9, 3, .6}};
    auto guide = route({{-.4, 0, .4}, {-.01, 0, .4}, {.01, 0, .55},
                        {.29, 0, .55}, {.31, 0, .7}, {.59, 0, .7},
                        {.61, 0, .85}, {.89, 0, .85}, {.91, 0, 1}, {2, 0, 1}});
    for (auto& point : guide.points) {
      point.y = point.x * std::sin(axis_yaw);
      point.x *= std::cos(axis_yaw);
    }
    if (descending) std::reverse(guide.points.begin(), guide.points.end());
    guide.stairs = resolveStairSegments(guide.points, {flight}, .4);
    ASSERT_EQ(guide.stairs.size(), 1u);
    executor.setRoute(guide);
    const double heading = nav_kernel::normalizeAngle(axis_yaw + (descending ? M_PI : 0));
    const double entry = descending ? 1.3 : -.4;
    auto body = pose(entry * std::cos(axis_yaw), entry * std::sin(axis_yaw),
                     descending ? 1 : .4, heading);
    auto input = routeInput(body, nullptr, 0, 1, emptyScanObservation(1));
    input.observation.body_velocity_valid = true;
    const auto requirement = descending ? StairProfile::Descent : StairProfile::Ascent;
    ASSERT_EQ(executor.tick(input).stairs.request, requirement);
    input.mapBody.yaw = nav_kernel::normalizeAngle(heading + body_error);
    input.timestampS = 1.05;
    input.observation = emptyScanObservation(1.05);
    input.observation.body_velocity_valid = true;
    input.observation.body_linear_velocity = {0, .06, 0};
    input.stairProfile = {requirement, true, false, "stairs-model", "", 1.05};
    const auto output = awaitScanOutput([&] { return executor.tick(input); });
    ASSERT_TRUE(output.path_found) << output.reason;
    ASSERT_TRUE(output.tracking.active) << output.reason;
    EXPECT_TRUE(std::isfinite(output.tracking.headingErrorRad));
    EXPECT_TRUE(std::isfinite(output.cmd_vel.wz));
    EXPECT_FALSE(output.tracking.executionFrozen);

    const double exit = descending ? -.45 : 1.35;
    input.mapBody.position = {exit * std::cos(axis_yaw), exit * std::sin(axis_yaw),
                              descending ? .4 : 1};
    input.timestampS = 1.1;
    input.observation = emptyScanObservation(1.1);
    input.observation.body_velocity_valid = true;
    input.stairProfile.stampS = 1.1;
    EXPECT_EQ(executor.tick(input).stairs.request, StairProfile::Restore);
    input.timestampS = 1.15;
    input.stairProfile = {StairProfile::Restore, true, false, "ordinary-model", "", 1.15};
    const auto restored = executor.tick(input);
    EXPECT_EQ(restored.stairs.phase, StairPhase::Ordinary);
    EXPECT_FALSE(restored.stairs.bodyYaw);
  }
}

TEST(Executor, StairApproachKeepsAnEntryLineBeforeTheLanding) {
  using namespace lingtu::nav::navigation;
  auto executor = makeScanExecutor();
  StairFlight flight;
  flight.id = "entry-line-stairs";
  flight.lateralMin = -1.0;
  flight.lateralMax = 1.0;
  flight.treads = {{-2, 0, 0}, {0, .3, .15}, {.3, .6, .3},
                   {.6, .9, .45}, {.9, 3, .6}};
  auto guide = route({{-1, -1, .4}, {-.4, 0, .4}, {-.01, 0, .4},
                      {.01, 0, .55}, {.29, 0, .55}, {.31, 0, .7},
                      {.59, 0, .7}, {.61, 0, .85}, {.89, 0, .85},
                      {.91, 0, 1}, {2, 0, 1}});
  guide.stairs = resolveStairSegments(guide.points, {flight}, .4);
  ASSERT_EQ(guide.stairs.size(), 1u);
  executor.setRoute(guide);
  auto input = routeInput(pose(-1, -1, .4, 0), nullptr, 0, 1, emptyScanObservation(1));
  input.observation.body_velocity_valid = true;
  const auto output = awaitScanOutput([&] { return executor.tick(input); });
  ASSERT_TRUE(output.path_found) << output.reason;
  EXPECT_EQ(output.stairs.phase, StairPhase::Approach);
  EXPECT_NE(output.reason, "stair_aligning");
  input.mapBody.position = {-.8, -.5, .4};
  input.timestampS = 1.1;
  input.observation = emptyScanObservation(1.1, 2);
  input.observation.body_velocity_valid = true;
  const auto replanned = awaitScanOutput([&] { return executor.tick(input); });
  ASSERT_TRUE(replanned.path_found) << replanned.reason;
  EXPECT_EQ(replanned.stairs.phase, StairPhase::Approach);

  ASSERT_TRUE(replanned.stairs.approachTarget.has_value());
  input.mapBody.position = *replanned.stairs.approachTarget;
  input.mapBody.position.z += .05;
  input.mapBody.yaw = .4;
  input.timestampS = 1.2;
  input.observation = emptyScanObservation(1.2, 3);
  input.observation.body_velocity_valid = true;
  const auto aligning = awaitScanOutput([&] { return executor.tick(input); });
  EXPECT_EQ(aligning.reason, "spline_control_ready");
  EXPECT_LT(aligning.cmd_vel.wz, 0.0);
}

TEST(Executor, StairApproachAlignsAfterSplineFinishesAndAdvancesOntoStairs) {
  using namespace lingtu::nav::navigation;
  ExecutorConfig config;
  config.goal_reached_m = 0.10;
  config.follower.spline.finishDistance = 0.05;
  config.stairs.bodyLength = 1.0;
  config.stairs.bodyWidth = 0.6;
  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.scan.voxelResolution = 0.10;
  params.scan.noReplanDistance = 0.10;
  params.scan.planningHorizon = 3.5;
  auto executor = makeConfiguredExecutor(config, params);

  StairFlight flight;
  flight.id = "multifloor_l1";
  flight.origin = {1.75, 5.09, 0.0};
  flight.axis = {1.0, 0.0, 0.0};
  flight.lateralMin = -0.9;
  flight.lateralMax = 0.9;
  flight.treads = {{-1.44, 0.0, 0.0}, {0.0, 0.3, 0.1125}, {0.3, 0.6, 0.225},
                   {0.6, 0.9, 0.3375}, {0.9, 1.2, 0.45}, {1.2, 3.0, 0.5625}};
  auto guide = route({{1.245, 4.439, 0.55}, {1.3, 4.7, 0.55}, {1.5, 4.7, 0.55},
                      {1.9, 4.9, 0.6625}, {2.2, 4.9, 0.775}, {2.5, 5.1, 0.8875},
                      {2.8, 5.1, 1.0}, {3.5, 5.1, 1.1125}});
  guide.stairs = resolveStairSegments(guide.points, {flight}, 0.55);
  ASSERT_EQ(guide.stairs.size(), 1u);
  executor.setRoute(guide);

  // Verify 0.18 m before the landing (outside the 0.08 m align radius) keeps
  // forward approach heading instead of rotating sideways into a lateral strafe.
  lingtu::nav::tests::CollisionBitmap world({-1.0, 2.0, -1.0}, {6.0, 8.0, 3.0}, 0.10);
  auto approach_body = pose(1.15, 4.645, 0.44, 1.57);
  double now = 1.0;
  nav_kernel::Twist measured{};
  const auto makeObs = [&](double stamp, std::uint64_t gen) {
    auto obs = emptyScanObservation(stamp, gen);
    obs.collision = world.view(stamp);
    obs.collision.generation = gen;
    obs.collision.observationSequence = gen;
    obs.clock_mode = nav_kernel::PlanClockMode::External;
    obs.body_velocity_valid = true;
    obs.body_linear_velocity = {measured.vx, measured.vy, 0.0};
    obs.body_yaw_rate = measured.wz;
    return obs;
  };

  auto approach = awaitScanOutput([&] {
    return executor.tick(routeInput(approach_body, nullptr, 0, now, makeObs(now, 1)));
  });
  ASSERT_TRUE(approach.path_found) << approach.reason;
  EXPECT_EQ(approach.reason, "spline_control_ready");
  EXPECT_FALSE(approach.trajectory_frozen);

  // Arrive horizontally at approachTarget (1.15, 4.825, 0.55) with a 0.11 m
  // base-height offset and 0.72 rad diagonal approach yaw, matching multifloor.
  auto body = pose(1.14, 4.81, 0.44, 0.72);
  now = 1.2;
  auto output = awaitScanOutput([&] {
    return executor.tick(routeInput(body, nullptr, 0, now, makeObs(now, 2)));
  });
  ASSERT_TRUE(output.path_found) << output.reason;
  ASSERT_EQ(output.stairs.phase, StairPhase::Approach);
  ASSERT_TRUE(output.stairs.approachTarget.has_value());

  // Advance past the spline duration so ClosedLoopController finishes at the
  // landing; Executor must still turn toward bodyYaw=0 instead of deadlocking.
  now += output.tracking.durationS + 0.2;
  output = executor.tick(routeInput(body, nullptr, 0, now, makeObs(now, 3)));
  EXPECT_EQ(output.stairs.phase, StairPhase::Approach);
  EXPECT_EQ(output.reason, "stair_aligning");
  EXPECT_LT(output.cmd_vel.wz, -0.1) << output.reason;

  // Integrate yaw alignment until StairTraversal requests Ascent, and verify
  // low-error alignment stays above the locomotion yaw deadband (>= 0.40 rad/s).
  std::uint64_t gen = 4;
  bool requested_ascent = false;
  bool saw_small_error_alignment = false;
  for (int step = 0; step < 80; ++step) {
    now += 0.05;
    measured = output.cmd_vel;
    body.yaw = nav_kernel::normalizeAngle(body.yaw + measured.wz * 0.05);
    output = executor.tick(routeInput(body, nullptr, 0, now, makeObs(now, gen++)));
    if (output.stairs.phase == StairPhase::Approach &&
        std::abs(body.yaw) > 0.12 && std::abs(body.yaw) < 0.25) {
      saw_small_error_alignment = true;
      EXPECT_LE(output.cmd_vel.wz, -0.40) << "yaw=" << body.yaw;
    }
    if (output.stairs.request == StairProfile::Ascent) {
      requested_ascent = true;
      break;
    }
  }
  EXPECT_TRUE(saw_small_error_alignment);
  ASSERT_TRUE(requested_ascent)
      << "phase=" << stairPhaseName(output.stairs.phase)
      << " reason=" << output.reason << " yaw=" << body.yaw;
  EXPECT_LE(std::abs(body.yaw), 0.12);

  // Confirm stair profile readiness and verify the route advances onto Stair 1.
  now += 0.05;
  measured = {};
  auto climb_input = routeInput(body, nullptr, 0, now, makeObs(now, gen++));
  climb_input.stairProfile = {StairProfile::Ascent, true, false, "stairs_up", "", now};
  output = awaitScanOutput([&] { return executor.tick(climb_input); });
  ASSERT_TRUE(output.path_found) << output.reason;
  EXPECT_EQ(output.stairs.phase, StairPhase::Traversing);
  EXPECT_GT(output.target.x, 1.5);
  bool moved_forward = output.cmd_vel.vx > 0.0;
  for (int step = 0; step < 10 && !moved_forward; ++step) {
    now += 0.05;
    climb_input = routeInput(body, nullptr, 0, now, makeObs(now, gen++));
    climb_input.stairProfile = {StairProfile::Ascent, true, false, "stairs_up", "", now};
    output = executor.tick(climb_input);
    moved_forward |= output.cmd_vel.vx > 0.0;
  }
  EXPECT_TRUE(moved_forward);
}

TEST(Executor, StairLandingTurnStopsWhenBlockedByObstacle) {
  using namespace lingtu::nav::navigation;
  ExecutorConfig config;
  config.stairs.bodyLength = 1.0;
  config.stairs.bodyWidth = 0.6;
  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.scan.voxelResolution = 0.10;
  params.scan.cylinderOffset = 0.23;
  params.scan.cylinderRadius = 0.32;
  auto executor = makeConfiguredExecutor(config, params);

  StairFlight flight;
  flight.id = "blocked-turn-stairs";
  flight.origin = {1.75, 5.09, 0.0};
  flight.axis = {1.0, 0.0, 0.0};
  flight.lateralMin = -0.9;
  flight.lateralMax = 0.9;
  flight.treads = {{-1.44, 0.0, 0.0}, {0.0, 0.3, 0.1125}, {0.3, 0.6, 0.225},
                   {0.6, 3.0, 0.3375}};
  auto guide = route({{1.15, 4.825, 0.55}, {1.5, 4.7, 0.55}, {1.9, 4.9, 0.6625},
                      {2.2, 4.9, 0.775}, {3.0, 5.1, 0.8875}});
  guide.stairs = resolveStairSegments(guide.points, {flight}, 0.55);
  ASSERT_EQ(guide.stairs.size(), 1u);
  executor.setRoute(guide);

  lingtu::nav::tests::CollisionBitmap world({-1.0, 2.0, -1.0}, {5.0, 8.0, 3.0}, 0.10);
  // Occupy the rotated front cylinder center along the 0.72 -> 0.0 rad turn arc.
  world.occupy({1.15 + 0.23, 4.825, 0.55});
  auto obs = emptyScanObservation(1.0, 1);
  obs.collision = world.view(1.0);
  obs.body_velocity_valid = true;
  const auto output = awaitScanOutput([&] {
    return executor.tick(routeInput(pose(1.15, 4.825, 0.55, 0.72), nullptr, 0, 1.0, obs));
  });
  EXPECT_EQ(output.reason, "stair_turn_blocked");
  EXPECT_TRUE(output.near_field_stop);
  EXPECT_DOUBLE_EQ(output.cmd_vel.wz, 0.0);
}

TEST(Executor, BuildReferencePreservesMultiFloorSeparation) {
  auto executor = makeScanExecutor();
  // Stair 1 at (3.7, 5.1, 1.35) lies directly underneath Floor 3 at (3.7, 5.1, 4.15).
  executor.setRoute(route({
      {1.5, 4.7, 0.55},
      {3.5, 5.1, 1.25},
      {3.9, 5.1, 1.45},
      {7.3, 5.1, 2.35},
      {7.3, 7.5, 2.35},
      {1.7, 7.5, 4.15},
      {3.7, 5.1, 4.15},
      {7.4, 2.8, 4.15},
  }));
  lingtu::nav::tests::CollisionBitmap world({-1.0, 0.0, -1.0}, {10.0, 10.0, 6.0}, 0.10);
  auto obs = emptyScanObservation(1.0, 1);
  obs.collision = world.view(1.0);
  obs.body_velocity_valid = true;
  const auto output = awaitScanOutput([&] {
    return executor.tick(routeInput(pose(3.7, 5.1, 1.24, 0.0), nullptr, 0, 1.0, obs));
  });
  ASSERT_TRUE(output.path_found) << output.reason;
  ASSERT_FALSE(output.local_path_map.empty());
  EXPECT_LT(output.target.z, 3.0);
  for (const auto &pt : output.local_path_map) {
    EXPECT_LT(pt.z, 3.0);
  }
}

TEST(Executor, ScanStairKeepsPlannerOwnershipAndStopsForCollision) {
  using namespace lingtu::nav::navigation;
  for (const bool descending : {false, true}) {
    SCOPED_TRACE(descending);
    auto executor = makeScanExecutor(3.0, .6);
    StairFlight flight;
    flight.id = "stairs";
    flight.lateralMin = -1.0;
    flight.lateralMax = 1.0;
    flight.treads = {{-2, 0, 0}, {0, .3, .15}, {.3, .6, .3},
                     {.6, .9, .45}, {.9, 3, .6}};
    auto guide = route({{-.4, 0, .4}, {-.01, 0, .4}, {.01, 0, .55},
                        {.29, 0, .55}, {.31, 0, .7}, {.59, 0, .7},
                        {.61, 0, .85}, {.89, 0, .85}, {.91, 0, 1}, {2, 0, 1}});
    if (descending) std::reverse(guide.points.begin(), guide.points.end());
    guide.stairs = resolveStairSegments(guide.points, {flight}, .4);
    ASSERT_EQ(guide.stairs.size(), 1u);
    executor.setRoute(guide);
    const auto body = descending ? pose(1.3, 0, 1, 3.141592653589793)
                                 : pose(-.4, 0, .4, 0);
    const auto requirement = descending ? StairProfile::Descent : StairProfile::Ascent;
    auto input = routeInput(body, nullptr, 0, 1, emptyScanObservation(1));
    input.observation.body_velocity_valid = true;
    ASSERT_EQ(executor.tick(input).stairs.request, requirement);
    const auto tick = [&](double now, bool confirmed = true) {
      input.timestampS = now;
      input.observation = emptyScanObservation(now, static_cast<std::uint64_t>(now * 100));
      input.observation.body_velocity_valid = true;
      input.stairProfile = {requirement, confirmed, false, "actual-stair-model", "", now};
      return executor.tick(input);
    };
    auto output = awaitScanOutput([&] { return tick(1.05); });
    ASSERT_TRUE(output.path_found) << output.reason;
    double now = 1.05;
    bool issued_motion = false;
    for (int i = 0; i < 60; ++i) {
      now += .05;
      output = tick(now);
      issued_motion |= std::hypot(output.cmd_vel.vx, output.cmd_vel.vy) > 1e-6;
      EXPECT_NE(output.reason, "stair_replanning");
      EXPECT_NE(output.reason, "execution_stalled");
    }
    ASSERT_TRUE(issued_motion);
    EXPECT_EQ(output.stairs.phase, StairPhase::Traversing);
    EXPECT_EQ(output.stairs.request, requirement);

    now += .05;
    output = tick(now, false);
    EXPECT_EQ(output.reason, "stair_profile_wait");
    EXPECT_DOUBLE_EQ(output.cmd_vel.vx, 0);
    now += .05;
    output = awaitScanOutput([&] { return tick(now); });
    ASSERT_TRUE(output.path_found) << output.reason;
    bool resumed = false;
    for (int i = 0; i < 8; ++i) {
      now += .05;
      output = tick(now);
      resumed |= std::hypot(output.cmd_vel.vx, output.cmd_vel.vy) > 1e-6;
      EXPECT_NE(output.reason, "execution_stalled");
      EXPECT_EQ(output.stairs.request, requirement);
    }
    ASSERT_TRUE(resumed);

    // An executing spline must not bypass newly observed occupancy.
    input.timestampS = now += .05;
    input.observation = emptyScanObservation(now, 10000);
    input.observation.body_velocity_valid = true;
    input.stairProfile.stampS = now;
    lingtu::nav::tests::CollisionBitmap blocked({-4, -4, -1}, {4, 4, 3}, .1);
    blocked.occupyInflated({0, 0, .5F}, 3.0, 1.0, 2.0);
    input.observation.collision = blocked.view(now, 10000);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    do {
      output = executor.tick(input);
      if (!output.path_found) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      input.timestampS += .01;
    } while (std::chrono::steady_clock::now() < deadline);
    EXPECT_FALSE(output.path_found) << output.reason;
    EXPECT_DOUBLE_EQ(output.cmd_vel.vx, 0) << output.reason;
    EXPECT_DOUBLE_EQ(output.cmd_vel.vy, 0);
    EXPECT_DOUBLE_EQ(output.cmd_vel.wz, 0);
    EXPECT_EQ(output.stairs.request, requirement);

    executor.clear();
    output = executor.tick(input);
    EXPECT_FALSE(output.active);
    EXPECT_EQ(output.stairs.request, StairProfile::Restore);
    EXPECT_DOUBLE_EQ(output.cmd_vel.vx, 0);
  }
}

namespace {
}  // namespace

TEST(Executor, ScanPlanningWaitResumesWithoutOuterRecovery) {
  auto executor = makeScanExecutor(3.0, .6);
  executor.setRoute(route({{0, 0, .5}, {5, 0, .5}}));
  auto body = pose(0, 0, .5, 0);
  double now = 1.0;
  auto tick = [&] {
    auto observation = emptyScanObservation(now);
    observation.clock_mode = nav_kernel::PlanClockMode::External;
    return executor.tick(routeInput(body, nullptr, 0, now, observation));
  };
  auto output = awaitScanOutput(tick);
  ASSERT_GT(output.cmd_vel.vx, 0) << output.reason;
  for (int i = 0; i < 100 && output.cmd_vel.vx <= .1; ++i) {
    now += .02;
    body.position.x += output.cmd_vel.vx * .02;
    output = tick();
    ASSERT_TRUE(output.tracking.active) << output.reason;
  }
  ASSERT_GT(output.cmd_vel.vx, .1);

  // An explicit motion reset discards the spline while retaining the route.
  for (int i = 0; i < 87; ++i) {
    now += .02;
    executor.stopLinearMotion();
    output = tick();
    ASSERT_EQ(output.reason, "local_plan_pending");
    ASSERT_DOUBLE_EQ(output.cmd_vel.vx, 0);
    ASSERT_DOUBLE_EQ(output.cmd_vel.vy, 0);
  }

  output = awaitScanOutput(tick);
  ASSERT_TRUE(output.tracking.active) << output.reason;
  for (int i = 0; i < 19; ++i) {
    now += .02;
    body.position.x += .08 * .02;
    output = tick();
    ASSERT_NE(output.reason, "execution_stalled");
  }

  for (int i = 0; i < 120; ++i) {
    now += .02;
    output = tick();
    EXPECT_NE(output.reason, "execution_stalled");
  }
}

TEST(Executor, SteepRouteJoinUsesHorizontalProjection) {
  auto executor = makeLoop(false, 0.5);
  executor.setRoute(route({
      {0.0, 0.0, 0.0},
      {2.0, 0.0, 10.0},
      {4.0, 0.0, 10.0},
  }));

  const auto output = executor.tick(
      routeInput(pose(1.0, 0.0, 0.0, 0.0), nullptr, 0, 1.0));

  ASSERT_TRUE(output.active);
  // The short lookahead starts from the measured horizontal join at x=1.0;
  // a 3-D projection would incorrectly place it near x=0.02.
  EXPECT_GT(output.target.x, 1.2);
}

TEST(Executor, ArrivalUsesRouteHeight) {
  auto executor = makeLoop();
  executor.setRoute(route({{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}));

  const auto output = tickAtRest(
      executor, routeInput(pose(1.0, 0.0, 0.5, 0.0), nullptr, 0, 1.0));
  EXPECT_FALSE(output.goal_reached);
}

TEST(Executor, ScanReportsItsActualLocalTargetOnTheFullReference) {
  auto executor = makeScanExecutor(3.0);
  executor.setRoute(route({
      {0.0, 0.0, 0.0},
      {10.0, 0.0, 0.0},
      {10.0, 10.0, 0.0},
  }));
  const auto observation = emptyScanObservation(1.0);

  const auto output = awaitScanOutput([&]() {
    return executor.tick(routeInput(pose(5.0, 0.0, 0.0, 0.0), nullptr, 0, 1.0, observation));
  });

  ASSERT_TRUE(output.path_found) << output.reason;
  ASSERT_TRUE(output.local_planner_debug.localTargetValid);
  EXPECT_NEAR(output.target.x, output.local_planner_debug.localTarget.x, 1e-6);
  EXPECT_NEAR(output.target.y, output.local_planner_debug.localTarget.y, 1e-6);
  EXPECT_LT(output.target.x, 10.0);
  EXPECT_EQ(output.target_index, 2U)
      << "SCAN target_index remains the global-route endpoint index";
  ASSERT_GE(output.local_path_body.size(), 2U);
  for (const auto &point : output.local_path_body) {
    EXPECT_GE(point.x, -1e-6) << "the local route must not fold back to the sparse segment start";
  }
}

TEST(Executor, ScanTaskSpeedLimitAllowsBoundedMotion) {
  auto executor = makeScanExecutor();
  auto limited = route({{0.0, 0.0, 0.0}, {3.0, 0.0, 0.0}});
  limited.maxSpeedMps = 0.12;
  executor.setRoute(limited);
  auto body = pose(0.0, 0.0, 0.5, 0.0);
  auto observation = emptyScanObservation(1.0);
  observation.clock_mode = nav_kernel::PlanClockMode::External;
  auto out = awaitScanOutput([&]() {
    return executor.tick(routeInput(body, nullptr, 0, 1.0, observation));
  });
  ASSERT_TRUE(out.path_found) << out.reason;
  bool moved = false;
  for (int i = 1; i <= 10; ++i) {
    observation = emptyScanObservation(1.0 + i * 0.05);
    observation.clock_mode = nav_kernel::PlanClockMode::External;
    out = executor.tick(routeInput(body, nullptr, 0, 1.0 + i * 0.05, observation));
    const double speed = std::hypot(out.cmd_vel.vx, out.cmd_vel.vy);
    EXPECT_LE(speed, 0.120001);
    moved = moved || speed > 1e-4;
  }
  EXPECT_TRUE(moved) << out.reason << " vx=" << out.cmd_vel.vx
                    << " time=" << out.tracking.executionTimeS
                    << " duration=" << out.tracking.durationS
                    << " error=" << out.tracking.positionErrorM;
}

TEST(Executor, ScanMeasuredCollisionFeedbackUsesMapCoordinatesExactlyOnce) {
  lingtu::nav::navigation::ExecutorConfig config;
  config.max_speed = .5;
  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.scan.voxelResolution = .1;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{1, 2, .5}, {1, 4, .5}}));
  auto obs = emptyScanObservation(1);
  lingtu::nav::tests::CollisionBitmap bitmap({-10, -10, -2}, {10, 10, 2}, .1);
  for (double x = .75; x < 1.3; x += .1)
    for (double y = 1.75; y < 2.3; y += .1)
      for (double z = .25; z < .8; z += .1) bitmap.occupy({x, y, z});
  obs.collision = bitmap.view();
  lingtu::nav::tests::CollisionBitmap measured({-10, -10, -2}, {10, 10, 2}, .1);
  measured.occupy({1.05, 2.05, .55});
  const auto bits = measured.view();
  obs.collision.measuredOccupiedStorage = std::make_shared<const std::vector<std::uint8_t>>(
      bits.inflatedBits, bits.inflatedBits + bits.inflatedBytes);
  const double yaw = std::acos(-1.0) / 2;
  lingtu::nav::navigation::ExecutionOutput output;
  for (int i = 0; i < 500 && !output.local_planner_debug.collisionEvidence; ++i) {
    output = executor.tick(routeInput(pose(1, 2, .5, yaw), nullptr, 0, 1, obs));
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  ASSERT_TRUE(output.local_planner_debug.collisionEvidence) << output.reason;
  const auto &evidence = *output.local_planner_debug.collisionEvidence;
  ASSERT_TRUE(evidence.measuredPoints);
  ASSERT_EQ(evidence.measuredPoints->size(), 1U);
  EXPECT_NEAR(evidence.measuredPoints->front().x, 1.05, 1e-6);
  EXPECT_NEAR(evidence.measuredPoints->front().y, 2.05, 1e-6);
  EXPECT_NEAR(evidence.measuredPoints->front().z, .55, 1e-6);
}

TEST(Executor, HorizontalAcceptanceDoesNotWidenTaskHeightTolerance) {
  for (bool perGoalRadius : {false, true}) {
    SCOPED_TRACE(perGoalRadius ? "goal override" : "Product radius");
    lingtu::nav::navigation::ExecutorConfig config;
    config.goal_reached_m = perGoalRadius ? .1 : .8;
    config.goal_height_tolerance_m = .2;
    nav_kernel::LocalPlannerParams params;
    params.backend = nav_kernel::LocalPlannerBackend::Scan;
    auto executor = makeConfiguredExecutor(config, params);
    executor.setRoute(route({{0,0,0},{1,0,.5}},std::nullopt,
                            perGoalRadius ? .8 : .1));
    executor.tick(routeInput(pose(0,0,0,0),nullptr,0,1));
    const auto wrongHeight = tickAtRest(executor,
        routeInput(pose(1,0,0,0),nullptr,0,1.1));
    EXPECT_FALSE(wrongHeight.goal_reached);
    EXPECT_TRUE(wrongHeight.active);
    executor.resetMotion();
    const auto inHeight = tickAtRest(executor,
        routeInput(pose(1,0,.35,0),nullptr,0,3));
    EXPECT_TRUE(inHeight.goal_reached) << inHeight.reason;
  }
}

TEST(Executor, BodyBlocksRouteAndIntent) {
  namespace c = lingtu::nav::collision;
  for (bool assisted : {false,true}) {
    SCOPED_TRACE(assisted ? "MotionIntent" : "XYZ route");
    auto body = std::make_shared<c::Body>();
    body->margin_m = 0;
    c::Part part;
    part.link = "base";
    part.half_size = {.3,.1,.1};
    body->parts.push_back(part);
    lingtu::nav::navigation::ExecutorConfig config;
    config.body = body;
    nav_kernel::LocalPlannerParams params;
    params.backend = nav_kernel::LocalPlannerBackend::Scan;
    params.scan.voxelResolution = .1;
    auto executor = makeConfiguredExecutor(config,params);
    EXPECT_EQ(executor.body(),body);
    executor.setRoute({{{0,0,.5},{2,0,.5}}});
    lingtu::nav::tests::CollisionBitmap raw({-3,-3,-1},{3,3,2},.1);
    lingtu::nav::tests::CollisionBitmap inflated({-3,-3,-1},{3,3,2},.1);
    raw.occupy({.25,.05,.55});
    auto obs = emptyScanObservation(1);
    obs.clock_mode = nav_kernel::PlanClockMode::External;
    obs.collision = inflated.view(1);
    const auto measured = raw.view(1);
    obs.collision.measuredOccupiedStorage =
        std::make_shared<const std::vector<std::uint8_t>>(
            measured.inflatedBits,measured.inflatedBits+measured.inflatedBytes);
    obs.collision.knownFreeStorage =
        std::make_shared<const std::vector<std::uint8_t>>(measured.inflatedBytes,255U);
    const auto tick = [&] {
      return executor.tick(assisted
          ? intentInput({{0,0,.5},0},{.4,0,0},nullptr,0,1,obs)
          : routeInput({{0,0,.5},0},nullptr,0,1,obs));
    };
    const auto output = awaitScanOutput(tick);
    EXPECT_TRUE(output.path_found) << output.reason;
    EXPECT_NE(output.reason, "scan_body_collision");
  }
}

TEST(Executor, ExplicitXYZRouteBodyOverridesTheConfiguredEnvelope) {
  namespace c = lingtu::nav::collision;
  const auto makeBody = [](double halfWidth) {
    auto body = std::make_shared<c::Body>();
    body->margin_m = 0;
    c::Part part;
    part.link = "base";
    part.half_size = {.1,halfWidth,.1};
    body->parts.push_back(part);
    return body;
  };
  lingtu::nav::navigation::ExecutorConfig config;
  config.body = makeBody(.4);
  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.scan.voxelResolution = .1;
  auto executor = makeConfiguredExecutor(config,params);
  auto active = route({{0,0,.5},{2,0,.5}});
  active.body = makeBody(.05);
  executor.setRoute(std::move(active));
  lingtu::nav::tests::CollisionBitmap raw({-3,-3,-1},{3,3,2},.1);
  lingtu::nav::tests::CollisionBitmap inflated({-3,-3,-1},{3,3,2},.1);
  raw.occupy({.05,.25,.55});
  auto obs = emptyScanObservation(1);
  obs.clock_mode = nav_kernel::PlanClockMode::External;
  obs.collision = inflated.view(1);
  const auto measured = raw.view(1);
  obs.collision.measuredOccupiedStorage =
      std::make_shared<const std::vector<std::uint8_t>>(
          measured.inflatedBits,measured.inflatedBits+measured.inflatedBytes);
  obs.collision.knownFreeStorage =
      std::make_shared<const std::vector<std::uint8_t>>(measured.inflatedBytes,255U);
  auto output = awaitScanOutput([&] {
    return executor.tick(routeInput({{0,0,.5},0},nullptr,0,1,obs));
  });
  EXPECT_TRUE(output.path_found) << output.reason << ':' << output.local_planner_debug.searchReason;
  // The initial spline starts at rest. Advance its external clock while the
  // same static-world observation remains fresh; readiness alone is not motion.
  for (int tick = 1; tick <= 10 && std::hypot(output.cmd_vel.vx,output.cmd_vel.vy) <= 1e-4;
       ++tick) {
    const double stamp = 1.0 + tick * .02;
    obs.odom_stamp_s = stamp;
    output = awaitScanOutput([&] {
      return executor.tick(routeInput({{0,0,.5},0},nullptr,0,stamp,obs));
    });
  }
  EXPECT_TRUE(output.path_found) << output.reason << ':' << output.local_planner_debug.searchReason;
  EXPECT_GT(std::hypot(output.cmd_vel.vx,output.cmd_vel.vy),1e-4)
      << output.reason << " execution_time=" << output.tracking.executionTimeS;
}

TEST(Executor, FinalHoldReplansFromCurrentPose) {
  auto executor = makeScanExecutor();
  executor.setRoute(route({{0, 0, .5}, {3, 0, .5}}));
  auto body = pose(0, 0, .5, 0);
  double now = 1.0;
  const auto tick = [&] {
    auto observation = emptyScanObservation(now);
    observation.clock_mode = nav_kernel::PlanClockMode::External;
    observation.body_velocity_valid = true;
    return executor.tick(routeInput(body, nullptr, 0, now, observation));
  };
  ASSERT_TRUE(awaitScanOutput(tick).tracking.active);
  now += .2;
  const auto moving = tick();
  ASSERT_TRUE(moving.tracking.active) << moving.reason;
  ASSERT_GT(moving.cmd_vel.vx, 0.0);
  const auto route_generation = moving.route_generation;

  executor.resetMotion();
  body.position.y = .3;
  now += .05;
  const auto fresh = awaitScanOutput(tick);
  ASSERT_TRUE(fresh.tracking.active) << fresh.reason;
  ASSERT_FALSE(fresh.local_path_map.empty());
  EXPECT_NEAR(fresh.local_path_map.front().x, body.position.x, 1e-6);
  EXPECT_NEAR(fresh.local_path_map.front().y, body.position.y, 1e-6);
  EXPECT_DOUBLE_EQ(fresh.tracking.executionTimeS, 0.0);
  EXPECT_EQ(fresh.route_generation, route_generation);
  EXPECT_TRUE(executor.hasRoute());
  EXPECT_FALSE(fresh.goal_reached);
  EXPECT_NEAR(fresh.target.x, 3.0, 1e-6);
}

TEST(Executor, AutonomousScanSkipsPreviewResweepAndGain) {
  namespace c = lingtu::nav::collision;
  auto body = std::make_shared<c::Body>();
  body->margin_m = 0.0;
  c::Part part;
  part.link = "base";
  part.half_size = {.15, .10, .10};
  body->parts.push_back(part);

  lingtu::nav::navigation::ExecutorConfig config;
  config.max_speed = 1.0;
  config.goal_reached_m = 0.035;
  config.follower.spline.finishDistance = 0.02;
  config.follower.spline.positionGain = 1.0;
  config.follower.spline.yawGain = 2.0;
  config.follower.spline.maxYawRateRadS = 1.0;
  config.follower.spline.headingErrorThreshold = 0.8;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.scan.voxelResolution = 0.10;
  auto executor = makeConfiguredExecutor(config, params);

  auto active = route({{0.0, 0.0, 0.5}, {1.0, 0.0, 0.5}});
  active.body = body;
  executor.setRoute(std::move(active));

  lingtu::nav::tests::CollisionBitmap raw({-3, -3, -1}, {3, 3, 2}, 0.10);
  lingtu::nav::tests::CollisionBitmap inflated({-3, -3, -1}, {3, 3, 2}, 0.10);
  auto obs = emptyScanObservation(1.0);
  obs.clock_mode = nav_kernel::PlanClockMode::External;
  obs.collision = inflated.view(1.0);
  const auto measured = raw.view(1.0);
  obs.collision.measuredOccupiedStorage =
      std::make_shared<const std::vector<std::uint8_t>>(
          measured.inflatedBits, measured.inflatedBits + measured.inflatedBytes);
  obs.collision.knownFreeStorage =
      std::make_shared<const std::vector<std::uint8_t>>(measured.inflatedBytes, 255U);

  auto output = awaitScanOutput([&] {
    return executor.tick(routeInput(pose(0.92, 0.0, 0.5, 0.3), nullptr, 0, 1.0, obs));
  });
  ASSERT_TRUE(output.path_found) << output.reason;
  EXPECT_NE(output.reason, "scan_body_collision");
  obs.odom_stamp_s = 1.05;
  output = awaitScanOutput([&] {
    return executor.tick(routeInput(pose(0.92, 0.0, 0.5, 0.3), nullptr, 0, 1.05, obs));
  });
  ASSERT_TRUE(output.path_found) << output.reason;
  EXPECT_NE(output.reason, "scan_body_collision");
  EXPECT_GT(std::abs(output.cmd_vel.wz), 1e-3);
}

TEST(Executor, BlockedRouteReplansAfterTimeout) {
  lingtu::nav::navigation::ExecutorConfig config;
  config.max_speed = 1.0;
  config.local_block_replan_timeout_s = 1.0;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.10;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{0.0, 0.0, 0.4}, {4.0, 0.0, 0.4}}));

  lingtu::nav::tests::CollisionBitmap blocked({-3.0, -3.0, -0.5}, {5.0, 3.0, 1.5}, 0.10);
  // Wide wall spanning the local collision window so SCAN cannot route around it.
  for (double x = 1.4; x <= 2.01; x += 0.1) {
    for (double y = -2.9; y <= 2.91; y += 0.1) {
      for (double z = 0.0; z <= 1.01; z += 0.1) {
        blocked.occupy({x, y, z});
      }
    }
  }
  auto obs = emptyScanObservation(1.0);
  obs.clock_mode = nav_kernel::PlanClockMode::External;
  obs.collision = blocked.view(1.0, 7U);

  lingtu::nav::navigation::ExecutionOutput early;
  for (int i = 0; i < 40; ++i) {
    const double t = 1.0 + 0.01 * i;
    obs.odom_stamp_s = t;
    obs.collision = blocked.view(t, 7U);
    early = executor.tick(routeInput(pose(0.0, 0.0, 0.4, 0.0), nullptr, 0, t, obs));
    if (!early.path_found && early.reason != "local_plan_pending") break;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  ASSERT_FALSE(early.path_found) << early.reason;
  EXPECT_FALSE(early.planning_failed) << "blockage under 1 s must not trigger early replan";

  // Advance clock past the 1.0 s local-block timeout without waiting for 1000 SCAN failures.
  obs.odom_stamp_s = 2.5;
  obs.collision = blocked.view(2.5, 7U);
  const auto replan =
      executor.tick(routeInput(pose(0.0, 0.0, 0.4, 0.0), nullptr, 0, 2.5, obs));
  EXPECT_TRUE(replan.planning_failed) << replan.reason;
  EXPECT_EQ(replan.reason, "local_blocked_replan");
  ASSERT_TRUE(replan.blocked_point.has_value());
  ASSERT_TRUE(replan.blocked_radius_m.has_value());
  EXPECT_GE(*replan.blocked_radius_m, 0.3);
  EXPECT_EQ(replan.blocked_obstacle_generation, 7U);
}

TEST(Executor, RotateRecoveryTurnsSafelyAndCompletes) {
  lingtu::nav::navigation::ExecutorConfig config;
  config.recovery.rotate_speed = 0.6;
  config.recovery.rotate_angle = 1.0;
  config.recovery.timeout_s = 10.0;
  config.recovery.check_step = 0.25;
  config.follower.spline.maxYawRateRadS = 0.8;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.10;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{0.0, 0.0, 0.4}, {3.0, 0.0, 0.4}}));

  auto obs = emptyScanObservation(1.0);
  double yaw = 0.0;
  double t = 1.0;
  bool completed = false;
  for (int step = 0; step < 60; ++step) {
    obs.odom_stamp_s = t;
    lingtu::nav::navigation::ExecutionInput in;
    in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
    in.mapBody = pose(0.0, 0.0, 0.4, yaw);
    in.timestampS = t;
    in.observation = obs;
    const auto out = executor.tick(in);
    EXPECT_DOUBLE_EQ(out.cmd_vel.vx, 0.0);
    EXPECT_DOUBLE_EQ(out.cmd_vel.vy, 0.0);
    if (out.recovery == lingtu::nav::navigation::RecoveryStatus::Done) {
      EXPECT_DOUBLE_EQ(out.cmd_vel.wz, 0.0);
      completed = true;
      break;
    }
    ASSERT_EQ(out.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << out.reason;
    EXPECT_GT(std::abs(out.cmd_vel.wz), 0.1);
    EXPECT_LE(std::abs(out.cmd_vel.wz), 0.6 + 1e-6);
    yaw += out.cmd_vel.wz * 0.05;
    t += 0.05;
  }
  EXPECT_TRUE(completed);
}

TEST(Executor, RotateRecoveryEscapesNarrowSlotAndRotates) {
  namespace c = lingtu::nav::collision;
  auto body = std::make_shared<c::Body>();
  body->margin_m = 0.0;
  c::Part part;
  part.link = "base";
  part.half_size = {0.35, 0.15, 0.15};
  body->parts.push_back(part);

  lingtu::nav::navigation::ExecutorConfig config;
  config.body = body;
  config.recovery.rotate_speed = 0.5;
  config.recovery.rotate_angle = 3.14;
  config.recovery.check_step = 0.30;
  config.recovery.translation_speed = 0.25;
  config.recovery.min_translation_speed = 0.18;
  config.recovery.escape_distance_m = 0.35;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{0.0, 0.0, 0.4}, {3.0, 0.0, 0.4}}));

  // U-shaped narrow slot: walls left, right, and front (5 cm clear of the
  // zero-margin body, narrower than rotating sweep), open behind (-X).
  lingtu::nav::tests::CollisionBitmap tight({-2.0, -2.0, -0.5}, {2.0, 2.0, 1.5}, 0.05);
  for (double x = -0.45; x <= 0.45; x += 0.05) {
    for (double z = 0.2; z <= 0.6; z += 0.05) {
      tight.occupy({x, 0.22, z});
      tight.occupy({x, -0.22, z});
    }
  }
  for (double y = -0.22; y <= 0.22; y += 0.05) {
    for (double z = 0.2; z <= 0.6; z += 0.05) {
      tight.occupy({0.42, y, z});
    }
  }
  auto obs = emptyScanObservation(1.0);
  obs.collision = tight.view(1.0, 3U);
  obs.collision.measuredOccupiedStorage = std::make_shared<const std::vector<std::uint8_t>>(
      obs.collision.inflatedBits, obs.collision.inflatedBits + obs.collision.inflatedBytes);

  auto robot = pose(0.0, 0.0, 0.4, 0.0);
  double t = 1.0;
  bool saw_escape = false;
  bool saw_rotate = false;
  bool completed = false;
  for (int i = 0; i < 160; ++i) {
    obs.odom_stamp_s = t;
    lingtu::nav::navigation::ExecutionInput in;
    in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
    in.mapBody = robot;
    in.timestampS = t;
    in.observation = obs;
    const auto out = executor.tick(in);
    if (out.recovery == lingtu::nav::navigation::RecoveryStatus::Done) {
      completed = true;
      break;
    }
    ASSERT_EQ(out.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << out.reason;
    if (out.recovery_phase == lingtu::nav::navigation::RecoveryPhase::EscapeTranslate) {
      saw_escape = true;
      EXPECT_TRUE(out.recovery_escaping);
      EXPECT_LT(out.cmd_vel.vx, -0.15);
      EXPECT_DOUBLE_EQ(out.cmd_vel.wz, 0.0);
    } else if (out.recovery_phase == lingtu::nav::navigation::RecoveryPhase::Rotate) {
      saw_rotate = true;
      EXPECT_FALSE(out.recovery_escaping);
      EXPECT_GE(std::abs(out.cmd_vel.wz), 0.35 - 1e-6);
    }
    const double c_yaw = std::cos(robot.yaw);
    const double s_yaw = std::sin(robot.yaw);
    robot.position.x += (c_yaw * out.cmd_vel.vx - s_yaw * out.cmd_vel.vy) * 0.05;
    robot.position.y += (s_yaw * out.cmd_vel.vx + c_yaw * out.cmd_vel.vy) * 0.05;
    robot.yaw += out.cmd_vel.wz * 0.05;
    t += 0.05;
  }
  EXPECT_TRUE(saw_escape);
  EXPECT_TRUE(saw_rotate);
  EXPECT_TRUE(completed);
  EXPECT_LT(robot.position.x, -0.35);
}

TEST(Executor, RotateRecoverySurroundedReturnsBlocked) {
  namespace c = lingtu::nav::collision;
  auto body = std::make_shared<c::Body>();
  body->margin_m = 0.0;
  c::Part part;
  part.link = "base";
  part.half_size = {0.35, 0.15, 0.15};
  body->parts.push_back(part);

  lingtu::nav::navigation::ExecutorConfig config;
  config.body = body;
  config.recovery.rotate_speed = 0.5;
  config.recovery.rotate_angle = 3.14;
  config.recovery.check_step = 0.30;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{0.0, 0.0, 0.4}, {3.0, 0.0, 0.4}}));

  // Fully enclosed box around the robot so neither rotation nor translation is clear.
  lingtu::nav::tests::CollisionBitmap boxed({-2.0, -2.0, -0.5}, {2.0, 2.0, 1.5}, 0.05);
  for (double x = -0.45; x <= 0.45; x += 0.05) {
    for (double z = 0.2; z <= 0.6; z += 0.05) {
      boxed.occupy({x, 0.19, z});
      boxed.occupy({x, -0.19, z});
    }
  }
  for (double y = -0.20; y <= 0.20; y += 0.05) {
    for (double z = 0.2; z <= 0.6; z += 0.05) {
      boxed.occupy({0.42, y, z});
      boxed.occupy({-0.42, y, z});
    }
  }
  auto obs = emptyScanObservation(1.0);
  obs.collision = boxed.view(1.0, 3U);
  obs.collision.measuredOccupiedStorage = std::make_shared<const std::vector<std::uint8_t>>(
      obs.collision.inflatedBits, obs.collision.inflatedBits + obs.collision.inflatedBytes);

  lingtu::nav::navigation::ExecutionInput in;
  in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
  in.mapBody = pose(0.0, 0.0, 0.4, 0.0);
  in.timestampS = 1.0;
  in.observation = obs;
  const auto out = executor.tick(in);
  EXPECT_EQ(out.recovery, lingtu::nav::navigation::RecoveryStatus::Blocked);
  EXPECT_EQ(out.reason, "recovery_surrounded_blocked");
  EXPECT_DOUBLE_EQ(out.cmd_vel.vx, 0.0);
  EXPECT_DOUBLE_EQ(out.cmd_vel.vy, 0.0);
  EXPECT_DOUBLE_EQ(out.cmd_vel.wz, 0.0);
}

TEST(Executor, RecoveryMarginGrazeEscapesViaBoundaryDeparture) {
  namespace c = lingtu::nav::collision;
  auto body = std::make_shared<c::Body>();
  body->margin_m = 0.08;
  c::Part part;
  part.link = "base";
  part.half_size = {0.30, 0.15, 0.15};
  body->parts.push_back(part);

  lingtu::nav::navigation::ExecutorConfig config;
  config.body = body;
  config.recovery.translation_speed = 0.25;
  config.recovery.escape_distance_m = 0.35;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderOffset = 0.15;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{0.0, 0.0, 0.4}, {3.0, 0.0, 0.4}}));

  // Wall at x = 0.36 grazes body.margin_m (0.30 + 0.08 = 0.38) while zero-margin body (0.30) is clear.
  lingtu::nav::tests::CollisionBitmap map({-2.0, -2.0, -0.5}, {2.0, 2.0, 1.5}, 0.05);
  for (double y = -0.60; y <= 0.60; y += 0.05) {
    for (double z = 0.2; z <= 0.6; z += 0.05) {
      map.occupy({0.36, y, z});
    }
  }
  auto obs = emptyScanObservation(1.0);
  obs.collision = map.view(1.0, 4U);
  obs.collision.measuredOccupiedStorage = std::make_shared<const std::vector<std::uint8_t>>(
      obs.collision.inflatedBits, obs.collision.inflatedBits + obs.collision.inflatedBytes);

  lingtu::nav::navigation::ExecutionInput in;
  in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
  in.mapBody = pose(0.0, 0.0, 0.4, 0.0);
  in.timestampS = 1.0;
  in.observation = obs;
  const auto out = executor.tick(in);
  EXPECT_EQ(out.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << out.reason;
  EXPECT_EQ(out.recovery_phase, lingtu::nav::navigation::RecoveryPhase::EscapeTranslate);
  EXPECT_TRUE(out.recovery_escaping);
  EXPECT_LT(out.cmd_vel.vx, -0.15);
}

TEST(Executor, RecoveryYawFloorAndEarlyExit) {
  lingtu::nav::navigation::ExecutorConfig config;
  config.recovery.rotate_speed = 0.5;
  config.recovery.min_rotate_speed = 0.35;
  config.recovery.rotate_angle = 3.14;
  config.recovery.early_exit_angle_rad = 0.60;
  config.follower.spline.maxYawRateRadS = 1.0;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.10;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{0.0, 0.0, 0.4}, {3.0, 0.0, 0.4}}));

  // Verify early exit on open space well before 180 deg.
  auto obs = emptyScanObservation(1.0);
  double yaw = 0.0;
  double t = 1.0;
  double min_wz = 999.0;
  bool done = false;
  for (int i = 0; i < 60; ++i) {
    obs.odom_stamp_s = t;
    lingtu::nav::navigation::ExecutionInput in;
    in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
    in.mapBody = pose(0.0, 0.0, 0.4, yaw);
    in.timestampS = t;
    in.observation = obs;
    const auto out = executor.tick(in);
    if (out.recovery == lingtu::nav::navigation::RecoveryStatus::Done) {
      done = true;
      break;
    }
    ASSERT_EQ(out.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << out.reason;
    min_wz = std::min(min_wz, std::abs(out.cmd_vel.wz));
    yaw += out.cmd_vel.wz * 0.05;
    t += 0.05;
  }
  EXPECT_TRUE(done);
  EXPECT_GE(min_wz, 0.35 - 1e-6);
  EXPECT_LT(std::abs(yaw), 1.2) << "early exit should complete before spinning full 180 deg";

  // Verify deadband yaw floor even when remaining angle is tiny (0.05 rad).
  config.recovery.rotate_angle = 0.40;
  config.recovery.early_exit_angle_rad = 2.0;
  auto floor_exec = makeConfiguredExecutor(config, params);
  floor_exec.setRoute(route({{0.0, 0.0, 0.4}, {3.0, 0.0, 0.4}}));
  lingtu::nav::navigation::ExecutionInput in;
  in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
  in.mapBody = pose(0.0, 0.0, 0.4, 0.0);
  in.timestampS = 1.0;
  in.observation = emptyScanObservation(1.0);
  const auto first = floor_exec.tick(in);
  ASSERT_EQ(first.recovery, lingtu::nav::navigation::RecoveryStatus::Running);
  const double sign = first.cmd_vel.wz > 0.0 ? 1.0 : -1.0;
  in.mapBody = pose(0.0, 0.0, 0.4, sign * 0.35);
  in.timestampS = 1.5;
  in.observation = emptyScanObservation(1.5);
  const auto near_end = floor_exec.tick(in);
  ASSERT_EQ(near_end.recovery, lingtu::nav::navigation::RecoveryStatus::Running);
  EXPECT_GE(std::abs(near_end.cmd_vel.wz), 0.35 - 1e-6);
}

TEST(Executor, RecoveryEscapeVetoesInflatedNegativeObstacleCliff) {
  namespace c = lingtu::nav::collision;
  auto body = std::make_shared<c::Body>();
  body->margin_m = 0.0;
  c::Part part;
  part.link = "base";
  part.half_size = {0.35, 0.15, 0.15};
  body->parts.push_back(part);

  lingtu::nav::navigation::ExecutorConfig config;
  config.body = body;
  config.recovery.check_step = 0.30;
  config.recovery.translation_speed = 0.25;
  config.recovery.escape_distance_m = 0.35;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderOffset = 0.18;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{0.0, 0.0, 0.4}, {3.0, 0.0, 0.4}}));

  // Front and right walls in measured (5 cm clear of zero-margin body, blocking
  // +/-0.30 rad turns); negative-obstacle cliff painted ONLY in inflatedBits
  // behind (-X) and diagonal-back; open deck only to the left (+Y).
  lingtu::nav::tests::CollisionBitmap measured({-2.0, -2.0, -0.5}, {2.0, 2.0, 1.5}, 0.05);
  lingtu::nav::tests::CollisionBitmap inflated({-2.0, -2.0, -0.5}, {2.0, 2.0, 1.5}, 0.05);
  for (double y = -0.50; y <= 0.50; y += 0.05) {
    for (double z = 0.2; z <= 0.6; z += 0.05) {
      measured.occupy({0.42, y, z});
      inflated.occupy({0.42, y, z});
    }
  }
  for (double x = -0.45; x <= 0.45; x += 0.05) {
    for (double z = 0.2; z <= 0.6; z += 0.05) {
      measured.occupy({x, -0.22, z});
      inflated.occupy({x, -0.22, z});
    }
  }
  // Inflated-only cliff/pit barrier across x <= -0.22 (not present in measured!).
  for (double x = -1.20; x <= -0.22; x += 0.05) {
    for (double y = -1.20; y <= 1.20; y += 0.05) {
      for (double z = 0.1; z <= 0.7; z += 0.05) {
        inflated.occupy({x, y, z});
      }
    }
  }
  auto obs = emptyScanObservation(1.0);
  obs.collision = inflated.view(1.0, 5U);
  const auto meas_view = measured.view(1.0, 5U);
  obs.collision.measuredOccupiedStorage = std::make_shared<const std::vector<std::uint8_t>>(
      meas_view.inflatedBits, meas_view.inflatedBits + meas_view.inflatedBytes);

  // Also test escapeClear directly: backing into the inflated-only cliff MUST return false.
  nav_kernel::LocalPlanner probe_planner(params);
  nav_kernel::LocalPlanRequest probe_req;
  probe_req.robot.pose = pose(0.0, 0.0, 0.4, 0.0);
  probe_req.body = body;
  probe_req.environment.collision = obs.collision;
  EXPECT_FALSE(probe_planner.escapeClear(probe_req, {-0.35, 0.0, 0.4}));
  EXPECT_TRUE(probe_planner.escapeClear(probe_req, {0.0, 0.35, 0.4}));

  // Recovery must veto -X (cliff) and escape safely toward +Y (open deck).
  lingtu::nav::navigation::ExecutionInput in;
  in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
  in.mapBody = pose(0.0, 0.0, 0.4, 0.0);
  in.timestampS = 1.0;
  in.observation = obs;
  const auto out = executor.tick(in);
  EXPECT_EQ(out.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << out.reason;
  EXPECT_EQ(out.recovery_phase, lingtu::nav::navigation::RecoveryPhase::EscapeTranslate);
  EXPECT_GE(out.cmd_vel.vx, -1e-6) << "must never back toward inflated cliff/pit";
  EXPECT_GT(out.cmd_vel.vy, 0.15) << "must sidestep toward open deck (+Y)";
}

TEST(Executor, RecoveryShortBackupAndRetryShift) {
  namespace c = lingtu::nav::collision;
  auto body = std::make_shared<c::Body>();
  body->margin_m = 0.0;
  c::Part part;
  part.link = "base";
  part.half_size = {0.35, 0.15, 0.15};
  body->parts.push_back(part);

  lingtu::nav::navigation::ExecutorConfig config;
  config.body = body;
  config.recovery.check_step = 0.30;
  config.recovery.translation_speed = 0.25;
  config.recovery.min_translation_speed = 0.18;
  config.recovery.escape_distance_m = 0.35;
  config.recovery.early_exit_angle_rad = 0.60;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{0.0, 0.0, 0.4}, {3.0, 0.0, 0.4}}));

  // Tight corridor (0.40 m inner width, 5 cm per side: too narrow to turn,
  // clear to translate) with a back wall allowing only the 0.18 m backup leg.
  lingtu::nav::tests::CollisionBitmap slot({-2.0, -2.0, -0.5}, {2.0, 2.0, 1.5}, 0.05);
  for (double x = -0.60; x <= 0.45; x += 0.05) {
    for (double z = 0.2; z <= 0.6; z += 0.05) {
      slot.occupy({x, 0.22, z});
      slot.occupy({x, -0.22, z});
    }
  }
  for (double y = -0.25; y <= 0.25; y += 0.05) {
    for (double z = 0.2; z <= 0.6; z += 0.05) {
      slot.occupy({0.42, y, z});
      slot.occupy({-0.58, y, z});
    }
  }
  auto obs = emptyScanObservation(1.0);
  obs.collision = slot.view(1.0, 6U);
  obs.collision.measuredOccupiedStorage = std::make_shared<const std::vector<std::uint8_t>>(
      obs.collision.inflatedBits, obs.collision.inflatedBits + obs.collision.inflatedBytes);

  auto robot = pose(0.0, 0.0, 0.4, 0.0);
  double t = 1.0;
  std::string done_reason;
  for (int i = 0; i < 40; ++i) {
    obs.odom_stamp_s = t;
    lingtu::nav::navigation::ExecutionInput in;
    in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
    in.mapBody = robot;
    in.timestampS = t;
    in.observation = obs;
    const auto out = executor.tick(in);
    if (out.recovery == lingtu::nav::navigation::RecoveryStatus::Done) {
      done_reason = out.reason;
      break;
    }
    ASSERT_EQ(out.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << out.reason;
    robot.position.x += out.cmd_vel.vx * 0.05;
    robot.position.y += out.cmd_vel.vy * 0.05;
    t += 0.05;
  }
  EXPECT_EQ(done_reason, "escape_recovery_done");
  EXPECT_LE(robot.position.x, -0.17);

  // Retry #2 in open space at the same anchor triggers EscapeTranslate with a
  // shifted direction; clear() resets retry history so rotation starts directly.
  lingtu::nav::tests::CollisionBitmap open({-2.0, -2.0, -0.5}, {2.0, 2.0, 1.5}, 0.05);
  obs.collision = open.view(t, 7U);
  obs.collision.measuredOccupiedStorage = std::make_shared<const std::vector<std::uint8_t>>(
      obs.collision.inflatedBits, obs.collision.inflatedBits + obs.collision.inflatedBytes);
  lingtu::nav::navigation::ExecutionInput retry_in;
  retry_in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
  retry_in.mapBody = pose(0.0, 0.0, 0.4, 0.0);
  retry_in.timestampS = t + 0.1;
  retry_in.observation = obs;
  const auto retry_out = executor.tick(retry_in);
  EXPECT_EQ(retry_out.recovery, lingtu::nav::navigation::RecoveryStatus::Running);
  EXPECT_EQ(retry_out.recovery_phase, lingtu::nav::navigation::RecoveryPhase::EscapeTranslate);
  EXPECT_GT(retry_out.cmd_vel.vy, 0.05) << "attempt #2 shifts to 150 deg diagonal-back";

  executor.clear();
  executor.setRoute(route({{0.0, 0.0, 0.4}, {3.0, 0.0, 0.4}}));
  retry_in.timestampS = t + 0.2;
  const auto fresh_out = executor.tick(retry_in);
  EXPECT_EQ(fresh_out.recovery, lingtu::nav::navigation::RecoveryStatus::Running);
  EXPECT_EQ(fresh_out.recovery_phase, lingtu::nav::navigation::RecoveryPhase::Rotate);
}

TEST(Executor, RecoveryRetryTriggersEscapeAndResetsAfterProgress) {
  lingtu::nav::navigation::ExecutorConfig config;
  config.recovery.rotate_speed = 0.6;
  config.recovery.rotate_angle = 0.50;
  config.recovery.early_exit_angle_rad = 0.45;
  config.recovery.translation_speed = 0.25;
  config.recovery.escape_distance_m = 0.35;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.10;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{0.0, 0.0, 0.4}, {4.0, 0.0, 0.4}}));

  // Attempt 1 in open space: goes straight to Phase B rotation.
  auto obs = emptyScanObservation(1.0);
  double yaw = 0.0;
  double t = 1.0;
  lingtu::nav::navigation::ExecutionInput in;
  in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
  in.observation = obs;
  bool first_done = false;
  for (int i = 0; i < 40; ++i) {
    in.mapBody = pose(0.0, 0.0, 0.4, yaw);
    in.timestampS = t;
    in.observation.odom_stamp_s = t;
    const auto out = executor.tick(in);
    if (out.recovery == lingtu::nav::navigation::RecoveryStatus::Done) {
      first_done = true;
      break;
    }
    ASSERT_EQ(out.recovery_phase, lingtu::nav::navigation::RecoveryPhase::Rotate);
    yaw += out.cmd_vel.wz * 0.05;
    t += 0.05;
  }
  ASSERT_TRUE(first_done);

  // Attempt 2 at the same spot (after resetRecovery, as GoalRuntime does): must trigger Phase A escape!
  executor.resetRecovery();
  t += 0.5;
  in.mapBody = pose(0.05, 0.0, 0.4, yaw);
  in.timestampS = t;
  in.observation = emptyScanObservation(t);
  const auto retry = executor.tick(in);
  EXPECT_EQ(retry.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << retry.reason;
  EXPECT_EQ(retry.recovery_phase, lingtu::nav::navigation::RecoveryPhase::EscapeTranslate);
  EXPECT_TRUE(retry.recovery_escaping);
  EXPECT_GT(std::hypot(retry.cmd_vel.vx, retry.cmd_vel.vy), 0.15);

  // After clearing / moving >= 0.80 m away, history resets back to fresh Attempt 1 (Rotate).
  executor.resetRecovery();
  t += 0.5;
  in.mapBody = pose(1.5, 0.0, 0.4, 0.0);
  in.timestampS = t;
  in.observation = emptyScanObservation(t);
  const auto fresh = executor.tick(in);
  EXPECT_EQ(fresh.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << fresh.reason;
  EXPECT_EQ(fresh.recovery_phase, lingtu::nav::navigation::RecoveryPhase::Rotate);
}

TEST(Executor, StairTraversingForwardsFlightBodyYawToPlannerAndFollower) {
  using namespace lingtu::nav::navigation;
  auto executor = makeScanExecutor(3.0, 0.6);
  StairFlight flight;
  flight.id = "lateral-shift-stairs";
  flight.axis = {1.0, 0.0, 0.0};
  flight.lateralMin = -1.0;
  flight.lateralMax = 1.0;
  flight.treads = {{-2.0, 0.0, 0.0}, {0.0, 0.3, 0.15}, {0.3, 0.6, 0.30},
                   {0.6, 0.9, 0.45}, {0.9, 3.0, 0.60}};
  // Route drifts laterally (+Y) across the treads so the spline tangent yaw
  // diverges positively from the flight axis yaw (0.0 rad).
  auto guide = route({{-0.4, -0.35, 0.40}, {-0.01, -0.35, 0.40}, {0.01, -0.35, 0.55},
                      {0.29, -0.15, 0.55}, {0.31, -0.15, 0.70}, {0.59, 0.05, 0.70},
                      {0.61, 0.05, 0.85}, {0.89, 0.25, 0.85}, {0.91, 0.25, 1.00},
                      {2.0, 0.35, 1.00}});
  guide.stairs = resolveStairSegments(guide.points, {flight}, 0.40);
  ASSERT_EQ(guide.stairs.size(), 1U);
  executor.setRoute(guide);

  auto entry_obs = emptyScanObservation(1.0, 1U);
  entry_obs.clock_mode = nav_kernel::PlanClockMode::External;
  entry_obs.body_velocity_valid = true;
  auto input = routeInput(pose(-0.4, -0.35, 0.40, 0.0), nullptr, 0, 1.0, entry_obs);
  ASSERT_EQ(executor.tick(input).stairs.request, StairProfile::Ascent);

  double now = 1.05;
  auto obs = emptyScanObservation(now, 2U);
  obs.clock_mode = nav_kernel::PlanClockMode::External;
  obs.body_velocity_valid = true;
  input = routeInput(pose(-0.4, -0.35, 0.40, 0.05), nullptr, 0, now, obs);
  input.stairProfile = {StairProfile::Ascent, true, false, "stairs-model", "", now};
  auto output = awaitScanOutput([&] { return executor.tick(input); });
  ASSERT_TRUE(output.path_found) << output.reason;
  ASSERT_TRUE(output.tracking.active) << output.reason;
  ASSERT_EQ(output.stairs.phase, StairPhase::Traversing);
  ASSERT_TRUE(output.stairs.bodyYaw.has_value());
  EXPECT_NEAR(*output.stairs.bodyYaw, 0.0, 1e-6);
  EXPECT_NEAR(output.tracking.headingErrorRad, -0.05, 1e-6);
  EXPECT_LT(output.cmd_vel.wz, 0.0);

  now += 0.10;
  obs = emptyScanObservation(now, 3U);
  obs.clock_mode = nav_kernel::PlanClockMode::External;
  obs.body_velocity_valid = true;
  input = routeInput(pose(-0.4, -0.35, 0.40, 0.05), nullptr, 0, now, obs);
  input.stairProfile = {StairProfile::Ascent, true, false, "stairs-model", "", now};
  output = executor.tick(input);
  ASSERT_TRUE(output.path_found) << output.reason;
  EXPECT_EQ(output.stairs.phase, StairPhase::Traversing);
  EXPECT_NEAR(output.tracking.headingErrorRad, -0.05, 1e-6);
  EXPECT_LT(output.cmd_vel.wz, 0.0);
  EXPECT_GT(output.cmd_vel.vx, 0.0);
}

TEST(Executor, NearFieldDynamicStopHoldsWithoutReplan) {
  // 1. Active dynamic predictions prevent static-blockage timeout escalation,
  //    and clearing predictions restarts the timeout cleanly from zero.
  {
    lingtu::nav::navigation::ExecutorConfig config;
    config.max_speed = 1.0;
    config.local_block_replan_timeout_s = 1.0;

    nav_kernel::LocalPlannerParams params;
    params.backend = nav_kernel::LocalPlannerBackend::Scan;
    params.checkObstacle = true;
    params.scan.voxelResolution = 0.10;
    auto executor = makeConfiguredExecutor(config, params);
    executor.setRoute(route({{0.0, 0.0, 0.4}, {4.0, 0.0, 0.4}}));

    lingtu::nav::tests::CollisionBitmap blocked({-3.0, -3.0, -0.5}, {5.0, 3.0, 1.5}, 0.10);
    for (double x = 1.4; x <= 2.01; x += 0.1) {
      for (double y = -2.9; y <= 2.91; y += 0.1) {
        for (double z = 0.0; z <= 1.01; z += 0.1) {
          blocked.occupy({x, y, z});
        }
      }
    }

    const nav_kernel::PredictedObstacle ped{
        {1.5, -1.0, 0.4}, {1.5, 1.0, 0.4}, 0.25, 0.0, 1.2};
    auto makeObs = [&](double t, bool with_prediction) {
      auto obs = emptyScanObservation(t, 7U);
      obs.clock_mode = nav_kernel::PlanClockMode::External;
      obs.collision = blocked.view(t, 7U);
      if (with_prediction) {
        obs.predictions = {&ped, 1U, t + 1.0, t, 1.0};
      }
      return obs;
    };

    lingtu::nav::navigation::ExecutionOutput out;
    for (int i = 0; i < 40; ++i) {
      const double t = 1.0 + 0.01 * i;
      out = executor.tick(routeInput(pose(0.0, 0.0, 0.4, 0.0), nullptr, 0, t,
                                     makeObs(t, true)));
      if (!out.path_found && out.reason != "local_plan_pending") break;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_FALSE(out.path_found) << out.reason;
    EXPECT_EQ(out.prediction_count, 1U);
    EXPECT_FALSE(out.planning_failed);

    for (const double held_t : {2.2, 3.0}) {
      out = executor.tick(routeInput(pose(0.0, 0.0, 0.4, 0.0), nullptr, 0, held_t,
                                     makeObs(held_t, true)));
      EXPECT_EQ(out.prediction_count, 1U);
      EXPECT_FALSE(out.planning_failed) << out.reason;
      EXPECT_DOUBLE_EQ(out.cmd_vel.vx, 0.0);
      EXPECT_DOUBLE_EQ(out.cmd_vel.vy, 0.0);
      EXPECT_DOUBLE_EQ(out.cmd_vel.wz, 0.0);
    }

    out = executor.tick(routeInput(pose(0.0, 0.0, 0.4, 0.0), nullptr, 0, 3.1,
                                   makeObs(3.1, false)));
    EXPECT_EQ(out.prediction_count, 0U);
    EXPECT_FALSE(out.planning_failed) << out.reason;

    out = executor.tick(routeInput(pose(0.0, 0.0, 0.4, 0.0), nullptr, 0, 3.5,
                                   makeObs(3.5, false)));
    EXPECT_FALSE(out.planning_failed) << out.reason;

    out = executor.tick(routeInput(pose(0.0, 0.0, 0.4, 0.0), nullptr, 0, 4.2,
                                   makeObs(4.2, false)));
    EXPECT_TRUE(out.planning_failed) << out.reason;
    EXPECT_EQ(out.reason, "local_blocked_replan");
  }

  // 2. Near-field stop holds locally past the static timeout without escalating,
  //    even after predictions disappear while the robot is still decelerating.
  {
    lingtu::nav::navigation::ExecutorConfig config;
    config.max_speed = 1.0;
    config.local_block_replan_timeout_s = 0.5;
    config.follower.spline.maxVx = 1.0;

    nav_kernel::LocalPlannerParams params;
    params.backend = nav_kernel::LocalPlannerBackend::Scan;
    params.checkObstacle = true;
    params.scan.voxelResolution = 0.10;
    params.scan.maxVelocity = 1.0;
    params.scan.maxAcceleration = 1.0;
    params.scan.cylinderOffset = 0.18;
    params.scan.cylinderRadius = 0.40;
    params.scan.replanDistance = 2.0;
    auto executor = makeConfiguredExecutor(config, params);
    executor.setRoute(route({{-3.0, 0.0, 0.5}, {4.0, 0.0, 0.5}}));

    auto body = pose(-3.0, 0.0, 0.5, 0.0);
    double now = 1.0;
    nav_kernel::Twist vel{};
    auto makeObs = [&](double stamp) {
      auto obs = emptyScanObservation(stamp, 1U);
      obs.clock_mode = nav_kernel::PlanClockMode::External;
      obs.body_velocity_valid = true;
      obs.body_linear_velocity = {vel.vx, vel.vy, 0.0};
      return obs;
    };
    auto out = awaitScanOutput([&] {
      return executor.tick(routeInput(body, nullptr, 0, now, makeObs(now)));
    });
    ASSERT_TRUE(out.tracking.active) << out.reason;
    for (int i = 0; i < 40 && vel.vx <= 0.5; ++i) {
      now += 0.05;
      body.position.x += vel.vx * 0.05;
      out = executor.tick(routeInput(body, nullptr, 0, now, makeObs(now)));
      ASSERT_TRUE(out.tracking.active) << out.reason;
      vel = out.cmd_vel;
    }
    ASSERT_GT(vel.vx, 0.5);

    const double crossing_x = body.position.x + 0.55 * vel.vx;
    const nav_kernel::PredictedObstacle crossing{
        {crossing_x, -0.95, 0.5}, {crossing_x, 0.85, 0.5}, 0.25, 0.1, 1.0};
    for (int i = 0; i < 200 && !out.near_field_stop; ++i) {
      auto obs = makeObs(now);
      obs.predictions = {&crossing, 1U, now + 1.0, now, 1.0};
      out = executor.tick(routeInput(body, nullptr, 0, now, obs));
      if (out.near_field_stop) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    ASSERT_TRUE(out.near_field_stop) << out.reason;

    vel = {0.3, 0.0, 0.0};
    for (const double dt : {0.1, 0.7}) {
      now += dt;
      out = executor.tick(routeInput(body, nullptr, 0, now, makeObs(now)));
      EXPECT_TRUE(out.near_field_stop) << out.reason;
      EXPECT_EQ(out.prediction_count, 0U);
      EXPECT_FALSE(out.planning_failed) << out.reason;
      EXPECT_EQ(out.reason, "local_near_field_stop");
      EXPECT_DOUBLE_EQ(out.cmd_vel.vx, 0.0);
      EXPECT_DOUBLE_EQ(out.cmd_vel.vy, 0.0);
      EXPECT_DOUBLE_EQ(out.cmd_vel.wz, 0.0);
    }
  }
}

TEST(Executor, StaticNearFieldStopEscalatesAfterTimeoutAtRest) {
  lingtu::nav::navigation::ExecutorConfig config;
  config.max_speed = 1.0;
  config.local_block_replan_timeout_s = 0.5;
  config.follower.spline.maxVx = 1.0;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.10;
  params.scan.maxVelocity = 1.0;
  params.scan.maxAcceleration = 1.0;
  params.scan.cylinderOffset = 0.18;
  params.scan.cylinderRadius = 0.40;
  params.scan.replanDistance = 2.0;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{-3.0, 0.0, 0.5}, {4.0, 0.0, 0.5}}));

  auto body = pose(-3.0, 0.0, 0.5, 0.0);
  double now = 1.0;
  nav_kernel::Twist vel{};
  lingtu::nav::tests::CollisionBitmap empty({-10.0, -10.0, -2.0}, {10.0, 10.0, 2.0}, 0.10);
  lingtu::nav::tests::CollisionBitmap wall({-10.0, -10.0, -2.0}, {10.0, 10.0, 2.0}, 0.10);
  auto makeObs = [&](double stamp, const lingtu::nav::tests::CollisionBitmap &bm,
                     std::uint64_t gen) {
    auto obs = emptyScanObservation(stamp, gen);
    obs.clock_mode = nav_kernel::PlanClockMode::External;
    obs.body_velocity_valid = true;
    obs.body_linear_velocity = {vel.vx, vel.vy, 0.0};
    obs.collision = bm.view(stamp, gen);
    return obs;
  };

  auto out = awaitScanOutput([&] {
    return executor.tick(routeInput(body, nullptr, 0, now, makeObs(now, empty, 1U)));
  });
  ASSERT_TRUE(out.tracking.active) << out.reason;
  for (int i = 0; i < 40 && vel.vx <= 0.5; ++i) {
    now += 0.05;
    body.position.x += vel.vx * 0.05;
    out = executor.tick(routeInput(body, nullptr, 0, now, makeObs(now, empty, 1U)));
    ASSERT_TRUE(out.tracking.active) << out.reason;
    vel = out.cmd_vel;
  }
  ASSERT_GT(vel.vx, 0.5);

  // Place a wide static wall directly ahead so collision check triggers static NearFieldStop.
  const double wall_x = body.position.x + 0.55;
  for (double x = wall_x; x <= wall_x + 0.50; x += 0.10) {
    for (double y = -3.0; y <= 3.01; y += 0.10) {
      for (double z = 0.0; z <= 1.01; z += 0.10) {
        wall.occupy({x, y, z});
      }
    }
  }
  for (int i = 0; i < 200 && !out.near_field_stop; ++i) {
    out = executor.tick(routeInput(body, nullptr, 0, now, makeObs(now, wall, 2U)));
    if (out.near_field_stop) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  ASSERT_TRUE(out.near_field_stop) << out.reason;

  // Robot comes to rest against the static wall with zero dynamic predictions.
  vel = {0.0, 0.0, 0.0};
  now += 0.05;
  out = executor.tick(routeInput(body, nullptr, 0, now, makeObs(now, wall, 2U)));
  EXPECT_EQ(out.prediction_count, 0U);
  EXPECT_FALSE(out.planning_failed) << "must wait for local_block_replan_timeout_s";

  now += 0.60;
  out = executor.tick(routeInput(body, nullptr, 0, now, makeObs(now, wall, 2U)));
  EXPECT_TRUE(out.planning_failed) << out.reason;
  EXPECT_TRUE(out.reason == "local_blocked_replan" || out.reason == "local_blocked_stuck")
      << out.reason;
}

TEST(Executor, FrozenAlignTurnBlockedEscalatesToRecovery) {
  namespace c = lingtu::nav::collision;
  auto body = std::make_shared<c::Body>();
  body->margin_m = 0.0;
  c::Part part;
  part.link = "base";
  part.half_size = {0.35, 0.15, 0.15};
  body->parts.push_back(part);

  lingtu::nav::navigation::ExecutorConfig config;
  config.body = body;
  config.max_speed = 0.8;
  config.local_block_replan_timeout_s = 0.5;
  config.recovery.check_step = 0.25;
  config.follower.spline.headingErrorThreshold = 0.8;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderOffset = 0.18;
  params.scan.cylinderRadius = 0.20;
  auto executor = makeConfiguredExecutor(config, params);
  // Route exits straight behind the robot (-X), forcing a 180 deg heading-align turn.
  executor.setRoute(route({{0.0, 0.0, 0.4}, {-3.0, 0.0, 0.4}}));

  // Narrow U-pocket walls left, right, and front block any in-place turn while
  // leaving the -X exit spline open.
  lingtu::nav::tests::CollisionBitmap pocket({-4.0, -2.0, -0.5}, {2.0, 2.0, 1.5}, 0.05);
  for (double x = -0.45; x <= 0.45; x += 0.05) {
    for (double z = 0.2; z <= 0.6; z += 0.05) {
      pocket.occupy({x, 0.19, z});
      pocket.occupy({x, -0.19, z});
    }
  }
  for (double y = -0.20; y <= 0.20; y += 0.05) {
    for (double z = 0.2; z <= 0.6; z += 0.05) {
      pocket.occupy({0.45, y, z});
    }
  }
  auto makeObs = [&](double t) {
    auto obs = emptyScanObservation(t, 9U);
    obs.clock_mode = nav_kernel::PlanClockMode::External;
    obs.body_velocity_valid = true;
    obs.collision = pocket.view(t, 9U);
    obs.collision.measuredOccupiedStorage = std::make_shared<const std::vector<std::uint8_t>>(
        obs.collision.inflatedBits, obs.collision.inflatedBits + obs.collision.inflatedBytes);
    return obs;
  };

  double t = 1.0;
  auto out = awaitScanOutput([&] {
    return executor.tick(routeInput(pose(0.0, 0.0, 0.4, 0.0), nullptr, 0, t, makeObs(t)));
  });
  EXPECT_EQ(out.reason, "local_turn_blocked");
  EXPECT_TRUE(out.near_field_stop);
  EXPECT_DOUBLE_EQ(out.cmd_vel.vx, 0.0);
  EXPECT_DOUBLE_EQ(out.cmd_vel.vy, 0.0);
  EXPECT_DOUBLE_EQ(out.cmd_vel.wz, 0.0);
  EXPECT_FALSE(out.planning_failed);

  // After local_block_replan_timeout_s at rest, escalate to unlocated recovery.
  t += 0.60;
  out = executor.tick(routeInput(pose(0.0, 0.0, 0.4, 0.0), nullptr, 0, t, makeObs(t)));
  EXPECT_TRUE(out.planning_failed) << out.reason;
  EXPECT_EQ(out.reason, "local_blocked_stuck");
  EXPECT_FALSE(out.blocked_point.has_value());
}

TEST(Executor, TwinCylinderTightPocketBlocksBeforeTurnAndBacksOut) {
  // Matches real MuJoCo R1 geometry: 0.90 m pocket with 0.32 m radius / 0.23 m offset
  // twin cylinders where a 0.25 rad turn fits inside the 0.15 m inflated half-width
  // but a 90 deg turn cannot.
  lingtu::nav::navigation::ExecutorConfig config;
  config.max_speed = 1.0;
  config.local_block_replan_timeout_s = 0.5;
  config.recovery.check_step = 0.25;
  config.recovery.translation_speed = 0.25;
  config.recovery.min_translation_speed = 0.18;
  config.recovery.escape_distance_m = 0.35;
  config.follower.spline.headingErrorThreshold = 0.8;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderOffset = 0.23;
  params.scan.cylinderRadius = 0.32;
  auto executor = makeConfiguredExecutor(config, params);
  // Facing +Y inside pocket; route exits straight south (-Y).
  executor.setRoute(route({{10.0, 10.0, 0.44}, {10.0, 7.0, 0.44}}));

  // Inflated pocket walls at x <= 9.85, x >= 10.15 for y in [9.20, 11.05], front at y >= 10.30.
  lingtu::nav::tests::CollisionBitmap pocket({7.0, 6.0, -0.2}, {13.0, 12.0, 1.2}, 0.05);
  for (double y = 9.20; y <= 11.05; y += 0.05) {
    for (double z = 0.20; z <= 0.80; z += 0.05) {
      for (double x = 9.20; x <= 9.84; x += 0.05) pocket.occupy({x, y, z});
      for (double x = 10.16; x <= 10.80; x += 0.05) pocket.occupy({x, y, z});
    }
  }
  for (double x = 9.20; x <= 10.80; x += 0.05) {
    for (double z = 0.20; z <= 0.80; z += 0.05) {
      for (double y = 10.31; y <= 11.05; y += 0.05) pocket.occupy({x, y, z});
    }
  }
  auto makeObs = [&](double t) {
    auto obs = emptyScanObservation(t, 11U);
    obs.clock_mode = nav_kernel::PlanClockMode::External;
    obs.body_velocity_valid = true;
    obs.collision = pocket.view(t, 11U);
    return obs;
  };

  constexpr double kHalfPi = 1.5707963267948966;
  double t = 1.0;
  auto out = awaitScanOutput([&] {
    return executor.tick(routeInput(pose(10.0, 10.0, 0.44, kHalfPi), nullptr, 0, t, makeObs(t)));
  });
  EXPECT_EQ(out.reason, "local_turn_blocked");
  EXPECT_DOUBLE_EQ(out.cmd_vel.wz, 0.0);

  t += 0.60;
  out = executor.tick(routeInput(pose(10.0, 10.0, 0.44, kHalfPi), nullptr, 0, t, makeObs(t)));
  EXPECT_TRUE(out.planning_failed) << out.reason;
  EXPECT_EQ(out.reason, "local_blocked_stuck");

  // Recovery must back all the way past the pocket mouth (y <= 9.0) before rotating.
  auto robot = pose(10.0, 10.0, 0.44, kHalfPi);
  bool saw_escape = false;
  bool saw_rotate = false;
  bool completed = false;
  for (int i = 0; i < 200; ++i) {
    t += 0.05;
    lingtu::nav::navigation::ExecutionInput in;
    in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
    in.mapBody = robot;
    in.timestampS = t;
    in.observation = makeObs(t);
    const auto rec = executor.tick(in);
    if (rec.recovery == lingtu::nav::navigation::RecoveryStatus::Done) {
      completed = true;
      break;
    }
    ASSERT_EQ(rec.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << rec.reason;
    if (rec.recovery_phase == lingtu::nav::navigation::RecoveryPhase::EscapeTranslate) {
      saw_escape = true;
      EXPECT_LT(rec.cmd_vel.vx, -0.15);
      EXPECT_DOUBLE_EQ(rec.cmd_vel.wz, 0.0);
    } else if (rec.recovery_phase == lingtu::nav::navigation::RecoveryPhase::Rotate) {
      saw_rotate = true;
      EXPECT_LE(robot.position.y, 9.05) << "must exit pocket mouth before turning";
    }
    const double c = std::cos(robot.yaw);
    const double s = std::sin(robot.yaw);
    robot.position.x += (c * rec.cmd_vel.vx - s * rec.cmd_vel.vy) * 0.05;
    robot.position.y += (s * rec.cmd_vel.vx + c * rec.cmd_vel.vy) * 0.05;
    robot.yaw += rec.cmd_vel.wz * 0.05;
  }
  EXPECT_TRUE(saw_escape);
  EXPECT_TRUE(saw_rotate);
  EXPECT_TRUE(completed);
  EXPECT_LE(robot.position.y, 9.05);
}

TEST(Executor, RecoveryForwardWallTriggersBackupOnFirstAttempt) {
  lingtu::nav::navigation::ExecutorConfig config;
  config.recovery.translation_speed = 0.25;
  config.recovery.escape_distance_m = 0.35;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderOffset = 0.23;
  params.scan.cylinderRadius = 0.32;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{6.0, 9.43, 0.44}, {6.0, 14.0, 0.44}}));

  // Surprise wall ahead at inflated y >= 10.10 inside a 1.16 m corridor (inflated
  // side clearance x in [5.72, 6.28], wide enough to rotate, blocked ahead).
  lingtu::nav::tests::CollisionBitmap corridor({4.0, 6.0, -0.2}, {8.0, 12.0, 1.2}, 0.05);
  for (double y = 7.0; y <= 11.5; y += 0.05) {
    for (double z = 0.20; z <= 0.80; z += 0.05) {
      for (double x = 5.0; x <= 5.71; x += 0.05) corridor.occupy({x, y, z});
      for (double x = 6.29; x <= 7.0; x += 0.05) corridor.occupy({x, y, z});
    }
  }
  for (double x = 5.0; x <= 7.0; x += 0.05) {
    for (double z = 0.20; z <= 0.80; z += 0.05) {
      for (double y = 10.10; y <= 10.70; y += 0.05) corridor.occupy({x, y, z});
    }
  }
  auto obs = emptyScanObservation(1.0, 12U);
  obs.clock_mode = nav_kernel::PlanClockMode::External;
  obs.collision = corridor.view(1.0, 12U);

  lingtu::nav::navigation::ExecutionInput in;
  in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
  in.mapBody = pose(6.0, 9.43, 0.44, 1.5707963267948966);
  in.timestampS = 1.0;
  in.observation = obs;
  const auto out = executor.tick(in);
  EXPECT_EQ(out.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << out.reason;
  EXPECT_EQ(out.recovery_phase, lingtu::nav::navigation::RecoveryPhase::EscapeTranslate);
  EXPECT_TRUE(out.recovery_escaping);
  EXPECT_LT(out.cmd_vel.vx, -0.15);
  EXPECT_DOUBLE_EQ(out.cmd_vel.wz, 0.0);
}

TEST(Executor, RecoveryRetryPrefersOpenCorridorBackupOverSidewaysWall) {
  lingtu::nav::navigation::ExecutorConfig config;
  config.recovery.translation_speed = 0.25;
  config.recovery.min_translation_speed = 0.18;
  config.recovery.escape_distance_m = 0.35;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderOffset = 0.23;
  params.scan.cylinderRadius = 0.32;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{6.0, 9.40, 0.44}, {6.0, 14.0, 0.44}}));

  // Corridor with 0.38 m inflated half-width to the left (passes 0.35 m lateral
  // probe) and >2 m open straight back (-Y), matching R2 near the corridor mouth.
  lingtu::nav::tests::CollisionBitmap corridor({4.0, 6.0, -0.2}, {8.0, 12.0, 1.2}, 0.05);
  for (double y = 7.0; y <= 11.5; y += 0.05) {
    for (double z = 0.20; z <= 0.80; z += 0.05) {
      for (double x = 5.0; x <= 5.60; x += 0.05) corridor.occupy({x, y, z});
      for (double x = 6.40; x <= 7.0; x += 0.05) corridor.occupy({x, y, z});
    }
  }
  for (double x = 5.0; x <= 7.0; x += 0.05) {
    for (double z = 0.20; z <= 0.80; z += 0.05) {
      for (double y = 10.05; y <= 10.60; y += 0.05) corridor.occupy({x, y, z});
    }
  }

  // Trigger 3 consecutive stalled attempts so escape_shift_ reaches 3 (+90 deg):
  // attempts 1-2 may use diagonal-back (150/-150 deg) which clears 0.70 m here,
  // but attempt #4 (shift=3) must skip +90/-90 deg lateral walls and wrap back
  // to straight 180 deg backup along the open corridor.
  constexpr double kHalfPi = 1.5707963267948966;
  double t = 1.0;
  for (int attempt = 0; attempt < 3; ++attempt) {
    auto obs = emptyScanObservation(t, static_cast<std::uint64_t>(20 + attempt));
    obs.clock_mode = nav_kernel::PlanClockMode::External;
    obs.collision = corridor.view(t, static_cast<std::uint64_t>(20 + attempt));
    lingtu::nav::navigation::ExecutionInput in;
    in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
    in.mapBody = pose(6.0, 9.40, 0.44, kHalfPi);
    in.timestampS = t;
    in.observation = obs;
    const auto first = executor.tick(in);
    ASSERT_EQ(first.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << first.reason;
    EXPECT_EQ(first.recovery_phase, lingtu::nav::navigation::RecoveryPhase::EscapeTranslate);
    EXPECT_LT(first.cmd_vel.vx, -0.20) << "attempt=" << attempt << " must back out along corridor";
    if (attempt == 0) {
      EXPECT_NEAR(first.cmd_vel.vy, 0.0, 0.05);
    }
    // Expire attempt without moving to increment escape_shift_.
    t += config.recovery.timeout_s + 0.1;
    in.timestampS = t;
    in.observation = emptyScanObservation(t, static_cast<std::uint64_t>(20 + attempt));
    in.observation.clock_mode = nav_kernel::PlanClockMode::External;
    in.observation.collision = corridor.view(t, static_cast<std::uint64_t>(20 + attempt));
    const auto ended = executor.tick(in);
    EXPECT_EQ(ended.recovery, lingtu::nav::navigation::RecoveryStatus::Timeout);
    t += 0.2;
  }

  // Verify attempt #4 (escape_shift_ == 3) skips +90/-90 deg and chooses 180 deg backup.
  auto obs = emptyScanObservation(t, 25U);
  obs.clock_mode = nav_kernel::PlanClockMode::External;
  obs.collision = corridor.view(t, 25U);
  lingtu::nav::navigation::ExecutionInput retry_in;
  retry_in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
  retry_in.mapBody = pose(6.0, 9.40, 0.44, kHalfPi);
  retry_in.timestampS = t;
  retry_in.observation = obs;
  const auto retry = executor.tick(retry_in);
  EXPECT_EQ(retry.recovery, lingtu::nav::navigation::RecoveryStatus::Running);
  EXPECT_EQ(retry.recovery_phase, lingtu::nav::navigation::RecoveryPhase::EscapeTranslate);
  EXPECT_LT(retry.cmd_vel.vx, -0.20);
  EXPECT_NEAR(retry.cmd_vel.vy, 0.0, 0.05);

  // Completing a full backup (>= 0.35 m) resets escape_shift_ to 0 so the next
  // recovery in open space also starts with 180 deg straight backup.
  auto robot = pose(6.0, 9.40, 0.44, kHalfPi);
  bool finished = false;
  for (int i = 0; i < 80; ++i) {
    t += 0.05;
    robot.position.y -= 0.25 * 0.05;
    retry_in.mapBody = robot;
    retry_in.timestampS = t;
    retry_in.observation = emptyScanObservation(t, 26U);
    retry_in.observation.clock_mode = nav_kernel::PlanClockMode::External;
    retry_in.observation.collision = corridor.view(t, 26U);
    const auto step_out = executor.tick(retry_in);
    if (step_out.recovery == lingtu::nav::navigation::RecoveryStatus::Done) {
      finished = true;
      break;
    }
    if (step_out.recovery_phase == lingtu::nav::navigation::RecoveryPhase::Rotate) {
      robot.yaw += step_out.cmd_vel.wz * 0.05;
    }
  }
  ASSERT_TRUE(finished);
  lingtu::nav::tests::CollisionBitmap open({4.0, 6.0, -0.2}, {8.0, 12.0, 1.2}, 0.05);
  t += 0.2;
  retry_in.mapBody = pose(6.0, 9.00, 0.44, kHalfPi);
  retry_in.timestampS = t;
  retry_in.observation = emptyScanObservation(t, 27U);
  retry_in.observation.clock_mode = nav_kernel::PlanClockMode::External;
  retry_in.observation.collision = open.view(t, 27U);
  const auto post_good = executor.tick(retry_in);
  EXPECT_EQ(post_good.recovery, lingtu::nav::navigation::RecoveryStatus::Running);
  EXPECT_EQ(post_good.recovery_phase, lingtu::nav::navigation::RecoveryPhase::EscapeTranslate);
  EXPECT_LT(post_good.cmd_vel.vx, -0.20);
  EXPECT_NEAR(post_good.cmd_vel.vy, 0.0, 0.05);
}

TEST(Executor, RecoveryEscapeCompletesInitialDistanceBeforeEarlyTurnExit) {
  lingtu::nav::navigation::ExecutorConfig config;
  config.recovery.translation_speed = 0.25;
  config.recovery.min_translation_speed = 0.18;
  config.recovery.escape_distance_m = 0.35;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderOffset = 0.23;
  params.scan.cylinderRadius = 0.32;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{10.0, 9.95, 0.44}, {10.0, 14.0, 0.44}}));

  // Short side walls end at y = 9.75 so turnClear opens after only ~0.20 m of
  // backup; EscapeTranslate must still complete the full 0.35 m initial leg
  // (y <= 9.60) before switching to Rotate (R3 rear-wheel partition clearance).
  lingtu::nav::tests::CollisionBitmap lane({8.0, 7.0, -0.2}, {12.0, 12.0, 1.2}, 0.05);
  for (double y = 9.75; y <= 10.80; y += 0.05) {
    for (double z = 0.20; z <= 0.80; z += 0.05) {
      for (double x = 9.20; x <= 9.84; x += 0.05) lane.occupy({x, y, z});
      for (double x = 10.16; x <= 10.80; x += 0.05) lane.occupy({x, y, z});
    }
  }
  for (double x = 9.20; x <= 10.80; x += 0.05) {
    for (double z = 0.20; z <= 0.80; z += 0.05) {
      for (double y = 10.40; y <= 10.90; y += 0.05) lane.occupy({x, y, z});
    }
  }

  constexpr double kHalfPi = 1.5707963267948966;
  auto robot = pose(10.0, 9.95, 0.44, kHalfPi);
  double t = 1.0;
  double first_rotate_y = 99.0;
  for (int i = 0; i < 120; ++i) {
    auto obs = emptyScanObservation(t, 30U);
    obs.clock_mode = nav_kernel::PlanClockMode::External;
    obs.collision = lane.view(t, 30U);
    lingtu::nav::navigation::ExecutionInput in;
    in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
    in.mapBody = robot;
    in.timestampS = t;
    in.observation = obs;
    const auto out = executor.tick(in);
    if (out.recovery == lingtu::nav::navigation::RecoveryStatus::Done) {
      break;
    }
    ASSERT_EQ(out.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << out.reason;
    if (out.recovery_phase == lingtu::nav::navigation::RecoveryPhase::Rotate) {
      first_rotate_y = robot.position.y;
      break;
    }
    const double c = std::cos(robot.yaw);
    const double s = std::sin(robot.yaw);
    robot.position.x += (c * out.cmd_vel.vx - s * out.cmd_vel.vy) * 0.05;
    robot.position.y += (s * out.cmd_vel.vx + c * out.cmd_vel.vy) * 0.05;
    t += 0.05;
  }
  EXPECT_LE(first_rotate_y, 9.95 - 0.35 + 1e-6)
      << "must complete full escape_distance_m (0.35 m) before transitioning to Rotate";
}

TEST(Executor, RecoveryDeepDeadEndCorridorBacksOutWithoutWedging) {
  lingtu::nav::navigation::ExecutorConfig config;
  config.recovery.translation_speed = 0.45;
  config.recovery.min_translation_speed = 0.18;
  config.recovery.escape_distance_m = 0.35;
  config.recovery.timeout_s = 10.0;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderOffset = 0.23;
  params.scan.cylinderRadius = 0.32;

  constexpr double kHalfPi = 1.5707963267948966;

  // 1. Deep 2.2 m corridor (y in [7.50, 11.20], inflated half-width 0.20 m so
  //    0.25 rad fits but 90 deg turn is blocked): must back straight all the
  //    way past y = 7.50 without rotating diagonally mid-corridor.
  {
    auto executor = makeConfiguredExecutor(config, params);
    executor.setRoute(route({{6.0, 9.70, 0.44}, {6.0, 14.0, 0.44}}));
    lingtu::nav::tests::CollisionBitmap lane({4.0, 5.0, -0.2}, {8.0, 12.0, 1.2}, 0.05);
    for (double y = 7.50; y <= 11.20; y += 0.05) {
      for (double z = 0.20; z <= 0.80; z += 0.05) {
        for (double x = 5.0; x <= 5.80; x += 0.05) lane.occupy({x, y, z});
        for (double x = 6.20; x <= 7.0; x += 0.05) lane.occupy({x, y, z});
      }
    }
    for (double x = 5.0; x <= 7.0; x += 0.05) {
      for (double z = 0.20; z <= 0.80; z += 0.05) {
        for (double y = 10.25; y <= 11.0; y += 0.05) lane.occupy({x, y, z});
      }
    }

    auto robot = pose(6.0, 9.70, 0.44, kHalfPi);
    double t = 1.0;
    double first_rotate_y = 99.0;
    bool completed = false;
    for (int i = 0; i < 200; ++i) {
      auto obs = emptyScanObservation(t, 40U);
      obs.clock_mode = nav_kernel::PlanClockMode::External;
      obs.collision = lane.view(t, 40U);
      lingtu::nav::navigation::ExecutionInput in;
      in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
      in.mapBody = robot;
      in.timestampS = t;
      in.observation = obs;
      const auto out = executor.tick(in);
      if (out.recovery == lingtu::nav::navigation::RecoveryStatus::Done) {
        completed = true;
        break;
      }
      ASSERT_EQ(out.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << out.reason;
      if (out.recovery_phase == lingtu::nav::navigation::RecoveryPhase::Rotate) {
        if (first_rotate_y > 50.0) first_rotate_y = robot.position.y;
      } else {
        EXPECT_DOUBLE_EQ(out.cmd_vel.wz, 0.0);
      }
      const double c = std::cos(robot.yaw);
      const double s = std::sin(robot.yaw);
      robot.position.x += (c * out.cmd_vel.vx - s * out.cmd_vel.vy) * 0.05;
      robot.position.y += (s * out.cmd_vel.vx + c * out.cmd_vel.vy) * 0.05;
      robot.yaw += out.cmd_vel.wz * 0.05;
      t += 0.05;
    }
    EXPECT_TRUE(completed);
    EXPECT_LE(first_rotate_y, 7.45) << "must clear corridor mouth (y=7.50) before rotating";
  }

  // 2. Corridor deeper than the 3.0 m single-attempt cap: when the cap is hit
  //    with 90 deg turn still blocked, finish straight (escape_recovery_done)
  //    instead of entering Rotate and wedging diagonally across the corridor.
  {
    auto executor = makeConfiguredExecutor(config, params);
    executor.setRoute(route({{6.0, 9.70, 0.44}, {6.0, 14.0, 0.44}}));
    lingtu::nav::tests::CollisionBitmap endless({4.0, 5.0, -0.2}, {8.0, 12.0, 1.2}, 0.05);
    for (double y = 5.50; y <= 11.20; y += 0.05) {
      for (double z = 0.20; z <= 0.80; z += 0.05) {
        for (double x = 5.0; x <= 5.80; x += 0.05) endless.occupy({x, y, z});
        for (double x = 6.20; x <= 7.0; x += 0.05) endless.occupy({x, y, z});
      }
    }
    for (double x = 5.0; x <= 7.0; x += 0.05) {
      for (double z = 0.20; z <= 0.80; z += 0.05) {
        for (double y = 10.25; y <= 11.0; y += 0.05) endless.occupy({x, y, z});
      }
    }

    auto robot = pose(6.0, 9.70, 0.44, kHalfPi);
    double t = 1.0;
    bool saw_rotate = false;
    std::string done_reason;
    for (int i = 0; i < 200; ++i) {
      auto obs = emptyScanObservation(t, 41U);
      obs.clock_mode = nav_kernel::PlanClockMode::External;
      obs.collision = endless.view(t, 41U);
      lingtu::nav::navigation::ExecutionInput in;
      in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
      in.mapBody = robot;
      in.timestampS = t;
      in.observation = obs;
      const auto out = executor.tick(in);
      if (out.recovery == lingtu::nav::navigation::RecoveryStatus::Done) {
        done_reason = out.reason;
        break;
      }
      ASSERT_EQ(out.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << out.reason;
      if (out.recovery_phase == lingtu::nav::navigation::RecoveryPhase::Rotate) {
        saw_rotate = true;
      }
      EXPECT_DOUBLE_EQ(out.cmd_vel.wz, 0.0);
      const double c = std::cos(robot.yaw);
      const double s = std::sin(robot.yaw);
      robot.position.x += (c * out.cmd_vel.vx - s * out.cmd_vel.vy) * 0.05;
      robot.position.y += (s * out.cmd_vel.vx + c * out.cmd_vel.vy) * 0.05;
      t += 0.05;
    }
    EXPECT_FALSE(saw_rotate) << "must not wedge diagonally when 90 deg turn is still blocked";
    EXPECT_EQ(done_reason, "escape_recovery_done");
    EXPECT_LE(robot.position.y, 9.70 - 2.95);
  }
}

TEST(Executor, RecoveryRotateDoesNotEarlyExitFacingCliff) {
  lingtu::nav::navigation::ExecutorConfig config;
  config.recovery.rotate_speed = 0.6;
  config.recovery.min_rotate_speed = 0.35;
  config.recovery.translation_speed = 0.35;
  config.recovery.escape_distance_m = 0.35;
  config.recovery.early_exit_angle_rad = 0.60;
  config.recovery.timeout_s = 12.0;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderOffset = 0.23;
  params.scan.cylinderRadius = 0.32;
  auto executor = makeConfiguredExecutor(config, params);
  executor.setRoute(route({{10.0, 9.50, 0.44}, {10.0, 14.0, 0.44}}));

  // Front barricade at y >= 10.10 (triggers Phase A -Y backup) and West cliff
  // barrier across x <= 9.45 (blocks forwardClear(0.60) while facing West).
  lingtu::nav::tests::CollisionBitmap deck({8.0, 6.0, -0.2}, {13.0, 12.0, 1.2}, 0.05);
  for (double x = 8.5; x <= 12.0; x += 0.05) {
    for (double z = 0.20; z <= 0.80; z += 0.05) {
      for (double y = 10.10; y <= 10.60; y += 0.05) deck.occupy({x, y, z});
    }
  }
  for (double y = 6.5; y <= 11.5; y += 0.05) {
    for (double z = 0.20; z <= 0.80; z += 0.05) {
      for (double x = 8.5; x <= 9.45; x += 0.05) deck.occupy({x, y, z});
    }
  }

  constexpr double kHalfPi = 1.5707963267948966;
  auto robot = pose(10.0, 9.50, 0.44, kHalfPi);
  double t = 1.0;
  bool completed = false;
  for (int i = 0; i < 200; ++i) {
    auto obs = emptyScanObservation(t, 50U);
    obs.clock_mode = nav_kernel::PlanClockMode::External;
    obs.collision = deck.view(t, 50U);
    lingtu::nav::navigation::ExecutionInput in;
    in.mode = lingtu::nav::navigation::ExecutionMode::Recovery;
    in.mapBody = robot;
    in.timestampS = t;
    in.observation = obs;
    const auto out = executor.tick(in);
    if (out.recovery == lingtu::nav::navigation::RecoveryStatus::Done) {
      completed = true;
      break;
    }
    ASSERT_EQ(out.recovery, lingtu::nav::navigation::RecoveryStatus::Running) << out.reason;
    const double c = std::cos(robot.yaw);
    const double s = std::sin(robot.yaw);
    robot.position.x += (c * out.cmd_vel.vx - s * out.cmd_vel.vy) * 0.05;
    robot.position.y += (s * out.cmd_vel.vx + c * out.cmd_vel.vy) * 0.05;
    robot.yaw = std::atan2(std::sin(robot.yaw + out.cmd_vel.wz * 0.05),
                           std::cos(robot.yaw + out.cmd_vel.wz * 0.05));
    t += 0.05;
  }
  ASSERT_TRUE(completed);
  // Must not exit while still facing West into the cliff (cos(yaw) < -0.5);
  // final heading must have 0.60 m clear ahead (facing South/East open deck).
  nav_kernel::LocalPlanner probe(params);
  nav_kernel::LocalPlanRequest req;
  req.robot.pose = robot;
  req.environment.collision = deck.view(t, 50U);
  const nav_kernel::Vec3 ahead{
      robot.position.x + 0.60 * std::cos(robot.yaw),
      robot.position.y + 0.60 * std::sin(robot.yaw),
      robot.position.z,
  };
  EXPECT_TRUE(probe.escapeClear(req, ahead))
      << "final yaw=" << robot.yaw << " must face open deck, not West cliff";
}

TEST(Executor, FrozenAlignTurnFlipsToClearOppositeArcNearSingleWall) {
  lingtu::nav::navigation::ExecutorConfig config;
  config.max_speed = 0.8;
  config.local_block_replan_timeout_s = 0.5;
  config.recovery.check_step = 0.25;
  config.follower.spline.headingErrorThreshold = 0.8;
  config.follower.spline.maxYawRateRadS = 0.8;

  nav_kernel::LocalPlannerParams params;
  params.backend = nav_kernel::LocalPlannerBackend::Scan;
  params.checkObstacle = true;
  params.scan.voxelResolution = 0.05;
  params.scan.cylinderOffset = 0.23;
  params.scan.cylinderRadius = 0.32;
  auto executor = makeConfiguredExecutor(config, params);
  // Route heads straight East (+X, yaw=0.0) while robot starts facing ~West (+2.92 rad).
  executor.setRoute(route({{10.5, 8.85, 0.44}, {13.5, 8.85, 0.44}}));

  // Single obstacle strictly in the CW-only NW arc (x in [9.80, 10.29],
  // y in [8.96, 8.99]): front cylinder hits it when turning CW (+2.92 -> +2.68),
  // while the CCW arc (+2.92 -> +/-pi -> -0.80) keeps both front and rear
  // cylinders clear until SplineFollower unfreezes heading East.
  lingtu::nav::tests::CollisionBitmap deck({8.0, 5.0, -0.2}, {15.0, 12.0, 1.2}, 0.05);
  for (double x = 9.80; x <= 10.29; x += 0.05) {
    for (double z = 0.20; z <= 0.80; z += 0.05) {
      deck.occupy({x, 8.97, z});
    }
  }
  auto makeObs = [&](double t) {
    auto obs = emptyScanObservation(t, 51U);
    obs.clock_mode = nav_kernel::PlanClockMode::External;
    obs.body_velocity_valid = true;
    obs.collision = deck.view(t, 51U);
    return obs;
  };

  auto robot = pose(10.5, 8.85, 0.44, 2.92);
  double t = 1.0;
  auto out = awaitScanOutput([&] {
    return executor.tick(routeInput(robot, nullptr, 0, t, makeObs(t)));
  });
  EXPECT_EQ(out.reason, "spline_execution_frozen");
  EXPECT_FALSE(out.near_field_stop);
  EXPECT_GT(out.cmd_vel.wz, 0.1) << "must flip to open CCW arc through South instead of blocking";

  // Simulate turning across +/-pi through South until follower unfreezes heading East.
  bool unfroze = false;
  for (int i = 0; i < 120; ++i) {
    robot.yaw = std::atan2(std::sin(robot.yaw + out.cmd_vel.wz * 0.05),
                           std::cos(robot.yaw + out.cmd_vel.wz * 0.05));
    t += 0.05;
    out = executor.tick(routeInput(robot, nullptr, 0, t, makeObs(t)));
    EXPECT_NE(out.reason, "local_turn_blocked");
    if (out.reason == "spline_control_ready" && out.cmd_vel.vx > 0.05) {
      unfroze = true;
      break;
    }
    EXPECT_GT(out.cmd_vel.wz, 0.0) << "must keep monotonic CCW turn without chatter at i=" << i;
  }
  EXPECT_TRUE(unfroze) << "robot must align via open South arc and resume East motion";
}
