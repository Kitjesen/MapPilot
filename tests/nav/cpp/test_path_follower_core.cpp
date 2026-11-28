#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>
#include <vector>

#include "planning/local/planner.hpp"
#include "planning/local/scan/upstream/bspline_opt/uniform_bspline.h"
#include "tracking/follower.hpp"
#include "trajectory/spline.hpp"

using namespace nav_kernel;

namespace {

FollowerOutput followSpline(Follower &follower, const SplineTarget &spline,
                            const FollowerParams &params, double time,
                            Vec3 vehicle = {}, double yaw = 0.0,
                            double requested_speed = 1.0) {
  FollowerState state;
  state.vehicleRelative = vehicle;
  state.vehicleYawRelative = yaw;
  state.requestedSpeed = requested_speed;
  state.currentTime = time;
  state.params = params;
  return follower.follow(LocalPlan::spline(spline), state);
}

SplineTarget scanSpline(std::vector<Vec3> controls, int degree, double interval,
                        std::int64_t trajectory_id = 1) {
  Eigen::MatrixXd matrix(3, static_cast<Eigen::Index>(controls.size()));
  for (std::size_t index = 0; index < controls.size(); ++index) {
    matrix(0, static_cast<Eigen::Index>(index)) = controls[index].x;
    matrix(1, static_cast<Eigen::Index>(index)) = controls[index].y;
    matrix(2, static_cast<Eigen::Index>(index)) = controls[index].z;
  }
  const local::scan::upstream::UniformBspline spline(matrix, degree, interval);
  const Eigen::VectorXd knots = spline.getKnot();
  SplineTarget target;
  target.controls = std::move(controls);
  target.order = degree;
  target.startTimeS = -1.0;
  target.knots.assign(knots.data(), knots.data() + knots.size());
  target.trajectoryId = trajectory_id;
  return target;
}

}  // namespace

TEST(FollowerSpline, TangentModeSharesTheCollisionQuietSpeedHeadingFallback) {
  for(const double speed:{.02,.04}) {
    auto params=FollowerParams{};
    params.spline.timeForward=0;
    const auto spline=scanSpline({{0,0,0},{speed,0,0},{2*speed,0,0}},1,1);
    Follower follower;
    const auto output=followSpline(follower,spline,params,1,{},1.0);
    EXPECT_NEAR(output.tracking.headingErrorRad,speed<=.03 ? 0. : -1.,1e-12);
    EXPECT_EQ(output.executionFrozen,speed>.03);
  }
  Follower follower;
  const auto spline=scanSpline({{0,0,0},{.02,0,0},{.04,0,0}},1,1);
  const auto output=followSpline(follower,spline,FollowerParams{},1,{},1.0);
  EXPECT_NEAR(output.tracking.headingErrorRad,-1.,1e-12);
  EXPECT_TRUE(output.executionFrozen);
}

TEST(FollowerSpline, TangentModeTracksSplineCurvatureWithoutWaitingForYawError) {
  const std::vector<Vec3> controls={{0,0,0},{1,0,0},{1,1,0},{0,1,0}};
  const auto spline=scanSpline(controls,2,2);
  Eigen::MatrixXd points(3,4);points<<0,1,1,0,0,0,1,1,0,0,0,0;
  const local::scan::upstream::UniformBspline curve(points,2,2);
  const auto position=curve.evaluateDeBoorT(0);
  const auto velocity=curve.getDerivative().evaluateDeBoorT(0);
  const auto acceleration=curve.getDerivative().getDerivative().evaluateDeBoorT(0);
  const double yaw=std::atan2(velocity.y(),velocity.x());
  const double curvatureRate=(velocity.x()*acceleration.y()-velocity.y()*acceleration.x())/
      velocity.head<2>().squaredNorm();
  auto params=FollowerParams{};params.spline.timeForward=0;
  params.maxYawAccelRadS2 = 0.0;
  Follower follower;
  const auto output=followSpline(follower,spline,params,1,{position.x(),position.y(),position.z()},yaw);
  EXPECT_NEAR(output.tracking.headingErrorRad,0,1e-12);
  EXPECT_NEAR(output.cmd.wz,curvatureRate,1e-12);
  EXPECT_FALSE(output.executionFrozen);
  Follower fixed;
  FollowerState state;state.vehicleRelative={position.x(),position.y(),position.z()};
  state.vehicleYawRelative=yaw;state.currentTime=1;state.params=params;state.desiredHeading=yaw;
  EXPECT_DOUBLE_EQ(fixed.follow(LocalPlan::spline(spline),state).cmd.wz,0);
  Follower aligning;
  const auto held=followSpline(aligning,spline,params,1,
      {position.x(),position.y(),position.z()},yaw+1);
  EXPECT_TRUE(held.executionFrozen);
  const auto released=followSpline(aligning,spline,params,1.02,
      {position.x(),position.y(),position.z()},yaw+.4);
  EXPECT_FALSE(released.executionFrozen);
  EXPECT_NEAR(released.cmd.wz,curvatureRate-params.spline.yawGain*.4,1e-12);
}

TEST(FollowerSpline, RepeatedPhysicalTimeDoesNotRunAhead) {
  Follower follower;
  FollowerParams params;
  params.maxAccel = 1000.0;  // Isolate the trajectory clock from command ramping.
  const auto trajectory = scanSpline({{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, 1, 10.0);
  (void)followSpline(follower, trajectory, params, 0.0);
  const auto moving = followSpline(follower, trajectory, params, 0.05);
  for (int tick = 0; tick < 100; ++tick) {
    const auto paused = followSpline(follower, trajectory, params, 0.05);
    EXPECT_DOUBLE_EQ(paused.cmd.vx, moving.cmd.vx);
    EXPECT_DOUBLE_EQ(paused.cmd.vy, moving.cmd.vy);
    EXPECT_DOUBLE_EQ(paused.cmd.wz, moving.cmd.wz);
  }
  const auto resumed = followSpline(follower, trajectory, params, 0.10);
  EXPECT_GT(resumed.cmd.vx, moving.cmd.vx);
  EXPECT_NEAR(resumed.cmd.vx - moving.cmd.vx, 0.05 * 0.1 * params.spline.positionGain, 1e-9);
}

TEST(FollowerSpline, DefaultsUseSharedBodyAxisAndYawLimits) {
  const SplineFollowerParams params;

  EXPECT_DOUBLE_EQ(params.timeForward, 0.8);
  EXPECT_DOUBLE_EQ(params.headingErrorThreshold, 0.8);
  EXPECT_DOUBLE_EQ(params.positionGain, 0.8);
  EXPECT_DOUBLE_EQ(params.yawGain, 1.5);
  EXPECT_DOUBLE_EQ(params.maxVx, 1.0);
  EXPECT_DOUBLE_EQ(params.maxVy, 1.0);
  EXPECT_DOUBLE_EQ(params.maxYawRateRadS, 0.8);
  EXPECT_DOUBLE_EQ(params.finishDistance, 0.15);
}

TEST(FollowerSpline, DefaultLimitsPermitOneMeterPerSecondOnEitherBodyAxis) {
  for (const Vec3 velocity : {Vec3{1, 0, 0}, Vec3{0, 1, 0}}) {
    SCOPED_TRACE(velocity.x);
    const auto target = scanSpline({{0, 0, 0},
        {3 * velocity.x, 3 * velocity.y, 0}}, 1, 3);
    Follower follower;
    FollowerState state;
    state.currentTime = 1;
    state.desiredHeading = 0;
    state.measuredBodyTwistValid = true;
    state.measuredBodyTwist = {velocity.x, velocity.y, 0};
    const auto output = follower.follow(LocalPlan::spline(target), state);
    EXPECT_FALSE(output.executionFrozen);
    EXPECT_NEAR(output.cmd.vx, velocity.x, 1e-9);
    EXPECT_NEAR(output.cmd.vy, velocity.y, 1e-9);
    EXPECT_NEAR(std::hypot(output.cmd.vx, output.cmd.vy), 1, 1e-9);
  }
}

TEST(FollowerSpline, InitialPlanningWaitDoesNotConsumeExecutionTime) {
  FollowerParams params;
  params.maxSpeed = 1.0;
  params.spline.maxVx = params.spline.maxVy = 1.0;
  auto first = scanSpline({{0,0,0},{6,0,0}},1,12.0,501);
  first.startTimeS = 2.02;
  for (bool stoppedWhilePending : {false,true}) {
    SCOPED_TRACE(stoppedWhilePending);
    Follower follower;
    if (stoppedWhilePending) {
      // Executor can hold motion before the first algorithm is activated.
      for (int tick = 0; tick < 10; ++tick) follower.stopLinear();
    }
    FollowerState state;
    state.params = params;
    state.desiredHeading = 0.0;
    state.currentTime = 10.76;
    const auto started = follower.follow(LocalPlan::spline(first),state);
    ASSERT_TRUE(started.tracking.active);
    EXPECT_DOUBLE_EQ(started.tracking.executionTimeS,0.0);
    EXPECT_NEAR(started.tracking.positionErrorM,0.0,1e-9);
    state.currentTime = 10.78;
    state.vehicleRelative = {.01,0,0};
    const auto next = follower.follow(LocalPlan::spline(first),state);
    EXPECT_NEAR(next.tracking.executionTimeS,.02,1e-9);
    EXPECT_NEAR(next.tracking.positionErrorM,0.0,1e-9);
  }
}

TEST(FollowerSpline, HeadingFreezeUsesOfficialThresholdInsteadOfPathHysteresis) {
  FollowerParams params;
  params.spline.headingErrorThreshold = 0.8;
  params.maxYawAccelRadS2 = 2.0;
  const auto trajectory = scanSpline({{0, 0, 0}, {1, 0, 0}}, 1, 10.0);
  for (const double pathExit : {0.05, 0.35, 0.75}) {
    SCOPED_TRACE(pathExit);
    params.headingAlignExitRad = pathExit;
    Follower follower;
    FollowerState state;
    state.params = params;
    state.currentTime = 1.0;
    state.desiredHeading = 0.81;
    const auto held = follower.follow(LocalPlan::spline(trajectory), state);
    ASSERT_TRUE(held.executionFrozen);
    EXPECT_DOUBLE_EQ(held.cmd.vx, 0.0);
    EXPECT_DOUBLE_EQ(held.tracking.executionTimeS, 0.0);

    state.currentTime += 0.05;
    state.desiredHeading = 0.79;
    const auto released = follower.follow(LocalPlan::spline(trajectory), state);
    EXPECT_FALSE(released.executionFrozen);
    EXPECT_GT(released.cmd.vx, 0.0);
    EXPECT_NEAR(released.tracking.executionTimeS, 0.05, 1e-9);
    EXPECT_LE(std::abs(released.cmd.wz - held.cmd.wz), 0.1 + 1e-9);

    state.currentTime += 0.05;
    state.desiredHeading = 0.81;
    const auto heldAgain = follower.follow(LocalPlan::spline(trajectory), state);
    EXPECT_TRUE(heldAgain.executionFrozen);
    EXPECT_DOUBLE_EQ(heldAgain.cmd.vx, 0.0);
    EXPECT_NEAR(heldAgain.tracking.executionTimeS, 0.05, 1e-9);
  }
}

TEST(FollowerSpline, AngularVelocityIntentDoesNotWaitForHeadingAlignment) {
  Follower follower;
  FollowerState state;
  state.params.maxYawAccelRadS2 = 2.0;
  state.params.nominalDt = 0.01;
  state.currentTime = 1.0;
  state.desiredHeading = 0.81;
  const auto trajectory = scanSpline({{0, 0, 0}, {1, 0, 0}}, 1, 5.0);
  ASSERT_TRUE(follower.follow(LocalPlan::spline(trajectory), state).executionFrozen);

  state.desiredYawRate = 1.0;
  for (int tick = 1; tick <= 20; ++tick) {
    state.currentTime = 1.0 + tick * 0.05;
    state.vehicleYawRelative += 0.04;
    // The previous pseudo-heading contract kept this error permanently
    // between the alignment entry and exit thresholds.
    state.desiredHeading = state.vehicleYawRelative + 1.0 / state.params.spline.yawGain;
    const auto output = follower.follow(LocalPlan::spline(trajectory), state);
    EXPECT_FALSE(output.executionFrozen);
    EXPECT_GT(std::hypot(output.cmd.vx, output.cmd.vy), 0.0);
    EXPECT_GT(output.cmd.wz, 0.0);
  }
  state.currentTime += 0.05;
  state.desiredYawRate = 0.0;
  state.desiredHeading = state.vehicleYawRelative + 2.0;
  EXPECT_FALSE(follower.follow(LocalPlan::spline(trajectory), state).executionFrozen);
  state.currentTime += 0.05;
  state.desiredYawRate.reset();
  EXPECT_TRUE(follower.follow(LocalPlan::spline(trajectory), state).executionFrozen);
}

TEST(FollowerSpline, WorldFrameCommandTransformsWithBodyTurns) {
  FollowerParams params;
  params.maxAccel = 0.5;
  params.nominalDt = 0.02;
  params.spline.positionGain = 0.0;
  const auto trajectory = scanSpline({{0, 0, 0}, {1, 0, 0}}, 1, 5.0);
  Follower follower;
  FollowerState state;
  state.params = params;
  state.currentTime = 1.0;
  state.desiredHeading = 0.0;
  const auto first = follower.follow(LocalPlan::spline(trajectory), state);
  state.currentTime += 0.05;
  state.vehicleYawRelative = M_PI / 2.0;
  state.desiredHeading = state.vehicleYawRelative;
  const auto turned = follower.follow(LocalPlan::spline(trajectory), state);
  // At yaw=pi/2, world velocity is (-body.vy, body.vx).
  EXPECT_NEAR(turned.cmd.vx, 0.0, 1e-9);
  EXPECT_LT(turned.cmd.vy, 0.0);
  EXPECT_NEAR(std::hypot(turned.cmd.vx, turned.cmd.vy),
              std::hypot(first.cmd.vx, first.cmd.vy), 1e-9);
}

TEST(FollowerSpline, CompletionAndResetCannotResurrectMotionCommand) {
  FollowerParams params;
  params.maxAccel = 0.5;
  params.maxYawAccelRadS2 = 2.0;
  params.nominalDt = 0.02;
  params.spline.positionGain = 0.0;
  const auto short_target = scanSpline({{0, 0, 0}, {0.2, 0, 0}}, 1, 0.1, 701);
  const auto next_target = scanSpline({{0, 0, 0}, {1, 0, 0}}, 1, 5.0, 702);
  Follower follower;
  FollowerState state;
  state.params = params;
  state.desiredHeading = 0.0;
  state.currentTime = 1.0;
  FollowerOutput moving;
  for (int step = 0; step <= 8; ++step) {
    state.currentTime = 1.0 + step * 0.05;
    moving = follower.follow(LocalPlan::spline(short_target), state);
  }
  ASSERT_GT(moving.cmd.vx, 0.05);
  state.vehicleRelative.x = 0.2;
  state.currentTime += 0.05;
  const auto finished = follower.follow(LocalPlan::spline(short_target), state);
  ASSERT_TRUE(finished.finished);
  EXPECT_DOUBLE_EQ(finished.cmd.vx, 0.0);
  EXPECT_DOUBLE_EQ(finished.cmd.vy, 0.0);
  EXPECT_DOUBLE_EQ(finished.cmd.wz, 0.0);
  state.currentTime += 0.05;
  const auto after_finish = follower.follow(LocalPlan::spline(next_target), state);
  EXPECT_GT(std::hypot(after_finish.cmd.vx, after_finish.cmd.vy), 0.0);
  follower.reset();
  state.currentTime += 0.05;
  const auto after_reset = follower.follow(LocalPlan::spline(next_target), state);
  EXPECT_GT(std::hypot(after_reset.cmd.vx, after_reset.cmd.vy), 0.0);
}

TEST(FollowerSpline, UsesOfficialFeedForwardAndLiveWorldPoseError) {
  FollowerParams params;
  params.maxAccel = 1000.0;  // Check the controller formula without ramp saturation.
  params.spline.positionGain = 0.8;
  params.spline.headingErrorThreshold = 2.0;
  params.spline.maxVx = 0.75;
  const SplineTarget trajectory =
      scanSpline({{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, 1, 1.0);
  Follower follower;

  (void)followSpline(follower, trajectory, params, 10.0,
                     {-0.25, 0.0, 0.0});
  const auto output =
      followSpline(follower, trajectory, params, 10.1, {-0.25, 0.0, 0.0});

  EXPECT_NEAR(output.cmd.vx, 0.75, 1e-9);
  EXPECT_NEAR(output.cmd.vy, 0.0, 1e-9);
  EXPECT_NEAR(output.directionError, 0.0, 1e-9);
}

TEST(FollowerSpline, DiagonalUsesExplicitTotalSpeedAndIndependentAxisLimits) {
  FollowerParams params;
  params.maxAccel = 1000.0;
  params.maxSpeed = std::hypot(1.0, 1.0);
  params.spline.maxVx = 1.0;
  params.spline.maxVy = 1.0;
  params.spline.positionGain = 0.0;
  params.spline.headingErrorThreshold = 2.0;
  auto trajectory = scanSpline({{0, 0, 0}, {1, 1, 0}}, 1, 1.0);
  trajectory.maxLinearSpeedMps = params.maxSpeed;
  Follower follower;
  const auto output = followSpline(follower, trajectory, params, 0.0);
  EXPECT_FALSE(output.executionFrozen);
  EXPECT_NEAR(output.cmd.vx, 1.0, 1e-9);
  EXPECT_NEAR(output.cmd.vy, 1.0, 1e-9);
  EXPECT_NEAR(std::hypot(output.cmd.vx, output.cmd.vy), params.maxSpeed, 1e-9);

  for (const auto endpoint : std::vector<Vec3>{{2, 0, 0}, {0, 2, 0}}) {
    Follower single_axis;
    trajectory = scanSpline({{0, 0, 0}, endpoint}, 1, 1.0);
    trajectory.maxLinearSpeedMps = params.maxSpeed;
    const auto axis = followSpline(single_axis, trajectory, params, 0.0);
    EXPECT_FALSE(axis.executionFrozen);
    EXPECT_NEAR(std::hypot(axis.cmd.vx, axis.cmd.vy), 1.0, 1e-9);
    EXPECT_LE(std::abs(axis.cmd.vx), 1.0);
    EXPECT_LE(std::abs(axis.cmd.vy), 1.0);
  }
}

TEST(FollowerSpline, ExplicitTotalSpeedStillCapsAutonomousDiagonalMotion) {
  FollowerParams params;
  params.maxAccel = 1000.0;
  params.maxSpeed = 0.6;
  params.spline.maxVx = 1.0;
  params.spline.maxVy = 1.0;
  params.spline.positionGain = 0.0;
  params.spline.headingErrorThreshold = 2.0;
  auto trajectory = scanSpline({{0, 0, 0}, {1, 1, 0}}, 1, 1.0);
  trajectory.maxLinearSpeedMps = 0.6;
  Follower follower;
  const auto output = followSpline(follower, trajectory, params, 0.0);
  EXPECT_FALSE(output.executionFrozen);
  EXPECT_NEAR(std::hypot(output.cmd.vx, output.cmd.vy), 0.6, 1e-9);
  EXPECT_NEAR(output.cmd.vx, 0.6 / std::sqrt(2.0), 1e-9);
  EXPECT_NEAR(output.cmd.vy, output.cmd.vx, 1e-9);
}

TEST(FollowerSpline, AxisLimitsClipEachBodyAxisLikeUpstream) {
  FollowerParams params;
  params.maxSpeed = .6;
  params.maxAccel = 2;
  params.nominalDt = .01;
  params.spline.maxVx = .6;
  params.spline.maxVy = .35;
  params.spline.positionGain = 0;
  for (const double yaw : {0.0,.6}) {
    for (const double side : {-1.0,1.0}) {
      SCOPED_TRACE(::testing::Message() << "yaw=" << yaw << " side=" << side);
      const double bodyVx = .6/std::sqrt(2.0);
      const double bodyVy = side*bodyVx;
      const double c = std::cos(yaw), s = std::sin(yaw);
      const double worldVx = c*bodyVx-s*bodyVy;
      const double worldVy = s*bodyVx+c*bodyVy;
      auto trajectory = scanSpline({{0,0,0},{10*worldVx,10*worldVy,0}},1,10);
      trajectory.maxLinearSpeedMps = .6;
      Follower follower;
      FollowerState state;
      state.params = params;
      state.vehicleYawRelative = yaw;
      state.desiredHeading = yaw;
      Twist previous;
      FollowerOutput output;
      for (int tick = 0; tick < 100; ++tick) {
        state.currentTime = 1.0+.01*tick;
        output = follower.follow(LocalPlan::spline(trajectory),state);
        EXPECT_FALSE(output.executionFrozen);
        EXPECT_LE(std::abs(output.cmd.vx),.6+1e-9);
        EXPECT_LE(std::abs(output.cmd.vy),.35+1e-9);
        EXPECT_LE(std::hypot(output.cmd.vx,output.cmd.vy),.6+1e-9);
        state.vehicleRelative.x += .01*(c*output.cmd.vx-s*output.cmd.vy);
        state.vehicleRelative.y += .01*(s*output.cmd.vx+c*output.cmd.vy);
        previous = output.cmd;
      }
      // Upstream clamps each body axis independently: forward keeps its
      // request while the lateral axis saturates.
      EXPECT_NEAR(output.cmd.vx,bodyVx,1e-9);
      EXPECT_NEAR(output.cmd.vy,side*.35,1e-9);
      EXPECT_NEAR(output.tracking.executionTimeS,.99,1e-9);
    }
  }
}

TEST(FollowerSpline, AxisLimitsClipPositionCorrectionLikeUpstream) {
  FollowerParams params;
  params.maxSpeed = .6;
  params.maxAccel = 2;
  params.spline.maxVx = .6;
  params.spline.maxVy = .35;
  params.spline.positionGain = .8;
  auto trajectory = scanSpline({{0,0,0},{3,-4,0}},1,10);
  trajectory.maxLinearSpeedMps = .6;
  Follower follower;
  FollowerState state;
  state.params = params;
  state.desiredHeading = 0;
  state.vehicleRelative = {-.1,.2,0};
  state.currentTime = 1;
  const auto output = follower.follow(LocalPlan::spline(trajectory),state);
  // The feedback-corrected request (.3,-.4) + .8*(.1,-.2) is first limited to
  // the total speed, then each body axis is clamped independently.
  const double scale = .6/std::hypot(.38,.56);
  const double clippedX = .38*scale, clippedY = std::max(-.35,-.56*scale);
  EXPECT_GT(std::hypot(output.cmd.vx,output.cmd.vy),0);
  EXPECT_LE(std::abs(output.cmd.vx*clippedY-output.cmd.vy*clippedX),1e-9);
  EXPECT_LE(std::abs(output.cmd.vy),.35+1e-9);
}

TEST(FollowerSpline, DiagonalStillHonorsCertifiedSplineTotalSpeed) {
  FollowerParams params;
  params.maxAccel = 1000.0;
  params.maxSpeed = std::sqrt(2.0);
  params.spline.maxVx = 1.0;
  params.spline.maxVy = 1.0;
  params.spline.positionGain = 0.0;
  params.spline.headingErrorThreshold = 2.0;
  auto trajectory = scanSpline({{0, 0, 0}, {1, 1, 0}}, 1, 1.0);
  trajectory.maxLinearSpeedMps = 0.8;
  Follower follower;
  const auto output = followSpline(follower, trajectory, params, 0.0);
  EXPECT_NEAR(std::hypot(output.cmd.vx, output.cmd.vy), 0.8, 1e-9);
  EXPECT_DOUBLE_EQ(output.tracking.speedLimitMps, 0.8);
}

TEST(FollowerSpline, DecelerationMetadataCannotExtendBeyondTheCurve) {
  auto target = scanSpline({{0,0,0},{1,0,0}}, 1, 1);
  target.speedTransitionEndS = 2;
  EXPECT_FALSE(LocalPlan::spline(target).ready());
}

TEST(FollowerSpline, ReportsActualReferenceErrorAndTrackingTelemetry) {
  Follower follower;
  FollowerParams params;
  const auto trajectory = scanSpline({{0, 0, 0}, {2, 0, 0}}, 1, 4.0, 17);
  (void)followSpline(follower, trajectory, params, 1.0);
  const auto output = followSpline(follower, trajectory, params, 1.1, {-0.2, 0, 0});
  EXPECT_NEAR(output.tracking.executionTimeS, 0.1, 1e-9);
  EXPECT_NEAR(output.tracking.positionErrorM, 0.25, 1e-9);
  EXPECT_NEAR(output.tracking.endDistanceM, 2.2, 1e-9);
  EXPECT_NEAR(output.tracking.durationS, 4.0, 1e-9);
  EXPECT_EQ(output.tracking.trajectoryId, 17);
  EXPECT_NEAR(follower.diagnostics().linearSpeed, output.cmd.vx, 1e-9);
  follower.stopLinear();
  EXPECT_DOUBLE_EQ(follower.diagnostics().linearSpeed, 0.0);
  EXPECT_TRUE(follower.diagnostics().tracking.executionFrozen);
}

TEST(FollowerSpline, ConvertsWorldVelocityIntoCurrentBodyFrame) {
  FollowerParams params;
  params.maxAccel = 1000.0;  // Check the coordinate transform independently of ramping.
  params.spline.positionGain = 0.0;
  params.spline.headingErrorThreshold = 2.0;
  params.spline.maxVy = 0.35;
  const SplineTarget trajectory =
      scanSpline({{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, 1, 1.0);
  Follower follower;

  (void)followSpline(follower, trajectory, params, 2.0, {}, M_PI / 2.0);
  const auto output =
      followSpline(follower, trajectory, params, 2.1, {}, M_PI / 2.0);

  EXPECT_NEAR(output.cmd.vx, 0.0, 1e-9);
  EXPECT_NEAR(output.cmd.vy, -0.35, 1e-9);
}

TEST(FollowerSpline, FreezesOfficialExecutionClockWhileHeadingIsMisaligned) {
  FollowerParams params;
  params.spline.headingErrorThreshold = 0.8;
  params.spline.positionGain = 0.0;
  const SplineTarget trajectory =
      scanSpline({{0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}}, 1, 1.0);
  Follower follower;

  const auto frozen = followSpline(follower, trajectory, params, 1.0);
  const auto still_frozen = followSpline(follower, trajectory, params, 1.1);
  const auto aligned =
      followSpline(follower, trajectory, params, 1.2, {}, M_PI / 2.0);

  EXPECT_TRUE(frozen.executionFrozen);
  EXPECT_TRUE(still_frozen.executionFrozen);
  EXPECT_DOUBLE_EQ(frozen.cmd.vx, 0.0);
  EXPECT_DOUBLE_EQ(frozen.cmd.vy, 0.0);
  EXPECT_GT(frozen.cmd.wz, 0.0);
  EXPECT_FALSE(aligned.executionFrozen);
  EXPECT_GT(aligned.cmd.vx, 0.0);
}

TEST(FollowerSpline, ResetsExecutionOnlyForANewOfficialTrajectoryId) {
  FollowerParams params;
  params.spline.positionGain = 0.0;
  params.spline.headingErrorThreshold = 2.0;
  const SplineTarget first =
      scanSpline({{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, 1, 1.0, 7);
  const SplineTarget replacement =
      scanSpline({{0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}}, 1, 1.0, 8);
  Follower follower;

  (void)followSpline(follower, first, params, 4.0);
  const auto advanced = followSpline(follower, first, params, 4.1);
  const auto reset = followSpline(follower, replacement, params, 4.1);

  EXPECT_GT(advanced.cmd.vx, 0.0);
  EXPECT_GT(advanced.tracking.executionTimeS, 0.0);
  EXPECT_DOUBLE_EQ(reset.tracking.executionTimeS, 0.0);
  EXPECT_EQ(reset.tracking.trajectoryId, replacement.trajectoryId);
  EXPECT_NEAR(reset.cmd.vx, 0.0, 1e-9);
  EXPECT_GT(reset.cmd.vy, 0.0);
}

TEST(FollowerSpline, StopsAtOfficialFinishDistance) {
  FollowerParams params;
  params.spline.finishDistance = 0.15;
  params.spline.headingErrorThreshold = 2.0;
  const SplineTarget trajectory =
      scanSpline({{0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}}, 1, 0.1);
  Follower follower;

  (void)followSpline(follower, trajectory, params, 1.0);
  const auto output =
      followSpline(follower, trajectory, params, 1.2, {0.1, 0.0, 0.0});

  EXPECT_TRUE(output.finished);
  EXPECT_DOUBLE_EQ(output.cmd.vx, 0.0);
  EXPECT_DOUBLE_EQ(output.cmd.vy, 0.0);
  EXPECT_DOUBLE_EQ(output.cmd.wz, 0.0);
}

TEST(FollowerLifecycle, SwitchingTargetsResetsThePreviousExecution) {
  FollowerParams params;
  Follower follower;
  const SplineTarget first =
      scanSpline({{0.0, 0.0, 0.0}, {0.5, 0.0, 0.0}}, 1, 0.5, 11);
  const SplineTarget second =
      scanSpline({{0.0, 0.0, 0.0}, {0.5, 0.0, 0.0}}, 1, 0.5, 12);

  followSpline(follower, first, params, 0.1);
  EXPECT_EQ(follower.diagnostics().algorithm, FollowerAlgorithm::Spline);
  const auto advanced = followSpline(follower, first, params, 0.15);
  ASSERT_GT(advanced.tracking.executionTimeS, 0.0);

  const auto switched = followSpline(follower, second, params, 0.2);
  EXPECT_EQ(follower.diagnostics().algorithm, FollowerAlgorithm::Spline);
  EXPECT_DOUBLE_EQ(switched.tracking.executionTimeS, 0.0);

  const auto restarted = followSpline(follower, first, params, 0.25);
  EXPECT_EQ(follower.diagnostics().algorithm, FollowerAlgorithm::Spline);
  EXPECT_DOUBLE_EQ(restarted.tracking.executionTimeS, 0.0);
}

TEST(FollowerLifecycle, StopAndResetAreConsistent) {
  FollowerParams params;
  Follower follower;
  const SplineTarget trajectory =
      scanSpline({{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}}, 1, 1.0);

  followSpline(follower, trajectory, params, 0.0);
  ASSERT_GT(follower.diagnostics().linearSpeed, 0.0);
  follower.stopLinear();
  EXPECT_DOUBLE_EQ(follower.diagnostics().linearSpeed, 0.0);

  follower.reset();
  EXPECT_FALSE(follower.diagnostics().active);
}

TEST(FollowerSpline, HeadingAlignmentStopsTranslationLikeUpstream) {
  Follower follower;
  FollowerState state;
  state.currentTime = 1;
  state.measuredBodyTwistValid = true;
  state.measuredBodyTwist.vx = .4;
  state.params.maxAccel = .5;
  state.desiredHeading = 0;
  const auto plan = LocalPlan::spline(scanSpline({{0, 0, 0}, {1, 0, 0}}, 1, 1));
  follower.follow(plan, state);
  state.currentTime += .01;
  state.desiredHeading = 1.2;
  const auto turning = follower.follow(plan, state);
  EXPECT_TRUE(turning.executionFrozen);
  // Upstream publishes zero translation while the reference is frozen, so the
  // robot cannot coast past the point where it will resume tracking.
  EXPECT_DOUBLE_EQ(turning.cmd.vx, 0);
  EXPECT_DOUBLE_EQ(turning.cmd.vy, 0);
  state.safetyStop = 2;
  const auto stopped = follower.follow(plan, state);
  EXPECT_DOUBLE_EQ(stopped.cmd.vx, 0);
  EXPECT_DOUBLE_EQ(stopped.cmd.wz, 0);
}

TEST(FollowerSpline, SmallHeadingErrorUsesProportionalRate) {
  Follower follower;
  FollowerState state;
  state.currentTime = 1;
  state.vehicleYawRelative = -.2;
  state.params.maxYawAccelRadS2 = 0;
  const auto plan = LocalPlan::spline(scanSpline({{0, 0, 0}, {1, 0, 0}}, 1, 1));
  const auto output = follower.follow(plan, state);
  EXPECT_NEAR(output.cmd.wz, .3, 1e-9);
}

TEST(FollowerSpline, FinishedSplineStopsWithoutASecondTurn) {
  Follower follower;
  FollowerState state;
  state.currentTime = 1;
  state.params.maxYawAccelRadS2 = 0;
  const auto plan = LocalPlan::spline(scanSpline({{0, 0, 0}, {1, 0, 0}}, 1, 1));
  follower.follow(plan, state);
  state.currentTime = 3;
  state.vehicleRelative.x = 1;
  state.vehicleYawRelative = .3;
  const auto output = follower.follow(plan, state);
  EXPECT_TRUE(output.finished);
  EXPECT_DOUBLE_EQ(output.cmd.vx, 0);
  EXPECT_DOUBLE_EQ(output.cmd.vy, 0);
  EXPECT_DOUBLE_EQ(output.cmd.wz, 0);
}
