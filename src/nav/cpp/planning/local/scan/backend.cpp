#include "planning/local/scan/backend.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#include "collision/body.hpp"
#include "planning/local/scan/grid.hpp"
#include "planning/local/scan/reference.hpp"
#include "planning/local/scan/upstream/plan_manage/closed_loop_controller.h"
#include "planning/local/scan/upstream/plan_manage/planner_manager.h"
#include "trajectory/spline.hpp"

namespace nav_kernel::local::scan {
namespace {

using upstream::BsplineOptimizerParams;
using upstream::BsplineTrajectory;
using upstream::GlobalTrajData;
using upstream::GridMap;
using upstream::LocalTrajData;
using upstream::PlanParameters;
using upstream::SCANPlannerManager;

constexpr double kFsmPeriodS = 0.01;
constexpr double kCollisionPeriodS = 0.05;
constexpr double kEmergencyTimeS = 1.0;
constexpr double kSpeedTransitionCruiseS = 0.13;
constexpr double kShortenDevM = 0.30;
constexpr double kShortenPeriodS = 0.25;

bool finitePoint(const Vec3 &point) {
  return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

bool sameVec3(const Vec3 &a, const Vec3 &b) noexcept {
  return a.x == b.x && a.y == b.y && a.z == b.z;
}

bool sameNoGo(const std::shared_ptr<const std::vector<lingtu::maps::NoGoRegion>> &a,
              const std::shared_ptr<const std::vector<lingtu::maps::NoGoRegion>> &b) noexcept {
  const bool aEmpty = !a || a->empty();
  const bool bEmpty = !b || b->empty();
  return (aEmpty && bEmpty) || a.get() == b.get();
}

Grid::BsplineView bsplineView(const upstream::UniformBspline &spline) noexcept {
  Grid::BsplineView view{};
  const Eigen::MatrixXd &controls = spline.controlPoints();
  const Eigen::VectorXd &knots = spline.knots();
  view.controls = controls.size() > 0 ? controls.data() : nullptr;
  view.rows = static_cast<std::int32_t>(controls.rows());
  view.cols = static_cast<std::int32_t>(controls.cols());
  view.lastKnot = static_cast<std::int32_t>(knots.size()) - 1;
  view.degree = view.lastKnot - view.cols;
  view.knots = knots.size() > 0 ? knots.data() : nullptr;
  view.knotsLen = static_cast<std::int32_t>(knots.size());
  view.interval = spline.getInterval();
  if (knots.size() >= 2 && view.degree >= 0 && view.lastKnot >= 2 * view.degree) {
    const double step = knots(1) - knots(0);
    if (std::isfinite(step) && step > 0.0) {
      const double tol = 1e-12 * std::max(1.0, step);
      bool uniform = true;
      for (Eigen::Index i = 2; i < knots.size(); ++i) {
        if (std::abs((knots(i) - knots(i - 1)) - step) > tol) {
          uniform = false;
          break;
        }
      }
      if (uniform) {
        view.uniformStep = step;
        view.uniformKnots = true;
      }
    }
  }
  return view;
}

Eigen::Vector3d eigenPoint(const Vec3 &point) {
  return {point.x, point.y, point.z};
}

Vec3 planningPoint(const Eigen::Vector3d &point) {
  return {point.x(), point.y(), point.z()};
}

ScanAttemptDiagnostics attemptDiagnostics(const upstream::ReboundPlanDebug &attempt) {
  ScanAttemptDiagnostics result;
  result.attemptId = attempt.attemptId;
  result.attempted = attempt.attempted;
  result.success = attempt.success;
  result.stage = attempt.stage;
  result.reason = attempt.reason;
  result.optimizerReturnCodeValid = attempt.optimizerReturnCodeValid;
  result.optimizerReturnCode = attempt.optimizerReturnCode;
  result.collisionValid = attempt.collisionValid;
  result.collisionPosition = planningPoint(attempt.collisionPosition);
  result.collisionTimeS = attempt.collisionTimeS;
  result.collisionState = attempt.collisionState;
  result.dynamicViolationValid = attempt.dynamicViolationValid;
  result.dynamicQuantity = attempt.dynamicQuantity;
  result.dynamicValue = attempt.dynamicValue;
  result.dynamicLimit = attempt.dynamicLimit;
  result.dynamicTimeS = attempt.dynamicTimeS;
  return result;
}

bool sameIntent(const std::optional<LocalMotionIntent> &left,
                const LocalMotionIntent *right) {
  if (left.has_value() != (right != nullptr))
    return false;
  if (!left)
    return true;
  const bool leftMoving = left->speedNormalized > 1e-6;
  const bool rightMoving = right->speedNormalized > 1e-6;
  return leftMoving == rightMoving &&
         left->operatorTurning == right->operatorTurning &&
         std::abs(left->directionBodyDeg - right->directionBodyDeg) <= 1e-6 &&
         std::abs(left->horizonM - right->horizonM) <= 1e-6 &&
         std::abs(left->maxDirectionDeviationDeg -
                   right->maxDirectionDeviationDeg) <= 1e-6;
}

PlanParameters planParameters(const LocalPlannerParams &params) {
  PlanParameters output;
  output.max_vel_ = std::max(0.05, params.scan.maxVelocity);
  output.max_body_vx_ = params.scan.maxBodyVx;
  output.max_body_vy_ = params.scan.maxBodyVy;
  output.max_acc_ = std::max(0.05, params.scan.maxAcceleration);
  output.max_jerk_ = 4.0;
  output.vel_tolerance_ = std::max(0.0, params.scan.velocityTolerance);
  output.acc_tolerance_ = std::max(0.0, params.scan.accelerationTolerance);
  output.ctrl_pt_dist = std::max(0.05, params.scan.controlPointSpacing);
  output.feasibility_tolerance_ =
      std::max(0.0, params.scan.feasibilityTolerance);
  output.planning_horizon_ = std::max(0.5, params.scan.planningHorizon);
  return output;
}

BsplineOptimizerParams optimizerParameters(const LocalPlannerParams &params,
                                           const PlanParameters &plan) {
  BsplineOptimizerParams output;
  output.lambda_smooth = std::max(0.0, params.scan.smoothWeight);
  output.lambda_collision = std::max(0.0, params.scan.collisionWeight);
  output.lambda_feasibility = std::max(0.0, params.scan.feasibilityWeight);
  output.lambda_fitness = std::max(0.0, params.scan.fitnessWeight);
  output.dist0 = std::max(0.01, params.scan.collisionDistance);
  output.max_vel = plan.max_vel_;
  output.max_acc = plan.max_acc_;
  output.heading_preview_time_s = std::max(0.0, params.scan.headingPreviewTimeS);
  output.order = 3;
  return output;
}

SplineTarget splineTargetFromLocal(const LocalTrajData &info,
                                   double maxLinearSpeedMps) {
  SplineTarget target;
  const Eigen::MatrixXd &controls = info.position_traj_.controlPoints();
  const Eigen::VectorXd &knots = info.position_traj_.knots();
  target.controls.reserve(static_cast<std::size_t>(controls.cols()));
  for (Eigen::Index column = 0; column < controls.cols(); ++column) {
    target.controls.push_back(
        {controls(0, column), controls(1, column), controls(2, column)});
  }
  target.order = 3;
  target.knots.assign(knots.data(), knots.data() + knots.size());
  target.startTimeS = info.start_time_;
  target.trajectoryId = info.traj_id_;
  target.maxLinearSpeedMps = maxLinearSpeedMps;
  return target;
}

class GridBinding {
 public:
  GridBinding(GridMap &adapter, const Grid &grid) : adapter_(adapter) {
    adapter_.setGrid(&grid);
  }
  ~GridBinding() { adapter_.setGrid(nullptr); }

 private:
  GridMap &adapter_;
};

std::optional<LocalCollisionEvidence> measuredCollisionEvidence(
    const LocalPlanRequest &input, const ScanAttemptDiagnostics &attempt,
    const ScanPlannerParams &params) {
  const LocalCollisionMapView &collision = input.environment.collision;
  if (!attempt.collisionValid || attempt.collisionState <= 0 ||
      attempt.dynamicViolationValid || !finitePoint(attempt.collisionPosition) ||
      !collision.valid() ||
      !collision.measuredOccupiedStorage ||
      collision.measuredOccupiedStorage->size() != collision.inflatedBytes ||
      collision.resetEpoch == 0U || collision.observationSequence == 0U ||
      collision.generation == 0U) {
    return std::nullopt;
  }

  const double radius = std::max(0.0, params.cylinderRadius) +
                        std::max(0.0, params.cylinderOffset);
  const double below = std::max(0.0, params.bodyClearanceBelow);
  const double above = std::max(0.0, params.bodyClearanceAbove);
  if (!collision.coversCylinder(attempt.collisionPosition, radius, below, above)) {
    return std::nullopt;
  }
  const double c = std::cos(collision.gridFromPlanningYaw);
  const double s = std::sin(collision.gridFromPlanningYaw);
  const Vec3 &rejected = attempt.collisionPosition;
  const Vec3 grid_center{
      collision.gridFromPlanningTranslation.x + c * rejected.x - s * rejected.y,
      collision.gridFromPlanningTranslation.y + s * rejected.x + c * rejected.y,
      collision.gridFromPlanningTranslation.z + rejected.z,
  };
  const auto index = [&](double value, double minimum, int size) {
    return std::clamp(static_cast<int>(std::floor((value - minimum) /
                                                  collision.resolution)),
                      0, size - 1);
  };
  const int min_x = index(grid_center.x - radius, collision.aabbMin.x, collision.sizeX);
  const int max_x = index(grid_center.x + radius, collision.aabbMin.x, collision.sizeX);
  const int min_y = index(grid_center.y - radius, collision.aabbMin.y, collision.sizeY);
  const int max_y = index(grid_center.y + radius, collision.aabbMin.y, collision.sizeY);
  const int min_z = index(grid_center.z - below, collision.aabbMin.z, collision.sizeZ);
  const int max_z = index(grid_center.z + above, collision.aabbMin.z, collision.sizeZ);

  auto points = std::make_shared<std::vector<Vec3>>();
  const auto &measured = *collision.measuredOccupiedStorage;
  const std::size_t plane = static_cast<std::size_t>(collision.sizeX) *
                            static_cast<std::size_t>(collision.sizeY);
  for (int z = min_z; z <= max_z; ++z) {
    for (int y = min_y; y <= max_y; ++y) {
      for (int x = min_x; x <= max_x; ++x) {
        const std::size_t linear = static_cast<std::size_t>(z) * plane +
            static_cast<std::size_t>(y) * static_cast<std::size_t>(collision.sizeX) +
            static_cast<std::size_t>(x);
        if ((measured[linear / 8U] &
             static_cast<std::uint8_t>(1U << (linear % 8U))) == 0U) {
          continue;
        }
        const Vec3 point = collision.planningCellCenter(linear);
        if (std::hypot(point.x - rejected.x, point.y - rejected.y) <=
                         radius + 0.5 * collision.resolution &&
            point.z >= rejected.z - below - 0.5 * collision.resolution &&
            point.z <= rejected.z + above + 0.5 * collision.resolution) {
          points->push_back(point);
        }
      }
    }
  }

  LocalCollisionEvidence evidence;
  evidence.timestampS = input.clock.timestampS;
  evidence.identity = input.identity;
  evidence.collisionResetEpoch = collision.resetEpoch;
  evidence.collisionObservationSequence = collision.observationSequence;
  evidence.collisionGeneration = collision.generation;
  evidence.rejectedPosition = rejected;
  evidence.voxelResolution = collision.resolution;
  evidence.measuredPoints = std::move(points);
  return evidence;
}

}  // namespace

class Backend::Impl {
 public:
  explicit Impl(LocalPlannerParams params)
      : params_(std::move(params)), gridMap_(std::make_shared<GridMap>()) {
    initializeCore();
  }

  LocalPlan tick(const LocalPlanRequest &input,
                 const LocalPlanCancel &cancel) {
    return run(input, false, cancel);
  }

  LocalPlan checkCollision(const LocalPlanRequest &input,
                           const LocalPlanCancel &cancel) {
    return run(input, true, cancel);
  }

  LocalPlan run(const LocalPlanRequest &input, bool collisionTick,
                const LocalPlanCancel &cancel) {
    const auto started = std::chrono::steady_clock::now();
    manager_->setTimeSource([this, clock = input.clock, started] {
      if (executionFeedback_) return executionFeedback_().nowS;
      return clock.afterElapsed(std::chrono::duration<double>(
          std::chrono::steady_clock::now() - started).count());
    });
    debug_ = {};
    debug_.backend = LocalPlannerBackend::Scan;
    debug_.timestampS = input.clock.timestampS;

    const auto stop = [this, started](LocalPlanStatus status,
                                      std::string reason) {
      debug_.searchReason = std::move(reason);
      finishDebug(started);
      return LocalPlan::stopped(status);
    };
    if (cancel && cancel())
      return stop(LocalPlanStatus::Cancelled, "planning_cancelled");

    if (!std::isfinite(input.maxLinearSpeedMps) || input.maxLinearSpeedMps < 0.0)
      return stop(LocalPlanStatus::InvalidInput, "linear_speed_limit_invalid");
    if (input.bodyHeading && !std::isfinite(*input.bodyHeading))
      return stop(LocalPlanStatus::InvalidInput, "body_heading_invalid");

    const LocalRouteView *route = input.referenceRoute();
    if (route == nullptr || !route->valid() ||
        !finitePoint(input.robot.pose.position) ||
        !std::isfinite(input.robot.pose.yaw) ||
        !std::isfinite(input.clock.timestampS)) {
      return stop(LocalPlanStatus::InvalidInput, "route_invalid");
    }
    if (referenceIdentityChanged(input, *route)) {
      for (int index = 0; index < route->count; ++index) {
        if (!finitePoint(route->points[index]))
          return stop(LocalPlanStatus::InvalidInput, "route_invalid");
      }
    }
    if (const LocalMotionIntent *intent = input.intent(); intent != nullptr &&
        (!std::isfinite(intent->directionBodyDeg) ||
         !std::isfinite(intent->speedNormalized) ||
         !std::isfinite(intent->horizonM) ||
         !std::isfinite(intent->maxDirectionDeviationDeg) ||
         intent->horizonM <= 0.0)) {
      return stop(LocalPlanStatus::InvalidInput, "intent_invalid");
    }
    if (const LocalMotionIntent *intent = input.intent();
        intent != nullptr && intent->speedNormalized <= 1e-6) {
      return stop(LocalPlanStatus::NoPath, "intent_idle");
    }

    const auto gridStarted = std::chrono::steady_clock::now();
    // Candidate search and execution share the configured body; live roll/pitch
    // stays in final command safety checks.
    std::optional<Grid> transientGrid;
    bool mapChanged = false;
    const Grid &grid = obtainGrid(input, transientGrid, mapChanged);
    if (mapChanged) {
      lastShortenCheckS_ = -1.0;
    }
    // GridMap is static-only; confirmed dynamic predictions are checked with
    // arrival time in runFutureCollisionCheck, hitsTimedPrediction, and final.cpp.
    debug_.gridTimeMs = elapsedMs(gridStarted);
    debug_.occupiedCellCount = grid.occupiedCellCount();
    debug_.collisionPointCount = grid.collisionPointCount();
    debug_.predictedObstacleCount = grid.predictionCount();
    if (!grid.valid())
      return stop(LocalPlanStatus::InvalidInput, grid.reason());

    PlanParameters plan = planParameters(params_);
    plan.motion_intent_ = input.intent() != nullptr;
    if (const auto *intent = input.intent())
      plan.motion_intent_heading_ =
          input.robot.pose.yaw + intent->directionBodyDeg * M_PI / 180.0;
    if (const auto *intent = input.intent(); intent != nullptr &&
        std::max(0.0, input.maxLinearSpeedMps) *
            std::clamp(intent->speedNormalized, 0.0, 1.0) > 0.5)
      plan.max_acc_ = std::max(plan.max_acc_, 4.0);
    plan.preserve_boundary_ = input.bodyHeading.has_value();
    plan.body_yaw_ = input.bodyHeading;
    if (!plan.body_yaw_ && input.intent() != nullptr)
      plan.body_yaw_ = input.robot.pose.yaw;
    if (input.maxLinearSpeedMps > 0.0)
      plan.max_vel_ = std::min(plan.max_vel_, input.maxLinearSpeedMps);
    const bool plannerModeChanged = plan.motion_intent_ != manager_->pp_.motion_intent_;
    if (plan.max_vel_ != manager_->pp_.max_vel_ ||
        plan.max_acc_ != manager_->pp_.max_acc_ ||
        plan.max_body_vx_ != manager_->pp_.max_body_vx_ ||
        plan.max_body_vy_ != manager_->pp_.max_body_vy_ ||
        plan.body_yaw_ != manager_->pp_.body_yaw_ ||
        plan.motion_intent_heading_ != manager_->pp_.motion_intent_heading_ ||
        plannerModeChanged ||
        plan.preserve_boundary_ != manager_->pp_.preserve_boundary_) {
      manager_->updatePlanParameters(plan, optimizerParameters(params_, plan));
    }

    const auto *activeSpline = active_ ? active_->spline() : nullptr;
    const bool retainedLowerLimit = activeSpline != nullptr &&
        plan.max_vel_ < activeSpline->maxLinearSpeedMps &&
        activeSpeedBound_ <= plan.max_vel_ + 1e-9 &&
        (!input.robot.kinematics.valid ||
         std::hypot(input.robot.kinematics.linearVelocity.x,
                    input.robot.kinematics.linearVelocity.y) <= plan.max_vel_ + 1e-9);
    const bool headingChanged = referenceInitialized_ &&
        (lastBodyHeading_ != input.bodyHeading || lastBody_ != input.body ||
         lastSupportHeightM_.has_value() != input.supportHeightM.has_value() ||
         lastSupportHeightToleranceM_.has_value() != input.supportHeightToleranceM.has_value());
    const bool speedReduction = activeSpline != nullptr && !referenceRejected_ &&
        plan.max_vel_ < activeSpline->maxLinearSpeedMps && !retainedLowerLimit;

    odomPos_ = eigenPoint(input.robot.pose.position);
    odomVel_ = input.robot.kinematics.valid
                   ? eigenPoint(input.robot.kinematics.linearVelocity)
                   : Eigen::Vector3d::Zero();
    odomYaw_ = input.robot.pose.yaw;

    GridBinding binding(*gridMap_, grid);

    // Explicit checked deceleration when lowering speed while moving.
    if (speedReduction && !headingChanged && input.robot.kinematics.valid &&
        std::hypot(input.robot.kinematics.linearVelocity.x,
                   input.robot.kinematics.linearVelocity.y) > 1e-6) {
      double transitionEndS = 0.0;
      if (startSpeedTransition(input.clock.timestampS, transitionEndS)) {
        SplineTarget transition =
            splineTargetFromLocal(manager_->local_data_, plan.max_vel_);
        transition.speedTransitionEndS = transitionEndS;
        active_ = LocalPlan::spline(std::move(transition));
        activeSpeedBound_ = SplineView(*active_->spline()).speedBound();
        emergencyStopped_ = false;
        debug_.valid = true;
        debug_.searchReason = "scan_speed_transition";
        debug_.trajectoryPointCount =
            static_cast<int>(active_->spline()->controls.size());
        finishDebug(started);
        return *active_;
      }
      abandonTrajectory();
      emergencyStopped_ = true;
      return stop(LocalPlanStatus::NearFieldStop, "aegis_speed_blocked");
    }

    if (headingChanged || speedReduction || plannerModeChanged) {
      // Invalidate old footprint/trajectory while preserving monotonic trajectory IDs.
      abandonTrajectory();
      referenceInitialized_ = false;
      activeSpline = nullptr;
      emergencyStopped_ = false;
    }

    double nowS = input.clock.timestampS;
    std::optional<int> executingTrajectoryId;
    std::optional<double> executionStartTimeS;
    std::optional<double> executionTimeS;
    bool executionFrozen = input.clock.executionFrozen;
    if (executionFeedback_) {
      const ExecutionFeedback execution = executionFeedback_();
      nowS = execution.nowS;
      executingTrajectoryId = static_cast<int>(execution.trajectoryId);
      executionStartTimeS = execution.startTimeS;
      executionFrozen = execution.frozen || execution.trajectoryId == 0;
      if (execution.progress && execution.trajectoryId > 0 &&
          execution.progress->trajectoryId == execution.trajectoryId) {
        const auto &progress = *execution.progress;
        executionTimeS = progress.executionTimeS +
            (execution.frozen ? 0.0 : execution.nowS - progress.sampleTimeS);
      }
    }
    if (const auto *intent = input.intent()) {
      motionIntentMaxDeviationRad_ =
          std::clamp(intent->maxDirectionDeviationDeg, 0.0, 90.0) * M_PI / 180.0;
    } else {
      motionIntentMaxDeviationRad_.reset();
    }

    syncExecutionClock(nowS, executingTrajectoryId, executionStartTimeS,
                       executionTimeS, executionFrozen);
    advanceMotionIntentDetour();

    bool producedNewTrajectory = false;
    bool emergencyStopTriggered = false;
    bool reachedReference = false;
    bool planFailed = false;

    if (collisionTick) {
      const auto outcome = runFutureCollisionCheck(grid, nowS, plan.max_vel_);
      producedNewTrajectory = outcome.replanned;
      emergencyStopTriggered = outcome.emergencyStop;
      if (outcome.abandoned) planFailed = true;
    } else {
      const bool speedReplan = activeSpline != nullptr &&
                               !referenceRejected_ &&
                               activeSpline->maxLinearSpeedMps != plan.max_vel_ &&
                               !retainedLowerLimit;
      const bool newReference = referenceIdentityChanged(input, *route);
      if (newReference || speedReplan) {
        const bool accepted = acceptReference(*route, nowS);
        rememberReference(input, *route);
        referenceRejected_ = !accepted;
        if (accepted) {
          referenceReplacementPending_ = true;
          initializationFailed_ = false;
          retainedReplanPosition_.reset();
          nextInitRandom_ = false;
        }
      }

      if (emergencyStopped_) {
        const bool settled = odomVel_.allFinite() && odomVel_.norm() < 0.1;
        if (!settled) {
          emergencyStopTriggered = true;
        } else if (dynamicHoldTraj_ &&
                   input.environment.predictions.count > 0 &&
                   (odomPos_ - dynamicHoldTraj_->start_pos_).norm() <= 0.10 &&
                   hitsTimedPrediction(grid, *dynamicHoldTraj_, kEmergencyTimeS)) {
          emergencyStopTriggered = true;
        } else {
          dynamicHoldTraj_.reset();
          emergencyStopped_ = false;
        }
      }

      if (!emergencyStopTriggered && !referenceRejected_ && haveTarget_) {
        const LocalTrajData &info = manager_->local_data_;
        if (speedTransitionEndS_ > 0.0) {
          const double currentTime =
              std::clamp(nowS - info.start_time_, 0.0, info.duration_);
          if (currentTime + 1e-9 >= speedTransitionEndS_) {
            if (replanFromMeasured(grid, nowS, false, plan.max_vel_, producedNewTrajectory)) {
              initializationFailed_ = false;
            } else {
              planFailed = true;
            }
          }
        } else if (!active_) {
          if (planFreshFromOdometry(grid, nowS, plan.max_vel_)) {
            producedNewTrajectory = true;
            initializationFailed_ = false;
          } else {
            planFailed = true;
            initializationFailed_ = true;
          }
        } else if (referenceReplacementPending_) {
          if (replanFromMeasured(grid, nowS, false, plan.max_vel_, producedNewTrajectory)) {
            initializationFailed_ = false;
          } else {
            planFailed = true;
          }
        } else {
          const double currentTime =
              std::min(info.duration_, nowS - info.start_time_);
          if (currentTime > info.duration_ - 1e-2) {
            if ((endPt_ - odomPos_).norm() > noReplanThreshold()) {
              if (planFreshFromOdometry(grid, nowS, plan.max_vel_)) {
                producedNewTrajectory = true;
                initializationFailed_ = false;
              } else {
                planFailed = true;
                initializationFailed_ = true;
              }
            } else {
              haveTarget_ = false;
              resetMotionIntentDetourSearch();
              reachedReference = true;
            }
          } else {
            bool shortenVerified = false;
            if (shouldReplanExecuting(info, currentTime, nowS, shortenVerified)) {
              if (replanFromMeasured(grid, nowS, false, plan.max_vel_,
                                     producedNewTrajectory, shortenVerified)) {
                initializationFailed_ = false;
              } else {
                planFailed = true;
              }
            }
          }
        }

        // Timed dynamic prediction check on the active spline.
        if (!emergencyStopTriggered && !planFailed &&
            executionFeedback_ && input.environment.predictions.count > 0 && active_) {
          const auto outcome = runFutureCollisionCheck(grid, nowS, plan.max_vel_);
          if (outcome.replanned) producedNewTrajectory = true;
          if (outcome.emergencyStop) emergencyStopTriggered = true;
          if (outcome.abandoned) planFailed = true;
        }
      } else if (!haveTarget_ && active_ && !emergencyStopTriggered && !referenceRejected_) {
        reachedReference = true;
      }
    }

    const Vec3 localTarget = planningPoint(localTargetPt_);
    debug_.localTargetValid = localTargetReady_ && referenceInitialized_ &&
                              !referenceRejected_ && finitePoint(localTarget);
    if (debug_.localTargetValid) {
      debug_.localTarget = localTarget;
    }

    if (cancel && cancel()) {
      lastObservedAttemptId_ = manager_->reboundDebug().attemptId;
      return stop(LocalPlanStatus::Cancelled, "planning_cancelled");
    }
    recordAttempt(input, *route);

    if (emergencyStopTriggered || emergencyStopped_) {
      active_.reset();
      emergencyStopped_ = true;
      return stop(LocalPlanStatus::NearFieldStop, "aegis_estop");
    }
    if (localTargetBlocked_) {
      active_.reset();
      return stop(LocalPlanStatus::Blocked, "aegis_goal_blocked");
    }
    if (referenceRejected_ && !active_) {
      return stop(LocalPlanStatus::NoPath, "aegis_goal_rejected");
    }

    // Never retain an already-exhausted spline when continuation failed.
    const auto &executing = manager_->local_data_;
    if (!producedNewTrajectory && planFailed &&
        nowS >= executing.start_time_ + executing.duration_) {
      active_.reset();
    }
    if ((planFailed || initializationFailed_) && !active_) {
      return stop(LocalPlanStatus::Blocked, "aegis_init_failed");
    }

    if (active_) {
      debug_.valid = true;
      debug_.continuityReused = !producedNewTrajectory;
      debug_.searchReason = reachedReference ? "scan_wait_target"
                            : (speedTransitionEndS_ > 0.0 ? "scan_speed_transition"
                                                          : "scan_execute_trajectory");
      if (const auto *spline = active_->spline()) {
        debug_.trajectoryPointCount = static_cast<int>(spline->controls.size());
      }
      finishDebug(started);
      return *active_;
    }

    debug_.searchReason = "scan_wait_target";
    finishDebug(started);
    return LocalPlan::stopped(LocalPlanStatus::Pending);
  }

  void reset() {
    gridMap_->setGrid(nullptr);
    cachedGrid_.reset();
    cachedGridKey_ = {};
    active_.reset();
    activeDeparture_.reset();
    activeSpeedBound_ = 0.0;
    lastIntent_.reset();
    lastBodyHeading_.reset();
    lastBody_.reset();
    lastSupportHeightM_.reset();
    lastSupportHeightToleranceM_.reset();
    referenceInitialized_ = false;
    referenceRejected_ = false;
    referenceReplacementPending_ = false;
    haveTarget_ = false;
    haveNewTarget_ = false;
    localTargetReady_ = false;
    localTargetBlocked_ = false;
    initializationFailed_ = false;
    localReferenceInterval_.reset();
    emergencyStopped_ = false;
    nextInitRandom_ = false;
    executionFrozen_ = false;
    freezeClockReady_ = false;
    lastFreezeUpdateTimeS_ = 0.0;
    acknowledgedTrajectoryId_ = 0;
    speedTransitionEndS_ = 0.0;
    retainedReplanPosition_.reset();
    resetMotionIntentDetourSearch();
    lastFrameEpoch_ = 0;
    lastRouteGeneration_ = 0;
    referenceWaypoints_.clear();
    shortenSettledId_ = 0;
    trajCreatedS_ = 0.0;
    lastShortenS_ = -1.0;
    lastShortenCheckS_ = -1.0;
    dynamicHoldTraj_.reset();
    lastCollisionEvidence_.reset();
    debug_ = {};
    debug_.backend = LocalPlannerBackend::Scan;
    lastObservedAttemptId_ = 0;
    initializeCore();
  }

  LocalPlannerDebugSnapshot debugSnapshot() const {
    LocalPlannerDebugSnapshot snapshot = debug_;
    snapshot.scanAttempt = lastAttempt_;
    snapshot.collisionEvidence = lastCollisionEvidence_;
    return snapshot;
  }

  void setExecutionFeedback(std::function<ExecutionFeedback()> feedback) {
    executionFeedback_ = std::move(feedback);
  }

 private:
  struct CollisionCheckOutcome {
    bool collisionDetected{false};
    bool replanned{false};
    bool emergencyStop{false};
    bool abandoned{false};
  };

  double noReplanThreshold() const noexcept {
    return std::max(0.01, params_.scan.noReplanDistance);
  }

  double replanThreshold() const noexcept {
    return std::max(noReplanThreshold(), params_.scan.replanDistance);
  }

  double planningHorizon() const noexcept {
    return manager_->pp_.planning_horizon_;
  }

  void initializeCore() {
    const PlanParameters plan = planParameters(params_);
    if (!manager_) manager_ = std::make_unique<SCANPlannerManager>();
    manager_->initPlanModules(plan, optimizerParameters(params_, plan), gridMap_);
  }

  void abandonTrajectory() {
    const int allocatedId = manager_->local_data_.traj_id_;
    manager_->local_data_ = {};
    manager_->local_data_.traj_id_ = allocatedId;
    active_.reset();
    activeDeparture_.reset();
    speedTransitionEndS_ = 0.0;
    acknowledgedTrajectoryId_ = 0;
    retainedReplanPosition_.reset();
    shortenSettledId_ = 0;
    trajCreatedS_ = 0.0;
    lastShortenS_ = -1.0;
    lastShortenCheckS_ = -1.0;
    dynamicHoldTraj_.reset();
    referenceReplacementPending_ = true;
    nextInitRandom_ = false;
  }

  void adoptManagerTrajectory(const Grid &grid, double maxLinearSpeedMps) {
    const auto *previousSpline = active_ ? active_->spline() : nullptr;
    SplineTarget target = splineTargetFromLocal(manager_->local_data_, maxLinearSpeedMps);
    if (previousSpline && previousSpline->trajectoryId == target.trajectoryId) {
      target.speedTransitionEndS = previousSpline->speedTransitionEndS;
    }
    LocalPlan next = LocalPlan::spline(std::move(target));
    if (next.ready()) {
      active_ = std::move(next);
      activeSpeedBound_ = SplineView(*active_->spline()).speedBound();
      emergencyStopped_ = false;
      activeDeparture_.reset();
      if (params_.scan.cylinderOffset > 0.0) {
        const LocalTrajData &info = manager_->local_data_;
        const Vec3 startPos = planningPoint(info.start_pos_);
        const Eigen::Vector3d v0 = info.velocity_traj_.evaluateDeBoorT3d(0.0);
        const double startYaw =
            v0.head<2>().norm() > 0.03 ? std::atan2(v0.y(), v0.x()) : odomYaw_;
        if (grid.cylinderOccupancy(startPos, startYaw) > 0) {
          if (auto started = grid.beginClearanceDeparture(startPos, startYaw, 0.0, false)) {
            activeDeparture_ = ActiveDepartureWindow{
                info.traj_id_, started->origin, started->minClearanceM, started->maxDistanceM};
          }
        }
      }
    }
  }

  void syncExecutionClock(double nowS,
                          std::optional<int> executingTrajectoryId,
                          std::optional<double> executionStartTimeS,
                          std::optional<double> executionTimeS,
                          bool executionFrozen) {
    LocalTrajData &trajectory = manager_->local_data_;
    if (executionTimeS && executingTrajectoryId &&
        *executingTrajectoryId == trajectory.traj_id_ &&
        *executingTrajectoryId > 0) {
      trajectory.start_time_ = nowS - *executionTimeS;
      acknowledgedTrajectoryId_ = *executingTrajectoryId;
      lastFreezeUpdateTimeS_ = nowS;
      freezeClockReady_ = true;
    } else if (executionStartTimeS && executingTrajectoryId &&
               *executingTrajectoryId == trajectory.traj_id_ &&
               *executingTrajectoryId != acknowledgedTrajectoryId_) {
      trajectory.start_time_ = *executionStartTimeS;
      acknowledgedTrajectoryId_ = *executingTrajectoryId;
      lastFreezeUpdateTimeS_ = freezeClockReady_
                                   ? std::max(lastFreezeUpdateTimeS_, *executionStartTimeS)
                                   : *executionStartTimeS;
      freezeClockReady_ = true;
    }
    executionFrozen_ = executionFrozen;

    if (!freezeClockReady_) {
      lastFreezeUpdateTimeS_ = nowS;
      freezeClockReady_ = true;
      return;
    }
    const double delta = nowS - lastFreezeUpdateTimeS_;
    lastFreezeUpdateTimeS_ = nowS;
    if (delta > 0.0 && executionFrozen_ && trajectory.traj_id_ > 0) {
      trajectory.start_time_ += delta;
    }
  }

  void advanceMotionIntentDetour() {
    if (!motionIntentMaxDeviationRad_) {
      resetMotionIntentDetourSearch();
      return;
    }
    if (!motionIntentAdvancePending_) {
      return;
    }
    if (motionIntentDetour_) {
      motionIntentDetour_.reset();
      ++motionIntentDetourCandidate_;
    } else if (motionIntentReferenceFallback_) {
      motionIntentDetourCandidate_ = 0;
      motionIntentShortDetours_ = true;
    }
    motionIntentAdvancePending_ = false;
    motionIntentReferenceFallback_ = false;
    nextInitRandom_ = false;
  }

  bool acceptReference(const LocalRouteView &route, double nowS) {
    const std::vector<Eigen::Vector3d> path = detail::adaptReferencePath(route, 0.0);
    if (path.empty()) {
      return false;
    }
    endPt_ = path.back();
    std::vector<Eigen::Vector3d> waypoints;
    waypoints.reserve(path.size());
    constexpr double kReferenceSpacing = ScanPlannerParams::kMinReferenceWaypointDistanceM;
    for (const Eigen::Vector3d &waypoint : path) {
      if (waypoints.empty()) {
        waypoints.push_back(waypoint);
        continue;
      }
      const Eigen::Vector3d previous = waypoints.back();
      const double distance = (waypoint - previous).norm();
      if (distance <= 1e-6) {
        continue;
      }
      // Retain every supplied bend and 3D height change at reference spacing so
      // polynomial interpolation does not cut corners before distant turns.
      const int intervals = std::max(1, static_cast<int>(std::ceil(distance / kReferenceSpacing)));
      for (int index = 1; index < intervals; ++index) {
        waypoints.push_back(previous + (waypoint - previous) * index / intervals);
      }
      waypoints.push_back(waypoint);
    }
    if ((waypoints.back() - endPt_).norm() > 1e-6) {
      waypoints.push_back(endPt_);
    }
    if (waypoints.size() < 2U) {
      return false;
    }
    endPt_ = waypoints.back();
    const std::vector<Eigen::Vector3d> referenceWaypoints(waypoints.begin() + 1, waypoints.end());
    if (!manager_->planGlobalTrajWaypoints(
            waypoints.front(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
            referenceWaypoints, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), nowS)) {
      return false;
    }
    referenceWaypoints_ = std::move(waypoints);
    shortenSettledId_ = 0;
    lastShortenCheckS_ = -1.0;
    dynamicHoldTraj_.reset();

    resetMotionIntentDetourSearch();
    endVel_.setZero();
    if (manager_->pp_.motion_intent_) {
      const double distance = (referenceWaypoints_.back() - referenceWaypoints_.front()).norm();
      const double reachable = std::min(
          manager_->pp_.max_vel_,
          std::sqrt(manager_->pp_.max_acc_ * std::max(0.0, distance)));
      const Eigen::Vector3d tail =
          referenceWaypoints_.back() - referenceWaypoints_[referenceWaypoints_.size() - 2];
      endVel_ = tail.squaredNorm() > 1e-12
                    ? Eigen::Vector3d(tail.normalized() * reachable)
                    : Eigen::Vector3d::Zero();
    }
    haveTarget_ = true;
    haveNewTarget_ = true;
    localTargetBlocked_ = false;
    return true;
  }

  bool startSpeedTransition(double nowS, double &transitionEndS) {
    Eigen::Vector3d velocity = odomVel_;
    const auto &previous = manager_->local_data_;
    const double elapsed =
        std::clamp(nowS - previous.start_time_, 0.0, previous.duration_);
    Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
    if (previous.duration_ > 0.0) {
      velocity.z() = previous.velocity_traj_.evaluateDeBoorT3d(elapsed).z();
      acceleration = previous.acceleration_traj_.evaluateDeBoorT3d(elapsed);
      if (acceleration.norm() > manager_->pp_.max_acc_) {
        acceleration.setZero();
      }
    } else {
      velocity.z() = 0.0;
    }
    if (!manager_->decelerate(odomPos_, velocity, acceleration,
                              kSpeedTransitionCruiseS, nowS, transitionEndS)) {
      return false;
    }
    speedTransitionEndS_ = transitionEndS;
    activeDeparture_.reset();
    acknowledgedTrajectoryId_ = 0;
    retainedReplanPosition_.reset();
    shortenSettledId_ = 0;
    trajCreatedS_ = 0.0;
    lastShortenS_ = -1.0;
    lastShortenCheckS_ = -1.0;
    dynamicHoldTraj_.reset();
    referenceReplacementPending_ = true;
    return true;
  }

  bool trajectoryClear(const Grid &grid, const LocalTrajData &trajectory,
                       double beginS, double endS) const {
    const double start = std::max(0.0, beginS);
    if (start >= endS) return true;
    const Grid::BsplineCheckResult result = grid.checkBsplineTrajectory(
        bsplineView(trajectory.position_traj_),
        bsplineView(trajectory.velocity_traj_),
        start, endS, kFsmPeriodS,
        0.0, false, true, -1.0);
    return result.hitKind == Grid::BsplineHitKind::Clear;
  }

  bool hitsTimedPrediction(const Grid &grid,
                           const LocalTrajData &trajectory,
                           double horizonS) const {
    if (grid.predictionCount() == 0U || horizonS <= 0.0) return false;
    const double endS = std::min(trajectory.duration_, horizonS);
    if (endS <= 0.0) return false;
    return grid.bsplinePredictionIntersects(
        bsplineView(trajectory.position_traj_),
        bsplineView(trajectory.velocity_traj_),
        0.0, endS, kFsmPeriodS);
  }

  bool trackingReferenceSeparated(const LocalTrajData &trajectory,
                                  double elapsedS) const {
    // ClosedLoopController tracks planar XY only and cannot actuate Z independently.
    return !executionFrozen_ &&
        (trajectory.position_traj_.evaluateDeBoorT3d(elapsedS).head<2>() -
         odomPos_.head<2>()).norm() >
            std::max(manager_->pp_.ctrl_pt_dist, manager_->grid_map_->getResolution());
  }

  double refDistanceXY(const Eigen::Vector3d &point) const {
    if (referenceWaypoints_.empty()) {
      return 0.0;
    }
    if (referenceWaypoints_.size() == 1U) {
      return (point - referenceWaypoints_.front()).head<2>().norm();
    }
    double bestSq = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i + 1 < referenceWaypoints_.size(); ++i) {
      const Eigen::Vector2d a = referenceWaypoints_[i].head<2>();
      const Eigen::Vector2d b = referenceWaypoints_[i + 1].head<2>();
      const Eigen::Vector2d ab = b - a;
      const double lenSq = ab.squaredNorm();
      const double u = lenSq > 1e-12
                           ? std::clamp((point.head<2>() - a).dot(ab) / lenSq, 0.0, 1.0)
                           : 0.0;
      const Eigen::Vector2d proj = a + u * ab;
      bestSq = std::min(bestSq, (point.head<2>() - proj).squaredNorm());
    }
    return std::sqrt(bestSq);
  }

  double tailDeviationXY(const LocalTrajData &trajectory,
                         double beginS) const {
    if (referenceWaypoints_.empty()) {
      return 0.0;
    }
    const double start = std::clamp(beginS, 0.0, trajectory.duration_);
    double maxDev = 0.0;
    for (double t = start; t < trajectory.duration_; t += 0.20) {
      maxDev = std::max(
          maxDev, refDistanceXY(trajectory.position_traj_.evaluateDeBoorT3d(t)));
    }
    maxDev = std::max(
        maxDev, refDistanceXY(
                    trajectory.position_traj_.evaluateDeBoorT3d(trajectory.duration_)));
    return maxDev;
  }

  bool shortcutCorridorClear(const Eigen::Vector3d &fromPos,
                             const Eigen::Vector3d &targetPos) const {
    if (!manager_->grid_map_ || referenceWaypoints_.size() < 2U) {
      return false;
    }
    std::vector<double> cumArc(referenceWaypoints_.size(), 0.0);
    for (std::size_t i = 1; i < referenceWaypoints_.size(); ++i) {
      cumArc[i] = cumArc[i - 1] + (referenceWaypoints_[i] - referenceWaypoints_[i - 1]).norm();
    }
    const auto project = [&](const Eigen::Vector3d &pt) {
      double bestSq = std::numeric_limits<double>::infinity();
      double bestArc = 0.0;
      Eigen::Vector3d bestPoint = referenceWaypoints_.front();
      std::size_t bestSeg = 0U;
      for (std::size_t i = 0; i + 1 < referenceWaypoints_.size(); ++i) {
        const Eigen::Vector2d a = referenceWaypoints_[i].head<2>();
        const Eigen::Vector2d b = referenceWaypoints_[i + 1].head<2>();
        const Eigen::Vector2d ab = b - a;
        const double lenSq = ab.squaredNorm();
        const double u = lenSq > 1e-12
                             ? std::clamp((pt.head<2>() - a).dot(ab) / lenSq, 0.0, 1.0)
                             : 0.0;
        const Eigen::Vector3d cand =
            referenceWaypoints_[i] + u * (referenceWaypoints_[i + 1] - referenceWaypoints_[i]);
        const double dSq = (pt.head<2>() - cand.head<2>()).squaredNorm();
        if (dSq < bestSq) {
          bestSq = dSq;
          bestArc = cumArc[i] + u * (cumArc[i + 1] - cumArc[i]);
          bestPoint = cand;
          bestSeg = i;
        }
      }
      return std::tuple<double, Eigen::Vector3d, std::size_t>{bestArc, bestPoint, bestSeg};
    };
    const auto pointAtArc = [&](double arc) {
      const double clamped = std::clamp(arc, 0.0, cumArc.back());
      for (std::size_t i = 0; i + 1 < referenceWaypoints_.size(); ++i) {
        if (clamped <= cumArc[i + 1] + 1e-9 || i + 2 == referenceWaypoints_.size()) {
          const double segLen = std::max(1e-9, cumArc[i + 1] - cumArc[i]);
          const double u = std::clamp((clamped - cumArc[i]) / segLen, 0.0, 1.0);
          return (referenceWaypoints_[i] +
                  u * (referenceWaypoints_[i + 1] - referenceWaypoints_[i]))
              .eval();
        }
      }
      return referenceWaypoints_.back();
    };

    const auto [fromArc, projFrom, fromSeg] = project(fromPos);
    const auto [targetArc, projTarget, targetSeg] = project(targetPos);
    (void)projTarget;
    if (targetArc <= fromArc + noReplanThreshold()) {
      return false;
    }

    std::vector<Eigen::Vector3d> corridor;
    corridor.reserve(referenceWaypoints_.size() + 3U);
    corridor.push_back(fromPos);
    double cursorArc = fromArc;
    const double lateralOffset = (fromPos - projFrom).head<2>().norm();
    if (lateralOffset > 0.15) {
      cursorArc = std::min(
          targetArc, fromArc + std::min(targetArc - fromArc, std::max(0.50, lateralOffset * 1.5)));
      corridor.push_back(pointAtArc(cursorArc));
    } else if ((projFrom - fromPos).norm() > 1e-3) {
      corridor.push_back(projFrom);
    }
    for (std::size_t i = fromSeg + 1; i <= targetSeg && i < referenceWaypoints_.size(); ++i) {
      if (cumArc[i] > cursorArc + 1e-3 && cumArc[i] < targetArc - 1e-3 &&
          (referenceWaypoints_[i] - corridor.back()).norm() > 1e-3) {
        corridor.push_back(referenceWaypoints_[i]);
      }
    }
    if ((targetPos - corridor.back()).norm() > 1e-3) {
      corridor.push_back(targetPos);
    }

    const double nominalSpeed = std::max(0.25, manager_->pp_.max_vel_);
    double elapsedS = 0.0;
    std::optional<double> heading;
    for (std::size_t i = 0; i + 1 < corridor.size(); ++i) {
      const Eigen::Vector3d a = corridor[i];
      const Eigen::Vector3d b = corridor[i + 1];
      const double dist = (b - a).norm();
      if (dist <= 1e-6) {
        continue;
      }
      const Eigen::Vector3d vel = (b - a) / dist * nominalSpeed;
      const int steps = std::max(1, static_cast<int>(std::ceil(dist / 0.15)));
      for (int s = 0; s < steps; ++s) {
        const Eigen::Vector3d p0 = a + (b - a) * (static_cast<double>(s) / steps);
        const Eigen::Vector3d p1 = a + (b - a) * (static_cast<double>(s + 1) / steps);
        const double stepDt = (p1 - p0).norm() / nominalSpeed;
        if (manager_->grid_map_->getTimedTrajectoryOccupancy(
                p0, vel, p1, vel, elapsedS, elapsedS + stepDt, &heading) != 0) {
          return false;
        }
        elapsedS += stepDt;
      }
    }
    return true;
  }

  bool shortenCooldownReady(double nowS) const {
    return nowS - trajCreatedS_ >= kShortenPeriodS &&
           (lastShortenS_ < 0.0 ||
            nowS - lastShortenS_ >= kShortenPeriodS) &&
           (lastShortenCheckS_ < 0.0 ||
            nowS - lastShortenCheckS_ >= kShortenPeriodS);
  }

  bool canShortenDetour(const LocalTrajData &trajectory,
                        double currentTime) const {
    if (manager_->pp_.motion_intent_ || !manager_->grid_map_ ||
        referenceWaypoints_.size() < 2U ||
        trajectory.traj_id_ == shortenSettledId_ ||
        currentTime >= trajectory.duration_ - kFsmPeriodS) {
      return false;
    }
    if (tailDeviationXY(trajectory, currentTime) <= kShortenDevM) {
      return false;
    }
    const Eigen::Vector3d fromPos = trajectory.position_traj_.evaluateDeBoorT3d(currentTime);
    const Eigen::Vector3d targetPos =
        trajectory.position_traj_.evaluateDeBoorT3d(trajectory.duration_);
    return shortcutCorridorClear(fromPos, targetPos);
  }

  bool checkShortenDetour(const LocalTrajData &trajectory,
                          double currentTime, double nowS) {
    lastShortenCheckS_ = nowS;
    return canShortenDetour(trajectory, currentTime);
  }

  bool preferExecutingTail(const Grid &grid, const LocalTrajData &previous,
                           double nowS) const {
    if (referenceReplacementPending_ || executionFrozen_ || localTargetBlocked_ ||
        manager_->pp_.motion_intent_ || !manager_->grid_map_) {
      return false;
    }
    const double currentTime = std::max(0.0, nowS - previous.start_time_);
    if (currentTime >= previous.duration_ - kFsmPeriodS) {
      return false;
    }
    const Eigen::Vector3d endpoint =
        previous.position_traj_.evaluateDeBoorT3d(previous.duration_);
    const Eigen::Vector3d terminalVelocity =
        previous.velocity_traj_.evaluateDeBoorT3d(previous.duration_);
    if ((endpoint - localTargetPt_).norm() > 1e-2 ||
        (terminalVelocity - localTargetVel_).norm() > 1e-2) {
      return false;
    }
    const Eigen::Vector3d position = previous.position_traj_.evaluateDeBoorT3d(currentTime);
    if ((position - odomPos_).norm() > replanThreshold() ||
        manager_->grid_map_->getInflateOccupancySegment(
            odomPos_, odomYaw_, position, odomYaw_) != 0) {
      return false;
    }
    return trajectoryClear(grid, previous, currentTime, previous.duration_);
  }

  bool shouldReplanExecuting(const LocalTrajData &info, double currentTime,
                             double nowS, bool &shortenVerified) {
    shortenVerified = false;
    const Eigen::Vector3d position = info.position_traj_.evaluateDeBoorT3d(currentTime);
    const Eigen::Vector3d trajectoryEnd =
        info.position_traj_.evaluateDeBoorT3d(info.duration_);
    const bool temporarySegment =
        (endPt_ - trajectoryEnd).norm() > noReplanThreshold();
    double distanceThreshold = replanThreshold();
    if (manager_->pp_.motion_intent_) {
      // Keep tracking a short detour's tail until observed arrival or completion.
      if (motionIntentDetour_ &&
          (*motionIntentDetour_ - position).head<2>().norm() < 0.2 &&
          (*motionIntentDetour_ - odomPos_).head<2>().norm() > noReplanThreshold()) {
        return false;
      }
      const double segmentLength = (trajectoryEnd - info.start_pos_).norm();
      if (temporarySegment) {
        distanceThreshold = std::min(
            replanThreshold(),
            std::max(noReplanThreshold(), 0.5 * segmentLength));
      }
    }
    const bool prepareContinuation = !manager_->pp_.motion_intent_ &&
        !executionFrozen_ && temporarySegment && !retainedReplanPosition_ &&
        info.duration_ - currentTime <= 2.0 * kCollisionPeriodS + 3.0 * kFsmPeriodS;
    const bool trackingLag =
        trackingReferenceSeparated(info, currentTime) &&
        (endPt_ - odomPos_).norm() > noReplanThreshold();
    const bool distanceReplan =
        (endPt_ - position).norm() >= noReplanThreshold() &&
        (retainedReplanPosition_.value_or(info.start_pos_) - position).norm() >=
            distanceThreshold;
    if (prepareContinuation || trackingLag || distanceReplan) {
      return true;
    }
    if (!manager_->pp_.motion_intent_ &&
        (endPt_ - position).norm() >= noReplanThreshold() &&
        shortenCooldownReady(nowS) &&
        checkShortenDetour(info, currentTime, nowS)) {
      shortenVerified = true;
      return true;
    }
    return false;
  }

  bool planFreshFromOdometry(const Grid &grid, double nowS, double maxLinearSpeedMps) {
    startPt_ = odomPos_;
    startVel_ = (!manager_->pp_.motion_intent_ && odomVel_.norm() < 0.1)
                    ? Eigen::Vector3d::Zero()
                    : odomVel_;
    startAcc_.setZero();

    const bool success = callReboundReplan(true, nextInitRandom_, nowS);
    if (success) {
      nextInitRandom_ = false;
      referenceReplacementPending_ = false;
      speedTransitionEndS_ = 0.0;
      trajCreatedS_ = nowS;
      lastShortenCheckS_ = -1.0;
      adoptManagerTrajectory(grid, maxLinearSpeedMps);
      return true;
    }
    nextInitRandom_ = true;
    return false;
  }

  bool replanFromMeasured(const Grid &grid, double nowS, bool fromCollisionCheck,
                          double maxLinearSpeedMps, bool &producedNewTrajectory,
                          bool shortenVerified = false) {
    LocalTrajData &info = manager_->local_data_;
    const double currentTime =
        std::clamp(nowS - info.start_time_, 0.0, info.duration_);

    // Always bind the measured start state BEFORE target selection and tail checks.
    startPt_ = odomPos_;
    startVel_ = odomVel_;
    startAcc_.setZero();

    const bool onExecutingSpline = !executionFrozen_ && info.traj_id_ > 0 &&
        currentTime < info.duration_ - 1e-2 &&
        !trackingReferenceSeparated(info, currentTime);

    const bool tailSafe = !fromCollisionCheck && onExecutingSpline &&
        selectLocalTarget() &&
        preferExecutingTail(grid, info, manager_->currentTimeS(nowS));
    const bool allowDetourShorten =
        !fromCollisionCheck && (tailSafe || executionFrozen_) &&
        (shortenVerified ||
         (shortenCooldownReady(nowS) &&
          checkShortenDetour(info, currentTime, nowS)));
    const double oldTailDeviation = allowDetourShorten
        ? tailDeviationXY(info, currentTime)
        : 0.0;
    if (tailSafe && !allowDetourShorten) {
      retainedReplanPosition_ = info.position_traj_.evaluateDeBoorT3d(currentTime);
      producedNewTrajectory = false;
      return true;
    }

    const bool preserveBoundary = manager_->pp_.preserve_boundary_;
    manager_->pp_.preserve_boundary_ = true;
    bool success = false;
    bool usedSplineBoundary = false;
    if (onExecutingSpline && !referenceReplacementPending_ && !manager_->pp_.motion_intent_) {
      // Preserve smooth C2 position/velocity/acceleration on the executing
      // spline while tracking stays within one control-point spacing.
      startPt_ = info.position_traj_.evaluateDeBoorT3d(currentTime);
      startVel_ = info.velocity_traj_.evaluateDeBoorT3d(currentTime);
      if (allowDetourShorten) {
        startAcc_.setZero();
      } else {
        startAcc_ = info.acceleration_traj_.evaluateDeBoorT3d(currentTime);
      }
      if (startAcc_.norm() > manager_->pp_.max_acc_) {
        startAcc_.setZero();
      }
      success = callReboundReplan(true, false, nowS);
      if (!success && !localTargetBlocked_) {
        success = callReboundReplan(true, true, nowS);
      }
      usedSplineBoundary = success;
    }
    if (!success) {
      startPt_ = odomPos_;
      startVel_ = (executionFrozen_ && !manager_->pp_.motion_intent_ &&
                   odomVel_.norm() < 0.1)
                      ? Eigen::Vector3d::Zero()
                      : odomVel_;
      startAcc_.setZero();
      success = callReboundReplan(true, false, nowS);
      if (!success && !localTargetBlocked_) {
        success = callReboundReplan(true, true, nowS);
      }
    }
    manager_->pp_.preserve_boundary_ = preserveBoundary;
    if (success) {
      info.start_time_ = usedSplineBoundary ? nowS : manager_->currentTimeS(nowS);
      referenceReplacementPending_ = false;
      speedTransitionEndS_ = 0.0;
      nextInitRandom_ = false;
      trajCreatedS_ = nowS;
      lastShortenCheckS_ = -1.0;
      if (allowDetourShorten) {
        lastShortenS_ = nowS;
      }
      if (allowDetourShorten &&
          tailDeviationXY(info, 0.0) >= oldTailDeviation - 0.08) {
        shortenSettledId_ = info.traj_id_;
      } else {
        shortenSettledId_ = 0;
      }
      adoptManagerTrajectory(grid, maxLinearSpeedMps);
      producedNewTrajectory = true;
    } else if (allowDetourShorten) {
      lastShortenS_ = nowS;
      if (!executionFrozen_) {
        retainedReplanPosition_ = info.position_traj_.evaluateDeBoorT3d(currentTime);
      }
      producedNewTrajectory = false;
      return true;
    }
    return success;
  }

  CollisionCheckOutcome runFutureCollisionCheck(const Grid &grid, double nowS,
                                                double maxLinearSpeedMps) {
    CollisionCheckOutcome outcome;
    LocalTrajData &info = manager_->local_data_;
    if (localTargetBlocked_ || !haveTarget_ || !active_ ||
        info.start_time_ < 1e-5 || !manager_->grid_map_) {
      return outcome;
    }

    if (activeDeparture_) {
      const double dx = odomPos_.x() - activeDeparture_->origin.x;
      const double dy = odomPos_.y() - activeDeparture_->origin.y;
      if (activeDeparture_->trajectoryId != info.traj_id_ ||
          dx * dx + dy * dy > activeDeparture_->maxDistanceM * activeDeparture_->maxDistanceM) {
        activeDeparture_.reset();
      }
    }

    const double currentTime = nowS - info.start_time_;
    const double twoThirdsTime = info.duration_ * 2.0 / 3.0;
    const double oldEnd = info.duration_;
    const double startTime = std::max(0.0, currentTime);
    const double maxDepartureOffset =
        std::max(manager_->pp_.ctrl_pt_dist, manager_->grid_map_->getResolution());
    Grid::ClearanceDeparture departure;
    const bool hasSpan = startTime < oldEnd;
    if (hasSpan) {
      const Eigen::Vector3d position = info.position_traj_.evaluateDeBoorT3d(startTime);
      departure.canStart = (position - odomPos_).norm() <= maxDepartureOffset;
    }
    if (departure.canStart) {
      const Eigen::Vector3d previewDir = info.position_traj_.headingDirection(
          startTime, info.velocity_traj_, std::max(0.0, params_.scan.headingPreviewTimeS));
      if (previewDir.head<2>().squaredNorm() > 0.0) {
        departure.previewYaw = std::atan2(previewDir.y(), previewDir.x());
      }
      if (activeDeparture_) {
        departure.origin = activeDeparture_->origin;
        departure.currentYaw = odomYaw_;
        departure.minClearanceM = activeDeparture_->minClearanceM;
        departure.maxDistanceM = activeDeparture_->maxDistanceM;
        departure.started = true;
      }
    }
    if (hasSpan) {
      const Grid::BsplineCheckResult result = grid.checkBsplineTrajectory(
          bsplineView(info.position_traj_),
          bsplineView(info.velocity_traj_),
          startTime, oldEnd, kFsmPeriodS,
          twoThirdsTime, currentTime < twoThirdsTime,
          true, kEmergencyTimeS, &departure);
      if (result.hitKind == Grid::BsplineHitKind::Dynamic) {
        if (odomVel_.allFinite() && odomVel_.norm() < 0.1 &&
            (odomPos_ - info.start_pos_).norm() <= 0.10) {
          dynamicHoldTraj_ = info;
        }
        outcome.collisionDetected = true;
        (void)manager_->EmergencyStop(odomPos_, nowS);
        outcome.emergencyStop = true;
        return outcome;
      }
      if (result.hitKind != Grid::BsplineHitKind::Clear) {
        outcome.collisionDetected = true;
        bool replanned = false;
        if (replanFromMeasured(grid, nowS, true, maxLinearSpeedMps, replanned)) {
          // Rebound optimizes against static occupancy only; reject a replacement
          // spline that still hits timed predictions within kEmergencyTimeS.
          if (hitsTimedPrediction(grid, info, kEmergencyTimeS)) {
            (void)manager_->EmergencyStop(odomPos_, nowS);
            outcome.emergencyStop = true;
          } else {
            outcome.replanned = replanned;
          }
        } else if (result.hitTimeS - currentTime < kEmergencyTimeS) {
          (void)manager_->EmergencyStop(odomPos_, nowS);
          outcome.emergencyStop = true;
        } else if (executionFrozen_ &&
                   (!odomVel_.allFinite() || odomVel_.norm() < 0.1)) {
          // Never hold or unfreeze into a known static wall collision from rest.
          abandonTrajectory();
          initializationFailed_ = true;
          outcome.abandoned = true;
        }
        return outcome;
      }
    }
    if (departure.active) {
      outcome.collisionDetected = true;
      bool replanned = false;
      if (replanFromMeasured(grid, nowS, true, maxLinearSpeedMps, replanned)) {
        if (hitsTimedPrediction(grid, info, kEmergencyTimeS)) {
          (void)manager_->EmergencyStop(odomPos_, nowS);
          outcome.emergencyStop = true;
        } else {
          outcome.replanned = replanned;
        }
      } else {
        (void)manager_->EmergencyStop(odomPos_, nowS);
        outcome.emergencyStop = true;
      }
    }
    return outcome;
  }

  bool callReboundReplan(bool usePolyInit, bool randomPolyTraj, double nowS) {
    const Eigen::Vector3d previousLocalTarget = localTargetPt_;
    if (!selectLocalTarget()) {
      resetMotionIntentDetourSearch();
      return false;
    }
    const bool motionIntentTargetChanged = manager_->pp_.motion_intent_ &&
        (localTargetPt_ - previousLocalTarget).norm() > 1e-6;
    const bool freshMotionIntentTarget = manager_->pp_.motion_intent_ &&
        (haveNewTarget_ || motionIntentTargetChanged);
    const bool reboundRandomPolyTraj =
        freshMotionIntentTarget ? false : randomPolyTraj;
    const bool success = manager_->reboundReplan(
        startPt_, startVel_, startAcc_, localTargetPt_, localTargetVel_,
        haveNewTarget_ || usePolyInit || freshMotionIntentTarget,
        reboundRandomPolyTraj, nowS, localReferenceInterval_);
    haveNewTarget_ = false;
    if (success) {
      retainedReplanPosition_.reset();
      motionIntentAdvancePending_ = false;
      if (motionIntentReferenceFallback_) {
        resetMotionIntentDetourSearch();
      }
    } else if (reboundRandomPolyTraj && manager_->pp_.motion_intent_ &&
               (motionIntentDetour_ || motionIntentReferenceFallback_)) {
      motionIntentAdvancePending_ = true;
    }
    return success;
  }

  double estimateYawFromSegment(const Eigen::Vector3d &from,
                                const Eigen::Vector3d &to) const {
    const Eigen::Vector2d difference(to.x() - from.x(), to.y() - from.y());
    if (difference.squaredNorm() < 1e-8) {
      return odomYaw_;
    }
    return std::atan2(difference.y(), difference.x());
  }

  double referenceYawAt(double time, const Eigen::Vector3d &point,
                        double timeStep) const {
    const Eigen::Vector3d vel = manager_->global_data_.getVelocity(time);
    if (vel.head<2>().squaredNorm() > 1e-8) {
      return std::atan2(vel.y(), vel.x());
    }
    const double backTime = std::max(0.0, time - std::max(timeStep, 0.05));
    if (time - backTime > 1e-6) {
      const Eigen::Vector3d prev = manager_->global_data_.getPosition(backTime);
      const Eigen::Vector2d diff = (point - prev).head<2>();
      if (diff.squaredNorm() > 1e-8) {
        return std::atan2(diff.y(), diff.x());
      }
    }
    return estimateYawFromSegment(odomPos_, point);
  }

  bool selectLocalTarget() {
    localReferenceInterval_.reset();
    const double maxVelocity = manager_->pp_.max_vel_;
    const double maxAcceleration = manager_->pp_.max_acc_;
    const double duration = manager_->global_data_.global_duration_;
    double timeStep = maxVelocity > 1e-6
                          ? std::min(planningHorizon() / 20.0,
                                     manager_->grid_map_->getResolution()) /
                                maxVelocity
                          : 0.01;
    timeStep = std::max(timeStep, 0.01);

    double projectionTime = 0.0;
    double minimumDistanceToStart = 9999.0;
    for (double time = 0.0; time < duration; time += timeStep) {
      const Eigen::Vector3d position = manager_->global_data_.getPosition(time);
      const double distanceToStart = (position - startPt_).norm();
      if (distanceToStart < minimumDistanceToStart) {
        minimumDistanceToStart = distanceToStart;
        projectionTime = time;
      }
    }

    double targetTime = duration;
    double totalDistance = 0.0;
    Eigen::Vector3d previousPosition = manager_->global_data_.getPosition(projectionTime);
    localTargetPt_ = endPt_;
    for (double time = projectionTime; time < duration; time += timeStep) {
      const Eigen::Vector3d position = manager_->global_data_.getPosition(time);
      totalDistance += (position - previousPosition).norm();
      if (totalDistance >= planningHorizon()) {
        localTargetPt_ = position;
        targetTime = time;
        break;
      }
      previousPosition = position;
    }

    const auto targetOccupancy = [&](const Eigen::Vector3d &point, double time) {
      const double yaw = lastBody_ ? referenceYawAt(time, point, timeStep)
                                   : estimateYawFromSegment(odomPos_, point);
      return manager_->grid_map_->getInflateOccupancy(point, yaw);
    };
    const auto usableTarget = [&](const Eigen::Vector3d &point, double time) {
      const double minimumProgress = manager_->pp_.motion_intent_ ? 0.2 : 1e-3;
      const bool finalApproach = manager_->pp_.motion_intent_ &&
                                 (point - endPt_).norm() < 1e-6;
      return time >= projectionTime &&
             ((point - startPt_).norm() >= minimumProgress || finalApproach) &&
             targetOccupancy(point, time) == 0;
    };
    const bool referenceClear = usableTarget(localTargetPt_, targetTime) &&
        (!manager_->pp_.motion_intent_ ||
         manager_->grid_map_->getInflateOccupancySegment(
             startPt_, odomYaw_, localTargetPt_, odomYaw_) == 0);
    if (referenceClear) {
      resetMotionIntentDetourSearch();
    }
    if (motionIntentDetour_) {
      if (!referenceClear &&
          (*motionIntentDetour_ - odomPos_).head<2>().norm() > noReplanThreshold() &&
          usableMotionIntentDetour(*motionIntentDetour_, 0.0)) {
        localTargetPt_ = *motionIntentDetour_;
        localTargetVel_.setZero();
        localTargetReady_ = true;
        localTargetBlocked_ = false;
        motionIntentReferenceFallback_ = false;
        return true;
      }
      resetMotionIntentDetourSearch();
    }
    if (!referenceClear && selectMotionIntentDetour()) {
      localTargetPt_ = *motionIntentDetour_;
      localTargetVel_.setZero();
      localTargetReady_ = true;
      localTargetBlocked_ = false;
      motionIntentReferenceFallback_ = false;
      return true;
    }
    motionIntentReferenceFallback_ = !referenceClear && manager_->pp_.motion_intent_;
    const bool truncatedAtObstacle = !usableTarget(localTargetPt_, targetTime);
    if (truncatedAtObstacle) {
      bool foundFreeTarget = false;
      double adjustedTime = targetTime;
      for (double delta = 0.0; delta <= duration; delta += timeStep) {
        const double forwardTime = targetTime + delta;
        if (forwardTime <= duration) {
          const Eigen::Vector3d point = manager_->global_data_.getPosition(forwardTime);
          if (usableTarget(point, forwardTime)) {
            localTargetPt_ = point;
            adjustedTime = forwardTime;
            foundFreeTarget = true;
            break;
          }
        }
        const double backwardTime = targetTime - delta;
        if (backwardTime >= std::max(0.0, projectionTime)) {
          const Eigen::Vector3d point = manager_->global_data_.getPosition(backwardTime);
          if (usableTarget(point, backwardTime)) {
            localTargetPt_ = point;
            adjustedTime = backwardTime;
            foundFreeTarget = true;
            break;
          }
        }
      }
      if (foundFreeTarget) {
        targetTime = adjustedTime;
      } else {
        motionIntentShortDetours_ = true;
        if (selectMotionIntentDetour()) {
          localTargetPt_ = *motionIntentDetour_;
          localTargetVel_.setZero();
          localTargetReady_ = true;
          localTargetBlocked_ = false;
          motionIntentReferenceFallback_ = false;
          return true;
        }
        localTargetReady_ = false;
        localTargetBlocked_ = true;
        resetMotionIntentDetourSearch();
        return false;
      }
    }

    localTargetReady_ = true;
    localTargetBlocked_ = false;
    manager_->global_data_.last_progress_time_ = targetTime;
    if (!manager_->pp_.motion_intent_) {
      localReferenceInterval_ = std::make_pair(projectionTime, targetTime);
    }

    if (truncatedAtObstacle) {
      localTargetVel_.setZero();
    } else if (manager_->pp_.motion_intent_ && referenceClear) {
      const Eigen::Vector3d tangent = manager_->global_data_.getVelocity(targetTime);
      const Eigen::Vector3d dir = tangent.squaredNorm() > 1e-12
                                      ? Eigen::Vector3d(tangent.normalized())
                                      : (endVel_.squaredNorm() > 1e-12
                                             ? Eigen::Vector3d(endVel_.normalized())
                                             : Eigen::Vector3d::Zero());
      const double forwardStartSpeed = std::max(0.0, startVel_.dot(dir));
      const double distance = (localTargetPt_ - startPt_).norm();
      const double reachableSpeed = std::min(
          maxVelocity,
          std::sqrt(forwardStartSpeed * forwardStartSpeed + maxAcceleration * distance));
      localTargetVel_ = dir * reachableSpeed;
    } else if ((endPt_ - localTargetPt_).norm() <
               maxVelocity * maxVelocity / (2.0 * maxAcceleration)) {
      localTargetVel_.setZero();
    } else {
      localTargetVel_ = manager_->global_data_.getVelocity(targetTime);
      if (localTargetVel_.norm() > maxVelocity) {
        localTargetVel_ = localTargetVel_.normalized() * maxVelocity;
      }
    }
    localTargetVel_ /= std::max(1.0, manager_->pp_.speedRatio(localTargetVel_));
    return true;
  }

  bool usableMotionIntentDetour(const Eigen::Vector3d &point,
                                double minimumDistance = 0.2) const {
    if (!manager_->pp_.motion_intent_ || !motionIntentMaxDeviationRad_ ||
        *motionIntentMaxDeviationRad_ <= 0.0) {
      return false;
    }
    const Eigen::Vector2d direction =
        (endPt_ - manager_->global_data_.getPosition(0.0)).head<2>();
    const Eigen::Vector2d offset = (point - startPt_).head<2>();
    if (direction.squaredNorm() < 1e-8 || offset.norm() + 1e-9 < minimumDistance ||
        offset.norm() > planningHorizon() + 1e-6) {
      return false;
    }
    const double angle = std::abs(std::atan2(
        direction.x() * offset.y() - direction.y() * offset.x(), direction.dot(offset)));
    if (angle > *motionIntentMaxDeviationRad_ + 1e-6) {
      return false;
    }
    return manager_->grid_map_->getInflateOccupancySegment(
               startPt_, odomYaw_, point, odomYaw_) == 0;
  }

  bool selectMotionIntentDetour() {
    if (!manager_->pp_.motion_intent_ || !motionIntentMaxDeviationRad_ ||
        *motionIntentMaxDeviationRad_ <= 0.0) {
      return false;
    }
    const Eigen::Vector2d direction =
        (endPt_ - manager_->global_data_.getPosition(0.0)).head<2>();
    if (direction.squaredNorm() < 1e-8) {
      return false;
    }
    const double heading = std::atan2(direction.y(), direction.x());
    const double maxAngle = *motionIntentMaxDeviationRad_;
    const int angleSteps = static_cast<int>(std::ceil(maxAngle / (M_PI / 6.0)));
    constexpr double kMinimumDistance = ScanPlannerParams::kMinReferenceWaypointDistanceM;
    std::size_t candidate = 0;
    const auto trySideCandidates = [&](double distance) {
      for (int step = 1; step <= angleSteps; ++step) {
        for (const double side : {1.0, -1.0}) {
          const double yaw = heading + side * maxAngle * step / angleSteps;
          const Eigen::Vector3d point =
              startPt_ + Eigen::Vector3d(distance * std::cos(yaw), distance * std::sin(yaw), 0.0);
          const std::size_t slot = candidate++;
          if (slot < motionIntentDetourCandidate_) continue;
          if (usableMotionIntentDetour(point)) {
            motionIntentDetourCandidate_ = slot;
            motionIntentDetour_ = point;
            return true;
          }
        }
      }
      return false;
    };

    for (double distance = planningHorizon(); distance >= kMinimumDistance;
         distance = std::max(kMinimumDistance, distance * 0.5)) {
      const Eigen::Vector3d point =
          startPt_ + Eigen::Vector3d(distance * std::cos(heading),
                                     distance * std::sin(heading), 0.0);
      const std::size_t slot = candidate++;
      if (slot >= motionIntentDetourCandidate_ && usableMotionIntentDetour(point)) {
        motionIntentDetourCandidate_ = slot;
        motionIntentDetour_ = point;
        return true;
      }
      if (distance == kMinimumDistance) break;
    }
    for (double distance = planningHorizon(); distance >= kMinimumDistance;
         distance = std::max(kMinimumDistance, distance * 0.5)) {
      if (trySideCandidates(distance)) return true;
      if (distance == kMinimumDistance) break;
    }
    if (!motionIntentShortDetours_) return false;
    for (const double distance : {0.4, 0.3, 0.2}) {
      if (trySideCandidates(distance)) return true;
    }
    return false;
  }

  void resetMotionIntentDetourSearch() {
    motionIntentDetour_.reset();
    motionIntentDetourCandidate_ = 0;
    motionIntentAdvancePending_ = false;
    motionIntentReferenceFallback_ = false;
    motionIntentShortDetours_ = false;
  }

  void recordAttempt(const LocalPlanRequest &input, const LocalRouteView &) {
    const auto &attempt = manager_->reboundDebug();
    if (!attempt.attempted || attempt.attemptId == lastObservedAttemptId_)
      return;
    lastObservedAttemptId_ = attempt.attemptId;
    lastAttempt_ = attemptDiagnostics(attempt);
    lastAttempt_.timestampS = input.clock.timestampS;

    if (attempt.success) {
      lastCollisionEvidence_.reset();
      return;
    }
    lastCollisionEvidence_ = measuredCollisionEvidence(input, lastAttempt_, params_.scan);
  }

  bool referenceIdentityChanged(const LocalPlanRequest &input,
                                const LocalRouteView &route) const {
    return !referenceInitialized_ ||
           lastFrameEpoch_ != input.identity.frameEpoch ||
           lastRouteGeneration_ != route.generation ||
           lastBodyHeading_ != input.bodyHeading ||
           lastBody_ != input.body ||
           lastSupportHeightM_.has_value() != input.supportHeightM.has_value() ||
           lastSupportHeightToleranceM_.has_value() != input.supportHeightToleranceM.has_value() ||
           !sameIntent(lastIntent_, input.intent());
  }

  void rememberReference(const LocalPlanRequest &input,
                         const LocalRouteView &route) {
    referenceInitialized_ = true;
    lastFrameEpoch_ = input.identity.frameEpoch;
    lastRouteGeneration_ = route.generation;
    lastBodyHeading_ = input.bodyHeading;
    lastBody_ = input.body;
    lastSupportHeightM_ = input.supportHeightM;
    lastSupportHeightToleranceM_ = input.supportHeightToleranceM;
    lastIntent_ = input.intent() == nullptr
                      ? std::nullopt
                      : std::optional<LocalMotionIntent>{*input.intent()};
  }

  void finishDebug(std::chrono::steady_clock::time_point started) {
    debug_.planningTimeMs = elapsedMs(started);
  }

  static double elapsedMs(std::chrono::steady_clock::time_point started) {
    return std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now() - started)
        .count();
  }

  struct GridCacheKey {
    const std::uint8_t *inflatedBits{nullptr};
    std::size_t inflatedBytes{0U};
    std::shared_ptr<const std::vector<std::uint8_t>> inflatedStorage{};
    std::shared_ptr<const std::vector<std::uint8_t>> measuredOccupiedStorage{};
    std::shared_ptr<const lingtu::nav::collision::Terrain> terrain{};
    std::shared_ptr<const lingtu::nav::collision::Body> body{};
    std::shared_ptr<const std::vector<lingtu::maps::NoGoRegion>> noGoRegions{};
    int sizeX{0};
    int sizeY{0};
    int sizeZ{0};
    double resolution{0.0};
    Vec3 aabbMin{};
    Vec3 aabbMax{};
    Vec3 gridFromPlanningTranslation{};
    double gridFromPlanningYaw{0.0};
    std::uint64_t resetEpoch{0};
    std::uint64_t observationSequence{0};
    std::uint64_t generation{0};
    bool hasIntent{false};
    std::optional<double> bodyHeading{};
    double fixedHeadingRobotYaw{0.0};
  };

  static bool sameMapPolicy(const GridCacheKey &cached,
                            const LocalPlanRequest &input) noexcept {
    const LocalCollisionMapView &c = input.environment.collision;
    return cached.inflatedBits == c.inflatedBits &&
           cached.inflatedBytes == c.inflatedBytes &&
           cached.inflatedStorage.get() == c.inflatedStorage.get() &&
           cached.measuredOccupiedStorage.get() == c.measuredOccupiedStorage.get() &&
           cached.terrain.get() == c.terrain.get() &&
           cached.sizeX == c.sizeX && cached.sizeY == c.sizeY && cached.sizeZ == c.sizeZ &&
           cached.resolution == c.resolution &&
           sameVec3(cached.aabbMin, c.aabbMin) &&
           sameVec3(cached.aabbMax, c.aabbMax) &&
           sameVec3(cached.gridFromPlanningTranslation, c.gridFromPlanningTranslation) &&
           cached.gridFromPlanningYaw == c.gridFromPlanningYaw &&
           cached.resetEpoch == c.resetEpoch &&
           cached.observationSequence == c.observationSequence &&
           cached.generation == c.generation &&
           sameNoGo(cached.noGoRegions, input.environment.no_go_regions);
  }

  static bool matchesGridCache(const GridCacheKey &cached,
                               const LocalPlanRequest &input) noexcept {
    const bool hasIntent = input.intent() != nullptr;
    return sameMapPolicy(cached, input) &&
           cached.body.get() == input.body.get() &&
           cached.hasIntent == hasIntent &&
           cached.bodyHeading == input.bodyHeading &&
           (!(hasIntent || input.bodyHeading.has_value()) ||
            cached.fixedHeadingRobotYaw == input.robot.pose.yaw);
  }

  void captureGridCacheKey(const LocalPlanRequest &input) {
    const LocalCollisionMapView &c = input.environment.collision;
    const bool hasIntent = input.intent() != nullptr;
    cachedGridKey_.inflatedBits = c.inflatedBits;
    cachedGridKey_.inflatedBytes = c.inflatedBytes;
    cachedGridKey_.inflatedStorage = c.inflatedStorage;
    cachedGridKey_.measuredOccupiedStorage = c.measuredOccupiedStorage;
    cachedGridKey_.terrain = c.terrain;
    cachedGridKey_.body = input.body;
    cachedGridKey_.noGoRegions = input.environment.no_go_regions;
    cachedGridKey_.sizeX = c.sizeX;
    cachedGridKey_.sizeY = c.sizeY;
    cachedGridKey_.sizeZ = c.sizeZ;
    cachedGridKey_.resolution = c.resolution;
    cachedGridKey_.aabbMin = c.aabbMin;
    cachedGridKey_.aabbMax = c.aabbMax;
    cachedGridKey_.gridFromPlanningTranslation = c.gridFromPlanningTranslation;
    cachedGridKey_.gridFromPlanningYaw = c.gridFromPlanningYaw;
    cachedGridKey_.resetEpoch = c.resetEpoch;
    cachedGridKey_.observationSequence = c.observationSequence;
    cachedGridKey_.generation = c.generation;
    cachedGridKey_.hasIntent = hasIntent;
    cachedGridKey_.bodyHeading = input.bodyHeading;
    cachedGridKey_.fixedHeadingRobotYaw =
        (hasIntent || input.bodyHeading.has_value()) ? input.robot.pose.yaw : 0.0;
  }

  bool canCacheGrid(const LocalPlanRequest &input) const noexcept {
    const LocalCollisionMapView &c = input.environment.collision;
    const bool hasOwnedInflated =
        c.inflatedStorage != nullptr &&
        c.inflatedStorage->data() == c.inflatedBits &&
        c.inflatedStorage->size() == c.inflatedBytes;
    if (c.inflatedBits != nullptr && c.inflatedBytes > 0U && !hasOwnedInflated) {
      return false;
    }
    return (!params_.checkObstacle && input.body == nullptr) || hasOwnedInflated;
  }

  const Grid &obtainGrid(const LocalPlanRequest &input,
                         std::optional<Grid> &transientGrid,
                         bool &mapChanged) {
    if (!canCacheGrid(input)) {
      cachedGrid_.reset();
      cachedGridKey_ = {};
      mapChanged = true;
      auto planningInput = input;
      planningInput.observedBody.reset();
      transientGrid.emplace(params_, planningInput);
      return *transientGrid;
    }
    mapChanged = !cachedGrid_ || !cachedGrid_->valid() ||
                 !sameMapPolicy(cachedGridKey_, input);
    if (cachedGrid_ && cachedGrid_->valid() &&
        matchesGridCache(cachedGridKey_, input) &&
        cachedGrid_->updateDynamicState(params_, input)) {
      return *cachedGrid_;
    }
    auto planningInput = input;
    planningInput.observedBody.reset();
    cachedGrid_.emplace(params_, planningInput);
    if (cachedGrid_->valid()) {
      captureGridCacheKey(planningInput);
    } else {
      cachedGridKey_ = {};
    }
    return *cachedGrid_;
  }

  struct ActiveDepartureWindow {
    std::int64_t trajectoryId{0};
    Vec3 origin{};
    double minClearanceM{0.0};
    double maxDistanceM{0.0};
  };

  LocalPlannerParams params_;
  std::function<ExecutionFeedback()> executionFeedback_;
  GridMap::Ptr gridMap_;
  std::optional<Grid> cachedGrid_;
  GridCacheKey cachedGridKey_{};
  std::unique_ptr<SCANPlannerManager> manager_;
  std::optional<LocalPlan> active_;
  std::optional<ActiveDepartureWindow> activeDeparture_;
  double activeSpeedBound_{0.0};
  std::optional<LocalMotionIntent> lastIntent_;
  std::optional<double> lastBodyHeading_;
  std::shared_ptr<const lingtu::nav::collision::Body> lastBody_;
  std::optional<double> lastSupportHeightM_;
  std::optional<double> lastSupportHeightToleranceM_;
  bool referenceInitialized_{false};
  bool referenceRejected_{false};
  bool referenceReplacementPending_{false};
  bool haveTarget_{false};
  bool haveNewTarget_{false};
  bool localTargetReady_{false};
  bool localTargetBlocked_{false};
  bool initializationFailed_{false};
  bool emergencyStopped_{false};
  bool nextInitRandom_{false};
  bool executionFrozen_{false};
  bool freezeClockReady_{false};
  double lastFreezeUpdateTimeS_{0.0};
  int acknowledgedTrajectoryId_{0};
  double speedTransitionEndS_{0.0};
  std::optional<Eigen::Vector3d> retainedReplanPosition_;
  Eigen::Vector3d odomPos_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d odomVel_{Eigen::Vector3d::Zero()};
  double odomYaw_{0.0};
  Eigen::Vector3d startPt_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d startVel_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d startAcc_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d endPt_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d endVel_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d localTargetPt_{Eigen::Vector3d::Zero()};
  Eigen::Vector3d localTargetVel_{Eigen::Vector3d::Zero()};
  std::optional<std::pair<double, double>> localReferenceInterval_;
  std::optional<double> motionIntentMaxDeviationRad_;
  std::optional<Eigen::Vector3d> motionIntentDetour_;
  std::size_t motionIntentDetourCandidate_{0};
  bool motionIntentAdvancePending_{false};
  bool motionIntentReferenceFallback_{false};
  bool motionIntentShortDetours_{false};
  std::uint64_t lastFrameEpoch_{0};
  std::uint64_t lastRouteGeneration_{0};
  std::vector<Eigen::Vector3d> referenceWaypoints_;
  int shortenSettledId_{0};
  double trajCreatedS_{0.0};
  double lastShortenS_{-1.0};
  double lastShortenCheckS_{-1.0};
  std::optional<LocalTrajData> dynamicHoldTraj_;
  std::uint64_t lastObservedAttemptId_{0};
  ScanAttemptDiagnostics lastAttempt_{};
  std::optional<LocalCollisionEvidence> lastCollisionEvidence_;
  LocalPlannerDebugSnapshot debug_{};
};

Backend::Backend(const LocalPlannerParams &params)
    : impl_(std::make_unique<Impl>(params)) {}

Backend::~Backend() = default;
Backend::Backend(Backend &&) noexcept = default;
Backend &Backend::operator=(Backend &&) noexcept = default;

double Backend::fsmPeriodS() noexcept {
  return kFsmPeriodS;
}

double Backend::collisionPeriodS() noexcept {
  return kCollisionPeriodS;
}

LocalPlan Backend::tick(const LocalPlanRequest &input,
                        const LocalPlanCancel &cancel) {
  return impl_->tick(input, cancel);
}

LocalPlan Backend::checkCollision(const LocalPlanRequest &input,
                                  const LocalPlanCancel &cancel) {
  return impl_->checkCollision(input, cancel);
}

void Backend::setExecutionFeedback(std::function<ExecutionFeedback()> feedback) {
  impl_->setExecutionFeedback(std::move(feedback));
}

void Backend::reset() {
  impl_->reset();
}

LocalPlannerDebugSnapshot Backend::debugSnapshot() const {
  return impl_->debugSnapshot();
}

}  // namespace nav_kernel::local::scan
