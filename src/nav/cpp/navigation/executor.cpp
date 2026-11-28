#include "navigation/executor.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "lingtu_nav_core.h"
#include "planning/local/scan/grid.hpp"

namespace lingtu::nav::navigation {
namespace {

nav_kernel::Vec3 projectSegment(const nav_kernel::Vec3 &point,
                                const nav_kernel::Vec3 &from,
                                const nav_kernel::Vec3 &to) {
  // Route progress is measured on the ground plane. A large height change
  // must not move the horizontal join point behind the measured robot pose.
  const double dx = to.x - from.x;
  const double dy = to.y - from.y;
  const double length_squared = dx * dx + dy * dy;
  if (length_squared <= 1e-12) return from;
  const double ratio = std::clamp(
      ((point.x - from.x) * dx + (point.y - from.y) * dy) / length_squared,
      0.0, 1.0);
  return {
      from.x + ratio * dx,
      from.y + ratio * dy,
      from.z + ratio * (to.z - from.z),
  };
}

double horizontalDistance(const nav_kernel::Vec3 &left,
                          const nav_kernel::Vec3 &right) {
  return std::hypot(left.x - right.x, left.y - right.y);
}

}  // namespace

Executor::BlockageGateHandle::BlockageGateHandle()
    : ptr(lt_nav_blockage_gate_create()) {}

Executor::BlockageGateHandle::~BlockageGateHandle() noexcept {
  lt_nav_blockage_gate_destroy(ptr);
}

Executor::BlockageGateHandle::BlockageGateHandle(BlockageGateHandle &&other) noexcept
    : ptr(std::exchange(other.ptr, nullptr)) {}

Executor::BlockageGateHandle &Executor::BlockageGateHandle::operator=(
    BlockageGateHandle &&other) noexcept {
  if (this != &other) {
    lt_nav_blockage_gate_destroy(ptr);
    ptr = std::exchange(other.ptr, nullptr);
  }
  return *this;
}

Executor::Executor(ExecutorConfig config, nav_kernel::LocalPlanner planner)
    : config_(std::move(config)),
      local_planner_(std::move(planner)),
      recovery_(config_.recovery),
      stairs_(config_.stairs) {
  config_.goal_height_tolerance_m = std::max(0.0, config_.goal_height_tolerance_m);
  config_.follower.maxSpeed = config_.max_speed;
  active_goal_reached_m_ = config_.goal_reached_m;
  active_max_speed_mps_ = config_.max_speed;
}

void Executor::setRoute(Route value) {
  if (value.maxSpeedMps &&
      (!std::isfinite(*value.maxSpeedMps) || *value.maxSpeedMps <= 0.0)) {
    throw std::invalid_argument("route speed limit must be positive and finite");
  }
  route_body_ = value.body ? std::move(value.body) : config_.body;
  route_support_height_m_ = value.supportHeightM;
  route_support_tolerance_m_ = value.supportHeightToleranceM;
  requested_goal_ = value.requestedGoal;
  reference_epoch_.reset();

  active_max_speed_mps_ =
      std::min(config_.max_speed, value.maxSpeedMps.value_or(config_.max_speed));
  active_goal_reached_m_ =
      std::max(0.01, value.goalToleranceM.value_or(config_.goal_reached_m));
  route_ = std::move(value.points);
  ++generation_;
  progress_ = 0;
  resetMotion();
  stairs_.setSegments(std::move(value.stairs));
}

void Executor::clear() {
  route_body_.reset();
  route_support_height_m_.reset();
  route_support_tolerance_m_.reset();
  requested_goal_.reset();
  reference_epoch_.reset();
  route_.clear();
  ++generation_;
  active_goal_reached_m_ = config_.goal_reached_m;
  active_max_speed_mps_ = config_.max_speed;
  progress_ = 0;
  resetMotion();
  recovery_.resetHistory();
  stairs_.cancel();
}

void Executor::setSpeedLimit(double max_speed_mps) {
  active_max_speed_mps_ = std::min(config_.max_speed, max_speed_mps);
}

void Executor::resetLocalPlanning(bool full_follower_reset) {
  local_planner_.reset();
  if (full_follower_reset)
    follower_.reset();
  else
    follower_.resetTarget();
  traj_frozen_ = false;
  intent_mode_ = false;
  stair_landing_aligning_ = false;
  lt_nav_blockage_gate_reset(blockage_gate_.ptr);
}

void Executor::resetMotion() {
  resetLocalPlanning(true);
  recovery_.reset();
  reference_.clear();
  teleop_reference_.reset();
  velocity_stamp_s_ = -1.0;
}

void Executor::resetRecovery() noexcept {
  recovery_.reset();
}

void Executor::resumeRoute() {
  resetMotion();
  // Manual movement can return to an earlier route segment. Reconnect from
  // the next measured pose while retaining the planned elevation and goal.
  progress_ = 0;
  ++generation_;
}

void Executor::pauseLinearMotion() {
  traj_frozen_ = true;
  local_planner_.pause();
  follower_.stopLinear();
}

void Executor::stopLinearMotion() {
  resetLocalPlanning();
  teleop_reference_.reset();
}

nav_kernel::LocalKinematicState Executor::planningKinematics(
    const nav_kernel::Pose &map_body,
    const ExecutionObservation &observation,
    double timestamp_s) {
  nav_kernel::LocalKinematicState state;
  if (!observation.body_velocity_valid ||
      !std::isfinite(observation.body_linear_velocity.x) ||
      !std::isfinite(observation.body_linear_velocity.y) ||
      !std::isfinite(observation.body_linear_velocity.z) ||
      !std::isfinite(observation.body_yaw_rate)) {
    velocity_stamp_s_ = -1.0;
    return state;
  }
  const double c = std::cos(map_body.yaw);
  const double s = std::sin(map_body.yaw);
  state.linearVelocity = {
      c * observation.body_linear_velocity.x - s * observation.body_linear_velocity.y,
      s * observation.body_linear_velocity.x + c * observation.body_linear_velocity.y,
      observation.body_linear_velocity.z,
  };
  state.yawRate = observation.body_yaw_rate;
  if (velocity_stamp_s_ >= 0.0 &&
      previous_kinematics_frame_epoch_ == observation.frame_epoch &&
      timestamp_s > velocity_stamp_s_) {
    const double dt = timestamp_s - velocity_stamp_s_;
    state.linearAcceleration = {
        (state.linearVelocity.x - previous_planning_velocity_.x) / dt,
        (state.linearVelocity.y - previous_planning_velocity_.y) / dt,
        (state.linearVelocity.z - previous_planning_velocity_.z) / dt,
    };
  }
  previous_planning_velocity_ = state.linearVelocity;
  velocity_stamp_s_ = timestamp_s;
  previous_kinematics_frame_epoch_ = observation.frame_epoch;
  state.valid = true;
  return state;
}

void Executor::buildReference(const nav_kernel::Pose &map_body) {
  // Route activation, suspension, and frame-epoch reset clear this snapshot.
  if (!reference_.empty() || route_.empty()) return;

  reference_.push_back(map_body.position);
  if (route_.size() == 1) {
    if (nav_kernel::distance3D(reference_.back(), route_.front()) > 1e-4) {
      reference_.push_back(route_.front());
    }
    return;
  }

  // Preserve multi-level separation while tolerating the small static offset
  // between measured base height and lifted support-height waypoints.
  const double height_tolerance = config_.goal_height_tolerance_m;
  const auto segmentDistance = [&](const nav_kernel::Vec3 &candidate) {
    const double planar = horizontalDistance(map_body.position, candidate);
    const double vertical_excess =
        std::max(0.0, std::abs(candidate.z - map_body.position.z) - height_tolerance);
    return std::hypot(planar, vertical_excess);
  };
  const std::size_t first_segment = std::min(progress_, route_.size() - 2);
  std::size_t nearest_segment = first_segment;
  nav_kernel::Vec3 projection =
      projectSegment(map_body.position, route_[first_segment], route_[first_segment + 1]);
  double nearest_distance = segmentDistance(projection);
  for (std::size_t index = first_segment + 1; index + 1 < route_.size(); ++index) {
    const nav_kernel::Vec3 vertex = route_[index];
    const nav_kernel::Vec3 candidate =
        projectSegment(map_body.position, vertex, route_[index + 1]);
    const double distance = segmentDistance(candidate);
    const bool closer = distance < nearest_distance - 1e-9;
    const bool forward_vertex_tie =
        std::abs(distance - nearest_distance) <= 1e-9 &&
        horizontalDistance(map_body.position, vertex) <=
            std::max(0.01, config_.waypoint_reached_m) &&
        std::abs(vertex.z - map_body.position.z) <= height_tolerance;
    if (closer || forward_vertex_tie) {
      nearest_segment = index;
      projection = candidate;
      nearest_distance = distance;
    }
  }
  progress_ = nearest_segment;
  // The measured start joins the route horizontally; a height discrepancy
  // must not insert an in-place vertical leg. Forward route heights stay intact.
  projection.z = map_body.position.z;
  if (nav_kernel::distance3D(reference_.back(), projection) > 1e-4) {
    reference_.push_back(projection);
  }

  double remaining = std::max(0.05, config_.corridor_lookahead_m);
  nav_kernel::Vec3 cursor = projection;
  std::size_t target_index = route_.size() - 1;
  bool reaches_goal = true;
  for (std::size_t index = nearest_segment + 1; index < route_.size(); ++index) {
    const nav_kernel::Vec3 endpoint = route_[index];
    // Lookahead is travel distance over the ground. Counting elevation in the
    // budget shortens the route segment exactly where a ramp or stair begins.
    const double length = std::hypot(endpoint.x - cursor.x, endpoint.y - cursor.y);
    if (length > 1e-9 && remaining < length - 1e-9) {
      const double ratio = remaining / length;
      const nav_kernel::Vec3 lookahead_point{
          cursor.x + ratio * (endpoint.x - cursor.x),
          cursor.y + ratio * (endpoint.y - cursor.y),
          cursor.z + ratio * (endpoint.z - cursor.z),
      };
      if (nav_kernel::distance3D(reference_.back(), lookahead_point) > 1e-4) {
        reference_.push_back(lookahead_point);
      }
      target_index = index;
      reaches_goal = false;
      break;
    }
    if (length > 1e-9) {
      if (nav_kernel::distance3D(reference_.back(), endpoint) > 1e-4) {
        reference_.push_back(endpoint);
      }
      remaining -= length;
    }
    cursor = endpoint;
    target_index = index;
    if (remaining <= 1e-9) {
      reaches_goal = index + 1 == route_.size();
      break;
    }
  }

  // A moving terminal spline still needs a two-point reference at the endpoint.
  if (reaches_goal && reference_.size() < 2 && route_.size() > 1) {
    reference_.assign(route_.end() - 2, route_.end());
    return;
  }
  if (reaches_goal) return;

  for (std::size_t index = std::min(target_index, route_.size() - 1);
       index < route_.size(); ++index) {
    if (nav_kernel::distance3D(reference_.back(), route_[index]) > 1e-4) {
      reference_.push_back(route_[index]);
    }
  }
}

bool Executor::atGoal(const nav_kernel::Pose &body) const {
  if (route_.empty()) return false;
  const auto &goal = requested_goal_ ? *requested_goal_ : route_.back();
  const bool z_ok =
      std::abs(goal.z - body.position.z) <= config_.goal_height_tolerance_m ||
      std::abs(route_.back().z - body.position.z) <= config_.goal_height_tolerance_m;
  return std::hypot(goal.x - body.position.x, goal.y - body.position.y) <=
             active_goal_reached_m_ &&
         z_ok;
}

std::vector<nav_kernel::Vec3> Executor::planningPathToBody(
    const nav_kernel::Pose &body,
    const std::vector<nav_kernel::Vec3> &planning_path) {
  std::vector<nav_kernel::Vec3> result;
  result.reserve(planning_path.size());
  const double c = std::cos(body.yaw);
  const double s = std::sin(body.yaw);
  for (const auto &point : planning_path) {
    const double dx = point.x - body.position.x;
    const double dy = point.y - body.position.y;
    result.push_back({c * dx + s * dy, -s * dx + c * dy, point.z - body.position.z});
  }
  return result;
}

nav_kernel::LocalPlanRequest Executor::makeLocalPlanRequest(
    const nav_kernel::Pose &vehicle, const std::vector<nav_kernel::Vec3> &route,
    const std::vector<nav_kernel::Vec3> *reference_route,
    std::uint64_t route_generation,
    nav_kernel::LocalKinematicState kinematics,
    const ExecutionObservation &observation,
    double timestamp_s, bool execution_frozen,
    const nav_kernel::LocalMotionIntent *intent) {
  nav_kernel::LocalRouteView route_view{
      route.empty() ? nullptr : route.data(),
      static_cast<int>(route.size()),
      route_generation,
  };
  nav_kernel::LocalPlanRequest request;
  request.robot = {vehicle, kinematics};
  request.objective = intent != nullptr
                          ? nav_kernel::LocalObjective{
                                nav_kernel::MotionIntentTarget{*intent, route_view}}
                          : nav_kernel::LocalObjective{nav_kernel::RouteTarget{route_view}};
  if (reference_route != nullptr && reference_route->size() >= 2U) {
    request.reference = {
        reference_route->data(),
        static_cast<int>(reference_route->size()),
        route_generation,
    };
  }
  request.identity = {
      observation.frame_epoch,
      observation.collision.present() ? observation.collision.generation
                                      : observation.cloud_generation,
  };
  request.environment.collision = observation.collision;
  request.environment.predictions = observation.predictions;
  request.environment.no_go_regions = observation.no_go_regions;
  request.clock = {timestamp_s, execution_frozen, observation.clock_mode};
  return request;
}

StairTraversalOutput Executor::tickStairTransition(
    const nav_kernel::Pose &body, const ExecutionObservation &observation,
    double timestamp_s, const StairProfileFeedback &feedback) {
  const StairPhase previous_stair_phase = stair_step_.phase;
  stair_step_ = stairs_.step(
      body,
      {observation.body_linear_velocity.x,
       observation.body_linear_velocity.y,
       observation.body_yaw_rate},
      observation.body_velocity_valid, timestamp_s, feedback);
  if (stair_step_.phase != previous_stair_phase) {
    resetLocalPlanning();
    reference_.clear();
  }
  return stair_step_;
}

ExecutionOutput Executor::tick(const ExecutionInput &input) {
  tickStairTransition(input.mapBody, input.observation, input.timestampS, input.stairProfile);
  if (input.mode == ExecutionMode::Recovery) {
    return tickRecovery(input.mapBody, input.timestampS, input.observation);
  }
  if (stair_step_.hold && input.mode == ExecutionMode::Route) {
    ExecutionOutput output;
    output.active = !route_.empty();
    output.near_field_stop = true;
    output.reason = stair_step_.reason;
    output.stairs = stair_step_;
    pauseLinearMotion();
    return output;
  }
  if (input.mode == ExecutionMode::MotionIntent) {
    return tickIntent(input.mapBody, input.motionIntent, input.timestampS, input.observation);
  }

  auto output = tickRoute(input.mapBody, input.timestampS, input.observation);
  output.route_generation = generation_;
  output.stairs = stair_step_;
  return output;
}

ExecutionOutput Executor::tickRoute(const nav_kernel::Pose &map_body,
                                    double timestamp_s,
                                    ExecutionObservation observation) {
  if (reference_epoch_ && *reference_epoch_ != observation.frame_epoch) {
    resetMotion();
  }
  reference_epoch_ = observation.frame_epoch;
  observation.collision.gridFromPlanningTranslation = {};
  observation.collision.gridFromPlanningYaw = 0.0;

  ExecutionOutput output;
  if (intent_mode_) resetMotion();
  if (route_.empty()) {
    resetLocalPlanning();
    output.reason = "no_global_path";
    return output;
  }

  output.active = true;
  const auto following = follower_.diagnostics();
  const bool has_stair_override = stair_step_.approachTarget.has_value();

  if (!has_stair_override && atGoal(map_body)) {
    output.active = false;
    output.goal_reached = true;
    output.path_found = true;
    output.target_index = route_.size() - 1;
    output.target = requested_goal_.value_or(route_.back());
    output.target_distance_m = nav_kernel::distance3D(output.target, map_body.position);
    output.reason = "goal_reached";
    follower_.stopLinear();
    return output;
  }

  buildReference(map_body);
  output.target_index = route_.size() - 1;
  output.target = route_.back();
  if (const auto stair_target = adaptStairReference(stair_step_, reference_)) {
    output.target = *stair_target;
  }
  output.target_distance_m = nav_kernel::distance3D(output.target, map_body.position);

  const nav_kernel::LocalKinematicState kinematics =
      planningKinematics(map_body, observation, timestamp_s);
  nav_kernel::LocalPlanRequest plan_request = makeLocalPlanRequest(
      map_body, reference_, &reference_, generation_, kinematics, observation,
      timestamp_s, traj_frozen_);
  if (following.tracking.active) {
    plan_request.execution = {following.tracking.trajectoryId,
                              following.tracking.sampleTimeS,
                              following.tracking.executionTimeS};
  }
  plan_request.body = route_body_ ? route_body_ : config_.body;
  plan_request.observedBody = plan_request.body ? observation.body_geometry : nullptr;
  plan_request.supportHeightM = route_support_height_m_;
  plan_request.supportHeightToleranceM = route_support_tolerance_m_;
  if (stair_step_.phase == StairPhase::Traversing && stair_step_.bodyYaw) {
    // Hold body alignment along the stair flight axis while traversing treads.
    plan_request.bodyHeading = *stair_step_.bodyYaw;
  }
  plan_request.maxLinearSpeedMps = std::min(
      active_max_speed_mps_,
      std::max(config_.follower.spline.maxVx, config_.follower.spline.maxVy));
  if (observation.predictions.fresh(timestamp_s)) {
    output.prediction_count = observation.predictions.count;
  }

  const nav_kernel::LocalPlan plan = local_planner_.plan(plan_request);
  output.local_planner_debug = local_planner_.debugSnapshot();
  if (output.local_planner_debug.localTargetValid) {
    output.target = output.local_planner_debug.localTarget;
    output.target_distance_m = nav_kernel::distance3D(output.target, map_body.position);
  }

  const nav_kernel::LocalPlanStatus plan_status = plan.status();
  const bool plan_ready = plan.ready();
  const bool near_field_stop = plan_status == nav_kernel::LocalPlanStatus::NearFieldStop;
  const bool local_plan_failed =
      plan_status == nav_kernel::LocalPlanStatus::NoPath ||
      plan_status == nav_kernel::LocalPlanStatus::Blocked || near_field_stop;

  output.near_field_stop = near_field_stop;
  output.slow_down = std::clamp(plan.hints().slowdownLevel, 0, 3);
  const bool spline_provided = plan.spline() != nullptr;
  const auto &preview_path = plan.previewPath();
  output.local_path_body = planningPathToBody(map_body, preview_path);
  output.path_found = plan_ready || output.local_path_body.size() >= 2;
  if (output.path_found && !near_field_stop && output.local_path_body.size() == 1 &&
      std::hypot(output.local_path_body.front().x, output.local_path_body.front().y) > 0.05) {
    output.local_path_body.insert(output.local_path_body.begin(), {0.0, 0.0, 0.0});
  }
  output.local_path_map = preview_path;

  nav_kernel::FollowerState follower_state;
  follower_state.measuredBodyTwistValid = observation.body_velocity_valid;
  follower_state.measuredBodyTwist =
      observation.body_velocity_valid
          ? nav_kernel::Twist{observation.body_linear_velocity.x,
                              observation.body_linear_velocity.y,
                              observation.body_yaw_rate}
          : nav_kernel::Twist{};
  follower_state.currentTime = timestamp_s;
  const double stair_landing_tolerance =
      config_.stairs.heightTolerance + config_.stairs.entryMargin;
  const bool has_stair_heading = stair_step_.approachTarget && stair_step_.bodyYaw;
  const double stair_landing_xy =
      has_stair_heading
          ? horizontalDistance(map_body.position, *stair_step_.approachTarget)
          : 0.0;
  const bool at_stair_landing =
      has_stair_heading && stair_landing_xy <= stair_landing_tolerance;
  const bool near_stair_target =
      at_stair_landing && stair_landing_xy <= std::min(0.08, stair_landing_tolerance);
  const double stair_yaw_error =
      at_stair_landing
          ? nav_kernel::normalizeAngle(*stair_step_.bodyYaw - map_body.yaw)
          : 0.0;
  // Margin inside StairTraversal's 0.12 rad alignment threshold avoids deadband stall.
  const bool stair_needs_alignment =
      at_stair_landing && std::abs(stair_yaw_error) > 0.10;
  if (!stair_needs_alignment) {
    stair_landing_aligning_ = false;
  }
  if (spline_provided || !plan_ready) {
    follower_state.vehicleRelative = map_body.position;
    follower_state.vehicleYawRelative = map_body.yaw;
    follower_state.desiredHeading = plan_request.bodyHeading;
    if (!follower_state.desiredHeading &&
        (near_stair_target || stair_landing_aligning_)) {
      follower_state.desiredHeading = *stair_step_.bodyYaw;
    }
  }
  follower_state.goalDistance =
      std::hypot(route_.back().x - map_body.position.x, route_.back().y - map_body.position.y);
  follower_state.params = config_.follower;

  // A shifted endpoint must not add another stopping radius outside the task's goal region.
  double endpoint_tolerance = active_goal_reached_m_;
  if (requested_goal_) {
    endpoint_tolerance = std::max(
        0.0, active_goal_reached_m_ - std::hypot(route_.back().x - requested_goal_->x,
                                                 route_.back().y - requested_goal_->y));
    follower_state.goalDistance = std::hypot(requested_goal_->x - map_body.position.x,
                                             requested_goal_->y - map_body.position.y);
  }
  follower_state.params.stopDisThre =
      std::min(follower_state.params.stopDisThre, endpoint_tolerance);
  follower_state.params.spline.finishDistance =
      std::min(follower_state.params.spline.finishDistance, endpoint_tolerance);
  follower_state.params.maxSpeed = active_max_speed_mps_;
  follower_state.params.minSpeed =
      std::min(follower_state.params.minSpeed, active_max_speed_mps_);
  if (stair_step_.approachTarget) {
    follower_state.goalDistance =
        nav_kernel::distance3D(*stair_step_.approachTarget, map_body.position);
  }

  auto control = follower_.follow(plan, follower_state);

  const auto alignAtStairLanding = [&]() -> ExecutionOutput {
    stair_landing_aligning_ = true;
    auto turn_request = plan_request;
    turn_request.bodyHeading = *stair_step_.bodyYaw;
    if (!local_planner_.turnClear(turn_request, *stair_step_.bodyYaw)) {
      output.path_found = false;
      output.near_field_stop = true;
      output.cmd_vel = {};
      output.reason = "stair_turn_blocked";
      follower_.stopLinear();
      return output;
    }
    const double yaw_limit = std::min(
        1.0, std::max(0.0, config_.follower.spline.maxYawRateRadS));
    // Keep pure in-place landing alignment above the locomotion yaw deadband.
    const double min_align_rate = std::min(yaw_limit, 0.45);
    const double yaw_rate = std::clamp(
        std::max(std::abs(config_.follower.spline.yawGain * stair_yaw_error),
                 min_align_rate),
        0.0, yaw_limit);
    output.path_found = true;
    output.near_field_stop = false;
    output.cmd_vel = {0.0, 0.0, std::copysign(yaw_rate, stair_yaw_error)};
    output.tracking = control.tracking;
    output.trajectory_frozen = true;
    traj_frozen_ = true;
    output.reason = "stair_aligning";
    return output;
  };

  // Rust pure-yaw alignment clearance gate + static blockage timeout escalator.
  const auto toRustPlanStatus = [](nav_kernel::LocalPlanStatus status) noexcept {
    switch (status) {
      case nav_kernel::LocalPlanStatus::Ready:
        return LT_LOCAL_PLAN_STATUS_READY;
      case nav_kernel::LocalPlanStatus::Pending:
        return LT_LOCAL_PLAN_STATUS_PENDING;
      case nav_kernel::LocalPlanStatus::Blocked:
        return LT_LOCAL_PLAN_STATUS_BLOCKED;
      case nav_kernel::LocalPlanStatus::NearFieldStop:
        return LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP;
      case nav_kernel::LocalPlanStatus::NoPath:
        return LT_LOCAL_PLAN_STATUS_NO_PATH;
    }
    return LT_LOCAL_PLAN_STATUS_BLOCKED;
  };
  const bool pure_yaw_align =
      plan_ready && !has_stair_override &&
      stair_step_.phase == StairPhase::Ordinary &&
      control.executionFrozen && !control.awaitingTrajectory &&
      std::hypot(control.cmd.vx, control.cmd.vy) <= 1e-6 &&
      std::abs(control.cmd.wz) > 1e-6;
  std::optional<nav_kernel::local::scan::Grid> turn_grid;
  if (pure_yaw_align) {
    auto turn_request = plan_request;
    turn_request.bodyHeading.reset();
    turn_grid.emplace(local_planner_.params(), turn_request);
  }

  LtNavBlockageGateInput gate_in{};
  gate_in.timestamp_s = timestamp_s;
  gate_in.local_block_replan_timeout_s = config_.local_block_replan_timeout_s;
  gate_in.recovery_check_step = config_.recovery.check_step;
  gate_in.heading_error_threshold = config_.follower.spline.headingErrorThreshold;
  gate_in.direction_error = control.directionError;
  gate_in.heading_error_rad = control.tracking.headingErrorRad;
  gate_in.robot_pos[0] = map_body.position.x;
  gate_in.robot_pos[1] = map_body.position.y;
  gate_in.robot_pos[2] = map_body.position.z;
  gate_in.robot_yaw = map_body.yaw;
  gate_in.cmd_vx = control.cmd.vx;
  gate_in.cmd_vy = control.cmd.vy;
  gate_in.cmd_wz = control.cmd.wz;
  gate_in.body_vx = observation.body_linear_velocity.x;
  gate_in.body_vy = observation.body_linear_velocity.y;
  gate_in.voxel_resolution = local_planner_.params().scan.voxelResolution;
  gate_in.prediction_count = output.prediction_count;
  gate_in.plan_status = toRustPlanStatus(plan_status);
  gate_in.body_velocity_valid = observation.body_velocity_valid ? 1U : 0U;
  gate_in.plan_ready = plan_ready ? 1U : 0U;
  gate_in.local_plan_failed = local_plan_failed ? 1U : 0U;
  gate_in.near_field_stop = near_field_stop ? 1U : 0U;
  gate_in.has_stair_override = has_stair_override ? 1U : 0U;
  gate_in.stair_ordinary = stair_step_.phase == StairPhase::Ordinary ? 1U : 0U;
  gate_in.execution_frozen = control.executionFrozen ? 1U : 0U;
  gate_in.awaiting_trajectory = control.awaitingTrajectory ? 1U : 0U;
  gate_in.has_reference_route = plan_request.reference.valid() ? 1U : 0U;

  LtNavBlockageGateOutput gate_out{};
  (void)lt_nav_blockage_gate_step(
      blockage_gate_.ptr, &gate_in,
      (turn_grid && turn_grid->valid()) ? turn_grid->rustHandle() : nullptr, nullptr, nullptr, 0U,
      &gate_out);
  control.cmd.wz = gate_out.cmd_wz;
  output.near_field_stop = gate_out.effective_near_field_stop != 0U;

  if (gate_out.action == LT_BLOCKAGE_ACTION_NEED_SPAN) {
    const nav_kernel::local::scan::Grid plan_grid(local_planner_.params(), plan_request);
    std::vector<double> route_xyz;
    if (plan_request.reference.valid()) {
      route_xyz.reserve(static_cast<std::size_t>(plan_request.reference.count) * 3U);
      for (int i = 0; i < plan_request.reference.count; ++i) {
        route_xyz.push_back(plan_request.reference.points[i].x);
        route_xyz.push_back(plan_request.reference.points[i].y);
        route_xyz.push_back(plan_request.reference.points[i].z);
      }
    }
    (void)lt_nav_blockage_gate_resolve_span(
        blockage_gate_.ptr, &gate_in, plan_grid.valid() ? plan_grid.rustHandle() : nullptr,
        route_xyz.empty() ? nullptr : route_xyz.data(),
        static_cast<std::size_t>(plan_request.reference.count), &gate_out);
  }

  if (gate_out.action == LT_BLOCKAGE_ACTION_REPLAN_LOCATED) {
    output.planning_failed = true;
    output.blocked_point = {gate_out.blocked_center[0], gate_out.blocked_center[1],
                            gate_out.blocked_center[2]};
    output.blocked_radius_m = gate_out.blocked_radius_m;
    output.blocked_obstacle_generation = plan_request.identity.obstacleGeneration;
    output.reason = "local_blocked_replan";
    follower_.stopLinear();
    return output;
  }
  if (gate_out.action == LT_BLOCKAGE_ACTION_REPLAN_STUCK) {
    output.planning_failed = true;
    output.blocked_obstacle_generation = plan_request.identity.obstacleGeneration;
    output.reason = "local_blocked_stuck";
    follower_.stopLinear();
    return output;
  }
  if (gate_out.action == LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP) {
    output.path_found = false;
    output.cmd_vel = {};
    output.trajectory_frozen = true;
    traj_frozen_ = true;
    output.reason = "local_turn_blocked";
    follower_.stopLinear();
    return output;
  }

  if (near_field_stop) {
    output.reason = "local_near_field_stop";
    follower_.stopLinear();
    return output;
  }
  if (!plan_ready) {
    if (stair_needs_alignment &&
        (near_stair_target || stair_landing_aligning_) &&
        plan_status != nav_kernel::LocalPlanStatus::Pending) {
      return alignAtStairLanding();
    }
    output.planning_failed = plan_status == nav_kernel::LocalPlanStatus::NoPath;
    if (output.planning_failed) {
      lt_nav_blockage_gate_clear_timer(blockage_gate_.ptr);
      if (const auto span = local_planner_.blockedReferenceSpan(plan_request)) {
        output.blocked_point = span->center;
        output.blocked_radius_m = span->radiusM;
      }
      output.blocked_obstacle_generation = plan_request.identity.obstacleGeneration;
    }
    output.reason = plan_status == nav_kernel::LocalPlanStatus::Pending
                        ? "local_plan_pending"
                        : nav_kernel::localPlanStatusName(plan_status);
    follower_.stopLinear();
    return output;
  }

  const bool start_landing_alignment =
      stair_landing_aligning_ ||
      control.finished ||
      (near_stair_target && std::hypot(control.cmd.vx, control.cmd.vy) <= 0.05);
  if (stair_needs_alignment && start_landing_alignment) {
    return alignAtStairLanding();
  }

  output.cmd_vel = control.cmd;
  output.tracking = control.tracking;
  output.trajectory_frozen = control.executionFrozen;
  traj_frozen_ = control.executionFrozen;
  output.reason = control.awaitingTrajectory ? "spline_speed_replan"
                  : control.executionFrozen  ? "spline_execution_frozen"
                                             : "spline_control_ready";
  return output;
}

ExecutionOutput Executor::tickRecovery(const nav_kernel::Pose &map_body,
                                       double timestamp_s,
                                       ExecutionObservation observation) {
  if (reference_epoch_ && *reference_epoch_ != observation.frame_epoch) {
    resetMotion();
  }
  reference_epoch_ = observation.frame_epoch;
  observation.collision.gridFromPlanningTranslation = {};
  observation.collision.gridFromPlanningYaw = 0.0;

  ExecutionOutput output;
  output.active = !route_.empty();
  output.route_generation = generation_;
  output.stairs = stair_step_;
  if (!route_.empty()) {
    output.target_index = route_.size() - 1;
    output.target = requested_goal_.value_or(route_.back());
    output.target_distance_m = nav_kernel::distance3D(output.target, map_body.position);
  }
  if (stair_step_.hold || stairs_.pending()) {
    recovery_.reset();
    pauseLinearMotion();
    output.recovery = RecoveryStatus::Blocked;
    output.near_field_stop = true;
    output.reason = "recovery_on_stairs_blocked";
    return output;
  }

  const nav_kernel::LocalKinematicState kinematics =
      planningKinematics(map_body, observation, timestamp_s);
  nav_kernel::LocalPlanRequest plan_request = makeLocalPlanRequest(
      map_body, route_, nullptr, generation_, kinematics, observation,
      timestamp_s, false);
  plan_request.body = route_body_ ? route_body_ : config_.body;
  plan_request.observedBody = plan_request.body ? observation.body_geometry : nullptr;
  plan_request.supportHeightM = route_support_height_m_;
  plan_request.supportHeightToleranceM = route_support_tolerance_m_;

  const RecoveryStep step = recovery_.step(
      map_body, local_planner_, plan_request,
      config_.follower.spline.maxYawRateRadS, timestamp_s,
      active_max_speed_mps_);
  output.recovery = step.status;
  output.recovery_phase = step.phase;
  output.recovery_escaping =
      step.status == RecoveryStatus::Running &&
      step.phase == RecoveryPhase::EscapeTranslate;
  output.cmd_vel = step.cmd;
  output.reason = step.reason;
  if (step.status == RecoveryStatus::Done || step.status == RecoveryStatus::Timeout) {
    resetLocalPlanning(true);
  } else {
    follower_.stopLinear();
    if (step.status == RecoveryStatus::Blocked) {
      output.near_field_stop = true;
    }
  }
  return output;
}

}  // namespace lingtu::nav::navigation
