#include "navigation/executor.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace lingtu::nav::navigation {
namespace {

constexpr double kTeleopIntentToleranceRad = 10.0 * M_PI / 180.0;

}  // namespace

ExecutionOutput Executor::tickIntent(const nav_kernel::Pose &map_body,
                                     const nav_kernel::Twist &intent,
                                     double timestamp_s,
                                     ExecutionObservation observation) {
  ExecutionOutput output;
  if (!intent_mode_) {
    local_planner_.reset();
    intent_mode_ = true;
  }
  const double requested_speed = std::hypot(intent.vx, intent.vy);
  if (requested_speed <= 1e-6 || config_.max_speed <= 1e-6) {
    stopLinearMotion();
    output.reason = "teleop_intent_idle";
    follower_.stopLinear();
    return output;
  }

  const double speed_norm = std::clamp(requested_speed / config_.max_speed, 0.0, 1.0);
  const double input_direction_body = std::atan2(intent.vy, intent.vx);
  const double configured_horizon = std::max(0.5, config_.teleop_intent_horizon_m);
  const bool teleop_direction_changed =
      teleop_reference_.has_value() &&
      std::abs(nav_kernel::normalizeAngle(
          input_direction_body - teleop_reference_->directionBody)) >
          kTeleopIntentToleranceRad;
  const bool operator_turning = std::abs(intent.wz) > 1e-6;
  const double heading_map =
      nav_kernel::normalizeAngle(map_body.yaw + input_direction_body);

  bool steering_changed = false;
  if (teleop_reference_.has_value()) {
    const double heading_change = std::abs(nav_kernel::normalizeAngle(
        heading_map - teleop_reference_->headingMap));
    // Re-anchor only for operator steering, not planner-induced detour yaw.
    // Keep reference segments stable while turning, then latch the release pose.
    steering_changed =
        (operator_turning && heading_change > kTeleopIntentToleranceRad) ||
        (!operator_turning && teleop_reference_->operatorTurning && heading_change > 1e-6);
  }
  if (!teleop_reference_.has_value() || teleop_direction_changed || steering_changed) {
    if (teleop_direction_changed) {
      resetLocalPlanning();
      intent_mode_ = true;
    }
    ++generation_;
    if (!teleop_reference_.has_value() || teleop_direction_changed)
      follower_.resetIntent();
    // Preserve exact unit-vector symmetry for diagonal sticks (avoid cos/sin(atan2) 1-ULP skew).
    const double body_c = std::cos(map_body.yaw);
    const double body_s = std::sin(map_body.yaw);
    const double unit_vx = intent.vx / requested_speed;
    const double unit_vy = intent.vy / requested_speed;
    const double heading_c = body_c * unit_vx - body_s * unit_vy;
    const double heading_s = body_s * unit_vx + body_c * unit_vy;
    teleop_reference_ = TeleopReference{
        map_body.position,
        map_body.position,
        {map_body.position.x + configured_horizon * heading_c,
         map_body.position.y + configured_horizon * heading_s,
         map_body.position.z},
        heading_map,
        input_direction_body,
        heading_c,
        heading_s,
    };
  }
  teleop_reference_->operatorTurning = operator_turning;

  const double reference_c = teleop_reference_->dirX;
  const double reference_s = teleop_reference_->dirY;
  const double from_origin_x = map_body.position.x - teleop_reference_->corridorOrigin.x;
  const double from_origin_y = map_body.position.y - teleop_reference_->corridorOrigin.y;
  const double along = from_origin_x * reference_c + from_origin_y * reference_s;
  const auto center_ahead = [&](double distance) -> nav_kernel::Vec3 {
    return {teleop_reference_->corridorOrigin.x + (along + distance) * reference_c,
            teleop_reference_->corridorOrigin.y + (along + distance) * reference_s,
            map_body.position.z};
  };
  std::vector<nav_kernel::Vec3> intent_route{
      teleop_reference_->guideStart,
      teleop_reference_->guideTarget,
  };
  const nav_kernel::LocalKinematicState kinematics =
      planningKinematics(map_body, observation, timestamp_s);
  const nav_kernel::LocalMotionIntent motion_intent{
      teleop_reference_->directionBody * 180.0 / M_PI,
      speed_norm,
      configured_horizon,
      config_.teleop_intent_max_deviation_deg,
      operator_turning,
  };
  nav_kernel::LocalPlanRequest plan_request = makeLocalPlanRequest(
      map_body, intent_route, nullptr, generation_, kinematics, observation,
      timestamp_s, traj_frozen_, &motion_intent);
  const auto tracking = follower_.diagnostics().tracking;
  if (tracking.active) {
    plan_request.execution = {tracking.trajectoryId, tracking.sampleTimeS,
                              tracking.executionTimeS};
  }
  plan_request.body = route_body_ ? route_body_ : config_.body;
  plan_request.observedBody = plan_request.body ? observation.body_geometry : nullptr;
  plan_request.maxLinearSpeedMps = std::min(
      std::min(requested_speed, config_.max_speed),
      std::hypot(config_.follower.spline.maxVx, config_.follower.spline.maxVy));

  auto &reference = *teleop_reference_;
  const auto &scan = local_planner_.params().scan;
  const double lateral_error =
      std::abs(from_origin_y * reference_c - from_origin_x * reference_s);
  const bool off_center = !operator_turning && lateral_error > scan.noReplanDistance;
  const double guide_ahead =
      (reference.guideTarget.x - map_body.position.x) * reference_c +
      (reference.guideTarget.y - map_body.position.y) * reference_s;
  if (!reference.rejoining || !off_center || guide_ahead <= scan.noReplanDistance) {
    std::optional<nav_kernel::Vec3> rejoin;
    if (off_center) {
      const auto candidate = center_ahead(
          std::clamp(std::max(scan.replanDistance, lateral_error), 0.5, configured_horizon));
      const double body_yaw = reference.headingMap - reference.directionBody;
      if (local_planner_.sweepClear(plan_request, {map_body, {candidate, body_yaw}}))
        rejoin = candidate;
    }
    const auto target = rejoin.value_or(center_ahead(configured_horizon));
    const double advance = std::hypot(target.x - reference.guideTarget.x,
                                      target.y - reference.guideTarget.y);
    // Let the robot reach the centre instead of rolling the re-entry point away.
    if (rejoin || reference.rejoining || advance >= std::max(0.5, 0.25 * configured_horizon)) {
      reference.guideStart = intent_route[0] = map_body.position;
      reference.guideTarget = intent_route[1] = target;
      reference.rejoining = rejoin.has_value();
      std::get<nav_kernel::MotionIntentTarget>(plan_request.objective).guide.generation =
          ++generation_;
    }
  }
  output.active = true;
  output.target = reference.guideTarget;
  output.target_distance_m = std::max(
      0.05, std::hypot(output.target.x - map_body.position.x,
                       output.target.y - map_body.position.y));

  nav_kernel::LocalPlan plan = local_planner_.plan(plan_request);
  output.local_planner_debug = local_planner_.debugSnapshot();

  const nav_kernel::LocalPlanStatus plan_status = plan.status();
  const bool plan_ready = plan.ready();
  const bool near_field_stop = plan_status == nav_kernel::LocalPlanStatus::NearFieldStop;
  const bool spline_provided = plan.spline() != nullptr;
  output.path_found = plan_ready;
  output.slow_down = std::clamp(plan.hints().slowdownLevel, 0, 3);

  const auto &preview_path = plan.previewPath();
  output.local_path_body = planningPathToBody(map_body, preview_path);
  if (plan_ready && !near_field_stop && output.local_path_body.size() == 1 &&
      std::hypot(output.local_path_body.front().x, output.local_path_body.front().y) > 0.05) {
    output.local_path_body.insert(output.local_path_body.begin(), {0.0, 0.0, 0.0});
  }
  output.local_path_map = preview_path;

  if (!plan_ready) {
    const bool pending = plan_status == nav_kernel::LocalPlanStatus::Pending;
    output.near_field_stop = near_field_stop || pending;
    output.reason = pending ? "local_intent_pending"
                            : nav_kernel::localPlanStatusName(plan_status);
    follower_.stopLinear();
    return output;
  }

  nav_kernel::FollowerState follower_state;
  follower_state.requestedSpeed = speed_norm;
  follower_state.measuredBodyTwistValid = observation.body_velocity_valid;
  follower_state.measuredBodyTwist =
      observation.body_velocity_valid
          ? nav_kernel::Twist{observation.body_linear_velocity.x,
                              observation.body_linear_velocity.y,
                              observation.body_yaw_rate}
          : nav_kernel::Twist{};
  follower_state.currentTime = timestamp_s;
  if (spline_provided) {
    follower_state.vehicleRelative = map_body.position;
    follower_state.vehicleYawRelative = map_body.yaw;
    follower_state.desiredHeading = nav_kernel::normalizeAngle(
        teleop_reference_->headingMap - teleop_reference_->directionBody);
    if (std::abs(intent.wz) > 1e-6)
      follower_state.desiredYawRate = intent.wz;
  }
  follower_state.params = config_.follower;

  const nav_kernel::FollowerOutput control = follower_.follow(plan, follower_state);
  output.cmd_vel = control.cmd;
  output.tracking = control.tracking;
  output.trajectory_frozen = control.executionFrozen;
  traj_frozen_ = control.executionFrozen;
  output.near_field_stop = false;
  output.reason = control.executionFrozen
                      ? (control.awaitingTrajectory
                             ? "teleop_assist_speed_replan"
                             : control.directionTransition
                                   ? "teleop_assist_direction_transition"
                                   : "teleop_assist_heading_alignment")
                      : "teleop_assist_spline_ready";
  return output;
}

}  // namespace lingtu::nav::navigation
