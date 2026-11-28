#pragma once

#include <lingtu/settings.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "navigation/recovery.hpp"
#include "navigation/route.hpp"
#include "planning/local/planner.hpp"
#include "tracking/follower.hpp"

extern "C" {
struct LtNavBlockageGateHandle;
}

namespace lingtu::nav::navigation {


// Executes an admitted map-frame route or assisted-teleop intent through local
// planning and spline tracking. Produces pre-safety motion intent; this class
// neither computes global routes nor publishes commands to the robot.
struct ExecutorConfig {
  double corridor_lookahead_m{::lingtu::settings::follower::native_nav::corridor_lookahead_m};
  double waypoint_reached_m{::lingtu::settings::follower::native_nav::waypoint_reached_m};
  double goal_reached_m{::lingtu::settings::follower::native_nav::goal_reached_m};
  double goal_height_tolerance_m{::lingtu::settings::follower::native_nav::goal_height_tolerance_m};
  double max_speed{::lingtu::settings::limits::native_nav::follower::max_speed_mps};
  double teleop_intent_horizon_m{::lingtu::settings::teleop::native_nav::teleop::horizon_m};
  double teleop_intent_max_deviation_deg{::lingtu::settings::teleop::native_nav::teleop::max_deviation_deg};
  nav_kernel::FollowerParams follower{};
  StairTraversalConfig stairs{};
  std::shared_ptr<const collision::Body> body{};
  // Continuous local blockage before requesting a global detour instead of
  // waiting for SCAN's 1000-attempt emergency-stop counter.
  double local_block_replan_timeout_s{1.0};
  RecoveryConfig recovery{};
};

struct ExecutionOutput {
  bool active{false};
  bool goal_reached{false};
  bool path_found{false};
  bool near_field_stop{false};
  bool trajectory_frozen{false};
  bool planning_failed{false};
  RecoveryStatus recovery{RecoveryStatus::Idle};
  RecoveryPhase recovery_phase{RecoveryPhase::Idle};
  bool recovery_escaping{false};
  // Map-frame route point (and optional clustered span radius) found occupied
  // when planning_failed was set, with the live obstacle generation that
  // observed it; empty when the failure could not be placed on the route.
  std::optional<nav_kernel::Vec3> blocked_point;
  std::optional<double> blocked_radius_m;
  std::uint64_t blocked_obstacle_generation{0};
  // Public failure names are owned by the producing boundary:
  // local_no_path/local_blocked/local_near_field_stop come from the local
  // planner.
  std::string reason{"not_configured"};
  int slow_down{0};
  std::size_t target_index{0};
  double target_distance_m{0.0};
  nav_kernel::Vec3 target{};
  std::vector<nav_kernel::Vec3> local_path_body;
  std::vector<nav_kernel::Vec3> local_path_map;
  nav_kernel::LocalPlannerDebugSnapshot local_planner_debug;
  nav_kernel::Twist cmd_vel{};
  nav_kernel::FollowerTracking tracking{};
  std::size_t prediction_count{0};
  StairTraversalOutput stairs{};
  std::uint64_t route_generation{0};
};

struct ExecutionObservation {
  std::uint64_t frame_epoch{0};
  std::uint64_t cloud_generation{0};
  double odom_stamp_s{0.0};
  double cloud_stamp_s{0.0};
  nav_kernel::Vec3 body_linear_velocity{};
  double body_yaw_rate{0.0};
  bool body_velocity_valid{false};
  std::shared_ptr<const collision::Body> body_geometry{};
  nav_kernel::LocalCollisionMapView collision{};
  nav_kernel::PlanClockMode clock_mode{nav_kernel::PlanClockMode::Steady};
  nav_kernel::PredictionView predictions{};
  std::shared_ptr<const std::vector<lingtu::maps::NoGoRegion>> no_go_regions{};
};

enum class ExecutionMode {
  Route,
  MotionIntent,
  Recovery,
};

struct ExecutionInput {
  ExecutionMode mode{ExecutionMode::Route};
  nav_kernel::Pose mapBody{};
  double timestampS{0.0};
  ExecutionObservation observation{};
  nav_kernel::Twist motionIntent{};
  StairProfileFeedback stairProfile{};
};

class Executor {
 public:
  Executor(ExecutorConfig config, nav_kernel::LocalPlanner planner);

  void setRoute(Route route);
  void clear();
  void setSpeedLimit(double max_speed_mps);
  ExecutionOutput tick(const ExecutionInput &input);

  [[nodiscard]] bool hasRoute() const noexcept { return !route_.empty(); }
  [[nodiscard]] bool hasStairTransition() const { return stairs_.pending(); }
  StairTraversalOutput tickStairTransition(
      const nav_kernel::Pose &body, const ExecutionObservation &observation,
      double timestamp_s, const StairProfileFeedback &feedback);
  [[nodiscard]] double activeMaxSpeedMps() const noexcept { return active_max_speed_mps_; }
  [[nodiscard]] std::shared_ptr<const collision::Body> body() const { return config_.body; }
  [[nodiscard]] std::shared_ptr<const collision::Body> activeBody() const {
    return route_body_ ? route_body_ : config_.body;
  }
  void pauseLinearMotion();
  void stopLinearMotion();
  // Reset local execution while retaining the admitted route and goal.
  void resetMotion();
  void resetRecovery() noexcept;
  void resumeRoute();

 private:
  struct TeleopReference {
    nav_kernel::Vec3 corridorOrigin{};
    nav_kernel::Vec3 guideStart{};
    nav_kernel::Vec3 guideTarget{};
    double headingMap{0.0};
    double directionBody{0.0};
    double dirX{1.0};
    double dirY{0.0};
    bool operatorTurning{false};
    bool rejoining{false};
  };

  static std::vector<nav_kernel::Vec3> planningPathToBody(
      const nav_kernel::Pose &body, const std::vector<nav_kernel::Vec3> &path);
  static nav_kernel::LocalPlanRequest makeLocalPlanRequest(
      const nav_kernel::Pose &vehicle, const std::vector<nav_kernel::Vec3> &route,
      const std::vector<nav_kernel::Vec3> *reference_route, std::uint64_t route_generation,
      nav_kernel::LocalKinematicState kinematics, const ExecutionObservation &observation,
      double timestamp_s, bool execution_frozen,
      const nav_kernel::LocalMotionIntent *intent = nullptr);

  ExecutionOutput tickRoute(const nav_kernel::Pose &map_body,
                            double timestamp_s,
                            ExecutionObservation observation);
  ExecutionOutput tickIntent(const nav_kernel::Pose &map_body,
                             const nav_kernel::Twist &intent,
                             double timestamp_s,
                             ExecutionObservation observation);
  ExecutionOutput tickRecovery(const nav_kernel::Pose &map_body,
                               double timestamp_s,
                               ExecutionObservation observation);

  void buildReference(const nav_kernel::Pose &map_body);
  nav_kernel::LocalKinematicState planningKinematics(
      const nav_kernel::Pose &map_body, const ExecutionObservation &observation,
      double timestamp_s);
  bool atGoal(const nav_kernel::Pose &body) const;
  void resetLocalPlanning(bool full_follower_reset = false);

  ExecutorConfig config_;
  nav_kernel::LocalPlanner local_planner_;
  RotateRecovery recovery_;
  StairTraversal stairs_;
  StairTraversalOutput stair_step_;
  nav_kernel::Follower follower_{};

  std::vector<nav_kernel::Vec3> route_;
  std::vector<nav_kernel::Vec3> reference_;
  std::shared_ptr<const collision::Body> route_body_{};
  std::optional<double> route_support_height_m_;
  std::optional<double> route_support_tolerance_m_;
  std::optional<nav_kernel::Vec3> requested_goal_;
  std::optional<std::uint64_t> reference_epoch_;
  std::optional<TeleopReference> teleop_reference_;

  std::uint64_t generation_{0};
  double active_goal_reached_m_{0.35};
  double active_max_speed_mps_{nav_kernel::kDefaultLinearSpeedMps};
  std::size_t progress_{0};

  struct BlockageGateHandle {
    LtNavBlockageGateHandle *ptr{nullptr};
    BlockageGateHandle();
    ~BlockageGateHandle() noexcept;
    BlockageGateHandle(const BlockageGateHandle &) = delete;
    BlockageGateHandle &operator=(const BlockageGateHandle &) = delete;
    BlockageGateHandle(BlockageGateHandle &&other) noexcept;
    BlockageGateHandle &operator=(BlockageGateHandle &&other) noexcept;
  };

  nav_kernel::Vec3 previous_planning_velocity_{};
  double velocity_stamp_s_{-1.0};
  std::uint64_t previous_kinematics_frame_epoch_{0};
  bool traj_frozen_{false};
  bool intent_mode_{false};
  bool stair_landing_aligning_{false};
  BlockageGateHandle blockage_gate_{};
};

}  // namespace lingtu::nav::navigation
