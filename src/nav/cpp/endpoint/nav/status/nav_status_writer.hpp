#pragma once

#include <lingtu/settings.hpp>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "planning/global/contract.hpp"
#include "command/ingress.hpp"
#include "input/obstacle.hpp"
#include "nav_kernel/types.hpp"
#include "planning/local/planner.hpp"
#include "input/gate.hpp"
#include "status/control_loop_health.hpp"
#include "status/status_snapshot_file_writer.hpp"
#include "tracking/follower.hpp"

namespace nav_kernel {
struct LocalPlannerDebugSnapshot;
}

namespace lingtu::nav::endpoint {

struct TraversabilityGrid;

struct StatusWriterConfig {
  std::string control_mode{"autonomy"};
  std::string global_planner{"octoplanner3d"};
  std::string local_planner{"scan"};
  std::string product;
  std::string product_session_id;
  int domain_id{0};
  double tick_hz{0.0};
  double max_speed_mps{0.0};
  double min_speed_mps{0.0};
  double max_accel_mps2{0.0};
  double follower_lookahead_m{0.0};
  double follower_goal_tolerance_m{0.0};
  double waypoint_reached_m{0.0};
  double goal_reached_m{0.0};
  double goal_height_tolerance_m{0.0};
  double corridor_lookahead_m{0.0};
  double nominal_dt_s{0.0};
  bool publish_cmd_vel{false};
  bool check_obstacle{true};
  bool use_traversability_cost{false};
  bool allow_teleop_takeover{false};
  bool teleop_local_planner{false};
  double teleop_planner_horizon_m{0.0};
  double teleop_planner_max_deviation_deg{0.0};
  bool operator_takeover_latched{false};
  std::string hold_reason{};
  std::string active_cmd_source{"none"};
  std::string path_library_dir;
  std::string map_path;
  std::string status_file;
  std::size_t max_obstacle_points{0};
  std::size_t local_planner_threads{0};
  double stop_confirmation_timeout_s{0.0};
  std::string stop_confirmation_evidence{"zero_output_and_odometry"};
  std::size_t local_map_debug_point_limit{0};
  double planner_obstacle_height_min_m{
      ::lingtu::settings::local::native_nav::local_planner_obstacle_height_min_m};
  double planner_obstacle_height_max_m{
      ::lingtu::settings::local::native_nav::local_planner_obstacle_height_max_m};
  double obstacle_voxel_size_m{0.0};
  double sensor_offset_x_m{0.0};
  double sensor_offset_y_m{0.0};
  double sensor_offset_z_m{0.0};
  double live_obstacle_decay_s{0.0};
  double live_obstacle_inflation_radius_m{0.0};
  double live_obstacle_layer_inflation_radius_m{0.0};
  double live_obstacle_ray_clear_max_range_m{0.0};
  double live_obstacle_ray_clearing_interval_s{0.0};
  std::size_t live_obstacle_max_clearing_rays{0};
  int live_obstacle_min_hits{1};
  bool live_obstacle_ray_clearing{false};
  double odom_max_age_s{0.0};
  double tf_max_age_s{0.0};
  double cloud_max_age_s{0.0};
  double local_collision_max_age_s{0.0};
  double traversability_max_age_s{0.0};
  double localization_health_max_age_s{0.0};
  double driver_control_max_age_s{0.0};
  double cloud_pose_max_gap_s{0.0};
  double input_future_tolerance_s{0.0};
  bool input_require_odom{true};
  bool input_require_cloud{true};
  bool input_require_local_collision{false};
  bool input_require_traversability{false};
  bool input_require_localization_health{false};
  lingtu::nav::plan::GlobalPlannerOptions octoplanner_options{};
};

struct PlanDiagnostics {
  bool seen{false};
  bool accepted{false};
  bool reached_goal{false};
  std::string reason{"no_goal_received"};
  std::size_t waypoints{0};
  double goal_error_m{-1.0};
  double elapsed_ms{0.0};
  nav_kernel::Vec3 start{};
  nav_kernel::Vec3 goal{};
};

struct LocalDiagnostics {
  std::size_t prediction_count{0};
  bool seen{false};
  bool active{false};
  bool goal_reached{false};
  bool path_found{false};
  bool near_field_stop{false};
  std::string reason{"not_seen"};
  int slow_down{0};
  std::size_t target_index{0};
  double target_distance_m{0.0};
  std::size_t local_path_points{0};
  bool final_safety_applied{false};
  bool final_safety_stopped{false};
  bool final_safety_slowed{false};
  bool final_safety_limited{false};
  std::string final_safety_reason{"not_applied"};
  double final_safety_obstacle_distance_m{-1.0};
  double final_safety_traversability_cost{-1.0};
  nav_kernel::Vec3 target{};
  nav_kernel::FollowerTracking tracking{};
  nav_kernel::Twist path_follower_cmd_vel{};
  nav_kernel::Twist cmd_vel{};
};

struct TeleopDiagnostics {
  bool seen{false};
  bool fresh{false};
  bool manual_mode{false};
  bool published{false};
  bool stopped{false};
  bool slowed{false};
  bool limited{false};
  std::string reason{"idle"};
  nav_kernel::Twist request{};
  nav_kernel::Twist output{};
  double age_s{-1.0};
  double obstacle_distance_m{-1.0};
  double traversability_cost{-1.0};
};

struct TimingDiagnostics {
  double loop_ms{0.0};
  double sensor_drain_ms{0.0};
  double sensor_take_ms{0.0};
  double sensor_apply_ms{0.0};
  double thread_cpu_ms{0.0};
  double operator_drain_ms{0.0};
  double command_drain_ms{0.0};
  double runtime_ms{0.0};
  double publish_ms{0.0};
  double input_callbacks_ms{0.0};
  double global_plan_ms{0.0};
  double cloud_convert_ms{0.0};
  // Last completed worker job, not time spent in the main control tick.
  double motion_update_last_ms{0.0};
  double obstacle_snapshot_last_ms{0.0};
  double teleop_gate_ms{0.0};
  double obstacle_merge_ms{0.0};
  double nav_tick_ms{0.0};
  double final_control_ms{0.0};
  double dds_write_ms{0.0};
  double status_log_ms{0.0};
  double status_snapshot_ms{0.0};
  double sleep_ms{0.0};
  double overrun_ms{0.0};
};

struct CloudSyncDiagnostics {
  std::uint64_t stamp_rejected{0};
  std::uint64_t pose_rejected{0};
  double last_stamp_age_s{-1.0};
  double last_pose_gap_s{-1.0};
};

struct FrameDiagnostics {
  std::uint64_t odom_rejected{0};
  std::uint64_t clock_rebases{0};
  std::uint64_t goal_rejected{0};
  std::uint64_t path_rejected{0};
  std::uint64_t grid_rejected{0};
  std::uint64_t teleop_rejected{0};
  std::string last_error{"none"};
  // Source-specific worker error. Cleared when the next motion snapshot succeeds.
  std::string motion_worker_error{};
};

struct OperatorMotionAckDiagnostics {
  bool observed{false};
  bool published{false};
  std::string source_id;
  std::uint64_t source_epoch{0};
  std::uint64_t source_sequence{0};
  std::string request_id;
  std::int32_t action{0};
  bool accepted{false};
  std::string reason{"none"};
  std::uint64_t accepted_sequence{0};
  std::uint64_t final_output_sequence{0};
};

struct OperatorMotionStatusDiagnostics {
  bool observed{false};
  bool published{false};
  std::string active_source_id;
  std::uint64_t active_source_epoch{0};
  bool has_active_authority{false};
  bool holding{false};
  bool has_active_sample{false};
  std::uint64_t last_sample_sequence{0};
  std::uint64_t admitted_sequence{0};
  std::uint64_t final_output_sequence{0};
  std::string authority_reason{"none"};
  std::string input_gate_reason{"not_received"};
  nav_kernel::Twist teleop_output{};
  nav_kernel::Twist final_cmd_vel{};
};

struct OperatorMotionTransportDiagnostics {
  std::uint64_t ack_sent{0};
  std::uint64_t ack_publish_failed{0};
  std::uint64_t status_sent{0};
  std::uint64_t status_publish_failed{0};
  OperatorMotionAckDiagnostics last_ack{};
  OperatorMotionStatusDiagnostics status{};
};

struct FinalOutputDiagnostics {
  std::string producer_boot_id;
  std::uint64_t output_sequence{0};
};

struct DriverControlDiagnostics {
  bool received{false};
  bool ready{false};
  std::string reason{"not_received"};
  bool zero_output{false};
};

struct MotionStopEvidenceDiagnostics {
  std::string state{"NOT_REQUESTED"};
  std::string reason{"not_requested"};
  std::uint64_t output_sequence{0U};
  double updated_at_s{0.0};
  std::string confirmation_state{"not_requested"};
  bool driver_state_observed{false};
  bool driver_zero_output{false};
  std::size_t quiet_odometry_samples{0U};
  std::size_t required_quiet_odometry_samples{0U};
  double last_linear_speed_mps{std::numeric_limits<double>::quiet_NaN()};
  double last_angular_speed_radps{std::numeric_limits<double>::quiet_NaN()};
  double linear_speed_threshold_mps{0.0};
  double angular_speed_threshold_radps{0.0};
};

class MotionStopEvidenceTracker {
 public:
  void confirmStop(std::uint64_t output_sequence, double updated_at_s);
  void observePublishedFinalOutput(std::uint64_t output_sequence,
                                   const nav_kernel::Twist &command, double updated_at_s);

  [[nodiscard]] const MotionStopEvidenceDiagnostics &snapshot() const noexcept;

 private:
  MotionStopEvidenceDiagnostics snapshot_{};
};

struct StatusCounters {
  std::uint64_t odom{0};
  std::uint64_t tf{0};
  std::uint64_t goals{0};
  std::uint64_t cancels{0};
  std::uint64_t map_clearing{0};
  std::uint64_t cloud_clearing{0};
  std::uint64_t clouds{0};
  std::uint64_t terrain_maps{0};
  std::uint64_t terrain_map_exts{0};
  std::uint64_t traversability{0};
  std::uint64_t teleop_commands{0};
  std::uint64_t teleop_outputs{0};
  std::uint64_t teleop_stops{0};
  std::uint64_t teleop_slows{0};
  std::uint64_t teleop_limited{0};
  std::uint64_t paths{0};
  std::uint64_t plan_failures{0};
  std::uint64_t outputs{0};
  std::uint64_t cmd_vel{0};
};

// A transport-free view of the endpoint state needed by periodic status.
// Large diagnostic and debug values remain caller-owned.
struct StatusRuntimeState {
  bool has_odom{false};
  bool has_map_odom_tf{false};
  bool path_active{false};
  bool estop_latched{false};
  std::string estop_reason{"clear"};
  bool operator_takeover_latched{false};
  bool teleop_request_active{false};
  std::string hold_reason{};
  FinalOutputDiagnostics final_output{};
  DriverControlDiagnostics driver_control{};
  MotionStopEvidenceDiagnostics motion_stop_evidence{};
  StatusCounters counters{};
  const InputGateState *input_gate{nullptr};
  const CloudSyncDiagnostics *cloud_sync{nullptr};
  const FrameDiagnostics *frames{nullptr};
  const OperatorMotionTransportDiagnostics *operator_motion_transport{nullptr};
  const SensorOrigin *last_sensor_origin{nullptr};
  const PlanDiagnostics *plan{nullptr};
  const LocalDiagnostics *local{nullptr};
  const TeleopDiagnostics *teleop{nullptr};
  const std::vector<nav_kernel::Vec3> *global_path{nullptr};
  const std::vector<nav_kernel::Vec3> *local_path{nullptr};
  const nav_kernel::LocalPlannerDebugSnapshot *local_planner_debug{nullptr};
  const TraversabilityGrid *local_map_traversability{nullptr};
  nav_kernel::LocalCollisionMapView local_collision_map{};
};

struct StatusSnapshotInput {
  StatusWriterConfig cfg{};
  double stamp_s{0.0};
  nav_kernel::Twist final_cmd_vel{};
  bool has_traversability{false};
  bool has_terrain_map{false};
  bool has_terrain_map_ext{false};
  StatusRuntimeState runtime{};
  const CommandDiagnostics *commands{nullptr};
  std::size_t live_obstacle_cells{0};
  MotionLayerStats motion_layer{};
  const std::vector<DynamicCluster> *dynamic_clusters{nullptr};
  std::size_t obstacle_points{0};
  const TimingDiagnostics *timing{nullptr};
  ControlLoopHealthSnapshot control_loop_health{};
  const std::vector<float> *local_map_obstacle_xyzh{nullptr};
};

void writeStatusSnapshot(StatusSnapshotFileWriter &snapshot_writer,
                         const StatusSnapshotInput &input);

}  // namespace lingtu::nav::endpoint
