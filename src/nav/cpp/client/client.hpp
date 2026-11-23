#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "client_export.h"
#include "message/protocol/external.hpp"

namespace lingtu::nav::commands {

struct NavigationStateSnapshot {
  double timestamp_s{0.0};
  std::string frame_id;
  std::string boot_id;
  std::uint64_t sequence{0U};
  std::int32_t control_mode{0};
  bool teleop_local_planner{false};
  std::int32_t lifecycle_state{0};
  std::string active_task_id;
  std::string active_request_id;
  std::uint64_t goal_epoch{0U};
  std::string map_id;
  std::int64_t map_content_epoch{0};
  std::int32_t planning_state{0};
  std::int32_t execution_state{0};
  std::int32_t recovery_state{0};
  float progress{-1.0F};
  std::string authority;
  std::string hold_reason;
  std::string failure_code;
};

struct NavigationGoalStatusSnapshot {
  double timestamp_s{0.0};
  std::string frame_id;
  std::string boot_id;
  std::uint64_t sequence{0U};
  std::string task_id;
  std::string request_id;
  std::int32_t state{0};
  std::uint64_t goal_epoch{0U};
  std::string reason;
};

struct SlamCommandResponse {
  bool success{false};
  bool map_loaded{false};
  std::string request_id;
  std::string action;
  std::string engine;
  std::string state;
  std::string message;
  double quality{-1.0};
};

struct NavigationCommandReceipt {
  std::string task_id;
  std::string request_id;
  bool accepted{false};
  std::int32_t kind{0};
  std::string reason;
  double endpoint_timestamp_s{0.0};
  std::string diagnostic;
};

struct InspectionTaskCommandReceipt {
  std::string task_id;
  std::string request_id;
  bool accepted{false};
  std::int32_t kind{0};
  std::string reason;
  double endpoint_timestamp_s{0.0};
  std::string diagnostic;
};

struct ExplorationCommandReceipt {
  bool accepted{false};
  std::string request_id;
  std::string exploration_run_id;
  std::string reason;
  bool duplicate{false};
};

// Immutable native inspection task fact. This carries the endpoint replay
// cursor so the Host can surface a delivery gap instead of inferring progress
// from command ACKs or snapshots.
struct InspectionTaskEventSnapshot {
  double timestamp_s{0.0};
  std::string frame_id;
  std::string boot_id;
  std::uint64_t event_sequence{0U};
  std::int32_t kind{0};
  std::string task_id;
  std::string request_id;
  std::int32_t state{0};
  std::string map_id;
  std::int64_t map_content_epoch{0};
  std::string route_id;
  std::uint64_t route_revision{0U};
  std::uint32_t point_index{0U};
  std::uint32_t point_count{0U};
  std::uint32_t loop_index{0U};
  std::uint32_t retry_count{0U};
  std::string action;
  std::string action_request_id;
  std::string evidence_id;
  std::string reason;
};

struct ExplorationRunEventSnapshot {
  double timestamp_s{0.0};
  std::string frame_id;
  std::string boot_id;
  std::uint64_t event_sequence{0U};
  std::int32_t kind{0};
  std::string exploration_run_id;
  std::string start_request_id;
  std::string command_request_id;
  std::string product_session_id;
  std::int32_t state{0};
  std::string route;
  std::string map_id;
  std::int64_t map_content_epoch{0};
  std::string reason;
  bool motion_stop_confirmed{false};
  std::string motion_stop_reason;
};

struct OperatorMotionCommandReceipt {
  bool accepted{false};
  std::int32_t action{0};
  std::string request_id;
  std::string source_id;
  std::uint64_t source_epoch{0U};
  std::uint64_t source_sequence{0U};
  std::uint64_t accepted_sequence{0U};
  std::uint64_t final_output_sequence{0U};
  double endpoint_timestamp_s{0.0};
  std::string reason;
};

struct OperatorMotionStatusSnapshot {
  double timestamp_s{0.0};
  std::string active_source_id;
  std::uint64_t active_source_epoch{0U};
  bool has_active_authority{false};
  bool holding{false};
  bool has_active_sample{false};
  std::uint64_t last_sample_sequence{0U};
  std::uint64_t admitted_sequence{0U};
  std::uint64_t final_output_sequence{0U};
  std::string authority_reason;
  std::string input_gate_reason;
  double received_age_ms{0.0};
  bool fresh{false};
};

struct PathPoint {
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct PathSnapshot {
  double timestamp_s{0.0};
  std::string frame_id;
  std::uint64_t receive_sequence{0U};
  std::vector<PathPoint> points;
};

struct PlanResult {
  double timestamp_s{0.0};
  std::string frame_id;
  std::string request_id;
  bool feasible{false};
  bool start_valid{false};
  std::string reason;
  double elapsed_ms{0.0};
  std::string planner;
  PathPoint start;
  PathPoint goal;
  std::vector<PathPoint> path;
};

struct SemanticCameraView {
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double range_m{0.0};
  double horizontal_fov_rad{0.0};
};

struct SemanticViewCandidate {
  PathPoint position;
  double yaw{0.0};
  double score{0.0};
  double route_cost_m{0.0};
  std::uint32_t visible_cells{0U};
};

struct SemanticViewResult {
  double timestamp_s{0.0};
  std::string frame_id;
  std::string request_id;
  std::string boot_id;
  std::string map_id;
  std::int64_t map_content_epoch{0};
  std::uint64_t frame_epoch{0U};
  double reference_z{0.0};
  bool available{false};
  bool geometry_exhausted{false};
  std::string reason;
  std::vector<SemanticViewCandidate> candidates;
};

// Latest measured joints for display, independent of navigation authority.
struct JointStateSnapshot {
  double timestamp_s{0.0};
  std::string robot_model;
  std::uint32_t joint_count{0U};
  std::array<std::string, 12> names;
  std::array<double, 12> position{};
  std::array<double, 12> velocity{};
  std::array<double, 12> effort{};
};

// Latest native /nav/traversability control-risk grid. The native endpoint
// remains its only producer with motion-control authority.
struct TraversabilityGridSnapshot {
  double timestamp_s{0.0};
  std::string frame_id;
  std::uint64_t receive_sequence{0U};
  std::uint64_t reset_epoch{1U};
  std::uint32_t width{0U};
  std::uint32_t height{0U};
  float resolution{0.0F};
  double origin_x{0.0};
  double origin_y{0.0};
  double origin_z{0.0};
  double yaw{0.0};
  std::vector<std::uint8_t> cells;
};

struct MapScenePoint {
  float x{0.0F};
  float y{0.0F};
  float z{0.0F};
  float intensity{0.0F};
};

struct MapSceneGridSnapshot {
  std::uint32_t width{0U};
  std::uint32_t height{0U};
  float resolution{0.0F};
  double origin_x{0.0};
  double origin_y{0.0};
  double origin_z{0.0};
  double origin_qx{0.0};
  double origin_qy{0.0};
  double origin_qz{0.0};
  double origin_qw{1.0};
  std::vector<float> cells;
};

struct MapSceneSnapshot {
  double timestamp_s{0.0};
  std::string frame_id;
  std::string producer_boot_id;
  std::uint64_t receive_sequence{0U};
  std::uint64_t reset_epoch{0U};
  std::uint64_t observation_sequence{0U};
  std::uint64_t generation{0U};
  bool live{false};
  double sensor_x{0.0};
  double sensor_y{0.0};
  double sensor_z{0.0};
  double sensor_qx{0.0};
  double sensor_qy{0.0};
  double sensor_qz{0.0};
  double sensor_qw{1.0};
  std::size_t payload_bytes{0U};
  std::vector<MapScenePoint> live_points;
  std::vector<MapScenePoint> voxel_points;
  std::vector<MapScenePoint> accumulated_points;
  MapSceneGridSnapshot occupancy;
  MapSceneGridSnapshot elevation;
  MapSceneGridSnapshot esdf;
  MapSceneGridSnapshot surface_projection;
  MapSceneGridSnapshot ground_height;
  MapSceneGridSnapshot ground_roughness;
  MapSceneGridSnapshot ground_support;
};

struct MapSceneHealthSnapshot {
  std::uint64_t received_samples{0U};
  std::uint64_t valid_samples{0U};
  std::uint64_t stale_samples{0U};
  std::uint64_t invalid_samples{0U};
  std::uint64_t capacity_rejections{0U};
  std::uint64_t replaced_samples{0U};
  std::uint64_t last_receive_sequence{0U};
  std::uint64_t last_generation{0U};
  double last_sample_timestamp_s{0.0};
  bool pending{false};
  std::string last_error;
  std::uint64_t state_received_samples{0U};
  std::uint64_t state_valid_samples{0U};
  std::uint64_t state_stale_samples{0U};
  std::uint64_t state_invalid_samples{0U};
  double state_timestamp_s{0.0};
  std::string state_producer_boot_id;
  bool state_received{false};
  bool state_running{false};
  bool state_live{false};
  bool state_required_publications_ready{false};
  bool state_current_generation_published{false};
  bool state_capacity_limited{false};
  std::uint64_t state_reset_epoch{0U};
  std::uint64_t state_observation_sequence{0U};
  std::uint64_t state_generation{0U};
  std::uint64_t state_scene_published_generation{0U};
  std::string state_error;
};

class LINGTU_NAV_CLIENT_API Client {
 public:
  class LINGTU_NAV_CLIENT_API NavigationCommands {
   public:
    [[nodiscard]] NavigationCommandReceipt startTask(
        double x,
        double y,
        double z,
        double yaw,
        int timeout_ms = 1000,
        const std::string& task_id = {},
        const std::string& request_id = {},
        double max_speed_mps = 0.0,
        double acceptance_radius_m = 0.0,
        const std::string& map_id = {},
        std::int64_t map_content_epoch = 0,
        bool continue_motion = false);
    [[nodiscard]] PlanResult preview(
        double x,
        double y,
        double z,
        int timeout_ms = 1000,
        const std::string& request_id = {},
        double acceptance_radius_m = 0.0);
    [[nodiscard]] NavigationCommandReceipt cancelTask(
        const std::string& task_id,
        const std::string& reason,
        int timeout_ms = 1000,
        const std::string& request_id = {});
    [[nodiscard]] NavigationCommandReceipt pauseTask(
        const std::string& task_id,
        const std::string& reason,
        int timeout_ms = 1000,
        const std::string& request_id = {});
    [[nodiscard]] NavigationCommandReceipt resumeTask(
        const std::string& task_id,
        const std::string& reason,
        int timeout_ms = 1000,
        const std::string& request_id = {});
    [[nodiscard]] NavigationCommandReceipt setTaskSpeedLimit(
        const std::string& task_id,
        double max_speed_mps,
        int timeout_ms = 1000,
        const std::string& request_id = {});
    [[nodiscard]] NavigationCommandReceipt selectPlanner(
        const std::string& name,
        int timeout_ms = 10000,
        const std::string& request_id = {});
    [[nodiscard]] NavigationCommandReceipt configureMode(
        std::int32_t control_mode,
        bool teleop_local_planner,
        const std::string& map_path = {},
        const std::string& map_id = {},
        std::int64_t map_content_epoch = 0,
        const std::string& map_frame = "map",
        const std::string& mode_name = {},
        const std::string& reason = "mode_switch",
        int timeout_ms = 10000,
        const std::string& request_id = {});
    [[nodiscard]] NavigationCommandReceipt prewarmMap(
        const std::string& map_path,
        const std::string& map_id,
        std::int64_t map_content_epoch,
        const std::string& map_frame = "map",
        const std::string& reason = "save_map_prewarm",
        int timeout_ms = 2000,
        const std::string& request_id = {});
    void stop(
        const std::string& reason,
        int timeout_ms = 1000,
        const std::string& request_id = {});
    void estop(
        const std::string& reason,
        int timeout_ms = 1000,
        const std::string& request_id = {});
    void clearEstop(
        const std::string& reason,
        int timeout_ms = 1000,
        const std::string& request_id = {});
    [[nodiscard]] NavigationCommandReceipt
    resumeAutonomyWithReceipt(const std::string &reason, int timeout_ms = 1000,
                              const std::string &request_id = {});
    [[nodiscard]] NavigationCommandReceipt stand(
        const std::string &reason, int timeout_ms = 10000, const std::string &request_id = {});
    [[nodiscard]] NavigationCommandReceipt sit(
        const std::string &reason, int timeout_ms = 10000, const std::string &request_id = {});
    [[nodiscard]] NavigationCommandReceipt enableMotors(
        const std::string &reason, int timeout_ms = 10000, const std::string &request_id = {});
    [[nodiscard]] NavigationCommandReceipt disableMotors(
        const std::string &reason, int timeout_ms = 10000, const std::string &request_id = {});
    [[nodiscard]] NavigationCommandReceipt switchProfile(
        const std::string &name, const std::string &reason, int timeout_ms = 10000,
        const std::string &request_id = {});
    [[nodiscard]] NavigationCommandReceipt externalControl(
        std::int32_t kind, const std::string &session_id, const std::string &reason,
        int timeout_ms, const std::string &request_id);
    void resumeAutonomy(
        const std::string& reason,
        int timeout_ms = 1000,
        const std::string& request_id = {});

   private:
    friend class Client;
    explicit NavigationCommands(Client& owner) : owner_(owner) {}
    Client& owner_;
  };

  class LINGTU_NAV_CLIENT_API ExplorationCommands {
   public:
    ExplorationCommandReceipt start(
        const std::string& exploration_run_id,
        const std::string&product_session_id,
        const std::string& reason = "operator_start",
        int timeout_ms = 1000,
        const std::string& request_id = {});
    ExplorationCommandReceipt pause(
        const std::string& exploration_run_id,
        const std::string&product_session_id,
        const std::string& reason = "operator_pause",
        int timeout_ms = 1000,
        const std::string& request_id = {});
    ExplorationCommandReceipt resume(
        const std::string& exploration_run_id,
        const std::string&product_session_id,
        const std::string& reason = "operator_resume",
        int timeout_ms = 1000,
        const std::string& request_id = {});
    ExplorationCommandReceipt stop(
        const std::string& exploration_run_id,
        const std::string&product_session_id,
        const std::string& reason = "operator_stop",
        int timeout_ms = 1000,
        const std::string& request_id = {});

    ExplorationCommandReceipt setDirectedTarget(
        double x,
        double y,
        double ttl_s,
        const std::string& exploration_run_id,
        const std::string&product_session_id,
        const std::string& reason = "operator_directed_explore",
        int timeout_ms = 1000,
        const std::string& request_id = {});
    ExplorationCommandReceipt clearDirectedTarget(
        const std::string& exploration_run_id,
        const std::string&product_session_id,
        const std::string& reason = "operator_clear_directed_explore",
        int timeout_ms = 1000,
        const std::string& request_id = {});
    ExplorationCommandReceipt configureRoute(
        const std::string& route,
        const std::string& product_session_id,
        const std::string& map_id = {},
        std::int64_t map_content_epoch = 0,
        const std::string& map_frame = "map",
        const std::string& occupancy_path = {},
        const std::string& reason = "mode_switch",
        int timeout_ms = 5000,
        const std::string& request_id = {});

   private:
    friend class Client;
    explicit ExplorationCommands(Client& owner) : owner_(owner) {}
    Client& owner_;
  };

  class LINGTU_NAV_CLIENT_API InspectionCommands {
   public:
    [[nodiscard]] InspectionTaskCommandReceipt startTask(
        const std::string& task_id,
        const std::string& route_id,
        std::uint64_t route_revision = 0,
        int timeout_ms = 1000,
        const std::string& request_id = {});
    [[nodiscard]] InspectionTaskCommandReceipt pauseTask(
        const std::string& task_id,
        const std::string& reason = "operator_pause",
        int timeout_ms = 1000,
        const std::string& request_id = {});
    [[nodiscard]] InspectionTaskCommandReceipt resumeTask(
        const std::string& task_id,
        const std::string& reason = "operator_resume",
        int timeout_ms = 1000,
        const std::string& request_id = {});
    [[nodiscard]] InspectionTaskCommandReceipt cancelTask(
        const std::string& task_id,
        const std::string& reason = "operator_cancel",
        int timeout_ms = 1000,
        const std::string& request_id = {});
   private:
    friend class Client;
    explicit InspectionCommands(Client& owner) : owner_(owner) {}
    Client& owner_;
  };

  class LINGTU_NAV_CLIENT_API OperatorMotionCommands {
   public:
    [[nodiscard]] OperatorMotionCommandReceipt claimWithReceipt(
        const std::string& source_id,
        std::uint64_t source_epoch,
        std::uint64_t sequence,
        std::uint32_t lease_ttl_ms,
        int timeout_ms = 1000,
        const std::string& request_id = {});
    void claim(
        const std::string& source_id,
        std::uint64_t source_epoch,
        std::uint64_t sequence,
        std::uint32_t lease_ttl_ms,
        int timeout_ms = 1000,
        const std::string& request_id = {});
    void sample(
        const std::string& source_id,
        std::uint64_t source_epoch,
        std::uint64_t sequence,
        double vx,
        double vy,
        double wz,
        bool deadman = true,
        std::uint32_t freshness_budget_ms = 350,
        int timeout_ms = 1000,
        const std::string& request_id = {},
        bool manual_mode = false);
    [[nodiscard]] OperatorMotionCommandReceipt holdWithReceipt(
        const std::string& source_id,
        std::uint64_t source_epoch,
        std::uint64_t sequence,
        const std::string& reason = "operator_hold",
        int timeout_ms = 1000,
        const std::string& request_id = {});
    void hold(
        const std::string& source_id,
        std::uint64_t source_epoch,
        std::uint64_t sequence,
        const std::string& reason = "operator_hold",
        int timeout_ms = 1000,
        const std::string& request_id = {});
    [[nodiscard]] OperatorMotionCommandReceipt releaseWithReceipt(
        const std::string& source_id,
        std::uint64_t source_epoch,
        std::uint64_t sequence,
        const std::string& reason = "operator_release",
        int timeout_ms = 1000,
        const std::string& request_id = {});
    void release(
        const std::string& source_id,
        std::uint64_t source_epoch,
        std::uint64_t sequence,
        const std::string& reason = "operator_release",
        int timeout_ms = 1000,
        const std::string& request_id = {});

   private:
    friend class Client;
    explicit OperatorMotionCommands(Client& owner) : owner_(owner) {}
    Client& owner_;
  };

  explicit Client(int domain_id);
  ~Client();

  Client(const Client&) = delete;
  Client& operator=(const Client&) = delete;
  Client(Client&&) = delete;
  Client& operator=(Client&&) = delete;

  NavigationCommands& navigation() noexcept { return navigation_; }
  ExplorationCommands& exploration() noexcept { return exploration_; }
  InspectionCommands& inspection() noexcept { return inspection_; }
  OperatorMotionCommands& operatorMotion() noexcept { return operator_motion_; }
  [[nodiscard]] std::optional<NavigationStateSnapshot>
  latestNavigationState() const;
  // Ownership fields are last-observed facts; use them only while fresh.
  [[nodiscard]] std::optional<OperatorMotionStatusSnapshot>
  latestOperatorMotionStatus(std::uint32_t max_age_ms = 250) const;
  [[nodiscard]] std::optional<lingtu::message::ExternalState> externalStatus() const;
  bool externalFrame(const lingtu::message::ExternalFrame &frame, bool heartbeat = false);
  [[nodiscard]] bool takeNavigationGoalStatus(
      NavigationGoalStatusSnapshot* status);
  [[nodiscard]] bool takeInspectionTaskEvent(
      InspectionTaskEventSnapshot* event);
  [[nodiscard]] bool takeExplorationRunEvent(
      ExplorationRunEventSnapshot* event);
  [[nodiscard]] std::optional<NavigationGoalStatusSnapshot>
  navigationGoalStatus(const std::string& request_id) const;
  [[nodiscard]] std::optional<NavigationGoalStatusSnapshot>
  navigationTaskStatus(const std::string& task_id) const;
  [[nodiscard]] bool takeGlobalPath(PathSnapshot* path);
  [[nodiscard]] bool takeLocalPath(PathSnapshot* path);
  [[nodiscard]] bool takeTraversability(TraversabilityGridSnapshot *grid);
  [[nodiscard]] bool takeJointState(JointStateSnapshot *state);
  [[nodiscard]] bool takeMapScene(MapSceneSnapshot* scene);
  [[nodiscard]] MapSceneHealthSnapshot mapSceneHealth() const;
  [[nodiscard]] SemanticViewResult querySemanticViews(
      const std::string& boot_id,
      const std::string& map_id,
      std::int64_t map_content_epoch,
      const std::string& frame_id,
      std::uint64_t frame_epoch,
      double reference_z,
      double camera_range_m,
      double camera_horizontal_fov_rad,
      const std::vector<SemanticCameraView>& views,
      int timeout_ms = 3000);
  [[nodiscard]] SlamCommandResponse slamCommand(
      const std::string& action,
      const std::string& map_path = {},
      bool has_initial_pose = false,
      double x = 0.0,
      double y = 0.0,
      double z = 0.0,
      double yaw = 0.0,
      int timeout_ms = 20000,
      const std::string& request_id = {});

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  NavigationCommands navigation_;
  ExplorationCommands exploration_;
  InspectionCommands inspection_;
  OperatorMotionCommands operator_motion_;
};

}  // namespace lingtu::nav::commands
