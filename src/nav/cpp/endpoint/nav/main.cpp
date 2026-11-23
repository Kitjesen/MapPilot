#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "command/ingress.hpp"
#include "app/config/config.hpp"
#include "control/authority.hpp"
#include "control/autonomy.hpp"
#include "control/final.hpp"
#include "control/operator.hpp"
#include "control/teleop.hpp"
#include "dds/codec.hpp"
#include "dds/runtime.hpp"
#include "input/gate.hpp"
#include "input/planner.hpp"
#include "input/projector.hpp"
#include "input/stairs.hpp"
#include "app/inspection/commands.hpp"
#include "app/inspection/runtime.hpp"
#include "app/stair_profile.hpp"
#include "messages.h"
#include "nav/cpp/planning/global/octoplanner/octoplanner3d_core.hpp"
#include "nav/inspection/inspection.hpp"
#include "nav/inspection/store.hpp"
#include "navigation/executor.hpp"
#include "input/obstacle.hpp"
#include "app/goal/plan.hpp"
#include "app/goal/runtime.hpp"
#include "input/active/occupancy.hpp"
#include "input/active/octomap.hpp"
#include "app/rolling/effects.hpp"
#include "app/rolling/lifecycle.hpp"
#include "app/loop.hpp"
#include "app/state.hpp"
#include "app/time.hpp"
#include "safety/command.hpp"
#include "safety/geofence.hpp"
#include "safety/stop.hpp"
#include "status/control_loop_health.hpp"
#include "status/inspection_status_file_writer.hpp"
#include "app/semantic/view_query.hpp"
#include "status/nav_status_publisher.hpp"
#include "status/navigation_state.hpp"
#include "traversability/transform_buffer.hpp"

namespace {

std::atomic_bool g_running{true};
// The local risk topic is volatile with a 500 ms DDS lifespan. Its in-process
// cache must never outlive that contract, even if the map-risk gate allows a
// longer age.
constexpr double kLocalTraversabilityMaxAgeS = 0.5;
using lingtu::nav::endpoint::ActiveOctomapGate;
using lingtu::nav::endpoint::AutonomyActions;
using lingtu::nav::endpoint::AutonomyTick;
using lingtu::nav::endpoint::CliConfig;
using lingtu::nav::endpoint::CommandIngress;
using lingtu::nav::endpoint::commandSafetyConfig;
using lingtu::nav::endpoint::ControlLoopHealth;
using lingtu::nav::endpoint::ControlLoopHealthConfig;
using lingtu::nav::endpoint::ControlMode;
using lingtu::nav::endpoint::Dds;
using lingtu::nav::endpoint::DdsStatus;
using lingtu::nav::endpoint::EstopLatchStore;
using lingtu::nav::endpoint::FinalControl;
using lingtu::nav::endpoint::GeofenceManager;
using lingtu::nav::endpoint::GlobalPlannerBackend;
using lingtu::nav::endpoint::globalPlannerBackendName;
using lingtu::nav::endpoint::GlobalPlanTask;
using lingtu::nav::endpoint::GoalPlanActions;
using lingtu::nav::endpoint::GoalPlanController;
using lingtu::nav::endpoint::GoalPlanInspectionDecision;
using lingtu::nav::endpoint::GoalPlanMapIdentityResult;
using lingtu::nav::endpoint::GoalPlanPathActivation;
using lingtu::nav::endpoint::GoalPlanPathTolerance;
using lingtu::nav::endpoint::GoalPlanStatus;
using lingtu::nav::endpoint::GoalInterrupt;
using lingtu::nav::endpoint::GoalRuntime;
using lingtu::nav::endpoint::headerFrameId;
using lingtu::nav::endpoint::headerStampSeconds;
using lingtu::nav::endpoint::InputActions;
using lingtu::nav::endpoint::InputConfig;
using lingtu::nav::endpoint::InputGate;
using lingtu::nav::endpoint::InputGateConfig;
using lingtu::nav::endpoint::inputGateConfig;
using lingtu::nav::endpoint::InputProjector;
using lingtu::nav::endpoint::InspectionActiveMap;
using lingtu::nav::endpoint::InspectionCommandAck;
using lingtu::nav::endpoint::InspectionCommandActions;
using lingtu::nav::endpoint::InspectionCommandCommit;
using lingtu::nav::endpoint::InspectionCommandCoordinator;
using lingtu::nav::endpoint::InspectionRuntimeController;
using lingtu::nav::endpoint::InspectionStatusFileWriter;
using lingtu::nav::endpoint::InspectionStopResult;
using lingtu::nav::endpoint::LocalDiagnostics;
using lingtu::nav::endpoint::makePlanView;
using lingtu::nav::endpoint::MotionLayer;
using lingtu::nav::endpoint::MotionLayerConfig;
using lingtu::nav::endpoint::MotionStop;
using lingtu::nav::endpoint::MotionStopActions;
using lingtu::nav::endpoint::NavigationControlState;
using lingtu::nav::endpoint::NavigationStateTracker;
using lingtu::nav::endpoint::NavStatusPublisher;
using lingtu::nav::endpoint::NavStatusPublisherActions;
using lingtu::nav::endpoint::OperatorMotionAuthority;
using lingtu::nav::endpoint::parseArgs;
using lingtu::nav::endpoint::PlanConfig;
using lingtu::nav::endpoint::PlanData;
using lingtu::nav::endpoint::PlanDiagnostics;
using lingtu::nav::endpoint::runWithActiveOctomap;
using lingtu::nav::endpoint::StatusMotionLayerSample;
using lingtu::nav::endpoint::StatusPlannerSample;
using lingtu::nav::endpoint::StatusWriterConfig;
using lingtu::nav::endpoint::TeleopActions;
using lingtu::nav::endpoint::TeleopTick;
using lingtu::nav::endpoint::TimingDiagnostics;
using lingtu::nav::endpoint::TransformBuffer;
using CommandKind = lingtu::message::NavigationCommandKind;
using ExplorationSegmentAck = lingtu::nav::endpoint::ExplorationSegmentAck;
using ExplorationSegmentStatus = lingtu::nav::endpoint::ExplorationSegmentStatus;
using RollingSegmentAck = lingtu::nav::endpoint::RollingSegmentAck;
using RollingSegmentCommand = lingtu::nav::endpoint::RollingSegmentCommand;
using RollingSegmentCommandEvent = lingtu::nav::endpoint::RollingSegmentCommandEvent;
using RollingSegmentEffectActions = lingtu::nav::endpoint::RollingSegmentEffectActions;
using RollingSegmentEffectCoordinator = lingtu::nav::endpoint::RollingSegmentEffectCoordinator;
using RollingSegmentExecutionGrid = lingtu::nav::endpoint::RollingSegmentExecutionGrid;
using RollingSegmentGenericPreempt = lingtu::nav::endpoint::RollingSegmentGenericPreempt;
using RollingSegmentInstallPathEffect = lingtu::nav::endpoint::RollingSegmentInstallPathEffect;
using RollingSegmentLifecycle = lingtu::nav::endpoint::RollingSegmentLifecycle;
using RollingSegmentMotionOutcome = lingtu::nav::endpoint::RollingSegmentMotionOutcome;
using RollingSegmentMotionOutcomeKind = lingtu::nav::endpoint::RollingSegmentMotionOutcomeKind;
using RollingSegmentObserveExecutionGrid =
    lingtu::nav::endpoint::RollingSegmentObserveExecutionGrid;
using RollingSegmentObserveInvalidInput = lingtu::nav::endpoint::RollingSegmentObserveInvalidInput;
using RollingSegmentPublishPathEffect = lingtu::nav::endpoint::RollingSegmentPublishPathEffect;
using RollingSegmentRevalidate = lingtu::nav::endpoint::RollingSegmentRevalidate;
using RollingSegmentRuntimeContext = lingtu::nav::endpoint::RollingSegmentRuntimeContext;
using RollingSegmentShutdown = lingtu::nav::endpoint::RollingSegmentShutdown;
using RollingSegmentStatus = lingtu::nav::endpoint::RollingSegmentStatus;
using GoalState = lingtu::message::NavigationGoalState;
using OperatorMotionAction = lingtu::message::OperatorMotionAction;

void stopSignal(int) {
  g_running = false;
}

NavigationControlState navigationControlState(ControlMode mode) {
  switch (mode) {
    case ControlMode::Autonomy:
      return NavigationControlState::kAutonomy;
    case ControlMode::Teleop:
      return NavigationControlState::kTeleop;
    case ControlMode::TeleopAvoid:
      return NavigationControlState::kTeleopAvoid;
  }
  return NavigationControlState::kUnknown;
}


using lingtu::nav::endpoint::elapsedMs;
using lingtu::nav::endpoint::EndpointState;
using lingtu::nav::endpoint::kLayerInflationM;
using lingtu::nav::endpoint::LoopContext;
using lingtu::nav::endpoint::nowSeconds;
using lingtu::nav::endpoint::runLoop;
using lingtu::nav::endpoint::SteadyClock;
using lingtu::nav::endpoint::steadySeconds;
using lingtu::nav::endpoint::stringValue;

std::vector<nav_kernel::Vec3>
rollingSegmentPathToNav(const std::vector<lingtu::explore::Pose2D> &path, double map_z) {
  std::vector<nav_kernel::Vec3> result;
  result.reserve(path.size());
  for (const auto &waypoint : path) {
    result.push_back({waypoint.x, waypoint.y, map_z});
  }
  return result;
}

class MapPrewarmWorker {
 public:
  explicit MapPrewarmWorker(lingtu::nav::plan::GlobalPlannerOptions options)
      : options_(std::move(options)), thread_([this] { run(); }) {}

  ~MapPrewarmWorker() { stop(); }

  MapPrewarmWorker(const MapPrewarmWorker &) = delete;
  MapPrewarmWorker &operator=(const MapPrewarmWorker &) = delete;

  std::pair<bool, std::string> enqueue(const lingtu::nav::endpoint::CommandPayload &payload) {
    if (payload.map_path.empty()) {
      return {false, "map_path_required"};
    }
    if (payload.map_id.empty() || payload.map_content_epoch <= 0) {
      return {false, "invalid_map_identity"};
    }
    lingtu::nav::plan::MapIdentity identity;
    identity.map_id = payload.map_id;
    identity.content_epoch = payload.map_content_epoch;
    identity.frame_id = payload.map_frame.empty() ? "map" : payload.map_frame;

    ActiveOctomapGate probe(identity);
    const auto bound = probe.currentIdentity(payload.map_path);
    if (!bound.ok()) {
      return {false, "invalid_map_path:" + bound.reason};
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_) {
      return {false, "prewarm_stopping"};
    }
    if (busy_ || pending_.has_value()) {
      return {true, "prewarm_already_running"};
    }
    pending_ = Job{payload.map_path, std::move(identity)};
    cv_.notify_one();
    return {true, "prewarm_queued"};
  }

  void stop() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (stopping_) {
        return;
      }
      stopping_ = true;
      pending_.reset();
    }
    cv_.notify_all();
    if (thread_.joinable()) {
      thread_.join();
    }
  }

 private:
  struct Job {
    std::string map_path;
    lingtu::nav::plan::MapIdentity identity;
  };

  void run() {
    while (true) {
      Job job;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [&] { return stopping_ || pending_.has_value(); });
        if (stopping_) {
          return;
        }
        job = std::move(*pending_);
        pending_.reset();
        busy_ = true;
      }
      try {
        const auto started = std::chrono::steady_clock::now();
        ActiveOctomapGate gate(job.identity);
        const auto preflight = gate.prepare(job.map_path);
        if (!preflight.ok()) {
          std::fprintf(stderr, "navd prewarm: skipped map=%s reason=%s\n",
                       job.identity.map_id.c_str(), preflight.reason.c_str());
        } else {
          const auto cache_dir =
              std::filesystem::weakly_canonical(job.map_path).parent_path() / ".nav";
          octoplanner3d::runtime::PlannerSession session(cache_dir);
          session.prepare(preflight.artifact->loadPath(), preflight.artifact->identity(), options_);
          const double elapsed_ms = std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - started).count();
          std::fprintf(stderr, "navd prewarm: completed map=%s epoch=%lld duration_ms=%.1f\n",
                       job.identity.map_id.c_str(),
                       static_cast<long long>(job.identity.content_epoch), elapsed_ms);
        }
      } catch (const std::exception &exc) {
        std::fprintf(stderr, "navd prewarm: failed map=%s error=%s\n",
                     job.identity.map_id.c_str(), exc.what());
      } catch (...) {
        std::fprintf(stderr, "navd prewarm: failed map=%s error=unknown\n",
                     job.identity.map_id.c_str());
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        busy_ = false;
      }
    }
  }

  lingtu::nav::plan::GlobalPlannerOptions options_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::optional<Job> pending_;
  bool busy_{false};
  bool stopping_{false};
  std::thread thread_;
};

}  // namespace

int main(int argc, char **argv) {
  try {
    std::signal(SIGINT, stopSignal);
    std::signal(SIGTERM, stopSignal);

    CliConfig cfg = parseArgs(argc, argv);
    std::fprintf(stderr, "navd startup: config_parsed\n");
    std::fflush(stderr);
    auto active_octomap_gate = std::make_shared<ActiveOctomapGate>(cfg.map_identity);
    const auto planner_cache=cfg.map_path.empty() ? std::filesystem::path{} :
        std::filesystem::weakly_canonical(cfg.map_path).parent_path()/".nav";
    auto octomap_planner = std::make_shared<octoplanner3d::runtime::PlannerSession>(planner_cache);
    std::shared_ptr<const std::vector<lingtu::maps::NoGoRegion>> no_go_regions;
    std::unique_ptr<lingtu::nav::inspection::Store> inspection_store;
    if (!cfg.inspection_dir.empty()) {
      inspection_store = std::make_unique<lingtu::nav::inspection::Store>(cfg.inspection_dir);
    }
    std::fprintf(stderr, "navd startup: creating_dds_runtime\n");
    std::fflush(stderr);
    DdsStatus dds_status;
    // In-process Rust lingtu_nav_core builds the 3D rolling local obstacle map
    // directly from /slam/registered_cloud; always subscribe so online mode
    // switches from raw teleop into teleop_avoid/autonomy have live obstacles.
    constexpr bool read_obstacle_cloud = true;
    constexpr bool kReadDdsLocalCollision = false;
    Dds dds(cfg.domain_id, &dds_status, read_obstacle_cloud, cfg.use_simulation_clock,
            kReadDdsLocalCollision);
    std::fprintf(stderr, "navd startup: dds_runtime_ready\n");
    std::fflush(stderr);
    if (cfg.control_mode == ControlMode::Autonomy && !cfg.map_path.empty()) {
        auto preflight = active_octomap_gate->prepare(cfg.map_path);
        if (!preflight.ok()) {
          throw std::runtime_error("active OctoMap failed native Maps preflight: " +
                                   preflight.reason);
        }
        no_go_regions = preflight.artifact->noGoRegions();
        const auto prepare_started = std::chrono::steady_clock::now();
        octomap_planner->prepare(preflight.artifact->loadPath(),
                                 preflight.artifact->identity(), cfg.octoplanner_options);
        const double prepare_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - prepare_started).count();
        std::fprintf(stderr, "navd startup: octomap_planner_prepared duration_ms=%.3f\n",
                     prepare_ms);
    }
    MotionLayerConfig motion_config;
    motion_config.voxel_size_m = cfg.obstacle_voxel_size_m;
    motion_config.decay_s = cfg.live_obstacle_decay_s;
    motion_config.inflation_radius_m = kLayerInflationM;
    motion_config.ray_clear_max_range_m = cfg.live_obstacle_ray_clear_max_range_m;
    motion_config.ray_clearing_interval_s = cfg.live_obstacle_ray_clearing_interval_s;
    motion_config.max_clearing_rays = cfg.live_obstacle_max_clearing_rays;
    motion_config.min_hits = cfg.live_obstacle_min_hits;
    motion_config.dynamic_min_cells = cfg.dynamic_min_cells;
    motion_config.dynamic_min_speed_mps = cfg.dynamic_min_speed_mps;
    motion_config.dynamic_confirm_frames =
        static_cast<std::uint32_t>(cfg.dynamic_confirm_frames);
    motion_config.ray_clearing_enabled = cfg.live_obstacle_ray_clearing;
    MotionLayer live_obstacles(motion_config);
    const InputGateConfig gate_cfg = inputGateConfig(cfg);
    StatusWriterConfig status_cfg = buildStatusWriterConfig(cfg, gate_cfg);
    InspectionStatusFileWriter inspection_status_writer(cfg.inspection_dir);
    InputGate input_gate(gate_cfg);
    TransformBuffer pose_buffer;
    TransformBuffer map_odom_buffer;
    const double source_transform_max_gap_s =
        cfg.tf_max_age_s > 0.0 ? std::min(cfg.cloud_pose_max_gap_s, cfg.tf_max_age_s)
                               : cfg.cloud_pose_max_gap_s;
    GeofenceManager geofence(cfg.geofence_file);
    NavigationStateTracker navigation_state(
        navigationControlState(cfg.control_mode), cfg.teleop_local_planner);

    auto safety_config = commandSafetyConfig(cfg);
    lingtu::nav::navigation::ExecutorConfig executor_config =
        buildExecutorConfig(cfg);
    const nav_kernel::LocalPlannerParams local_planner_params =
        buildLocalPlannerParams(cfg);

    nav_kernel::LocalPlanner local_planner(local_planner_params);
    if (!local_planner.configure()) {
      throw std::runtime_error(
          "failed to configure local planner backend: " +
          std::string(nav_kernel::localPlannerBackendName(cfg.local_planner_backend)));
    }
    lingtu::nav::navigation::Executor executor(executor_config,
                                                std::move(local_planner));
    auto planner_lock = std::make_shared<std::mutex>();
    auto active_map_path = std::make_shared<std::string>(cfg.map_path);
    auto octomap_planner_slot =
        std::make_shared<std::shared_ptr<octoplanner3d::runtime::PlannerSession>>(octomap_planner);
    auto global_planner = [active_octomap_gate, octomap_planner_slot,
                           planner_lock,
                           active_map_path](const auto &request,
                                            const auto &cancel_check) {
      std::lock_guard<std::mutex> lock(*planner_lock);
      auto planner_session = *octomap_planner_slot;
      return runWithActiveOctomap(*active_octomap_gate, *active_map_path, request, cancel_check,
                                  [planner_session](const auto &map_path,
                                                    const auto &map_identity,
                                                    const auto &plan_request,
                                                    const auto &cancel) {
                                    return planner_session->run(map_path, map_identity,
                                                                plan_request, cancel);
                                  });
    };
    GlobalPlanTask plan_preview(global_planner);
    lingtu::nav::endpoint::SemanticViewQuery semantic_view_query(
        cfg.global_planner == GlobalPlannerBackend::OctoPlanner3D ? active_octomap_gate : nullptr,
        cfg.map_path, cfg.octoplanner_options);

    EndpointState state;
    state.no_go_regions = std::move(no_go_regions);
    std::optional<lingtu::nav::inspection::TaskEvent> inspection_recovery_event;
    if (inspection_store) {
      const auto checkpoint = inspection_store->LoadTaskEventCheckpoint();
      if (checkpoint.state == lingtu::nav::inspection::TaskEventCheckpointLoadState::kCorrupt ||
          checkpoint.state == lingtu::nav::inspection::TaskEventCheckpointLoadState::kIoError) {
        throw std::runtime_error("inspection task checkpoint load failed: " + checkpoint.reason);
      }
      if (checkpoint.loaded()) {
        const double recovery_time = nowSeconds();
        auto recovery = lingtu::nav::inspection::ReconcileTaskEventAfterRestart(
            *checkpoint.event, recovery_time);
        if (!recovery.ok) {
          throw std::runtime_error("inspection task checkpoint recovery failed: " +
                                   recovery.reason);
        }
        bool executor_restored = false;
        if (lingtu::nav::inspection::IsActiveRunState(checkpoint.event->status.state) &&
            !lingtu::nav::inspection::IsTerminalRunState(recovery.event.status.state)) {
          const auto route = inspection_store->Get(checkpoint.event->status.map_id,
                                                   checkpoint.event->status.route_id);
          if (route) {
            const auto restored = state.inspection_executor.Restore(
                *route, *checkpoint.event, recovery_time);
            if (restored.ok) {
              recovery = restored;
              executor_restored = true;
            } else {
              recovery.event.status.state = lingtu::nav::inspection::RunState::kFailed;
              recovery.event.status.reason = restored.reason;
            }
          } else {
            recovery.event.status.state = lingtu::nav::inspection::RunState::kFailed;
            recovery.event.status.reason = "restart_route_unavailable";
          }
        }
        if (recovery.synthesized_transition) {
          const auto persisted = inspection_store->PutTaskEventCheckpoint(recovery.event);
          if (!persisted.ok) {
            throw std::runtime_error("inspection restart checkpoint failed: " +
                                     persisted.reason);
          }
        }
        if (!executor_restored &&
            (recovery.event.sequence == std::numeric_limits<std::uint64_t>::max() ||
             !state.inspection_executor.SetNextTaskEventSequence(recovery.event.sequence + 1U))) {
          throw std::runtime_error("inspection task event sequence cannot advance after recovery");
        }
        inspection_recovery_event = recovery.event;
      }
    }
    lingtu::nav::inspection::InspectionTaskEventOutbox inspection_task_event_outbox(
        dds_status.producer_boot_id,
        [&dds](const lingtu::nav::inspection::TaskEventEnvelope &event) {
          const lingtu::nav::endpoint::InspectionTaskEventEnvelope dds_event{
              event.boot_id, event.sequence, event.event};
          return dds.publish(lingtu::nav::endpoint::OutputEvent{dds_event}).published;
        });
    if (inspection_recovery_event) {
      if (!inspection_task_event_outbox.InitializeNextSequence(
              inspection_recovery_event->sequence) ||
          inspection_task_event_outbox.Record(*inspection_recovery_event) !=
              lingtu::nav::inspection::TaskEventOutboxRecordResult::kAccepted) {
        throw std::runtime_error("inspection recovery event outbox initialization failed");
      }
      navigation_state.observeInspection(inspection_recovery_event->status);
    }

    // -- Setup aliases shared by the controller wiring below ------------------
    auto &map_body = state.map_body;
    auto &dynamic_clusters = state.dynamic_clusters;
    auto &last_plan = state.last_plan;
    auto &last_local = state.last_local;
    auto &last_teleop = state.last_teleop;
    auto &frames = state.frames;
    auto &last_global_path = state.last_global_path;
    auto &last_local_path = state.last_local_path;
    auto &last_local_planner_debug = state.last_local_planner_debug;
    last_local_planner_debug.backend = cfg.local_planner_backend;
    auto &control_authority = state.control_authority;
    auto &inspection_executor = state.inspection_executor;
    auto &odom_generation = state.odom_generation;
    auto &path_count = state.path_count;
    auto &cmd_vel_count = state.cmd_vel_count;
    auto &autonomy_request_not_before_s = state.autonomy_request_not_before_s;
    auto &teleop_request_not_before_s = state.teleop_request_not_before_s;

    std::vector<float> planner_obstacles;
    PlanConfig plan_config{
        cfg.check_obstacle,        cfg.use_traversability_cost, cfg.traversability_max_age_s,
        cfg.terrain_map_max_age_s, cfg.max_obstacle_points,
        false,
    };
    PlanData plan_data{
        state.traversability_grid, state.last_traversability_receive_s,
        state.obstacle_xyzh,       state.predicted_cloud_xyzh,
        state.terrain_xyzh,        state.last_terrain_map_receive_s,
        state.terrain_ext_xyzh,    state.last_terrain_ext_receive_s,
        planner_obstacles,
    };
    auto read_plan = [&](double now_s, TimingDiagnostics &timing) {
      const bool collision_authoritative =
          cfg.local_planner_backend == nav_kernel::LocalPlannerBackend::Scan &&
          state.local_collision_map.view().present();
      return makePlanView(plan_config, plan_data, now_s, timing, collision_authoritative);
    };

    EstopLatchStore estop_latch_store(cfg.estop_latch_file);
    if (const auto persisted_estop = estop_latch_store.load()) {
      control_authority.latchEstop(*persisted_estop);
      std::fprintf(stderr, "nav_native: restored persisted software estop: %s\n",
                   persisted_estop->c_str());
    }
    CommandIngress command_ingress;
    OperatorMotionAuthority operator_motion_authority(
        lingtu::nav::endpoint::operatorMotionAuthorityOptions(cfg));
    const bool operator_motion_interface_enabled =
        cfg.control_mode == ControlMode::Teleop || cfg.control_mode == ControlMode::TeleopAvoid ||
        (cfg.control_mode == ControlMode::Autonomy && cfg.allow_teleop_takeover);
    RollingSegmentLifecycle rolling_segment(rollingSegmentExecutorConfig(cfg));
    InspectionRuntimeController inspection_runtime(inspection_executor);

    ControlLoopHealthConfig control_loop_health_config;
    control_loop_health_config.period_ms = 1000.0 / std::max(1.0, cfg.tick_hz);
    control_loop_health_config.deadline_miss_ratio_limit =
        cfg.control_loop_deadline_miss_ratio_limit;
    control_loop_health_config.p95_utilization_limit = cfg.control_loop_p95_utilization_limit;
    ControlLoopHealth control_loop_health(control_loop_health_config);
    NavStatusPublisherActions nav_status_actions;
    nav_status_actions.sample_planner = [&](double now_s, TimingDiagnostics &status_timing) {
      const auto inputs = read_plan(now_s, status_timing);
      const std::size_t obstacle_points = inputs.obstacles->size() / 4;
      return StatusPlannerSample{
          inputs.traversability_fresh,
          inputs.terrain_fresh,
          inputs.terrain_ext_fresh,
          obstacle_points,
          inputs.obstacles,
      };
    };
    nav_status_actions.sample_motion_layer = [&](double) {
      // Status reads must not advance or prune source-clock obstacle tracks.
      // InputProjector installs these together from a completed worker snapshot.
      return StatusMotionLayerSample{
          state.motion_layer_stats.cells,
          state.motion_layer_stats,
          &dynamic_clusters,
      };
    };
    nav_status_actions.sample_loop_health = [&]() { return control_loop_health.snapshot(true); };
    NavStatusPublisher nav_status(std::move(status_cfg), cfg.status_s,
                                  std::move(nav_status_actions));

    auto teleop_receive_age_s = [&]() -> double {
      return state.teleop_freshness.age(SteadyClock::now());
    };

    std::fprintf(stderr, "navd: domain=%d tick_hz=%.1f\n", cfg.domain_id, cfg.tick_hz);
    std::fprintf(stderr, "nav_native: velocity_smoother enabled=%d mode=%s\n",
                 cfg.velocity_smoother_enabled ? 1 : 0,
                 cfg.velocity_smoother.feedback_mode ==
                         nav_kernel::VelocityFeedbackMode::kClosedLoop
                     ? "closed"
                     : "open");
    std::fprintf(stderr,
                 "nav_native: publish_cmd_vel=%d check_obstacle=%d use_traversability_cost=%d "
                 "traversability_max_age_s=%.2f terrain_map_max_age_s=%.2f status_file=%s\n",
                 cfg.publish_cmd_vel ? 1 : 0, cfg.check_obstacle ? 1 : 0,
                 cfg.use_traversability_cost ? 1 : 0, cfg.traversability_max_age_s,
                 cfg.terrain_map_max_age_s,
                 cfg.status_file.empty() ? "(disabled)" : cfg.status_file.c_str());
    std::fprintf(stderr,
                 "nav_native: obstacle_voxel_size_m=%.3f live_obstacle_decay_s=%.2f "
                 "live_inflation=%.2f ray_clearing=%d ray_range=%.1f ray_interval=%.2f "
                  "max_rays=%zu min_hits=%d planner_obstacles=registered_scan max_points=%zu\n",
                 cfg.obstacle_voxel_size_m, cfg.live_obstacle_decay_s,
                 cfg.live_obstacle_inflation_radius_m, cfg.live_obstacle_ray_clearing ? 1 : 0,
                  cfg.live_obstacle_ray_clear_max_range_m, cfg.live_obstacle_ray_clearing_interval_s,
                  cfg.live_obstacle_max_clearing_rays, cfg.live_obstacle_min_hits,
                  cfg.max_obstacle_points);
    std::fprintf(stderr,
                 "nav_native: lidar_sensor_offset_m=(%.3f, %.3f, %.3f) "
                 "ray_origin=body_pose_plus_configured_extrinsics\n",
                 cfg.sensor_offset_x_m, cfg.sensor_offset_y_m, cfg.sensor_offset_z_m);
    if (cfg.map_path.empty()) {
      std::fprintf(stderr,
                   "nav_native: no planner map configured for %s; "
                   "goal_pose will be rejected instead of direct fallback\n",
                   globalPlannerBackendName(cfg.global_planner));
    } else {
      std::fprintf(stderr, "nav_native: global_planner=%s planner_map=%s\n",
                   globalPlannerBackendName(cfg.global_planner), cfg.map_path.c_str());
    }
    std::fprintf(stderr, "nav_native: local_planner=%s\n",
                 nav_kernel::localPlannerBackendName(cfg.local_planner_backend));

    TimingDiagnostics *current_timing = nullptr;
    FinalControl final_control(cfg, local_planner_params, state, executor);
    auto hold = [&](const std::string &reason) {
      const auto previous = control_authority.holdReason();
      control_authority.hold(reason);
      if (previous != control_authority.holdReason())
        std::fprintf(stderr, "navd: motion held: %s\n", control_authority.holdReason().c_str());
      last_teleop.published = false;
      frames.last_error = reason;
      nav_status.requestImmediate();
    };

    auto publish_zero_command = [&]() -> bool {
      final_control.stop(steadySeconds(), "zero_command");
      if (!cfg.publish_cmd_vel) {
        return true;
      }
      const auto write_start = SteadyClock::now();
      const auto publish_receipt =
          dds.publish(lingtu::nav::endpoint::OutputEvent{
              lingtu::nav::endpoint::FinalVelocityOutput{}});
      const auto &receipt = publish_receipt.final_velocity;
      if (current_timing != nullptr) {
        current_timing->dds_write_ms += elapsedMs(write_start);
      }
      if (receipt) {
        ++cmd_vel_count;
        state.motion_stop_evidence.confirmStop(
            receipt->output_sequence, static_cast<double>(receipt->source_wall_ns) / 1e9);
      }
      return receipt.has_value();
    };

    auto stop_motion_outputs = [&](const std::string &reason, bool clear_route) -> bool {
      final_control.stop(steadySeconds(), reason);
      if (clear_route) {
        executor.clear();
        last_global_path.clear();
        last_plan.seen = true;
        last_plan.accepted = false;
        last_plan.reached_goal = false;
        last_plan.reason = reason;
      } else {
        executor.resetMotion();
      }
      last_local_path.clear();
      last_local_planner_debug = {};
      last_local_planner_debug.backend = cfg.local_planner_backend;
      last_local = LocalDiagnostics{};
      last_local.seen = true;
      last_local.active = false;
      last_local.near_field_stop = true;
      last_local.reason = reason;
      last_local.final_safety_stopped = true;
      last_local.final_safety_reason = reason;
      last_teleop.fresh = false;
      last_teleop.published = false;
      last_teleop.stopped = true;
      last_teleop.slowed = false;
      last_teleop.output = {};
      last_teleop.reason = reason;
      const bool zero_published = publish_zero_command();
      last_teleop.published = cfg.publish_cmd_vel && zero_published;
      nav_status.requestImmediate();
      return zero_published;
    };
    auto clear_motion_outputs = [&](const std::string &reason) -> bool {
      return stop_motion_outputs(reason, true);
    };
    auto suspend_motion_outputs = [&](const std::string &reason) -> bool {
      return stop_motion_outputs(reason, false);
    };

    RollingSegmentEffectActions rolling_segment_effect_actions;
    rolling_segment_effect_actions.activate_authority = [&]() {
      return control_authority.activatePath();
    };
    rolling_segment_effect_actions.install_path =
        [&](const RollingSegmentInstallPathEffect &value) {
          const auto path = rollingSegmentPathToNav(value.path, value.map_z);
          lingtu::nav::navigation::Route route{path};
          if (!cfg.map_path.empty() && cfg.map_identity.content_epoch > 0 &&
              cfg.octoplanner_options.support_height_m > 0.0 &&
              std::isfinite(cfg.octoplanner_options.support_height_m)) {
            route.stairs = lingtu::nav::navigation::resolveStairSegments(
                path,
                lingtu::nav::endpoint::readStairFlights(
                    cfg.map_path, cfg.map_identity.content_epoch),
                cfg.octoplanner_options.support_height_m);
          }
          executor.setRoute(std::move(route));
          last_global_path = path;
          last_local_path.clear();
          last_local_planner_debug = {};
          last_local_planner_debug.backend = cfg.local_planner_backend;
          last_plan = PlanDiagnostics{};
          last_plan.seen = true;
          last_plan.accepted = true;
          last_plan.reached_goal = false;
          if (map_body) {
            last_plan.start = map_body->position;
          }
          last_plan.goal = path.back();
          last_plan.waypoints = path.size();
          last_plan.reason = "rolling_segment_accepted";
          last_local = LocalDiagnostics{};
          ++path_count;
        };
    rolling_segment_effect_actions.publish_path =
        [&](const RollingSegmentPublishPathEffect &value) {
          const auto path = rollingSegmentPathToNav(value.path, value.map_z);
          (void)dds.publish(lingtu::nav::endpoint::OutputEvent{
              lingtu::nav::endpoint::GlobalPathOutput{path, value.stamp_s}});
        };
    rolling_segment_effect_actions.publish_ack = [&](const RollingSegmentAck &value) {
      ExplorationSegmentAck ack;
      ack.stamp_s = nowSeconds();
      ack.request_id = value.request_id;
      ack.kind = value.kind;
      ack.accepted = value.accepted;
      ack.session_id = value.session_id;
      ack.reset_epoch = value.reset_epoch;
      ack.generation = value.generation;
      ack.live = value.live;
      ack.reason = value.reason;
      return dds.publish(lingtu::nav::endpoint::OutputEvent{ack}).published;
    };
    rolling_segment_effect_actions.publish_status = [&](const RollingSegmentStatus &value) {
      ExplorationSegmentStatus status;
      status.stamp_s = nowSeconds();
      status.request_id = value.request_id;
      status.state = static_cast<std::int32_t>(value.state);
      status.session_id = value.session_id;
      status.reset_epoch = value.reset_epoch;
      status.generation = value.generation;
      status.live = value.live;
      status.reason = value.reason;
      return dds.publish(lingtu::nav::endpoint::OutputEvent{status}).published;
    };
    rolling_segment_effect_actions.stop_authority = [&]() { control_authority.stop(); };
    rolling_segment_effect_actions.clear_motion = clear_motion_outputs;
    RollingSegmentEffectCoordinator rolling_segment_effect_coordinator(
        std::move(rolling_segment_effect_actions));

    auto current_map_identity = [&]() {
      GoalPlanMapIdentityResult result;
      auto identity = active_octomap_gate->currentIdentity(cfg.map_path);
      result.identity = std::move(identity.identity);
      result.reason = std::move(identity.reason);
      return result;
    };

    GoalPlanActions goal_plan_actions;
    goal_plan_actions.preempt_rolling = [&](const std::string &reason) {
      if (!rolling_segment.snapshot().active) {
        return true;
      }
      return rolling_segment_effect_coordinator.apply(
          rolling_segment.step(RollingSegmentGenericPreempt{reason}));
    };
    goal_plan_actions.clear_external_inspection = [&]() { inspection_runtime.clearActivePoint(); };
    goal_plan_actions.current_map_identity = current_map_identity;
    goal_plan_actions.publish_status = [&](const GoalPlanStatus &status) {
      if (status.origin == lingtu::nav::endpoint::GoalPlanOrigin::kInspection) {
        return;
      }
      navigation_state.observe(status);
      if (!dds.publish(lingtu::nav::endpoint::OutputEvent{
                           lingtu::nav::endpoint::NavigationGoalStatusOutput{
                               status.task_id, status.request_id, status.state, status.goal_epoch,
                               status.reason}})
               .published) {
        frames.last_error = "goal_status_publish_failed";
        nav_status.requestImmediate();
      }
    };
    goal_plan_actions.inspection_active = [&]() { return inspection_executor.active(); };
    goal_plan_actions.inspection_leg_failed = [&](const std::string &reason, double now_s) {
      inspection_executor.OnLegFailed(reason, now_s);
    };
    goal_plan_actions.inspection_pause = [&](const std::string &reason) {
      inspection_executor.Pause(reason);
    };
    goal_plan_actions.inspection_plan_ready = [&](double now_s) {
      GoalPlanInspectionDecision decision;
      decision.accepted =
          inspection_executor.status().state == lingtu::nav::inspection::RunState::kNavigating ||
          inspection_executor.OnPlanReady(now_s);
      decision.reason = inspection_executor.status().reason;
      const auto &active_point = inspection_runtime.activePoint();
      if (decision.accepted && active_point) {
        decision.tolerance = GoalPlanPathTolerance{
            active_point->position_tolerance_m,
            active_point->yaw_tolerance_rad,
        };
      }
      return decision;
    };
    goal_plan_actions.activate_path = [&](const GoalPlanPathActivation &activation) {
      lingtu::nav::navigation::Route route{
          activation.path,
          activation.tolerance ? std::optional<double>{activation.tolerance->position_m}
                               : activation.acceptance_radius_m,
          activation.max_speed_mps};
      const auto map_identity = activation.map_identity.value_or(cfg.map_identity);
      if (!cfg.map_path.empty() && map_identity.content_epoch > 0 &&
          activation.support_height_m && std::isfinite(*activation.support_height_m)) {
        route.stairs = lingtu::nav::navigation::resolveStairSegments(
            activation.path,
            lingtu::nav::endpoint::readStairFlights(cfg.map_path, map_identity.content_epoch),
            *activation.support_height_m);
      }
      std::fprintf(stderr, "nav_native: route stair_segments=%zu path_points=%zu\n",
                   route.stairs.size(), activation.path.size());
      route.body = activation.body;
      route.supportHeightM = activation.support_height_m;
      route.supportHeightToleranceM = activation.support_height_tolerance_m;
      route.requestedGoal = activation.requested_goal;
      executor.setRoute(std::move(route));
      const auto write_start = SteadyClock::now();
      (void)dds.publish(lingtu::nav::endpoint::OutputEvent{
          lingtu::nav::endpoint::GlobalPathOutput{activation.path, activation.stamp_s}});
      if (current_timing != nullptr) {
        current_timing->dds_write_ms += elapsedMs(write_start);
      }
      last_global_path = activation.path;
      last_local_path.clear();
      last_local_planner_debug = {};
      last_local_planner_debug.backend = cfg.local_planner_backend;
      (void)control_authority.activatePath();
      last_local = LocalDiagnostics{};
    };
    GoalPlanController goal_plan(std::move(global_planner), std::move(goal_plan_actions));
    GoalRuntime *goal_runtime_ptr = nullptr;
    auto sync_goal_plan_diagnostics = [&]() {
      const auto snapshot = goal_plan.snapshot();
      const auto &diagnostics = snapshot.diagnostics;
      last_plan = PlanDiagnostics{};
      last_plan.seen = diagnostics.seen;
      last_plan.accepted = diagnostics.accepted;
      last_plan.reached_goal = diagnostics.reached_goal;
      last_plan.reason = diagnostics.reason;
      last_plan.waypoints = diagnostics.waypoints;
      last_plan.goal_error_m = diagnostics.goal_error_m;
      last_plan.elapsed_ms = diagnostics.elapsed_ms;
      last_plan.start = diagnostics.start;
      last_plan.goal = diagnostics.goal;
    };
    auto reset_navigation_epoch = [&](double epoch_start_s, const std::string &reason,
                                      bool clear_motion) {
      (void)epoch_start_s;
      const bool rolling_segment_was_active = rolling_segment.snapshot().active;
      const std::string rolling_input_reason = std::string("execution_grid_epoch_reset:") + reason;
      const auto rolling_reset = rolling_segment.step(RollingSegmentObserveInvalidInput{
          rolling_input_reason,
          reason,
      });
      inspection_runtime.resetArrivalOdomGeneration(odom_generation);
      if (clear_motion) {
        (void)inspection_executor.Pause(reason);
        hold(reason);
        if (goal_runtime_ptr != nullptr) {
          (void)goal_runtime_ptr->interrupt(GoalInterrupt::kControlHold, steadySeconds());
        }
        sync_goal_plan_diagnostics();
      }
      if (rolling_segment_was_active) {
        (void)rolling_segment_effect_coordinator.apply(rolling_reset);
      } else if (clear_motion) {
        if (!clear_motion_outputs(reason)) {
          hold(reason + ":zero_publish_failed");
        }
      }
    };

    InputActions inputs_actions;
    inputs_actions.on_epoch_reset = reset_navigation_epoch;
    inputs_actions.on_rolling_snapshot_invalidated = [&](const std::string &reason) {
      (void)rolling_segment_effect_coordinator.apply(
          rolling_segment.step(RollingSegmentObserveInvalidInput{reason, {}}));
      frames.last_error = rolling_segment.snapshot().input_error;
    };
    inputs_actions.on_execution_grid = [&](RollingSegmentExecutionGrid grid) {
      (void)rolling_segment_effect_coordinator.apply(
          rolling_segment.step(RollingSegmentObserveExecutionGrid{std::move(grid)}));
      const auto rolling_state = rolling_segment.snapshot();
      if (!rolling_state.has_execution_grid && !rolling_state.input_error.empty()) {
        frames.last_error = rolling_state.input_error;
      }
    };
    InputConfig inputs_config;
    inputs_config.use_simulation_clock =
        cfg.use_simulation_clock && cfg.control_mode != ControlMode::Teleop;
    inputs_config.simulation_clock_max_age_s = cfg.odom_max_age_s;
    inputs_config.source_transform_max_gap_s = source_transform_max_gap_s;
    inputs_config.cloud_pose_max_gap_s = cfg.cloud_pose_max_gap_s;
    inputs_config.sensor_offset = {
        cfg.sensor_offset_x_m,
        cfg.sensor_offset_y_m,
        cfg.sensor_offset_z_m,
    };
    inputs_config.check_obstacle = true;
    inputs_config.max_obstacle_points = cfg.max_obstacle_points;
    {
      lingtu::nav::endpoint::LocalMapWorkerConfig local_map_cfg;
      local_map_cfg.resolution_m = cfg.scan_planner.voxelResolution;
      local_map_cfg.size_x = ::lingtu::settings::maps::maps::occupancy::size_x;
      local_map_cfg.size_y = ::lingtu::settings::maps::maps::occupancy::size_y;
      local_map_cfg.size_z = ::lingtu::settings::maps::maps::occupancy::size_z;
      local_map_cfg.max_ray_range_m = ::lingtu::settings::maps::maps::occupancy::ray_m;
      local_map_cfg.min_range_m = ::lingtu::settings::maps::maps::input::min_range_m;
      local_map_cfg.inflation_radius_m = cfg.collision_cylinder_radius_m;
      // Expanding obstacles into body-centre positions reverses vertical extents:
      // [z_occ - clearance_above, z_occ + clearance_below].
      local_map_cfg.inflate_z_min_m = -cfg.collision_clearance_above_m;
      local_map_cfg.inflate_z_max_m = cfg.collision_clearance_below_m;
      local_map_cfg.roll_slide_m = ::lingtu::settings::maps::maps::occupancy::slide_m;
      inputs_config.local_map = local_map_cfg;
    }
    if (cfg.local_planner_backend == nav_kernel::LocalPlannerBackend::Scan) {
      inputs_config.support_height_m = cfg.octoplanner_options.support_height_m;
      inputs_config.support_tolerance_m = cfg.octoplanner_options.support_height_tolerance_m;
    }
    InputProjector inputs(state, input_gate, pose_buffer, map_odom_buffer, std::move(live_obstacles),
                          std::move(inputs_config), std::move(inputs_actions));

    MotionStopActions motion_stop_actions;
    motion_stop_actions.abort_goals = [&](const std::string &reason) {
      goal_plan.abortAll(reason);
      sync_goal_plan_diagnostics();
    };
    motion_stop_actions.hold = hold;
    motion_stop_actions.sync_goal_diagnostics = sync_goal_plan_diagnostics;
    motion_stop_actions.rolling_segment_active = [&]() {
      return rolling_segment.snapshot().active;
    };
    motion_stop_actions.preempt_rolling_segment = [&](const std::string &reason) {
      return rolling_segment_effect_coordinator.apply(
          rolling_segment.step(RollingSegmentGenericPreempt{reason}));
    };
    motion_stop_actions.clear_motion_outputs = clear_motion_outputs;
    motion_stop_actions.suspend_motion_outputs = suspend_motion_outputs;
    motion_stop_actions.cancel_control = [&]() { control_authority.cancel(); };
    motion_stop_actions.stop_control = [&]() { control_authority.stop(); };
    motion_stop_actions.latch_estop = [&](const std::string &reason) {
      control_authority.latchEstop(reason);
    };
    motion_stop_actions.clear_control_estop = [&]() { return control_authority.clearEstop(true); };
    motion_stop_actions.resume_control = [&]() { return control_authority.resume(); };
    motion_stop_actions.cancel_inspection = [&](const std::string &reason) {
      (void)inspection_executor.Cancel(reason);
    };

    motion_stop_actions.set_autonomy_request_not_before = [&](double stamp_s) {
      autonomy_request_not_before_s = stamp_s;
    };
    motion_stop_actions.set_teleop_request_not_before = [&](double stamp_s) {
      teleop_request_not_before_s = stamp_s;
    };
    motion_stop_actions.persist_estop_latch = [&](const std::string &reason) {
      return estop_latch_store.persist(reason);
    };
    motion_stop_actions.clear_persisted_estop_latch = [&]() { return estop_latch_store.clear(); };
    motion_stop_actions.publish_zero = publish_zero_command;
    motion_stop_actions.clear_global_path = [&]() { executor.clear(); };
    MotionStop motion_stop(cfg.publish_cmd_vel, std::move(motion_stop_actions));
    GoalRuntime goal_runtime(
        goal_plan, motion_stop,
        lingtu::nav::endpoint::GoalTerminalActions{
            [&](const std::string &reason) { frames.last_error = reason; nav_status.requestImmediate(); },
            [&](const std::string &reason) {
              if (inspection_executor.active()) {
                (void)inspection_executor.Pause(reason);
                inspection_runtime.requestStatus();
              }
            },
            sync_goal_plan_diagnostics,
            [&]() { executor.resetRecovery(); }},
        lingtu::nav::endpoint::NavFsmConfig{0.5, 0.5, 3});
    goal_runtime_ptr = &goal_runtime;
    InspectionCommandActions inspection_command_actions;
    inspection_command_actions.route_source_available = [&]() {
      return inspection_store != nullptr;
    };
    inspection_command_actions.active_map = [&]() -> std::optional<InspectionActiveMap> {
      if (!cfg.map_identity.valid()) {
        return std::nullopt;
      }
      return InspectionActiveMap{cfg.map_identity.map_id, cfg.map_identity.content_epoch};
    };
    inspection_command_actions.load_route =
        [&](const std::string &map_id,
            const std::string &route_id) -> std::optional<lingtu::nav::inspection::Route> {
      if (!inspection_store) {
        return std::nullopt;
      }
      return inspection_store->Get(map_id, route_id);
    };
    inspection_command_actions.motion_held = [&]() {
      return control_authority.held();
    };
    inspection_command_actions.stop_and_commit = [&](const std::string &reason,
                                                     InspectionCommandCommit commit) {
      const auto interruption = reason == "inspection_cancel_requested"
                                    ? GoalInterrupt::kInspectionCancel
                                    : GoalInterrupt::kInspectionPause;
      const auto result = goal_runtime.interruptRelated(
          interruption, steadySeconds(), reason, std::move(commit));
      return InspectionStopResult{result.accepted, result.reason};
    };
    inspection_command_actions.publish_ack = [&](const InspectionCommandAck &ack) {
      return dds
          .publish(lingtu::nav::endpoint::OutputEvent{
              lingtu::nav::endpoint::InspectionTaskAckOutput{
                  ack.task_id, ack.request_id, ack.kind, ack.accepted, ack.reason}})
          .published;
    };
    inspection_command_actions.request_status = [&]() { inspection_runtime.requestStatus(); };
    inspection_command_actions.now_s = nowSeconds;
    InspectionCommandCoordinator inspection_command_coordinator(
        inspection_executor, std::move(inspection_command_actions));

    const auto execution_observation = [&]() {
      state.observed_body = observedBody(executor.activeBody(), state.map_body_transform);
      lingtu::nav::navigation::ExecutionObservation observation{
          state.frame_epoch,
          state.cloud_generation,
          state.last_odom_s,
          state.last_cloud_s,
          state.odom_linear_velocity_body,
          state.odom_yaw_rate,
          state.odom_velocity_valid,
      };
      observation.body_geometry = state.observed_body;
      observation.collision = state.local_collision_map.view();
      observation.no_go_regions = state.no_go_regions;
      const double prediction_now = steadySeconds();
      observation.predictions = lingtu::nav::endpoint::makePredictionView(state.predicted_obstacles,
          state.prediction_receive_s, prediction_now, cfg.cloud_max_age_s);
      if (cfg.use_simulation_clock && observation.predictions.expiresAtS > 0.0) {
        const double offset = inputs.executionTime(prediction_now) - prediction_now;
        observation.predictions.expiresAtS += offset;
        observation.predictions.observedAtS += offset;
      }
      if (cfg.use_simulation_clock && observation.collision.receiveStampS > 0.0) {
        // Preserve receive age while expressing it in the executor's clock.
        // Mapd source stamps remain wall time; simulation execution can pause.
        const double steady_now = steadySeconds();
        observation.collision.receiveStampS += inputs.executionTime(steady_now) - steady_now;
      }
      observation.clock_mode = cfg.use_simulation_clock ? nav_kernel::PlanClockMode::External
                                                       : nav_kernel::PlanClockMode::Steady;
      return observation;
    };

    std::optional<lingtu::nav::navigation::StairProfile> simulated_stair_profile;
    std::optional<std::pair<std::string, lingtu::nav::navigation::StairProfile>>
        last_profile_request;
    std::optional<lingtu::nav::navigation::StairPhase> last_stair_phase;
    const bool synthetic_simulation_profile =
        cfg.use_simulation_clock && std::getenv("LINGTU_MUJOCO_SYNTHETIC_STAIRS_PROFILE") != nullptr;
    const auto stair_profile_feedback = [&](double execution_s) {
      lingtu::nav::navigation::StairProfileFeedback feedback;
      const auto goal = goal_plan.snapshot();
      const auto task_id = goal.active_task_id;
      const double steady_now = steadySeconds();
      const double wall_now = nowSeconds();
      if (state.motion_profile) {
        const auto &sample = *state.motion_profile;
        feedback = lingtu::nav::endpoint::stairProfileFeedback(
            lingtu::nav::endpoint::StairProfileState{
                sample.stamp_s, state.motion_profile_receive_s, sample.task_id,
                sample.requirement, sample.phase, sample.requested_profile,
                sample.active_profile, sample.reason},
            task_id.empty() ? sample.task_id : task_id, wall_now, steady_now, execution_s);
      }
      if (synthetic_simulation_profile && simulated_stair_profile) {
        feedback.requirement = *simulated_stair_profile;
        feedback.ready = true;
        feedback.activeProfile = stairProfileName(*simulated_stair_profile);
        feedback.stampS = execution_s;
      }
      return feedback;
    };
    const auto publish_stair_profile_request =
        [&](const lingtu::nav::navigation::ExecutionOutput &output) {
          if (!last_stair_phase || *last_stair_phase != output.stairs.phase) {
            std::fprintf(stderr, "nav_native: stairs phase=%s reason=%s flight=%s\n",
                         lingtu::nav::navigation::stairPhaseName(output.stairs.phase),
                         output.stairs.reason.c_str(), output.stairs.flightId.c_str());
            last_stair_phase = output.stairs.phase;
          }
          const auto request = output.stairs.request;
          const auto goal = goal_plan.snapshot();
          if (request != lingtu::nav::navigation::StairProfile::None &&
              !goal.active_task_id.empty() &&
              (!last_profile_request || last_profile_request->first != goal.active_task_id ||
               last_profile_request->second != request)) {
            const std::string requirement = stairProfileName(request);
            if (!requirement.empty()) {
              std::fprintf(stderr, "nav_native: stairs profile request task=%s requirement=%s\n",
                           goal.active_task_id.c_str(), requirement.c_str());
              (void)dds.publish(lingtu::nav::endpoint::OutputEvent{
                  lingtu::nav::endpoint::MotionProfileRequestOutput{
                      goal.active_task_id, requirement}});
              last_profile_request = std::make_pair(goal.active_task_id, request);
            }
          }
          if (output.stairs.phase == lingtu::nav::navigation::StairPhase::Ordinary &&
              !executor.hasStairTransition()) {
            last_profile_request.reset();
          }
        };

    TeleopActions teleop_tick_actions;
    teleop_tick_actions.teleop_receive_age_s = teleop_receive_age_s;
    teleop_tick_actions.steady_now_s = steadySeconds;
    teleop_tick_actions.tick_teleop_intent =
        [&](const nav_kernel::Pose &pose, const nav_kernel::Twist &intent, double now_s) {
          lingtu::nav::navigation::ExecutionInput input;
          input.mode = lingtu::nav::navigation::ExecutionMode::MotionIntent;
          input.mapBody = pose;
          input.timestampS = inputs.executionTime(now_s);
          input.observation = execution_observation();
          input.motionIntent = intent;
          return executor.tick(input);
        };
    teleop_tick_actions.pause_linear_motion = [&]() {
      executor.pauseLinearMotion();
      last_local.tracking.executionFrozen = last_local.tracking.active;
    };
    teleop_tick_actions.stop_linear_motion = [&]() {
      executor.stopLinearMotion();
      last_local.tracking = {};
    };
    TeleopTick teleop_tick(std::move(teleop_tick_actions), final_control);

    AutonomyActions autonomy_tick_actions;
    autonomy_tick_actions.steady_now_s = steadySeconds;
    autonomy_tick_actions.tick_autonomy =
        [&](const nav_kernel::Pose &pose, double now_s) {
          const double execution_s = inputs.executionTime(now_s);
          auto output = executor.tick(lingtu::nav::navigation::ExecutionInput{
              lingtu::nav::navigation::ExecutionMode::Route,
              pose,
              execution_s,
              execution_observation(),
              {},
              stair_profile_feedback(execution_s)});
          if (synthetic_simulation_profile &&
              output.stairs.request != lingtu::nav::navigation::StairProfile::None) {
            simulated_stair_profile = output.stairs.request;
          } else if (synthetic_simulation_profile &&
                     output.stairs.phase == lingtu::nav::navigation::StairPhase::Ordinary &&
                     !executor.hasStairTransition()) {
            simulated_stair_profile.reset();
          }
          publish_stair_profile_request(output);
          return output;
        };
    autonomy_tick_actions.pause_linear_motion = [&]() { executor.pauseLinearMotion(); };
    autonomy_tick_actions.tick_recovery =
        [&](const nav_kernel::Pose &pose, double now_s) {
          const double execution_s = inputs.executionTime(now_s);
          return executor.tick(lingtu::nav::navigation::ExecutionInput{
              lingtu::nav::navigation::ExecutionMode::Recovery,
              pose,
              execution_s,
              execution_observation(),
              {},
              stair_profile_feedback(execution_s)});
        };
    AutonomyTick autonomy_tick(std::move(autonomy_tick_actions), final_control);

    LoopContext loop_ctx{
        cfg,
        safety_config,
        operator_motion_interface_enabled,
        dds,
        dds_status,
        state,
        executor,
        geofence,
        inspection_status_writer,
        inspection_store.get(),
        inspection_task_event_outbox,
        inputs,
        plan_preview,
        goal_plan,
        goal_runtime,
        motion_stop,
        inspection_runtime,
        inspection_command_coordinator,

        teleop_tick,
        autonomy_tick,
        rolling_segment,
        rolling_segment_effect_coordinator,
        nav_status,
        control_loop_health,
        operator_motion_authority,
        command_ingress,
        navigation_state,
        current_map_identity,
        sync_goal_plan_diagnostics,
        current_timing,
        &semantic_view_query,
    };
    loop_ctx.hold = hold;
    loop_ctx.configure_mode =
        [&](const lingtu::nav::endpoint::CommandPayload &payload) -> std::pair<bool, std::string> {
      ControlMode next_mode = cfg.control_mode;
      const auto requested_mode = static_cast<NavigationControlState>(payload.control_mode);
      if (requested_mode == NavigationControlState::kAutonomy) {
        next_mode = ControlMode::Autonomy;
      } else if (requested_mode == NavigationControlState::kTeleop) {
        next_mode = ControlMode::Teleop;
      } else if (requested_mode == NavigationControlState::kTeleopAvoid) {
        next_mode = ControlMode::TeleopAvoid;
      } else {
        return {false, "invalid_control_mode"};
      }
      bool next_teleop_local_planner = payload.teleop_local_planner;
      if (next_mode == ControlMode::Teleop && next_teleop_local_planner) {
        return {false, "teleop_mode_forbids_local_planner"};
      }
      if (next_mode == ControlMode::TeleopAvoid) {
        next_teleop_local_planner = true;
      }
      lingtu::nav::plan::MapIdentity next_identity;
      std::shared_ptr<const std::vector<lingtu::maps::NoGoRegion>> next_no_go;
      std::shared_ptr<octoplanner3d::runtime::PlannerSession> next_planner;
      bool reuse_prepared_map = false;
      if (!payload.map_path.empty()) {
        if (payload.map_id.empty() || payload.map_content_epoch <= 0) {
          return {false, "invalid_map_identity"};
        }
        next_identity.map_id = payload.map_id;
        next_identity.content_epoch = payload.map_content_epoch;
        next_identity.frame_id = payload.map_frame.empty() ? "map" : payload.map_frame;
        if (payload.map_path == cfg.map_path &&
            lingtu::nav::plan::sameMapIdentity(next_identity, cfg.map_identity) &&
            next_identity.frame_id == cfg.map_identity.frame_id) {
          std::lock_guard<std::mutex> lock(*planner_lock);
          if (*octomap_planner_slot != nullptr) {
            reuse_prepared_map = true;
          }
        }
        if (!reuse_prepared_map) {
          ActiveOctomapGate probe_gate(next_identity);
          auto preflight = probe_gate.prepare(payload.map_path);
          if (!preflight.ok()) {
            return {false, "map_preflight_failed:" + preflight.reason};
          }
          next_no_go = preflight.artifact->noGoRegions();
          const auto next_cache =
              std::filesystem::weakly_canonical(payload.map_path).parent_path() / ".nav";
          next_planner = std::make_shared<octoplanner3d::runtime::PlannerSession>(next_cache);
          try {
            next_planner->prepare(preflight.artifact->loadPath(), preflight.artifact->identity(),
                                  cfg.octoplanner_options);
          } catch (const std::exception &exc) {
            return {false, std::string("map_prepare_failed:") + exc.what()};
          }
        }
      } else {
        next_planner =
            std::make_shared<octoplanner3d::runtime::PlannerSession>(std::filesystem::path{});
      }
      if (!reuse_prepared_map) {
        std::lock_guard<std::mutex> lock(*planner_lock);
        active_octomap_gate->reconfigure(next_identity);
        *active_map_path = payload.map_path;
        *octomap_planner_slot = std::move(next_planner);
      }
      cfg.control_mode = next_mode;
      cfg.teleop_local_planner = next_teleop_local_planner;
      cfg.check_obstacle = next_mode != ControlMode::Teleop;
      cfg.map_path = payload.map_path;
      cfg.map_identity = next_identity;
      if (!payload.profile_name.empty()) {
        cfg.product = payload.profile_name;
      }
      if (!reuse_prepared_map) {
        state.no_go_regions = std::move(next_no_go);
      }
      plan_config.check_obstacle = cfg.check_obstacle;
      safety_config = commandSafetyConfig(cfg);
      const InputGateConfig next_gate_cfg = inputGateConfig(cfg);
      input_gate.configure(next_gate_cfg);
      inputs.setUseSimulationClock(cfg.use_simulation_clock &&
                                   cfg.control_mode != ControlMode::Teleop);
      navigation_state.setControlMode(navigationControlState(cfg.control_mode),
                                      cfg.teleop_local_planner);
      nav_status.configure(buildStatusWriterConfig(cfg, next_gate_cfg));
      semantic_view_query.setMapPath(cfg.map_path);
      std::fprintf(stderr, "navd: configured mode=%s teleop_local_planner=%d map=%s\n",
                   controlModeName(cfg.control_mode), cfg.teleop_local_planner ? 1 : 0,
                   cfg.map_path.empty() ? "(none)" : cfg.map_path.c_str());
      return {true, "mode_configured"};
    };
    MapPrewarmWorker map_prewarm_worker(cfg.octoplanner_options);
    loop_ctx.prewarm_map = [&](const lingtu::nav::endpoint::CommandPayload &payload) {
      return map_prewarm_worker.enqueue(payload);
    };
    const int exit_code = runLoop(loop_ctx, g_running);
    map_prewarm_worker.stop();
    return exit_code;
  } catch (const std::exception &exc) {
    std::fprintf(stderr, "navd failed: %s\n", exc.what());
    return 1;
  }
}
