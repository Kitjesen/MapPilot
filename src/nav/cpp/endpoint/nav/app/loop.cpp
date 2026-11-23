#include "app/loop.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "command/cancel.hpp"
#include "command/goal.hpp"
#include "command/ingress.hpp"
#include "app/config/config.hpp"
#include "control/authority.hpp"
#include "control/autonomy.hpp"
#include "control/operator.hpp"
#include "control/teleop.hpp"
#include "dds/runtime.hpp"
#include "input/gate.hpp"
#include "input/projector.hpp"
#include "app/inspection/commands.hpp"
#include "app/inspection/runtime.hpp"
#include "message/protocol/geofence.hpp"
#include "nav/cpp/platform/runtime.hpp"
#include "nav/inspection/inspection.hpp"
#include "nav/inspection/store.hpp"
#include "navigation/executor.hpp"
#include "app/goal/plan.hpp"
#include "app/goal/runtime.hpp"
#include "app/rolling/effects.hpp"
#include "app/rolling/lifecycle.hpp"
#include "app/state.hpp"
#include "app/semantic/view_query.hpp"
#include "app/time.hpp"
#include "safety/command.hpp"
#include "safety/geofence.hpp"
#include "safety/stop.hpp"
#include "status/control_loop_health.hpp"
#include "status/inspection_status_file_writer.hpp"
#include "status/nav_status_publisher.hpp"
#include "status/navigation_state.hpp"

namespace {

using CommandKind = lingtu::message::NavigationCommandKind;
using OperatorMotionAction = lingtu::message::OperatorMotionAction;

using lingtu::nav::endpoint::elapsedMs;
using lingtu::nav::endpoint::nowSeconds;
using lingtu::nav::endpoint::sourceStampError;
using lingtu::nav::endpoint::steadySeconds;

lingtu::nav::endpoint::StatusRuntimeState statusRuntimeStateFromEndpoint(
    const lingtu::nav::endpoint::EndpointState &state) {
  const lingtu::nav::endpoint::ControlAuthority &authority = state.control_authority;
  lingtu::nav::endpoint::StatusRuntimeState result;
  result.has_odom = state.map_body.has_value();
  result.has_map_odom_tf = state.map_odom_tf.has_value();
  result.path_active = authority.pathActive();
  result.estop_latched = authority.estopLatched();
  result.estop_reason = authority.estopReason();
  result.operator_takeover_latched = authority.operatorHeld();
  result.teleop_request_active = authority.teleopRequest().has_value();
  result.hold_reason = authority.holdReason();
  result.driver_control.received = state.driver_control_received;
  result.driver_control.ready = state.driver_control_ready;
  result.driver_control.reason = state.driver_control_reason;
  result.driver_control.zero_output = state.driver_zero_output;
  result.motion_stop_evidence = state.motion_stop_evidence.snapshot();
  result.counters = {
      state.odom_count,           state.tf_count,           state.goal_count,
      state.cancel_count,         state.map_clearing_count, state.cloud_clearing_count,
      state.cloud_count,          state.terrain_map_count,  state.terrain_map_ext_count,
      state.traversability_count, state.teleop_cmd_count,   state.teleop_output_count,
      state.teleop_stop_count,    state.teleop_slow_count,  state.teleop_limited_count,
      state.path_count,           state.plan_fail_count,    state.output_count,
      state.cmd_vel_count,
  };
  result.input_gate = &state.input_gate_state;
  result.cloud_sync = &state.cloud_sync;
  result.frames = &state.frames;
  result.operator_motion_transport = &state.operator_motion_transport;
  result.last_sensor_origin = &state.last_sensor_origin;
  result.plan = &state.last_plan;
  result.local = &state.last_local;
  result.teleop = &state.last_teleop;
  result.global_path = &state.last_global_path;
  result.local_path = &state.last_local_path;
  result.local_planner_debug = &state.last_local_planner_debug;
  result.local_map_traversability = &state.local_traversability_grid;
  result.local_collision_map = state.local_collision_map.view();
  return result;
}

bool hasSensorData(const lingtu::nav::endpoint::SensorBatch &batch) {
  return batch.simulation_time_s.has_value() || !batch.transforms.empty() ||
         !batch.odometry.empty() || batch.driver_control.has_value() ||
         batch.motion_profile.has_value() || batch.exploration_grid.has_value() ||
         batch.obstacles.has_value() || batch.terrain.has_value() ||
         batch.terrain_extended.has_value() || !batch.clears.empty() ||
         batch.traversability.has_value() || batch.local_traversability.has_value() ||
         batch.local_collision.has_value() || batch.localization_health.has_value();
}

// DDS point-cloud decoding can copy a large payload. Keep that work outside
// the 100 Hz control thread and coalesce batches until the control thread reads them.
class SensorMailbox {
 public:
  explicit SensorMailbox(lingtu::nav::endpoint::Dds &dds)
      : dds_(dds), thread_([this] { run(); }) {}

  ~SensorMailbox() { stop(); }

  SensorMailbox(const SensorMailbox &) = delete;
  SensorMailbox &operator=(const SensorMailbox &) = delete;

  std::optional<lingtu::nav::endpoint::SensorBatch> takeLatest() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::optional<lingtu::nav::endpoint::SensorBatch> result;
    result.swap(latest_);
    return result;
  }

  void stop() {
    if (stopping_.exchange(true)) return;
    if (thread_.joinable()) thread_.join();
  }

 private:
  void run() {
    while (!stopping_.load()) {
      auto batch = dds_.takeSensors(steadySeconds());
      if (!hasSensorData(batch)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stopping_.load()) return;
        if (!latest_) {
          latest_ = std::move(batch);
        } else {
          mergeSensorBatch(*latest_, std::move(batch));
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }

  lingtu::nav::endpoint::Dds &dds_;
  std::mutex mutex_;
  std::optional<lingtu::nav::endpoint::SensorBatch> latest_;
  std::atomic_bool stopping_{false};
  std::thread thread_;
};

bool pathsMateriallyDiffer(const std::vector<nav_kernel::Vec3> &left,
                           const std::vector<nav_kernel::Vec3> &right) noexcept {
  if (left.size() != right.size())
    return true;
  constexpr double kPositionToleranceM = 0.01;
  constexpr double kPositionToleranceSquared =
      kPositionToleranceM * kPositionToleranceM;
  for (std::size_t index = 0; index < left.size(); ++index) {
    const double dx = left[index].x - right[index].x;
    const double dy = left[index].y - right[index].y;
    const double dz = left[index].z - right[index].z;
    if (dx * dx + dy * dy + dz * dz > kPositionToleranceSquared)
      return true;
  }
  return false;
}

lingtu::nav::endpoint::GoalSample inspectionGoal(const lingtu::nav::inspection::Point &point,
                                                 double stamp_s) {
  lingtu::nav::endpoint::GoalSample goal;
  goal.stamp_s = stamp_s;
  goal.frame_id = "map";
  goal.position = {point.x_m, point.y_m, point.z_m};
  const double half_yaw = point.has_yaw ? point.yaw_rad * 0.5 : 0.0;
  goal.orientation.z = std::sin(half_yaw);
  goal.orientation.w = std::cos(half_yaw);
  goal.has_orientation = point.has_yaw;
  return goal;
}

}  // namespace

namespace lingtu::nav::endpoint {

int runLoop(LoopContext &ctx, const std::atomic_bool &running) {
  auto &cfg = ctx.cfg;
  auto &safety_config = ctx.safety_config;
  auto &operator_enabled = ctx.operator_motion_interface_enabled;
  auto &dds = ctx.dds;
  auto &dds_status = ctx.dds_status;
  auto &state = ctx.state;
  auto &executor = ctx.executor;
  auto &geofence = ctx.geofence;
  auto &inspection_writer = ctx.inspection_status_writer;
  auto *checkpoint_store = ctx.inspection_checkpoint_store;
  lingtu::nav::inspection::InspectionTaskEventOutbox &inspection_outbox =
      ctx.inspection_task_event_outbox;
  auto &inputs = ctx.inputs;
  auto &plan_preview = ctx.plan_preview;
  auto &goal_plan = ctx.goal_plan;
  auto &runtime = ctx.goal_runtime;
  auto &motion_stop = ctx.motion_stop;
  auto &inspection_runtime = ctx.inspection_runtime;
  auto &inspection_commands = ctx.inspection_command_coordinator;

  auto &teleop_tick = ctx.teleop_tick;
  auto &autonomy_tick = ctx.autonomy_tick;
  auto &rolling_segment = ctx.rolling_segment;
  auto &rolling_effects = ctx.rolling_segment_effect_coordinator;
  auto &nav_status = ctx.nav_status;
  auto &loop_health = ctx.control_loop_health;
  auto &operator_authority = ctx.operator_motion_authority;
  auto &command_ingress = ctx.command_ingress;
  auto &nav_state = ctx.navigation_state;
  auto &map_identity = ctx.current_map_identity;
  auto &sync_goal_diagnostics = ctx.sync_goal_plan_diagnostics;
  auto &current_timing = ctx.current_timing;
  SensorMailbox sensor_mailbox(dds);
  std::uint64_t operator_motion_admitted_sequence{0U};
  std::uint64_t operator_motion_final_output_sequence{0U};
  std::optional<NavigationMapIdentity> navigation_map_identity;
  double last_navigation_map_identity_refresh_s{0.0};

  auto &odom_body = state.odom_body;
  auto &map_body = state.map_body;
  auto &map_odom_tf = state.map_odom_tf;
  auto &last_odom_s = state.last_odom_s;
  auto &last_odom_linear_speed_mps = state.last_odom_linear_speed_mps;
  auto &last_odom_angular_speed_radps = state.last_odom_angular_speed_radps;
  auto &input_gate_state = state.input_gate_state;
  auto &last_plan = state.last_plan;
  auto &last_local = state.last_local;
  auto &last_teleop = state.last_teleop;
  auto &frames = state.frames;
  auto &operator_transport = state.operator_motion_transport;
  auto &last_global_path = state.last_global_path;
  auto &last_local_path = state.last_local_path;
  auto &last_local_planner_debug = state.last_local_planner_debug;
  auto &control_authority = state.control_authority;
  auto &inspection_executor = state.inspection_executor;
  auto &odom_generation = state.odom_generation;
  auto &frame_epoch = state.frame_epoch;
  auto &goal_count = state.goal_count;
  auto &cancel_count = state.cancel_count;
  auto &teleop_cmd_count = state.teleop_cmd_count;
  auto &teleop_output_count = state.teleop_output_count;
  auto &teleop_stop_count = state.teleop_stop_count;
  auto &teleop_slow_count = state.teleop_slow_count;
  auto &teleop_limited_count = state.teleop_limited_count;
  auto &path_count = state.path_count;
  auto &plan_fail_count = state.plan_fail_count;
  auto &output_count = state.output_count;
  auto &cmd_vel_count = state.cmd_vel_count;
  auto &autonomy_retry_after_s = state.autonomy_request_not_before_s;

  auto evaluate_input_gate = [&]() {
    auto evaluated = inputs.evaluateGate(steadySeconds(), SteadyClock::now());
    if (map_body) {
      if (const auto zone = geofence.intrusion(map_body->position.x, map_body->position.y)) {
        evaluated.ready = false;
        evaluated.reason = "geofence_restricted_zone:" + *zone;
      }
    }
    return evaluated;
  };

  const auto tick_period = std::chrono::duration_cast<SteadyClock::duration>(
      std::chrono::duration<double>(1.0 / std::max(1.0, cfg.tick_hz)));
  lingtu::nav::platform::DeadlineSleeper deadline_sleeper;
  auto next_tick = SteadyClock::now();
  TimingDiagnostics last_timing;
  std::optional<std::string> last_geofence_intrusion;
  constexpr auto kLocalPathRefreshPeriod = std::chrono::milliseconds(100);
  SteadyClock::time_point last_local_path_publish_time{};
  bool local_path_published{false};

  auto publish_local_path = [&](const std::vector<nav_kernel::Vec3> &path,
                                TimingDiagnostics &timing) {
    const auto now = SteadyClock::now();
    const bool refresh_due =
        !local_path_published || now - last_local_path_publish_time >= kLocalPathRefreshPeriod;
    if (!refresh_due && !pathsMateriallyDiffer(last_local_path, path))
      return;
    const auto write_start = SteadyClock::now();
    (void)dds.publish(OutputEvent{LocalPathOutput{path}});
    timing.dds_write_ms += elapsedMs(write_start);
    last_local_path_publish_time = now;
    local_path_published = true;
  };

  const auto &hold = ctx.hold;
  auto fail_output = [&](const std::string &reason) {
    frames.last_error = reason;
    std::fprintf(stderr, "navd: %s\n", frames.last_error.c_str());
    nav_status.requestImmediate();
  };

  auto publish_final_velocity = [&](const nav_kernel::Twist &command,
                                    TimingDiagnostics &timing,
                                    const char *failure_reason) -> std::optional<std::uint64_t> {
    const auto write_start = SteadyClock::now();
    const auto receipt = dds.publish(OutputEvent{FinalVelocityOutput{command}});
    timing.dds_write_ms += elapsedMs(write_start);
    if (!receipt.final_velocity) {
      fail_output(failure_reason);
      return std::nullopt;
    }
    state.motion_stop_evidence.observePublishedFinalOutput(
        receipt.final_velocity->output_sequence, command,
        static_cast<double>(receipt.final_velocity->source_wall_ns) / 1e9);
    return receipt.final_velocity->output_sequence;
  };

  std::optional<InspectionGoalDispatchIntent> staged_inspection_goal;
  struct PendingPreview {
    std::string request_id;
    nav_kernel::Vec3 start;
    nav_kernel::Vec3 goal;
  };
  std::optional<PendingPreview> pending_preview;
  const std::string preview_planner = globalPlannerBackendName(cfg.global_planner);
  auto write_preview = [&](PlanResultSample result) {
    if (!dds.publish(OutputEvent{std::move(result)}).published) {
      frames.last_error = "plan_result_publish_failed";
      nav_status.requestImmediate();
    }
  };
  auto cancel_preview = [&]() {
    if (ctx.semantic_view_query) ctx.semantic_view_query->cancel();
    if (!pending_preview) {
      return;
    }
    write_preview({pending_preview->request_id,
                   false,
                   true,
                   "preview_preempted",
                   0.0,
                   preview_planner,
                   pending_preview->start,
                   pending_preview->goal,
                   {}});
    pending_preview.reset();
    plan_preview.cancel();
  };
  auto submit_goal = [&](const GoalSample &goal, const std::string &task_id,
                         const std::string &request_id,
                         GoalPlanOrigin origin) -> std::pair<bool, std::string> {
    if (origin == GoalPlanOrigin::kExternal) {
      const std::string stamp_error =
          sourceStampError("goal", goal.stamp_s, nowSeconds(),
                           cfg.teleop_cmd_max_age_s, cfg.input_future_tolerance_s);
      if (!stamp_error.empty()) {
        return {false, stamp_error};
      }
    }
    GoalPlanRequest request;
    request.task_id = task_id;
    request.request_id = request_id;
    request.origin = origin;
    request.source_stamp_s = goal.stamp_s;
    request.continue_motion = goal.continue_motion;
    if (!goal.map_id.empty() || goal.map_content_epoch != 0) {
      request.expected_map_identity = lingtu::nav::plan::MapIdentity{
          goal.map_id, goal.map_content_epoch, goal.frame_id};
    }
    const auto decoded = parseGoal(goal, map_odom_tf);
    if (decoded.ok()) {
      request.target = GoalPlanTarget{decoded.value.position, decoded.value.yaw,
                                      decoded.value.max_speed_mps, decoded.value.acceptance_radius_m};
    } else {
      request.decode_error = decoded.error;
    }
    GoalPlanAdmissionContext admission;
    if (cfg.global_planner == GlobalPlannerBackend::OctoPlanner3D) {
      admission.body = executor.body();
    }
    admission.motion_allowed = control_authority.motionAllowed();
    admission.hold_reason = control_authority.holdReason();
    admission.autonomy_mode = cfg.control_mode == ControlMode::Autonomy;
    admission.control_mode_name = controlModeName(cfg.control_mode);
    admission.autonomy_request_not_before_s = autonomy_retry_after_s;
    if (map_body) {
      admission.map_position = map_body->position;
      admission.map_yaw = map_body->yaw;
    }
    admission.odometry_ready = odom_body.has_value();
    admission.planner_map_configured = !cfg.map_path.empty();
    admission.planner_map_missing_reason = "active_octomap_not_configured";
    admission.frame_epoch = frame_epoch;
    admission.rolling_segment_active = rolling_segment.snapshot().active;
    admission.planner_options = cfg.octoplanner_options;
    const auto submission = runtime.submitGoal(request, admission, steadySeconds());
    const auto &result = submission.plan;
    if (!result.accepted && (submission.preempted || result.reason == "goal_terminal_pending")) {
      nav_status.requestImmediate();
      return {false, "goal_terminal_pending"};
    }
    if (result.accepted) {
      cancel_preview();
    }
    ++goal_count;
    sync_goal_diagnostics();
    if (result.counted_failure) {
      ++plan_fail_count;
    }
    if (result.count_frame_rejection) {
      ++frames.goal_rejected;
    }
    if (result.record_frame_error) {
      frames.last_error = result.reason;
    }
    if (!result.accepted) {
      std::fprintf(stderr, "nav_native: reject goal, %s\n", result.reason.c_str());
    } else {
      std::fprintf(stderr, "nav_native: %s planning started\n",
                   globalPlannerBackendName(cfg.global_planner));
    }
    return {result.accepted, result.reason};
  };
  auto task_resume_context = [&]() {
    input_gate_state = evaluate_input_gate();
    GoalPlanAdmissionContext context;
    if (cfg.global_planner == GlobalPlannerBackend::OctoPlanner3D) {
      context.body = executor.body();
    }
    context.motion_allowed = control_authority.motionAllowed();
    context.hold_reason = control_authority.holdReason();
    context.autonomy_mode = cfg.control_mode == ControlMode::Autonomy;
    context.control_mode_name = controlModeName(cfg.control_mode);
    context.autonomy_request_not_before_s = autonomy_retry_after_s;
    context.input_ready = input_gate_state.ready;
    context.input_gate_reason = input_gate_state.reason;
    if (map_body) {
      context.map_position = map_body->position;
      context.map_yaw = map_body->yaw;
    }
    context.odometry_ready = odom_body.has_value();
    context.planner_map_configured = !cfg.map_path.empty();
    context.retained_path_ready = executor.hasRoute() && !last_global_path.empty();
    context.retained_path_reason = "retained_global_path_missing";
    context.replan_pending = runtime.replanPending();
    context.planner_map_missing_reason = "active_octomap_not_configured";
    context.frame_epoch = frame_epoch;
    context.rolling_segment_active = rolling_segment.snapshot().active;
    context.planner_options = cfg.octoplanner_options;
    return context;
  };
  struct PendingPosture {
    CommandIngressRequest ingress;
    lingtu::message::PostureRequest request;
    SteadyClock::time_point deadline;
    SteadyClock::time_point retry_at;
  };
  std::optional<PendingPosture> pending_posture;
  bool external_selected = false;
  bool external_active = false;
  std::optional<lingtu::message::PostureRequest> external_stop_request;
  auto external_stop_retry = SteadyClock::now();
  auto finish_posture = [&](bool accepted, const std::string &reason) {
    if (!pending_posture) return;
    if (accepted && pending_posture->request.action == static_cast<int>(CommandKind::EnterExternal)) {
      external_selected = true;
      external_active = true;
    }
    if (accepted && pending_posture->request.action == static_cast<int>(CommandKind::ExitExternal)) {
      external_selected = false;
      external_active = false;
    }
    const auto receipt = command_ingress.complete(pending_posture->ingress, {accepted, reason});
    command_ingress.recordAckPublication(dds.publish(OutputEvent{CommandAckOutput{
        receipt.task_id, receipt.request_id, receipt.kind, receipt.ack.accepted,
        receipt.ack.reason}}).published);
    pending_posture.reset();
    nav_status.requestImmediate();
  };
  auto send_posture = [&]() {
    if (!pending_posture) return;
    if (!dds.publish(OutputEvent{pending_posture->request}).published) {
      finish_posture(false, "posture_publish_failed");
      return;
    }
    pending_posture->retry_at = SteadyClock::now() + std::chrono::milliseconds(100);
  };
  auto cancel_posture = [&](const std::string &reason) {
    if (!pending_posture) return;
    auto request = pending_posture->request;
    request.phase = 2;
    (void)dds.publish(OutputEvent{request});
    finish_posture(false, reason);
  };
  auto resume_blocker = [&]() -> std::string {
    const auto operator_state = operator_authority.snapshot();
    const auto &manual = operator_state.active_sample;
    if (operator_state.has_active_sample && !operator_state.holding &&
        (manual.vx != 0.0 || manual.vy != 0.0 || manual.wz != 0.0))
      return "operator_authority_active";
    return {};
  };
  const GoalResumeActions resume_actions{
      [&] { operator_authority.releaseAfterStop(); },
      [&] {
        if (executor.hasRoute()) {
          executor.resumeRoute();
          (void)control_authority.activatePath();
        }
      },
      [&] { sync_goal_diagnostics(); nav_status.requestImmediate(); }};
  auto handle_task_pause = [&](const std::string &task_id, const std::string &request_id,
                               const std::string &reason) {
    const auto result = runtime.pauseTask(task_id, request_id, reason);
    sync_goal_diagnostics();
    nav_status.requestImmediate();
    return result;
  };
  auto handle_task_resume = [&](const std::string &task_id, const std::string &request_id,
                                double source_stamp_s) {
    return runtime.resumeTask(task_id, request_id, source_stamp_s,
        task_resume_context(), resume_actions, resume_blocker());
  };
  auto handle_stop = [&](const std::string &) -> std::pair<bool, std::string> {
    const auto interruption = runtime.interruptAndService(
        GoalInterrupt::kStop, steadySeconds());
    if (interruption.terminal) {
      return {interruption.terminal->action_committed, interruption.terminal->reason};
    }
    const auto physical_stop = motion_stop.stopWithoutCommit();
    return {physical_stop.accepted, physical_stop.reason};
  };
  auto handle_estop = [&](const std::string &reason) -> std::pair<bool, std::string> {
    const auto interruption = runtime.interruptAndService(
        GoalInterrupt::kEstop, steadySeconds(), reason);
    if (interruption.terminal) {
      return {interruption.terminal->action_committed, interruption.terminal->reason};
    }
    const auto physical_estop = motion_stop.estopWithoutCommit(reason);
    return {physical_estop.accepted, physical_estop.reason};
  };
  auto handle_clear_estop = [&](double source_stamp_s) -> std::pair<bool, std::string> {
    const std::string stamp_error =
        sourceStampError("clear_estop", source_stamp_s, nowSeconds(),
                         cfg.teleop_cmd_max_age_s, cfg.input_future_tolerance_s);
    const auto result = motion_stop.clearEstop(stamp_error);
    return {result.accepted, result.reason};
  };
  auto handle_resume_motion = [&](double source_stamp_s) -> std::pair<bool, std::string> {
    if (operator_authority.snapshot().has_active_authority) {
      return {false, "operator_authority_active"};
    }
    const bool autonomy = cfg.control_mode == ControlMode::Autonomy;
    ResumeRequest request;
    request.held = control_authority.held();
    request.source_stamp_s = source_stamp_s;
    request.precondition_error = !control_authority.motionAllowed()
        ? "estop_latched"
        : sourceStampError("resume_autonomy", source_stamp_s, nowSeconds(),
                           cfg.teleop_cmd_max_age_s, cfg.input_future_tolerance_s);
    auto result = autonomy ? motion_stop.resumeAutonomy(request) : motion_stop.resumeTeleop(request);
    return {result.accepted, result.reason};
  };
  auto handle_teleop = [&](const OperatorMotionInputSample &sample,
                           bool manual_mode) -> std::pair<bool, std::string> {
    ++teleop_cmd_count;
    const auto sample_receive_time = SteadyClock::now();
    const auto decoded = parseMotion(sample);
    if (!decoded.ok()) {
      ++frames.teleop_rejected;
      frames.last_error = decoded.error;
      last_teleop.seen = true;
      last_teleop.fresh = false;
      last_teleop.stopped = true;
      last_teleop.reason = decoded.error;
      return {false, decoded.error};
    }
    const double explicit_source_stamp_s = static_cast<double>(sample.source_stamp_ns) * 1e-9;
    const double source_stamp_s = explicit_source_stamp_s > 0.0 &&
        explicit_source_stamp_s < static_cast<double>(std::numeric_limits<std::int32_t>::max())
        ? explicit_source_stamp_s : sample.stamp_s;
    last_teleop.seen = true;
    last_teleop.fresh = true;
    last_teleop.request = decoded.value;
    // Preserve time already spent in transport and admission. Subsequent
    // checks use the steady clock, so wall-clock adjustments cannot renew it.
    state.teleop_freshness.record(sample_receive_time,
                                  nowSeconds() - source_stamp_s,
                                  static_cast<double>(sample.freshness_budget_ms) * 1e-3);
    control_authority.setTeleop(decoded.value);
    control_authority.setTeleopManualMode(manual_mode);
    return {true, "accepted"};
  };
  std::uint64_t last_operator_zero_output_sequence{0U};
  operator_authority.setZeroPublisher([&](const char *reason_cstr) -> bool {
    const std::string reason = reason_cstr != nullptr ? reason_cstr : "operator_zero";
    const bool owns_motion = cfg.control_mode != ControlMode::Autonomy ||
                             control_authority.operatorHeld();
    if (owns_motion && cfg.control_mode == ControlMode::Autonomy) {
      control_authority.holdOperator();
    } else if (owns_motion && !control_authority.held()) {
      control_authority.stop();
    }
    const auto output_before = dds_status.final_output_sequence;
    const bool cleared = owns_motion ? motion_stop.holdEndpointMotion(reason)
                                      : motion_stop.keepZeroFresh();
    const auto output_after = dds_status.final_output_sequence;
    const auto &final_command = dds_status.final_output_command;
    const bool old_motion_cleared = !control_authority.teleopRequest().has_value() &&
                                    (!owns_motion || !control_authority.pathActive());
    const bool final_is_zero =
        final_command.vx == 0.0 && final_command.vy == 0.0 && final_command.wz == 0.0;
    const bool zero_published = cfg.publish_cmd_vel && cleared && old_motion_cleared &&
                                output_after > output_before && final_is_zero;
    if (!zero_published) {
      frames.last_error = reason + ":operator_zero_barrier_failed";
      last_operator_zero_output_sequence = 0U;
      return false;
    }
    last_operator_zero_output_sequence = output_after;
    return true;
  });
  auto write_operator_motion_ack = [&](const OperatorMotionControlSample &message,
                                       const OperatorMotionReceipt &receipt,
                                       std::uint64_t final_output_sequence) {
    OperatorMotionAckSample ack;
    ack.source_id = message.source_id;
    ack.source_epoch = message.source_epoch;
    ack.sequence = message.source_sequence;
    ack.request_id = message.request_id;
    ack.action = message.action;
    ack.accepted = receipt.accepted;
    ack.reason = receipt.reason;
    ack.accepted_sequence = receipt.accepted ? message.source_sequence : 0U;
    ack.final_output_sequence = final_output_sequence;
    const bool ack_published = dds.publish(OutputEvent{ack}).published;
    operator_transport.last_ack = OperatorMotionAckDiagnostics{true,
                                                                      ack_published,
                                                                      ack.source_id,
                                                                      ack.source_epoch,
                                                                      ack.sequence,
                                                                      ack.request_id,
                                                                      ack.action,
                                                                      ack.accepted,
                                                                      ack.reason,
                                                                      ack.accepted_sequence,
                                                                      ack.final_output_sequence};
    if (ack_published) {
      ++operator_transport.ack_sent;
    } else {
      ++operator_transport.ack_publish_failed;
      frames.last_error = "operator_motion_ack_publish_failed";
      nav_status.requestImmediate();
    }
  };
  auto rolling_segment_context = [&]() {
    RollingSegmentRuntimeContext context;
    context.now_s = nowSeconds();
    context.input_ready = input_gate_state.ready;
    context.autonomy_mode = cfg.control_mode == ControlMode::Autonomy;
    context.motion_allowed = control_authority.motionAllowed();
    context.operator_takeover_latched =
        control_authority.held();
    const auto goal_snapshot = goal_plan.snapshot();
    context.generic_navigation_active =
        inspection_executor.active() || goal_snapshot.busy || control_authority.pathActive() ||
        !goal_snapshot.planning_request_id.empty() || !goal_snapshot.active_request_id.empty();
    if (map_body) {
      context.robot_pose =
          lingtu::explore::Pose2D{map_body->position.x, map_body->position.y, map_body->yaw};
      context.map_z = map_body->position.z;
    }
    return context;
  };
  auto publish_state = [&](double now, TimingDiagnostics &timing) {
    if (inspection_runtime.takeStatusDue(now)) {
      const auto &inspection_status = inspection_executor.status();
      (void)dds.publish(OutputEvent{InspectionStatusOutput{inspection_status}});
      inspection_writer.submit(inspection_status);
    }
    const auto operator_motion_snapshot = operator_authority.snapshot();
    const OperatorMotionStatusSample operator_status{operator_motion_snapshot.active_source_id,
                                                     operator_motion_snapshot.active_epoch,
                                                     operator_motion_snapshot.has_active_authority,
                                                     operator_motion_snapshot.holding,
                                                     operator_motion_snapshot.has_active_sample,
                                                     operator_motion_snapshot.last_sample_sequence,
                                                     operator_motion_admitted_sequence,
                                                     operator_motion_final_output_sequence,
                                                     operator_motion_snapshot.last_reason,
                                                     input_gate_state.reason,
                                                     last_teleop.output,
                                                     dds_status.final_output_command};
    const bool operator_status_published = dds.publish(OutputEvent{operator_status}).published;
    operator_transport.status =
        OperatorMotionStatusDiagnostics{true,
                                        operator_status_published,
                                        operator_status.active_source_id,
                                        operator_status.active_source_epoch,
                                        operator_status.has_active_authority,
                                        operator_status.holding,
                                        operator_status.has_active_sample,
                                        operator_status.last_sample_sequence,
                                        operator_status.admitted_sequence,
                                        operator_status.final_output_sequence,
                                        operator_status.authority_reason,
                                        operator_status.input_gate_reason,
                                        operator_status.teleop_output,
                                        operator_status.final_cmd_vel};
    if (operator_status_published) {
      ++operator_transport.status_sent;
    } else {
      ++operator_transport.status_publish_failed;
      frames.last_error = "operator_motion_status_publish_failed";
      nav_status.requestImmediate();
    }
    if (now - last_navigation_map_identity_refresh_s >= 1.0) {
      last_navigation_map_identity_refresh_s = now;
      const auto identity = map_identity();
      if (identity.identity.has_value()) {
        navigation_map_identity =
            NavigationMapIdentity{identity.identity->map_id, identity.identity->content_epoch};
      } else {
        navigation_map_identity.reset();
      }
    }
    std::string navigation_authority = "none";
    if (control_authority.estopLatched()) {
      navigation_authority = "estop";
    } else if (operator_motion_snapshot.has_active_authority ||
               control_authority.operatorHeld()) {
      navigation_authority = "operator";
    } else if (control_authority.pathActive()) {
      navigation_authority = "autonomy";
    }
    const auto nav_state_write_start = SteadyClock::now();
    const auto navigation_sample = nav_state.sample(NavigationStateContext{
        navigation_map_identity, control_authority.pathActive(), input_gate_state.ready,
        input_gate_state.reason, control_authority.estopLatched(), control_authority.estopReason(),
        control_authority.operatorHeld(), runtime.recovering(),
        navigation_authority, control_authority.holdReason()});
    (void)nav_state.publishIfDue(navigation_sample, steadySeconds(), [&](const auto &sample) {
      return dds.publish(OutputEvent{sample}).published;
    });
    timing.dds_write_ms += elapsedMs(nav_state_write_start);
    auto status_runtime_state = statusRuntimeStateFromEndpoint(state);
    status_runtime_state.final_output.producer_boot_id = dds_status.producer_boot_id;
    status_runtime_state.final_output.output_sequence = dds_status.final_output_sequence;
    (void)nav_status.publishIfDue(status_runtime_state, command_ingress.diagnostics(), last_timing,
                                  timing);
  };

  auto flush_inspection_events = [&]() {
    auto record_result = lingtu::nav::inspection::TaskEventOutboxRecordResult::kAccepted;
    std::string checkpoint_error;
    (void)inspection_executor.FlushTaskEvents(
        [&](const lingtu::nav::inspection::TaskEvent &event) {
          if (checkpoint_store == nullptr) {
            checkpoint_error = "store_unavailable";
            return false;
          }
          const auto checkpoint = checkpoint_store->PutTaskEventCheckpoint(event);
          if (!checkpoint.ok) {
            checkpoint_error = checkpoint.reason;
            return false;
          }
          record_result = inspection_outbox.Record(event);
          if (record_result ==
              lingtu::nav::inspection::TaskEventOutboxRecordResult::kAccepted) {
            nav_state.observeInspection(event.status);
          }
          return record_result ==
                 lingtu::nav::inspection::TaskEventOutboxRecordResult::kAccepted;
        });
    (void)inspection_outbox.Flush();
    const auto diagnostics = inspection_outbox.diagnostics();
    if (!checkpoint_error.empty()) {
      frames.last_error = "inspection_task_event_checkpoint_" + checkpoint_error;
      nav_status.requestImmediate();
    } else if (record_result !=
               lingtu::nav::inspection::TaskEventOutboxRecordResult::kAccepted) {
      frames.last_error =
          std::string("inspection_task_event_") +
          lingtu::nav::inspection::TaskEventOutboxRecordResultName(record_result);
      nav_status.requestImmediate();
    } else if (diagnostics.pending != 0U && diagnostics.delivery_failures != 0U) {
      frames.last_error = "inspection_task_event_delivery_pending";
      nav_status.requestImmediate();
    }
  };
  std::function<void()> process_shutdown_commands;
  auto shutdown = [&]() -> int {
    sensor_mailbox.stop();
    if (rolling_segment.snapshot().active) {
      (void)rolling_effects.apply(
          rolling_segment.step(RollingSegmentShutdown{}));
    }
    if (process_shutdown_commands) {
      process_shutdown_commands();
    }
    const auto interruption = runtime.interrupt(GoalInterrupt::kShutdown, steadySeconds());
    const bool ok = motion_stop.shutdown("navd_shutdown");
    if (interruption.terminal_intent && ok) {
      goal_plan.applyTerminal(*interruption.terminal_intent);
      sync_goal_diagnostics();
    }
    flush_inspection_events();
    operator_authority.setZeroPublisher({});
    return (ok || !cfg.publish_cmd_vel) ? 0 : 1;
  };
  auto drain_sensors = [&](TimingDiagnostics &timing) {
    auto batch = sensor_mailbox.takeLatest();
    if (!batch) return;
    const auto apply_start = SteadyClock::now();
    inputs.apply(std::move(*batch), timing);
    timing.sensor_apply_ms += elapsedMs(apply_start);
  };
  CommandBatch command_batch;
  auto drain_operator_motion = [&]() {
    auto process_control = [&](const OperatorMotionControlSample &message) {
      OperatorMotionReceipt receipt;
      std::uint64_t final_output_sequence{0U};
      const auto raw_action = message.action;
      const bool known_action = lingtu::message::isKnownOperatorMotionAction(raw_action);
      const auto action = known_action ? static_cast<OperatorMotionAction>(raw_action)
                                       : OperatorMotionAction::Claim;
      if (external_selected && action == OperatorMotionAction::Claim) {
        write_operator_motion_ack(message, {false, "external_control_selected", false, false}, 0U);
        return;
      }
      if (pending_posture && action == OperatorMotionAction::Claim) {
        write_operator_motion_ack(message, {false, "posture_pending", false, false}, 0U);
        return;
      }
      last_operator_zero_output_sequence = 0U;
      if (message.request_id.empty()) {
        receipt = {false, "request_id_empty", false, false};
      } else if (!known_action) {
        receipt = {false, "action_unknown", false, false};
      } else if (action == OperatorMotionAction::Claim && !operator_enabled) {
        receipt = {false,
                   std::string("operator_motion_not_allowed_in_") +
                       controlModeName(cfg.control_mode),
                   false, false};
      } else if (action == OperatorMotionAction::Claim) {
        receipt = operator_authority.claim(OperatorMotionClaim{
            message.source_id, message.source_epoch, message.source_sequence,
            steadySeconds(), static_cast<double>(message.lease_ttl_ms) * 1e-3});
        if (receipt.accepted && receipt.authority_changed) {
          operator_motion_admitted_sequence = 0U;
          operator_motion_final_output_sequence = 0U;
        }
      } else {
        const OperatorMotionRelease control{message.source_id, message.source_epoch,
                                            message.source_sequence};
        receipt = action == OperatorMotionAction::Release
                      ? operator_authority.release(control)
                      : operator_authority.hold(control);
      }
      if (receipt.accepted &&
          (action == OperatorMotionAction::Release || action == OperatorMotionAction::Hold)) {
        const auto authority_snapshot = operator_authority.snapshot();
        if (last_operator_zero_output_sequence != 0U) {
          final_output_sequence = updateOperatorMotionOutputEvidence(
              receipt, authority_snapshot, last_operator_zero_output_sequence,
              dds_status.final_output_command, operator_motion_admitted_sequence,
              operator_motion_final_output_sequence);
        } else if (!authority_snapshot.has_active_authority) {
          operator_motion_admitted_sequence = 0U;
          operator_motion_final_output_sequence = 0U;
        }
      }
      write_operator_motion_ack(message, receipt, final_output_sequence);
    };
    auto process_sample = [&](const OperatorMotionInputSample &message) {
      if (pending_posture || external_selected) return;
      const double source_stamp_s = static_cast<double>(message.source_stamp_ns) * 1e-9;
      OperatorMotionSample sample;
      sample.source_id = message.source_id;
      sample.epoch = message.source_epoch;
      sample.sequence = message.source_sequence;
      sample.source_stamp_wall_s = source_stamp_s;
      sample.deadline_wall_s =
          source_stamp_s + static_cast<double>(message.freshness_budget_ms) * 1e-3;
      sample.deadman = message.deadman;
      sample.manual_mode = message.manual_mode;
      sample.command = message.velocity;
      if (sample.manual_mode && !cfg.teleop_local_planner) {
        frames.last_error = "operator_motion_manual_mode_requires_teleop_avoid";
        return;
      }
      last_operator_zero_output_sequence = 0U;
      const auto receipt = operator_authority.submit(sample, steadySeconds(), nowSeconds());
      const auto authority_snapshot = operator_authority.snapshot();
      if (!authority_snapshot.has_active_authority) {
        operator_motion_admitted_sequence = 0U;
        operator_motion_final_output_sequence = 0U;
      }
      if (!receipt.accepted) {
        frames.last_error = "operator_motion_sample_" + receipt.reason;
        return;
      }
      if (!authority_snapshot.has_active_sample ||
          authority_snapshot.last_sample_sequence != message.source_sequence) {
        return;
      }
      const auto admission =
          handle_teleop(message, authority_snapshot.active_sample_manual_mode);
      if (admission.first) {
        operator_motion_admitted_sequence = message.source_sequence;
        // Admission and final DDS publication are separate facts. Never carry
        // an older output sequence across a newly admitted sample.
        operator_motion_final_output_sequence = 0U;
      } else {
        operator_motion_admitted_sequence = 0U;
        operator_motion_final_output_sequence = 0U;
        frames.last_error = "operator_motion_admission_" + admission.second;
      }
    };
    for (const auto &event : command_batch.ordered) {
      if (const auto *control = std::get_if<OperatorMotionControlSample>(&event)) {
        process_control(*control);
      } else if (const auto *sample = std::get_if<OperatorMotionInputSample>(&event)) {
        process_sample(*sample);
      }
    }
    last_operator_zero_output_sequence = 0U;
    const auto tick_receipt = operator_authority.tick(steadySeconds());
    if (tick_receipt.accepted && !operator_authority.snapshot().has_active_authority &&
        last_operator_zero_output_sequence != 0U) {
      (void)updateOperatorMotionOutputEvidence(
          tick_receipt, operator_authority.snapshot(), last_operator_zero_output_sequence,
          dds_status.final_output_command, operator_motion_admitted_sequence,
          operator_motion_final_output_sequence);
    }
  };
  auto drain_commands = [&]() {
    if (ctx.semantic_view_query) {
      if (auto result = ctx.semantic_view_query->poll()) {
        const auto identity = map_identity();
        if (!map_body || !input_gate_state.ready ||
            result->frame_epoch != frame_epoch || !identity.identity ||
            !plan::sameMapIdentity(result->map, *identity.identity)) {
          result->available = false;
          result->geometry_exhausted = false;
          result->candidates.clear();
          result->reason = "semantic_search_context_changed";
        }
        if (!dds.publish(OutputEvent{std::move(*result)}).published) {
          frames.last_error = "semantic_view_result_publish_failed";
          nav_status.requestImmediate();
        }
      }
    }
    if (auto completion = plan_preview.poll()) {
      if (pending_preview && pending_preview->request_id == completion->context.request_id) {
        std::vector<nav_kernel::Vec3> path;
        std::string reason;
        if (!completion->error.empty()) {
          reason = "planner_error";
        } else if (completion->result.cancelled) {
          reason = completion->timed_out ? "preview_timeout" : "preview_cancelled";
        } else {
          const auto map = map_identity();
          reason = globalPlanStaleReason(*completion, completion->context.goal_epoch,
                                         map.identity);
          if (reason.empty() && !completion->result.ok) {
            reason = completion->result.failure_reason.empty() ? "global_planner_failed"
                                                               : completion->result.failure_reason;
          } else if (reason.empty() && !completion->result.reached_goal) {
            reason = "goal_not_reached";
          } else if (reason.empty()) {
            path = globalPlanPath(*completion);
            if (path.empty()) {
              reason = "empty_path";
            }
          }
        }
        PlanResultSample result{pending_preview->request_id,
                                reason.empty(),
                                true,
                                reason,
                                completion->result.elapsed_ms,
                                preview_planner,
                                pending_preview->start,
                                pending_preview->goal,
                                {}};
        if (result.feasible) {
          result.path = std::move(path);
        }
        write_preview(std::move(result));
        pending_preview.reset();
      }
    }
    auto process_navigation_command = [&](const NavigationCommandSample &sample) {
      const auto &ingress_request = sample.ingress;
      if (pending_posture &&
          pending_posture->ingress.client_id == ingress_request.client_id &&
          pending_posture->ingress.request_id == ingress_request.request_id &&
          pending_posture->ingress.raw_kind == ingress_request.raw_kind &&
          pending_posture->ingress.payload.canonical() == ingress_request.payload.canonical()) return;
      const auto ingress_result = command_ingress.handle(
          ingress_request, [&](CommandKind kind, const CommandPayload &payload) -> CommandAck {
            if (kind == CommandKind::PrewarmMap) {
              if (!ctx.prewarm_map) {
                return {false, "prewarm_map_unavailable", false};
              }
              const auto res = ctx.prewarm_map(payload);
              return {res.first, res.second, false};
            }
            if (kind == CommandKind::Stop || kind == CommandKind::Estop) {
              cancel_posture("posture_cancel_requested");
              if (external_selected) {
                external_stop_request = lingtu::message::PostureRequest{
                    dds_status.producer_boot_id, ingress_request.client_id,
                    "external-stop-" + ingress_request.request_id,
                    static_cast<int>(CommandKind::DisableMotors), 0, {}, {}};
                (void)dds.publish(OutputEvent{*external_stop_request});
                external_stop_retry = SteadyClock::now() + std::chrono::milliseconds(100);
              }
            } else if (pending_posture) {
              return {false, "posture_pending"};
            }
            if (external_selected && kind != CommandKind::Stop && kind != CommandKind::Estop &&
                kind != CommandKind::DisableMotors && kind != CommandKind::ExitExternal &&
                kind != CommandKind::EnableExternal && kind != CommandKind::ClearEstop &&
                !(kind == CommandKind::EnterExternal && !external_active)) {
              return {false, "external_control_selected"};
            }
            if (external_stop_request && kind == CommandKind::EnableExternal) {
              return {false, "stop_confirmation_pending"};
            }
            if (kind == CommandKind::Stand || kind == CommandKind::Sit ||
                kind == CommandKind::EnableMotors || kind == CommandKind::DisableMotors ||
                kind == CommandKind::SwitchProfile || kind == CommandKind::EnterExternal ||
                kind == CommandKind::ExitExternal || kind == CommandKind::EnableExternal) {
              const bool disabling = kind == CommandKind::DisableMotors || kind == CommandKind::ExitExternal;
              const bool disabled_hold = disabling && !control_authority.motionAllowed();
              const auto stamp_error = sourceStampError("posture", sample.goal.stamp_s,
                  nowSeconds(), cfg.teleop_cmd_max_age_s, cfg.input_future_tolerance_s);
              if (!stamp_error.empty()) return {false, stamp_error};
              if (!disabling && !control_authority.motionAllowed()) return {false, "estop_latched"};
              if (!disabled_hold && (goal_plan.snapshot().busy || inspection_executor.active() ||
                  rolling_segment.snapshot().active || control_authority.pathActive())) {
                return {false, "task_active"};
              }
              if (operator_authority.snapshot().has_active_authority) {
                return {false, "operator_authority_active"};
              }
              if (kind == CommandKind::SwitchProfile && payload.profile_name.empty()) {
                return {false, "profile_name_required"};
              }
              hold("posture_requested");

              if (!disabling && !motion_stop.holdEndpointMotion("posture_requested")) {
                return {false, "zero_publish_failed"};
              }
              pending_posture = PendingPosture{ingress_request,
                  {dds_status.producer_boot_id, ingress_request.client_id,
                   ingress_request.request_id, static_cast<int>(kind), 0, payload.profile_name,
                   payload.external_session_id},
                  SteadyClock::now() + std::chrono::seconds(8), SteadyClock::now()};
              send_posture();
              return {true, "posture_pending", true};
            }
            const auto current_goal = goal_plan.snapshot();
            std::pair<bool, std::string> result;
            if (kind == CommandKind::SelectPlanner) {
              if (!current_goal.active_task_id.empty() || current_goal.busy ||
                  current_goal.pending_plan_queued || executor.hasRoute() ||
                  inspection_executor.active() || rolling_segment.snapshot().active ||
                  staged_inspection_goal) return {false, "task_active"};
              if (operator_authority.snapshot().has_active_authority)
                return {false, "operator_authority_active"};
              if (payload.local_planner != nav_kernel::localPlannerBackendName(cfg.local_planner_backend))
                return {false, "unknown_local_planner"};
              if (cfg.control_mode != ControlMode::Autonomy) return {false, "autonomy_mode_required"};
              return {true, "planner_unchanged"};
            } else if (kind == CommandKind::ConfigureMode) {
              if (operator_authority.snapshot().has_active_authority) {
                return {false, "operator_authority_active"};
              }
              cancel_preview();
              if (inspection_executor.active()) {
                (void)inspection_executor.Cancel("mode_switch");
                inspection_runtime.requestStatus();
              }
              const auto stopped =
                  handle_stop(payload.reason.empty() ? "mode_switch" : payload.reason);
              if (!stopped.first) {
                return {false, stopped.second};
              }
              if (!ctx.configure_mode) {
                return {false, "configure_mode_unavailable"};
              }
              result = ctx.configure_mode(payload);
              if (result.first) {
                operator_enabled =
                    cfg.control_mode == ControlMode::Teleop ||
                    cfg.control_mode == ControlMode::TeleopAvoid ||
                    (cfg.control_mode == ControlMode::Autonomy && cfg.allow_teleop_takeover);
                navigation_map_identity.reset();
                last_navigation_map_identity_refresh_s = 0.0;
                nav_status.requestImmediate();
              }
            } else if (kind == CommandKind::Goal) {
              result = submit_goal(sample.goal, ingress_request.task_id,
                                   ingress_request.request_id,
                                   GoalPlanOrigin::kExternal);
            } else if (kind == CommandKind::TaskCancel) {
              ++cancel_count;
              const CommandAck cancel_result = runtime.cancelTask(
                  GoalCancelRequest{ingress_request.task_id, ingress_request.request_id,
                                    payload.reason, steadySeconds()});
              result = {cancel_result.accepted, cancel_result.reason};
              nav_status.requestImmediate();
            } else if (kind == CommandKind::TaskPause) {
              result = handle_task_pause(ingress_request.task_id, ingress_request.request_id,
                                         payload.reason);
            } else if (kind == CommandKind::TaskResume) {
              result = handle_task_resume(ingress_request.task_id, ingress_request.request_id, sample.goal.stamp_s);
            } else if (kind == CommandKind::TaskSpeedLimit) {
              result = goal_plan.setTaskSpeedLimit(ingress_request.task_id, payload.goal[7],
                                                   cfg.path_follower_max_speed_mps);
              if (result.first) {
                executor.setSpeedLimit(payload.goal[7]);
                nav_status.requestImmediate();
              }
            } else if (kind == CommandKind::Stop) {
              result = payload.reason == "client_clock_sync"
                           ? std::pair<bool, std::string>{true, "clock_synchronized"}
                           : handle_stop(payload.reason);
            } else if (kind == CommandKind::Estop) {
              result = handle_estop(payload.reason);
            } else if (kind == CommandKind::ClearEstop) {
              result = handle_clear_estop(sample.goal.stamp_s);
            } else if (kind == CommandKind::ResumeAutonomy) {
              result = handle_resume_motion(sample.goal.stamp_s);
            } else {
              result = {false, "unknown_command_kind"};
            }
            return {result.first, result.second, false};
          });
      if (ingress_result.ack.pending) {
        return;
      }
      const bool ack_published =
          dds.publish(OutputEvent{CommandAckOutput{
                          ingress_result.task_id, ingress_result.request_id, ingress_result.kind,
                          ingress_result.ack.accepted, ingress_result.ack.reason}})
              .published;
      command_ingress.recordAckPublication(ack_published);
      if (!ack_published) {
        frames.last_error = "command_ack_publish_failed";
        nav_status.requestImmediate();
      }
    };
    auto process_plan_request = [&](const PlanPreviewRequest &request) {
      const std::string &request_id = request.request_id;
      const nav_kernel::Vec3 &goal = request.goal;
      const bool start_valid = map_body.has_value();
      const nav_kernel::Vec3 start = start_valid ? map_body->position : nav_kernel::Vec3{};
      auto reject = [&](const char *reason) {
        write_preview(
            {request_id, false, start_valid, reason, 0.0, preview_planner, start, goal, {}});
      };
      if (request_id.empty()) {
        return;
      }
      if (request.frame_id != "map") {
        reject("frame_not_map");
        return;
      }
      if (!std::isfinite(goal.x) || !std::isfinite(goal.y) || !std::isfinite(goal.z)) {
        reject("invalid_goal");
        return;
      }
      if (!std::isfinite(request.acceptance_radius_m) || request.acceptance_radius_m < 0.0) {
        reject("goal_constraints_invalid");
        return;
      }
      if (!start_valid) {
        reject(state.odom_body ? "map_odom_tf_not_ready" : "odometry_not_ready");
        return;
      }
      if (cfg.map_path.empty()) {
        reject("active_octomap_not_configured");
        return;
      }
      const auto active_goal = goal_plan.snapshot();
      if (active_goal.busy || active_goal.pending_plan_queued) {
        reject("navigation_busy");
        return;
      }
      if (plan_preview.busy() || pending_preview) {
        reject("planner_busy");
        return;
      }
      GlobalPlanContext context;
      context.request_id = request_id;
      context.start = start;
      context.goal = goal;
      context.frame_epoch = frame_epoch;
      context.request.start = {start.x, start.y, start.z};
      context.request.goal = {goal.x, goal.y, goal.z};
      context.request.options = cfg.octoplanner_options;
      if (request.acceptance_radius_m > 0.0) {
        context.request.options.terminal_goal_xy_tolerance_m = std::min(
            context.request.options.terminal_goal_xy_tolerance_m, request.acceptance_radius_m);
      }
      // Keep preview searches shorter than the client's 10-second wait.
      context.timeout = std::chrono::seconds(7);
      if (!plan_preview.start(std::move(context))) {
        reject("planner_busy");
        return;
      }
      pending_preview = PendingPreview{request_id, start, goal};
    };
    auto process_semantic_view_query = [&](const semantic::ViewQuery &request) {
      if (request.request_id.empty()) return;
      const auto identity = map_identity();
      auto reject = [&](const std::string &reason) {
        semantic::ViewResult result;
        result.request_id = request.request_id;
        result.boot_id = dds_status.producer_boot_id;
        result.map = identity.identity.value_or(plan::MapIdentity{});
        result.frame_epoch = frame_epoch;
        result.timestamp_s = nowSeconds();
        result.reason = reason;
        (void)dds.publish(OutputEvent{std::move(result)});
      };
      if (!ctx.semantic_view_query || cfg.global_planner != GlobalPlannerBackend::OctoPlanner3D) {
        reject("semantic_search_backend_unavailable");
        return;
      }
      if (!map_body || !input_gate_state.ready) {
        reject("semantic_search_inputs_not_ready");
        return;
      }
      if (!identity.identity) {
        reject("semantic_search_map_unavailable");
        return;
      }
      const auto active = goal_plan.snapshot();
      if (active.busy || active.pending_plan_queued) {
        reject("navigation_busy");
        return;
      }
      SemanticViewContext context;
      context.query = request;
      context.boot_id = dds_status.producer_boot_id;
      context.map = *identity.identity;
      context.frame_epoch = frame_epoch;
      context.robot = {map_body->position.x, map_body->position.y, map_body->position.z};
      context.yaw = map_body->yaw;
      context.timestamp_s = nowSeconds();
      if (!ctx.semantic_view_query->start(std::move(context))) reject("semantic_search_query_busy");
    };
    auto process_inspection_command = [&](const InspectionCommandRequest &request) {
      if (pending_posture) {
        (void)inspection_commands.reject(request, "posture_pending");
        return;
      }
      (void)inspection_commands.handle(request);
    };
    auto process_geofence_command = [&](const GeofenceCommandView &request) {
      GeofenceCommandResult result;
      if (request.request_id.empty()) {
        result.reason = "missing_request_id";
        result.revision = geofence.revision();
        result.zones = geofence.summaries();
      } else if (!lingtu::message::isKnownGeofenceAction(request.action)) {
        result.reason = "unknown_action";
        result.revision = geofence.revision();
        result.zones = geofence.summaries();
      } else {
        result = geofence.apply({static_cast<lingtu::message::GeofenceAction>(request.action),
                                 request.name, request.polygon});
      }
      if (!dds.publish(OutputEvent{GeofenceCommandAckSample{
                           request.request_id, request.action, result.accepted, result.reason,
                           result.revision, std::move(result.zones)}})
               .published) {
        frames.last_error = "geofence_response_publish_failed";
        nav_status.requestImmediate();
      }
    };
    for (const auto &event : command_batch.ordered) {
      if (const auto *state = std::get_if<lingtu::message::ExternalState>(&event)) {
        if (state->fresh) {
          external_selected = state->selected;
          external_active = state->active;
          if (state->motor_disable_confirmed && !state->motors_enabled) external_stop_request.reset();
        }
      } else if (const auto *ack = std::get_if<lingtu::message::PostureAck>(&event)) {
        if (!pending_posture ||
            !lingtu::message::samePostureRequest(pending_posture->request, ack->request) ||
            pending_posture->request.action != ack->request.action ||
            pending_posture->request.profile_name != ack->request.profile_name ||
            pending_posture->request.external_session_id != ack->request.external_session_id ||
            pending_posture->request.phase != ack->request.phase) continue;
        if (ack->final_result) {
          finish_posture(ack->accepted, ack->reason);
        } else if (ack->reason == "stop_required" && ack->request.phase == 0) {
          const auto stop = motion_stop.stopWithoutCommit();
          if (stop.accepted) {
            pending_posture->request.phase = 1;
            send_posture();
          } else {
            finish_posture(false, stop.reason);
          }
        }
      } else if (const auto *command = std::get_if<NavigationCommandSample>(&event)) {
        process_navigation_command(*command);
      } else if (const auto *preview = std::get_if<PlanPreviewRequest>(&event)) {
        process_plan_request(*preview);
      } else if (const auto *query = std::get_if<semantic::ViewQuery>(&event)) {
        process_semantic_view_query(*query);
      } else if (const auto *inspection = std::get_if<InspectionCommandRequest>(&event)) {
        process_inspection_command(*inspection);
      } else if (const auto *geofence_command = std::get_if<GeofenceCommandView>(&event)) {
        process_geofence_command(*geofence_command);
      }
    }
    const std::optional<std::string> current_geofence_intrusion =
        map_body ? geofence.intrusion(map_body->position.x, map_body->position.y) : std::nullopt;
    if (current_geofence_intrusion != last_geofence_intrusion) {
      const bool active = current_geofence_intrusion.has_value();
      const GeofenceAlertSample alert{
          active,
          active ? *current_geofence_intrusion : std::string{},
          map_body ? map_body->position.x : 0.0,
          map_body ? map_body->position.y : 0.0,
          map_body ? map_body->position.z : 0.0,
          geofence.revision(),
          active ? "restricted_zone_intrusion" : "restricted_zone_clear",
      };
      if (!dds.publish(OutputEvent{alert}).published) {
        frames.last_error = "geofence_alert_publish_failed";
        nav_status.requestImmediate();
      }
      last_geofence_intrusion = current_geofence_intrusion;
    }
    input_gate_state = evaluate_input_gate();
    auto process_rolling_command = [&](const RollingSegmentCommand &request) {
      const auto context = rolling_segment_context();
      auto command = request;
      if (pending_posture) {
        (void)rolling_effects.apply(rolling_segment.step(
            RollingSegmentIngressRejected{std::move(command), context, "posture_pending"}));
        return;
      }
      (void)rolling_effects.apply(
          rolling_segment.step(RollingSegmentCommandEvent{std::move(command), context}));
    };
    for (const auto &event : command_batch.ordered) {
      if (const auto *request = std::get_if<RollingSegmentCommand>(&event)) {
        process_rolling_command(*request);
      }
    }
  };

  process_shutdown_commands = [&] {
    command_batch = dds.takeCommands(steadySeconds());
    auto &events = command_batch.ordered;
    events.erase(std::remove_if(events.begin(), events.end(), [](const auto &event) {
      const auto *command = std::get_if<NavigationCommandSample>(&event);
      if (!command) return true;
      const auto kind = static_cast<CommandKind>(command->ingress.raw_kind);
      return kind != CommandKind::Stop && kind != CommandKind::Estop && kind != CommandKind::TaskCancel;
    }), events.end());
    drain_commands();
  };
  auto finish_inspection_stop = [&](const MotionStopResult &stop) {
    if (stop.accepted) {
      if (!inspection_executor.CommitRouteCompletion(nowSeconds())) return;
      if (!control_authority.held() && !control_authority.estopLatched()) {
        control_authority.stop();
      }
    } else {
      hold(stop.reason);
      inspection_executor.MarkStopConfirmationFailed(stop.reason, nowSeconds());
    }
    inspection_runtime.requestStatus();
    flush_inspection_events();
  };
  auto advance_runtime = [&](const SteadyClock::time_point &input_start,
                             TimingDiagnostics &timing) -> double {
    if (inspection_executor.routeCompletionPending()) {
      const bool cleared = motion_stop.clearEndpointMotion("inspection_route_complete");
      finish_inspection_stop(
          cleared && cfg.publish_cmd_vel
              ? MotionStopResult{true, "inspection_route_complete"}
              : MotionStopResult{false, "inspection_route_zero_publish_failed"});
      return nowSeconds();
    }
    if (pending_posture) {
      (void)motion_stop.keepZeroFresh();
      return nowSeconds();
    }
    // Keep the inspection phase across a transient localization gap. The
    // navigation admission gate will hold the next motion command until the
    // required inputs recover; a temporary input gap must not rewrite the
    // inspection task state.
    if (staged_inspection_goal &&
        (inspection_executor.status().state != lingtu::nav::inspection::RunState::kPlanning ||
         inspection_executor.status().task_id != staged_inspection_goal->task_id ||
         inspection_executor.status().request_id != staged_inspection_goal->request_id)) {
      staged_inspection_goal.reset();
      inspection_runtime.clearActivePoint();
    }
    if (staged_inspection_goal) {
      const auto dispatch_result =
          submit_goal(inspectionGoal(staged_inspection_goal->point, nowSeconds()),
                      staged_inspection_goal->task_id, staged_inspection_goal->request_id,
                      GoalPlanOrigin::kInspection);
      staged_inspection_goal.reset();
      const auto completion = inspection_runtime.completeGoalDispatch(
          dispatch_result.first, dispatch_result.second, nowSeconds());
      if (completion.clear_motion_reason) {
        if (!motion_stop.clearEndpointMotion(*completion.clear_motion_reason)) {
          hold(*completion.clear_motion_reason + std::string(":zero_publish_failed"));
        }
      }
    }
    GoalFrame runtime_frame;
    runtime_frame.steady_now_s = steadySeconds();
    runtime_frame.wall_now_s = nowSeconds();
    runtime_frame.fresh_admission = task_resume_context();
    runtime_frame.inspection_active = inspection_executor.active();
    runtime_frame.rolling_segment_active = rolling_segment.snapshot().active;
    bool path_active_for_tick = false;
    AutonomyResult autonomy_result;
    GoalFrameActions runtime_actions;
    runtime_actions.before_autonomy =
        [&](const GoalStepResult &runtime_advance_result) {
          const auto &plan_advance = runtime_advance_result.plan_advance;
          if (plan_advance.completion_consumed || plan_advance.path_activated) {
            sync_goal_diagnostics();
            if (plan_advance.completion_consumed) {
              timing.global_plan_ms = plan_advance.elapsed_ms;
            }
            if (plan_advance.counted_failure) {
              ++plan_fail_count;
            }
            if (plan_advance.record_frame_error) {
              frames.last_error = last_plan.reason;
            }
            if (plan_advance.path_activated) {
              ++path_count;
              std::fprintf(
                  stderr, "nav_native: %s path accepted waypoints=%zu elapsed_ms=%.1f reached=%d\n",
                  globalPlannerBackendName(cfg.global_planner), last_plan.waypoints,
                  last_plan.elapsed_ms, last_plan.reached_goal ? 1 : 0);
            } else if (!last_plan.reason.empty()) {
              std::fprintf(
                  stderr, "nav_native: %s plan completed reason=%s map_check=%s elapsed_ms=%.1f\n",
                  globalPlannerBackendName(cfg.global_planner), last_plan.reason.c_str(),
                  plan_advance.map_identity_error.empty() ? "ok"
                                                          : plan_advance.map_identity_error.c_str(),
                  last_plan.elapsed_ms);
            }
            if (plan_advance.inspection_status_changed) {
              inspection_runtime.requestStatus();
            }
          }
          const double inspection_now = nowSeconds();
          std::vector<InspectionRuntimeEvidenceResult> inspection_evidence_results;
          for (const auto &event : command_batch.ordered) {
            if (const auto *result = std::get_if<InspectionEvidenceResultSample>(&event)) {
              inspection_evidence_results.push_back(
                  {result->request_id, result->persisted, result->evidence_id, result->reason});
            }
          }
          InspectionRuntimeTickInput inspection_tick_input;
          inspection_tick_input.now_s = inspection_now;
          inspection_tick_input.odom_generation = odom_generation;
          inspection_tick_input.arrival_sample = lingtu::nav::inspection::ArrivalSample{
              last_odom_s, last_odom_linear_speed_mps, last_odom_angular_speed_radps};
          inspection_tick_input.goal_plan_busy = goal_plan.snapshot().busy;
          if (cfg.map_identity.valid()) {
            inspection_tick_input.active_map = InspectionRuntimeMapIdentity{
                cfg.map_identity.map_id, cfg.map_identity.content_epoch};
          }
          inspection_tick_input.evidence_worker_matched =
              dds_status.inspection_evidence_worker_matched;
          inspection_tick_input.evidence_results = std::move(inspection_evidence_results);
          const auto inspection_result = inspection_runtime.tick(inspection_tick_input);
          for (const auto &intent : inspection_result.ordered_intents) {
            if (intent.kind == InspectionRuntimeIntentKind::kStopControlAuthority) {
              control_authority.stop();
            } else {
              if (!motion_stop.clearEndpointMotion(intent.reason)) {
                hold(intent.reason + std::string(":zero_publish_failed"));
              }
            }
          }
          if (inspection_result.goal_dispatch && !staged_inspection_goal) {
            staged_inspection_goal = *inspection_result.goal_dispatch;
          }
          timing.input_callbacks_ms = elapsedMs(input_start);
          if (inspection_result.evidence_dispatch) {
            const auto &dispatch = *inspection_result.evidence_dispatch;
            const bool published =
                dds.publish(OutputEvent{InspectionEvidenceRequestOutput{
                                dispatch.action, dispatch.map_id, dispatch.map_content_epoch,
                                dispatch.deadline_s}})
                    .published;
            const auto completion = inspection_runtime.completeEvidenceDispatch(
                dispatch.action.request_id, published, inspection_now);
            if (completion.clear_motion_reason) {
              if (!motion_stop.clearEndpointMotion(*completion.clear_motion_reason)) {
                hold(*completion.clear_motion_reason + std::string(":zero_publish_failed"));
              }
            }
          }
          if (control_authority.estopLatched()) {
            last_local.seen = true;
            last_local.active = false;
            last_local.near_field_stop = true;
            last_local.reason = "estop_latched";
            last_local.cmd_vel = {};
            last_teleop.fresh = false;
            last_teleop.published = cfg.publish_cmd_vel;
            last_teleop.stopped = true;
            last_teleop.output = {};
            last_teleop.reason = "estop_latched";
            if (!motion_stop.keepZeroFresh()) {
              hold("estop_latched" + std::string(":zero_publish_failed"));
            }
          }
          const auto &active_teleop_request = control_authority.teleopRequest();
          const bool path_active = control_authority.pathActive();
          auto teleop_result = teleop_tick.tick(TeleopInput{
              cfg, safety_config, map_body, input_gate_state,
              active_teleop_request ? &*active_teleop_request : nullptr, path_active, last_teleop,
              timing, control_authority.teleopManualMode(), state.teleop_freshness.budget_s});
          if (teleop_result.handled) {
            last_teleop = std::move(teleop_result.teleop);
            if (teleop_result.local) {
              if (teleop_result.publish.local_path) {
                publish_local_path(teleop_result.local_path, timing);
              }
              if (teleop_result.publish.waypoint) {
                const auto waypoint_write_start = SteadyClock::now();
                (void)dds.publish(OutputEvent{WaypointOutput{teleop_result.waypoint}});
                timing.dds_write_ms += elapsedMs(waypoint_write_start);
              }
              last_local = std::move(*teleop_result.local);
              last_local_path = std::move(teleop_result.local_path);
              last_local_planner_debug = std::move(teleop_result.local_planner_debug);
            }
            bool cmd_vel_published = false;
            if (teleop_result.publish.cmd_vel) {
              const auto output_sequence = publish_final_velocity(
                  teleop_result.publish.command, timing, "teleop_cmd_vel_publish_failed");
              cmd_vel_published = output_sequence.has_value();
              if (output_sequence) {
                operator_motion_final_output_sequence = *output_sequence;
              } else {
                operator_motion_final_output_sequence = 0U;
              }
            } else if (operator_motion_admitted_sequence != 0U) {
              operator_motion_final_output_sequence = 0U;
            }
            if (cmd_vel_published) {
              cmd_vel_count += teleop_result.delta.cmd_vel_count;
            }
            teleop_output_count += teleop_result.delta.teleop_output_count;
            teleop_stop_count += teleop_result.delta.teleop_stop_count;
            teleop_slow_count += teleop_result.delta.teleop_slow_count;
            teleop_limited_count += teleop_result.delta.teleop_limited_count;
            output_count += teleop_result.delta.output_count;
            if (teleop_result.timing.nav_tick_measured) {
              timing.nav_tick_ms = teleop_result.timing.nav_tick_ms;
            }
            timing.final_control_ms += teleop_result.timing.final_control_ms;
          }
          timing.teleop_gate_ms = teleop_result.timing.teleop_gate_ms;
          if (rolling_segment.snapshot().active) {
            (void)rolling_effects.apply(
                rolling_segment.step(RollingSegmentRevalidate{rolling_segment_context()}));
          }
          path_active_for_tick = control_authority.pathActive();
        };
    runtime_actions.run_autonomy = [&](const GoalPlanSnapshot &goal_snapshot_for_tick) {
      const bool rolling_active = rolling_segment.snapshot().active;
      std::optional<GoalReplanIdentity> active_goal_identity;
      if (goal_snapshot_for_tick.active_origin &&
          *goal_snapshot_for_tick.active_origin == GoalPlanOrigin::kExternal &&
          !goal_snapshot_for_tick.active_task_id.empty() &&
          !goal_snapshot_for_tick.active_request_id.empty() &&
          goal_snapshot_for_tick.active_goal_epoch != 0U &&
          goal_snapshot_for_tick.active_map_identity &&
          goal_snapshot_for_tick.active_map_identity->valid()) {
        active_goal_identity = GoalReplanIdentity{
            goal_snapshot_for_tick.active_task_id,
            goal_snapshot_for_tick.active_request_id,
            goal_snapshot_for_tick.active_goal_epoch,
            *goal_snapshot_for_tick.active_map_identity,
        };
      }
      autonomy_result = autonomy_tick.tick(
          AutonomyInput{safety_config, map_body, input_gate_state, path_active_for_tick,
                        control_authority.motionAllowed(),
                        rolling_active, cfg.publish_cmd_vel, last_local,
                        timing, active_goal_identity,
                        runtime.recovering(), runtime.recoveryEnabled()});
      GoalFrame autonomy_frame = runtime_frame;
      autonomy_frame.steady_now_s = steadySeconds();
      autonomy_frame.wall_now_s = nowSeconds();
      autonomy_frame.inspection_active = inspection_executor.active();
      autonomy_frame.rolling_segment_active = rolling_active;
      return GoalAutonomyStep{autonomy_frame, autonomy_result.outcome,
                              inspection_executor.active(), rolling_active};
    };
    runtime_actions.after_autonomy = [&](const GoalStepResult &) {
      if (autonomy_result.handled) {
        if (autonomy_result.local) {
          last_local = std::move(*autonomy_result.local);
        }
        if (autonomy_result.timing.nav_tick_measured) {
          timing.nav_tick_ms = autonomy_result.timing.nav_tick_ms;
        }
        timing.final_control_ms += autonomy_result.timing.final_control_ms;
        if (autonomy_result.output) {
          auto &out = *autonomy_result.output;
          if (autonomy_result.publish.local_path) {
            publish_local_path(out.local_path_map, timing);
          }
          last_local_path = std::move(out.local_path_map);
          last_local_planner_debug = std::move(out.local_planner_debug);
          if (autonomy_result.publish.waypoint) {
            const auto waypoint_write_start = SteadyClock::now();
            (void)dds.publish(OutputEvent{WaypointOutput{out.target}});
            timing.dds_write_ms += elapsedMs(waypoint_write_start);
          }
        }
        bool cmd_vel_published = false;
        if (autonomy_result.publish.cmd_vel) {
          cmd_vel_published = publish_final_velocity(
                                  autonomy_result.publish.command, timing,
                                  "autonomy_cmd_vel_publish_failed")
                                  .has_value();
        }
        if (autonomy_result.clear_local_path) {
          last_local_path.clear();
        }
        if (autonomy_result.clear_local_planner_debug) {
          last_local_planner_debug = {};
          last_local_planner_debug.backend = cfg.local_planner_backend;
        }
        if (cmd_vel_published) {
          cmd_vel_count += autonomy_result.delta.cmd_vel_count;
        }
        output_count += autonomy_result.delta.output_count;
        switch (autonomy_result.outcome.kind) {
          case AutonomyOutcomeKind::kRollingPlanningFailed:
            (void)rolling_effects.apply(rolling_segment.step(
                RollingSegmentMotionOutcome{RollingSegmentMotionOutcomeKind::kPlanningFailed,
                                            autonomy_result.outcome.reason}));
            break;
          case AutonomyOutcomeKind::kRollingReached:
            (void)rolling_effects.apply(
                rolling_segment.step(RollingSegmentMotionOutcome{
                    RollingSegmentMotionOutcomeKind::kReached, autonomy_result.outcome.reason}));
            break;
          case AutonomyOutcomeKind::kGoalFailed:
          case AutonomyOutcomeKind::kGoalReached:
          case AutonomyOutcomeKind::kNone:
            break;
        }
      }
    };
    const std::uint64_t output_before_runtime = dds_status.final_output_sequence;
    const GoalFrameResult runtime_frame_result =
        runtime.advanceFrame(runtime_frame, runtime_actions);
    const bool runtime_requests_zero =
        runtime_frame_result.planning.zero_kept_fresh ||
        runtime_frame_result.pending.zero_kept_fresh ||
        (runtime_frame_result.autonomy &&
         runtime_frame_result.autonomy->zero_kept_fresh);
    if (runtime_requests_zero && cfg.publish_cmd_vel &&
        dds_status.final_output_sequence == output_before_runtime) {
      (void)publish_final_velocity({}, timing, "runtime_zero_publish_failed");
    }
    if (runtime_frame_result.inspection_done) {
      if (runtime_frame_result.inspection_done->kind == AutonomyOutcomeKind::kGoalFailed) {
        (void)inspection_executor.OnNavigationFailed(
            runtime_frame_result.inspection_done->reason, nowSeconds());
      } else if (runtime_frame_result.inspection_done->kind ==
                 AutonomyOutcomeKind::kGoalReached) {
        inspection_runtime.onGoalReached(nowSeconds());
      }
      inspection_runtime.requestStatus();
    }
    if (runtime_frame_result.pending_advanced &&
        runtime_frame_result.pending.pending_resumed) {
      sync_goal_diagnostics();
      nav_status.requestImmediate();
    }
    // Idle command expiry belongs to the driver watchdog. Navigation only
    // publishes zero when a controller or explicit stop transaction requests it.
    const double publish_now = nowSeconds();
    // Input freshness is a motion hold, not a task transition.  AutonomyTick
    // and the post-planning readiness check already publish a checked zero;
    // keeping the inspection leg in Navigating lets it resume when the next
    // valid odometry/collision/localization frame arrives.
    flush_inspection_events();
    return publish_now;
  };

  while (running) {
    const auto loop_start = SteadyClock::now();
    const auto cpu_start = lingtu::nav::platform::threadCpuNanoseconds();
    // A late scheduler wake-up belongs to the previous sleep, not to this
    // frame's control work. Rebase before assigning the next deadline so one
    // Windows wake-up delay cannot manufacture an overrun on the following
    // otherwise-fast frame.
    if (loop_start > next_tick) {
      next_tick = loop_start;
    }
    next_tick += tick_period;
    TimingDiagnostics timing;
    current_timing = &timing;
    timing.motion_update_last_ms = last_timing.motion_update_last_ms;
    timing.obstacle_snapshot_last_ms = last_timing.obstacle_snapshot_last_ms;
    const auto input_start = SteadyClock::now();
    const auto sensor_drain_start = SteadyClock::now();
    drain_sensors(timing);
    timing.sensor_drain_ms = elapsedMs(sensor_drain_start);
    const auto operator_drain_start = SteadyClock::now();
    command_batch = dds.takeCommands(steadySeconds());
    drain_operator_motion();
    timing.operator_drain_ms = elapsedMs(operator_drain_start);
    const auto command_drain_start = SteadyClock::now();
    drain_commands();
    timing.command_drain_ms = elapsedMs(command_drain_start);
    if (external_stop_request && SteadyClock::now() >= external_stop_retry) {
      (void)dds.publish(OutputEvent{*external_stop_request});
      external_stop_retry = SteadyClock::now() + std::chrono::milliseconds(100);
    }
    if (pending_posture) {
      if (SteadyClock::now() >= pending_posture->deadline) {
        cancel_posture("posture_ack_timeout");
      } else if (SteadyClock::now() >= pending_posture->retry_at) {
        send_posture();
      }
    }
    const auto runtime_start = SteadyClock::now();
    const double publish_now = advance_runtime(input_start, timing);
    timing.runtime_ms = elapsedMs(runtime_start);
    const auto publish_start = SteadyClock::now();
    publish_state(publish_now, timing);
    timing.publish_ms = elapsedMs(publish_start);
    const auto before_sleep = SteadyClock::now();
    if (before_sleep < next_tick) {
      const auto sleep_start = before_sleep;
      deadline_sleeper.sleepUntil(next_tick);
      // Record the actual time yielded to the scheduler, not the planned
      // sleep budget. ControlLoopHealth derives work_ms as loop_ms-sleep_ms;
      // using the planned sleep time incorrectly classifies OS wake-up jitter
      // as control-thread work and can trip the runtime hold gate even when
      // the hot path finished before its deadline.
      timing.sleep_ms = elapsedMs(sleep_start);
    } else {
      timing.overrun_ms = elapsedMs(next_tick, before_sleep);
      next_tick = before_sleep;
    }
    timing.loop_ms = elapsedMs(loop_start);
    timing.thread_cpu_ms = static_cast<double>(
        lingtu::nav::platform::threadCpuNanoseconds() - cpu_start) / 1e6;
    (void)loop_health.observe(
        ControlLoopSample{timing.loop_ms, timing.sleep_ms, timing.overrun_ms,
                          {timing.sensor_drain_ms, timing.operator_drain_ms,
                           timing.command_drain_ms, timing.runtime_ms, timing.publish_ms},
                          timing.nav_tick_ms, timing.final_control_ms,
                          timing.sensor_take_ms, timing.sensor_apply_ms, timing.thread_cpu_ms});
    last_timing = timing;
  }

  current_timing = nullptr;
  return shutdown();
}

}  // namespace lingtu::nav::endpoint
