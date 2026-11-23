#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "planning/local/planner.hpp"
#include "safety/command.hpp"
#include "status/control_loop_health.hpp"
#include "status/nav_status_publisher.hpp"
#include "../collision_bitmap.hpp"

namespace {

using lingtu::nav::endpoint::CloudSyncDiagnostics;
using lingtu::nav::endpoint::CommandDiagnostics;
using lingtu::nav::endpoint::ControlLoopHealthSnapshot;
using lingtu::nav::endpoint::DynamicCluster;
using lingtu::nav::endpoint::FrameDiagnostics;
using lingtu::nav::endpoint::InputGateState;
using lingtu::nav::endpoint::LocalDiagnostics;
using lingtu::nav::endpoint::MotionLayerStats;
using lingtu::nav::endpoint::MotionStopEvidenceTracker;
using lingtu::nav::endpoint::NavStatusPublisher;
using lingtu::nav::endpoint::NavStatusPublisherActions;
using lingtu::nav::endpoint::OperatorMotionTransportDiagnostics;
using lingtu::nav::endpoint::PlanDiagnostics;
using lingtu::nav::endpoint::SensorOrigin;
using lingtu::nav::endpoint::StatusMotionLayerSample;
using lingtu::nav::endpoint::StatusPlannerSample;
using lingtu::nav::endpoint::StatusRuntimeState;
using lingtu::nav::endpoint::StatusWriterConfig;
using lingtu::nav::endpoint::TeleopDiagnostics;
using lingtu::nav::endpoint::TimingDiagnostics;
using lingtu::nav::endpoint::TraversabilityGrid;

void require(bool condition, const char *message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    std::exit(1);
  }
}

bool contains(const std::string &value, const std::string &expected) {
  return value.find(expected) != std::string::npos;
}

struct Fixture {
  static std::filesystem::path makeTempFile() {
    static std::atomic<int> counter{0};
    const int id = counter.fetch_add(1, std::memory_order_relaxed);
    return std::filesystem::temp_directory_path() /
           ("lingtu_test_nav_status_" +
            std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
            "_" + std::to_string(id) + ".json");
  }

  std::filesystem::path temp_file{makeTempFile()};
  double steady_s{10.0};
  double wall_s{1234.5};
  double sampled_wall_s{-1.0};
  int planner_calls{0};
  int motion_calls{0};
  int log_calls{0};

  ~Fixture() {
    std::error_code ec;
    std::filesystem::remove(temp_file, ec);
  }

  InputGateState input_gate;
  CloudSyncDiagnostics cloud_sync;
  FrameDiagnostics frames;
  OperatorMotionTransportDiagnostics operator_motion_transport;
  SensorOrigin sensor_origin;
  PlanDiagnostics plan;
  LocalDiagnostics local;
  TeleopDiagnostics teleop;
  std::vector<nav_kernel::Vec3> global_path;
  std::vector<nav_kernel::Vec3> local_path;
  nav_kernel::LocalPlannerDebugSnapshot local_debug;
  TraversabilityGrid traversability;
  lingtu::nav::tests::CollisionBitmap collision_bitmap{
      {-1.0, -1.0, -0.5}, {2.0, 1.0, 1.5}, 0.1};
  std::vector<float> obstacles{
      0.1F, 0.0F, 0.0F, -0.3F,
      1.0F, 2.0F, 3.0F, 0.5F,
  };
  std::vector<DynamicCluster> clusters;
  MotionLayerStats motion_stats;
  ControlLoopHealthSnapshot loop_health;
  StatusRuntimeState state;
  CommandDiagnostics commands;

  Fixture() {
    input_gate.ready = true;
    input_gate.reason = "ready";
    input_gate.driver_control_age_s = 0.1;
    input_gate.driver_control_ready = true;
    input_gate.driver_control_fresh = true;
    input_gate.driver_control_reason = "ready";
    local.cmd_vel.vx = 0.31;
    teleop.manual_mode = true;
    teleop.output.vx = 0.77;
    motion_stats.dynamic_cells = 6;
    motion_stats.predicted_points = 40;
    motion_stats.prediction_clusters = 2;
    motion_stats.prediction_horizon_s = 1.0;
    loop_health.ready = true;
    loop_health.healthy = false;
    loop_health.reason = "deadline_miss_ratio_high";
    loop_health.period_ms = 50.0;
    loop_health.window_samples = 120;
    loop_health.total_samples = 140;
    loop_health.loop_ms = {49.75, 50.0, 52.5, 55.0, 60.0};
    loop_health.work_ms = {10.25, 9.0, 18.5, 22.0, 24.5};
    loop_health.overrun_ms = {0.75, 0.0, 2.5, 4.0, 5.5};
    loop_health.deadline_misses = 8;
    loop_health.deadline_miss_ratio = 0.066667;
    loop_health.current_miss_streak = 1;
    loop_health.max_miss_streak = 4;
    loop_health.p95_utilization = 0.84;
    loop_health.max_utilization = 0.98;
    loop_health.history.first_sequence = 139;
    loop_health.history.overruns_ms = {5.5, 0.0};
    loop_health.history.overruns = {{139, 55.5, {1.0, 2.0, 0.0, 50.0, 1.0},25.0,17.0,.4,.6,12.5}};

    state.has_odom = true;
    state.has_map_odom_tf = true;
    state.path_active = true;
    state.counters.odom = 42;
    state.counters.goals = 5;
    state.counters.clouds = 9;
    state.counters.traversability = 7;
    state.counters.outputs = 11;
    state.counters.cmd_vel = 10;
    state.final_output = {"endpoint-a:boot", 17U};
    state.driver_control = {true, true, "ready", true};
    state.input_gate = &input_gate;
    operator_motion_transport.ack_sent = 4;
    operator_motion_transport.ack_publish_failed = 1;
    operator_motion_transport.status_sent = 8;
    operator_motion_transport.status_publish_failed = 2;
    operator_motion_transport.last_ack.observed = true;
    operator_motion_transport.last_ack.published = true;
    operator_motion_transport.last_ack.source_id = "gateway";
    operator_motion_transport.last_ack.source_epoch = 9;
    operator_motion_transport.last_ack.source_sequence = 12;
    operator_motion_transport.last_ack.request_id = "claim-12";
    operator_motion_transport.last_ack.action = 0;
    operator_motion_transport.last_ack.accepted = true;
    operator_motion_transport.last_ack.reason = "claimed";
    operator_motion_transport.last_ack.accepted_sequence = 12;
    operator_motion_transport.status.observed = true;
    operator_motion_transport.status.published = true;
    operator_motion_transport.status.active_source_id = "gateway";
    operator_motion_transport.status.active_source_epoch = 9;
    operator_motion_transport.status.has_active_authority = true;
    operator_motion_transport.status.has_active_sample = true;
    operator_motion_transport.status.last_sample_sequence = 13;
    operator_motion_transport.status.admitted_sequence = 13;
    operator_motion_transport.status.final_output_sequence = 17;
    operator_motion_transport.status.authority_reason = "sample_admitted";
    operator_motion_transport.status.input_gate_reason = "ready";
    operator_motion_transport.status.teleop_output.vx = 0.25;
    state.cloud_sync = &cloud_sync;
    state.frames = &frames;
    state.last_sensor_origin = &sensor_origin;
    state.operator_motion_transport = &operator_motion_transport;
    state.plan = &plan;
    state.local = &local;
    state.teleop = &teleop;
    state.global_path = &global_path;
    state.local_path = &local_path;
    state.local_planner_debug = &local_debug;
    state.local_map_traversability = &traversability;
    collision_bitmap.occupy({0.5, 0.0, 0.4});
    state.local_collision_map = collision_bitmap.view(1234.0, 3U);
    state.local_collision_map.observationSequence = 2U;

    commands.received = 3;
    commands.ack_sent = 2;
    commands.ack_publish_failed = 1;
  }

  StatusWriterConfig config() const { return config(temp_file.string()); }

  StatusWriterConfig config(std::string path) const {
    StatusWriterConfig result;
    result.status_file = std::move(path);
    result.control_mode = "autonomy";
    result.local_planner = "scan";
    result.product = "nav";
    result.product_session_id = "product-session-test";
    result.check_obstacle = true;
    result.use_traversability_cost = true;
    result.driver_control_max_age_s = 0.35;
    result.local_map_debug_point_limit = 4;
    result.stop_confirmation_timeout_s = 4.0;
    result.stop_confirmation_evidence = "zero_output_and_odometry";
    return result;
  }

  NavStatusPublisherActions actions() {
    NavStatusPublisherActions result;
    result.steady_now_s = [this]() { return steady_s; };
    result.wall_now_s = [this]() { return wall_s; };
    result.sample_planner = [this](double, TimingDiagnostics &timing) {
      ++planner_calls;
      timing.obstacle_merge_ms += 3.0;
      return StatusPlannerSample{true, true, false, obstacles.size() / 4, &obstacles};
    };
    result.sample_motion_layer = [this](double stamp_s) {
      ++motion_calls;
      sampled_wall_s = stamp_s;
      return StatusMotionLayerSample{17, motion_stats, &clusters};
    };
    result.sample_loop_health = [this]() { return loop_health; };
    result.log = [this](const std::string &) { ++log_calls; };
    return result;
  }

  std::string readSnapshot() const {
    std::ifstream in(temp_file);
    require(in.good(), "status snapshot file must exist");
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
  }
};

void testQueuedSnapshotOwnsCollisionBytesAfterInputChanges() {
  Fixture fixture;
  NavStatusPublisher publisher(fixture.config(), 2.0, fixture.actions());
  TimingDiagnostics previous, current;
  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "snapshot must submit to the writer");
  fixture.collision_bitmap.clear();
  publisher.flush();
  require(contains(fixture.readSnapshot(), "\"occupied_points_returned\": 1"),
          "queued sampling must retain the captured collision bitmap");
}

void testCadenceImmediateDisabledAndEmptyFileLog() {
  Fixture fixture;
  NavStatusPublisher publisher(fixture.config(), 2.0, fixture.actions());
  TimingDiagnostics previous;
  TimingDiagnostics current;

  require(!publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "publisher must wait for the first steady-clock deadline");
  fixture.steady_s = 12.0;
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "publisher must run at the steady-clock deadline");
  publisher.flush();
  require(fixture.planner_calls == 1, "due publish must sample planner once");
  require(fixture.motion_calls == 1, "due publish must sample motion once");
  require(std::abs(fixture.sampled_wall_s - fixture.wall_s) < 1e-9,
          "motion clusters must use the wall-clock status stamp");
  require(std::filesystem::exists(fixture.temp_file), "due publish must submit one snapshot");

  require(!publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "deadline must be scheduled before status work");
  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "requestImmediate must bypass the pending deadline");
  publisher.flush();

  Fixture disabled;
  NavStatusPublisher disabled_publisher(disabled.config(), 0.0, disabled.actions());
  disabled_publisher.requestImmediate();
  require(!disabled_publisher.publishIfDue(disabled.state, disabled.commands, previous, current),
          "non-positive intervals must remain disabled");
  require(disabled.planner_calls == 0, "disabled publisher must do no work");

  Fixture log_only;
  NavStatusPublisher log_only_publisher(log_only.config(""), 1.0, log_only.actions());
  log_only.steady_s = 11.0;
  require(log_only_publisher.publishIfDue(log_only.state, log_only.commands, previous, current),
          "empty status file must not disable periodic status");
  log_only_publisher.flush();
  require(log_only.log_calls == 1, "empty status file must still emit the log");
  require(!std::filesystem::exists(log_only.temp_file), "empty status file must skip snapshot I/O");
}

void testMissingCloudPoseSerializesUnavailableGap() {
  Fixture fixture;
  fixture.cloud_sync.last_pose_gap_s = std::numeric_limits<double>::infinity();
  NavStatusPublisher publisher(fixture.config(), 10.0, fixture.actions());
  TimingDiagnostics timing;
  publisher.requestImmediate();
  publisher.publishIfDue(fixture.state, fixture.commands, timing, timing);
  publisher.flush();
  require(contains(fixture.readSnapshot(), "\"last_pose_gap_s\": -1.000000"),
          "an empty pose buffer must produce valid JSON with an unavailable gap");
  fixture.cloud_sync.last_pose_gap_s = 0.125;
  publisher.requestImmediate();
  publisher.publishIfDue(fixture.state, fixture.commands, timing, timing);
  publisher.flush();
  require(contains(fixture.readSnapshot(), "\"last_pose_gap_s\": 0.125000"),
          "a finite pose gap must retain its measured value");
}

void testStatusSnapshotPreservesPrecedenceCountersFreshnessAndTiming() {
  Fixture fixture;
  auto config = fixture.config();
  config.publish_cmd_vel = true;
  NavStatusPublisher publisher(config, 10.0, fixture.actions());
  TimingDiagnostics previous;
  previous.loop_ms = 12.5;
  previous.obstacle_merge_ms = 4.5;
  TimingDiagnostics current;
  current.loop_ms = 99.0;
  current.obstacle_merge_ms = 1.0;
  current.status_log_ms = -1.0;
  current.status_snapshot_ms = -1.0;

  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "immediate autonomy snapshot must publish");
  publisher.flush();
  const std::string autonomy = fixture.readSnapshot();
  require(contains(autonomy, "\"product_session_id\": \"product-session-test\""),
          "status must expose the Product session identity");
  require(contains(autonomy, "\"owner\": \"scan_local_collision\"") &&
              !contains(autonomy, "local_planner_footprint"),
          "live obstacle overlay diagnostics must not claim robot footprint ownership");
  require(!contains(autonomy, "config_fingerprint"),
          "status must not expose a redundant native config fingerprint");
  require(contains(autonomy, "\"active_cmd_source\": \"autonomy\""),
          "active path must select autonomy source");
  require(contains(autonomy, "\"stop_confirmation_timeout_s\": 4.000000"),
          "status must expose the active stop confirmation product contract");
  require(contains(autonomy,
                   "\"stop_confirmation_evidence\": \"zero_output_and_odometry\""),
          "status must expose the active stop evidence policy");
  require(contains(autonomy,
                   "\"motion_stop_evidence\": {\"state\": \"NOT_REQUESTED\", "
                   "\"reason\": \"not_requested\", \"output_sequence\": 0, "
                   "\"updated_at_s\": 0.000000, "
                   "\"confirmation_state\": \"not_requested\", "
                   "\"driver_state_observed\": false, \"driver_zero_output\": false, "
                   "\"quiet_odometry_samples\": 0, "
                   "\"required_quiet_odometry_samples\": 0, "
                   "\"last_linear_speed_mps\": null, "
                   "\"last_angular_speed_radps\": null, "
                   "\"linear_speed_threshold_mps\": 0.000000, "
                   "\"angular_speed_threshold_radps\": 0.000000}"),
          "status must expose a complete not-requested motion-stop evidence snapshot");
  require(contains(autonomy, "\"operator_motion\": {\"schema_version\": 1") &&
              contains(autonomy, "\"interface_enabled\": false") &&
              contains(autonomy, "\"authority_owner\": \"native_endpoint\"") &&
              contains(autonomy, "\"control_ack_scope\": \"claim_hold_release\"") &&
              contains(autonomy, "\"sample_evidence\": \"status_sequences\"") &&
              contains(autonomy, "\"ack_sent\": 4") &&
              contains(autonomy, "\"ack_publish_failed\": 1") &&
              contains(autonomy, "\"status_sent\": 8") &&
              contains(autonomy, "\"status_publish_failed\": 2"),
          "autonomy without takeover must expose a disabled truthful operator-motion contract");
  require(contains(autonomy, "\"last_ack\": {\"observed\": true") &&
              contains(autonomy, "\"published\": true, \"source_id\": \"gateway\"") &&
              contains(autonomy, "\"source_sequence\": 12") &&
              contains(autonomy, "\"accepted_sequence\": 12"),
          "operator-motion status must mirror the last control ACK and publication result");
  require(contains(autonomy, "\"status\": {\"observed\": true") &&
              contains(autonomy, "\"active_source_id\": \"gateway\"") &&
              contains(autonomy, "\"has_active_authority\": true") &&
              contains(autonomy, "\"last_sample_sequence\": 13") &&
              contains(autonomy, "\"admitted_sequence\": 13") &&
              contains(autonomy, "\"final_output_sequence\": 17") &&
              contains(autonomy, "\"input_gate_reason\": \"ready\"") &&
              contains(autonomy, "\"teleop_output\": {\"vx\": 0.250000"),
          "operator-motion status must correlate sample admission with the final DDS output");
  require(contains(autonomy, "\"final_cmd_vel\": {\"vx\": 0.310000"),
          "autonomy final velocity must use local output");
  require(contains(autonomy, "\"manual_mode\": true"),
          "status must expose whether the active teleop sample requested manual escape");
  require(contains(autonomy, "\"final_output\": {\"published\": true") &&
              contains(autonomy, "\"producer_boot_id\": \"endpoint-a:boot\"") &&
              contains(autonomy, "\"output_sequence\": 17"),
          "final output must expose its exact DDS identity and correlated driver ACK");
  require(contains(autonomy, "\"driver_control\": {\"received\": true") &&
              contains(autonomy, "\"ready\": true") &&
              contains(autonomy, "\"zero_output\": true") &&
              contains(autonomy, "\"fresh\": true") && contains(autonomy, "\"age_s\": 0.100000"),
          "driver control must expose current acceptance evidence");
  require(contains(autonomy, "\"stamp_s\": 1234.500000"),
          "JSON snapshot must use wall-clock stamp");
  require(contains(autonomy, "\"has_traversability\": true"),
          "fresh traversability must be reported");
  require(contains(autonomy, "\"has_terrain_map\": true") &&
              contains(autonomy, "\"has_terrain_map_ext\": false"),
          "planner freshness flags must map into the snapshot");
  require(contains(autonomy, "\"collision\": {\"enabled\": true") &&
              contains(autonomy, "\"occupied_points_total\": 1") &&
              contains(autonomy, "\"occupied_points\": [[0.550000, 0.050000, 0.450000]]"),
          "local-map diagnostics must expose the exact collision layer consumed by SCAN");
  require(contains(autonomy, "\"source_obstacle_points_total\": 2") &&
              contains(autonomy, "\"obstacle_filter\": \"none\"") &&
              contains(autonomy, "\"obstacle_points_total\": 2"),
          "local-map diagnostics must report every registered obstacle point");
  require(contains(autonomy, "\"predicted_points\": 40") &&
              contains(autonomy, "\"prediction_clusters\": 2") &&
              contains(autonomy, "\"prediction_horizon_s\": 1.000000"),
          "motion-layer status must expose applied dynamic prediction evidence");
  require(contains(autonomy, "\"odom\": 42") && contains(autonomy, "\"command_requests\": 3"),
          "runtime and command counters must be preserved");
  require(contains(autonomy, "\"command_ack_publish_failed\": 1"),
          "failed command ACK publications must be observable");
  require(contains(autonomy, "\"loop\": 12.500000") &&
              contains(autonomy, "\"obstacle_merge\": 4.500000"),
          "JSON timing must use the previous completed tick");
  require(contains(autonomy, "\"control_loop_health\": {") &&
              contains(autonomy, "\"ready\": true") && contains(autonomy, "\"healthy\": false") &&
              contains(autonomy, "\"reason\": \"deadline_miss_ratio_high\"") &&
              contains(autonomy, "\"window_samples\": 120") &&
              contains(autonomy, "\"deadline_miss_ratio\": 0.066667") &&
              contains(autonomy, "\"p95_utilization\": 0.840000"),
          "JSON snapshot must expose top-level control-loop health state");
  require(contains(autonomy, "\"first_sequence\": 139, \"overruns_ms\": [5.500000,0.000000]") &&
              contains(autonomy, "\"sequence\":139,\"work_ms\":55.500000") &&
              contains(autonomy, "\"runtime_ms\":50.000000") &&
              contains(autonomy, "\"nav_tick_ms\":25.000000") &&
              contains(autonomy, "\"final_control_ms\":17.000000") &&
              contains(autonomy, "\"sensor_take_ms\":0.400000") &&
              contains(autonomy, "\"sensor_apply_ms\":0.600000") &&
              contains(autonomy, "\"thread_cpu_ms\":12.500000") &&
              contains(autonomy, "\"final_control\": 0.000000"),
          "publication must preserve intermediate overruns and their own stage context");
  require(contains(autonomy, "\"navigation_ready\": true"),
          "rolling performance warnings must preserve native motion permission");
  require(contains(autonomy, "\"loop_ms\": {\"mean\": 49.750000") &&
              contains(autonomy, "\"p50\": 50.000000") &&
              contains(autonomy, "\"p95\": 52.500000") &&
              contains(autonomy, "\"p99\": 55.000000") && contains(autonomy, "\"max\": 60.000000"),
          "JSON snapshot must expose the completed loop-time distribution");
  require(contains(autonomy, "\"work_ms\": {\"mean\": 10.250000") &&
              contains(autonomy, "\"p50\": 9.000000") && contains(autonomy, "\"p95\": 18.500000") &&
              contains(autonomy, "\"p99\": 22.000000") && contains(autonomy, "\"max\": 24.500000"),
          "JSON snapshot must expose the control-loop work distribution");
  require(std::abs(current.obstacle_merge_ms - 4.0) < 1e-9,
          "planner merge cost must accumulate into current timing");
  require(current.status_log_ms >= 0.0 && current.status_snapshot_ms >= 0.0,
          "current status timing fields must be updated");

  for (const bool ready : {false, true}) {
    fixture.loop_health.ready = ready;
    fixture.loop_health.reason = ready ? "consecutive_deadline_misses" : "warming_up";
    fixture.loop_health.current_miss_streak = ready ? 200U : 0U;
    publisher.requestImmediate();
    require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
            "performance diagnostic snapshot must publish");
    publisher.flush();
    const std::string perf_snapshot = fixture.readSnapshot();
    require(!contains(perf_snapshot, "\"control_loop_hold\"") &&
                contains(perf_snapshot, "\"resume_required\": false") &&
                contains(perf_snapshot, "\"navigation_ready\": true"),
            "performance diagnostics must not block motion admission");
  }
  fixture.state.path_active = false;
  fixture.input_gate.driver_control_age_s = 0.36;
  fixture.input_gate.driver_control_fresh = false;
  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "stale driver ACK snapshot must publish");
  publisher.flush();
  require(contains(fixture.readSnapshot(), "\"fresh\": false"),
          "an over-age driver sample must not acknowledge the final output");

  fixture.input_gate.driver_control_age_s = 0.1;
  fixture.input_gate.reason = "driver_control_transport_error";
  fixture.input_gate.driver_control_fresh = true;
  fixture.state.driver_control.ready = false;
  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "stale input-gate reason snapshot must publish");
  publisher.flush();
  require(contains(fixture.readSnapshot(), "\"fresh\": true"),
          "status must copy freshness without confusing a current fault with stale data");

  fixture.input_gate.reason = "ready";
  fixture.state.driver_control.ready = true;

  fixture.state.hold_reason = "stop_confirmation_timeout_stop_remains_latched";
  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "fault hold snapshot must publish");
  publisher.flush();
  const auto fault = fixture.readSnapshot();
  require(contains(fault, "\"operator_takeover_latched\": false") &&
              contains(fault, "\"active_cmd_source\": \"none\"") &&
              contains(fault, "\"hold_reason\": \"stop_confirmation_timeout_stop_remains_latched\"") &&
              contains(fault, "\"resume_required\": true") &&
              contains(fault, "\"final_cmd_vel\": {\"vx\": 0.000000"),
          "fault status must retain the cause and zero without claiming operator control");
  fixture.state.hold_reason.clear();

  fixture.state.operator_takeover_latched = true;
  fixture.state.teleop_request_active = true;
  fixture.teleop.fresh = false;
  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "manual-hold snapshot must publish");
  publisher.flush();
  const std::string manual_hold = fixture.readSnapshot();
  require(contains(manual_hold, "\"active_cmd_source\": \"manual_hold\"") &&
              contains(manual_hold, "\"resume_required\": true"),
          "stale takeover must select manual_hold source");
  require(contains(manual_hold, "\"final_cmd_vel\": {\"vx\": 0.770000"),
          "teleop request presence must select teleop final velocity");

  fixture.teleop.fresh = true;
  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "fresh teleop snapshot must publish");
  publisher.flush();
  require(contains(fixture.readSnapshot(), "\"active_cmd_source\": \"teleop\""),
          "fresh takeover request must select teleop source");

  fixture.state.estop_latched = true;
  fixture.state.estop_reason = "test_estop";
  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "estop snapshot must publish");
  publisher.flush();
  const std::string estop = fixture.readSnapshot();
  require(contains(estop, "\"active_cmd_source\": \"estop\""),
          "estop must have highest source precedence");
  require(contains(estop, "\"final_cmd_vel\": {\"vx\": 0.000000"),
          "estop must force a zero final velocity");
}

void testTrackingSnapshotPreservesProgressAndErrors() {
  Fixture fixture;
  fixture.local.prediction_count = 2;
  fixture.local.tracking.active = true;
  fixture.local.tracking.trajectoryId = 47;
  fixture.local.tracking.executionTimeS = 1.25;
  fixture.local.tracking.durationS = 4.5;
  fixture.local.tracking.positionErrorM = 0.12;
  fixture.local.tracking.headingErrorRad = -0.2;
  fixture.local.tracking.endDistanceM = 2.3;
  fixture.local.tracking.executionFrozen = true;
  fixture.local.tracking.finished = false;
  fixture.local.tracking.speedLimitMps = 0.35;
  NavStatusPublisher publisher(fixture.config(), 10.0, fixture.actions());
  TimingDiagnostics previous;
  TimingDiagnostics current;
  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "tracking status snapshot must publish");
  publisher.flush();
  const std::string active_tracking = fixture.readSnapshot();
  require(contains(active_tracking, "\"prediction_count\": 2"),
          "prediction decisions must survive asynchronous status publication");
  require(contains(active_tracking,
                   "\"tracking\": {\"active\": true, \"trajectory_id\": 47, "
                   "\"execution_time_s\": 1.250000, \"duration_s\": 4.500000, "
                   "\"position_error_m\": 0.120000, \"heading_error_rad\": -0.200000, "
                   "\"end_distance_m\": 2.300000, \"execution_frozen\": true, "
                   "\"finished\": false, \"speed_limit_mps\": 0.350000}"),
          "last_local must preserve reference-point error separately from endpoint distance");

  fixture.local.tracking = {};
  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "inactive tracking status snapshot must publish");
  publisher.flush();
  require(contains(fixture.readSnapshot(),
                   "\"tracking\": {\"active\": false, \"trajectory_id\": 0, "
                   "\"execution_time_s\": 0.000000, \"duration_s\": 0.000000"),
          "inactive tracking must not retain the previous trajectory's progress");
}

void testOperatorMotionReadinessDeclarationFollowsProductMode() {
  Fixture fixture;
  StatusWriterConfig config = fixture.config();
  config.control_mode = "autonomy";
  config.allow_teleop_takeover = true;
  NavStatusPublisher publisher(std::move(config), 10.0, fixture.actions());
  TimingDiagnostics previous;
  TimingDiagnostics current;

  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "takeover-enabled status snapshot must publish");
  publisher.flush();
  const std::string status = fixture.readSnapshot();
  require(contains(status, "\"operator_motion\": {\"schema_version\": 1") &&
              contains(status, "\"interface_enabled\": true") &&
              contains(status, "\"control_mode\": \"autonomy\"") &&
              contains(status, "\"allow_teleop_takeover\": true"),
          "autonomy takeover product must advertise the compiled operator-motion interface");
}

void testConfirmedMotionStopEvidenceIsPublished() {
  Fixture fixture;
  MotionStopEvidenceTracker evidence;
  evidence.confirmStop(23U, 1235.0);
  fixture.state.motion_stop_evidence = evidence.snapshot();

  NavStatusPublisher publisher(fixture.config(), 10.0, fixture.actions());
  TimingDiagnostics previous;
  TimingDiagnostics current;
  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "confirmed stop-evidence snapshot must publish");
  publisher.flush();

  const std::string status = fixture.readSnapshot();
  require(contains(status,
                   "\"motion_stop_evidence\": {\"state\": \"CONFIRMED\", "
                   "\"reason\": \"zero_output_confirmed\", \"output_sequence\": 23, "
                   "\"updated_at_s\": 1235.000000, "
                   "\"confirmation_state\": \"confirmed\", "
                   "\"driver_state_observed\": true, \"driver_zero_output\": true, "
                   "\"quiet_odometry_samples\": 0, "
                   "\"required_quiet_odometry_samples\": 0, "
                   "\"last_linear_speed_mps\": null, "
                   "\"last_angular_speed_radps\": null, "
                   "\"linear_speed_threshold_mps\": 0.000000, "
                   "\"angular_speed_threshold_radps\": 0.000000}"),
          "confirmed stop evidence must identify the zero-output state");
}

void testZeroKeepalivePreservesConfirmedMotionStopEvidence() {
  Fixture fixture;
  MotionStopEvidenceTracker evidence;
  evidence.confirmStop(40U, 3000.5);
  evidence.observePublishedFinalOutput(41U, nav_kernel::Twist{}, 3001.0);
  fixture.state.motion_stop_evidence = evidence.snapshot();

  NavStatusPublisher publisher(fixture.config(), 10.0, fixture.actions());
  TimingDiagnostics previous;
  TimingDiagnostics current;
  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "zero-keepalive stop-evidence snapshot must publish");
  publisher.flush();
  require(contains(fixture.readSnapshot(),
                   "\"motion_stop_evidence\": {\"state\": \"CONFIRMED\", "
                   "\"reason\": \"zero_output_confirmed\", \"output_sequence\": 40, "
                   "\"updated_at_s\": 3000.500000"),
          "a later zero keepalive must preserve the completed confirmation identity and time");
}

void testNonzeroOutputInvalidatesConfirmedMotionStopEvidence() {
  Fixture fixture;
  MotionStopEvidenceTracker evidence;
  evidence.confirmStop(50U, 4000.5);
  nav_kernel::Twist moving;
  moving.vx = 0.2;
  evidence.observePublishedFinalOutput(51U, moving, 4001.0);
  fixture.state.motion_stop_evidence = evidence.snapshot();

  NavStatusPublisher publisher(fixture.config(), 10.0, fixture.actions());
  TimingDiagnostics previous;
  TimingDiagnostics current;
  publisher.requestImmediate();
  require(publisher.publishIfDue(fixture.state, fixture.commands, previous, current),
          "nonzero-output stop-evidence snapshot must publish");
  publisher.flush();
  require(contains(fixture.readSnapshot(),
                   "\"motion_stop_evidence\": {\"state\": \"NOT_REQUESTED\", "
                   "\"reason\": \"nonzero_output_published\", \"output_sequence\": 0, "
                   "\"updated_at_s\": 4001.000000, "
                   "\"confirmation_state\": \"not_requested\", "
                   "\"driver_state_observed\": false, \"driver_zero_output\": false, "
                   "\"quiet_odometry_samples\": 0"),
          "a later nonzero final output must invalidate all evidence from the prior stop");
}

}  // namespace

int main() {
  testQueuedSnapshotOwnsCollisionBytesAfterInputChanges();
  testCadenceImmediateDisabledAndEmptyFileLog();
  testMissingCloudPoseSerializesUnavailableGap();
  testStatusSnapshotPreservesPrecedenceCountersFreshnessAndTiming();
  testTrackingSnapshotPreservesProgressAndErrors();
  testOperatorMotionReadinessDeclarationFollowsProductMode();
  testConfirmedMotionStopEvidenceIsPublished();
  testZeroKeepalivePreservesConfirmedMotionStopEvidence();
  testNonzeroOutputInvalidatesConfirmedMotionStopEvidence();
  return 0;
}
