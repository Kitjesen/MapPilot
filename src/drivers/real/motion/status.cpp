#include "status.hpp"

#include "lingtu_motion_core.h"
#include "message/generated/topics.hpp"

#include <chrono>
#include <cstdio>

namespace lingtu::driver {
namespace {

LtMotionStr toStr(std::string_view value) noexcept {
  return LtMotionStr{value.data(), value.size()};
}

LtMotionVelocity toVel(const Velocity& v) noexcept {
  return LtMotionVelocity{v.vx_mps, v.vy_mps, v.yaw_rps};
}

Velocity fromVel(const LtMotionVelocity& v) noexcept {
  return Velocity{v.vx_mps, v.vy_mps, v.yaw_rps};
}

LtMotionBodyState toBodyState(const BodyState& b) noexcept {
  LtMotionBodyState out{};
  out.fresh = b.fresh ? 1U : 0U;
  out.velocity_available = b.velocity_available ? 1U : 0U;
  out.odometry_position_available = b.odometry_position_available ? 1U : 0U;
  out.height_available = b.height_available ? 1U : 0U;
  out.posture = static_cast<std::uint32_t>(b.posture);
  out.observed_at_ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(b.observed_at.time_since_epoch())
          .count();
  out.velocity = toVel(b.velocity);
  out.odometry_position_m[0] = b.odometry_position_m[0];
  out.odometry_position_m[1] = b.odometry_position_m[1];
  out.odometry_position_m[2] = b.odometry_position_m[2];
  out.height_m = b.height_m;
  return out;
}

LtMotionRunPod packRun(const MotionRunEvidence& r) noexcept {
  LtMotionRunPod p{};
  p.available = r.available ? 1U : 0U;
  p.active = r.active ? 1U : 0U;
  p.start_position_available = r.start_position_available ? 1U : 0U;
  p.end_position_available = r.end_position_available ? 1U : 0U;
  p.last_observed_velocity_available = r.last_observed_velocity_available ? 1U : 0U;
  p.id = r.id;
  p.start_s = r.start_s;
  p.end_s = r.end_s;
  for (int i = 0; i < 3; ++i) {
    p.start_position_m[i] = r.start_position_m[i];
    p.end_position_m[i] = r.end_position_m[i];
  }
  p.command_samples = r.command_samples;
  p.observed_samples = r.observed_samples;
  p.commanded_distance_m = r.commanded_distance_m;
  p.observed_velocity_distance_m = r.observed_velocity_distance_m;
  p.last_commanded_linear_mps = r.last_commanded_linear_mps;
  p.last_observed_linear_mps = r.last_observed_linear_mps;
  return p;
}

void unpackRun(const LtMotionRunPod& p, MotionRunEvidence& r) noexcept {
  r.available = p.available != 0U;
  r.active = p.active != 0U;
  r.start_position_available = p.start_position_available != 0U;
  r.end_position_available = p.end_position_available != 0U;
  r.last_observed_velocity_available = p.last_observed_velocity_available != 0U;
  r.id = p.id;
  r.start_s = p.start_s;
  r.end_s = p.end_s;
  for (int i = 0; i < 3; ++i) {
    r.start_position_m[i] = p.start_position_m[i];
    r.end_position_m[i] = p.end_position_m[i];
  }
  r.command_samples = p.command_samples;
  r.observed_samples = p.observed_samples;
  r.commanded_distance_m = p.commanded_distance_m;
  r.observed_velocity_distance_m = p.observed_velocity_distance_m;
  r.last_commanded_linear_mps = p.last_commanded_linear_mps;
  r.last_observed_linear_mps = p.last_observed_linear_mps;
}

LtMotionVelocityTracking packTracking(const RuntimeStats& s) noexcept {
  LtMotionVelocityTracking t{};
  t.last_motion_command = toVel(s.last_motion_command);
  t.last_observed_velocity = toVel(s.last_observed_velocity);
  t.last_observed_velocity_available = s.last_observed_velocity_available ? 1U : 0U;
  t.velocity_tracking_samples = s.velocity_tracking_samples;
  t.commanded_linear_speed_sum = s.commanded_linear_speed_sum;
  t.observed_linear_speed_sum = s.observed_linear_speed_sum;
  return t;
}

void unpackTracking(const LtMotionVelocityTracking& t, RuntimeStats& s) noexcept {
  s.last_motion_command = fromVel(t.last_motion_command);
  s.last_observed_velocity = fromVel(t.last_observed_velocity);
  s.last_observed_velocity_available = t.last_observed_velocity_available != 0U;
  s.velocity_tracking_samples = t.velocity_tracking_samples;
  s.commanded_linear_speed_sum = t.commanded_linear_speed_sum;
  s.observed_linear_speed_sum = t.observed_linear_speed_sum;
}

}  // namespace

void recordFreshnessDecision(
    RuntimeStats& stats,
    const CommandFreshnessDecision& decision) noexcept {
  LtMotionFreshnessStats raw{
      stats.freshness_accepted,
      stats.freshness_rejected,
      stats.freshness_boot_mismatch,
      stats.freshness_producer_boot_missing,
      stats.freshness_future,
      stats.freshness_expired,
  };
  const char* reason_name = nullptr;
  (void)lt_motion_record_freshness(
      &raw, decision.accepted ? 1U : 0U, static_cast<std::uint32_t>(decision.reason), &reason_name);
  stats.freshness_accepted = raw.accepted;
  stats.freshness_rejected = raw.rejected;
  stats.freshness_boot_mismatch = raw.boot_mismatch;
  stats.freshness_producer_boot_missing = raw.producer_boot_missing;
  stats.freshness_future = raw.future;
  stats.freshness_expired = raw.expired;
  if (reason_name != nullptr) {
    stats.last_freshness_reason = reason_name;
  }
}

void recordVelocityTracking(
    RuntimeStats& stats,
    const Velocity& command,
    const BodyState& body) noexcept {
  LtMotionVelocityTracking tracking = packTracking(stats);
  const LtMotionVelocity cmd = toVel(command);
  const LtMotionVelocity bvel = toVel(body.velocity);
  (void)lt_motion_record_velocity_tracking(
      &tracking, &cmd, &bvel, body.velocity_available ? 1U : 0U);
  unpackTracking(tracking, stats);
}

void recordMotionOutput(
    RuntimeStats& stats,
    const Velocity& command,
    const BodyState& body,
    std::string_view output_kind,
    double stamp_s) noexcept {
  LtMotionOutputState st{};
  st.tracking = packTracking(stats);
  st.motion_run_count = stats.motion_run_count;
  st.current_run = packRun(stats.current_motion_run);
  st.last_completed_run = packRun(stats.last_completed_motion_run);

  const LtMotionVelocity cmd = toVel(command);
  const LtMotionBodyState bstate = toBodyState(body);
  (void)lt_motion_record_motion_output(&st, &cmd, &bstate, stamp_s);

  unpackTracking(st.tracking, stats);
  stats.motion_run_count = st.motion_run_count;
  unpackRun(st.current_run, stats.current_motion_run);
  unpackRun(st.last_completed_run, stats.last_completed_motion_run);
  if (st.run_started != 0U) {
    stats.current_motion_run.end_output_kind = "none";
  }
  if (st.run_completed != 0U) {
    stats.last_completed_motion_run.end_output_kind = std::string(output_kind);
    stats.current_motion_run.end_output_kind = "none";
  }
}

void writeStatus(
    const Config& config,
    const Core& core,
    const RuntimeStats& stats,
    const AdapterDiagnostics& adapter,
    double stamp_s) {
  if (config.status_file.empty()) {
    return;
  }

  const auto& counts = core.counters();
  const auto& velocity = core.lastVelocity();

  LtMotionStatusInput inp{};
  inp.dds_topic = toStr(lingtu::message::kNavCmdVel.topic);
  inp.dds_wire_topic = toStr(lingtu::message::kNavCmdVel.dds_topic);
  inp.domain_id = config.domain_id;
  inp.matched_cmd_vel_writers = stats.matched_cmd_vel_writers;
  inp.rpc_timeout_ms = config.rpc_timeout.count();
  inp.limits = {
      config.limits.max_linear_mps,
      config.limits.max_angular_rps,
      std::chrono::duration_cast<std::chrono::nanoseconds>(config.limits.command_timeout).count(),
  };
  inp.core_active = core.active() ? 1U : 0U;
  inp.connected = stats.connected ? 1U : 0U;
  inp.ready = stats.ready ? 1U : 0U;
  inp.cmd_vel_writer_ready = stats.cmd_vel_writer_ready ? 1U : 0U;
  inp.zero_output = stats.zero_output ? 1U : 0U;
  inp.stamp_s = stamp_s;
  inp.core_counters = {
      counts.received,
      counts.accepted,
      counts.rejected_frame,
      counts.rejected_nonfinite,
      counts.watchdog_stops,
      counts.invalid_stops,
  };
  inp.core_last_velocity = toVel(velocity);
  inp.capabilities.stand = stats.capabilities.stand ? 1U : 0U;
  inp.capabilities.sit = stats.capabilities.sit ? 1U : 0U;
  inp.capabilities.recover = stats.capabilities.recover ? 1U : 0U;
  inp.capabilities.damp = stats.capabilities.damp ? 1U : 0U;
  inp.capabilities.motor_power = stats.capabilities.motor_power ? 1U : 0U;
  inp.capabilities.external_control = stats.capabilities.external_control ? 1U : 0U;
  inp.control.connected = stats.control.connected ? 1U : 0U;
  inp.control.ready = stats.control.ready ? 1U : 0U;
  inp.control.motors_enabled = stats.control.motors_enabled ? 1U : 0U;
  inp.control.critical_fault = stats.control.critical_fault ? 1U : 0U;
  inp.control.control_assured = stats.control.control_assured ? 1U : 0U;
  inp.control.lease_valid = stats.control.lease_valid ? 1U : 0U;
  inp.control.initial_zero_acknowledged = stats.control.initial_zero_acknowledged ? 1U : 0U;
  inp.control.lease_remaining_ms = stats.control.lease_remaining_ms;
  inp.control.accepted_sequence = stats.control.accepted_sequence;
  inp.control.fsm = toStr(stats.control.fsm);
  inp.control.reason = toStr(stats.control.reason);
  inp.control.owner = toStr(stats.control.owner);
  inp.control.owner_id = toStr(stats.control.owner_id);
  inp.body = toBodyState(stats.body);
  inp.health.fresh = stats.health.fresh ? 1U : 0U;
  inp.health.healthy = stats.health.healthy ? 1U : 0U;
  inp.health.fault_code = stats.health.fault_code;
  inp.health.reason = toStr(stats.health.reason);
  inp.adapter.name = toStr(adapter.name);
  inp.adapter.protocol = toStr(adapter.protocol);
  inp.adapter.target = toStr(adapter.target);
  inp.adapter.control_owner = toStr(adapter.control_owner);
  inp.adapter.control_owner_id = toStr(adapter.control_owner_id);
  inp.adapter.state_code_available = adapter.state_code_available ? 1U : 0U;
  inp.adapter.state_code = adapter.state_code;
  inp.dds_samples = stats.dds_samples;
  inp.backend_calls = stats.backend_calls;
  inp.backend_errors = stats.backend_errors;
  inp.commands_sent = stats.commands_sent;
  inp.zeros_sent = stats.zeros_sent;
  inp.command_rejections = stats.command_rejections;
  inp.lease_refreshes = stats.lease_refreshes;
  inp.lease_rejections = stats.lease_rejections;
  inp.cmd_vel_writer_faults = stats.cmd_vel_writer_faults;
  inp.freshness_stats = {
      stats.freshness_accepted,
      stats.freshness_rejected,
      stats.freshness_boot_mismatch,
      stats.freshness_producer_boot_missing,
      stats.freshness_future,
      stats.freshness_expired,
  };
  inp.last_receive_s = stats.last_receive_s;
  inp.last_send_s = stats.last_send_s;
  inp.last_reason = toStr(stats.last_reason);
  inp.last_output_kind = toStr(stats.last_output_kind);
  inp.cmd_vel_writer_reason = toStr(stats.cmd_vel_writer_reason);
  inp.last_freshness_reason = toStr(stats.last_freshness_reason);
  inp.last_error = toStr(stats.last_error);
  inp.velocity_tracking = packTracking(stats);
  inp.current_run = packRun(stats.current_motion_run);
  inp.current_run_end_output_kind = toStr(stats.current_motion_run.end_output_kind);
  inp.last_completed_run = packRun(stats.last_completed_motion_run);
  inp.last_completed_run_end_output_kind = toStr(stats.last_completed_motion_run.end_output_kind);

  if (lt_motion_write_status_file(toStr(config.status_file), &inp) != LT_MOTION_OK) {
    std::fprintf(stderr, "%s\n", lt_motion_last_error());
  }
}

}  // namespace lingtu::driver
