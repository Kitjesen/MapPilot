#include "core.hpp"

#include "lingtu_motion_core.h"

#include <chrono>
#include <stdexcept>
#include <utility>

namespace lingtu::driver {
namespace {

LtMotionStr toStr(std::string_view value) noexcept {
  return LtMotionStr{value.data(), value.size()};
}

std::int64_t toNs(TimePoint tp) noexcept {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(tp.time_since_epoch()).count();
}

std::int64_t toNs(Boottime dur) noexcept {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(dur).count();
}

TimePoint fromNs(std::int64_t ns) noexcept {
  return TimePoint{std::chrono::duration_cast<Clock::duration>(std::chrono::nanoseconds(ns))};
}

std::uint32_t toCReason(ActionReason reason) noexcept {
  switch (reason) {
    case ActionReason::Command:
      return LT_MOTION_ACTION_COMMAND;
    case ActionReason::Watchdog:
      return LT_MOTION_ACTION_WATCHDOG;
    case ActionReason::InvalidFrame:
      return LT_MOTION_ACTION_INVALID_FRAME;
    case ActionReason::NonFinite:
      return LT_MOTION_ACTION_NONFINITE;
    case ActionReason::ConnectProbe:
      return LT_MOTION_ACTION_CONNECT_PROBE;
    case ActionReason::Fault:
      return LT_MOTION_ACTION_FAULT;
    case ActionReason::Shutdown:
      return LT_MOTION_ACTION_SHUTDOWN;
  }
  return 0xFFFFFFFFU;
}

ActionReason fromCReason(std::uint32_t reason) noexcept {
  switch (reason) {
    case LT_MOTION_ACTION_COMMAND:
      return ActionReason::Command;
    case LT_MOTION_ACTION_WATCHDOG:
      return ActionReason::Watchdog;
    case LT_MOTION_ACTION_INVALID_FRAME:
      return ActionReason::InvalidFrame;
    case LT_MOTION_ACTION_NONFINITE:
      return ActionReason::NonFinite;
    case LT_MOTION_ACTION_CONNECT_PROBE:
      return ActionReason::ConnectProbe;
    case LT_MOTION_ACTION_FAULT:
      return ActionReason::Fault;
    case LT_MOTION_ACTION_SHUTDOWN:
      return ActionReason::Shutdown;
    default:
      return ActionReason::Fault;
  }
}

LtMotionLimits toCLimits(const Limits& limits) noexcept {
  return LtMotionLimits{
      limits.max_linear_mps,
      limits.max_angular_rps,
      std::chrono::duration_cast<std::chrono::nanoseconds>(limits.command_timeout).count(),
  };
}

LtMotionAction toCAction(const Action& action) noexcept {
  LtMotionAction out{};
  out.velocity = {action.velocity.vx_mps, action.velocity.vy_mps, action.velocity.yaw_rps};
  out.reason = toCReason(action.reason);
  return out;
}

Action fromCAction(const LtMotionAction& raw) noexcept {
  return Action{
      Velocity{raw.velocity.vx_mps, raw.velocity.vy_mps, raw.velocity.yaw_rps},
      fromCReason(raw.reason),
  };
}

LtMotionCoreState packState(
    const Limits& limits,
    const Counters& counters,
    const Velocity& last_velocity,
    TimePoint last_command,
    bool active,
    const std::optional<Action>& pending) noexcept {
  LtMotionCoreState st{};
  st.limits = toCLimits(limits);
  st.counters = {
      counters.received,
      counters.accepted,
      counters.rejected_frame,
      counters.rejected_nonfinite,
      counters.watchdog_stops,
      counters.invalid_stops,
  };
  st.last_velocity = {last_velocity.vx_mps, last_velocity.vy_mps, last_velocity.yaw_rps};
  st.last_command_ns = toNs(last_command);
  st.active = active ? 1U : 0U;
  st.has_pending = pending.has_value() ? 1U : 0U;
  if (pending.has_value()) {
    st.pending = toCAction(*pending);
  }
  return st;
}

void unpackState(
    const LtMotionCoreState& st,
    Counters& counters,
    Velocity& last_velocity,
    TimePoint& last_command,
    bool& active,
    std::optional<Action>& pending) noexcept {
  counters.received = st.counters.received;
  counters.accepted = st.counters.accepted;
  counters.rejected_frame = st.counters.rejected_frame;
  counters.rejected_nonfinite = st.counters.rejected_nonfinite;
  counters.watchdog_stops = st.counters.watchdog_stops;
  counters.invalid_stops = st.counters.invalid_stops;
  last_velocity = {st.last_velocity.vx_mps, st.last_velocity.vy_mps, st.last_velocity.yaw_rps};
  last_command = fromNs(st.last_command_ns);
  active = st.active != 0U;
  if (st.has_pending != 0U) {
    pending = fromCAction(st.pending);
  } else {
    pending.reset();
  }
}

}  // namespace

Core::Core(Limits limits)
    : Core(std::move(limits), "legacy-host-boot") {}

Core::Core(Limits limits, std::string expected_host_boot_id)
    : limits_(limits),
      freshness_gate_(limits.command_timeout, std::move(expected_host_boot_id)) {
  const LtMotionLimits raw_limits = toCLimits(limits_);
  if (lt_motion_core_validate_limits(&raw_limits) != LT_MOTION_OK) {
    throw std::invalid_argument(lt_motion_last_error());
  }
}

std::optional<Action> Core::accept(
    std::string_view frame,
    double vx,
    double vy,
    double wz,
    TimePoint now) {
  ++counters_.received;
  return acceptPayload(frame, vx, vy, wz, now);
}

FreshCommandResult Core::accept(
    const CommandFreshnessInput& freshness,
    std::string_view frame,
    double vx,
    double vy,
    double wz,
    TimePoint received_at) {
  ++counters_.received;
  const auto decision = freshness_gate_.evaluate(freshness);
  if (!decision.accepted) {
    return {decision, std::nullopt};
  }
  const auto transferred_ns = lt_motion_core_transfer_time(
      toNs(received_at), toNs(freshness.receive_boottime), toNs(freshness.source_boottime));
  return {decision, acceptPayload(frame, vx, vy, wz, fromNs(transferred_ns))};
}

std::optional<Action> Core::acceptPayload(
    std::string_view frame,
    double vx,
    double vy,
    double wz,
    TimePoint now) {
  LtMotionCoreState st =
      packState(limits_, counters_, last_velocity_, last_command_, active_, pending_);
  std::uint8_t has_action = 0U;
  LtMotionAction action{};
  (void)lt_motion_core_accept_payload(
      &st, toStr(frame), vx, vy, wz, toNs(now), &has_action, &action);
  unpackState(st, counters_, last_velocity_, last_command_, active_, pending_);
  if (has_action == 0U) {
    return std::nullopt;
  }
  return fromCAction(action);
}

std::optional<Action> Core::poll(TimePoint now) {
  LtMotionCoreState st =
      packState(limits_, counters_, last_velocity_, last_command_, active_, pending_);
  std::uint8_t has_action = 0U;
  LtMotionAction action{};
  (void)lt_motion_core_poll(&st, toNs(now), &has_action, &action);
  unpackState(st, counters_, last_velocity_, last_command_, active_, pending_);
  if (has_action == 0U) {
    return std::nullopt;
  }
  return fromCAction(action);
}

std::optional<Action> Core::take(TimePoint now) {
  LtMotionCoreState st =
      packState(limits_, counters_, last_velocity_, last_command_, active_, pending_);
  std::uint8_t has_action = 0U;
  LtMotionAction action{};
  (void)lt_motion_core_take(&st, toNs(now), &has_action, &action);
  unpackState(st, counters_, last_velocity_, last_command_, active_, pending_);
  if (has_action == 0U) {
    return std::nullopt;
  }
  return fromCAction(action);
}

Action Core::forceStop(ActionReason reason) noexcept {
  LtMotionCoreState st =
      packState(limits_, counters_, last_velocity_, last_command_, active_, pending_);
  LtMotionAction action{};
  (void)lt_motion_core_force_stop(&st, toCReason(reason), &action);
  unpackState(st, counters_, last_velocity_, last_command_, active_, pending_);
  return fromCAction(action);
}

void Core::reset() noexcept {
  LtMotionCoreState st =
      packState(limits_, counters_, last_velocity_, last_command_, active_, pending_);
  (void)lt_motion_core_reset(&st);
  unpackState(st, counters_, last_velocity_, last_command_, active_, pending_);
}

std::optional<Action> Core::reject(ActionReason reason) {
  if (!active_) {
    return std::nullopt;
  }
  ++counters_.invalid_stops;
  pending_ = forceStop(reason);
  return pending_;
}

const char* reasonName(ActionReason reason) noexcept {
  return lt_motion_action_reason_name(toCReason(reason));
}

bool supportedBodyFrame(std::string_view frame) noexcept {
  return lt_motion_supported_body_frame(toStr(frame)) != 0U;
}

}  // namespace lingtu::driver
