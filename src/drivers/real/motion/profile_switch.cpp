#include "profile_switch.hpp"

#include "lingtu_motion_core.h"

#include <chrono>
#include <exception>
#include <memory>
#include <string>
#include <utility>

namespace lingtu::driver {
namespace {

LtMotionStr toStr(const std::string& value) noexcept {
  return LtMotionStr{value.data(), value.size()};
}

std::string fromStr(LtMotionStr value) {
  return value.ptr && value.len > 0 ? std::string(value.ptr, value.len) : std::string{};
}

std::int64_t toNs(Clock::time_point tp) noexcept {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(tp.time_since_epoch()).count();
}

Clock::time_point fromNs(std::int64_t ns) noexcept {
  return Clock::time_point{
      std::chrono::duration_cast<Clock::duration>(std::chrono::nanoseconds(ns))};
}

void pushBodyResult(const Result& result, LtMotionBodyResultSink* sink) {
  LtMotionBodyResultView view{};
  view.ok = result.ok ? 1U : 0U;
  view.transport_ok = result.transport_ok ? 1U : 0U;
  view.accepted = result.accepted ? 1U : 0U;
  view.stop_confirmed = result.stop_confirmed ? 1U : 0U;
  view.calls = result.calls;
  view.error = toStr(result.error);
  view.state.connected = result.state.connected ? 1U : 0U;
  view.state.ready = result.state.ready ? 1U : 0U;
  view.state.motors_enabled = result.state.motors_enabled ? 1U : 0U;
  view.state.critical_fault = result.state.critical_fault ? 1U : 0U;
  view.state.control_assured = result.state.control_assured ? 1U : 0U;
  view.state.lease_valid = result.state.lease_valid ? 1U : 0U;
  view.state.initial_zero_acknowledged = result.state.initial_zero_acknowledged ? 1U : 0U;
  view.state.lease_remaining_ms = result.state.lease_remaining_ms;
  view.state.accepted_sequence = result.state.accepted_sequence;
  view.state.fsm = toStr(result.state.fsm);
  view.state.reason = toStr(result.state.reason);
  view.state.owner = toStr(result.state.owner);
  view.state.owner_id = toStr(result.state.owner_id);
  lt_motion_body_result_set(sink, &view);
}

struct BodyTrampoline {
  Body* body{nullptr};
  std::exception_ptr exception;
};

std::uint8_t cbAborted(void* ctx) {
  return static_cast<BodyTrampoline*>(ctx)->exception != nullptr ? 1U : 0U;
}

void cbReadProfile(void* ctx, LtMotionProfileReadSink* sink) {
  auto* t = static_cast<BodyTrampoline*>(ctx);
  try {
    const auto observed = t->body->readProfile();
    lt_motion_profile_read_set(
        sink,
        observed.supported ? 1U : 0U,
        observed.fresh ? 1U : 0U,
        observed.grounded ? 1U : 0U,
        observed.requires_grounded ? 1U : 0U,
        observed.requires_disabled ? 1U : 0U,
        observed.motors_enabled.has_value() ? 1U : 0U,
        observed.motors_enabled.value_or(false) ? 1U : 0U,
        observed.control_free ? 1U : 0U,
        observed.critical_fault ? 1U : 0U,
        toStr(observed.current),
        toStr(observed.reason));
    for (const auto& name : observed.available) {
      lt_motion_profile_read_push_avail(sink, toStr(name));
    }
  } catch (...) {
    t->exception = std::current_exception();
  }
}

std::uint32_t cbBodyPosture(void* ctx) {
  auto* t = static_cast<BodyTrampoline*>(ctx);
  try {
    return static_cast<std::uint32_t>(t->body->state().posture);
  } catch (...) {
    t->exception = std::current_exception();
    return LT_MOTION_POSTURE_UNKNOWN;
  }
}

void cbStop(void* ctx, LtMotionBodyResultSink* sink) {
  auto* t = static_cast<BodyTrampoline*>(ctx);
  pushBodyResult(t->body->stop(), sink);
}

void cbAct(void* ctx, std::uint32_t action, LtMotionBodyResultSink* sink) {
  auto* t = static_cast<BodyTrampoline*>(ctx);
  try {
    pushBodyResult(t->body->act(static_cast<BodyAction>(action)), sink);
  } catch (...) {
    t->exception = std::current_exception();
  }
}

void cbMotorPower(void* ctx, std::uint8_t enabled, LtMotionBodyResultSink* sink) {
  auto* t = static_cast<BodyTrampoline*>(ctx);
  try {
    pushBodyResult(t->body->motorPower(enabled != 0U), sink);
  } catch (...) {
    t->exception = std::current_exception();
  }
}

void cbSwitchProfile(void* ctx, LtMotionStr name, LtMotionBodyResultSink* sink) {
  auto* t = static_cast<BodyTrampoline*>(ctx);
  try {
    pushBodyResult(t->body->switchProfile(fromStr(name)), sink);
  } catch (...) {
    t->exception = std::current_exception();
  }
}

void cbRefresh(void* ctx, LtMotionBodyResultSink* sink) {
  auto* t = static_cast<BodyTrampoline*>(ctx);
  try {
    pushBodyResult(t->body->refresh(), sink);
  } catch (...) {
    t->exception = std::current_exception();
  }
}

}  // namespace

ProfileSwitch::ProfileSwitch(std::string up, std::string down)
    : up_(std::move(up)), down_(std::move(down)) {}

void ProfileSwitch::request(const ProfileRequest& request, Clock::time_point now) {
  LtMotionProfileStateIn in{};
  in.up = toStr(up_);
  in.down = toStr(down_);
  in.previous_profile = toStr(previous_profile_);
  in.task_id = toStr(status_.task_id);
  in.requirement = toStr(status_.requirement);
  in.phase = toStr(status_.phase);
  in.requested_profile = toStr(status_.requested_profile);
  in.active_profile = toStr(status_.active_profile);
  in.reason = toStr(status_.reason);
  in.stage = static_cast<std::uint32_t>(stage_);
  in.posture_requested = posture_requested_ ? 1U : 0U;
  in.stopped = stopped_ ? 1U : 0U;
  in.motion_changed = motion_changed_ ? 1U : 0U;
  in.paused = paused_ ? 1U : 0U;
  in.last_request_ns = toNs(last_request_);
  in.next_step_ns = toNs(next_step_);
  in.has_initial_motors_enabled = initial_motors_enabled_.has_value() ? 1U : 0U;
  in.initial_motors_enabled = initial_motors_enabled_.value_or(false) ? 1U : 0U;

  std::unique_ptr<LtMotionProfileOutHandle, decltype(&lt_motion_profile_out_destroy)> out(
      lt_motion_profile_request(&in, toStr(request.task_id), toStr(request.requirement), toNs(now)),
      &lt_motion_profile_out_destroy);
  if (!out) return;
  LtMotionProfileStateIn view{};
  if (lt_motion_profile_out_view(out.get(), &view) != LT_MOTION_OK) return;

  previous_profile_ = fromStr(view.previous_profile);
  status_.task_id = fromStr(view.task_id);
  status_.requirement = fromStr(view.requirement);
  status_.phase = fromStr(view.phase);
  status_.requested_profile = fromStr(view.requested_profile);
  status_.active_profile = fromStr(view.active_profile);
  status_.reason = fromStr(view.reason);
  stage_ = static_cast<Stage>(view.stage);
  posture_requested_ = view.posture_requested != 0U;
  stopped_ = view.stopped != 0U;
  motion_changed_ = view.motion_changed != 0U;
  paused_ = view.paused != 0U;
  last_request_ = fromNs(view.last_request_ns);
  next_step_ = fromNs(view.next_step_ns);
  if (view.has_initial_motors_enabled != 0U) {
    initial_motors_enabled_ = view.initial_motors_enabled != 0U;
  } else {
    initial_motors_enabled_.reset();
  }
}

bool ProfileSwitch::holdsMotion() const noexcept {
  return lt_motion_profile_holds_motion(
             static_cast<std::uint32_t>(stage_), motion_changed_ ? 1U : 0U) != 0U;
}

void ProfileSwitch::wait(std::string reason, Clock::time_point now) {
  status_.phase = "waiting";
  status_.reason = std::move(reason);
  next_step_ = now + std::chrono::seconds(1);
}

void ProfileSwitch::fail(std::string reason) {
  stage_ = Stage::Failed;
  status_.phase = "failed";
  status_.reason = std::move(reason);
}

void ProfileSwitch::cancel(std::string reason) {
  LtMotionProfileStateIn in{};
  in.up = toStr(up_);
  in.down = toStr(down_);
  in.previous_profile = toStr(previous_profile_);
  in.task_id = toStr(status_.task_id);
  in.requirement = toStr(status_.requirement);
  in.phase = toStr(status_.phase);
  in.requested_profile = toStr(status_.requested_profile);
  in.active_profile = toStr(status_.active_profile);
  in.reason = toStr(status_.reason);
  in.stage = static_cast<std::uint32_t>(stage_);
  in.posture_requested = posture_requested_ ? 1U : 0U;
  in.stopped = stopped_ ? 1U : 0U;
  in.motion_changed = motion_changed_ ? 1U : 0U;
  in.paused = paused_ ? 1U : 0U;
  in.last_request_ns = toNs(last_request_);
  in.next_step_ns = toNs(next_step_);
  in.has_initial_motors_enabled = initial_motors_enabled_.has_value() ? 1U : 0U;
  in.initial_motors_enabled = initial_motors_enabled_.value_or(false) ? 1U : 0U;

  std::unique_ptr<LtMotionProfileOutHandle, decltype(&lt_motion_profile_out_destroy)> out(
      lt_motion_profile_cancel(&in, toStr(reason)), &lt_motion_profile_out_destroy);
  if (!out) return;
  LtMotionProfileStateIn view{};
  if (lt_motion_profile_out_view(out.get(), &view) != LT_MOTION_OK) return;
  stage_ = static_cast<Stage>(view.stage);
  status_.phase = fromStr(view.phase);
  status_.reason = fromStr(view.reason);
}

void ProfileSwitch::resetBlocked() {
  LtMotionProfileStateIn in{};
  in.up = toStr(up_);
  in.down = toStr(down_);
  in.previous_profile = toStr(previous_profile_);
  in.task_id = toStr(status_.task_id);
  in.requirement = toStr(status_.requirement);
  in.phase = toStr(status_.phase);
  in.requested_profile = toStr(status_.requested_profile);
  in.active_profile = toStr(status_.active_profile);
  in.reason = toStr(status_.reason);
  in.stage = static_cast<std::uint32_t>(stage_);
  in.posture_requested = posture_requested_ ? 1U : 0U;
  in.stopped = stopped_ ? 1U : 0U;
  in.motion_changed = motion_changed_ ? 1U : 0U;
  in.paused = paused_ ? 1U : 0U;
  in.last_request_ns = toNs(last_request_);
  in.next_step_ns = toNs(next_step_);
  in.has_initial_motors_enabled = initial_motors_enabled_.has_value() ? 1U : 0U;
  in.initial_motors_enabled = initial_motors_enabled_.value_or(false) ? 1U : 0U;

  std::unique_ptr<LtMotionProfileOutHandle, decltype(&lt_motion_profile_out_destroy)> out(
      lt_motion_profile_reset_blocked(&in), &lt_motion_profile_out_destroy);
  if (!out) return;
  LtMotionProfileStateIn view{};
  if (lt_motion_profile_out_view(out.get(), &view) != LT_MOTION_OK) return;
  stage_ = static_cast<Stage>(view.stage);
  status_.phase = fromStr(view.phase);
  status_.reason = fromStr(view.reason);
  paused_ = view.paused != 0U;
}

void ProfileSwitch::step(Body& body, Clock::time_point now, bool zero_command) {
  LtMotionProfileStateIn in{};
  in.up = toStr(up_);
  in.down = toStr(down_);
  in.previous_profile = toStr(previous_profile_);
  in.task_id = toStr(status_.task_id);
  in.requirement = toStr(status_.requirement);
  in.phase = toStr(status_.phase);
  in.requested_profile = toStr(status_.requested_profile);
  in.active_profile = toStr(status_.active_profile);
  in.reason = toStr(status_.reason);
  in.stage = static_cast<std::uint32_t>(stage_);
  in.posture_requested = posture_requested_ ? 1U : 0U;
  in.stopped = stopped_ ? 1U : 0U;
  in.motion_changed = motion_changed_ ? 1U : 0U;
  in.paused = paused_ ? 1U : 0U;
  in.last_request_ns = toNs(last_request_);
  in.next_step_ns = toNs(next_step_);
  in.has_initial_motors_enabled = initial_motors_enabled_.has_value() ? 1U : 0U;
  in.initial_motors_enabled = initial_motors_enabled_.value_or(false) ? 1U : 0U;

  BodyTrampoline trampoline{&body, nullptr};
  LtMotionProfileBodyOps ops{};
  ops.ctx = &trampoline;
  ops.aborted = &cbAborted;
  ops.read_profile = &cbReadProfile;
  ops.body_posture = &cbBodyPosture;
  ops.stop = &cbStop;
  ops.act = &cbAct;
  ops.motor_power = &cbMotorPower;
  ops.switch_profile = &cbSwitchProfile;
  ops.refresh = &cbRefresh;

  std::unique_ptr<LtMotionProfileOutHandle, decltype(&lt_motion_profile_out_destroy)> out(
      lt_motion_profile_step(&in, &ops, toNs(now), zero_command ? 1U : 0U),
      &lt_motion_profile_out_destroy);
  if (trampoline.exception) {
    std::rethrow_exception(trampoline.exception);
  }
  if (!out) return;
  LtMotionProfileStateIn view{};
  if (lt_motion_profile_out_view(out.get(), &view) != LT_MOTION_OK) return;

  previous_profile_ = fromStr(view.previous_profile);
  status_.task_id = fromStr(view.task_id);
  status_.requirement = fromStr(view.requirement);
  status_.phase = fromStr(view.phase);
  status_.requested_profile = fromStr(view.requested_profile);
  status_.active_profile = fromStr(view.active_profile);
  status_.reason = fromStr(view.reason);
  stage_ = static_cast<Stage>(view.stage);
  posture_requested_ = view.posture_requested != 0U;
  stopped_ = view.stopped != 0U;
  motion_changed_ = view.motion_changed != 0U;
  paused_ = view.paused != 0U;
  last_request_ = fromNs(view.last_request_ns);
  next_step_ = fromNs(view.next_step_ns);
  if (view.has_initial_motors_enabled != 0U) {
    initial_motors_enabled_ = view.initial_motors_enabled != 0U;
  } else {
    initial_motors_enabled_.reset();
  }
}

}  // namespace lingtu::driver
