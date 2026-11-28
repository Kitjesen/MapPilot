#include "posture.hpp"

#include "lingtu_motion_core.h"

#include <chrono>
#include <exception>
#include <memory>
#include <string>
#include <vector>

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

LtMotionPostureRequestView toReqView(const message::PostureRequest& req) noexcept {
  return LtMotionPostureRequestView{
      toStr(req.producer_boot_id),
      toStr(req.client_id),
      toStr(req.request_id),
      toStr(req.profile_name),
      toStr(req.external_session_id),
      req.action,
      req.phase,
  };
}

message::PostureRequest fromReqView(const LtMotionPostureRequestView& view) {
  return message::PostureRequest{
      fromStr(view.producer_boot_id),
      fromStr(view.client_id),
      fromStr(view.request_id),
      view.action,
      view.phase,
      fromStr(view.profile_name),
      fromStr(view.external_session_id),
  };
}

LtMotionPostureAckView toAckView(const message::PostureAck& ack) noexcept {
  LtMotionPostureAckView view{};
  view.request = toReqView(ack.request);
  view.reason = toStr(ack.reason);
  view.final_result = ack.final_result ? 1U : 0U;
  view.accepted = ack.accepted ? 1U : 0U;
  return view;
}

message::PostureAck fromAckView(const LtMotionPostureAckView& view) {
  return message::PostureAck{
      fromReqView(view.request),
      view.final_result != 0U,
      view.accepted != 0U,
      fromStr(view.reason),
  };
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

Result fromBodyResultView(const LtMotionBodyResultView& view) {
  Result result;
  result.ok = view.ok != 0U;
  result.transport_ok = view.transport_ok != 0U;
  result.accepted = view.accepted != 0U;
  result.stop_confirmed = view.stop_confirmed != 0U;
  result.calls = view.calls;
  result.error = fromStr(view.error);
  result.state.connected = view.state.connected != 0U;
  result.state.ready = view.state.ready != 0U;
  result.state.motors_enabled = view.state.motors_enabled != 0U;
  result.state.critical_fault = view.state.critical_fault != 0U;
  result.state.control_assured = view.state.control_assured != 0U;
  result.state.lease_valid = view.state.lease_valid != 0U;
  result.state.initial_zero_acknowledged = view.state.initial_zero_acknowledged != 0U;
  result.state.lease_remaining_ms = view.state.lease_remaining_ms;
  result.state.accepted_sequence = view.state.accepted_sequence;
  result.state.fsm = fromStr(view.state.fsm);
  result.state.reason = fromStr(view.state.reason);
  result.state.owner = fromStr(view.state.owner);
  result.state.owner_id = fromStr(view.state.owner_id);
  return result;
}

struct PostureTrampoline {
  Body* body{nullptr};
  std::exception_ptr exception;
};

std::uint8_t cbAborted(void* ctx) {
  return static_cast<PostureTrampoline*>(ctx)->exception != nullptr ? 1U : 0U;
}

std::int64_t cbNowNs(void*) {
  return toNs(Clock::now());
}

void cbCapabilities(void* ctx, LtMotionCapabilities* out) {
  auto* t = static_cast<PostureTrampoline*>(ctx);
  const auto caps = t->body->capabilities();
  out->stand = caps.stand ? 1U : 0U;
  out->sit = caps.sit ? 1U : 0U;
  out->recover = caps.recover ? 1U : 0U;
  out->damp = caps.damp ? 1U : 0U;
  out->motor_power = caps.motor_power ? 1U : 0U;
  out->external_control = caps.external_control ? 1U : 0U;
}

void cbExternalState(void* ctx, LtMotionExternalStateSink* sink) {
  auto* t = static_cast<PostureTrampoline*>(ctx);
  try {
    const auto ext = t->body->externalState();
    lt_motion_external_state_set(
        sink,
        toStr(ext.session_id),
        ext.selected ? 1U : 0U,
        ext.active ? 1U : 0U,
        ext.motors_enabled ? 1U : 0U,
        ext.last_sequence,
        toStr(ext.reason),
        ext.input_window,
        ext.fresh ? 1U : 0U,
        ext.joint_count,
        ext.motor_disable_confirmed ? 1U : 0U);
  } catch (...) {
    t->exception = std::current_exception();
  }
}

std::uint8_t cbExternalSelected(void* ctx) {
  auto* t = static_cast<PostureTrampoline*>(ctx);
  try {
    return t->body->externalSelected() ? 1U : 0U;
  } catch (...) {
    t->exception = std::current_exception();
    return 0U;
  }
}

void cbInspectControl(void* ctx, LtMotionBodyResultSink* sink) {
  auto* t = static_cast<PostureTrampoline*>(ctx);
  try {
    pushBodyResult(t->body->inspectControl(), sink);
  } catch (...) {
    t->exception = std::current_exception();
  }
}

void cbStop(void* ctx, LtMotionBodyResultSink* sink) {
  auto* t = static_cast<PostureTrampoline*>(ctx);
  pushBodyResult(t->body->stop(), sink);
}

void cbAct(void* ctx, std::uint32_t action, LtMotionBodyResultSink* sink) {
  auto* t = static_cast<PostureTrampoline*>(ctx);
  try {
    pushBodyResult(t->body->act(static_cast<BodyAction>(action)), sink);
  } catch (...) {
    t->exception = std::current_exception();
  }
}

void cbMotorPower(void* ctx, std::uint8_t enabled, LtMotionBodyResultSink* sink) {
  auto* t = static_cast<PostureTrampoline*>(ctx);
  try {
    pushBodyResult(t->body->motorPower(enabled != 0U), sink);
  } catch (...) {
    t->exception = std::current_exception();
  }
}

void cbReadProfile(void* ctx, LtMotionProfileReadSink* sink) {
  auto* t = static_cast<PostureTrampoline*>(ctx);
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

void cbSwitchProfile(void* ctx, LtMotionStr name, LtMotionBodyResultSink* sink) {
  auto* t = static_cast<PostureTrampoline*>(ctx);
  try {
    pushBodyResult(t->body->switchProfile(fromStr(name)), sink);
  } catch (...) {
    t->exception = std::current_exception();
  }
}

void cbEnterExternal(void* ctx, LtMotionStr session, LtMotionBodyResultSink* sink) {
  auto* t = static_cast<PostureTrampoline*>(ctx);
  try {
    pushBodyResult(t->body->enterExternal(fromStr(session)), sink);
  } catch (...) {
    t->exception = std::current_exception();
  }
}

void cbEnableExternal(void* ctx, LtMotionBodyResultSink* sink) {
  auto* t = static_cast<PostureTrampoline*>(ctx);
  try {
    pushBodyResult(t->body->enableExternal(), sink);
  } catch (...) {
    t->exception = std::current_exception();
  }
}

void cbExitExternal(void* ctx, LtMotionBodyResultSink* sink) {
  auto* t = static_cast<PostureTrampoline*>(ctx);
  try {
    pushBodyResult(t->body->exitExternal(), sink);
  } catch (...) {
    t->exception = std::current_exception();
  }
}

}  // namespace

PostureReply PostureControl::request(
    const message::PostureRequest& request,
    Body& body,
    const std::string& zero_producer,
    bool fresh_zero,
    bool profile_busy) {
  std::vector<LtMotionPostureAckView> completed_views;
  completed_views.reserve(completed_.size());
  for (const auto& ack : completed_) {
    completed_views.push_back(toAckView(ack));
  }

  LtMotionPostureStateIn state_in{};
  state_in.has_preparing = preparing_.has_value() ? 1U : 0U;
  state_in.hold = hold_ ? 1U : 0U;
  state_in.resume_when_standing = resume_when_standing_ ? 1U : 0U;
  state_in.accepted_at_ns = toNs(accepted_at_);
  if (preparing_.has_value()) {
    state_in.preparing = toReqView(*preparing_);
  }
  state_in.completed = completed_views.empty() ? nullptr : completed_views.data();
  state_in.completed_len = completed_views.size();

  const LtMotionPostureRequestView req_view = toReqView(request);

  PostureTrampoline trampoline{&body, nullptr};
  LtMotionPostureBodyOps ops{};
  ops.ctx = &trampoline;
  ops.aborted = &cbAborted;
  ops.now_ns = &cbNowNs;
  ops.capabilities = &cbCapabilities;
  ops.external_state = &cbExternalState;
  ops.external_selected = &cbExternalSelected;
  ops.inspect_control = &cbInspectControl;
  ops.stop = &cbStop;
  ops.act = &cbAct;
  ops.motor_power = &cbMotorPower;
  ops.read_profile = &cbReadProfile;
  ops.switch_profile = &cbSwitchProfile;
  ops.enter_external = &cbEnterExternal;
  ops.enable_external = &cbEnableExternal;
  ops.exit_external = &cbExitExternal;

  std::unique_ptr<LtMotionPostureOutHandle, decltype(&lt_motion_posture_out_destroy)> out(
      lt_motion_posture_request(
          &state_in,
          &req_view,
          &ops,
          toStr(zero_producer),
          fresh_zero ? 1U : 0U,
          profile_busy ? 1U : 0U),
      &lt_motion_posture_out_destroy);
  if (trampoline.exception) {
    std::rethrow_exception(trampoline.exception);
  }

  PostureReply reply{{request, true, false, {}}, std::nullopt, false};
  if (!out) {
    return reply;
  }

  std::uint8_t hold_out = 0U;
  std::uint8_t resume_out = 0U;
  std::int64_t accepted_at_ns_out = 0;
  std::uint8_t has_preparing_out = 0U;
  LtMotionPostureRequestView preparing_out{};
  std::size_t completed_len_out = 0U;
  if (lt_motion_posture_out_state(
          out.get(),
          &hold_out,
          &resume_out,
          &accepted_at_ns_out,
          &has_preparing_out,
          &preparing_out,
          &completed_len_out) == LT_MOTION_OK) {
    hold_ = hold_out != 0U;
    resume_when_standing_ = resume_out != 0U;
    accepted_at_ = fromNs(accepted_at_ns_out);
    if (has_preparing_out != 0U) {
      preparing_ = fromReqView(preparing_out);
    } else {
      preparing_.reset();
    }
    completed_.clear();
    for (std::size_t i = 0; i < completed_len_out; ++i) {
      LtMotionPostureAckView ack_view{};
      if (lt_motion_posture_out_completed(out.get(), i, &ack_view) == LT_MOTION_OK) {
        completed_.push_back(fromAckView(ack_view));
      }
    }
  }

  LtMotionPostureAckView ack_view{};
  std::uint8_t new_req = 0U;
  std::uint8_t has_result = 0U;
  LtMotionBodyResultView res_view{};
  if (lt_motion_posture_out_reply(out.get(), &ack_view, &new_req, &has_result, &res_view) ==
      LT_MOTION_OK) {
    reply.ack = fromAckView(ack_view);
    reply.new_request = new_req != 0U;
    if (has_result != 0U) {
      reply.result = fromBodyResultView(res_view);
    }
  }
  return reply;
}

void PostureControl::observeBody(const BodyState& state) noexcept {
  std::uint8_t hold = hold_ ? 1U : 0U;
  std::uint8_t resume = resume_when_standing_ ? 1U : 0U;
  (void)lt_motion_posture_observe_body(
      &hold,
      &resume,
      toNs(accepted_at_),
      state.fresh ? 1U : 0U,
      toNs(state.observed_at),
      static_cast<std::uint32_t>(state.posture));
  hold_ = hold != 0U;
  resume_when_standing_ = resume != 0U;
}

}  // namespace lingtu::driver
