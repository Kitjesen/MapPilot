#include "nav_kernel/velocity_smoother.hpp"

#include <stdexcept>
#include <string>

#include "lingtu_nav_core.h"

namespace nav_kernel {
namespace {

inline LtNavAxisLimits smootherToLtAxis(const VelocityAxisLimits &a) noexcept {
  return {a.minimum, a.maximum, a.acceleration, a.deceleration, a.deadband};
}

inline VelocityAxisLimits smootherFromLtAxis(const LtNavAxisLimits &a) noexcept {
  return {a.minimum, a.maximum, a.acceleration, a.deceleration, a.deadband};
}

inline LtNavSmootherConfig smootherToLtConfig(const VelocitySmootherConfig &c) noexcept {
  LtNavSmootherConfig out{};
  out.x = smootherToLtAxis(c.x);
  out.y = smootherToLtAxis(c.y);
  out.yaw = smootherToLtAxis(c.yaw);
  out.feedback_mode = c.feedback_mode == VelocityFeedbackMode::kClosedLoop
                          ? LT_NAV_FEEDBACK_CLOSED_LOOP
                          : LT_NAV_FEEDBACK_OPEN_LOOP;
  out.scale_velocities = c.scale_velocities ? 1U : 0U;
  out.target_timeout_s = c.target_timeout_s;
  out.feedback_timeout_s = c.feedback_timeout_s;
  out.max_step_s = c.max_step_s;
  out.future_tolerance_s = c.future_tolerance_s;
  return out;
}

inline VelocitySmootherConfig smootherFromLtConfig(const LtNavSmootherConfig &c) noexcept {
  VelocitySmootherConfig out{};
  out.x = smootherFromLtAxis(c.x);
  out.y = smootherFromLtAxis(c.y);
  out.yaw = smootherFromLtAxis(c.yaw);
  out.feedback_mode = c.feedback_mode == LT_NAV_FEEDBACK_CLOSED_LOOP
                          ? VelocityFeedbackMode::kClosedLoop
                          : VelocityFeedbackMode::kOpenLoop;
  out.target_timeout_s = c.target_timeout_s;
  out.feedback_timeout_s = c.feedback_timeout_s;
  out.max_step_s = c.max_step_s;
  out.future_tolerance_s = c.future_tolerance_s;
  out.scale_velocities = c.scale_velocities != 0U;
  return out;
}

inline void smootherSetError(std::string *error, int32_t rc) {
  if (error != nullptr) {
    *error = rc == 0 ? std::string{} : std::string(lt_nav_smoother_error_str(rc));
  }
}

inline LtNavSmootherState smootherPack(
    const VelocitySmootherConfig &config, bool configured, const Twist &target,
    double target_stamp_s, bool has_target, const Twist &feedback, double feedback_stamp_s,
    bool has_feedback, const Twist &last_output, double last_step_s, bool has_last_step) noexcept {
  LtNavSmootherState s{};
  s.config = smootherToLtConfig(config);
  s.target = {target.vx, target.vy, target.wz};
  s.target_stamp_s = target_stamp_s;
  s.feedback = {feedback.vx, feedback.vy, feedback.wz};
  s.feedback_stamp_s = feedback_stamp_s;
  s.last_output = {last_output.vx, last_output.vy, last_output.wz};
  s.last_step_s = last_step_s;
  s.configured = configured ? 1U : 0U;
  s.has_target = has_target ? 1U : 0U;
  s.has_feedback = has_feedback ? 1U : 0U;
  s.has_last_step = has_last_step ? 1U : 0U;
  return s;
}

inline void smootherUnpack(
    const LtNavSmootherState &s, VelocitySmootherConfig &config, bool &configured, Twist &target,
    double &target_stamp_s, bool &has_target, Twist &feedback, double &feedback_stamp_s,
    bool &has_feedback, Twist &last_output, double &last_step_s, bool &has_last_step) noexcept {
  config = smootherFromLtConfig(s.config);
  configured = s.configured != 0U;
  target = {s.target.vx, s.target.vy, s.target.wz};
  target_stamp_s = s.target_stamp_s;
  has_target = s.has_target != 0U;
  feedback = {s.feedback.vx, s.feedback.vy, s.feedback.wz};
  feedback_stamp_s = s.feedback_stamp_s;
  has_feedback = s.has_feedback != 0U;
  last_output = {s.last_output.vx, s.last_output.vy, s.last_output.wz};
  last_step_s = s.last_step_s;
  has_last_step = s.has_last_step != 0U;
}

}  // namespace

VelocitySmoother::VelocitySmoother() {
  std::string error;
  configured_ = Configure(VelocitySmootherConfig{}, &error);
}

VelocitySmoother::VelocitySmoother(const VelocitySmootherConfig &config) {
  std::string error;
  if (!Configure(config, &error)) {
    throw std::invalid_argument(error);
  }
}

bool VelocitySmoother::Configure(const VelocitySmootherConfig &config, std::string *error) {
  LtNavSmootherState s = smootherPack(config_, configured_, target_, target_stamp_s_, has_target_,
                                      feedback_, feedback_stamp_s_, has_feedback_, last_output_,
                                      last_step_s_, has_last_step_);
  const LtNavSmootherConfig lt_cfg = smootherToLtConfig(config);
  const int32_t rc = lt_nav_smoother_state_configure(&s, &lt_cfg);
  smootherSetError(error, rc);
  if (rc != 0) return false;
  smootherUnpack(s, config_, configured_, target_, target_stamp_s_, has_target_, feedback_,
                 feedback_stamp_s_, has_feedback_, last_output_, last_step_s_, has_last_step_);
  return true;
}

bool VelocitySmoother::SetTarget(const Twist &target, double timestamp_s, std::string *error) {
  LtNavSmootherState s = smootherPack(config_, configured_, target_, target_stamp_s_, has_target_,
                                      feedback_, feedback_stamp_s_, has_feedback_, last_output_,
                                      last_step_s_, has_last_step_);
  const LtNavTwist lt_t{target.vx, target.vy, target.wz};
  const int32_t rc = lt_nav_smoother_state_set_target(&s, &lt_t, timestamp_s);
  smootherSetError(error, rc);
  if (rc != 0) return false;
  smootherUnpack(s, config_, configured_, target_, target_stamp_s_, has_target_, feedback_,
                 feedback_stamp_s_, has_feedback_, last_output_, last_step_s_, has_last_step_);
  return true;
}

bool VelocitySmoother::SetFeedback(const Twist &velocity, double timestamp_s, std::string *error) {
  LtNavSmootherState s = smootherPack(config_, configured_, target_, target_stamp_s_, has_target_,
                                      feedback_, feedback_stamp_s_, has_feedback_, last_output_,
                                      last_step_s_, has_last_step_);
  const LtNavTwist lt_v{velocity.vx, velocity.vy, velocity.wz};
  const int32_t rc = lt_nav_smoother_state_set_feedback(&s, &lt_v, timestamp_s);
  smootherSetError(error, rc);
  if (rc != 0) return false;
  smootherUnpack(s, config_, configured_, target_, target_stamp_s_, has_target_, feedback_,
                 feedback_stamp_s_, has_feedback_, last_output_, last_step_s_, has_last_step_);
  return true;
}

bool VelocitySmoother::CommitApplied(const Twist &applied, double timestamp_s,
                                     std::string *error) {
  LtNavSmootherState s = smootherPack(config_, configured_, target_, target_stamp_s_, has_target_,
                                      feedback_, feedback_stamp_s_, has_feedback_, last_output_,
                                      last_step_s_, has_last_step_);
  const LtNavTwist lt_a{applied.vx, applied.vy, applied.wz};
  const int32_t rc = lt_nav_smoother_state_commit_applied(&s, &lt_a, timestamp_s);
  smootherSetError(error, rc);
  if (rc != 0) return false;
  smootherUnpack(s, config_, configured_, target_, target_stamp_s_, has_target_, feedback_,
                 feedback_stamp_s_, has_feedback_, last_output_, last_step_s_, has_last_step_);
  return true;
}

VelocitySmootherOutput VelocitySmoother::Step(double now_s) {
  LtNavSmootherState s = smootherPack(config_, configured_, target_, target_stamp_s_, has_target_,
                                      feedback_, feedback_stamp_s_, has_feedback_, last_output_,
                                      last_step_s_, has_last_step_);
  LtNavSmootherOutput raw{};
  (void)lt_nav_smoother_state_step(&s, now_s, &raw);
  smootherUnpack(s, config_, configured_, target_, target_stamp_s_, has_target_, feedback_,
                 feedback_stamp_s_, has_feedback_, last_output_, last_step_s_, has_last_step_);

  VelocitySmootherOutput output;
  output.command = {raw.command.vx, raw.command.vy, raw.command.wz};
  output.valid = raw.valid != 0U;
  output.limited = raw.limited != 0U;
  output.timed_out = raw.timed_out != 0U;
  output.feedback_used = raw.feedback_used != 0U;
  output.dt_clamped = raw.dt_clamped != 0U;
  output.reason = lt_nav_smoother_reason_str(raw.reason_code);
  return output;
}

VelocitySmootherOutput VelocitySmoother::Stop(double now_s, const std::string &reason) {
  LtNavSmootherState s = smootherPack(config_, configured_, target_, target_stamp_s_, has_target_,
                                      feedback_, feedback_stamp_s_, has_feedback_, last_output_,
                                      last_step_s_, has_last_step_);
  LtNavSmootherOutput raw{};
  (void)lt_nav_smoother_state_stop(&s, now_s, &raw);
  smootherUnpack(s, config_, configured_, target_, target_stamp_s_, has_target_, feedback_,
                 feedback_stamp_s_, has_feedback_, last_output_, last_step_s_, has_last_step_);

  VelocitySmootherOutput output;
  output.command = {};
  output.valid = raw.valid != 0U;
  output.reason = reason;
  return output;
}

void VelocitySmoother::Reset() {
  LtNavSmootherState s = smootherPack(config_, configured_, target_, target_stamp_s_, has_target_,
                                      feedback_, feedback_stamp_s_, has_feedback_, last_output_,
                                      last_step_s_, has_last_step_);
  lt_nav_smoother_state_reset(&s);
  smootherUnpack(s, config_, configured_, target_, target_stamp_s_, has_target_, feedback_,
                 feedback_stamp_s_, has_feedback_, last_output_, last_step_s_, has_last_step_);
}

}  // namespace nav_kernel
