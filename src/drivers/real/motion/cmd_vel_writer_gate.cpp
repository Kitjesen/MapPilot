#include "cmd_vel_writer_gate.hpp"

#include "lingtu_motion_core.h"

namespace lingtu::driver {

const char* cmdVelWriterReason(std::uint32_t matched_writers) noexcept {
  switch (lt_motion_writer_reason(matched_writers)) {
    case LT_MOTION_WRITER_SINGLE:
      return "single_cmd_vel_writer";
    case LT_MOTION_WRITER_MISSING:
      return "missing_cmd_vel_writer";
    default:
      return "ambiguous_cmd_vel_writers";
  }
}

CmdVelWriterDecision CmdVelWriterGate::update(
    std::uint32_t matched_writers) noexcept {
  std::uint8_t ready = ready_ ? 1U : 0U;
  LtMotionWriterDecision raw{};
  (void)lt_motion_writer_gate_update(&ready, matched_writers, &raw);
  ready_ = ready != 0U;

  CmdVelWriterDecision decision;
  decision.ready = raw.ready != 0U;
  decision.requires_stop = raw.requires_stop != 0U;
  decision.matched_writers = raw.matched_writers;
  decision.reason = cmdVelWriterReason(matched_writers);
  return decision;
}

void CmdVelWriterGate::reset() noexcept {
  std::uint8_t ready = ready_ ? 1U : 0U;
  (void)lt_motion_writer_gate_reset(&ready);
  ready_ = ready != 0U;
}

}  // namespace lingtu::driver
