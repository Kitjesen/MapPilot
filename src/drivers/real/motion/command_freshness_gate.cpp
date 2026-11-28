#include "command_freshness_gate.hpp"

#include "lingtu_motion_core.h"

#include <chrono>
#include <stdexcept>
#include <utility>

namespace lingtu::driver {
namespace {

LtMotionStr toStr(std::string_view value) noexcept {
  return LtMotionStr{value.data(), value.size()};
}

std::int64_t toNs(Boottime value) noexcept {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(value).count();
}

Boottime fromNs(std::int64_t value) noexcept {
  return std::chrono::duration_cast<Boottime>(std::chrono::nanoseconds(value));
}

CommandFreshnessReason fromCReason(std::uint32_t reason) noexcept {
  switch (reason) {
    case LT_MOTION_FRESHNESS_ACCEPTED:
      return CommandFreshnessReason::Accepted;
    case LT_MOTION_FRESHNESS_BOOT_MISMATCH:
      return CommandFreshnessReason::BootMismatch;
    case LT_MOTION_FRESHNESS_PRODUCER_BOOT_MISSING:
      return CommandFreshnessReason::ProducerBootMissing;
    case LT_MOTION_FRESHNESS_FUTURE:
      return CommandFreshnessReason::Future;
    case LT_MOTION_FRESHNESS_EXPIRED:
      return CommandFreshnessReason::Expired;
    default:
      return CommandFreshnessReason::BootMismatch;
  }
}

std::uint32_t toCReason(CommandFreshnessReason reason) noexcept {
  switch (reason) {
    case CommandFreshnessReason::Accepted:
      return LT_MOTION_FRESHNESS_ACCEPTED;
    case CommandFreshnessReason::BootMismatch:
      return LT_MOTION_FRESHNESS_BOOT_MISMATCH;
    case CommandFreshnessReason::ProducerBootMissing:
      return LT_MOTION_FRESHNESS_PRODUCER_BOOT_MISSING;
    case CommandFreshnessReason::Future:
      return LT_MOTION_FRESHNESS_FUTURE;
    case CommandFreshnessReason::Expired:
      return LT_MOTION_FRESHNESS_EXPIRED;
  }
  return 0xFFFFFFFFU;
}

}  // namespace

CommandFreshnessGate::CommandFreshnessGate(
    Boottime max_age,
    std::string expected_host_boot_id,
    bool cross_board_clock)
    : max_age_(max_age),
      expected_host_boot_id_(std::move(expected_host_boot_id)),
      cross_board_clock_(cross_board_clock) {
  if (lt_motion_freshness_validate_config(toNs(max_age_), toStr(expected_host_boot_id_)) !=
      LT_MOTION_OK) {
    throw std::invalid_argument(lt_motion_last_error());
  }
}

CommandFreshnessDecision CommandFreshnessGate::evaluate(
    const CommandFreshnessInput& input) noexcept {
  LtMotionFreshnessConfig cfg{};
  cfg.max_age_ns = toNs(max_age_);
  cfg.expected_host_boot_id = toStr(expected_host_boot_id_);
  cfg.cross_board_clock = cross_board_clock_ ? 1U : 0U;

  LtMotionFreshnessState state{};
  state.anchored_producer_boot_id = toStr(anchored_producer_boot_id_);
  state.min_offset_ns = toNs(min_offset_);
  state.last_source_boottime_ns = toNs(last_source_boottime_);
  state.has_offset = has_offset_ ? 1U : 0U;

  LtMotionFreshnessInput raw_input{};
  raw_input.host_boot_id = toStr(input.host_boot_id);
  raw_input.producer_boot_id = toStr(input.producer_boot_id);
  raw_input.source_boottime_ns = toNs(input.source_boottime);
  raw_input.receive_boottime_ns = toNs(input.receive_boottime);

  LtMotionFreshnessDecision decision{};
  (void)lt_motion_freshness_evaluate(&cfg, &state, &raw_input, &decision);

  if (state.update_anchored_producer != 0U) {
    try {
      anchored_producer_boot_id_.assign(
          input.producer_boot_id.data(), input.producer_boot_id.size());
    } catch (...) {
      return {false, CommandFreshnessReason::ProducerBootMissing};
    }
  }
  has_offset_ = state.has_offset != 0U;
  min_offset_ = fromNs(state.min_offset_ns);
  last_source_boottime_ = fromNs(state.last_source_boottime_ns);
  return {decision.accepted != 0U, fromCReason(decision.reason)};
}

const char* freshnessReasonName(CommandFreshnessReason reason) noexcept {
  return lt_motion_freshness_reason_name(toCReason(reason));
}

}  // namespace lingtu::driver
