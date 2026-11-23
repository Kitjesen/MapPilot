#include "command_freshness_gate.hpp"

#include <stdexcept>
#include <utility>

namespace lingtu::driver {

CommandFreshnessGate::CommandFreshnessGate(
    Boottime max_age,
    std::string expected_host_boot_id,
    bool cross_board_clock)
    : max_age_(max_age),
      expected_host_boot_id_(std::move(expected_host_boot_id)),
      cross_board_clock_(cross_board_clock) {
  if (max_age_ <= Boottime::zero()) {
    throw std::invalid_argument("command freshness max age must be positive");
  }
  if (expected_host_boot_id_.empty()) {
    throw std::invalid_argument(
        "command freshness expected host boot id must not be empty");
  }
}

CommandFreshnessDecision CommandFreshnessGate::evaluate(
    const CommandFreshnessInput& input) noexcept {
  const bool wildcard_host = cross_board_clock_ && expected_host_boot_id_ == "*";
  if (!wildcard_host && (input.host_boot_id.empty() ||
                         input.host_boot_id != expected_host_boot_id_)) {
    return {false, CommandFreshnessReason::BootMismatch};
  }
  if (input.producer_boot_id.empty()) {
    return {false, CommandFreshnessReason::ProducerBootMissing};
  }
  if (!cross_board_clock_) {
    if (input.source_boottime > input.receive_boottime) {
      return {false, CommandFreshnessReason::Future};
    }
    if (input.receive_boottime - input.source_boottime >= max_age_) {
      return {false, CommandFreshnessReason::Expired};
    }
    return {true, CommandFreshnessReason::Accepted};
  }

  const auto offset = input.receive_boottime - input.source_boottime;
  if (!has_offset_ || anchored_producer_boot_id_ != input.producer_boot_id) {
    try {
      anchored_producer_boot_id_.assign(
          input.producer_boot_id.data(), input.producer_boot_id.size());
    } catch (...) {
      return {false, CommandFreshnessReason::ProducerBootMissing};
    }
    has_offset_ = true;
    min_offset_ = offset;
    last_source_boottime_ = input.source_boottime;
    return {true, CommandFreshnessReason::Accepted};
  }

  if (input.source_boottime < last_source_boottime_) {
    return {false, CommandFreshnessReason::Expired};
  }
  constexpr auto kAllowedClockLead = std::chrono::milliseconds(50);
  if (offset < min_offset_) {
    if (min_offset_ - offset > kAllowedClockLead) {
      return {false, CommandFreshnessReason::Future};
    }
    min_offset_ = offset;
  }
  const auto estimated_age =
      (input.receive_boottime - min_offset_) - input.source_boottime;
  if (estimated_age >= max_age_) {
    return {false, CommandFreshnessReason::Expired};
  }
  last_source_boottime_ = input.source_boottime;
  return {true, CommandFreshnessReason::Accepted};
}

const char* freshnessReasonName(CommandFreshnessReason reason) noexcept {
  switch (reason) {
    case CommandFreshnessReason::Accepted:
      return "accepted";
    case CommandFreshnessReason::BootMismatch:
      return "boot_mismatch";
    case CommandFreshnessReason::ProducerBootMissing:
      return "producer_boot_missing";
    case CommandFreshnessReason::Future:
      return "future";
    case CommandFreshnessReason::Expired:
      return "expired";
  }
  return "unknown";
}

}  // namespace lingtu::driver
