#include "control/operator.hpp"

#include <cmath>
#include <utility>

namespace lingtu::nav::endpoint {

OperatorMotionAuthority::OperatorMotionAuthority(OperatorMotionAuthorityOptions options,
                                                 OperatorZeroPublisher publish_zero)
    : options_(options), publish_zero_(std::move(publish_zero)) {}

void OperatorMotionAuthority::setZeroPublisher(OperatorZeroPublisher publish_zero) {
  publish_zero_ = std::move(publish_zero);
}

OperatorMotionReceipt OperatorMotionAuthority::claim(const OperatorMotionClaim &claim) {
  if (claim.source_id.empty()) return reject("source_id_empty");
  if (claim.source_id.size() > options_.max_source_id_bytes) return reject("source_id_too_long");
  if (claim.epoch == 0) return reject("epoch_zero");
  if (claim.sequence == 0) return reject("sequence_zero");
  if (!(claim.now_monotonic_s > 0.0)) return reject("claim_time_invalid");
  if (!(claim.lease_ttl_s > 0.0)) return reject("lease_ttl_invalid");
  if (claim.lease_ttl_s > options_.max_lease_ttl_s) return reject("lease_ttl_too_long");
  if (snapshot_.zero_unconfirmed) return reject("zero_unconfirmed");

  if (snapshot_.has_active_authority && !hasLiveAuthority(claim.now_monotonic_s)) {
    expireLease();
    return reject("authority_lease_expired");
  }
  if (hasLiveAuthority(claim.now_monotonic_s)) {
    if (snapshot_.active_source_id != claim.source_id) return reject("authority_busy");
    if (claim.epoch < snapshot_.active_epoch) return reject("stale_epoch");
    if (claim.epoch > snapshot_.active_epoch && !releaseUnusedAuthority() &&
        !publishZeroOrLatch("operator_motion_epoch_transition", true)) {
      return reject("zero_publish_failed");
    }
    if (snapshot_.has_active_authority && claim.sequence <= snapshot_.last_sequence) {
      return reject("non_monotonic_sequence");
    }
  }

  const bool changed = !snapshot_.has_active_authority ||
                       snapshot_.active_source_id != claim.source_id ||
                       snapshot_.active_epoch != claim.epoch;
  if (changed) {
    clearSample();
    snapshot_.last_sequence = 0;
    snapshot_.last_sample_sequence = 0;
  }
  snapshot_.has_active_authority = true;
  snapshot_.active_source_id = claim.source_id;
  snapshot_.active_epoch = claim.epoch;
  active_lease_ttl_s_ = claim.lease_ttl_s;
  snapshot_.lease_until_monotonic_s = claim.now_monotonic_s + claim.lease_ttl_s;
  snapshot_.last_sequence = claim.sequence;
  return accept("claimed", changed, false);
}

OperatorMotionReceipt OperatorMotionAuthority::submit(const OperatorMotionSample &sample,
                                                      double mono_s, double wall_s) {
  if (sample.source_id.size() > options_.max_source_id_bytes) return reject("source_id_too_long");
  if (!snapshot_.has_active_authority) return reject("no_active_authority");
  if (snapshot_.zero_unconfirmed) return reject("zero_unconfirmed");
  if (!hasLiveAuthority(mono_s)) {
    expireLease();
    return reject("authority_lease_expired");
  }
  if (sample.source_id != snapshot_.active_source_id) return reject("not_active_source");
  if (sample.epoch != snapshot_.active_epoch) return reject("not_active_epoch");
  if (sample.sequence <= snapshot_.last_sequence) return reject("non_monotonic_sequence");
  if (!(sample.source_stamp_wall_s > 0.0)) return reject("sample_stamp_invalid");
  if (sample.source_stamp_wall_s > wall_s + options_.future_tolerance_s) {
    return reject("sample_stamp_future");
  }
  if (wall_s - sample.source_stamp_wall_s > options_.max_sample_age_s) {
    return reject("sample_stamp_stale");
  }
  if (sample.deadline_wall_s > 0.0 && sample.deadline_wall_s < wall_s) {
    return reject("sample_deadline_expired");
  }
  const auto &cmd = sample.command;
  if (!std::isfinite(cmd.vx) || !std::isfinite(cmd.vy) || !std::isfinite(cmd.wz)) {
    return reject("command_non_finite");
  }

  snapshot_.last_sequence = sample.sequence;
  snapshot_.last_sample_sequence = sample.sequence;
  if (active_lease_ttl_s_ > 0.0) {
    snapshot_.lease_until_monotonic_s = mono_s + active_lease_ttl_s_;
  }
  if (!sample.deadman) {
    if (releaseUnusedAuthority()) return accept("hold_no_motion", true, false);
    if (!publishZeroOrLatch("operator_motion_deadman_hold", false)) {
      return reject("zero_publish_failed");
    }
    return accept("deadman_released_hold", false, true);
  }

  snapshot_.has_active_sample = true;
  snapshot_.holding = false;
  snapshot_.active_sample_manual_mode = sample.manual_mode;
  snapshot_.active_sample = sample.command;
  return accept("sample_accepted", false, true);
}

OperatorMotionReceipt OperatorMotionAuthority::release(const OperatorMotionRelease &ctrl) {
  return applyControl(ctrl, true, "operator_motion_release", "release_no_motion",
                      "release_zero_published");
}

OperatorMotionReceipt OperatorMotionAuthority::hold(const OperatorMotionRelease &ctrl) {
  return applyControl(ctrl, false, "operator_motion_hold", "hold_no_motion",
                      "hold_zero_published");
}

OperatorMotionReceipt OperatorMotionAuthority::tick(double mono_s) {
  if (snapshot_.zero_unconfirmed) {
    if (!hasLiveAuthority(mono_s)) pending_release_on_zero_ = true;
    if (!publishZeroOrLatch("operator_motion_zero_retry", pending_release_on_zero_)) {
      return reject("zero_publish_failed");
    }
    return accept("zero_confirmed", !snapshot_.has_active_authority, true);
  }
  if (!snapshot_.has_active_authority) return {true, "idle", false, false};
  if (!hasLiveAuthority(mono_s)) {
    if (releaseUnusedAuthority()) return accept("authority_lease_expired_no_motion", true, false);
    if (!publishZeroOrLatch("operator_motion_lease_expired", true)) {
      return reject("zero_publish_failed");
    }
    return accept("authority_lease_expired", true, true);
  }
  return {true, "authority_live", false, false};
}

OperatorMotionSnapshot OperatorMotionAuthority::snapshot() const { return snapshot_; }

void OperatorMotionAuthority::releaseAfterStop() { clearAuthority(); }

OperatorMotionReceipt OperatorMotionAuthority::accept(std::string reason, bool authority_changed,
                                                      bool sample_changed) {
  ++snapshot_.accepted;
  snapshot_.last_reason = reason;
  return {true, std::move(reason), authority_changed, sample_changed};
}

OperatorMotionReceipt OperatorMotionAuthority::reject(std::string reason) {
  ++snapshot_.rejected;
  snapshot_.last_reason = reason;
  return {false, std::move(reason), false, false};
}

bool OperatorMotionAuthority::hasLiveAuthority(double mono_s) const {
  return snapshot_.has_active_authority && mono_s <= snapshot_.lease_until_monotonic_s;
}

bool OperatorMotionAuthority::releaseUnusedAuthority() {
  if (snapshot_.has_active_sample || snapshot_.holding) return false;
  clearAuthority();
  return true;
}

void OperatorMotionAuthority::expireLease() {
  if (!releaseUnusedAuthority()) {
    (void)publishZeroOrLatch("operator_motion_lease_expired", true);
  }
}

bool OperatorMotionAuthority::publishZeroOrLatch(const char *reason, bool release_after_zero) {
  clearSample();
  snapshot_.holding = true;
  if (!(publish_zero_ ? publish_zero_(reason) : true)) {
    snapshot_.zero_unconfirmed = true;
    pending_release_on_zero_ = pending_release_on_zero_ || release_after_zero;
    return false;
  }
  snapshot_.zero_unconfirmed = false;
  pending_release_on_zero_ = false;
  if (release_after_zero) clearAuthority();
  return true;
}

void OperatorMotionAuthority::clearAuthority() {
  snapshot_.has_active_authority = false;
  snapshot_.active_source_id.clear();
  snapshot_.active_epoch = 0;
  snapshot_.lease_until_monotonic_s = 0.0;
  active_lease_ttl_s_ = 0.0;
  clearSample();
  snapshot_.last_sequence = 0;
  snapshot_.last_sample_sequence = 0;
  pending_release_on_zero_ = false;
}

void OperatorMotionAuthority::clearSample() {
  snapshot_.has_active_sample = false;
  snapshot_.holding = false;
  snapshot_.zero_unconfirmed = false;
  snapshot_.active_sample_manual_mode = false;
  snapshot_.active_sample = {};
}

OperatorMotionReceipt
OperatorMotionAuthority::validateActiveControlSequence(const OperatorMotionRelease &ctrl) {
  if (ctrl.source_id.size() > options_.max_source_id_bytes) return reject("source_id_too_long");
  if (ctrl.sequence == 0) return reject("sequence_zero");
  if (!snapshot_.has_active_authority) return reject("no_active_authority");
  if (snapshot_.zero_unconfirmed) return reject("zero_unconfirmed");
  if (ctrl.source_id != snapshot_.active_source_id) return reject("not_active_source");
  if (ctrl.epoch != snapshot_.active_epoch) return reject("not_active_epoch");
  if (ctrl.sequence <= snapshot_.last_sequence) return reject("non_monotonic_sequence");
  return {true, "control_sequence_valid", false, false};
}

OperatorMotionReceipt OperatorMotionAuthority::applyControl(
    const OperatorMotionRelease &ctrl, bool release_authority, const char *zero_reason,
    const char *idle_reason, const char *ok_reason) {
  const auto validation = validateActiveControlSequence(ctrl);
  if (!validation.accepted) return validation;
  snapshot_.last_sequence = ctrl.sequence;
  if (releaseUnusedAuthority()) return accept(idle_reason, true, false);
  if (!publishZeroOrLatch(zero_reason, release_authority)) return reject("zero_publish_failed");
  return accept(ok_reason, release_authority, true);
}

std::uint64_t updateOperatorMotionOutputEvidence(
    const OperatorMotionReceipt &completion, const OperatorMotionSnapshot &snapshot,
    std::uint64_t zero_seq, const nav_kernel::Twist &cmd, std::uint64_t &admitted_seq,
    std::uint64_t &final_output_seq) noexcept {
  const bool final_is_zero = cmd.vx == 0.0 && cmd.vy == 0.0 && cmd.wz == 0.0;
  if (!completion.accepted || zero_seq == 0U || !final_is_zero) return 0U;
  if (snapshot.has_active_authority) {
    final_output_seq = zero_seq;
  } else {
    admitted_seq = 0U;
    final_output_seq = 0U;
  }
  return zero_seq;
}

}  // namespace lingtu::nav::endpoint
