#pragma once

#include <lingtu/settings.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

#include "nav_kernel/types.hpp"

namespace lingtu::nav::endpoint {

struct OperatorMotionAuthorityOptions {
  double max_sample_age_s{::lingtu::settings::teleop::native_nav::teleop::cmd_max_age_s};
  double future_tolerance_s{::lingtu::settings::control::native_nav::input_future_tolerance_s};
  double max_lease_ttl_s{2.0};
  std::size_t max_source_id_bytes{128};
};

struct OperatorMotionClaim {
  std::string source_id;
  std::uint64_t epoch{0};
  std::uint64_t sequence{0};
  double now_monotonic_s{0.0};
  double lease_ttl_s{0.0};
};

struct OperatorMotionSample {
  std::string source_id;
  std::uint64_t epoch{0};
  std::uint64_t sequence{0};
  double source_stamp_wall_s{0.0};
  double deadline_wall_s{0.0};
  bool deadman{false};
  bool manual_mode{false};
  nav_kernel::Twist command{};
};

struct OperatorMotionRelease {
  std::string source_id;
  std::uint64_t epoch{0};
  std::uint64_t sequence{0};
};

struct OperatorMotionReceipt {
  bool accepted{false};
  std::string reason{"none"};
  bool authority_changed{false};
  bool sample_changed{false};
};

struct OperatorMotionSnapshot {
  bool has_active_authority{false};
  std::string active_source_id;
  std::uint64_t active_epoch{0};
  double lease_until_monotonic_s{0.0};
  bool has_active_sample{false};
  bool holding{false};
  bool zero_unconfirmed{false};
  std::uint64_t last_sequence{0};
  std::uint64_t last_sample_sequence{0};
  bool active_sample_manual_mode{false};
  nav_kernel::Twist active_sample{};
  std::uint64_t accepted{0};
  std::uint64_t rejected{0};
  std::string last_reason{"none"};
};

using OperatorZeroPublisher = std::function<bool(const char *reason)>;

// Owns the lease and synchronous zeroing protocol for external operator sources.
class OperatorMotionAuthority {
 public:
  explicit OperatorMotionAuthority(OperatorMotionAuthorityOptions options = {},
                                   OperatorZeroPublisher publish_zero = {});

  void setZeroPublisher(OperatorZeroPublisher publish_zero);

  OperatorMotionReceipt claim(const OperatorMotionClaim &claim);
  OperatorMotionReceipt submit(const OperatorMotionSample &sample, double receive_monotonic_s,
                               double receive_wall_s);
  OperatorMotionReceipt release(const OperatorMotionRelease &release);
  OperatorMotionReceipt hold(const OperatorMotionRelease &hold);
  OperatorMotionReceipt tick(double now_monotonic_s);
  // Explicit autonomous resume calls this only after its confirmed zero.
  void releaseAfterStop();

  OperatorMotionSnapshot snapshot() const;

 private:
  OperatorMotionReceipt accept(std::string reason, bool authority_changed, bool sample_changed);
  OperatorMotionReceipt reject(std::string reason);
  bool hasLiveAuthority(double now_monotonic_s) const;
  bool releaseUnusedAuthority();
  void expireLease();
  bool publishZeroOrLatch(const char *reason, bool release_after_zero);
  void clearAuthority();
  void clearSample();
  OperatorMotionReceipt validateActiveControlSequence(const OperatorMotionRelease &control);
  OperatorMotionReceipt applyControl(const OperatorMotionRelease &control, bool release_authority,
                                     const char *zero_reason, const char *idle_reason,
                                     const char *ok_reason);

  OperatorMotionAuthorityOptions options_;
  OperatorZeroPublisher publish_zero_;
  OperatorMotionSnapshot snapshot_;
  double active_lease_ttl_s_{0.0};
  bool pending_release_on_zero_{false};
};

[[nodiscard]] std::uint64_t updateOperatorMotionOutputEvidence(
    const OperatorMotionReceipt &completion, const OperatorMotionSnapshot &snapshot,
    std::uint64_t zero_output_sequence, const nav_kernel::Twist &final_command,
    std::uint64_t &admitted_sequence, std::uint64_t &final_output_sequence) noexcept;

}  // namespace lingtu::nav::endpoint
