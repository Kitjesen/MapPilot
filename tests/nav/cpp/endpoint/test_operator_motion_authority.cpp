#include <cstdio>
#include <stdexcept>
#include <string>

#include "control/authority.hpp"
#include "control/operator.hpp"

namespace {
using lingtu::nav::endpoint::ControlAuthority;
using lingtu::nav::endpoint::OperatorMotionAuthority;
using lingtu::nav::endpoint::OperatorMotionClaim;
using lingtu::nav::endpoint::OperatorMotionReceipt;
using lingtu::nav::endpoint::OperatorMotionSample;

void require(bool ok, const char *message) {
  if (!ok) {
    throw std::runtime_error(message);
  }
}

OperatorMotionClaim claim(std::string source_id, std::uint64_t epoch, std::uint64_t sequence = 1) {
  return {std::move(source_id), epoch, sequence, 10.0, 1.0};
}

OperatorMotionSample sample(std::string source_id, std::uint64_t epoch, std::uint64_t sequence) {
  OperatorMotionSample out;
  out.source_id = std::move(source_id);
  out.epoch = epoch;
  out.sequence = sequence;
  out.source_stamp_wall_s = 10.01;
  out.deadline_wall_s = 10.20;
  out.deadman = true;
  out.command = {0.2, 0.0, 0.1};
  return out;
}

OperatorMotionSample freshSample(std::string source_id, std::uint64_t epoch, std::uint64_t sequence,
                                 double receive_wall_s) {
  auto out = sample(std::move(source_id), epoch, sequence);
  out.source_stamp_wall_s = receive_wall_s;
  out.deadline_wall_s = receive_wall_s + 0.20;
  return out;
}

OperatorMotionReceipt submitSample(OperatorMotionAuthority &authority,
                                   const OperatorMotionSample &input, double receive_s) {
  return authority.submit(input, receive_s, receive_s);
}

void testOnlyActiveSourceAndEpochMaySubmitSamples() {
  OperatorMotionAuthority authority;

  const auto claimed = authority.claim(claim("board", 7));
  require(claimed.accepted, "initial claim must be accepted");

  const auto wrong_source = submitSample(authority, sample("websocket", 7, 2), 10.02);
  require(!wrong_source.accepted, "different source must not submit");
  require(wrong_source.reason == "not_active_source", "different source reason mismatch");

  const auto wrong_epoch = submitSample(authority, sample("board", 6, 2), 10.02);
  require(!wrong_epoch.accepted, "stale epoch must not submit");
  require(wrong_epoch.reason == "not_active_epoch", "stale epoch reason mismatch");

  const auto accepted = submitSample(authority, sample("board", 7, 2), 10.02);
  require(accepted.accepted, "active source+epoch sample must be accepted");

  const auto snapshot = authority.snapshot();
  require(snapshot.active_source_id == "board", "snapshot active source mismatch");
  require(snapshot.active_epoch == 7, "snapshot epoch mismatch");
  require(snapshot.last_sequence == 2, "snapshot sequence mismatch");
  require(snapshot.last_sample_sequence == 2, "snapshot sample sequence mismatch");
  require(snapshot.has_active_sample, "snapshot must expose active sample");

  auto manual = sample("board", 7, 3);
  manual.manual_mode = true;
  require(submitSample(authority, manual, 10.03).accepted,
          "manual sample from the active source must be accepted");
  require(authority.snapshot().active_sample_manual_mode,
          "accepted operator sample must retain its manual-mode intent");
}

void testSamplesMustBeSequenceMonotonic() {
  OperatorMotionAuthority authority;
  require(authority.claim(claim("board", 1)).accepted, "claim failed");

  require(submitSample(authority, sample("board", 1, 2), 10.02).accepted,
          "first sample must be accepted");
  const auto replay = submitSample(authority, sample("board", 1, 2), 10.03);
  require(!replay.accepted, "same sequence must reject");
  require(replay.reason == "non_monotonic_sequence", "same sequence reason mismatch");
  const auto stale = submitSample(authority, sample("board", 1, 1), 10.03);
  require(!stale.accepted, "lower sequence must reject");
  require(stale.reason == "non_monotonic_sequence", "lower sequence reason mismatch");

  require(submitSample(authority, sample("board", 1, 3), 10.04).accepted,
          "next sequence must be accepted");
  require(authority.snapshot().last_sequence == 3, "latest sequence mismatch");
}

void testSamplesMustBeFreshAndInDeadline() {
  OperatorMotionAuthority authority;
  require(authority.claim(claim("board", 1)).accepted, "claim failed");

  auto stale = sample("board", 1, 2);
  stale.source_stamp_wall_s = 9.0;
  const auto stale_result = submitSample(authority, stale, 10.0);
  require(!stale_result.accepted, "stale sample must reject");
  require(stale_result.reason == "sample_stamp_stale", "stale reason mismatch");

  auto future = sample("board", 1, 2);
  future.source_stamp_wall_s = 10.20;
  const auto future_result = submitSample(authority, future, 10.0);
  require(!future_result.accepted, "future sample must reject");
  require(future_result.reason == "sample_stamp_future", "future reason mismatch");

  auto expired = sample("board", 1, 2);
  expired.source_stamp_wall_s = 10.0;
  expired.deadline_wall_s = 9.99;
  const auto expired_result = submitSample(authority, expired, 10.0);
  require(!expired_result.accepted, "deadline-expired sample must reject");
  require(expired_result.reason == "sample_deadline_expired", "deadline reason mismatch");

  require(!authority.snapshot().has_active_sample, "rejected samples must not update output");
}

void testDeadmanFalseIsExplicitHold() {
  int zero_calls = 0;
  bool zero_ok = false;
  OperatorMotionAuthority authority({}, [&](const char *) {
    ++zero_calls;
    return zero_ok;
  });
  require(authority.claim(claim("board", 1)).accepted, "claim failed");
  require(submitSample(authority, sample("board", 1, 2), 10.02).accepted, "moving sample failed");

  auto hold = sample("board", 1, 3);
  hold.deadman = false;
  const auto failed_hold = submitSample(authority, hold, 10.03);
  require(!failed_hold.accepted && failed_hold.reason == "zero_publish_failed" && zero_calls == 1,
          "deadman release with failed zero must reject fail-closed");
  require(authority.snapshot().zero_unconfirmed && authority.snapshot().holding &&
              !authority.snapshot().has_active_sample,
          "failed deadman zero must latch zero_unconfirmed and holding");
  require(!submitSample(authority, sample("board", 1, 4), 10.04).accepted,
          "unconfirmed zero must reject new samples");

  zero_ok = true;
  const auto confirmed = authority.tick(10.05);
  require(confirmed.accepted && confirmed.reason == "zero_confirmed" && zero_calls == 2,
          "tick retry must confirm pending zero");
  require(authority.snapshot().has_active_authority && !authority.snapshot().zero_unconfirmed &&
              authority.snapshot().holding,
          "confirmed hold must retain authority and holding state");
  auto resumed = sample("board", 1, 4);
  resumed.source_stamp_wall_s = 10.06;
  resumed.deadline_wall_s = 10.30;
  require(authority.submit(resumed, 10.06, 10.06).accepted,
          "same source epoch must resume after hold zero confirmation");
  require(authority.snapshot().has_active_sample, "resumed sample must become active");

  auto sync_hold = sample("board", 1, 5);
  sync_hold.deadman = false;
  const auto synced = submitSample(authority, sync_hold, 10.07);
  require(synced.accepted && synced.reason == "deadman_released_hold" && zero_calls == 3,
          "synchronous deadman hold must publish zero immediately");
  require(authority.snapshot().has_active_authority && authority.snapshot().holding &&
              !authority.snapshot().has_active_sample && !authority.snapshot().zero_unconfirmed,
          "synchronous deadman hold must clear sample cleanly");
}

void testReleaseRequiresZeroBarrierBeforeSourceSwitch() {
  int zero_calls = 0;
  bool zero_ok = false;
  OperatorMotionAuthority authority({}, [&](const char *) {
    ++zero_calls;
    return zero_ok;
  });
  require(authority.claim(claim("board", 1)).accepted, "claim failed");
  require(submitSample(authority, sample("board", 1, 2), 10.02).accepted, "moving sample failed");
  require(!authority.claim(claim("websocket", 1)).accepted,
          "second source must not steal authority while lease is live");

  const auto wrong_release = authority.release({"websocket", 1, 2});
  require(!wrong_release.accepted, "wrong source release must reject");
  require(wrong_release.reason == "not_active_source", "wrong release reason mismatch");

  const auto release_fail = authority.release({"board", 1, 3});
  require(!release_fail.accepted && release_fail.reason == "zero_publish_failed" && zero_calls == 1,
          "release must fail closed when zero publication fails");
  require(authority.snapshot().has_active_authority && authority.snapshot().zero_unconfirmed,
          "failed release zero must keep authority and latch zero_unconfirmed");
  require(!authority.claim(claim("websocket", 1)).accepted,
          "source switch while zero_unconfirmed must reject");

  zero_ok = true;
  require(authority.tick(10.05).accepted && zero_calls == 2,
          "tick retry must complete deferred release zero");
  require(!authority.snapshot().has_active_authority && !authority.snapshot().zero_unconfirmed,
          "zero confirmation must clear authority");
  require(authority.claim(claim("websocket", 1)).accepted,
          "released authority must allow source switch");
  require(submitSample(authority, sample("websocket", 1, 2), 10.06).accepted,
          "new source sample failed");
  require(authority.snapshot().active_source_id == "websocket", "source switch mismatch");

  const auto sync_release = authority.release({"websocket", 1, 3});
  require(sync_release.accepted && sync_release.reason == "release_zero_published" && zero_calls == 3,
          "synchronous release must publish zero and release authority immediately");
  require(!authority.snapshot().has_active_authority, "synchronous release must clear authority");
}

void testTickExpiresSilentAuthorityIntoZeroBarrier() {
  int zero_calls = 0;
  OperatorMotionAuthority authority({}, [&](const char *) {
    ++zero_calls;
    return true;
  });
  require(authority.claim(claim("board", 1)).accepted, "claim failed");
  require(submitSample(authority, sample("board", 1, 2), 10.02).accepted, "moving sample failed");
  require(authority.tick(10.50).accepted && zero_calls == 0, "live authority tick failed");

  const auto expired = authority.tick(11.61);
  require(expired.accepted && expired.reason == "authority_lease_expired" && zero_calls == 1,
          "expired authority must publish zero synchronously");
  require(!authority.snapshot().has_active_authority && !authority.snapshot().zero_unconfirmed,
          "expired authority must clear after confirmed zero");
  require(authority.claim(claim("websocket", 1)).accepted,
          "source switch after expiry zero failed");
}

void testClaimChangesCannotBypassZeroBarrier() {
  int zero_calls = 0;
  OperatorMotionAuthority authority({}, [&](const char *) {
    ++zero_calls;
    return true;
  });
  require(authority.claim(claim("board", 1)).accepted, "claim failed");
  require(submitSample(authority, sample("board", 1, 2), 10.02).accepted, "sample failed");

  const auto contender = authority.claim(claim("websocket", 1));
  require(!contender.accepted, "different live source must reject");
  require(contender.reason == "authority_busy", "different source reason mismatch");
  require(zero_calls == 0 && authority.snapshot().has_active_sample,
          "different live source must not clear active sample or zero");

  const auto stale_same_source = authority.claim(claim("board", 0));
  require(!stale_same_source.accepted && stale_same_source.reason == "epoch_zero",
          "invalid same-source epoch must reject");

  const auto same_source_new_epoch = authority.claim(claim("board", 2));
  require(same_source_new_epoch.accepted && same_source_new_epoch.authority_changed && zero_calls == 1,
          "epoch switch must publish zero and claim epoch 2 synchronously");
  const auto lower_same_source = authority.claim(claim("board", 1));
  require(!lower_same_source.accepted, "same-source lower epoch must reject");
  require(lower_same_source.reason == "stale_epoch", "lower epoch reason mismatch");
  require(!authority.snapshot().zero_unconfirmed,
          "same-source lower epoch must not force unconfirmed zero");
}

void testExpiredLeaseClaimPublishesZeroSynchronously() {
  int zero_calls = 0;
  OperatorMotionAuthority authority({}, [&](const char *) {
    ++zero_calls;
    return true;
  });
  require(authority.claim(claim("board", 1)).accepted, "claim failed");
  require(submitSample(authority, sample("board", 1, 2), 10.0).accepted, "moving sample failed");

  auto late = claim("websocket", 1);
  late.now_monotonic_s = 11.01;
  const auto result = authority.claim(late);
  require(!result.accepted, "claim after expired lease must reject the first attempt");
  require(result.reason == "authority_lease_expired" && zero_calls == 1,
          "expired claim must publish zero synchronously");
  require(!authority.snapshot().has_active_authority && !authority.snapshot().zero_unconfirmed,
          "expired claim zero must release authority");
  require(authority.claim(late).accepted, "fresh claim after expiry zero must succeed");
}

void testLeaseTtlIsBoundedAndLiveEpochCannotRegress() {
  OperatorMotionAuthority authority;
  auto too_long = claim("board", 1);
  too_long.lease_ttl_s = 5.0;
  const auto rejected_ttl = authority.claim(too_long);
  require(!rejected_ttl.accepted, "overlong lease must reject");
  require(rejected_ttl.reason == "lease_ttl_too_long", "overlong lease reason mismatch");

  require(authority.claim(claim("board", 2)).accepted, "claim failed");
  const auto replay = authority.claim(claim("board", 1, 2));
  require(!replay.accepted, "live source epoch must not regress");
  require(replay.reason == "stale_epoch", "live epoch regression reason mismatch");
  require(authority.release({"board", 2, 2}).accepted, "release failed");
  require(!authority.snapshot().zero_unconfirmed && !authority.snapshot().has_active_authority,
          "unused release must clear authority cleanly");
}

void testSourceIdLengthIsBounded() {
  OperatorMotionAuthority authority;
  const auto overlong = authority.claim(claim(std::string(129, 'x'), 1));
  require(!overlong.accepted, "overlong source ID must reject");
  require(overlong.reason == "source_id_too_long", "overlong source ID reason mismatch");

  const auto maximum_length = authority.claim(claim(std::string(128, 'x'), 1));
  require(maximum_length.accepted, "source ID at the maximum length must be accepted");

  const auto overlong_sample = submitSample(authority, sample(std::string(129, 'x'), 1, 2), 10.02);
  require(!overlong_sample.accepted, "overlong sample source ID must reject");
  require(overlong_sample.reason == "source_id_too_long",
          "overlong sample source ID reason mismatch");

  const auto overlong_release = authority.release({std::string(129, 'x'), 1, 2});
  require(!overlong_release.accepted, "overlong control source ID must reject");
  require(overlong_release.reason == "source_id_too_long",
          "overlong control source ID reason mismatch");
  const auto overlong_hold = authority.hold({std::string(129, 'x'), 1, 2});
  require(!overlong_hold.accepted, "overlong hold source ID must reject");
  require(overlong_hold.reason == "source_id_too_long", "overlong hold source ID reason mismatch");

  const auto maximum_sample = submitSample(authority, sample(std::string(128, 'x'), 1, 2), 10.02);
  require(maximum_sample.accepted, "maximum-length sample source ID must be accepted");
  require(authority.release({std::string(128, 'x'), 1, 3}).accepted,
          "maximum-length control source ID must be accepted");
}

void testWallClockStepsDoNotChangeLeaseLiveness() {
  int zero_calls = 0;
  OperatorMotionAuthority authority({}, [&](const char *) {
    ++zero_calls;
    return true;
  });
  require(authority.claim(claim("board", 1)).accepted, "claim failed");

  auto forward_wall = sample("board", 1, 2);
  forward_wall.source_stamp_wall_s = 1000.0;
  forward_wall.deadline_wall_s = 1000.2;
  require(authority.submit(forward_wall, 10.02, 1000.01).accepted,
          "valid wall-adjusted sample after wall step must be accepted");
  require(authority.tick(10.50).accepted && zero_calls == 0, "wall step must not expire live lease");

  auto backward_wall = sample("board", 1, 3);
  backward_wall.source_stamp_wall_s = 5.0;
  backward_wall.deadline_wall_s = 5.2;
  require(authority.submit(backward_wall, 10.60, 5.01).accepted,
          "valid wall-adjusted sample after backward wall step must be accepted");

  const auto expired = authority.tick(11.61);
  require(expired.accepted && expired.reason == "authority_lease_expired" && zero_calls == 1,
          "steady timeout must zero synchronously regardless of wall time");
}

void testFreshSamplesRefreshLeasePastInitialClaimDeadline() {
  int zero_calls = 0;
  OperatorMotionAuthority authority({}, [&](const char *) {
    ++zero_calls;
    return true;
  });
  require(authority.claim(claim("board", 1)).accepted, "claim failed");
  require(authority.snapshot().lease_until_monotonic_s == 11.0, "initial lease mismatch");

  require(authority.submit(freshSample("board", 1, 2, 100.0), 10.80, 100.0).accepted,
          "fresh sample before initial deadline failed");
  require(authority.snapshot().lease_until_monotonic_s == 11.80, "first sample must refresh lease");
  require(authority.submit(freshSample("board", 1, 3, 101.0), 11.60, 101.0).accepted,
          "fresh sample after initial deadline must still be accepted");
  require(authority.snapshot().lease_until_monotonic_s == 12.60,
          "second sample must refresh lease");

  require(authority.tick(12.50).accepted && zero_calls == 0, "lease should still be live");
  const auto expired = authority.tick(12.61);
  require(expired.accepted && expired.reason == "authority_lease_expired" && zero_calls == 1,
          "expired refreshed lease must zero synchronously");
}

void testDeadmanFalseRefreshesLeaseBeforeHolding() {
  int zero_calls = 0;
  OperatorMotionAuthority authority({}, [&](const char *) {
    ++zero_calls;
    return true;
  });
  require(authority.claim(claim("board", 1)).accepted, "claim failed");
  require(authority.submit(freshSample("board", 1, 2, 100.0), 10.70, 100.0).accepted,
          "moving sample failed");
  auto hold = freshSample("board", 1, 3, 100.0);
  hold.deadman = false;
  require(authority.submit(hold, 10.80, 100.0).accepted && zero_calls == 1,
          "fresh hold sample failed");
  require(authority.snapshot().lease_until_monotonic_s == 11.80,
          "hold sample must refresh lease before zeroing");
  require(authority.tick(11.70).accepted, "held authority should still be live");
  const auto resumed = authority.submit(freshSample("board", 1, 4, 101.0), 11.75, 101.0);
  require(resumed.accepted, "held authority must resume with fresh sample");
}

void testControlAndSamplesShareOneMonotonicSequence() {
  OperatorMotionAuthority authority;
  const auto zero_release_without_authority = authority.release({"board", 1, 0});
  require(!zero_release_without_authority.accepted,
          "zero-sequence release must reject before authority lookup");
  require(zero_release_without_authority.reason == "sequence_zero", "zero release reason mismatch");
  const auto zero_sequence = authority.claim(claim("board", 1, 0));
  require(!zero_sequence.accepted, "zero-sequence claim must reject");
  require(zero_sequence.reason == "sequence_zero", "zero claim reason mismatch");

  require(authority.claim(claim("board", 1, 1)).accepted, "initial claim failed");
  const auto repeated_claim = authority.claim(claim("board", 1, 1));
  require(!repeated_claim.accepted, "replayed claim sequence must reject");
  require(repeated_claim.reason == "non_monotonic_sequence", "replayed claim reason mismatch");
  require(authority.claim(claim("board", 1, 2)).accepted,
          "same-epoch lease refresh with a new sequence failed");
  require(!submitSample(authority, sample("board", 1, 2), 10.02).accepted,
          "sample must not reuse a control sequence");
  require(submitSample(authority, sample("board", 1, 3), 10.02).accepted,
          "sample after control high-water failed");

  const auto zero_hold = authority.hold({"board", 1, 0});
  require(!zero_hold.accepted, "zero-sequence hold must reject");
  require(zero_hold.reason == "sequence_zero", "zero hold reason mismatch");
  const auto replayed_release = authority.release({"board", 1, 3});
  require(!replayed_release.accepted, "release must not reuse a sample sequence");
  require(replayed_release.reason == "non_monotonic_sequence", "replayed release reason mismatch");
}

void testPendingBarrierDispositionCannotBeOverwritten() {
  bool zero_ok = false;
  OperatorMotionAuthority authority({}, [&](const char *) { return zero_ok; });
  require(authority.claim(claim("board", 1, 1)).accepted, "claim failed");
  require(submitSample(authority, sample("board", 1, 2), 10.02).accepted, "moving sample failed");
  const auto failed_hold = authority.hold({"board", 1, 3});
  require(!failed_hold.accepted && failed_hold.reason == "zero_publish_failed", "hold failed");
  const auto release_while_unconfirmed = authority.release({"board", 1, 4});
  require(!release_while_unconfirmed.accepted &&
              release_while_unconfirmed.reason == "zero_unconfirmed",
          "release must not overwrite unconfirmed hold zero");
  zero_ok = true;
  require(authority.tick(10.03).accepted, "hold zero retry failed");
  require(authority.snapshot().has_active_authority,
          "completed hold must retain authority despite rejected release");

  zero_ok = false;
  const auto failed_release = authority.release({"board", 1, 4});
  require(!failed_release.accepted && failed_release.reason == "zero_publish_failed",
          "release failed");
  const auto hold_while_unconfirmed = authority.hold({"board", 1, 5});
  require(!hold_while_unconfirmed.accepted && hold_while_unconfirmed.reason == "zero_unconfirmed",
          "hold must not overwrite unconfirmed release zero");
  zero_ok = true;
  require(authority.tick(10.04).accepted, "release zero retry failed");
  require(!authority.snapshot().has_active_authority,
          "completed release must clear authority despite rejected hold");
}

void testInnerTeleopRequestIsClearedBeforeOuterZeroCompletes() {
  ControlAuthority inner;
  bool inner_cleared_in_zero_cb = false;
  OperatorMotionAuthority outer({}, [&](const char *) {
    inner.holdOperator();
    inner_cleared_in_zero_cb = !inner.teleopRequest().has_value() && !inner.pathActive();
    return true;
  });
  require(outer.claim(claim("board", 1, 1)).accepted, "outer claim failed");
  require(submitSample(outer, sample("board", 1, 2), 10.02).accepted, "outer sample failed");
  require(inner.acceptTeleop({0.3, 0.0, 0.1}), "inner teleop admission failed");
  require(inner.teleopRequest().has_value(), "inner teleop request missing");

  require(outer.hold({"board", 1, 3}).accepted && inner_cleared_in_zero_cb,
          "inner request must be cleared when synchronous hold zeroes");
  require(!inner.teleopRequest().has_value(),
          "old teleop request must not revive after zero completion");
}

void testUnusedClaimsCloseWithoutMotionZero() {
  for (const auto &action : {std::string("hold"), std::string("release"), std::string("expiry")}) {
    int zero_calls = 0;
    OperatorMotionAuthority authority({}, [&](const char *) {
      ++zero_calls;
      return true;
    });
    require(authority.claim(claim("websocket", 1)).accepted, "claim failed");
    const auto result = action == "hold" ? authority.hold({"websocket", 1, 2})
                        : action == "release" ? authority.release({"websocket", 1, 2})
                                              : authority.tick(11.1);
    require(result.accepted && result.authority_changed && zero_calls == 0,
            "unused permission must close without motion zero");
    require(!result.sample_changed, "closing unused permission must not change a motion sample");
    const auto closed = authority.snapshot();
    require(!closed.has_active_authority && !closed.zero_unconfirmed,
            "an input source that never moved must not stop the current autonomous command");
    require(result.reason == (action == "hold" ? "hold_no_motion"
                              : action == "release" ? "release_no_motion"
                                                    : "authority_lease_expired_no_motion"),
            "permission-only closure must not claim that a zero was published");
    require(authority.claim(claim("board", 1)).accepted,
            "another source must be able to claim after unused permission closes");
  }

  int zero_calls = 0;
  OperatorMotionAuthority authority({}, [&](const char *) {
    ++zero_calls;
    return true;
  });
  require(authority.claim(claim("websocket", 1)).accepted, "claim failed");
  require(authority.claim(claim("websocket", 2)).accepted,
          "an unused permission may change its epoch without inserting motion zero");
  require(zero_calls == 0, "unused epoch transition must not request zero");
  auto late = claim("board", 1);
  late.now_monotonic_s = 11.1;
  require(!authority.claim(late).accepted, "expired claim must still reject the first renewal attempt");
  require(!authority.snapshot().has_active_authority && !authority.snapshot().zero_unconfirmed &&
              zero_calls == 0,
          "expiry discovered by a new claim must release only the unused permission");
  require(authority.claim(late).accepted, "a fresh retry must claim the now-unowned permission");
}

void testPassiveTicksDoNotOverwriteAdmissionObservability() {
  OperatorMotionAuthority authority;
  const auto idle_before = authority.snapshot();
  require(authority.tick(1.0).accepted, "idle tick failed");
  const auto idle_after = authority.snapshot();
  require(idle_after.accepted == idle_before.accepted,
          "idle ticks must not increment accepted commands");
  require(idle_after.last_reason == idle_before.last_reason,
          "idle ticks must not overwrite the last command reason");

  require(authority.claim(claim("board", 1, 1)).accepted, "claim failed");
  const auto claimed = authority.snapshot();
  require(claimed.last_reason == "claimed", "claim reason missing");
  require(authority.tick(10.5).accepted, "live tick failed");
  const auto live = authority.snapshot();
  require(live.accepted == claimed.accepted, "live ticks must not increment accepted commands");
  require(live.last_reason == "claimed", "live ticks must preserve the last admission reason");
}

}  // namespace

int main() {
  try {
    testOnlyActiveSourceAndEpochMaySubmitSamples();
    testSamplesMustBeSequenceMonotonic();
    testSamplesMustBeFreshAndInDeadline();
    testDeadmanFalseIsExplicitHold();
    testReleaseRequiresZeroBarrierBeforeSourceSwitch();
    testTickExpiresSilentAuthorityIntoZeroBarrier();
    testClaimChangesCannotBypassZeroBarrier();
    testExpiredLeaseClaimPublishesZeroSynchronously();
    testLeaseTtlIsBoundedAndLiveEpochCannotRegress();
    testSourceIdLengthIsBounded();
    testWallClockStepsDoNotChangeLeaseLiveness();
    testFreshSamplesRefreshLeasePastInitialClaimDeadline();
    testDeadmanFalseRefreshesLeaseBeforeHolding();
    testControlAndSamplesShareOneMonotonicSequence();
    testPendingBarrierDispositionCannotBeOverwritten();
    testInnerTeleopRequestIsClearedBeforeOuterZeroCompletes();
    testUnusedClaimsCloseWithoutMotionZero();
    testPassiveTicksDoNotOverwriteAdmissionObservability();
  } catch (const std::exception &exc) {
    std::fprintf(stderr, "test_operator_motion_authority: FAIL: %s\n", exc.what());
    return 1;
  }
  return 0;
}
