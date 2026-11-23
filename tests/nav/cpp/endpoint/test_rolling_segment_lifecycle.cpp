#include <cstdint>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <variant>
#include <vector>

#include "app/rolling/lifecycle.hpp"

namespace {

using lingtu::nav::endpoint::ExplorationSegmentCommandKind;
using lingtu::nav::endpoint::ExplorationSegmentState;
using lingtu::nav::endpoint::RollingSegmentAckEffect;
using lingtu::nav::endpoint::RollingSegmentActivateAuthorityEffect;
using lingtu::nav::endpoint::RollingSegmentClearMotionEffect;
using lingtu::nav::endpoint::RollingSegmentCommand;
using lingtu::nav::endpoint::RollingSegmentCommandEvent;
using lingtu::nav::endpoint::RollingSegmentExecutionGrid;
using lingtu::nav::endpoint::RollingSegmentGenericPreempt;
using lingtu::nav::endpoint::RollingSegmentIngressRejected;
using lingtu::nav::endpoint::RollingSegmentInstallPathEffect;
using lingtu::nav::endpoint::RollingSegmentLifecycle;
using lingtu::nav::endpoint::RollingSegmentMotionOutcome;
using lingtu::nav::endpoint::RollingSegmentMotionOutcomeKind;
using lingtu::nav::endpoint::RollingSegmentObserveExecutionGrid;
using lingtu::nav::endpoint::RollingSegmentObserveInvalidInput;
using lingtu::nav::endpoint::RollingSegmentPublishPathEffect;
using lingtu::nav::endpoint::RollingSegmentRevalidate;
using lingtu::nav::endpoint::RollingSegmentRuntimeContext;
using lingtu::nav::endpoint::RollingSegmentShutdown;
using lingtu::nav::endpoint::RollingSegmentStatusEffect;
using lingtu::nav::endpoint::RollingSegmentStopAuthorityEffect;

void require(bool condition, const char *message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

RollingSegmentExecutionGrid freeGrid(std::uint64_t generation = 3U, double stamp_s = 10.0) {
  RollingSegmentExecutionGrid grid;
  grid.stamp_s = stamp_s;
  grid.frame_id = "map";
  grid.width = 10U;
  grid.height = 3U;
  grid.resolution = 1.0;
  grid.origin_qw = 1.0;
  grid.occupancy.assign(30U, 0U);
  grid.terrain_cost.assign(30U, 0U);
  grid.session_id = "rolling-session";
  grid.reset_epoch = 7U;
  grid.generation = generation;
  grid.live = true;
  grid.terrain_risk_stamp_s = stamp_s;
  grid.terrain_risk_ready = true;
  grid.payload_complete = true;
  return grid;
}

RollingSegmentRuntimeContext readyContext(double now_s = 10.0) {
  RollingSegmentRuntimeContext context;
  context.now_s = now_s;
  context.input_ready = true;
  context.autonomy_mode = true;
  context.motion_allowed = true;
  context.robot_pose = {0.5, 1.5, 0.0};
  context.map_z = 0.25;
  return context;
}

RollingSegmentCommand executeCommand(double stamp_s = 10.0) {
  RollingSegmentCommand command;
  command.stamp_s = stamp_s;
  command.frame_id = "map";
  command.request_id = "segment-1";
  command.kind = static_cast<std::int32_t>(ExplorationSegmentCommandKind::kExecute);
  command.session_id = "rolling-session";
  command.reset_epoch = 7U;
  command.minimum_generation = 2U;
  command.target.x = 8.5;
  command.target.y = 1.5;
  command.target.qw = 1.0;
  return command;
}

RollingSegmentStatusEffect
confirmSafeStop(const lingtu::nav::endpoint::RollingSegmentStepResult &result,
                std::size_t expected_prefix_count = 0U) {
  std::optional<std::size_t> stop_index;
  std::optional<std::size_t> clear_index;
  std::optional<std::size_t> status_index;
  for (std::size_t index = expected_prefix_count; index < result.effects.size(); ++index) {
    if (std::holds_alternative<RollingSegmentStopAuthorityEffect>(result.effects[index])) {
      stop_index = index;
    } else if (std::holds_alternative<RollingSegmentClearMotionEffect>(result.effects[index])) {
      clear_index = index;
    } else if (std::holds_alternative<RollingSegmentStatusEffect>(result.effects[index])) {
      status_index = index;
    }
  }
  require(stop_index.has_value() && clear_index.has_value() && status_index.has_value() &&
              *stop_index < *clear_index && *clear_index < *status_index,
          "safe-stop effects must revoke authority, clear motion, then publish terminal status");
  return std::get<RollingSegmentStatusEffect>(result.effects[*status_index]);
}

void testFreshExecuteFromCurrentMapProducesOrderedAdmissionEffects() {
  RollingSegmentLifecycle lifecycle;
  const auto observed = lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  require(observed.effects.empty(), "a valid grid must not emit motion effects");

  const auto result = lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  require(result.effects.size() == 6U, "accepted execute effect count changed");
  require(std::holds_alternative<RollingSegmentActivateAuthorityEffect>(result.effects[0]),
          "path authority must be acquired before installing a segment");
  require(std::holds_alternative<RollingSegmentInstallPathEffect>(result.effects[1]),
          "segment path must be installed after authority");
  require(std::holds_alternative<RollingSegmentPublishPathEffect>(result.effects[2]),
          "path telemetry must follow path installation");
  require(std::holds_alternative<RollingSegmentAckEffect>(result.effects[3]),
          "accepted ACK must follow path activation");
  require(std::holds_alternative<RollingSegmentStatusEffect>(result.effects[4]) &&
              std::holds_alternative<RollingSegmentStatusEffect>(result.effects[5]),
          "accepted and executing statuses must close admission");

  const auto &install = std::get<RollingSegmentInstallPathEffect>(result.effects[1]);
  require(install.path.size() >= 2U, "accepted execute must contain a non-trivial safe prefix");
  require(install.map_z == 0.25, "the adapter must receive the current map height with the path");
  require(install.stamp_s == std::get<RollingSegmentPublishPathEffect>(result.effects[2]).stamp_s,
          "path echo and path telemetry must share one source timestamp");

  const auto &ack = std::get<RollingSegmentAckEffect>(result.effects[3]).ack;
  require(ack.accepted, "fresh current-map execute must be accepted");
  require(ack.generation == 3U && ack.live,
          "accepted ACK must pin the exact live execution generation");

  const auto &accepted = std::get<RollingSegmentStatusEffect>(result.effects[4]).status;
  const auto &executing = std::get<RollingSegmentStatusEffect>(result.effects[5]).status;
  require(accepted.state == ExplorationSegmentState::kAccepted &&
              executing.state == ExplorationSegmentState::kExecuting,
          "accepted execute status ordering changed");
  require(lifecycle.snapshot().active, "the lifecycle must own the active segment after admission");
}

void testTerminalPrebindRejectionIsReplayableAfterRequestExpires() {
  RollingSegmentLifecycle lifecycle;
  const auto first = lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});
  require(first.effects.size() == 1U, "missing grid must only reject admission");
  const auto &rejected = std::get<RollingSegmentAckEffect>(first.effects.front()).ack;
  require(!rejected.accepted && rejected.reason == "execution_grid_missing",
          "missing execution grid must be a terminal pre-bind rejection");

  auto delayed = executeCommand(10.0);
  auto late_context = readyContext(30.0);
  const auto replay = lifecycle.step(RollingSegmentCommandEvent{std::move(delayed), late_context});
  require(replay.effects.size() == 1U, "terminal pre-bind replay must not authorize motion");
  const auto &replayed = std::get<RollingSegmentAckEffect>(replay.effects.front()).ack;
  require(!replayed.accepted && replayed.reason == "segment_terminal_replayed" &&
              replayed.generation == 2U && !replayed.live,
          "cached terminal rejection must replay despite delayed delivery");
}

void testTerminalBarrierRejectsFreshExecuteWithoutMotionEffects() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});

  const auto result = lifecycle.step(RollingSegmentIngressRejected{
      executeCommand(),
      readyContext(),
      "goal_terminal_pending",
  });

  require(result.effects.size() == 1U &&
              std::holds_alternative<RollingSegmentAckEffect>(result.effects.front()),
          "terminal barrier must only emit a negative rolling ACK");
  const auto &ack = std::get<RollingSegmentAckEffect>(result.effects.front()).ack;
  require(!ack.accepted && ack.reason == "goal_terminal_pending" && ack.request_id == "segment-1" &&
              ack.session_id == "rolling-session" && ack.reset_epoch == 7U &&
              ack.generation == 2U && !ack.live,
          "terminal barrier execute ACK must retain the requested immutable binding");
  const auto state = lifecycle.snapshot();
  require(!state.active && state.has_execution_grid,
          "terminal barrier must not acquire authority or activate execution");
}

void testTerminalBarrierRejectsExactActiveCancelWithPinnedBinding() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  auto cancel = executeCommand();
  cancel.kind = static_cast<std::int32_t>(ExplorationSegmentCommandKind::kCancel);
  const auto rejected = lifecycle.step(RollingSegmentIngressRejected{
      cancel,
      readyContext(),
      "goal_terminal_pending",
  });
  require(rejected.effects.size() == 1U &&
              std::holds_alternative<RollingSegmentAckEffect>(rejected.effects.front()),
          "terminal barrier exact cancel must only emit a negative ACK");
  const auto &first_effect = std::get<RollingSegmentAckEffect>(rejected.effects.front());
  require(!first_effect.ack.accepted && first_effect.ack.reason == "goal_terminal_pending" &&
              first_effect.ack.session_id == "rolling-session" &&
              first_effect.ack.reset_epoch == 7U && first_effect.ack.generation == 3U &&
              first_effect.ack.live,
          "terminal barrier cancel ACK must expose the real active execution binding");
  require(lifecycle.snapshot().active,
          "terminal barrier cancel must preserve the active rolling segment");
}

void testTerminalBarrierReceiptCannotMaskCancelBindingMismatch() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  auto exact_cancel = executeCommand();
  exact_cancel.kind = static_cast<std::int32_t>(ExplorationSegmentCommandKind::kCancel);
  (void)lifecycle.step(RollingSegmentIngressRejected{
      exact_cancel,
      readyContext(),
      "goal_terminal_pending",
  });

  auto mismatch = exact_cancel;
  mismatch.minimum_generation = 3U;
  const auto rejected = lifecycle.step(RollingSegmentIngressRejected{
      mismatch,
      readyContext(10.1),
      "goal_terminal_pending",
  });
  require(rejected.effects.size() == 1U &&
              std::holds_alternative<RollingSegmentAckEffect>(rejected.effects.front()),
          "mismatched cancel must only emit its normal rejection ACK");
  const auto &ack = std::get<RollingSegmentAckEffect>(rejected.effects.front()).ack;
  require(!ack.accepted && ack.reason == "segment_cancel_binding_mismatch",
          "cancel binding mismatch must take priority over the terminal barrier receipt");
  require(lifecycle.snapshot().active,
          "mismatched cancel under the terminal barrier must preserve the active segment");
}

void testRollingTerminalReplayTakesPriorityOverGoalTerminalBarrier() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});
  const auto stop = lifecycle.step(RollingSegmentMotionOutcome{
      RollingSegmentMotionOutcomeKind::kReached,
      "segment_reached_for_replay",
  });
  (void)confirmSafeStop(stop);

  const auto replay = lifecycle.step(RollingSegmentIngressRejected{
      executeCommand(),
      readyContext(30.0),
      "goal_terminal_pending",
  });
  require(replay.effects.size() == 2U &&
              std::holds_alternative<RollingSegmentAckEffect>(replay.effects[0]) &&
              std::holds_alternative<RollingSegmentStatusEffect>(replay.effects[1]),
          "rolling terminal replay must retain its ACK and status effects");
  const auto &ack = std::get<RollingSegmentAckEffect>(replay.effects[0]).ack;
  const auto &status = std::get<RollingSegmentStatusEffect>(replay.effects[1]).status;
  require(!ack.accepted && ack.reason == "segment_terminal_replayed" &&
              status.state == ExplorationSegmentState::kReached &&
              status.reason == "segment_reached_for_replay",
          "real rolling terminal must take priority over the generic goal terminal barrier");
}

void testGoalTerminalBarrierPreservesRollingValidationPriority() {
  struct Case {
    RollingSegmentCommand command;
    RollingSegmentRuntimeContext context;
    std::string expected_reason;
  };

  std::vector<Case> cases;
  auto command = executeCommand();
  command.request_id.clear();
  cases.push_back({command, readyContext(), "segment_request_id_empty"});

  command = executeCommand();
  command.kind = 99;
  cases.push_back({command, readyContext(), "unknown_segment_command_kind"});

  command = executeCommand();
  command.frame_id = "odom";
  cases.push_back({command, readyContext(), "segment_request_binding_invalid"});

  command = executeCommand();
  cases.push_back({command, readyContext(30.0), "segment_request_stale_or_invalid"});

  command = executeCommand();
  command.target.qx = 0.25;
  cases.push_back({command, readyContext(), "segment_target_orientation_invalid"});

  command = executeCommand();
  command.session_id = "different-session";
  cases.push_back({command, readyContext(), "segment_request_binding_mismatch"});

  for (const auto &test_case : cases) {
    RollingSegmentLifecycle lifecycle;
    (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
    const auto result = lifecycle.step(RollingSegmentIngressRejected{
        test_case.command,
        test_case.context,
        "goal_terminal_pending",
    });
    require(result.effects.size() == 1U &&
                std::holds_alternative<RollingSegmentAckEffect>(result.effects.front()),
            "barrier validation rejection must only emit an ACK");
    const auto &ack = std::get<RollingSegmentAckEffect>(result.effects.front()).ack;
    require(!ack.accepted && ack.reason == test_case.expected_reason,
            "rolling validation must take priority over the goal terminal barrier");
    require(!lifecycle.snapshot().active,
            "barrier validation rejection must not activate a rolling segment");
  }
}

void testGoalTerminalBarrierEmptyReasonFailsClosedAndReplays() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});

  const auto rejected = lifecycle.step(RollingSegmentIngressRejected{
      executeCommand(),
      readyContext(),
      {},
  });
  require(rejected.effects.size() == 1U,
          "empty barrier reason must still produce one negative ACK");
  const auto &first = std::get<RollingSegmentAckEffect>(rejected.effects.front()).ack;
  require(!first.accepted && first.reason == "goal_terminal_pending",
          "empty barrier reason must use the stable fail-closed fallback");
}

void testDuplicateActiveExecuteIsIdempotent() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  const auto admitted =
      lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});
  require(admitted.effects.size() == 6U, "test setup must admit a segment");

  const auto duplicate =
      lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext(10.1)});
  require(duplicate.effects.size() == 2U,
          "idempotent execute must not plan or install a second path");
  const auto &ack = std::get<RollingSegmentAckEffect>(duplicate.effects[0]).ack;
  const auto &status = std::get<RollingSegmentStatusEffect>(duplicate.effects[1]).status;
  require(ack.accepted && ack.reason == "segment_execute_idempotent" && ack.generation == 3U,
          "duplicate active execute must replay the pinned admission");
  require(status.state == ExplorationSegmentState::kExecuting && status.generation == 3U,
          "duplicate active execute must replay executing status");
}

void testStaleExactBindingRemainsIdempotentAndCancellable() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  const auto delayed_execute =
      lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext(30.0)});
  require(delayed_execute.effects.size() == 2U,
          "an exact active execute retry must stay idempotent after expiry");
  require(std::get<RollingSegmentAckEffect>(delayed_execute.effects[0]).ack.reason ==
              "segment_execute_idempotent",
          "a delayed exact execute must replay its pinned active admission");

  auto delayed_cancel = executeCommand();
  delayed_cancel.kind = static_cast<std::int32_t>(ExplorationSegmentCommandKind::kCancel);
  const auto cancelled =
      lifecycle.step(RollingSegmentCommandEvent{delayed_cancel, readyContext(30.0)});
  require(cancelled.effects.size() == 4U,
          "an exact active cancel must remain fail-safe after expiry");
  require(std::holds_alternative<RollingSegmentStopAuthorityEffect>(cancelled.effects[1]) &&
              std::holds_alternative<RollingSegmentClearMotionEffect>(cancelled.effects[2]) &&
              !lifecycle.snapshot().active,
          "a delayed exact cancel must stop, clear, and terminalize");
  require(confirmSafeStop(cancelled, 1U).status.state == ExplorationSegmentState::kCancelled,
          "a delayed exact cancel must terminalize after motion clear");
}

void testCancelRequiresExactActiveBinding() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  auto mismatch = executeCommand();
  mismatch.kind = static_cast<std::int32_t>(ExplorationSegmentCommandKind::kCancel);
  mismatch.minimum_generation = 3U;
  const auto rejected = lifecycle.step(RollingSegmentCommandEvent{mismatch, readyContext()});
  require(rejected.effects.size() == 1U &&
              std::get<RollingSegmentAckEffect>(rejected.effects[0]).ack.reason ==
                  "segment_cancel_binding_mismatch",
          "cancel with a different immutable binding must be rejected");
  require(lifecycle.snapshot().active, "mismatched cancel must not release the active segment");

  auto cancel = executeCommand();
  cancel.kind = static_cast<std::int32_t>(ExplorationSegmentCommandKind::kCancel);
  const auto accepted = lifecycle.step(RollingSegmentCommandEvent{cancel, readyContext()});
  require(accepted.effects.size() == 4U, "accepted cancel must ACK, stop, clear, then terminalize");
  require(std::holds_alternative<RollingSegmentAckEffect>(accepted.effects[0]) &&
              std::get<RollingSegmentAckEffect>(accepted.effects[0]).ack.accepted,
          "matching cancel must ACK before changing motion state");
  require(std::holds_alternative<RollingSegmentStopAuthorityEffect>(accepted.effects[1]),
          "matching cancel must stop path authority");
  require(std::holds_alternative<RollingSegmentClearMotionEffect>(accepted.effects[2]),
          "matching cancel must clear motion after stopping authority");
  require(confirmSafeStop(accepted, 1U).status.state == ExplorationSegmentState::kCancelled,
          "matching cancel must publish its terminal after motion clear");
  require(!lifecycle.snapshot().active, "matching cancel must release ownership");
}

void testInvalidExecutionGridFailsClosedForActiveSegment() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  auto invalid = freeGrid(4U, 10.1);
  invalid.payload_complete = false;
  const auto result = lifecycle.step(RollingSegmentObserveExecutionGrid{std::move(invalid)});
  require(result.effects.size() == 3U,
          "invalid grid must stop, clear, and terminalize an active segment");
  require(std::holds_alternative<RollingSegmentStopAuthorityEffect>(result.effects[0]) &&
              std::holds_alternative<RollingSegmentClearMotionEffect>(result.effects[1]),
          "invalid-grid fail-closed effect order changed");
  const auto status = confirmSafeStop(result).status;
  require(status.state == ExplorationSegmentState::kStaleBinding &&
              status.reason == "execution_grid_payload_incomplete",
          "invalid grid must report a stale execution binding");
  require(!lifecycle.snapshot().active && lifecycle.snapshot().input_invalidated_this_tick &&
              lifecycle.snapshot().input_error == "execution_grid_payload_incomplete",
          "invalid grid must preserve invalidation error");
}

void testExecutionGridDecoderRejectsInvalidBoundaryValues() {
  using Case = std::pair<RollingSegmentExecutionGrid, std::string>;
  std::vector<Case> cases;

  auto grid = freeGrid();
  grid.frame_id = "odom";
  cases.emplace_back(std::move(grid), "execution_grid_frame_invalid");

  grid = freeGrid();
  grid.reset_epoch = 0U;
  cases.emplace_back(std::move(grid), "execution_grid_identity_invalid");

  grid = freeGrid();
  grid.width = 0U;
  cases.emplace_back(std::move(grid), "execution_grid_dimensions_invalid");

  grid = freeGrid();
  grid.occupancy.pop_back();
  cases.emplace_back(std::move(grid), "execution_grid_payload_size_invalid");

  grid = freeGrid();
  grid.occupancy[0] = 42U;
  cases.emplace_back(std::move(grid), "execution_grid_occupancy_encoding_invalid");

  grid = freeGrid();
  grid.terrain_cost[0] = 101U;
  cases.emplace_back(std::move(grid), "execution_grid_terrain_cost_invalid");

  grid = freeGrid();
  grid.origin_z = 0.1;
  cases.emplace_back(std::move(grid), "execution_grid_origin_non_planar");

  grid = freeGrid();
  grid.terrain_risk_stamp_s = 0.0;
  cases.emplace_back(std::move(grid), "execution_grid_terrain_risk_stamp_invalid");

  for (auto &[invalid_grid, expected_reason] : cases) {
    RollingSegmentLifecycle lifecycle;
    const auto result = lifecycle.step(RollingSegmentObserveExecutionGrid{std::move(invalid_grid)});
    const auto state = lifecycle.snapshot();
    require(result.effects.empty() && !state.has_execution_grid &&
                state.input_invalidated_this_tick && state.input_error == expected_reason,
            "invalid execution-grid boundary value was not rejected exactly");
  }
}

void testUnsafeForwardSuffixFailsBeforeMotionTick() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  auto changed = freeGrid(4U, 10.1);
  changed.occupancy[12U] = 255U;
  const auto observed = lifecycle.step(RollingSegmentObserveExecutionGrid{std::move(changed)});
  require(observed.effects.empty(),
          "a newer grid is observed before the dedicated revalidation phase");

  auto context = readyContext(10.1);
  const auto result = lifecycle.step(RollingSegmentRevalidate{context});
  require(result.effects.size() == 3U, "unsafe forward suffix must stop, clear, and terminalize");
  const auto status = confirmSafeStop(result).status;
  require(status.state == ExplorationSegmentState::kFailed &&
              status.reason == "segment_path_no_longer_safe",
          "unsafe forward suffix must be a failed segment, not stale binding");
  require(!lifecycle.snapshot().active, "unsafe segment must not reach Executor");
}

void testNewerSameEpochRevisionRevalidatesActiveBinding() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  const auto observed = lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid(4U, 10.1)});
  require(observed.effects.empty() && lifecycle.snapshot().active,
          "newer same-epoch map must await corridor revalidation without invalidation");
  const auto revalidated = lifecycle.step(RollingSegmentRevalidate{readyContext(10.1)});
  require(revalidated.effects.empty() && lifecycle.snapshot().active,
          "safe corridor must remain active on a newer same-epoch revision");

  const auto replay =
      lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext(10.2)});
  const auto &ack = std::get<RollingSegmentAckEffect>(replay.effects[0]).ack;
  const auto &status = std::get<RollingSegmentStatusEffect>(replay.effects[1]).status;
  require(ack.generation == 4U && status.generation == 4U,
          "successful revalidation must advance the active execution revision");
}

void testEqualStampDifferentPayloadRevokesActiveBinding() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  auto conflict = freeGrid();
  conflict.occupancy[0U] = 255U;
  const auto result = lifecycle.step(RollingSegmentObserveExecutionGrid{std::move(conflict)});
  require(result.effects.size() == 3U,
          "equal stamp with conflicting payload must stop, clear, and terminalize");
  const auto terminal = confirmSafeStop(result).status;
  require(terminal.state == ExplorationSegmentState::kStaleBinding &&
              terminal.reason == "execution_grid_stamp_payload_conflict" &&
              !lifecycle.snapshot().active && !lifecycle.snapshot().has_execution_grid,
          "conflicting duplicate map stamp must invalidate the cached binding");
}

void testEpochMismatchImmediatelyRevokesActiveBinding() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  auto next_epoch = freeGrid(1U, 10.1);
  next_epoch.reset_epoch = 8U;
  const auto result = lifecycle.step(RollingSegmentObserveExecutionGrid{std::move(next_epoch)});
  require(result.effects.size() == 3U,
          "map epoch mismatch must immediately stop, clear, and terminalize");
  const auto terminal = confirmSafeStop(result).status;
  require(terminal.state == ExplorationSegmentState::kStaleBinding &&
              terminal.reason == "segment_map_epoch_changed" && !lifecycle.snapshot().active &&
              lifecycle.snapshot().has_execution_grid,
          "new epoch must replace cached input while revoking the old active binding");
}

void testGenericNavigationPreemptionProducesReplayableCancellation() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  const auto preempted = lifecycle.step(RollingSegmentGenericPreempt{"superseded_by_generic_goal"});
  require(preempted.effects.size() == 3U,
          "generic navigation must stop, clear, and terminalize the segment");
  const auto terminal = confirmSafeStop(preempted).status;
  require(terminal.state == ExplorationSegmentState::kCancelled &&
              terminal.reason == "superseded_by_generic_goal",
          "generic goal must retain the segment cancellation reason");

  const auto replay =
      lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext(10.1)});
  require(replay.effects.size() == 2U,
          "a terminal active execution must replay ACK and terminal status");
  require(std::get<RollingSegmentAckEffect>(replay.effects[0]).ack.reason ==
              "segment_terminal_replayed",
          "terminal replay ACK reason changed");
  require(std::get<RollingSegmentStatusEffect>(replay.effects[1]).status.state ==
              ExplorationSegmentState::kCancelled,
          "terminal replay must preserve the cancellation outcome");
}

void testReachedMotionOutcomeTerminatesSegment() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  const auto reached = lifecycle.step(RollingSegmentMotionOutcome{
      RollingSegmentMotionOutcomeKind::kReached,
      {},
  });
  require(reached.effects.size() == 3U, "reached segment must stop, clear, and terminalize");
  const auto status = confirmSafeStop(reached).status;
  require(status.state == ExplorationSegmentState::kReached && status.reason == "segment_reached",
          "reached motion outcome must use the product terminal contract");
}

void testRecoveryFailureTerminatesSegment() {
  RollingSegmentLifecycle recovery_lifecycle;
  (void)recovery_lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)recovery_lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  const auto recovery = recovery_lifecycle.step(RollingSegmentMotionOutcome{
      RollingSegmentMotionOutcomeKind::kPlanningFailed,
      "oscillation",
  });
  const auto recovery_terminal = confirmSafeStop(recovery).status;
  require(recovery.effects.size() == 3U &&
              recovery_terminal.state == ExplorationSegmentState::kFailed &&
              recovery_terminal.reason == "segment_local_planning_failed:oscillation" &&
              !recovery_lifecycle.snapshot().active,
          "local planning failure must fail and release the active segment");
}

void testShutdownCancellationProducesCancelledTerminal() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  const auto shutdown = lifecycle.step(RollingSegmentShutdown{});
  require(shutdown.effects.size() == 3U,
          "shutdown must stop, clear, and publish its terminal");
  const auto terminal = confirmSafeStop(shutdown).status;
  require(terminal.state == ExplorationSegmentState::kCancelled &&
              terminal.reason == "navd_shutdown",
          "shutdown must publish the product cancellation outcome");
}

void testExecutionGridProvenanceCannotRegress() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid(4U, 10.0)});

  const auto result = lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid(3U, 10.1)});
  require(result.effects.empty(), "inactive provenance regression must not emit motion effects");
  const auto state = lifecycle.snapshot();
  require(!state.has_execution_grid && state.input_invalidated_this_tick &&
              state.input_error == "execution_grid_provenance_regressed",
          "older same-source execution grid must invalidate the cached input");
}

void testExternalMapInvalidationRevokesActiveBinding() {
  RollingSegmentLifecycle lifecycle;
  (void)lifecycle.step(RollingSegmentObserveExecutionGrid{freeGrid()});
  (void)lifecycle.step(RollingSegmentCommandEvent{executeCommand(), readyContext()});

  const auto result = lifecycle.step(RollingSegmentObserveInvalidInput{
      "execution_grid_epoch_reset:tf_jump",
      {},
  });
  require(result.effects.size() == 3U, "map epoch invalidation must revoke active segment motion");
  const auto terminal = confirmSafeStop(result).status;
  require(terminal.state == ExplorationSegmentState::kStaleBinding &&
              terminal.reason == "execution_grid_epoch_reset:tf_jump",
          "map epoch invalidation must preserve its stale-binding evidence");
}

}  // namespace

int main() {
  testFreshExecuteFromCurrentMapProducesOrderedAdmissionEffects();
  testTerminalPrebindRejectionIsReplayableAfterRequestExpires();
  testTerminalBarrierRejectsFreshExecuteWithoutMotionEffects();
  testTerminalBarrierRejectsExactActiveCancelWithPinnedBinding();
  testTerminalBarrierReceiptCannotMaskCancelBindingMismatch();
  testRollingTerminalReplayTakesPriorityOverGoalTerminalBarrier();
  testGoalTerminalBarrierPreservesRollingValidationPriority();
  testGoalTerminalBarrierEmptyReasonFailsClosedAndReplays();
  testDuplicateActiveExecuteIsIdempotent();
  testStaleExactBindingRemainsIdempotentAndCancellable();
  testCancelRequiresExactActiveBinding();
  testInvalidExecutionGridFailsClosedForActiveSegment();
  testExecutionGridDecoderRejectsInvalidBoundaryValues();
  testUnsafeForwardSuffixFailsBeforeMotionTick();
  testNewerSameEpochRevisionRevalidatesActiveBinding();
  testEqualStampDifferentPayloadRevokesActiveBinding();
  testEpochMismatchImmediatelyRevokesActiveBinding();
  testGenericNavigationPreemptionProducesReplayableCancellation();
  testReachedMotionOutcomeTerminatesSegment();
  testRecoveryFailureTerminatesSegment();
  testShutdownCancellationProducesCancelledTerminal();
  testExecutionGridProvenanceCannotRegress();
  testExternalMapInvalidationRevokesActiveBinding();
  std::cout << "test_rolling_segment_lifecycle passed\n";
  return 0;
}
