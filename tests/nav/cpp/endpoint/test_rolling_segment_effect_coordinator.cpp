#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "app/rolling/effects.hpp"

namespace {

using lingtu::explore::Pose2D;
using lingtu::nav::endpoint::ExplorationSegmentState;
using lingtu::nav::endpoint::RollingSegmentAck;
using lingtu::nav::endpoint::RollingSegmentAckEffect;
using lingtu::nav::endpoint::RollingSegmentActivateAuthorityEffect;
using lingtu::nav::endpoint::RollingSegmentClearMotionEffect;
using lingtu::nav::endpoint::RollingSegmentEffectActions;
using lingtu::nav::endpoint::RollingSegmentEffectCoordinator;
using lingtu::nav::endpoint::RollingSegmentInstallPathEffect;
using lingtu::nav::endpoint::RollingSegmentPublishPathEffect;
using lingtu::nav::endpoint::RollingSegmentStatus;
using lingtu::nav::endpoint::RollingSegmentStatusEffect;
using lingtu::nav::endpoint::RollingSegmentStepResult;
using lingtu::nav::endpoint::RollingSegmentStopAuthorityEffect;

void require(bool condition, const char *message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

std::vector<Pose2D> path() {
  return {{0.5, 1.5, 0.0}, {2.5, 1.5, 0.0}};
}

RollingSegmentStepResult batch(std::vector<lingtu::nav::endpoint::RollingSegmentEffect> effects) {
  RollingSegmentStepResult result;
  result.effects = std::move(effects);
  return result;
}

RollingSegmentEffectActions loggingActions(std::vector<std::string> &log) {
  RollingSegmentEffectActions actions;
  actions.activate_authority = [&]() {
    log.emplace_back("activate");
    return true;
  };
  actions.install_path = [&](const RollingSegmentInstallPathEffect &effect) {
    log.emplace_back("install:" + std::to_string(effect.path.size()));
  };
  actions.publish_path = [&](const RollingSegmentPublishPathEffect &effect) {
    log.emplace_back("publish_path:" + std::to_string(effect.path.size()));
  };
  actions.publish_ack = [&](const RollingSegmentAck &ack) {
    log.emplace_back(std::string{"ack:"} + (ack.accepted ? "accepted:" : "rejected:") + ack.reason);
    return true;
  };
  actions.publish_status = [&](const RollingSegmentStatus &status) {
    log.emplace_back("status:" + std::to_string(static_cast<int>(status.state)) + ":" +
                     status.reason);
    return true;
  };
  actions.stop_authority = [&]() { log.emplace_back("stop"); };
  actions.clear_motion = [&](const std::string &reason) {
    log.emplace_back("clear:" + reason);
    return true;
  };
  return actions;
}

void testOrder() {
  std::vector<std::string> log;
  RollingSegmentEffectCoordinator coordinator(loggingActions(log));

  RollingSegmentAckEffect ack;
  ack.ack.accepted = true;
  ack.ack.reason = "accepted";
  RollingSegmentStatusEffect status;
  status.status.state = ExplorationSegmentState::kExecuting;
  status.status.reason = "executing";
  const bool ok = coordinator.apply(batch({
      RollingSegmentActivateAuthorityEffect{},
      RollingSegmentInstallPathEffect{path(), 0.25, 10.0},
      RollingSegmentPublishPathEffect{path(), 0.25, 10.0},
      ack,
      status,
      RollingSegmentStopAuthorityEffect{},
      RollingSegmentClearMotionEffect{"done"},
  }));

  require(ok, "all successful effects must return true");
  const std::vector<std::string> expected = {
      "activate",           "install:2", "publish_path:2", "ack:accepted:accepted",
      "status:2:executing", "stop",      "clear:done"};
  require(log == expected, "effects must be visited in legacy order");
}

void testAuthorityAbort() {
  std::vector<std::string> log;
  auto actions = loggingActions(log);
  actions.activate_authority = [&]() {
    log.emplace_back("activate:false");
    return false;
  };
  RollingSegmentEffectCoordinator coordinator(std::move(actions));

  const bool ok = coordinator.apply(batch({
      RollingSegmentActivateAuthorityEffect{},
      RollingSegmentInstallPathEffect{path(), 0.25, 10.0},
  }));

  require(!ok, "authority activation failure must drive the motion return false");
  require(log == std::vector<std::string>{"activate:false"},
          "authority failure must abort the remaining batch");
}

void testMotionReturnTracksOnlyMotionEffects() {
  std::vector<std::string> log;
  auto actions = loggingActions(log);
  actions.publish_status = [&](const RollingSegmentStatus &status) {
    log.emplace_back("status:false:" + status.reason);
    return false;
  };
  RollingSegmentEffectCoordinator coordinator(std::move(actions));

  RollingSegmentStatusEffect status;
  status.status.reason = "transport_down";
  require(coordinator.apply(batch({status})),
          "non-motion transport failure must not change the motion return value");

  auto actions_with_clear_failure = loggingActions(log);
  actions_with_clear_failure.clear_motion = [&](const std::string &reason) {
    log.emplace_back("clear:false:" + reason);
    return false;
  };
  RollingSegmentEffectCoordinator clear_coordinator(std::move(actions_with_clear_failure));
  require(!clear_coordinator.apply(batch({RollingSegmentClearMotionEffect{"blocked"}})),
          "clear-motion failure must drive the motion return false");
}

void testIgnoredAckFailureDoesNotAbort() {
  std::vector<std::string> log;
  auto actions = loggingActions(log);
  actions.publish_ack = [&](const RollingSegmentAck &ack) {
    log.emplace_back("ack:false:" + ack.reason);
    return false;
  };
  RollingSegmentEffectCoordinator coordinator(std::move(actions));

  RollingSegmentAckEffect ack;
  ack.ack.reason = "best_effort";
  RollingSegmentStatusEffect status;
  status.status.state = ExplorationSegmentState::kExecuting;
  status.status.reason = "after_ack";
  require(coordinator.apply(batch({ack, status})),
          "ignored ACK failure must not change the motion return value");
  require(log == std::vector<std::string>({"ack:false:best_effort", "status:2:after_ack"}),
          "ignored ACK failure must not abort the following status effect");
}

void testConstructorValidation() {
  bool threw = false;
  try {
    RollingSegmentEffectCoordinator coordinator(RollingSegmentEffectActions{});
  } catch (const std::invalid_argument &) {
    threw = true;
  }
  require(threw, "constructor must fail fast when required actions are missing");
}

}  // namespace

int main() {
  try {
    testOrder();
    testAuthorityAbort();
    testMotionReturnTracksOnlyMotionEffects();
    testIgnoredAckFailureDoesNotAbort();
    testConstructorValidation();
  } catch (const std::exception &ex) {
    std::cerr << "FAIL: " << ex.what() << '\n';
    return 1;
  }
  std::cout << "rolling segment effect coordinator tests passed\n";
  return 0;
}
