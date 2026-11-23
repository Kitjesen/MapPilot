#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "input/gate.hpp"

namespace {

void require(bool condition, const char *message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

lingtu::nav::endpoint::InputSnapshot input(double now_s, double odom_s, double tf_s,
                                           double cloud_s, bool require_tf,
                                           std::uint64_t generation) {
  lingtu::nav::endpoint::InputSnapshot out;
  out.now_s = now_s;
  out.odom_stamp_s = odom_s;
  out.tf_stamp_s = tf_s;
  out.cloud_stamp_s = cloud_s;
  out.odom_requires_tf = require_tf;
  out.odom_generation = generation;
  out.tf_generation = generation;
  out.cloud_generation = generation;
  return out;
}

void testValidInputsAreReadyWithoutGenerationRecovery() {
  lingtu::nav::endpoint::InputGate gate({0.25, 0.25, 0.35});
  auto inputs = input(10.0, 10.0, 10.0, 10.0, true, 0);
  require(gate.evaluate(inputs).ready,
          "valid current inputs must admit motion on the first tick without generation recovery");
  inputs.now_s = 10.01;
  require(gate.evaluate(inputs).ready,
          "independent source generations must not be a second readiness gate");
  inputs.now_s = 10.5;
  require(!gate.evaluate(inputs).ready, "expired real inputs must still hold motion");
  inputs = input(10.6, 10.6, 10.6, 10.6, true, 0);
  require(gate.evaluate(inputs).ready, "fresh real inputs must reopen motion on the same tick");
}

void testAuxiliaryHealthOnlyBlocksCurrentHardLocalizationFailure() {
  lingtu::nav::endpoint::InputGateConfig cfg;
  cfg.require_localization_health = true;
  lingtu::nav::endpoint::InputGate gate(cfg);
  auto inputs = input(10.0, 10.0, 10.0, 10.0, true, 0);
  require(gate.evaluate(inputs).ready,
          "valid pose and obstacle inputs must not wait for auxiliary health telemetry");
  inputs.localization_health_stamp_s = 10.0;
  inputs.localization_healthy = false;
  inputs.localization_state = "INITIALIZING";
  require(gate.evaluate(inputs).ready,
          "a soft auxiliary health state must not overrule valid current motion inputs");
  inputs.localization_state = "LOST";
  require(gate.evaluate(inputs).reason == "localization_not_tracking",
          "a current explicit LOST state must still hold motion");
  inputs.localization_health_stamp_s = 8.5;
  require(gate.evaluate(inputs).ready,
          "an expired LOST report must not latch over newer valid position inputs");
  inputs.localization_health_stamp_s = 10.0;
  inputs.localization_state = "TRACKING";
  inputs.localization_reason = "ltlio_state_nonfinite";
  require(gate.evaluate(inputs).reason == "localization_catastrophic",
          "current catastrophic estimator evidence must still hold motion");
  inputs.localization_reason.clear();
  require(gate.evaluate(inputs).ready,
          "current valid localization must resume without another recovery window");
}

void testFreshCloudResumesWithoutRecoveryWait() {
  lingtu::nav::endpoint::InputGate gate({0.25, 0.25, 0.35});
  gate.evaluate(input(1.0, 1.0, 1.0, 1.0, true, 1));
  require(gate.evaluate(input(1.1, 1.1, 1.1, 1.1, true, 2)).ready,
          "gate must become ready");

  const auto stale = gate.evaluate(input(1.6, 1.6, 1.6, 1.1, true, 3));
  require(!stale.ready, "stale cloud must close the gate immediately");
  require(stale.reason == "cloud_stale", "stale cloud reason must be explicit");

  const auto recovering = gate.evaluate(input(1.7, 1.7, 1.7, 1.7, true, 4));
  require(recovering.ready, "fresh required inputs must reopen motion without another recovery wait");
}

void testMapFrameOdometryDoesNotRequireMapOdomTf() {
  lingtu::nav::endpoint::InputGate gate({0.25, 0.25, 0.35});
  const auto state = gate.evaluate(input(1.0, 1.0, 0.0, 1.0, false, 1));
  require(state.ready, "map-frame odometry must not require map-to-odom TF");
}

void testFutureStampsDoNotCloseTheGate() {
  lingtu::nav::endpoint::InputGateConfig cfg{0.25, 0.25, 0.35};

  lingtu::nav::endpoint::InputGate odom_gate(cfg);
  auto state = odom_gate.evaluate(input(10.0, 10.1, 10.0, 10.0, true, 1));
  require(state.ready, "a future odometry stamp is clock skew, not a stop condition");

  lingtu::nav::endpoint::InputGate tf_gate(cfg);
  state = tf_gate.evaluate(input(10.0, 10.0, 10.1, 10.0, true, 1));
  require(state.ready, "a future TF stamp is clock skew, not a stop condition");

  lingtu::nav::endpoint::InputGate cloud_gate(cfg);
  state = cloud_gate.evaluate(input(10.0, 10.0, 10.0, 10.1, true, 1));
  require(state.ready, "a future cloud stamp is clock skew, not a stop condition");
}

void testCloudCanBeOptional() {
  lingtu::nav::endpoint::InputGateConfig cfg;
  cfg.require_cloud = false;
  lingtu::nav::endpoint::InputGate gate(cfg);

  const auto state = gate.evaluate(input(10.0, 9.9, 9.9, 0.0, true, 1));
  require(state.ready, "optional cloud must not block an obstacle-disabled endpoint");
  require(state.reason == "ready", "optional cloud gate must become ready");
}

void testOdometryAndCloudCanBeOptionalForPureTeleop() {
  lingtu::nav::endpoint::InputGateConfig cfg;
  cfg.require_odom = false;
  cfg.require_cloud = false;
  lingtu::nav::endpoint::InputGate gate(cfg);

  const auto state = gate.evaluate(input(10.0, 0.0, 0.0, 0.0, true, 1));
  require(state.ready, "pure teleop must not require localization or cloud input");
  require(state.odom_age_s < 0.0, "optional odometry must be reported as not required");
  require(state.cloud_age_s < 0.0, "optional cloud must be reported as not required");
}

void testScanRequiresFreshLocalCollisionGeometry() {
  lingtu::nav::endpoint::InputGateConfig cfg;
  cfg.require_cloud = false;
  cfg.require_local_collision = true;
  cfg.require_localization_health = true;
  cfg.local_collision_max_age_s = 0.5;
  lingtu::nav::endpoint::InputGate gate(cfg);

  lingtu::nav::endpoint::InputSnapshot inputs;
  inputs.now_s = 10.0;
  inputs.odom_stamp_s = 10.0;
  inputs.odom_generation = 1;
  inputs.tf_stamp_s = 10.0;
  inputs.tf_generation = 1;
  inputs.localization_health_stamp_s = 10.0;
  inputs.localization_health_generation = 1;
  inputs.localization_healthy = true;
  inputs.localization_state = "TRACKING";
  inputs.driver_control_stamp_s = 10.0;
  inputs.driver_control_generation = 1;
  inputs.driver_control_ready = true;
  auto state = gate.evaluate(inputs);
  require(!state.ready && state.reason == "local_collision_missing",
          "SCAN must wait for Mapd local collision input");
  require(lingtu::nav::endpoint::manualModeMayBypassInputGate(state),
          "manual escape must remain available while SCAN collision input is missing");

  inputs.local_collision_stamp_s = 10.0;
  inputs.local_collision_receive_s = 10.0;
  inputs.local_collision_sequence = 1;
  ++inputs.odom_generation;
  ++inputs.tf_generation;
  ++inputs.localization_health_generation;
  ++inputs.driver_control_generation;
  state = gate.evaluate(inputs);
  require(state.ready,
          "fresh authoritative collision and required motion inputs must admit SCAN without cloud");

  inputs.cloud_stamp_s = 9.0;
  inputs.cloud_generation = 1;
  state = gate.evaluate(inputs);
  require(state.ready,
          "stale optional registered cloud must not block fresh authoritative SCAN collision");

  inputs.local_collision_complete = true;
  inputs.local_collision_stamp_s = 9.0;
  inputs.local_collision_receive_s = 9.0;
  state = gate.evaluate(inputs);
  require(!state.ready && state.reason == "collision_stale",
          "SCAN must reject a stale collision snapshot");
  require(lingtu::nav::endpoint::manualModeMayBypassInputGate(state),
          "manual escape must remain available while SCAN collision input is stale");

  inputs.local_collision_stamp_s = 10.0;
  inputs.local_collision_receive_s = 10.0;
  ++inputs.local_collision_sequence;
  ++inputs.odom_generation;
  ++inputs.tf_generation;
  ++inputs.localization_health_generation;
  ++inputs.driver_control_generation;
  state = gate.evaluate(inputs);
  require(state.ready, "complete fresh Mapd collision input must open the SCAN gate");
}

void testLocalCollisionHoldDoesNotMaskPlanningInputs() {
  lingtu::nav::endpoint::InputGateConfig cfg;
  cfg.require_local_collision = true;
  cfg.require_localization_health = true;
  for (int collision_case = 0; collision_case < 4; ++collision_case) {
    auto inputs = input(10.0, 10.0, 10.0, 10.0, false, 1);
    inputs.local_collision_stamp_s = collision_case == 0 ? 0.0 :
                                      collision_case == 1 ? 11.0 :
                                      collision_case == 2 ? 8.5 : 10.0;
    inputs.local_collision_complete = collision_case != 3;
    inputs.local_collision_sequence = 1;
    inputs.localization_health_stamp_s = 10.0;
    inputs.localization_health_generation = 1;
    inputs.localization_healthy = true;
    inputs.localization_state = "TRACKING";
    lingtu::nav::endpoint::InputGate gate(cfg);
    auto state = gate.evaluate(inputs);
    if (collision_case == 1 || collision_case == 3) {
      require(state.ready,
              "fresh or clock-skewed collision geometry with healthy localization must be ready");
    } else {
      require(!state.ready && lingtu::nav::endpoint::localCollisionInputHold(state.reason),
              "healthy localization must leave a local collision hold eligible for global planning");
    }
    const auto collision_reason = state.reason;
    inputs.localization_healthy = false;
    inputs.localization_state = "LOST";
    state = gate.evaluate(inputs);
    require(state.reason == "localization_not_tracking",
            "local collision hold must not hide LOST localization from goal admission");
    inputs.localization_state = "TRACKING";
    require(gate.evaluate(inputs).reason == collision_reason,
            "soft health telemetry must not add an independent motion hold");
    inputs.localization_health_stamp_s = 0.0;
    require(gate.evaluate(inputs).reason == collision_reason,
            "missing auxiliary health must not mask actual collision readiness");
    inputs.localization_health_stamp_s = 9.0;
    require(gate.evaluate(inputs).reason == collision_reason,
            "stale auxiliary health must not mask actual collision readiness");
    inputs.localization_health_stamp_s = 11.0;
    require(gate.evaluate(inputs).reason == collision_reason,
            "future auxiliary health cannot overrule current position and collision evidence");
    inputs.localization_health_stamp_s = 10.0;
    inputs.localization_healthy = true;
    inputs.localization_reason = "ltlio_state_nonfinite";
    require(gate.evaluate(inputs).reason == "localization_catastrophic",
            "local collision hold must not hide catastrophic localization");
  }
}

void testTeleopAvoidRequiresFreshTraversabilityAndHealthyLocalization() {
  lingtu::nav::endpoint::InputGateConfig cfg;
  cfg.require_traversability = true;
  cfg.require_localization_health = true;
  cfg.traversability_max_age_s = 0.5;
  cfg.localization_health_max_age_s = 0.25;
  lingtu::nav::endpoint::InputGate gate(cfg);

  lingtu::nav::endpoint::InputSnapshot inputs;
  inputs.now_s = 10.0;
  inputs.odom_stamp_s = 9.9;
  inputs.tf_stamp_s = 9.9;
  inputs.cloud_stamp_s = 9.9;
  inputs.traversability_stamp_s = 9.8;
  inputs.localization_health_stamp_s = 9.9;
  inputs.odom_generation = 1;
  inputs.tf_generation = 1;
  inputs.cloud_generation = 1;
  inputs.traversability_generation = 1;
  inputs.localization_health_generation = 1;
  inputs.localization_healthy = true;
  require(gate.evaluate(inputs).ready, "fresh healthy teleop_avoid inputs must open the gate");

  inputs.traversability_stamp_s = 9.0;
  auto state = gate.evaluate(inputs);
  require(!state.ready && state.reason == "traversability_stale",
          "stale traversability must close the gate");

  inputs.traversability_stamp_s = 9.8;
  inputs.localization_healthy = false;
  state = gate.evaluate(inputs);
  require(state.ready, "soft localization health must not block otherwise valid motion inputs");
}

void testLocalizationStateAndCatastrophicReasonCloseTheGate() {
  lingtu::nav::endpoint::InputGateConfig cfg;
  cfg.require_odom = false;
  cfg.require_cloud = false;
  cfg.require_localization_health = true;

  lingtu::nav::endpoint::InputSnapshot inputs;
  inputs.now_s = 10.0;
  inputs.localization_health_stamp_s = 10.0;
  inputs.localization_health_generation = 1;
  inputs.localization_healthy = true;
  inputs.localization_state = "LOST";

  auto state = lingtu::nav::endpoint::InputGate(cfg).evaluate(inputs);
  require(!state.ready && state.reason == "localization_not_tracking",
          "a non-tracking localization state must close the gate even if a stale healthy flag says "
          "true");

  inputs.localization_state = "TRACKING";
  inputs.localization_reason = "ltlio_velocity_out_of_bounds";
  state = lingtu::nav::endpoint::InputGate(cfg).evaluate(inputs);
  require(!state.ready && state.reason == "localization_catastrophic",
          "a catastrophic LTLIO reason must override a TRACKING state");
}

void testSafetyInputsUseSourceTimestamps() {
  lingtu::nav::endpoint::InputGateConfig cfg;
  cfg.require_odom = false;
  cfg.require_cloud = false;
  cfg.require_traversability = true;
  cfg.require_localization_health = true;
  cfg.traversability_max_age_s = 0.5;
  cfg.localization_health_max_age_s = 0.5;

  lingtu::nav::endpoint::InputSnapshot inputs;
  inputs.now_s = 20.0;
  inputs.traversability_stamp_s = 20.1;
  inputs.localization_health_stamp_s = 20.0;
  inputs.localization_healthy = true;
  auto state = lingtu::nav::endpoint::InputGate(cfg).evaluate(inputs);
  require(state.ready, "a future source stamp is clock skew, not a stop condition");

  inputs.traversability_stamp_s = 20.0;
  inputs.localization_health_stamp_s = 20.1;
  state = lingtu::nav::endpoint::InputGate(cfg).evaluate(inputs);
  require(state.ready, "future auxiliary health is ignored while required motion inputs are valid");

  inputs.localization_health_stamp_s = 19.0;
  state = lingtu::nav::endpoint::InputGate(cfg).evaluate(inputs);
  require(state.ready, "expired auxiliary health must not block current valid motion inputs");
}

void testDriverTelemetryDoesNotGateMotion() {
  lingtu::nav::endpoint::InputGateConfig cfg;
  cfg.require_odom = false;
  cfg.require_cloud = false;
  cfg.driver_control_max_age_s = 0.35;
  lingtu::nav::endpoint::InputGate gate(cfg);
  lingtu::nav::endpoint::InputSnapshot inputs;
  inputs.now_s = 10.0;
  auto state = gate.evaluate(inputs);
  require(state.ready && !state.driver_control_fresh,
          "missing driver telemetry must not block planner inputs");
  inputs.driver_control_stamp_s = 9.0;
  state = gate.evaluate(inputs);
  require(state.ready && !state.driver_control_fresh,
          "stale driver telemetry must not block planner inputs");
  inputs.driver_control_stamp_s = 10.0;
  inputs.driver_control_ready = false;
  inputs.driver_control_reason = "transport_error:stop_timeout:code=3104";
  state = gate.evaluate(inputs);
  require(state.ready && state.driver_control_fresh && !state.driver_control_ready &&
              state.driver_control_reason == inputs.driver_control_reason,
          "driver errors must remain visible without becoming navigation permission");
}

void testSourceOrderIsIndependentOfReceiverWallClock() {
  using lingtu::nav::endpoint::classifySourceOrder;
  using lingtu::nav::endpoint::SourceStampDecision;

  require(classifySourceOrder(100.0, 100.1, 0.35) == SourceStampDecision::kAccept,
          "monotonic source timestamps must be accepted without a receiver wall-clock comparison");
  require(classifySourceOrder(100.0, 99.9, 0.35) == SourceStampDecision::kReject,
          "small DDS reordering must remain rejected");
  require(classifySourceOrder(100.95, 100.01, 0.35) == SourceStampDecision::kClockRebase,
          "a large source-clock rollback must open a new source epoch");
}

void testInputFreshnessUsesReceiverSteadyClock() {
  lingtu::nav::endpoint::InputGateConfig cfg;
  cfg.require_odom = true;
  cfg.require_cloud = true;
  cfg.require_traversability = true;
  cfg.require_localization_health = true;
  lingtu::nav::endpoint::InputGate gate(cfg);

  lingtu::nav::endpoint::InputSnapshot inputs;
  inputs.now_s = 1000.0;
  inputs.odom_stamp_s = 10.0;
  inputs.tf_stamp_s = 10.0;
  inputs.cloud_stamp_s = 10.0;
  inputs.traversability_stamp_s = 10.0;
  inputs.localization_health_stamp_s = 10.0;
  inputs.driver_control_stamp_s = 10.0;
  inputs.odom_receive_s = 999.95;
  inputs.tf_receive_s = 999.95;
  inputs.cloud_receive_s = 999.95;
  inputs.traversability_receive_s = 999.95;
  inputs.localization_health_receive_s = 999.95;
  inputs.driver_control_receive_s = 999.95;
  inputs.odom_generation = 1;
  inputs.tf_generation = 1;
  inputs.cloud_generation = 1;
  inputs.traversability_generation = 1;
  inputs.localization_health_generation = 1;
  inputs.driver_control_generation = 1;
  inputs.localization_healthy = true;
  inputs.localization_state = "TRACKING";
  inputs.driver_control_ready = true;

  const auto state = gate.evaluate(inputs);
  require(state.ready,
          "fresh local DDS receipts must keep the motion gate open despite producer clock offset");
  require(std::abs(state.odom_age_s - 0.05) < 1e-9 && std::abs(state.cloud_age_s - 0.05) < 1e-9,
          "reported input ages must use receiver steady-clock receipt time");
}

void testLocalizationHealthJsonCarriesSourceStateAndStamp() {
  const auto sample = lingtu::nav::endpoint::decodeLocalizationHealth(
      R"({"state":"TRACKING","confidence":0.98,"ts":42.125})");
  require(sample.valid, "valid localization health JSON must decode");
  require(sample.healthy, "TRACKING localization must be healthy");
  require(sample.state == "TRACKING", "health state must be preserved");
  require(std::abs(sample.stamp_s - 42.125) < 1e-12, "health source timestamp must decode");

  const auto catastrophic = lingtu::nav::endpoint::decodeLocalizationHealth(
      R"({"state":"TRACKING","reason":"ltlio_state_nonfinite","ts":42.126})");
  require(catastrophic.valid, "catastrophic health JSON must still decode");
  require(!catastrophic.healthy, "catastrophic reason must override TRACKING health");
  require(catastrophic.reason == "ltlio_state_nonfinite", "health reason must be preserved");

  const auto missing_stamp =
      lingtu::nav::endpoint::decodeLocalizationHealth(R"({"state":"TRACKING"})");
  require(!missing_stamp.valid, "health without a source timestamp must be rejected");

  const auto nested_stamp_only = lingtu::nav::endpoint::decodeLocalizationHealth(
      R"({"state":"TRACKING","map_odom_tf":{"valid":true,"ts":42.125}})");
  require(!nested_stamp_only.valid,
          "a nested transform timestamp must not masquerade as the health source timestamp");
}

}  // namespace

int main() {
  try {
  testValidInputsAreReadyWithoutGenerationRecovery();
  testAuxiliaryHealthOnlyBlocksCurrentHardLocalizationFailure();
  testFreshCloudResumesWithoutRecoveryWait();
  testMapFrameOdometryDoesNotRequireMapOdomTf();
  testFutureStampsDoNotCloseTheGate();
  testCloudCanBeOptional();
  testOdometryAndCloudCanBeOptionalForPureTeleop();
  testScanRequiresFreshLocalCollisionGeometry();
  testLocalCollisionHoldDoesNotMaskPlanningInputs();
  testTeleopAvoidRequiresFreshTraversabilityAndHealthyLocalization();
  testLocalizationStateAndCatastrophicReasonCloseTheGate();
  testSafetyInputsUseSourceTimestamps();
  testDriverTelemetryDoesNotGateMotion();
  testSourceOrderIsIndependentOfReceiverWallClock();
  testInputFreshnessUsesReceiverSteadyClock();
  testLocalizationHealthJsonCarriesSourceStateAndStamp();
  std::cout << "test_input_gate passed\n";
  return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
