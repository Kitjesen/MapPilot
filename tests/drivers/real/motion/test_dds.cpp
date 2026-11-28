#include <chrono>
#include <cstdio>
#include <ctime>
#include <stdexcept>
#include <string>
#include <thread>

#include "dds.hpp"
#include "message/generated/cdr_messages.hpp"
#include "message/generated/topics.hpp"
#include "transport/zenoh/bus.hpp"

namespace {
void check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
}  // namespace

int main() {
  using namespace std::chrono_literals;
  try {
    check(lingtu::message::kNavCmdVel.qos_profile == lingtu::dds::QosProfile::FinalVelocityCommand,
          "velocity topic must keep FinalVelocityCommand profile");
    check(lingtu::message::kNavCommandRequest.qos_profile == lingtu::dds::QosProfile::CommandRequest,
          "task requests must keep CommandRequest profile");
    check(lingtu::message::kMapsLocalCollision.qos_profile == lingtu::dds::QosProfile::LocalRiskGrid,
          "local collision topic must keep LocalRiskGrid profile");

    constexpr int domain = 94;
    lingtu::zenoh_bus::Session session(domain);
    lingtu::zenoh_bus::Subscriber<lingtu::msg::DriverControlState> control(
        session, lingtu::message::kDriverControlState);
    lingtu::zenoh_bus::Subscriber<lingtu::msg::NavigationCommandRequest> commands(
        session, lingtu::message::kNavCommandRequest);

    lingtu::driver::DdsReader driver(domain);
    for (const bool ready : {false, true}) {
      lingtu::driver::ControlState state;
      state.connected = ready;
      state.ready = ready;
      state.motors_enabled = true;
      state.control_assured = ready;
      state.reason = ready ? "ready" : "rpc_timeout:code=3104";
      bool observed = false;
      for (int attempt = 0; attempt < 100 && !observed; ++attempt) {
        check(driver.writeControlState(state, false, 123.0), "status write failed");
        std::this_thread::sleep_for(10ms);
        if (const auto sample = control.take()) {
          observed = sample->value.ready == ready && sample->value.reason == state.reason;
        }
        check(commands.matched_publishers() == 0U,
              "driver must report control loss without publishing task commands");
      }
      check(observed, "driver fault/recovery state did not arrive");
    }

    lingtu::zenoh_bus::Publisher<lingtu::msg::FinalVelocityCommand> writer(
        session, lingtu::message::kNavCmdVel);
    for (int attempt = 0; attempt < 200 && driver.matchedCommandWriters() == 0U; ++attempt) {
      std::this_thread::sleep_for(10ms);
    }
    check(driver.matchedCommandWriters() == 1U, "velocity endpoints did not match");

    // Publishing continues while the driver does not consume the stream.
    for (std::uint64_t sequence = 1; sequence <= 40; ++sequence) {
      timespec now{};
      check(clock_gettime(CLOCK_BOOTTIME, &now) == 0, "boottime read failed");
      lingtu::msg::FinalVelocityCommand value{};
      value.host_boot_id = driver.hostBootId();
      value.producer_boot_id = "test-nav";
      value.output_seq = sequence;
      value.source_boottime_ns =
          static_cast<std::uint64_t>(now.tv_sec) * 1000000000ULL + now.tv_nsec;
      value.twist.linear.x = sequence == 40 ? 0.0 : 0.3;
      check(writer.publish(value), "velocity stream publication failed");
      std::this_thread::sleep_for(1ms);
    }
    std::this_thread::sleep_for(25ms);
    const auto latest = driver.takeLatest();
    check(latest.valid_samples == 1U && latest.latest && latest.latest->vx == 0.0,
          "slow consumption replayed old motion instead of the latest zero");
    check(latest.latest->received_at != lingtu::driver::TimePoint{},
          "reception must capture the local steady time for command expiry");
    check(!driver.takeLatest().latest, "old velocities remained queued behind the latest value");
    std::puts("Driver status delivered over Zenoh; velocity stream retained only the latest zero");
    return 0;
  } catch (const std::exception& error) {
    std::fprintf(stderr, "test_driver_dds: %s\n", error.what());
    return 1;
  }
}
