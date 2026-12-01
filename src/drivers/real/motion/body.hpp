#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include "message/protocol/external.hpp"

#include "core.hpp"

namespace lingtu::driver {

inline constexpr char kDriverMotionPrincipal[] = "lingtu-driver@robot";

enum class BodyAction {
  Stand,
  Sit,
  Recover,
  Damp,
};

enum class Posture {
  Unknown,
  Standing,
  Sitting,
  Lying,
  Damping,
  Recovering,
  Transitioning,
};

struct Capabilities {
  bool stand{false};
  bool sit{false};
  bool recover{false};
  bool damp{false};
  bool motor_power{false};
  bool external_control{false};
  bool control_lease{false};

  bool supports(BodyAction action) const noexcept {
    switch (action) {
      case BodyAction::Stand:
        return stand;
      case BodyAction::Sit:
        return sit;
      case BodyAction::Recover:
        return recover;
      case BodyAction::Damp:
        return damp;
    }
    return false;
  }
};

struct BodyState {
  bool fresh{false};
  Clock::time_point observed_at{};
  Posture posture{Posture::Unknown};
  Velocity velocity;
  bool velocity_available{false};
  std::array<double, 3> odometry_position_m{};
  bool odometry_position_available{false};
  double height_m{0.0};
  bool height_available{false};
};

struct HealthState {
  bool fresh{false};
  bool healthy{false};
  std::uint32_t fault_code{0};
  std::string reason{"unknown"};
};

struct JointState {
  double stamp_s{0.0};
  std::string robot_model;
  std::vector<std::string> names;
  std::vector<double> position;
  std::vector<double> velocity;
  std::vector<double> effort;
};

struct ControlState {
  bool connected{false};
  bool ready{false};
  bool motors_enabled{false};
  bool critical_fault{false};
  bool control_assured{false};
  bool lease_valid{false};
  std::uint32_t lease_remaining_ms{0};
  std::uint64_t accepted_sequence{0};
  bool initial_zero_acknowledged{false};
  std::string fsm{"unknown"};
  std::string reason{"not_connected"};
  std::string owner{"none"};
  std::string owner_id;
};

struct AdapterDiagnostics {
  std::string name;
  std::string protocol;
  std::string target;
  std::string control_owner{"none"};
  std::string control_owner_id;
  bool state_code_available{false};
  std::uint32_t state_code{0};
};

struct Result {
  bool ok{false};
  // Vendor-call outcome; asynchronous body-state freshness is a separate readiness condition.
  bool transport_ok{false};
  bool accepted{false};
  ControlState state;
  std::string error;
  unsigned calls{1};
  bool stop_confirmed{false};

  bool confirmsStop() const noexcept {
    return ok && transport_ok && accepted && stop_confirmed && !state.ready &&
           !state.control_assured && !state.lease_valid;
  }
};

struct ProfileState {
  bool supported{false};
  bool fresh{false};
  bool grounded{false};
  bool requires_grounded{false};
  std::string current;
  std::vector<std::string> available;
  std::string reason{"profile_unsupported"};
  bool requires_disabled{false};
  std::optional<bool> motors_enabled;
  bool control_free{false};
  bool critical_fault{false};
};

class Body {
 public:
  virtual ~Body() = default;

  virtual Result refresh() = 0;
  virtual Result move(const Velocity &velocity) = 0;
  // A successful stop has one meaning for every adapter: the vendor endpoint
  // acknowledged its stop/zero command and this Body invalidated local motion
  // readiness. Callers must use Result::confirmsStop(), not transport success.
  virtual Result stop() noexcept = 0;
  virtual Result act(BodyAction action) = 0;
  virtual Result motorPower(bool) {
    Result result;
    result.calls = 0;
    result.error = "motor_power_unsupported";
    result.state.reason = result.error;
    return result;
  }
  virtual Result inspectControl() {
    Result result;
    result.calls = 0;
    result.error = "control_inspection_unsupported";
    result.state.reason = result.error;
    return result;
  }
  virtual Capabilities capabilities() const noexcept = 0;
  virtual BodyState state() const = 0;
  virtual std::optional<JointState> jointState() const { return std::nullopt; }
  virtual HealthState health() const = 0;
  virtual AdapterDiagnostics diagnostics() const = 0;
  virtual ProfileState readProfile() { return {}; }
  virtual message::ExternalState externalState() const { return {}; }
  virtual bool externalSelected() const { return false; }
  virtual Result enterExternal(const std::string &) { return externalUnsupported(); }
  virtual Result enableExternal() { return externalUnsupported(); }
  virtual Result exitExternal() { return externalUnsupported(); }
  virtual Result externalHeartbeat() { return externalUnsupported(); }
  virtual Result externalFrame(const message::ExternalFrame &) { return externalUnsupported(); }
  virtual Result switchProfile(const std::string &) {
    Result result;
    result.calls = 0;
    result.error = "profile_unsupported";
    result.state.reason = result.error;
    return result;
  }

 private:
  static Result externalUnsupported() {
    Result result;
    result.calls = 0;
    result.error = "external_control_unsupported";
    result.state.reason = result.error;
    return result;
  }
};

inline const char *bodyActionName(BodyAction action) noexcept {
  switch (action) {
    case BodyAction::Stand:
      return "stand";
    case BodyAction::Sit:
      return "sit";
    case BodyAction::Recover:
      return "recover";
    case BodyAction::Damp:
      return "damp";
  }
  return "unknown";
}

inline const char *postureName(Posture posture) noexcept {
  switch (posture) {
    case Posture::Standing:
      return "standing";
    case Posture::Sitting:
      return "sitting";
    case Posture::Lying:
      return "lying";
    case Posture::Damping:
      return "damping";
    case Posture::Recovering:
      return "recovering";
    case Posture::Transitioning:
      return "transitioning";
    case Posture::Unknown:
      return "unknown";
  }
  return "unknown";
}

struct Config;
std::unique_ptr<Body> makeBody(const Config &config);

}  // namespace lingtu::driver
