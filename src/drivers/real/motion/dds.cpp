#include "dds.hpp"

#include "message/generated/cdr_messages.hpp"
#include "message/generated/topics.hpp"
#include "message/protocol/navigation.hpp"
#include "transport/zenoh/bus.hpp"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <fstream>
#include <stdexcept>
#include <string>

namespace lingtu::driver {
namespace {

void fillHeader(lingtu::msg::Header& header, double stamp_s, const char* frame_id) {
  if (!std::isfinite(stamp_s) || stamp_s <= 0.0) {
    stamp_s = 0.0;
  }
  header.stamp.sec = static_cast<std::int32_t>(stamp_s);
  header.stamp.nanosec = static_cast<std::uint32_t>(
      (stamp_s - static_cast<double>(header.stamp.sec)) * 1e9);
  header.frame_id = frame_id ? frame_id : "";
}

std::string readHostBootId() {
  if (const char* configured = std::getenv("LINGTU_HOST_BOOT_ID")) {
    if (*configured != '\0') {
      return std::string(configured);
    }
  }
  std::ifstream input("/proc/sys/kernel/random/boot_id");
  std::string value;
  std::getline(input, value);
  if (value.empty()) {
    throw std::runtime_error("failed to read Linux host boot id");
  }
  return value;
}

std::uint64_t boottimeNanoseconds() {
  timespec value{};
  if (clock_gettime(CLOCK_BOOTTIME, &value) != 0) {
    throw std::runtime_error("clock_gettime(CLOCK_BOOTTIME) failed");
  }
  return static_cast<std::uint64_t>(value.tv_sec) * 1000000000ULL +
         static_cast<std::uint64_t>(value.tv_nsec);
}

}  // namespace

struct DdsReader::Impl {
  explicit Impl(int domain_id)
      : host_boot_id(readHostBootId()),
        session(domain_id),
        reader(session, lingtu::message::kNavCmdVel),
        control_state_writer(session, lingtu::message::kDriverControlState),
        profile_reader(session, lingtu::message::kMotionProfileRequest),
        profile_writer(session, lingtu::message::kMotionProfileState),
        posture_reader(session, lingtu::message::kMotionPostureRequest),
        posture_writer(session, lingtu::message::kMotionPostureAck),
        external_reader(session, lingtu::message::kExternalCommand),
        external_writer(session, lingtu::message::kExternalControlState),
        joint_state_writer(session, lingtu::message::kRobotJointStates) {}

  std::string host_boot_id;
  lingtu::zenoh_bus::Session session;
  lingtu::zenoh_bus::Subscriber<lingtu::msg::FinalVelocityCommand> reader;
  lingtu::zenoh_bus::Publisher<lingtu::msg::DriverControlState> control_state_writer;
  lingtu::zenoh_bus::Subscriber<lingtu::msg::MotionProfileRequest> profile_reader;
  lingtu::zenoh_bus::Publisher<lingtu::msg::MotionProfileState> profile_writer;
  lingtu::zenoh_bus::Subscriber<lingtu::msg::MotionPostureRequest> posture_reader;
  lingtu::zenoh_bus::Publisher<lingtu::msg::MotionPostureAck> posture_writer;
  lingtu::zenoh_bus::Subscriber<lingtu::msg::ExternalCommand> external_reader;
  lingtu::zenoh_bus::Publisher<lingtu::msg::ExternalControlState> external_writer;
  lingtu::zenoh_bus::Publisher<lingtu::msg::JointState> joint_state_writer;
};

DdsReader::DdsReader(int domain_id) : impl_(std::make_unique<Impl>(domain_id)) {}
DdsReader::~DdsReader() = default;

std::optional<message::PostureRequest> DdsReader::takePostureRequest() {
  const auto samples = impl_->posture_reader.take_all(8U);
  std::optional<message::PostureRequest> latest;
  const bool one_writer = impl_->posture_reader.matched_publishers() == 1U;
  const auto now_ns = boottimeNanoseconds();
  for (const auto& sample : samples) {
    if (!one_writer) continue;
    const auto& msg = sample.value;
    if (impl_->host_boot_id != msg.host_boot_id ||
        msg.source_boottime_ns > now_ns || now_ns - msg.source_boottime_ns > 1000000000ULL ||
        msg.producer_boot_id.empty() || msg.client_id.empty() || msg.request_id.empty()) {
      continue;
    }
    latest = message::PostureRequest{
        msg.producer_boot_id, msg.client_id, msg.request_id,
        msg.action, msg.phase, msg.profile_name, msg.external_session_id};
  }
  return latest;
}

bool DdsReader::writePostureAck(const message::PostureAck& ack, double stamp_s) {
  lingtu::msg::MotionPostureAck msg{};
  fillHeader(msg.header, stamp_s, "body");
  msg.producer_boot_id = ack.request.producer_boot_id;
  msg.client_id = ack.request.client_id;
  msg.request_id = ack.request.request_id;
  msg.action = ack.request.action;
  msg.phase = ack.request.phase;
  msg.profile_name = ack.request.profile_name;
  msg.external_session_id = ack.request.external_session_id;
  msg.final_result = ack.final_result;
  msg.accepted = ack.accepted;
  msg.reason = ack.reason;
  return impl_->posture_writer.publish(msg);
}

DdsReader::ExternalRead DdsReader::takeExternal() {
  ExternalRead result;
  const auto samples = impl_->external_reader.take_all(32U);
  const bool one_writer = impl_->external_reader.matched_publishers() == 1U;
  const auto now = boottimeNanoseconds();
  for (const auto& sample : samples) {
    if (!one_writer) continue;
    const auto& msg = sample.value;
    if (impl_->host_boot_id != msg.host_boot_id || msg.session_id.empty() ||
        msg.source_boottime_ns > now || now - msg.source_boottime_ns > 300000000ULL) {
      continue;
    }
    if (msg.heartbeat) {
      result.heartbeat_session = msg.session_id;
      continue;
    }
    message::ExternalFrame frame;
    frame.session_id = msg.session_id;
    frame.sequence = msg.frame_sequence;
    frame.input_window = msg.input_window;
    for (std::size_t joint = 0; joint < frame.joints.size(); ++joint) {
      const auto& source = msg.joints[joint];
      frame.joints[joint] = {source.q, source.dq, source.kp, source.kd, source.tau};
    }
    result.frame = std::move(frame);
  }
  return result;
}

bool DdsReader::writeExternalState(const message::ExternalState& state, double stamp_s) {
  lingtu::msg::ExternalControlState msg{};
  fillHeader(msg.header, stamp_s, "body");
  msg.session_id = state.session_id;
  msg.selected = state.selected;
  msg.active = state.active;
  msg.motors_enabled = state.motors_enabled;
  msg.last_sequence = state.last_sequence;
  msg.reason = state.reason;
  msg.input_window = state.input_window;
  msg.joint_count = state.joint_count;
  msg.fresh = state.fresh;
  msg.motor_disable_confirmed = state.motor_disable_confirmed;
  return impl_->external_writer.publish(msg);
}

std::optional<ProfileRequest> DdsReader::takeProfileRequest(double wall_s) {
  const auto samples = impl_->profile_reader.take_all(8U);
  std::optional<ProfileRequest> latest;
  const bool one_writer = impl_->profile_reader.matched_publishers() == 1U;
  for (const auto& sample : samples) {
    if (!one_writer) continue;
    const auto& msg = sample.value;
    const double stamp = static_cast<double>(msg.header.stamp.sec) +
                         static_cast<double>(msg.header.stamp.nanosec) * 1e-9;
    if (wall_s - stamp < -0.5 || wall_s - stamp > 1.0) continue;
    latest = ProfileRequest{msg.task_id, msg.requirement};
  }
  return latest;
}

bool DdsReader::writeProfileState(const ProfileStatus& state, double stamp_s) {
  lingtu::msg::MotionProfileState msg{};
  fillHeader(msg.header, stamp_s, "body");
  msg.task_id = state.task_id;
  msg.requirement = state.requirement;
  msg.phase = state.phase;
  msg.requested_profile = state.requested_profile;
  msg.active_profile = state.active_profile;
  msg.reason = state.reason;
  return impl_->profile_writer.publish(msg);
}

const std::string& DdsReader::hostBootId() const noexcept {
  return impl_->host_boot_id;
}

std::uint32_t DdsReader::matchedCommandWriters() const {
  return impl_->reader.matched_publishers();
}

ReadResult DdsReader::takeLatest() {
  ReadResult result;
  const auto samples = impl_->reader.take_all(8U);
  for (const auto& sample : samples) {
    const auto& msg = sample.value;
    TwistSample latest;
    latest.host_boot_id = msg.host_boot_id;
    latest.producer_boot_id = msg.producer_boot_id;
    latest.source_boottime_ns = msg.source_boottime_ns;
    latest.received_at = Clock::now();
    latest.receive_boottime_ns = boottimeNanoseconds();
    latest.vx = msg.twist.linear.x;
    latest.vy = msg.twist.linear.y;
    latest.wz = msg.twist.angular.z;
    result.latest = std::move(latest);
    ++result.valid_samples;
  }
  return result;
}

bool DdsReader::writeControlState(
    const ControlState& state,
    bool zero_output,
    double stamp_s) {
  lingtu::msg::DriverControlState msg{};
  fillHeader(msg.header, stamp_s, "body");
  msg.connected = state.connected;
  msg.ready = state.ready;
  msg.motors_enabled = state.motors_enabled;
  msg.critical_fault = state.critical_fault;
  msg.control_assured = state.control_assured;
  msg.lease_valid = state.lease_valid;
  msg.lease_remaining_ms = state.lease_remaining_ms;
  msg.accepted_sequence = state.accepted_sequence;
  msg.zero_output = zero_output;
  msg.fsm = state.fsm;
  msg.owner = state.owner;
  msg.owner_id = state.owner_id;
  msg.reason = state.reason;
  return impl_->control_state_writer.publish(msg);
}

bool DdsReader::writeJointState(const JointState& state) {
  lingtu::msg::JointState msg{};
  fillHeader(msg.header, state.stamp_s, "body");
  msg.robot_model = state.robot_model;
  msg.names = state.names;
  msg.position = state.position;
  msg.velocity = state.velocity;
  msg.effort = state.effort;
  return impl_->joint_state_writer.publish(msg);
}

}  // namespace lingtu::driver
