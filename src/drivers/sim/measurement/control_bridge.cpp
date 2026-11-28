#include "drivers/sim/measurement/control_bridge.h"

#include "message/generated/enums.hpp"
#include "message/generated/topics.hpp"
#include "transport/zenoh/bus.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <optional>
#include <stdexcept>
#include <string>

namespace {
thread_local char last_error[1024]{};
void error(const char* message) noexcept {
  std::snprintf(last_error, sizeof(last_error), "%s", message);
}
void require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}
std::size_t text_size(const char* value, std::size_t capacity, bool nonempty) {
  require(value != nullptr, "sensor control string is null");
  std::size_t size = 0;
  while (size < capacity && value[size] != '\0') ++size;
  require(size < capacity && (!nonempty || size > 0),
          "sensor control string exceeds bounds or required identity is empty");
  return size;
}
template <std::size_t N> void copy_text(char (&out)[N], const std::string& value, bool nonempty = false) {
  const auto size = text_size(value.c_str(), N, nonempty);
  require(size == value.size(), "sensor control string contains embedded NUL");
  std::memcpy(out, value.c_str(), size + 1);
}
template <typename T> void validate_ids(const T& value) {
  text_size(value.request_id, LT_SENSOR_CONTROL_ID_CAP, true);
  text_size(value.product_session_id, LT_SENSOR_CONTROL_ID_CAP, true);
  text_size(value.session_id, LT_SENSOR_CONTROL_ID_CAP, true);
  text_size(value.sensor_id, LT_SENSOR_CONTROL_ID_CAP, true);
}
void validate(const lt_sensor_control_request& value) {
  validate_ids(value);
  text_size(value.noise_unit, LT_SENSOR_CONTROL_UNIT_CAP, false);
  require(value.operation >= static_cast<int32_t>(lingtu::message::SensorControlKind::kQuery) &&
          value.operation <= static_cast<int32_t>(lingtu::message::SensorControlKind::kSetGimbal),
          "invalid sensor control operation");
  require(value.enabled == 0 || value.enabled == 1, "sensor control enabled must be 0 or 1");
  require(std::isfinite(value.deadline_s) && value.deadline_s >= 0 &&
          std::isfinite(value.rate_hz) && value.rate_hz >= 0 &&
          std::isfinite(value.noise_stddev) && value.noise_stddev >= 0 &&
          std::isfinite(value.pan_deg) && std::isfinite(value.tilt_deg),
          "sensor control numeric fields must be finite; deadline/rate/stddev must be nonnegative");
}
void validate(const lt_sensor_control_result& value) {
  validate_ids(value);
  text_size(value.reason, LT_SENSOR_CONTROL_REASON_CAP, false);
  text_size(value.settings_json, LT_SENSOR_CONTROL_SETTINGS_CAP, false);
  require(value.applied == 0 || value.applied == 1, "sensor control applied must be 0 or 1");
}

lt_sensor_control_request decode(const lingtu::msg::SensorControlRequest& value) {
  lt_sensor_control_request out{};
  copy_text(out.request_id, value.request_id, true);
  copy_text(out.product_session_id, value.product_session_id, true);
  copy_text(out.session_id, value.session_id, true);
  copy_text(out.sensor_id, value.sensor_id, true);
  out.model_generation = value.model_generation;
  out.reset_generation = value.reset_generation;
  out.deadline_s = value.deadline_s;
  out.operation = value.operation;
  out.enabled = value.enabled ? 1 : 0;
  out.rate_hz = value.rate_hz;
  out.noise_stddev = value.noise_stddev;
  out.noise_seed = value.noise_seed;
  copy_text(out.noise_unit, value.noise_unit);
  out.pan_deg = value.pan_deg;
  out.tilt_deg = value.tilt_deg;
  validate(out);
  return out;
}
lt_sensor_control_result decode(const lingtu::msg::SensorControlResult& value) {
  lt_sensor_control_result out{};
  copy_text(out.request_id, value.request_id, true);
  copy_text(out.product_session_id, value.product_session_id, true);
  copy_text(out.session_id, value.session_id, true);
  copy_text(out.sensor_id, value.sensor_id, true);
  out.model_generation = value.model_generation;
  out.reset_generation = value.reset_generation;
  out.applied_sim_time_ns = value.applied_sim_time_ns;
  out.applied = value.applied ? 1 : 0;
  copy_text(out.reason, value.reason);
  copy_text(out.settings_json, value.settings_json);
  validate(out);
  return out;
}
lingtu::msg::SensorControlRequest encode(const lt_sensor_control_request& value) {
  lingtu::msg::SensorControlRequest out{};
  out.request_id = value.request_id;
  out.product_session_id = value.product_session_id;
  out.session_id = value.session_id;
  out.sensor_id = value.sensor_id;
  out.model_generation = value.model_generation;
  out.reset_generation = value.reset_generation;
  out.deadline_s = value.deadline_s;
  out.operation = value.operation;
  out.enabled = value.enabled != 0;
  out.rate_hz = value.rate_hz;
  out.noise_stddev = value.noise_stddev;
  out.noise_seed = value.noise_seed;
  out.noise_unit = value.noise_unit;
  out.pan_deg = value.pan_deg;
  out.tilt_deg = value.tilt_deg;
  return out;
}
lingtu::msg::SensorControlResult encode(const lt_sensor_control_result& value) {
  lingtu::msg::SensorControlResult out{};
  out.request_id = value.request_id;
  out.product_session_id = value.product_session_id;
  out.session_id = value.session_id;
  out.sensor_id = value.sensor_id;
  out.model_generation = value.model_generation;
  out.reset_generation = value.reset_generation;
  out.applied_sim_time_ns = value.applied_sim_time_ns;
  out.applied = value.applied != 0;
  out.reason = value.reason;
  out.settings_json = value.settings_json;
  return out;
}

class ControlBridge final {
 public:
  ControlBridge(int domain, const char* product, const char* source, int owner_mode)
      : product_(product, text_size(product, LT_SENSOR_CONTROL_ID_CAP, true)),
        source_(source, text_size(source, LT_SENSOR_CONTROL_ID_CAP, true)),
        owner_(owner_mode == 1) {
    require(domain >= 0, "sensor control domain must be nonnegative");
    require(owner_mode == 0 || owner_mode == 1, "sensor control owner_mode must be 0 or 1");
    session_.emplace(domain);
    if (owner_) {
      req_sub_.emplace(*session_, lingtu::message::kSensorControlRequest);
      res_pub_.emplace(*session_, lingtu::message::kSensorControlResult);
    } else {
      req_pub_.emplace(*session_, lingtu::message::kSensorControlRequest);
      res_sub_.emplace(*session_, lingtu::message::kSensorControlResult);
    }
  }

  int take_request(lt_sensor_control_request& out) {
    mode(true);
    for (unsigned i = 0; i < 32; ++i) {
      auto sample = req_sub_->take();
      if (!sample) return 0;
      if (!bound(sample->value.product_session_id, sample->value.session_id)) continue;
      out = decode(sample->value);
      return 1;
    }
    return 0;
  }

  int take_result(lt_sensor_control_result& out) {
    mode(false);
    for (unsigned i = 0; i < 32; ++i) {
      auto sample = res_sub_->take();
      if (!sample) return 0;
      if (!bound(sample->value.product_session_id, sample->value.session_id)) continue;
      out = decode(sample->value);
      return 1;
    }
    return 0;
  }

  int write_request(const lt_sensor_control_request& value) {
    mode(false);
    validate(value);
    require(bound_c(value.product_session_id, value.session_id),
            "sensor control message does not match bound product/source");
    if (!req_pub_->publish(encode(value))) {
      throw std::runtime_error("publish(sensor control request): " +
                               lingtu::zenoh_bus::last_error());
    }
    return 0;
  }

  int write_result(const lt_sensor_control_result& value) {
    mode(true);
    validate(value);
    require(bound_c(value.product_session_id, value.session_id),
            "sensor control message does not match bound product/source");
    if (!res_pub_->publish(encode(value))) {
      throw std::runtime_error("publish(sensor control result): " +
                               lingtu::zenoh_bus::last_error());
    }
    return 0;
  }

 private:
  void mode(bool owner) const {
    require(owner_ == owner, "sensor control operation is unavailable in this owner_mode");
  }
  bool bound(const std::string& product, const std::string& source) const {
    return product == product_ && source == source_;
  }
  bool bound_c(const char* product, const char* source) const {
    return product && source &&
           std::strncmp(product_.c_str(), product, LT_SENSOR_CONTROL_ID_CAP) == 0 &&
           std::strncmp(source_.c_str(), source, LT_SENSOR_CONTROL_ID_CAP) == 0;
  }

  std::string product_, source_;
  bool owner_;
  std::optional<lingtu::zenoh_bus::Session> session_;
  std::optional<lingtu::zenoh_bus::Subscriber<lingtu::msg::SensorControlRequest>> req_sub_;
  std::optional<lingtu::zenoh_bus::Publisher<lingtu::msg::SensorControlRequest>> req_pub_;
  std::optional<lingtu::zenoh_bus::Subscriber<lingtu::msg::SensorControlResult>> res_sub_;
  std::optional<lingtu::zenoh_bus::Publisher<lingtu::msg::SensorControlResult>> res_pub_;
};

template <typename F> int call(void* handle, const void* value, F operation) noexcept {
  error("");
  try {
    require(handle && value, "invalid sensor control arguments");
    return operation(*static_cast<ControlBridge*>(handle));
  } catch (const std::exception& e) { error(e.what()); }
  catch (...) { error("unknown sensor control transport error"); }
  return -1;
}
}  // namespace

extern "C" void* lt_sensor_control_create(int domain, const char* product, const char* source, int owner_mode) {
  error("");
  try { return new ControlBridge(domain, product, source, owner_mode); }
  catch (const std::exception& e) { error(e.what()); }
  catch (...) { error("unknown sensor control create error"); }
  return nullptr;
}
extern "C" void lt_sensor_control_destroy(void* handle) { delete static_cast<ControlBridge*>(handle); }
extern "C" int lt_sensor_control_take_request(void* handle, lt_sensor_control_request* request) {
  return call(handle, request, [&](ControlBridge& bridge) { return bridge.take_request(*request); });
}
extern "C" int lt_sensor_control_take_result(void* handle, lt_sensor_control_result* result) {
  return call(handle, result, [&](ControlBridge& bridge) { return bridge.take_result(*result); });
}
extern "C" int lt_sensor_control_write_request(void* handle, const lt_sensor_control_request* request) {
  return call(handle, request, [&](ControlBridge& bridge) { return bridge.write_request(*request); });
}
extern "C" int lt_sensor_control_write_result(void* handle, const lt_sensor_control_result* result) {
  return call(handle, result, [&](ControlBridge& bridge) { return bridge.write_result(*result); });
}
extern "C" const char* lt_sensor_control_last_error(void) { return last_error; }
