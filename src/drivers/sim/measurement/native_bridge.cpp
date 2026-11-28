#include "drivers/sim/measurement/native_bridge.h"

#include "measurement_protocol.hpp"
#include "message/generated/topics.hpp"
#include "transport/zenoh/bus.hpp"

#include <cstdio>
#include <cstring>
#include <exception>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
namespace a = lingtu::sim::dds_adapter;
thread_local char last_error[1024]{};
void error(const char* message) noexcept {
  std::snprintf(last_error, sizeof(last_error), "%s", message);
}
void require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}
std::size_t text_size(const char* value, std::size_t maximum) {
  require(value != nullptr, "measurement string is null");
  std::size_t size = 0;
  while (size <= maximum && value[size] != '\0') ++size;
  require(size > 0 && size <= maximum, "measurement string exceeds bounds or is empty");
  return size;
}
std::size_t text_size(const std::string& value, std::size_t maximum) {
  require(!value.empty() && value.size() <= maximum, "measurement string exceeds bounds or is empty");
  return value.size();
}

template <typename T> void array_size(const std::vector<T>& values, std::uint64_t count) {
  require(values.size() == count, "measurement DDS array size/shape mismatch");
}

// Preflight all variable-sized fields before copying any array/string payload.
template <typename Message> a::MeasurementRecord record(
    const Message& m, a::MeasurementModality modality, std::uint32_t rows,
    std::uint32_t columns, std::uint32_t rate, bool secondary) {
  require(rows > 0 && columns > 0, "measurement shape must be positive");
  const std::uint64_t n = static_cast<std::uint64_t>(rows) * columns;
  const std::uint64_t stride = secondary ? 9 : 5;
  require(n <= a::kMaxMeasurementPayloadBytes / stride, "measurement shape exceeds 32 MiB");
  const std::string* ids[] = {&m.identity.product_session_id, &m.identity.session_id,
                              &m.identity.instance_id, &m.sensor_id, &m.header.frame_id};
  std::size_t header = a::kMeasurementHeaderBytes;
  for (const auto* id : ids) header += text_size(*id, 255);
  const auto metadata = text_size(m.metadata_json, a::kMaxMeasurementMetadataBytes);
  require(header + metadata + n * stride <= a::kMaxMeasurementPayloadBytes,
          "measurement payload exceeds 32 MiB");
  require(m.header.stamp.sec >= 0 && m.header.stamp.nanosec < 1000000000U &&
          static_cast<std::uint64_t>(m.header.stamp.sec) * 1000000000ULL +
              m.header.stamp.nanosec == m.identity.sim_time_ns,
          "measurement header/source time mismatch");
  array_size(m.valid_mask, n);
  a::MeasurementRecord r;
  r.modality = modality;
  r.rows = rows;
  r.columns = columns;
  r.sample_rate_hz = rate;
  r.product_session_id = m.identity.product_session_id;
  r.session_id = m.identity.session_id;
  r.instance_id = m.identity.instance_id;
  r.sensor_id = m.sensor_id;
  r.frame_id = m.header.frame_id;
  r.model_generation = m.identity.model_generation;
  r.reset_generation = m.identity.reset_generation;
  r.sequence = m.identity.sample_sequence;
  r.sim_time_ns = m.identity.sim_time_ns;
  r.metadata_json = m.metadata_json;
  r.valid_mask = m.valid_mask;
  return r;
}
a::MeasurementRecord decode(const lingtu::msg::ThermalImage& m) {
  array_size(m.temperature_k, static_cast<std::uint64_t>(m.height) * m.width);
  auto r = record(m, a::MeasurementModality::Thermal, m.height, m.width, 0, false);
  r.primary = m.temperature_k;
  return r;
}
a::MeasurementRecord decode(const lingtu::msg::AcousticBlock& m) {
  const std::uint64_t n = static_cast<std::uint64_t>(m.channels) * m.samples;
  array_size(m.pressure_pa, n);
  array_size(m.voltage_v, m.voltage_v.empty() ? 0 : n);
  require(m.sample_rate_hz > 0, "measurement acoustic sample rate must be positive");
  auto r = record(m, a::MeasurementModality::Acoustic, m.channels, m.samples,
                  m.sample_rate_hz, !m.voltage_v.empty());
  r.primary = m.pressure_pa;
  r.voltage_v = m.voltage_v;
  return r;
}
a::MeasurementRecord decode(const lingtu::msg::SemanticImage& m) {
  const std::uint64_t n = static_cast<std::uint64_t>(m.height) * m.width;
  array_size(m.class_ids, n);
  array_size(m.instance_ids, n);
  auto r = record(m, a::MeasurementModality::Semantic, m.height, m.width, 0, true);
  r.class_ids = m.class_ids;
  r.instance_ids = m.instance_ids;
  return r;
}

class MeasurementBridge final {
 public:
  MeasurementBridge(int domain, const char* product, const char* source)
      : product_(product, text_size(product, 255)),
        source_(source, text_size(source, 255)),
        validator_(product_, source_) {
    require(domain >= 0, "measurement domain must be nonnegative");
    session_.emplace(domain);
    thermal_.emplace(*session_, lingtu::message::kSensorThermal);
    acoustic_.emplace(*session_, lingtu::message::kSensorAcoustic);
    semantic_.emplace(*session_, lingtu::message::kSensorSemantic);
  }
  ~MeasurementBridge() = default;
  MeasurementBridge(const MeasurementBridge&) = delete;
  MeasurementBridge& operator=(const MeasurementBridge&) = delete;

  int take(void* buffer, std::size_t capacity, std::size_t* needed) {
    // At most 16 samples per reader per call, including foreign data.
    // Round-robin start prevents a busy modality starving the other two.
    for (unsigned i = 0; pending_.empty() && i < 48; ++i) {
      const auto index = next_;
      next_ = (next_ + 1) % 3U;
      switch (index) {
        case 0:
          if (auto sample = thermal_->take()) receive(sample->value);
          break;
        case 1:
          if (auto sample = acoustic_->take()) receive(sample->value);
          break;
        case 2:
          if (auto sample = semantic_->take()) receive(sample->value);
          break;
      }
    }
    if (pending_.empty()) return 0;
    *needed = pending_.size();
    if (capacity < pending_.size()) return -2;
    std::memcpy(buffer, pending_.data(), pending_.size());
    pending_.clear();
    return 1;
  }

 private:
  template <typename Message> void receive(const Message& message) {
    // A foreign stream never binds a sensor or changes the current stream truth.
    if (product_ != message.identity.product_session_id || source_ != message.identity.session_id) {
      return;
    }
    auto r = decode(message);
    auto bytes = a::encode_measurement_payload(r);
    std::string reason;
    if (!validator_.accept(r, reason)) throw std::runtime_error(reason);
    pending_ = std::move(bytes);
  }
  std::string product_, source_;
  a::MeasurementStreamValidator validator_;
  std::optional<lingtu::zenoh_bus::Session> session_;
  std::optional<lingtu::zenoh_bus::Subscriber<lingtu::msg::ThermalImage>> thermal_;
  std::optional<lingtu::zenoh_bus::Subscriber<lingtu::msg::AcousticBlock>> acoustic_;
  std::optional<lingtu::zenoh_bus::Subscriber<lingtu::msg::SemanticImage>> semantic_;
  std::size_t next_{0};
  std::vector<std::uint8_t> pending_;
};
}  // namespace

extern "C" void* lt_measurement_create(int domain, const char* product, const char* source) {
  error("");
  try { return new MeasurementBridge(domain, product, source); }
  catch (const std::exception& e) { error(e.what()); }
  catch (...) { error("unknown measurement create error"); }
  return nullptr;
}
extern "C" int lt_measurement_take(void* handle, void* buffer, size_t capacity, size_t* needed) {
  error("");
  if (needed) *needed = 0;
  try {
    require(handle && needed && (buffer || capacity == 0), "invalid measurement take arguments");
    return static_cast<MeasurementBridge*>(handle)->take(buffer, capacity, needed);
  } catch (const std::exception& e) { error(e.what()); }
  catch (...) { error("unknown measurement take error"); }
  return -1;
}
extern "C" void lt_measurement_destroy(void* handle) {
  delete static_cast<MeasurementBridge*>(handle);
}
extern "C" const char* lt_measurement_last_error(void) { return last_error; }
