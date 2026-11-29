#pragma once
// Idiomatic C++17 RAII wrapper over the Rust lingtu_zenoh_bus static library.
// Zero external zenoh-c/zenoh-cpp dependencies; CDR encoding & SHM zero-copy built in.

#include "lingtu_zenoh_bus.h"
#include "message/generated/cdr_messages.hpp"
#include "message/generated/topics.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace lingtu::zenoh_bus {

inline std::string last_error() {
  const char* msg = lt_zbus_last_error();
  return msg ? std::string(msg) : std::string("unknown zenoh_bus error");
}

inline constexpr lingtu::dds::QosProfile qos_for_wire_topic(
    std::string_view wire_key) noexcept {
  for (const auto& contract : lingtu::message::kTopicContracts) {
    if (contract.dds_topic == wire_key || contract.topic == wire_key) {
      return contract.qos_profile;
    }
  }
  return lingtu::dds::QosProfile::Default;
}

class Session {
 public:
  explicit Session(int domain_id = 0, const std::string& config_json = {})
      : raw_(lt_zbus_session_open(
            static_cast<std::int32_t>(domain_id),
            config_json.empty() ? nullptr : config_json.c_str())) {
    if (raw_ == nullptr) {
      throw std::runtime_error("zenoh session open failed: " + last_error());
    }
  }

  ~Session() {
    if (raw_ != nullptr) {
      lt_zbus_session_close(raw_);
    }
  }

  Session(const Session&) = delete;
  Session& operator=(const Session&) = delete;
  Session(Session&& other) noexcept : raw_(std::exchange(other.raw_, nullptr)) {}
  Session& operator=(Session&& other) noexcept {
    if (this != &other) {
      if (raw_ != nullptr) lt_zbus_session_close(raw_);
      raw_ = std::exchange(other.raw_, nullptr);
    }
    return *this;
  }

  LtZbusSession* raw() const noexcept { return raw_; }
  int domain_id() const noexcept { return static_cast<int>(lt_zbus_session_domain_id(raw_)); }
  bool shm_enabled() const noexcept { return lt_zbus_session_shm_enabled(raw_) != 0U; }

  std::optional<std::vector<std::uint8_t>> get_bytes(
      std::string_view key_expr,
      const std::uint8_t* payload,
      std::size_t payload_len,
      std::uint64_t timeout_ms = 5000U) const {
    const std::string key(key_expr);
    LtZbusOwnedBytes reply{};
    const std::int32_t rc = lt_zbus_get(
        raw_, key.c_str(), payload, payload_len, timeout_ms, &reply);
    if (rc == LT_ZBUS_ERR_TIMEOUT || rc == LT_ZBUS_ERR_NO_DATA) {
      return std::nullopt;
    }
    if (rc != LT_ZBUS_OK) {
      throw std::runtime_error("zenoh get(" + key + ") failed: " + last_error());
    }
    std::vector<std::uint8_t> out;
    if (reply.data != nullptr && reply.len > 0U) {
      out.assign(reply.data, reply.data + reply.len);
    }
    lt_zbus_bytes_free(reply);
    return out;
  }

 private:
  LtZbusSession* raw_{nullptr};
};

struct PubStats {
  std::uint64_t published{0U};
  std::uint64_t shm_published{0U};
  std::uint64_t heap_fallback{0U};
  std::uint64_t shm_alloc_failed{0U};
};

struct SubStats {
  std::uint64_t received{0U};
  std::uint64_t dropped{0U};
  std::uint64_t shm_received{0U};
  std::uint64_t net_received{0U};
  std::uint64_t last_latency_ns{0U};
};

/// Zero-copy RAII view pinning a received Zenoh SHM / ZBytes sample until destruction.
class SampleView {
 public:
  SampleView() = default;
  explicit SampleView(LtZbusSample* raw) noexcept : raw_(raw) {}
  ~SampleView() { reset(); }

  SampleView(const SampleView&) = delete;
  SampleView& operator=(const SampleView&) = delete;
  SampleView(SampleView&& other) noexcept : raw_(std::exchange(other.raw_, nullptr)) {}
  SampleView& operator=(SampleView&& other) noexcept {
    if (this != &other) {
      reset();
      raw_ = std::exchange(other.raw_, nullptr);
    }
    return *this;
  }

  void reset() noexcept {
    if (raw_ != nullptr) {
      lt_zbus_sample_free(raw_);
      raw_ = nullptr;
    }
  }

  const std::uint8_t* data() const noexcept {
    return raw_ ? lt_zbus_sample_data(raw_) : nullptr;
  }
  std::size_t size() const noexcept {
    return raw_ ? lt_zbus_sample_len(raw_) : 0U;
  }
  std::uint64_t recv_ns() const noexcept {
    return raw_ ? lt_zbus_sample_recv_ns(raw_) : 0U;
  }
  std::uint64_t source_ns() const noexcept {
    return raw_ ? lt_zbus_sample_source_ns(raw_) : 0U;
  }
  bool is_shm() const noexcept {
    return raw_ && lt_zbus_sample_is_shm(raw_) != 0U;
  }
  explicit operator bool() const noexcept { return raw_ != nullptr; }

 private:
  LtZbusSample* raw_{nullptr};
};

template <typename Msg>
class Publisher {
 public:
  Publisher() = default;

  Publisher(const Session& session, const lingtu::message::TopicContract& contract)
      : Publisher(session, contract.dds_topic, contract.qos_profile) {}

  Publisher(const Session& session, std::string_view wire_key, lingtu::dds::QosProfile qos)
      : key_(wire_key),
        raw_(lt_zbus_publisher_create(
            session.raw(), key_.c_str(), static_cast<std::uint32_t>(qos))) {
    if (raw_ == nullptr) {
      throw std::runtime_error("zenoh publisher(" + key_ + ") failed: " + last_error());
    }
  }

  ~Publisher() { reset(); }

  Publisher(const Publisher&) = delete;
  Publisher& operator=(const Publisher&) = delete;
  Publisher(Publisher&& other) noexcept
      : key_(std::move(other.key_)), raw_(std::exchange(other.raw_, nullptr)) {}
  Publisher& operator=(Publisher&& other) noexcept {
    if (this != &other) {
      reset();
      key_ = std::move(other.key_);
      raw_ = std::exchange(other.raw_, nullptr);
    }
    return *this;
  }

  void reset() noexcept {
    if (raw_ != nullptr) {
      lt_zbus_publisher_destroy(raw_);
      raw_ = nullptr;
    }
  }

  bool publish(const Msg& msg) const { return publish_ts(msg, 0U); }

  bool publish_ts(const Msg& msg, std::uint64_t source_ts_ns) const {
    const std::size_t size = msg.cdr_encoded_size();
    if (LtZbusShmBuf* shm = lt_zbus_publisher_alloc_shm(raw_, size)) {
      try {
        msg.encode_cdr_to(lt_zbus_shm_buf_data(shm), size);
      } catch (...) {
        lt_zbus_shm_buf_free(shm);
        throw;
      }
      return lt_zbus_publisher_publish_shm(raw_, shm, source_ts_ns) == LT_ZBUS_OK;
    }
    const auto bytes = msg.encode_cdr();
    return lt_zbus_publisher_publish_ts(raw_, bytes.data(), bytes.size(), source_ts_ns) ==
           LT_ZBUS_OK;
  }

  bool publish_raw(const std::vector<std::uint8_t>& bytes) const {
    return lt_zbus_publisher_publish(raw_, bytes.data(), bytes.size()) == LT_ZBUS_OK;
  }

  bool publish_raw_ts(const std::uint8_t* data, std::size_t size,
                      std::uint64_t source_ts_ns) const {
    return lt_zbus_publisher_publish_ts(raw_, data, size, source_ts_ns) == LT_ZBUS_OK;
  }

  template <typename Fn>
  bool publish_in_place(std::size_t size, std::uint64_t source_ts_ns, Fn&& writer) const {
    if (LtZbusShmBuf* shm = lt_zbus_publisher_alloc_shm(raw_, size)) {
      try {
        writer(lt_zbus_shm_buf_data(shm), size);
      } catch (...) {
        lt_zbus_shm_buf_free(shm);
        throw;
      }
      return lt_zbus_publisher_publish_shm(raw_, shm, source_ts_ns) == LT_ZBUS_OK;
    }
    std::vector<std::uint8_t> heap(size);
    writer(heap.data(), size);
    return lt_zbus_publisher_publish_ts(raw_, heap.data(), heap.size(), source_ts_ns) ==
           LT_ZBUS_OK;
  }

  bool has_matching_subscribers() const noexcept {
    return matched_subscribers() > 0U;
  }

  std::uint32_t matched_subscribers() const noexcept {
    return raw_ ? lt_zbus_publisher_matched_subscribers(raw_) : 0U;
  }

  PubStats stats() const noexcept {
    PubStats out{};
    if (raw_ != nullptr) {
      LtZbusPubStats raw_stats{};
      if (lt_zbus_publisher_stats(raw_, &raw_stats) == LT_ZBUS_OK) {
        out.published = raw_stats.published;
        out.shm_published = raw_stats.shm_published;
        out.heap_fallback = raw_stats.heap_fallback;
        out.shm_alloc_failed = raw_stats.shm_alloc_failed;
      }
    }
    return out;
  }

  LtZbusPublisher* raw() const noexcept { return raw_; }
  explicit operator bool() const noexcept { return raw_ != nullptr; }

 private:
  std::string key_;
  LtZbusPublisher* raw_{nullptr};
};

template <typename Msg>
struct Received {
  Msg value;
  std::uint64_t recv_ns{0U};
  std::uint64_t source_ns{0U};
};

template <typename Msg>
class Subscriber {
 public:
  Subscriber() = default;

  Subscriber(const Session& session, const lingtu::message::TopicContract& contract)
      : Subscriber(session, contract.dds_topic, contract.qos_profile) {}

  Subscriber(const Session& session, std::string_view wire_key, lingtu::dds::QosProfile qos)
      : key_(wire_key),
        raw_(lt_zbus_subscriber_create(
            session.raw(), key_.c_str(), static_cast<std::uint32_t>(qos))) {
    if (raw_ == nullptr) {
      throw std::runtime_error("zenoh subscriber(" + key_ + ") failed: " + last_error());
    }
  }

  ~Subscriber() { reset(); }

  Subscriber(const Subscriber&) = delete;
  Subscriber& operator=(const Subscriber&) = delete;
  Subscriber(Subscriber&& other) noexcept
      : key_(std::move(other.key_)), raw_(std::exchange(other.raw_, nullptr)) {}
  Subscriber& operator=(Subscriber&& other) noexcept {
    if (this != &other) {
      reset();
      key_ = std::move(other.key_);
      raw_ = std::exchange(other.raw_, nullptr);
    }
    return *this;
  }

  void reset() noexcept {
    if (raw_ != nullptr) {
      lt_zbus_subscriber_destroy(raw_);
      raw_ = nullptr;
    }
  }

  std::optional<Received<Msg>> take() const {
    LtZbusSample* sample = nullptr;
    if (lt_zbus_subscriber_take_sample(raw_, &sample) != LT_ZBUS_OK || sample == nullptr) {
      return std::nullopt;
    }
    SampleView view(sample);
    Msg msg = Msg::decode_cdr(view.data(), view.size());
    return Received<Msg>{std::move(msg), view.recv_ns(), view.source_ns()};
  }

  std::optional<Received<Msg>> wait_take(std::uint64_t timeout_ms) const {
    LtZbusSample* sample = nullptr;
    if (lt_zbus_subscriber_wait_take_sample(raw_, timeout_ms, &sample) != LT_ZBUS_OK ||
        sample == nullptr) {
      return std::nullopt;
    }
    SampleView view(sample);
    Msg msg = Msg::decode_cdr(view.data(), view.size());
    return Received<Msg>{std::move(msg), view.recv_ns(), view.source_ns()};
  }

  std::vector<Received<Msg>> take_all(std::size_t max_count = 0U) const {
    std::vector<Received<Msg>> items;
    while (max_count == 0U || items.size() < max_count) {
      auto next = take();
      if (!next) break;
      items.push_back(std::move(*next));
    }
    return items;
  }

  std::size_t pending() const noexcept {
    return raw_ ? lt_zbus_subscriber_pending(raw_) : 0U;
  }

  std::uint32_t matched_publishers() const noexcept {
    return raw_ ? lt_zbus_subscriber_matched_publishers(raw_) : 0U;
  }

  SubStats stats() const noexcept {
    SubStats out{};
    if (raw_ != nullptr) {
      LtZbusSubStats raw_stats{};
      if (lt_zbus_subscriber_stats(raw_, &raw_stats) == LT_ZBUS_OK) {
        out.received = raw_stats.received;
        out.dropped = raw_stats.dropped;
        out.shm_received = raw_stats.shm_received;
        out.net_received = raw_stats.net_received;
        out.last_latency_ns = raw_stats.last_latency_ns;
      }
    }
    return out;
  }

  LtZbusSubscriber* raw() const noexcept { return raw_; }
  explicit operator bool() const noexcept { return raw_ != nullptr; }

 private:
  std::string key_;
  LtZbusSubscriber* raw_{nullptr};
};

struct RawReceived {
  std::vector<std::byte> payload;
  std::uint64_t recv_ns{0U};
  std::uint64_t source_ns{0U};
};

class RawPublisher {
 public:
  RawPublisher() = default;

  RawPublisher(const Session& session, const lingtu::message::TopicContract& contract)
      : RawPublisher(session, contract.dds_topic, contract.qos_profile) {}

  RawPublisher(const Session& session, std::string_view wire_key, lingtu::dds::QosProfile qos)
      : key_(wire_key),
        raw_(lt_zbus_publisher_create(
            session.raw(), key_.c_str(), static_cast<std::uint32_t>(qos))) {
    if (raw_ == nullptr) {
      throw std::runtime_error("zenoh raw publisher(" + key_ + ") failed: " + last_error());
    }
  }

  ~RawPublisher() { reset(); }
  RawPublisher(const RawPublisher&) = delete;
  RawPublisher& operator=(const RawPublisher&) = delete;
  RawPublisher(RawPublisher&& other) noexcept
      : key_(std::move(other.key_)), raw_(std::exchange(other.raw_, nullptr)) {}
  RawPublisher& operator=(RawPublisher&& other) noexcept {
    if (this != &other) {
      reset();
      key_ = std::move(other.key_);
      raw_ = std::exchange(other.raw_, nullptr);
    }
    return *this;
  }

  void reset() noexcept {
    if (raw_ != nullptr) {
      lt_zbus_publisher_destroy(raw_);
      raw_ = nullptr;
    }
  }

  bool publish(const std::byte* data, std::size_t size, std::uint64_t source_ts_ns = 0U) const {
    return lt_zbus_publisher_publish_ts(
               raw_, reinterpret_cast<const std::uint8_t*>(data), size, source_ts_ns) == LT_ZBUS_OK;
  }

  template <typename Fn>
  bool publish_in_place(std::size_t size, std::uint64_t source_ts_ns, Fn&& writer) const {
    if (LtZbusShmBuf* shm = lt_zbus_publisher_alloc_shm(raw_, size)) {
      try {
        writer(lt_zbus_shm_buf_data(shm), size);
      } catch (...) {
        lt_zbus_shm_buf_free(shm);
        throw;
      }
      return lt_zbus_publisher_publish_shm(raw_, shm, source_ts_ns) == LT_ZBUS_OK;
    }
    std::vector<std::uint8_t> heap(size);
    writer(heap.data(), size);
    return lt_zbus_publisher_publish_ts(raw_, heap.data(), heap.size(), source_ts_ns) == LT_ZBUS_OK;
  }

  bool has_matching_subscribers() const noexcept {
    return matched_subscribers() > 0U;
  }

  std::uint32_t matched_subscribers() const noexcept {
    return raw_ ? lt_zbus_publisher_matched_subscribers(raw_) : 0U;
  }

  PubStats stats() const noexcept {
    PubStats out{};
    if (raw_ != nullptr) {
      LtZbusPubStats raw_stats{};
      if (lt_zbus_publisher_stats(raw_, &raw_stats) == LT_ZBUS_OK) {
        out.published = raw_stats.published;
        out.shm_published = raw_stats.shm_published;
        out.heap_fallback = raw_stats.heap_fallback;
        out.shm_alloc_failed = raw_stats.shm_alloc_failed;
      }
    }
    return out;
  }

  LtZbusPublisher* raw() const noexcept { return raw_; }
  explicit operator bool() const noexcept { return raw_ != nullptr; }

 private:
  std::string key_;
  LtZbusPublisher* raw_{nullptr};
};

class RawSubscriber {
 public:
  RawSubscriber() = default;

  RawSubscriber(const Session& session, const lingtu::message::TopicContract& contract)
      : RawSubscriber(session, contract.dds_topic, contract.qos_profile) {}

  RawSubscriber(const Session& session, std::string_view wire_key, lingtu::dds::QosProfile qos)
      : key_(wire_key),
        raw_(lt_zbus_subscriber_create(
            session.raw(), key_.c_str(), static_cast<std::uint32_t>(qos))) {
    if (raw_ == nullptr) {
      throw std::runtime_error("zenoh raw subscriber(" + key_ + ") failed: " + last_error());
    }
  }

  ~RawSubscriber() { reset(); }
  RawSubscriber(const RawSubscriber&) = delete;
  RawSubscriber& operator=(const RawSubscriber&) = delete;
  RawSubscriber(RawSubscriber&& other) noexcept
      : key_(std::move(other.key_)), raw_(std::exchange(other.raw_, nullptr)) {}
  RawSubscriber& operator=(RawSubscriber&& other) noexcept {
    if (this != &other) {
      reset();
      key_ = std::move(other.key_);
      raw_ = std::exchange(other.raw_, nullptr);
    }
    return *this;
  }

  void reset() noexcept {
    if (raw_ != nullptr) {
      lt_zbus_subscriber_destroy(raw_);
      raw_ = nullptr;
    }
  }

  std::optional<RawReceived> take() const {
    LtZbusOwnedBytes buf{};
    std::uint64_t recv_ns = 0U;
    std::uint64_t source_ns = 0U;
    const std::int32_t rc = lt_zbus_subscriber_take_meta(raw_, &buf, &recv_ns, &source_ns);
    if (rc != LT_ZBUS_OK) {
      return std::nullopt;
    }
    RawReceived out;
    out.recv_ns = recv_ns;
    out.source_ns = source_ns;
    if (buf.data != nullptr && buf.len > 0U) {
      out.payload.resize(buf.len);
      std::memcpy(out.payload.data(), buf.data, buf.len);
    }
    lt_zbus_bytes_free(buf);
    return out;
  }

  std::optional<SampleView> take_view() const {
    LtZbusSample* sample = nullptr;
    if (lt_zbus_subscriber_take_sample(raw_, &sample) != LT_ZBUS_OK || sample == nullptr) {
      return std::nullopt;
    }
    return SampleView(sample);
  }

  std::optional<SampleView> wait_take_view(std::uint64_t timeout_ms) const {
    LtZbusSample* sample = nullptr;
    if (lt_zbus_subscriber_wait_take_sample(raw_, timeout_ms, &sample) != LT_ZBUS_OK ||
        sample == nullptr) {
      return std::nullopt;
    }
    return SampleView(sample);
  }

  std::size_t pending() const noexcept {
    return raw_ ? lt_zbus_subscriber_pending(raw_) : 0U;
  }

  std::uint32_t matched_publishers() const noexcept {
    return raw_ ? lt_zbus_subscriber_matched_publishers(raw_) : 0U;
  }

  SubStats stats() const noexcept {
    SubStats out{};
    if (raw_ != nullptr) {
      LtZbusSubStats raw_stats{};
      if (lt_zbus_subscriber_stats(raw_, &raw_stats) == LT_ZBUS_OK) {
        out.received = raw_stats.received;
        out.dropped = raw_stats.dropped;
        out.shm_received = raw_stats.shm_received;
        out.net_received = raw_stats.net_received;
        out.last_latency_ns = raw_stats.last_latency_ns;
      }
    }
    return out;
  }

  LtZbusSubscriber* raw() const noexcept { return raw_; }
  explicit operator bool() const noexcept { return raw_ != nullptr; }

 private:
  std::string key_;
  LtZbusSubscriber* raw_{nullptr};
};

class Queryable {
 public:
  using Handler = std::function<std::vector<std::uint8_t>(
      std::string_view key, const std::uint8_t* payload, std::size_t len)>;

  Queryable(const Session& session, std::string_view key_expr, Handler handler)
      : handler_(std::make_unique<Handler>(std::move(handler))) {
    const std::string key(key_expr);
    raw_ = lt_zbus_queryable_create(
        session.raw(), key.c_str(), &Queryable::Trampoline, handler_.get());
    if (raw_ == nullptr) {
      throw std::runtime_error("zenoh queryable(" + key + ") failed: " + last_error());
    }
  }

  ~Queryable() {
    if (raw_ != nullptr) {
      lt_zbus_queryable_destroy(raw_);
    }
  }

  Queryable(const Queryable&) = delete;
  Queryable& operator=(const Queryable&) = delete;

 private:
  static std::int32_t Trampoline(
      const char* key_expr,
      std::size_t key_len,
      const std::uint8_t* payload,
      std::size_t payload_len,
      LtZbusOwnedBytes* reply_out,
      void* user_data) {
    try {
      auto* fn = static_cast<Handler*>(user_data);
      const auto reply = (*fn)(std::string_view(key_expr, key_len), payload, payload_len);
      *reply_out = lt_zbus_bytes_alloc(reply.data(), reply.size());
      return LT_ZBUS_OK;
    } catch (...) {
      return LT_ZBUS_ERR_TRANSPORT;
    }
  }

  std::unique_ptr<Handler> handler_;
  LtZbusQueryable* raw_{nullptr};
};

class Querier {
 public:
  Querier() = default;

  Querier(const Session& session, std::string_view key_expr, std::uint64_t timeout_ms = 5000U)
      : key_(key_expr),
        raw_(lt_zbus_querier_create(session.raw(), key_.c_str(), timeout_ms)) {
    if (raw_ == nullptr) {
      throw std::runtime_error("zenoh querier(" + key_ + ") failed: " + last_error());
    }
  }

  ~Querier() { reset(); }

  Querier(const Querier&) = delete;
  Querier& operator=(const Querier&) = delete;
  Querier(Querier&& other) noexcept
      : key_(std::move(other.key_)), raw_(std::exchange(other.raw_, nullptr)) {}
  Querier& operator=(Querier&& other) noexcept {
    if (this != &other) {
      reset();
      key_ = std::move(other.key_);
      raw_ = std::exchange(other.raw_, nullptr);
    }
    return *this;
  }

  void reset() noexcept {
    if (raw_ != nullptr) {
      lt_zbus_querier_destroy(raw_);
      raw_ = nullptr;
    }
  }

  bool has_matching_queryables() const noexcept {
    return raw_ != nullptr && lt_zbus_querier_matching(raw_) != 0U;
  }

  std::optional<std::vector<std::uint8_t>> get_bytes(
      const std::uint8_t* payload, std::size_t payload_len) const {
    if (raw_ == nullptr) {
      throw std::runtime_error("zenoh querier(" + key_ + ") is closed");
    }
    LtZbusOwnedBytes reply{};
    const std::int32_t rc = lt_zbus_querier_get(raw_, payload, payload_len, &reply);
    if (rc == LT_ZBUS_ERR_TIMEOUT || rc == LT_ZBUS_ERR_NO_DATA) {
      return std::nullopt;
    }
    if (rc != LT_ZBUS_OK) {
      throw std::runtime_error("zenoh querier(" + key_ + ") failed: " + last_error());
    }
    std::vector<std::uint8_t> out;
    if (reply.data != nullptr && reply.len > 0U) {
      out.assign(reply.data, reply.data + reply.len);
    }
    lt_zbus_bytes_free(reply);
    return out;
  }

  LtZbusQuerier* raw() const noexcept { return raw_; }
  explicit operator bool() const noexcept { return raw_ != nullptr; }

 private:
  std::string key_;
  LtZbusQuerier* raw_{nullptr};
};

}  // namespace lingtu::zenoh_bus
