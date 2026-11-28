#pragma once
// TARE Zenoh transport: native lingtu_zenoh_bus subscriber/publisher for the
// five exploration topics. Conditionally compiled with LINGTU_EXPLORE_HAS_DDS;
// when the macro is not defined the class is unavailable and the nanobind
// bindings raise RuntimeError.

#ifdef LINGTU_EXPLORE_HAS_DDS

#include "transport/zenoh/bus.hpp"

#include <cstdio>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace lingtu::explore {

// ── Received-message value types exposed to Python via nanobind ─────────

struct DdsWayPoint {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  std::string frame_id;
  bool valid = false;
};

struct DdsPathPoint {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

struct DdsPath {
  std::string frame_id;
  std::vector<DdsPathPoint> poses;
  bool valid = false;
};

struct DdsRuntime {
  float data = 0.0f;
  bool valid = false;
};

struct DdsFinish {
  bool data = false;
  bool valid = false;
};

// ── Zenoh transport ──────────────────────────────────────────────────────

/// Owns a Zenoh session and the subscribers/publisher for the TARE topic set.
/// All methods are non-blocking; designed to be called from a Python spin
/// loop driven by the framework module lifecycle.
class TareDdsTransport {
 public:
  /// Create session, subscribers, and publisher.
  explicit TareDdsTransport(int domain_id)
      : domain_id_(domain_id),
        session_(std::in_place, domain_id),
        way_point_reader_(*session_, message::kExplorationWayPoint),
        local_path_reader_(*session_, message::kExplorationLocalPath),
        runtime_reader_(*session_, message::kExplorationRuntime),
        finish_reader_(*session_, message::kExplorationFinish),
        start_writer_(*session_, message::kExplorationStart) {}

  ~TareDdsTransport() { cleanup(); }

  TareDdsTransport(const TareDdsTransport&) = delete;
  TareDdsTransport& operator=(const TareDdsTransport&) = delete;

  /// Non-blocking take from all subscribers. Returns the latest valid sample
  /// for each topic (or .valid == false if nothing new).
  /// Thread-safe: acquires data_mutex_ before updating cached state.
  void spin_once() {
    if (!session_.has_value()) {
      return;
    }
    auto wp = take_way_point();
    auto pth = take_path();
    auto rt = take_runtime();
    auto fin = take_finish();
    std::lock_guard<std::mutex> lock(data_mutex_);
    last_way_point_ = std::move(wp);
    last_path_ = std::move(pth);
    last_runtime_ = std::move(rt);
    last_finish_ = std::move(fin);
  }

  /// Publish a start/stop signal to the TARE planner.
  void publish_start(bool start) {
    if (!start_writer_) {
      return;
    }
    lingtu::msg::Bool msg{};
    msg.data = start;
    if (!start_writer_.publish(msg)) {
      std::fprintf(stderr, "zenoh_publish(exploration_start): %s\n",
                   lingtu::zenoh_bus::last_error().c_str());
    }
  }

  /// Tear down Zenoh entities. Safe to call multiple times.
  void cleanup() {
    // Destroy endpoints before closing the session.
    start_writer_.reset();
    finish_reader_.reset();
    runtime_reader_.reset();
    local_path_reader_.reset();
    way_point_reader_.reset();
    session_.reset();
  }

  // Thread-safe accessors for the latest received data.
  DdsWayPoint last_way_point() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return last_way_point_;
  }
  DdsPath last_path() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return last_path_;
  }
  DdsRuntime last_runtime() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return last_runtime_;
  }
  DdsFinish last_finish() const {
    std::lock_guard<std::mutex> lock(data_mutex_);
    return last_finish_;
  }
  int domain_id() const { return domain_id_; }

 private:
  DdsWayPoint take_way_point() {
    DdsWayPoint result;
    const auto samples = way_point_reader_.take_all();
    if (!samples.empty()) {
      const auto& msg = samples.back().value;
      result.x = msg.point.x;
      result.y = msg.point.y;
      result.z = msg.point.z;
      result.frame_id = msg.header.frame_id;
      result.valid = true;
    }
    return result;
  }

  DdsPath take_path() {
    DdsPath result;
    const auto samples = local_path_reader_.take_all();
    if (!samples.empty()) {
      const auto& msg = samples.back().value;
      result.frame_id = msg.header.frame_id;
      result.poses.reserve(msg.poses.size());
      for (const auto& stamped : msg.poses) {
        result.poses.push_back({
            stamped.pose.position.x,
            stamped.pose.position.y,
            stamped.pose.position.z,
        });
      }
      result.valid = true;
    }
    return result;
  }

  DdsRuntime take_runtime() {
    DdsRuntime result;
    const auto samples = runtime_reader_.take_all();
    if (!samples.empty()) {
      result.data = samples.back().value.data;
      result.valid = true;
    }
    return result;
  }

  DdsFinish take_finish() {
    DdsFinish result;
    const auto samples = finish_reader_.take_all();
    if (!samples.empty()) {
      result.data = samples.back().value.data;
      result.valid = true;
    }
    return result;
  }

  int domain_id_ = 0;
  // Session must outlive every Subscriber and Publisher declared below.
  std::optional<lingtu::zenoh_bus::Session> session_;
  lingtu::zenoh_bus::Subscriber<lingtu::msg::PointStamped> way_point_reader_;
  lingtu::zenoh_bus::Subscriber<lingtu::msg::Path> local_path_reader_;
  lingtu::zenoh_bus::Subscriber<lingtu::msg::Float32> runtime_reader_;
  lingtu::zenoh_bus::Subscriber<lingtu::msg::Bool> finish_reader_;
  lingtu::zenoh_bus::Publisher<lingtu::msg::Bool> start_writer_;

  mutable std::mutex data_mutex_;

  DdsWayPoint last_way_point_;
  DdsPath last_path_;
  DdsRuntime last_runtime_;
  DdsFinish last_finish_;
};

}  // namespace lingtu::explore

#endif  // LINGTU_EXPLORE_HAS_DDS
