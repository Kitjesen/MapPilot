#pragma once

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "input/obstacle.hpp"
#include "input/samples.hpp"

struct LtLocalMapHandle;

namespace lingtu::nav::endpoint {

struct LocalMapWorkerConfig {
  double resolution_m{0.05};
  int size_x{200};
  int size_y{200};
  int size_z{100};
  double max_ray_range_m{5.0};
  double min_range_m{0.25};
  double inflation_radius_m{0.40};
  // Signed vertical inflation bounds relative to each occupied voxel z_occ.
  double inflate_z_min_m{-0.35};
  double inflate_z_max_m{0.25};
  double roll_slide_m{0.20};
};

struct LocalMapClearBox {
  float min_x{0.0f};
  float min_y{0.0f};
  float min_z{0.0f};
  float max_x{0.0f};
  float max_y{0.0f};
  float max_z{0.0f};
};

struct LocalMapObservation {
  std::vector<float> xyzh;
  SensorOrigin origin;
  double stamp_s{0.0};
  double receive_s{0.0};
  std::vector<LocalMapClearBox> clear_boxes{};
};

struct LocalMapResult {
  double stamp_s{0.0};
  double receive_s{0.0};
  SensorOrigin origin;
  LocalCollisionMap map;
  double update_ms{0.0};
  double pack_ms{0.0};
  std::string error;
};

// In-process worker owning the Rust lingtu_nav_core 3D rolling obstacle map.
// Receives map-frame registered point clouds directly from /slam/registered_cloud
// and publishes immutable LocalCollisionMap snapshots without mapd DDS traffic.
class LocalMapWorker {
 public:
  explicit LocalMapWorker(LocalMapWorkerConfig config);
  ~LocalMapWorker();
  LocalMapWorker(const LocalMapWorker &) = delete;
  LocalMapWorker &operator=(const LocalMapWorker &) = delete;

  void submit(LocalMapObservation observation);
  std::optional<LocalMapResult> poll();
  void clear();

 private:
  void run();

  LocalMapWorkerConfig config_;
  LtLocalMapHandle *handle_{nullptr};
  std::mutex mutex_;
  std::condition_variable wake_;
  bool stopping_{false};
  std::uint64_t epoch_{0U};
  std::optional<LocalMapObservation> pending_;
  std::optional<LocalMapResult> completed_;
  std::thread thread_;
};

}  // namespace lingtu::nav::endpoint

