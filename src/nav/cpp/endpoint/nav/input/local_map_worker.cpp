#include "input/local_map_worker.hpp"

#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>

#include "app/time.hpp"
#include "collision/terrain.hpp"
#include "lingtu_nav_core.h"

namespace lingtu::nav::endpoint {

namespace {

// Thread-safe recycler for packed bitmap vectors. A buffer only returns to the
// pool after all consumer shared_ptrs release it, guaranteeing zero aliasing.
class BitmapBufferPool : public std::enable_shared_from_this<BitmapBufferPool> {
 public:
  explicit BitmapBufferPool(std::size_t bytes) : bytes_(bytes) {
    free_list_.reserve(kMaxPooledBuffers);
  }

  std::shared_ptr<std::vector<std::uint8_t>> acquire() {
    std::unique_ptr<std::vector<std::uint8_t>> buf;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!free_list_.empty()) {
        buf = std::move(free_list_.back());
        free_list_.pop_back();
      }
    }
    if (!buf) {
      buf = std::make_unique<std::vector<std::uint8_t>>();
      buf->resize(bytes_);
    }
    std::weak_ptr<BitmapBufferPool> weak_pool = weak_from_this();
    auto *raw = buf.release();
    return std::shared_ptr<std::vector<std::uint8_t>>(
        raw, [weak_pool](std::vector<std::uint8_t> *ptr) noexcept {
          if (auto pool = weak_pool.lock()) {
            pool->release(ptr);
          } else {
            delete ptr;
          }
        });
  }

 private:
  static constexpr std::size_t kMaxPooledBuffers = 12U;

  void release(std::vector<std::uint8_t> *ptr) noexcept {
    if (ptr == nullptr) {
      return;
    }
    std::unique_ptr<std::vector<std::uint8_t>> owned(ptr);
    try {
      std::lock_guard<std::mutex> lock(mutex_);
      if (free_list_.size() < kMaxPooledBuffers) {
        free_list_.push_back(std::move(owned));
      }
    } catch (...) {
      // owned deletes ptr on lock failure.
    }
  }

  std::size_t bytes_{0U};
  std::mutex mutex_;
  std::vector<std::unique_ptr<std::vector<std::uint8_t>>> free_list_;
};

}  // namespace

LocalMapWorker::LocalMapWorker(LocalMapWorkerConfig config) : config_(config) {
  LtLocalMapConfig raw{};
  raw.resolution_m = config_.resolution_m;
  raw.size_x = config_.size_x;
  raw.size_y = config_.size_y;
  raw.size_z = config_.size_z;
  raw.max_ray_range_m = config_.max_ray_range_m;
  raw.min_range_m = config_.min_range_m;
  raw.inflation_radius_m = config_.inflation_radius_m;
  raw.inflate_z_min_m = config_.inflate_z_min_m;
  raw.inflate_z_max_m = config_.inflate_z_max_m;
  raw.roll_slide_m = config_.roll_slide_m;
  handle_ = lt_local_map_create(&raw);
  if (handle_ == nullptr) {
    throw std::invalid_argument("lingtu_nav_core local map config is invalid");
  }
  thread_ = std::thread([this] { run(); });
}

LocalMapWorker::~LocalMapWorker() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  wake_.notify_one();
  if (thread_.joinable()) {
    thread_.join();
  }
  if (handle_ != nullptr) {
    lt_local_map_destroy(handle_);
    handle_ = nullptr;
  }
}

void LocalMapWorker::submit(LocalMapObservation observation) {
  std::optional<LocalMapObservation> replaced;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // Retain only the freshest scan; stale scans must never queue behind control.
    replaced.swap(pending_);
    pending_.emplace(std::move(observation));
  }
  wake_.notify_one();
}

std::optional<LocalMapResult> LocalMapWorker::poll() {
  std::optional<LocalMapResult> result;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    result.swap(completed_);
  }
  return result;
}

void LocalMapWorker::clear() {
  std::optional<LocalMapObservation> discarded_input;
  std::optional<LocalMapResult> discarded_result;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++epoch_;
    discarded_input.swap(pending_);
    discarded_result.swap(completed_);
  }
  wake_.notify_one();
}

void LocalMapWorker::run() {
  std::uint64_t layer_epoch = 0U;
  const std::size_t cells = static_cast<std::size_t>(config_.size_x) *
                            static_cast<std::size_t>(config_.size_y) *
                            static_cast<std::size_t>(config_.size_z);
  const std::size_t bitmap_bytes = (cells + 7U) / 8U;
  auto bitmap_pool = std::make_shared<BitmapBufferPool>(bitmap_bytes);
  std::vector<LtHitBounds> hit_bounds_scratch;
  std::vector<LtClearBox> clear_boxes_scratch;

  for (;;) {
    std::optional<LocalMapObservation> observation;
    std::uint64_t job_epoch = 0U;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait(lock, [&] { return stopping_ || pending_ || epoch_ != layer_epoch; });
      if (stopping_) {
        return;
      }
      job_epoch = epoch_;
      observation.swap(pending_);
    }
    if (job_epoch != layer_epoch) {
      lt_local_map_clear(handle_);
      layer_epoch = job_epoch;
    }
    if (!observation) {
      continue;
    }

    LocalMapResult result;
    result.stamp_s = observation->stamp_s;
    result.receive_s = observation->receive_s;
    result.origin = observation->origin;
    try {
      const auto update_start = SteadyClock::now();
      auto inflated = bitmap_pool->acquire();
      auto measured = bitmap_pool->acquire();
      auto known_free = bitmap_pool->acquire();
      const double origin_xyz[3] = {
          observation->origin.x,
          observation->origin.y,
          observation->origin.z,
      };
      if (!observation->clear_boxes.empty()) {
        clear_boxes_scratch.clear();
        clear_boxes_scratch.reserve(observation->clear_boxes.size());
        for (const auto &box : observation->clear_boxes) {
          clear_boxes_scratch.push_back(LtClearBox{
              box.min_x,
              box.min_y,
              box.min_z,
              box.max_x,
              box.max_y,
              box.max_z,
          });
        }
        lt_local_map_clear_boxes(handle_, clear_boxes_scratch.data(),
                                 clear_boxes_scratch.size());
      }
      const std::size_t point_count = observation->xyzh.size() / 4U;
      LtLocalMapSnapshot snap{};
      const std::int32_t rc = lt_local_map_update_and_pack(
          handle_, origin_xyz,
          point_count > 0U ? observation->xyzh.data() : nullptr,
          point_count,
          inflated->data(), inflated->size(),
          measured->data(), measured->size(),
          known_free->data(), known_free->size(),
          &snap);
      result.update_ms = elapsedMs(update_start);
      if (rc != 0) {
        lt_local_map_clear(handle_);
        result.error = "lingtu_nav_core_update_failed:" + std::to_string(rc);
      } else {
        const auto pack_start = SteadyClock::now();
        std::shared_ptr<const collision::Terrain> terrain;
        if (snap.hit_bounds_count > 0U) {
          hit_bounds_scratch.resize(snap.hit_bounds_count);
          const std::int64_t copied = lt_local_map_copy_hit_bounds(
              handle_, hit_bounds_scratch.data(), hit_bounds_scratch.size());
          if (copied > 0) {
            std::vector<collision::Aabb> bounds;
            bounds.reserve(static_cast<std::size_t>(copied));
            for (std::int64_t i = 0; i < copied; ++i) {
              const auto &b = hit_bounds_scratch[static_cast<std::size_t>(i)];
              const double min_x = static_cast<double>(b.min_x);
              const double min_y = static_cast<double>(b.min_y);
              const double min_z = static_cast<double>(b.min_z);
              const double max_x = static_cast<double>(b.max_x);
              const double max_y = static_cast<double>(b.max_y);
              const double max_z = static_cast<double>(b.max_z);
              bounds.push_back({
                  {(min_x + max_x) * 0.5, (min_y + max_y) * 0.5, (min_z + max_z) * 0.5},
                  {(max_x - min_x) * 0.5, (max_y - min_y) * 0.5, (max_z - min_z) * 0.5},
              });
            }
            terrain = std::make_shared<const collision::Terrain>(
                std::move(bounds), snap.resolution_m);
          }
        }
        result.pack_ms = elapsedMs(pack_start);

        LocalCollisionMap &map = result.map;
        map.inflated_occupied_bits = std::move(inflated);
        map.measured_occupied_bits = std::move(measured);
        map.known_free_bits = std::move(known_free);
        map.terrain = std::move(terrain);
        map.size_x = snap.size_x;
        map.size_y = snap.size_y;
        map.size_z = snap.size_z;
        map.resolution = snap.resolution_m;
        map.aabb_min = {snap.min_x, snap.min_y, snap.min_z};
        map.aabb_max = {snap.max_x, snap.max_y, snap.max_z};
        map.reset_epoch = layer_epoch + 1U;
        map.observation_sequence = snap.generation;
        map.generation = snap.generation;
        map.stamp_s = observation->stamp_s;
        map.receive_stamp_s = observation->receive_s;
        map.complete = true;
        map.live = true;
        map.occupied_cells = snap.inflated_cells;
        map.occupied_cells_known = true;
      }
    } catch (const std::exception &error) {
      lt_local_map_clear(handle_);
      result.error = error.what();
    }

    std::optional<LocalMapResult> replaced;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!stopping_ && epoch_ == job_epoch) {
        replaced.swap(completed_);
        completed_.emplace(std::move(result));
      }
    }
  }
}

}  // namespace lingtu::nav::endpoint

