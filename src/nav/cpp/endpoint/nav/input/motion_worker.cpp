#include "input/motion_worker.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <optional>
#include <utility>
#include <vector>

#include "app/time.hpp"
#include "collision/terrain.hpp"

namespace lingtu::nav::endpoint {

namespace {

// Open-addressed per-frame column surface cache owned by the MotionWorker thread.
struct GroundColumnCache {
  struct Slot {
    std::uint64_t key{0U};
    collision::Vec3 normal{};
    double offset_m{0.0};
    bool occupied{false};
    bool valid{false};

    double heightAt(double x, double y) const {
      return -(normal.x * x + normal.y * y + offset_m) / normal.z;
    }
  };

  static std::uint64_t packKey(int x, int y) noexcept {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32U) |
           static_cast<std::uint64_t>(static_cast<std::uint32_t>(y));
  }

  static std::size_t hashKey(std::uint64_t key) noexcept {
    key ^= key >> 30U;
    key *= 0xbf58476d1ce4e5b9ULL;
    key ^= key >> 27U;
    key *= 0x94d049bb133111ebULL;
    key ^= key >> 31U;
    return static_cast<std::size_t>(key);
  }

  void reset() {
    for (const std::size_t idx : touched_) {
      slots_[idx].occupied = false;
    }
    touched_.clear();
  }

  void grow(std::size_t new_capacity) {
    std::vector<Slot> next(new_capacity);
    std::vector<std::size_t> next_touched;
    next_touched.reserve(touched_.size());
    const std::size_t mask = new_capacity - 1U;
    for (const std::size_t old_idx : touched_) {
      const Slot &slot = slots_[old_idx];
      std::size_t idx = hashKey(slot.key) & mask;
      while (next[idx].occupied) {
        idx = (idx + 1U) & mask;
      }
      next[idx] = slot;
      next_touched.push_back(idx);
    }
    slots_.swap(next);
    touched_.swap(next_touched);
  }

  std::pair<Slot *, bool> findOrInsert(int col_x, int col_y) {
    if (slots_.empty()) {
      slots_.resize(256U);
    } else if ((touched_.size() + 1U) * 10U >= slots_.size() * 6U) {
      grow(slots_.size() * 2U);
    }
    const std::uint64_t key = packKey(col_x, col_y);
    const std::size_t mask = slots_.size() - 1U;
    std::size_t idx = hashKey(key) & mask;
    for (;;) {
      Slot &slot = slots_[idx];
      if (!slot.occupied) {
        slot.key = key;
        slot.occupied = true;
        slot.valid = false;
        touched_.push_back(idx);
        return {&slot, true};
      }
      if (slot.key == key) {
        return {&slot, false};
      }
      idx = (idx + 1U) & mask;
    }
  }

  std::vector<Slot> slots_;
  std::vector<std::size_t> touched_;
};

// Returns true when dynamic_heights holds ground-relative values distinct from xyzh[i+3].
bool dynamicHeights(MotionObservation &observation, GroundColumnCache &ground_columns,
                    std::vector<float> &dynamic_heights) {
  const std::size_t count = observation.xyzh.size() / 4U;
  std::size_t first_missing = count;
  for (std::size_t k = 0U; k < count; ++k) {
    if (!std::isfinite(observation.xyzh[k * 4U + 3U])) {
      first_missing = k;
      break;
    }
  }
  if (first_missing == count) {
    return false;
  }

  const bool classify_ground = observation.terrain && observation.ground_layer_z;
  if (!classify_ground) {
    for (std::size_t k = first_missing; k < count; ++k) {
      auto &height = observation.xyzh[k * 4U + 3U];
      if (std::isfinite(height)) continue;
      height = static_cast<float>(static_cast<double>(observation.xyzh[k * 4U + 2U]) -
                                  observation.body_position.z);
    }
    return false;
  }

  const double resolution = observation.terrain->resolution();
  const std::optional<collision::TerrainSurface> ground_reference =
      observation.terrain->classificationSurface(
          {observation.body_position.x, observation.body_position.y, *observation.ground_layer_z},
          observation.ground_tolerance_m, 8.0 * resolution);
  ground_columns.reset();
  dynamic_heights.resize(count);
  for (std::size_t k = 0U; k < first_missing; ++k) {
    dynamic_heights[k] = observation.xyzh[k * 4U + 3U];
  }
  for (std::size_t k = first_missing; k < count; ++k) {
    const std::size_t base = k * 4U;
    auto &height = observation.xyzh[base + 3U];
    auto &dynamic_height = dynamic_heights[k];
    dynamic_height = height;
    if (std::isfinite(height)) continue;
    const double x = observation.xyzh[base];
    const double y = observation.xyzh[base + 1U];
    const double z = observation.xyzh[base + 2U];
    height = static_cast<float>(z - observation.body_position.z);
    dynamic_height = height;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;
    // Calibration selects a layer; only observed geometry supplies ground.
    const int col_x = static_cast<int>(std::floor(x / resolution));
    const int col_y = static_cast<int>(std::floor(y / resolution));
    auto [slot, inserted] = ground_columns.findOrInsert(col_x, col_y);
    if (inserted) {
      const double cx = (col_x + 0.5) * resolution;
      const double cy = (col_y + 0.5) * resolution;
      const double expected_z =
          ground_reference ? ground_reference->heightAt(cx, cy) : *observation.ground_layer_z;
      if (const auto surface = observation.terrain->classificationSurface(
              {cx, cy, expected_z}, observation.ground_tolerance_m, 2.0 * resolution)) {
        slot->normal = surface->normal;
        slot->offset_m = surface->offset_m;
        slot->valid = true;
      }
    }
    if (slot->valid) {
      dynamic_height = static_cast<float>(z - slot->heightAt(x, y));
    }
  }
  return true;
}

}  // namespace

MotionWorker::MotionWorker(MotionLayer layer, std::size_t max_points, bool snapshots_enabled,
                           bool static_snapshot_enabled)
    : layer_(std::move(layer)),
      max_points_(max_points),
      snapshots_enabled_(snapshots_enabled),
      static_snapshot_enabled_(static_snapshot_enabled),
      thread_([this] { run(); }) {}

MotionWorker::~MotionWorker() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopping_ = true;
  }
  wake_.notify_one();
  thread_.join();
}

void MotionWorker::submit(MotionObservation observation) {
  std::optional<MotionObservation> replaced;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // Keep the newest waiting frame, not a queue of increasingly stale scans.
    replaced.swap(pending_);
    pending_.emplace(std::move(observation));
  }
  wake_.notify_one();
}

std::optional<MotionResult> MotionWorker::poll() {
  std::optional<MotionResult> result;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    result.swap(completed_);
  }
  return result;
}

void MotionWorker::clear() {
  std::optional<MotionObservation> discarded_input;
  std::optional<MotionResult> discarded_result;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++epoch_;
    discarded_input.swap(pending_);
    discarded_result.swap(completed_);
  }
  wake_.notify_one();
}

void MotionWorker::run() {
  std::uint64_t layer_epoch = 0;
  GroundColumnCache ground_columns;
  std::vector<float> dynamic_heights;
  for (;;) {
    std::optional<MotionObservation> observation;
    std::uint64_t job_epoch;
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
      layer_.clear();
      layer_epoch = job_epoch;
    }
    if (!observation) {
      continue;
    }

    MotionResult result;
    result.stamp_s = observation->stamp_s;
    result.receive_s = observation->receive_s;
    result.origin = observation->origin;
    try {
      const auto update_start = SteadyClock::now();
      const bool has_dynamic_heights =
          dynamicHeights(*observation, ground_columns, dynamic_heights);
      layer_.updateFromScan(observation->origin, observation->xyzh, observation->stamp_s,
                            has_dynamic_heights ? &dynamic_heights : nullptr);
      result.clusters = layer_.dynamicClusters(32, observation->stamp_s);
      result.update_ms = elapsedMs(update_start);
      const auto snapshot_start = SteadyClock::now();
      if (snapshots_enabled_) {
        if (static_snapshot_enabled_) {
          layer_.snapshot(result.obstacles, max_points_, observation->stamp_s);
          layer_.snapshotPredictedDynamic(result.predicted_points, kMaxDynamicPredictionPoints,
                                          observation->stamp_s);
        }
        result.predictions = layer_.predictedVolumes(observation->stamp_s);
      }
      result.stats = layer_.stats();
      result.snapshot_ms = elapsedMs(snapshot_start);
    } catch (const std::exception &error) {
      // A failed frame cannot refresh the control gate or publish partial geometry.
      layer_.clear();
      result.error = error.what();
    }

    std::optional<MotionResult> replaced;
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
