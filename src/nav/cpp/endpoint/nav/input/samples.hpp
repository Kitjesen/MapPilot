#pragma once

#include <cstdint>
#include <iterator>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "input/frame.hpp"
#include "planning/local/planner.hpp"
#include "app/rolling/contract.hpp"
#include "safety/command.hpp"

namespace lingtu::nav::collision { class Terrain; }

namespace lingtu::nav::endpoint {

struct SampleHeader {
  double stamp_s{0.0};
  std::string frame_id;
};

template <typename T>
struct InputSample {
  T value{};
  std::string error;

  [[nodiscard]] bool ok() const noexcept { return error.empty(); }
};

struct TransformSample {
  RigidTransform map_odom{};
};

struct OdometrySample {
  SampleHeader header;
  std::string child_frame_id;
  RigidTransform body{};
  nav_kernel::Pose pose{};
  nav_kernel::Vec3 linear_velocity{};
  nav_kernel::Vec3 angular_velocity{};
};

// Source-frame points stored as x/y/z/height tuples. A non-finite height means
// the navigation input layer must derive height after applying the frame transform.
struct PointCloudSample {
  SampleHeader header;
  std::vector<float> xyzh;
};

struct GridSample {
  SampleHeader header;
  TraversabilityGrid grid;
};

struct LocalCollisionMap {
  std::shared_ptr<const std::vector<std::uint8_t>> inflated_occupied_bits;
  std::shared_ptr<const std::vector<std::uint8_t>> measured_occupied_bits;
  std::shared_ptr<const std::vector<std::uint8_t>> known_free_bits;
  std::shared_ptr<const lingtu::nav::collision::Terrain> terrain;
  int size_x{0};
  int size_y{0};
  int size_z{0};
  double resolution{0.0};
  nav_kernel::Vec3 aabb_min{};
  nav_kernel::Vec3 aabb_max{};
  std::uint64_t reset_epoch{0U};
  std::uint64_t observation_sequence{0U};
  std::uint64_t generation{0U};
  double stamp_s{0.0};
  double receive_stamp_s{0.0};
  bool complete{false};
  bool live{false};
  std::size_t occupied_cells{0U};
  bool occupied_cells_known{false};

  [[nodiscard]] nav_kernel::LocalCollisionMapView view() const noexcept {
    const auto *bits = inflated_occupied_bits.get();
    nav_kernel::LocalCollisionMapView result{
        bits == nullptr || bits->empty() ? nullptr : bits->data(),
        bits == nullptr ? 0U : bits->size(),
        size_x,
        size_y,
        size_z,
        resolution,
        aabb_min,
        aabb_max,
        reset_epoch,
        observation_sequence,
        generation,
        stamp_s,
        receive_stamp_s,
        complete,
        live,
    };
    result.inflatedStorage = inflated_occupied_bits;
    result.measuredOccupiedStorage = measured_occupied_bits;
    result.knownFreeStorage = known_free_bits;
    result.terrain = terrain;
    result.occupiedCells = occupied_cells;
    result.occupiedCellsKnown = occupied_cells_known;
    return result;
  }
};

struct DriverControlSample {
  double stamp_s{0.0};
  std::uint64_t stamp_ns{0U};
  bool connected{false};
  bool ready{false};
  bool motors_enabled{false};
  bool critical_fault{false};
  bool control_assured{false};
  std::string reason;
  bool zero_output{false};
};

struct MotionProfileSample {
  double stamp_s{0.0};
  std::string task_id;
  std::string requirement;
  std::string phase;
  std::string requested_profile;
  std::string active_profile;
  std::string reason;
};

enum class ClearSource {
  Map,
  Cloud,
};

struct PlannerClearSample {
  ClearSource source{ClearSource::Map};
  bool requested{false};
};

struct SensorBatch {
  double receive_steady_s{0.0};
  double receive_wall_s{0.0};
  std::optional<double> simulation_time_s;
  std::vector<InputSample<TransformSample>> transforms;
  std::vector<InputSample<OdometrySample>> odometry;
  std::optional<DriverControlSample> driver_control;
  std::optional<MotionProfileSample> motion_profile;
  std::optional<RollingSegmentExecutionGrid> exploration_grid;
  std::optional<InputSample<PointCloudSample>> obstacles;
  std::optional<InputSample<PointCloudSample>> terrain;
  std::optional<InputSample<PointCloudSample>> terrain_extended;
  std::vector<PlannerClearSample> clears;
  std::optional<InputSample<GridSample>> traversability;
  std::optional<InputSample<GridSample>> local_traversability;
  std::optional<InputSample<LocalCollisionMap>> local_collision;
  std::optional<std::string> localization_health;
};

// Preserve every queued sample while letting latest-value inputs coalesce.
inline void mergeSensorBatch(SensorBatch &accumulated, SensorBatch incoming) {
  accumulated.receive_steady_s = incoming.receive_steady_s;
  accumulated.receive_wall_s = incoming.receive_wall_s;

  if (incoming.simulation_time_s) {
    accumulated.simulation_time_s = incoming.simulation_time_s;
  }

  const auto append = [](auto &destination, auto &source) {
    destination.insert(destination.end(), std::make_move_iterator(source.begin()),
                       std::make_move_iterator(source.end()));
  };
  append(accumulated.transforms, incoming.transforms);
  append(accumulated.odometry, incoming.odometry);
  append(accumulated.clears, incoming.clears);

  if (incoming.driver_control) {
    accumulated.driver_control = std::move(incoming.driver_control);
  }
  if (incoming.motion_profile) {
    accumulated.motion_profile = std::move(incoming.motion_profile);
  }
  if (incoming.exploration_grid) {
    accumulated.exploration_grid = std::move(incoming.exploration_grid);
  }
  if (incoming.obstacles) {
    accumulated.obstacles = std::move(incoming.obstacles);
  }
  if (incoming.terrain) {
    accumulated.terrain = std::move(incoming.terrain);
  }
  if (incoming.terrain_extended) {
    accumulated.terrain_extended = std::move(incoming.terrain_extended);
  }
  if (incoming.traversability) {
    accumulated.traversability = std::move(incoming.traversability);
  }
  if (incoming.local_traversability) {
    accumulated.local_traversability = std::move(incoming.local_traversability);
  }
  if (incoming.local_collision) {
    accumulated.local_collision = std::move(incoming.local_collision);
  }
  if (incoming.localization_health) {
    accumulated.localization_health = std::move(incoming.localization_health);
  }
}

}  // namespace lingtu::nav::endpoint
