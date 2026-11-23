#include "input/projector.hpp"

#include <algorithm>
#include <cmath>
#include <optional>

#include "input/frame.hpp"

namespace {

std::vector<lingtu::nav::endpoint::LocalMapClearBox> dynamicClearBoxes(
    const std::vector<lingtu::nav::endpoint::DynamicCluster> &clusters,
    bool has_ground_floor, double ground_floor_z) {
  std::vector<lingtu::nav::endpoint::LocalMapClearBox> boxes;
  boxes.reserve(clusters.size());
  for (const auto &cluster : clusters) {
    if (!std::isfinite(cluster.x) || !std::isfinite(cluster.y) ||
        !std::isfinite(cluster.vx) || !std::isfinite(cluster.vy) ||
        !std::isfinite(cluster.radius_xy) || !std::isfinite(cluster.min_z) ||
        !std::isfinite(cluster.max_z) || cluster.radius_xy < 0.0 ||
        cluster.min_z > cluster.max_z) {
      continue;
    }
    constexpr double kPadXyM = 0.12;
    const double r = cluster.radius_xy + kPadXyM;
    const double back_s = std::clamp(cluster.age_s, 0.25, 0.60);
    const double prev_x = cluster.x - cluster.vx * back_s;
    const double prev_y = cluster.y - cluster.vy * back_s;
    const double next_x = cluster.x + cluster.vx * 0.15;
    const double next_y = cluster.y + cluster.vy * 0.15;
    double min_z = cluster.min_z - 0.05;
    if (has_ground_floor) {
      min_z = std::max(min_z, ground_floor_z + 0.10);
    }
    const double max_z = cluster.max_z + 0.10;
    if (min_z > max_z) {
      continue;
    }
    boxes.push_back(lingtu::nav::endpoint::LocalMapClearBox{
        static_cast<float>(std::min({cluster.x, prev_x, next_x}) - r),
        static_cast<float>(std::min({cluster.y, prev_y, next_y}) - r),
        static_cast<float>(min_z),
        static_cast<float>(std::max({cluster.x, prev_x, next_x}) + r),
        static_cast<float>(std::max({cluster.y, prev_y, next_y}) + r),
        static_cast<float>(max_z),
    });
  }
  return boxes;
}

std::vector<lingtu::nav::endpoint::LocalMapClearBox> dynamicExclusionBoxes(
    const std::vector<nav_kernel::PredictedObstacle> &volumes,
    double prediction_age_s, bool has_ground_floor, double ground_floor_z) {
  std::vector<lingtu::nav::endpoint::LocalMapClearBox> boxes;
  boxes.reserve(volumes.size());
  const double dt = std::clamp(prediction_age_s, 0.0, 0.30);
  const double forward_frac = std::clamp(
      (dt + 0.25) / lingtu::nav::endpoint::kDynamicPredictionHorizonS, 0.25, 0.45);
  constexpr double kExcludePadXyM = 0.18;
  for (const auto &vol : volumes) {
    if (!std::isfinite(vol.start.x) || !std::isfinite(vol.start.y) ||
        !std::isfinite(vol.end.x) || !std::isfinite(vol.end.y) ||
        !std::isfinite(vol.radius) || !std::isfinite(vol.minZ) ||
        !std::isfinite(vol.maxZ) || vol.radius < 0.0 || vol.minZ > vol.maxZ) {
      continue;
    }
    const double now_x = vol.start.x + (vol.end.x - vol.start.x) * forward_frac;
    const double now_y = vol.start.y + (vol.end.y - vol.start.y) * forward_frac;
    const double r = vol.radius + kExcludePadXyM;
    double min_z = vol.minZ - 0.05;
    if (has_ground_floor) {
      min_z = std::max(min_z, ground_floor_z + 0.10);
    }
    const double max_z = vol.maxZ + 0.15;
    if (min_z > max_z) {
      continue;
    }
    boxes.push_back(lingtu::nav::endpoint::LocalMapClearBox{
        static_cast<float>(std::min(vol.start.x, now_x) - r),
        static_cast<float>(std::min(vol.start.y, now_y) - r),
        static_cast<float>(min_z),
        static_cast<float>(std::max(vol.start.x, now_x) + r),
        static_cast<float>(std::max(vol.start.y, now_y) + r),
        static_cast<float>(max_z),
    });
  }
  return boxes;
}

std::vector<float> filterPointsOutsideBoxes(
    const std::vector<float> &xyzh,
    const std::vector<lingtu::nav::endpoint::LocalMapClearBox> &boxes) {
  if (boxes.empty()) {
    return xyzh;
  }
  std::vector<float> filtered;
  filtered.reserve(xyzh.size());
  for (std::size_t i = 0; i + 3U < xyzh.size(); i += 4U) {
    const float x = xyzh[i];
    const float y = xyzh[i + 1U];
    const float z = xyzh[i + 2U];
    bool inside = false;
    for (const auto &box : boxes) {
      if (x >= box.min_x && x <= box.max_x && y >= box.min_y && y <= box.max_y &&
          z >= box.min_z && z <= box.max_z) {
        inside = true;
        break;
      }
    }
    if (!inside) {
      filtered.push_back(x);
      filtered.push_back(y);
      filtered.push_back(z);
      filtered.push_back(xyzh[i + 3U]);
    }
  }
  return filtered;
}

lingtu::nav::endpoint::SensorOrigin
sensorOriginFromBody(const lingtu::nav::endpoint::RigidTransform &body,
                     const nav_kernel::Vec3 &sensor_offset) {
  const auto offset = lingtu::nav::endpoint::rotatePoint(body.rotation, sensor_offset);
  return {
      body.translation.x + offset.x,
      body.translation.y + offset.y,
      body.translation.z + offset.z,
      true,
  };
}

bool transformCloudToMap(
    lingtu::nav::endpoint::PointCloudSample &cloud,
    const std::optional<lingtu::nav::endpoint::RigidTransform> &map_body,
    const std::optional<lingtu::nav::endpoint::RigidTransform> &map_odom) {
  if (cloud.xyzh.empty() || cloud.xyzh.size() % 4U != 0U) {
    return false;
  }
  const bool map_frame = cloud.header.frame_id == "map";
  const bool odom_frame = cloud.header.frame_id == "odom";
  const bool body_frame = cloud.header.frame_id == "body" || cloud.header.frame_id == "base" ||
                          cloud.header.frame_id == "base_link";
  if ((!map_frame && !odom_frame && !body_frame) || (odom_frame && !map_odom) ||
      (body_frame && !map_body)) {
    return false;
  }

  for (std::size_t index = 0U; index < cloud.xyzh.size(); index += 4U) {
    const nav_kernel::Vec3 source{cloud.xyzh[index], cloud.xyzh[index + 1U],
                                  cloud.xyzh[index + 2U]};
    nav_kernel::Vec3 world = source;
    if (odom_frame) {
      world = lingtu::nav::endpoint::transformPoint(*map_odom, source);
    } else if (body_frame) {
      world = lingtu::nav::endpoint::transformPoint(*map_body, source);
    }
    cloud.xyzh[index] = static_cast<float>(world.x);
    cloud.xyzh[index + 1U] = static_cast<float>(world.y);
    cloud.xyzh[index + 2U] = static_cast<float>(world.z);
  }
  return true;
}

}  // namespace

namespace lingtu::nav::endpoint {

void InputProjector::projectCloud(InputSample<PointCloudSample> sample,
                                  double receive_steady_s, double receive_wall_s,
  TimingDiagnostics &timing) {
  ++state_.cloud_count;
  auto message = std::move(sample.value);
  const auto convert_start = SteadyClock::now();
  const double stamp_s = message.header.stamp_s;
  state_.cloud_sync.last_stamp_age_s = receive_wall_s - stamp_s;
  const auto stamp_decision =
      classifySourceOrder(last_submitted_cloud_s_, stamp_s, kSourceClockRebaseThresholdS);
  if (stamp_decision == SourceStampDecision::kReject) {
    ++state_.cloud_sync.stamp_rejected;
    state_.frames.last_error = "cloud_stamp_invalid";
    return;
  }
  if (stamp_decision == SourceStampDecision::kClockRebase) {
    ++state_.frames.clock_rebases;
    if (local_map_) {
      local_map_->clear();
      state_.local_collision_map = LocalCollisionMap{};
      state_.last_local_collision_s = 0.0;
      state_.last_local_collision_receive_s = 0.0;
    }
    if (obstacles_) {
      obstacles_->clear();
    }
    state_.dynamic_clusters.clear();
    state_.motion_layer_stats = {};
    last_submitted_cloud_s_ = 0.0;
    state_.last_cloud_s = 0.0;
    state_.last_cloud_receive_s = 0.0;
    state_.obstacle_xyzh.clear();
    state_.predicted_cloud_xyzh.clear();
    state_.predicted_obstacles.clear();
    state_.prediction_receive_s = 0.0;
  }
  if (!sample.ok()) {
    return;
  }

  const std::string &frame_id = message.header.frame_id;
  if (frame_id == "odom" && state_.map_odom_epoch_start_s > 0.0 &&
      stamp_s + 1e-9 < state_.map_odom_epoch_start_s) {
    ++state_.cloud_sync.pose_rejected;
    state_.frames.last_error = "cloud_before_current_map_epoch";
    return;
  }

  state_.cloud_sync.last_pose_gap_s = pose_buffer_.nearestGap(stamp_s);
  const auto cloud_pose = pose_buffer_.sample(stamp_s, config_.cloud_pose_max_gap_s);
  if (!cloud_pose) {
    ++state_.cloud_sync.pose_rejected;
    return;
  }

  std::optional<RigidTransform> map_odom;
  if (frame_id == "odom") {
    map_odom = map_odom_buffer_.sample(stamp_s, config_.source_transform_max_gap_s);
    if (!map_odom) {
      ++state_.cloud_sync.pose_rejected;
      state_.frames.last_error = "cloud_tf_gap_exceeded";
      return;
    }
  }

  if (!transformCloudToMap(message, cloud_pose, map_odom)) {
    timing.cloud_convert_ms += elapsedMs(convert_start);
    return;
  }
  auto xyzh = std::move(message.xyzh);
  timing.cloud_convert_ms += elapsedMs(convert_start);
  if (xyzh.empty()) {
    return;
  }

  const auto sensor_origin = sensorOriginFromBody(*cloud_pose, config_.sensor_offset);
  if (local_map_) {
    const bool has_ground_floor = config_.support_height_m > 0.0;
    const double ground_floor_z = cloud_pose->translation.z - config_.support_height_m;
    auto clear_boxes = dynamicClearBoxes(
        state_.dynamic_clusters, has_ground_floor, ground_floor_z);
    const double cloud_max_age_s = gate_.config().cloud_max_age_s;
    const bool predictions_active =
        config_.check_obstacle && !state_.predicted_obstacles.empty() &&
        state_.prediction_receive_s > 0.0 &&
        receive_steady_s >= state_.prediction_receive_s &&
        (cloud_max_age_s <= 0.0 ||
         receive_steady_s - state_.prediction_receive_s < cloud_max_age_s);
    std::vector<float> map_xyzh;
    if (predictions_active) {
      auto exclude_boxes = dynamicExclusionBoxes(
          state_.predicted_obstacles,
          receive_steady_s - state_.prediction_receive_s,
          has_ground_floor, ground_floor_z);
      clear_boxes.insert(clear_boxes.end(), exclude_boxes.begin(), exclude_boxes.end());
      map_xyzh = filterPointsOutsideBoxes(xyzh, exclude_boxes);
    } else {
      map_xyzh = obstacles_ ? xyzh : std::move(xyzh);
    }
    local_map_->submit(LocalMapObservation{
        std::move(map_xyzh),
        sensor_origin,
        stamp_s,
        receive_steady_s,
        std::move(clear_boxes),
    });
  }
  if (obstacles_) {
    MotionObservation observation{std::move(xyzh), sensor_origin, stamp_s, receive_steady_s};
    observation.body_position = cloud_pose->translation;
    observation.terrain = state_.local_collision_map.terrain;
    if (config_.support_height_m > 0.0) {
      observation.ground_layer_z = observation.body_position.z - config_.support_height_m;
      observation.ground_tolerance_m = config_.support_tolerance_m;
    }
    obstacles_->submit(std::move(observation));
  }
  last_submitted_cloud_s_ = stamp_s;
}

void InputProjector::projectTerrainMap(InputSample<PointCloudSample> sample,
                                       double receive_steady_s, TimingDiagnostics &timing) {
  projectTerrain(std::move(sample), receive_steady_s, timing, false);
}

void InputProjector::projectTerrainMapExt(InputSample<PointCloudSample> sample,
                                          double receive_steady_s, TimingDiagnostics &timing) {
  projectTerrain(std::move(sample), receive_steady_s, timing, true);
}

void InputProjector::projectTerrain(InputSample<PointCloudSample> sample,
                                    double receive_steady_s, TimingDiagnostics &timing,
                                    bool extended) {
  auto message = std::move(sample.value);
  double &last_stamp = extended ? state_.last_terrain_ext_s : state_.last_terrain_map_s;
  const double stamp_s = message.header.stamp_s;
  const auto decision = classifySourceOrder(last_stamp, stamp_s, kSourceClockRebaseThresholdS);
  if (decision == SourceStampDecision::kReject) {
    state_.frames.last_error =
        extended ? "terrain_map_ext_stamp_invalid" : "terrain_map_stamp_invalid";
    return;
  }
  if (decision == SourceStampDecision::kClockRebase) {
    ++state_.frames.clock_rebases;
  }
  if (!sample.ok()) {
    return;
  }

  const auto convert_start = SteadyClock::now();
  if (!transformCloudToMap(message, state_.map_body_transform, state_.map_odom_tf)) {
    timing.cloud_convert_ms += elapsedMs(convert_start);
    return;
  }
  auto xyzh = std::move(message.xyzh);
  for (std::size_t index = 0; index < xyzh.size(); index += 4) {
    if (!std::isfinite(xyzh[index + 3])) {
      xyzh[index + 3] = static_cast<float>(xyzh[index + 2] -
          (state_.map_body_transform ? state_.map_body_transform->translation.z : 0.0));
    }
  }
  timing.cloud_convert_ms += elapsedMs(convert_start);
  if (xyzh.empty()) {
    return;
  }

  auto &points = extended ? state_.terrain_ext_xyzh : state_.terrain_xyzh;
  double &last_receive =
      extended ? state_.last_terrain_ext_receive_s : state_.last_terrain_map_receive_s;
  auto &count = extended ? state_.terrain_map_ext_count : state_.terrain_map_count;
  points = std::move(xyzh);
  last_stamp = stamp_s;
  last_receive = receive_steady_s;
  ++count;
}

void InputProjector::projectLocalCollision(InputSample<LocalCollisionMap> sample,
                                           double receive_steady_s) {
  if (!sample.ok()) {
    ++state_.local_collision_rejected;
    state_.frames.last_error = sample.error;
    return;
  }
  auto decoded = std::move(sample.value);

  const auto decision = classifySourceOrder(state_.last_local_collision_s, decoded.stamp_s,
                                            kSourceClockRebaseThresholdS);
  if (decision == SourceStampDecision::kReject) {
    ++state_.local_collision_rejected;
    state_.frames.last_error = "local_collision_stamp_invalid";
    return;
  }
  if (decision == SourceStampDecision::kClockRebase) {
    ++state_.frames.clock_rebases;
    state_.local_collision_not_before_s = 0.0;
  }
  if (state_.local_collision_not_before_s > 0.0 &&
      decoded.stamp_s <= state_.local_collision_not_before_s + 1e-9) {
    ++state_.local_collision_rejected;
    state_.frames.last_error = "local_collision_before_clear";
    return;
  }

  auto &current = state_.local_collision_map;
  if (current.reset_epoch > decoded.reset_epoch ||
      (current.reset_epoch == decoded.reset_epoch &&
       (current.observation_sequence > decoded.observation_sequence ||
        current.generation > decoded.generation))) {
    ++state_.local_collision_rejected;
    state_.frames.last_error = "local_collision_identity_stale";
    return;
  }
  if (current.reset_epoch == decoded.reset_epoch &&
      current.observation_sequence == decoded.observation_sequence &&
      current.generation == decoded.generation) {
    current.live = current.live && decoded.live;
    current.complete = current.complete && decoded.complete;
    return;
  }

  decoded.receive_stamp_s = receive_steady_s;
  state_.local_collision_map = std::move(decoded);
  state_.last_local_collision_s = state_.local_collision_map.stamp_s;
  state_.last_local_collision_receive_s = receive_steady_s;
  ++state_.local_collision_count;
}

void InputProjector::clearPlannerInputs(const PlannerClearSample &sample) {
  if (!sample.requested) {
    return;
  }

  clearPlanState();
  if (local_map_) {
    local_map_->clear();
  }
  if (obstacles_) {
    obstacles_->clear();
  }
  state_.dynamic_clusters.clear();
  state_.motion_layer_stats = {};
  state_.obstacle_xyzh.clear();
  state_.predicted_cloud_xyzh.clear();
  state_.predicted_obstacles.clear();
  state_.prediction_receive_s = 0.0;

  const std::string reason = sample.source == ClearSource::Map ? "execution_grid_map_cleared"
                                                               : "execution_grid_cloud_cleared";
  state_.frames.last_error = reason;
  if (actions_.on_rolling_snapshot_invalidated) {
    actions_.on_rolling_snapshot_invalidated(reason);
  }

  if (sample.source == ClearSource::Map) {
    ++state_.map_clearing_count;
  } else {
    ++state_.cloud_clearing_count;
  }
}

bool InputProjector::pollObstacles(TimingDiagnostics &timing) {
  bool updated = false;
  if (local_map_) {
    if (auto result = local_map_->poll()) {
      if (!result->error.empty()) {
        state_.frames.motion_worker_error = result->error;
        state_.frames.last_error = "local_map_processing_failed: " + result->error;
        state_.last_cloud_s = 0.0;
        state_.last_cloud_receive_s = 0.0;
        state_.local_collision_map = LocalCollisionMap{};
        state_.last_local_collision_s = 0.0;
        state_.last_local_collision_receive_s = 0.0;
      } else {
        state_.local_collision_map = std::move(result->map);
        state_.last_local_collision_s = result->stamp_s;
        state_.last_local_collision_receive_s = result->receive_s;
        ++state_.local_collision_count;
        state_.frames.motion_worker_error.clear();
        state_.last_sensor_origin = result->origin;
        state_.last_cloud_s = result->stamp_s;
        state_.last_cloud_receive_s = result->receive_s;
        ++state_.cloud_generation;
        timing.motion_update_last_ms = result->update_ms;
        timing.obstacle_snapshot_last_ms = result->pack_ms;
        updated = true;
      }
    }
  }

  if (!obstacles_) {
    return updated;
  }
  auto result = obstacles_->poll();
  if (!result) {
    return updated;
  }
  if (!result->error.empty()) {
    state_.frames.motion_worker_error = result->error;
    state_.frames.last_error = "motion_processing_failed: " + result->error;
    state_.prediction_receive_s = 0.0;
    state_.predicted_cloud_xyzh.clear();
    state_.predicted_obstacles.clear();
    state_.dynamic_clusters.clear();
    state_.motion_layer_stats = {};
    if (!local_map_) {
      state_.last_cloud_s = 0.0;
      state_.last_cloud_receive_s = 0.0;
      state_.obstacle_xyzh.clear();
    }
    return updated;
  }
  state_.predicted_obstacles = std::move(result->predictions);
  state_.dynamic_clusters = std::move(result->clusters);
  state_.motion_layer_stats = result->stats;
  state_.prediction_receive_s = config_.check_obstacle ? result->receive_s : 0.0;
  if (!local_map_) {
    state_.obstacle_xyzh = std::move(result->obstacles);
    state_.predicted_cloud_xyzh = std::move(result->predicted_points);
    state_.frames.motion_worker_error.clear();
    state_.last_sensor_origin = result->origin;
    state_.last_cloud_s = result->stamp_s;
    // Completion time must never make a delayed observation look fresh.
    state_.last_cloud_receive_s = result->receive_s;
    ++state_.cloud_generation;
    timing.motion_update_last_ms = result->update_ms;
    timing.obstacle_snapshot_last_ms = result->snapshot_ms;
    updated = true;
  }
  return updated;
}

void InputProjector::projectTraversability(InputSample<GridSample> sample,
                                           double receive_steady_s) {
  if (!sample.ok()) {
    ++state_.frames.grid_rejected;
    state_.frames.last_error = sample.error;
    return;
  }
  const double stamp_s = sample.value.header.stamp_s;
  const auto decision =
      classifySourceOrder(state_.last_traversability_s, stamp_s, kSourceClockRebaseThresholdS);
  if (decision == SourceStampDecision::kReject) {
    ++state_.frames.grid_rejected;
    state_.frames.last_error = "traversability_stamp_invalid";
    return;
  }
  if (decision == SourceStampDecision::kClockRebase) {
    ++state_.frames.clock_rebases;
  }

  sample.value.grid.generation = ++state_.traversability_generation;
  state_.traversability_grid = std::move(sample.value.grid);
  state_.last_traversability_s = stamp_s;
  state_.last_traversability_receive_s = receive_steady_s;
  ++state_.traversability_count;
}

void InputProjector::projectLocalTraversability(InputSample<GridSample> sample,
                                                double receive_steady_s) {
  if (!sample.ok()) {
    ++state_.local_traversability_rejected;
    state_.frames.last_error = sample.error;
    return;
  }

  const double stamp_s = sample.value.header.stamp_s;
  const auto decision = classifySourceOrder(state_.last_local_traversability_s, stamp_s,
                                            kSourceClockRebaseThresholdS);
  if (decision == SourceStampDecision::kReject) {
    ++state_.local_traversability_rejected;
    state_.frames.last_error = "local_traversability_stamp_invalid";
    return;
  }
  if (decision == SourceStampDecision::kClockRebase) {
    ++state_.frames.clock_rebases;
    state_.local_traversability_not_before_s = 0.0;
  }
  if (state_.local_traversability_not_before_s > 0.0 &&
      stamp_s <= state_.local_traversability_not_before_s + 1e-9) {
    ++state_.local_traversability_rejected;
    state_.frames.last_error = "local_traversability_before_clear";
    return;
  }

  sample.value.grid.generation = ++state_.local_traversability_generation;
  state_.local_traversability_grid = std::move(sample.value.grid);
  state_.last_local_traversability_s = stamp_s;
  state_.last_local_traversability_receive_s = receive_steady_s;
  ++state_.local_traversability_count;
}

void InputProjector::clearPlanState() {
  state_.terrain_xyzh.clear();
  state_.terrain_ext_xyzh.clear();
  state_.traversability_grid = TraversabilityGrid{};
  state_.local_traversability_grid = TraversabilityGrid{};
  state_.local_collision_map = LocalCollisionMap{};
  state_.last_terrain_map_s = 0.0;
  state_.last_terrain_map_receive_s = 0.0;
  state_.last_terrain_ext_s = 0.0;
  state_.last_terrain_ext_receive_s = 0.0;
  state_.last_traversability_s = 0.0;
  state_.last_traversability_receive_s = 0.0;
  state_.local_traversability_not_before_s =
      std::max(state_.local_traversability_not_before_s, state_.last_local_traversability_s);
  state_.last_local_traversability_receive_s = 0.0;
  state_.local_collision_not_before_s =
      std::max(state_.local_collision_not_before_s, state_.last_local_collision_s);
  state_.last_local_collision_s = 0.0;
  state_.last_local_collision_receive_s = 0.0;
}

}  // namespace lingtu::nav::endpoint
