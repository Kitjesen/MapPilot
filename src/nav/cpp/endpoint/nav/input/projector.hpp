#pragma once

#include <lingtu/settings.hpp>

#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "input/samples.hpp"
#include "app/state.hpp"
#include "app/time.hpp"
#include "nav_kernel/types.hpp"
#include "input/gate.hpp"
#include "input/local_map_worker.hpp"
#include "input/obstacle.hpp"
#include "input/motion_worker.hpp"
#include "status/nav_status_writer.hpp"
#include "traversability/transform_buffer.hpp"

namespace lingtu::nav::endpoint {

struct InputConfig {
  bool use_simulation_clock{false};
  double simulation_clock_max_age_s{0.25};
  double source_transform_max_gap_s{0.25};
  double cloud_pose_max_gap_s{::lingtu::settings::control::native_nav::cloud_pose_max_gap_s};
  nav_kernel::Vec3 sensor_offset{};
  bool check_obstacle{true};
  std::size_t max_obstacle_points{::lingtu::settings::local::native_nav::max_obstacle_points};
  double support_height_m{0.0};
  double support_tolerance_m{0.0};
  // When set, navd builds its 3D local collision volume in-process via Rust
  // lingtu_nav_core directly from /slam/registered_cloud without cross-process
  // mapd /maps/local_collision DDS copies; MotionWorker runs in predictions-only
  // mode alongside it to supply dynamic obstacle swept volumes.
  std::optional<LocalMapWorkerConfig> local_map;
};

struct InputActions {
  std::function<void(double, const std::string &, bool)> on_epoch_reset;
  std::function<void(const std::string &)> on_rolling_snapshot_invalidated;
  std::function<void(RollingSegmentExecutionGrid)> on_execution_grid;
};

// Projects native DDS inputs into the endpoint's current input state.
class InputProjector {
 public:
  InputProjector(EndpointState &state, InputGate &gate, TransformBuffer &pose_buffer,
                 TransformBuffer &map_odom_buffer, MotionLayer obstacles, InputConfig config,
                 InputActions actions);

  void apply(SensorBatch batch, TimingDiagnostics &timing);
  [[nodiscard]] double executionTime(double steady_now_s) const;

  // Pose and frame inputs.
  void projectTf(const InputSample<TransformSample> &sample, double receive_steady_s);
  void projectOdometry(const InputSample<OdometrySample> &sample, double receive_steady_s);

  // Environment inputs.
  void projectCloud(InputSample<PointCloudSample> sample, double receive_steady_s,
                    double receive_wall_s, TimingDiagnostics &timing);
  void projectTerrainMap(InputSample<PointCloudSample> sample, double receive_steady_s,
                         TimingDiagnostics &timing);
  void projectTerrainMapExt(InputSample<PointCloudSample> sample, double receive_steady_s,
                            TimingDiagnostics &timing);
  void clearPlannerInputs(const PlannerClearSample &sample);
  void projectTraversability(InputSample<GridSample> sample, double receive_steady_s);
  void projectLocalTraversability(InputSample<GridSample> sample,
                                  double receive_steady_s);
  void projectLocalCollision(InputSample<LocalCollisionMap> sample,
                             double receive_steady_s);
  bool pollObstacles(TimingDiagnostics &timing);

  // Health and motion-readiness inputs.
  void projectDriverControl(const DriverControlSample &sample, double receive_steady_s);
  void projectLocalizationHealth(std::string payload, double receive_steady_s);
  InputGateState evaluateGate(double now_steady_s, SteadyClock::time_point now_time);
  double driverAge(SteadyClock::time_point now_time) const;
  void setSupportHeight(double height, double tolerance) {
    config_.support_height_m = height;
    config_.support_tolerance_m = tolerance;
  }
  void setUseSimulationClock(bool enabled) { config_.use_simulation_clock = enabled; }
  void setCheckObstacle(bool enabled) { config_.check_obstacle = enabled; }

 private:
  void projectTerrain(InputSample<PointCloudSample> sample, double receive_steady_s,
                      TimingDiagnostics &timing, bool extended);
  void resetEpoch(double epoch_start_s, const std::string &reason, bool clear_motion);
  void clearPlanState();

  EndpointState &state_;
  InputGate &gate_;
  TransformBuffer &pose_buffer_;
  TransformBuffer &map_odom_buffer_;
  std::unique_ptr<LocalMapWorker> local_map_;
  std::unique_ptr<MotionWorker> obstacles_;
  double last_submitted_cloud_s_{0.0};
  InputConfig config_;
  InputActions actions_;
};

}  // namespace lingtu::nav::endpoint
