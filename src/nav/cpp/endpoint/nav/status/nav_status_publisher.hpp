#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "status/nav_status_writer.hpp"

namespace lingtu::nav::endpoint {

struct StatusPlannerSample {
  bool traversability_fresh{false};
  bool terrain_map_fresh{false};
  bool terrain_ext_fresh{false};
  std::size_t obstacle_points{0};
  const std::vector<float> *local_map_obstacle_xyzh{nullptr};
};

struct StatusMotionLayerSample {
  std::size_t live_obstacle_cells{0};
  MotionLayerStats stats{};
  const std::vector<DynamicCluster> *dynamic_clusters{nullptr};
};

struct NavStatusPublisherActions {
  std::function<double()> steady_now_s;
  std::function<double()> wall_now_s;
  std::function<StatusPlannerSample(double, TimingDiagnostics &)> sample_planner;
  std::function<StatusMotionLayerSample(double)> sample_motion_layer;
  std::function<ControlLoopHealthSnapshot()> sample_loop_health;
  std::function<void(const std::string &)> log;
};

class NavStatusPublisher {
 public:
  NavStatusPublisher(StatusWriterConfig config, double interval_s,
                     NavStatusPublisherActions actions);

  NavStatusPublisher(const NavStatusPublisher &) = delete;
  NavStatusPublisher &operator=(const NavStatusPublisher &) = delete;

  bool publishIfDue(const StatusRuntimeState &state, const CommandDiagnostics &commands,
                    const TimingDiagnostics &previous_timing, TimingDiagnostics &current_timing);
  void requestImmediate();
  void configure(StatusWriterConfig config) {
    config_ = std::move(config);
    requestImmediate();
  }
  void flush();

 private:
  void validateRuntimeState(const StatusRuntimeState &state) const;

  StatusWriterConfig config_;
  double interval_s_{0.0};
  double next_due_s_{0.0};
  NavStatusPublisherActions actions_;
  StatusSnapshotFileWriter snapshot_writer_;
};

}  // namespace lingtu::nav::endpoint
