#pragma once

#include "planner.hpp"
#include "lingtu_mls_core.h"

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace global_planner::mls {

// Stable interchange types for the Rust MLS backend (SurfaceCell is declared in
// planner.hpp). They do not expose the native planner's collision API.

struct Node {
  std::uint32_t id{0};
  SurfaceCell cell{};

  bool operator==(const Node& other) const {
    return id == other.id && cell == other.cell;
  }
};

struct Edge {
  std::uint32_t from{0};
  std::uint32_t to{0};
  double cost{0.0};
  std::vector<SurfaceCell> corridor;
  // Stable for the lifetime of the endpoint node IDs. Legacy artifacts derive
  // this value from from/to while they are read.
  std::uint64_t id{0};

  bool operator==(const Edge& other) const {
    return id == other.id && from == other.from && to == other.to && cost == other.cost &&
           corridor == other.corridor;
  }
};

struct CacheKey {
  std::string map_id;
  std::int64_t content_epoch{0};
  std::string frame_id;
  std::uint64_t source_file_size{0};
  std::int64_t source_mtime_ns{0};
  std::array<double, 23> profile{};
};

struct SurfaceMap {
  std::vector<SurfaceCell> observed;
  std::vector<SurfaceCell> inferred;
};

struct RustGraph {
  std::vector<Node> nodes;
  std::vector<Edge> edges;
};

struct MetricGeometry {
  LtMlsMetricConfig config{};
  std::vector<LtMlsMetricRegion> regions;
  std::vector<SurfaceCell> preblocked;
  std::function<bool()> cancel;
};

struct ArtifactSummary {
  std::uint64_t revision{0};
  std::uint64_t observed_surfaces{0};
  std::uint64_t inferred_surfaces{0};
  std::uint64_t nodes{0};
  std::uint64_t edges{0};
  std::uint64_t components{0};
};

struct ArtifactUpdateReport {
  std::uint64_t revision{0};
  std::uint64_t surface_cells_rebuilt{0};
  std::uint64_t affected_nodes{0};
  std::uint64_t affected_edges{0};
  std::uint64_t preserved_nodes{0};
  std::uint64_t preserved_edges{0};
  std::uint64_t reused_nodes{0};
  std::uint64_t new_nodes{0};
  std::uint64_t removed_nodes{0};
  std::uint64_t reused_edges{0};
  std::uint64_t rebuilt_edges{0};
  bool route_replan_required{false};
  bool graph_rebuilt_globally{false};
};

class PreparedArtifactHandle {
public:
  enum class QueryStatus { Found, Exhausted, Budget, Cancelled, StartUnreachable, GoalUnreachable };
  struct MetricQueryResult {
    QueryStatus status;
    std::vector<PointPose> poses;
    std::uint32_t failure_stage{0};
    std::int32_t failure_segment{-1};
    SurfaceCell failure_cell{};
  };

  PreparedArtifactHandle() = default;
  ~PreparedArtifactHandle();
  PreparedArtifactHandle(const PreparedArtifactHandle&) = delete;
  PreparedArtifactHandle& operator=(const PreparedArtifactHandle&) = delete;
  PreparedArtifactHandle(PreparedArtifactHandle&& other) noexcept;
  PreparedArtifactHandle& operator=(PreparedArtifactHandle&& other) noexcept;

  static PreparedArtifactHandle create(
      const std::vector<SurfaceCell>& occupied,
      const std::vector<SurfaceCell>& known_free,
      const LtMlsConfig& surface_config,
      const LtMlsGraphConfig& graph_config,
      std::uint64_t revision = 1);

  static PreparedArtifactHandle createFromPcd(
      const std::string& pcd_path,
      double resolution,
      const LtMlsConfig& surface_config,
      const LtMlsGraphConfig& graph_config,
      std::uint64_t revision = 1);

  static PreparedArtifactHandle createFromGraph(
      const std::vector<SurfaceCell>& observed,
      const std::vector<SurfaceCell>& inferred,
      const RustGraph& graph,
      const LtMlsGraphConfig& graph_config,
      std::uint64_t revision = 1);

  static std::optional<PreparedArtifactHandle> loadCache(
      const std::string& cache_path,
      const CacheKey& expected_key);

  void saveCache(const std::string& cache_path, const CacheKey& key) const;

  ArtifactSummary summary() const;
  std::optional<LtMlsMetricRegion> bounds() const;
  SurfaceMap surfaces() const;
  std::optional<std::int32_t> below(std::int32_t x, std::int32_t y,
                                    std::int32_t z) const;
  bool inferred(std::int32_t x, std::int32_t y, std::int32_t min_z,
                std::int32_t max_z) const;
  bool occupied(std::int32_t x, std::int32_t y, std::int32_t min_z,
                std::int32_t max_z) const;
  std::optional<double> height(double x, double y, double expected_z,
                               double tolerance, double resolution) const;
  // Returns true on completion, false if cancelled via `cancel`.
  bool projectSlice(const LtMlsSliceConfig& config,
                    std::vector<std::uint8_t>& out_cells,
                    const std::function<bool()>& cancel = {}) const;
  RustGraph graph() const;
  MetricQueryResult metricQuery(const PointPose& start, const PointPose& goal,
                                std::int32_t max_snap_cells, std::int32_t max_iterations,
                                const MetricGeometry& geometry) const;
  MetricQueryResult groundQuery(const PointPose& start, const PointPose& goal,
                                const LtMlsGroundConfig& config,
                                const std::vector<LtMlsMetricRegion>& blocked_regions,
                                const std::function<bool()>& cancel = {}) const;
  void setGeometry(const std::vector<SurfaceCell>& occupied,
                   const std::vector<SurfaceCell>& known_free,
                   const LtMlsConfig& config);
  ArtifactUpdateReport update(
      LtMlsRegion region,
      const std::vector<SurfaceCell>& occupied,
      const std::vector<SurfaceCell>& known_free);

private:
  explicit PreparedArtifactHandle(LtMlsArtifact* handle) : handle_(handle) {}
  LtMlsArtifact* handle_{nullptr};
};

LtMlsGraphConfig rustGraphConfig(const PlannerConfig& config, double resolution);

}  // namespace global_planner::mls
