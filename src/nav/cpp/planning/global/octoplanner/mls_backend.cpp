#include "mls_backend.hpp"
#include "lingtu_mls_core.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <functional>
#include <stdexcept>

namespace global_planner::mls {
namespace {

LtMlsCacheMeta toRustCacheMeta(const CacheKey& key) {
  return {
      key.map_id.c_str(),
      key.content_epoch,
      key.frame_id.c_str(),
      key.source_file_size,
      key.source_mtime_ns,
      key.profile.data(),
      static_cast<std::uint64_t>(key.profile.size())};
}

std::uint64_t edgeKey(std::uint32_t from, std::uint32_t to) {
  const auto a = std::min(from, to);
  const auto b = std::max(from, to);
  return (static_cast<std::uint64_t>(a) << 32) | b;
}

struct RustBuffers {
  LtMlsBuffer observed{};
  LtMlsBuffer inferred{};

  ~RustBuffers() {
    lt_mls_free_buffer(&observed);
    lt_mls_free_buffer(&inferred);
  }
};

const LtMlsCell kDummyCell{0, 0, 0};

LtMlsPose metricPose(const PointPose& point) {
  return {{point.x, point.y, point.z}, point.yaw.value_or(0.0),
          static_cast<std::uint8_t>(point.yaw.has_value())};
}

struct MetricInput {
  const MetricGeometry& source;
  std::vector<LtMlsCell> preblocked;
  std::exception_ptr error;
  LtMlsGeometry raw{};

  explicit MetricInput(const MetricGeometry& geometry) : source(geometry) {
    preblocked.reserve(source.preblocked.size());
    for (const auto& cell : source.preblocked) preblocked.push_back({cell.x, cell.y, cell.z});
    raw.config = source.config;
    raw.regions = source.regions.data();
    raw.regions_len = source.regions.size();
    raw.preblocked = preblocked.data();
    raw.preblocked_len = preblocked.size();
    raw.context = this;
    raw.cancel = [](void* context) -> std::int32_t {
      auto& input = *static_cast<MetricInput*>(context);
      try {
        return input.source.cancel && input.source.cancel() ? 1 : 0;
      } catch (...) {
        input.error = std::current_exception();
        return 1;
      }
    };
  }
};

std::vector<SurfaceCell> copyCells(const LtMlsBuffer& buffer) {
  std::vector<SurfaceCell> cells;
  cells.reserve(static_cast<std::size_t>(buffer.len));
  for (std::uint64_t i = 0; i < buffer.len; ++i) {
    const auto& cell = buffer.ptr[i];
    cells.push_back({cell.x, cell.y, cell.z});
  }
  return cells;
}

PreparedArtifactHandle::MetricQueryResult unpackPoseResult(
    std::int32_t status, LtMlsPoseBuffer& output, std::exception_ptr error, const char* label) {
  std::vector<PointPose> poses;
  poses.reserve(output.len);
  for (std::uint64_t i = 0; i < output.len; ++i) {
    const auto& pose = output.ptr[i];
    poses.push_back({pose.point.x, pose.point.y, pose.point.z,
                     pose.has_yaw ? std::optional<double>(pose.yaw) : std::nullopt});
  }
  const auto failure_stage = output.failure_stage;
  const auto failure_segment = output.failure_segment;
  const auto failure_cell = SurfaceCell{
      output.failure_cell.x, output.failure_cell.y, output.failure_cell.z};
  lt_mls_free_pose_buffer(&output);
  if (error) std::rethrow_exception(error);
  using QueryStatus = PreparedArtifactHandle::QueryStatus;
  switch (status) {
    case 0: return {QueryStatus::Found, std::move(poses), failure_stage,
                    failure_segment, failure_cell};
    case 1: return {QueryStatus::Exhausted, {}, failure_stage,
                    failure_segment, failure_cell};
    case 2: return {QueryStatus::Budget, {}, failure_stage,
                    failure_segment, failure_cell};
    case 3: return {QueryStatus::Cancelled, {}, failure_stage,
                    failure_segment, failure_cell};
    case 4: return {QueryStatus::StartUnreachable, {}, failure_stage,
                    failure_segment, failure_cell};
    case 5: return {QueryStatus::GoalUnreachable, {}, failure_stage,
                    failure_segment, failure_cell};
    default: throw std::runtime_error(std::string("Rust MLS ") + label + " failed: " +
                                      std::to_string(status));
  }
}

}  // namespace

LtMlsGraphConfig rustGraphConfig(const PlannerConfig& config, double resolution) {
  const int stride = std::max(1, static_cast<int>(std::ceil(
      config.search_resolution_m / resolution - 1e-9)));
  const int height_stride = config.max_slope > 0.0
      ? std::max(stride, static_cast<int>(std::ceil(1.0 / config.max_slope - 1e-9)))
      : stride;
  const int step_cells = std::max(0, static_cast<int>(std::ceil(
      config.max_step_height / resolution - 1e-9)));
  const int wall_clearance_cells =
      resolution > 0.0 && config.robot_radius > 0.0
          ? std::max(0, static_cast<int>(std::floor(config.robot_radius / resolution + 1e-9)))
          : 0;
  return {
      stride,
      std::max(height_stride, step_cells),
      wall_clearance_cells,
      std::max(1, config.obstacle_clearance_radius_cells),
      static_cast<float>(std::max(0.0, config.obstacle_clearance_weight)),
      static_cast<float>(std::max(0.0, config.floor_change_penalty)),
      static_cast<float>(std::max(0.0, config.max_slope)),
      step_cells,
      height_stride};
}

PreparedArtifactHandle::~PreparedArtifactHandle() {
  lt_mls_artifact_free(handle_);
}

PreparedArtifactHandle::PreparedArtifactHandle(PreparedArtifactHandle&& other) noexcept
    : handle_(other.handle_) {
  other.handle_ = nullptr;
}

PreparedArtifactHandle& PreparedArtifactHandle::operator=(PreparedArtifactHandle&& other) noexcept {
  if (this == &other) return *this;
  lt_mls_artifact_free(handle_);
  handle_ = other.handle_;
  other.handle_ = nullptr;
  return *this;
}

PreparedArtifactHandle PreparedArtifactHandle::create(
    const std::vector<SurfaceCell>& occupied,
    const std::vector<SurfaceCell>& known_free,
    const LtMlsConfig& surface_config,
    const LtMlsGraphConfig& graph_config,
    std::uint64_t revision) {
  std::vector<LtMlsCell> occupied_input;
  occupied_input.reserve(occupied.size());
  for (const auto& cell : occupied) occupied_input.push_back({cell.x, cell.y, cell.z});
  std::vector<LtMlsCell> free_input;
  free_input.reserve(known_free.size());
  for (const auto& cell : known_free) free_input.push_back({cell.x, cell.y, cell.z});
  LtMlsArtifact* handle = nullptr;
  const auto status = lt_mls_artifact_create(
      occupied_input.empty() ? &kDummyCell : occupied_input.data(), occupied_input.size(),
      free_input.empty() ? &kDummyCell : free_input.data(), free_input.size(),
      &surface_config, &graph_config, revision, &handle);
  if (status != 0 || handle == nullptr) {
    throw std::runtime_error("Rust MLS artifact creation failed: " + std::to_string(status));
  }
  return PreparedArtifactHandle(handle);
}

PreparedArtifactHandle PreparedArtifactHandle::createFromPcd(
    const std::string& pcd_path,
    double resolution,
    const LtMlsConfig& surface_config,
    const LtMlsGraphConfig& graph_config,
    std::uint64_t revision) {
  LtMlsArtifact* handle = nullptr;
  const auto status = lt_mls_artifact_create_from_pcd(
      pcd_path.c_str(), resolution, &surface_config, &graph_config, revision, &handle);
  if (status != 0 || handle == nullptr) {
    throw std::runtime_error("Rust MLS PCD artifact creation failed (" +
                             std::to_string(status) + "): " + pcd_path);
  }
  return PreparedArtifactHandle(handle);
}

PreparedArtifactHandle PreparedArtifactHandle::createFromGraph(
    const std::vector<SurfaceCell>& observed,
    const std::vector<SurfaceCell>& inferred,
    const RustGraph& graph,
    const LtMlsGraphConfig& graph_config,
    std::uint64_t revision) {
  std::vector<LtMlsCell> observed_input;
  observed_input.reserve(observed.size());
  for (const auto& cell : observed) observed_input.push_back({cell.x, cell.y, cell.z});
  std::vector<LtMlsCell> inferred_input;
  inferred_input.reserve(inferred.size());
  for (const auto& cell : inferred) inferred_input.push_back({cell.x, cell.y, cell.z});
  std::vector<LtMlsGraphNode> nodes;
  nodes.reserve(graph.nodes.size());
  std::vector<LtMlsGraphEdge> edges;
  edges.reserve(graph.edges.size());
  std::vector<LtMlsCell> corridor;
  std::size_t corridor_count = 0;
  for (const auto& edge : graph.edges) corridor_count += edge.corridor.size();
  corridor.reserve(corridor_count);
  for (const auto& node : graph.nodes) {
    nodes.push_back({node.id, node.cell.x, node.cell.y, node.cell.z});
  }
  for (const auto& edge : graph.edges) {
    const auto offset = static_cast<std::uint64_t>(corridor.size());
    for (const auto& cell : edge.corridor) corridor.push_back({cell.x, cell.y, cell.z});
    edges.push_back({edge.id != 0 ? edge.id : edgeKey(edge.from, edge.to),
                     edge.from, edge.to, static_cast<float>(edge.cost), offset,
                     static_cast<std::uint64_t>(edge.corridor.size())});
  }
  LtMlsArtifact* handle = nullptr;
  const auto status = lt_mls_artifact_create_from_graph(
      observed_input.empty() ? &kDummyCell : observed_input.data(), observed_input.size(),
      inferred_input.empty() ? &kDummyCell : inferred_input.data(), inferred_input.size(),
      nodes.empty() ? nullptr : nodes.data(), nodes.size(),
      edges.empty() ? nullptr : edges.data(), edges.size(),
      corridor.empty() ? nullptr : corridor.data(), corridor.size(),
      &graph_config, revision, &handle);
  if (status != 0 || handle == nullptr) {
    throw std::runtime_error("Rust MLS graph artifact restore failed: " +
                             std::to_string(status));
  }
  return PreparedArtifactHandle(handle);
}

std::optional<PreparedArtifactHandle> PreparedArtifactHandle::loadCache(
    const std::string& cache_path,
    const CacheKey& expected_key) {
  const LtMlsCacheMeta meta = toRustCacheMeta(expected_key);
  LtMlsArtifact* handle = nullptr;
  const auto status = lt_mls_artifact_load_file(cache_path.c_str(), &meta, &handle);
  if (status == 0 && handle != nullptr) {
    return PreparedArtifactHandle(handle);
  }
  if (status == 1) {
    return std::nullopt;
  }
  throw std::runtime_error("Rust MLS cache load failed (" + std::to_string(status) +
                           "): " + cache_path);
}

void PreparedArtifactHandle::saveCache(
    const std::string& cache_path,
    const CacheKey& key) const {
  if (handle_ == nullptr) throw std::runtime_error("empty Rust MLS artifact handle");
  const LtMlsCacheMeta meta = toRustCacheMeta(key);
  const auto status = lt_mls_artifact_save_file(handle_, cache_path.c_str(), &meta);
  if (status != 0) {
    throw std::runtime_error("Rust MLS cache save failed (" + std::to_string(status) +
                             "): " + cache_path);
  }
}

ArtifactSummary PreparedArtifactHandle::summary() const {
  if (handle_ == nullptr) throw std::runtime_error("empty Rust MLS artifact handle");
  LtMlsArtifactSummary summary{};
  if (lt_mls_artifact_summary(handle_, &summary) != 0) {
    throw std::runtime_error("Rust MLS artifact summary failed");
  }
  return {summary.revision, summary.observed_surface_count, summary.inferred_surface_count,
          summary.node_count, summary.edge_count, summary.component_count};
}

std::optional<LtMlsMetricRegion> PreparedArtifactHandle::bounds() const {
  if (handle_ == nullptr) throw std::runtime_error("empty Rust MLS artifact handle");
  LtMlsMetricRegion out{};
  const auto status = lt_mls_artifact_bounds(handle_, &out);
  if (status < 0) throw std::runtime_error("Rust MLS artifact bounds query failed");
  return status == 0 ? std::nullopt : std::optional<LtMlsMetricRegion>(out);
}

SurfaceMap PreparedArtifactHandle::surfaces() const {
  if (handle_ == nullptr) throw std::runtime_error("empty Rust MLS artifact handle");
  RustBuffers buffers;
  if (lt_mls_artifact_surfaces(handle_, &buffers.observed, &buffers.inferred) != 0) {
    throw std::runtime_error("Rust MLS artifact surface export failed");
  }
  return {copyCells(buffers.observed), copyCells(buffers.inferred)};
}

std::optional<std::int32_t> PreparedArtifactHandle::below(
    std::int32_t x, std::int32_t y, std::int32_t z) const {
  if (handle_ == nullptr) throw std::runtime_error("empty Rust MLS artifact handle");
  std::int32_t value = 0;
  const auto status = lt_mls_artifact_below(handle_, x, y, z, &value);
  if (status < 0) throw std::runtime_error("Rust MLS below query failed");
  return status == 0 ? std::nullopt : std::optional<std::int32_t>(value);
}

bool PreparedArtifactHandle::inferred(
    std::int32_t x, std::int32_t y, std::int32_t min_z,
    std::int32_t max_z) const {
  if (handle_ == nullptr) throw std::runtime_error("empty Rust MLS artifact handle");
  const auto status = lt_mls_artifact_inferred(handle_, x, y, min_z, max_z);
  if (status < 0) throw std::runtime_error("Rust MLS inferred query failed");
  return status != 0;
}

bool PreparedArtifactHandle::occupied(
    std::int32_t x, std::int32_t y, std::int32_t min_z,
    std::int32_t max_z) const {
  if (handle_ == nullptr) throw std::runtime_error("empty Rust MLS artifact handle");
  const auto status = lt_mls_artifact_occupied(handle_, x, y, min_z, max_z);
  if (status < 0) throw std::runtime_error("Rust MLS occupied query failed");
  return status != 0;
}

std::optional<double> PreparedArtifactHandle::height(
    double x, double y, double expected_z, double tolerance,
    double resolution) const {
  if (handle_ == nullptr) throw std::runtime_error("empty Rust MLS artifact handle");
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(expected_z) ||
      !std::isfinite(tolerance) || tolerance < 0.0 || !std::isfinite(resolution) ||
      resolution <= 0.0) {
    throw std::invalid_argument("invalid Rust MLS height query");
  }
  const auto cell_x = static_cast<std::int32_t>(std::floor(x / resolution));
  const auto cell_y = static_cast<std::int32_t>(std::floor(y / resolution));
  double value = 0.0;
  const auto status = lt_mls_artifact_height(
      handle_, cell_x, cell_y, expected_z, tolerance, resolution, &value);
  if (status < 0) throw std::runtime_error("Rust MLS height query failed");
  return status == 0 ? std::nullopt : std::optional<double>(value);
}

bool PreparedArtifactHandle::projectSlice(
    const LtMlsSliceConfig& config,
    std::vector<std::uint8_t>& out_cells,
    const std::function<bool()>& cancel) const {
  if (handle_ == nullptr) throw std::runtime_error("empty Rust MLS artifact handle");
  if (config.rows <= 0 || config.cols <= 0) {
    throw std::invalid_argument("invalid Rust MLS slice dimensions");
  }
  const auto required =
      static_cast<std::size_t>(config.rows) * static_cast<std::size_t>(config.cols);
  if (out_cells.size() < required) out_cells.resize(required, 0U);
  struct CancelContext {
    const std::function<bool()>& fn;
    std::exception_ptr error;
  } ctx{cancel, nullptr};
  const LtMlsCancelCheck cancel_cb = [](void* raw) -> std::int32_t {
    auto& c = *static_cast<CancelContext*>(raw);
    try {
      return c.fn && c.fn() ? 1 : 0;
    } catch (...) {
      c.error = std::current_exception();
      return 1;
    }
  };
  const auto status = lt_mls_artifact_project_slice(
      handle_, &config, cancel ? cancel_cb : nullptr, &ctx,
      out_cells.data(), static_cast<std::uint64_t>(out_cells.size()));
  if (ctx.error) std::rethrow_exception(ctx.error);
  if (status == 0) return true;
  if (status == 3) return false;
  throw std::runtime_error("Rust MLS slice projection failed: " + std::to_string(status));
}

RustGraph PreparedArtifactHandle::graph() const {
  if (handle_ == nullptr) throw std::runtime_error("empty Rust MLS artifact handle");
  LtMlsGraphOutput output{};
  if (lt_mls_artifact_graph(handle_, &output) != 0) {
    throw std::runtime_error("Rust MLS artifact graph export failed");
  }
  RustGraph result;
  result.nodes.reserve(static_cast<std::size_t>(output.nodes_len));
  result.edges.reserve(static_cast<std::size_t>(output.edges_len));
  for (std::uint64_t i = 0; i < output.nodes_len; ++i) {
    const auto& node = output.nodes_ptr[i];
    result.nodes.push_back({node.id, {node.x, node.y, node.z}});
  }
  for (std::uint64_t i = 0; i < output.edges_len; ++i) {
    const auto& edge = output.edges_ptr[i];
    const auto end = edge.corridor_offset + edge.corridor_len;
    if (end > output.corridor_len) {
      lt_mls_free_graph(&output);
      throw std::runtime_error("Rust MLS artifact corridor is out of bounds");
    }
    Edge converted{edge.from, edge.to, edge.cost, {},
                   edge.id != 0 ? edge.id : edgeKey(edge.from, edge.to)};
    converted.corridor.reserve(static_cast<std::size_t>(edge.corridor_len));
    for (std::uint64_t j = edge.corridor_offset; j < end; ++j) {
      const auto& cell = output.corridor_ptr[j];
      converted.corridor.push_back({cell.x, cell.y, cell.z});
    }
    result.edges.push_back(std::move(converted));
  }
  lt_mls_free_graph(&output);
  return result;
}

PreparedArtifactHandle::MetricQueryResult PreparedArtifactHandle::metricQuery(
    const PointPose& start, const PointPose& goal, std::int32_t max_snap_cells,
    std::int32_t max_iterations, const MetricGeometry& geometry) const {
  MetricInput input(geometry);
  LtMlsPoseBuffer output{};
  const auto status = lt_mls_artifact_query_metric(
      handle_, metricPose(start), metricPose(goal), max_snap_cells, max_iterations,
      &input.raw, &output);
  return unpackPoseResult(status, output, input.error, "metric query");
}

PreparedArtifactHandle::MetricQueryResult PreparedArtifactHandle::groundQuery(
    const PointPose& start, const PointPose& goal, const LtMlsGroundConfig& config,
    const std::vector<LtMlsMetricRegion>& blocked_regions,
    const std::function<bool()>& cancel) const {
  if (handle_ == nullptr) throw std::runtime_error("empty Rust MLS artifact handle");
  struct CancelContext {
    const std::function<bool()>& fn;
    std::exception_ptr error;
  } ctx{cancel, nullptr};
  const LtMlsCancelCheck cancel_cb = [](void* raw) -> std::int32_t {
    auto& c = *static_cast<CancelContext*>(raw);
    try {
      return c.fn && c.fn() ? 1 : 0;
    } catch (...) {
      c.error = std::current_exception();
      return 1;
    }
  };
  LtMlsPoseBuffer output{};
  const auto status = lt_mls_artifact_query_ground(
      handle_, metricPose(start), metricPose(goal), &config,
      blocked_regions.empty() ? nullptr : blocked_regions.data(),
      blocked_regions.size(), cancel ? cancel_cb : nullptr, &ctx, &output);
  return unpackPoseResult(status, output, ctx.error, "ground query");
}

void PreparedArtifactHandle::setGeometry(
    const std::vector<SurfaceCell>& occupied,
    const std::vector<SurfaceCell>& known_free,
    const LtMlsConfig& config) {
  std::vector<LtMlsCell> source, free;
  source.reserve(occupied.size());
  free.reserve(known_free.size());
  for (const auto& cell : occupied) source.push_back({cell.x, cell.y, cell.z});
  for (const auto& cell : known_free) free.push_back({cell.x, cell.y, cell.z});
  if (lt_mls_artifact_set_geometry(handle_, source.data(), source.size(),
                                   free.data(), free.size(), &config) != 0) {
    throw std::runtime_error("Rust MLS geometry restore failed");
  }
}

ArtifactUpdateReport PreparedArtifactHandle::update(
    LtMlsRegion region,
    const std::vector<SurfaceCell>& occupied,
    const std::vector<SurfaceCell>& known_free) {
  if (handle_ == nullptr) throw std::runtime_error("empty Rust MLS artifact handle");
  std::vector<LtMlsCell> occupied_input;
  occupied_input.reserve(occupied.size());
  for (const auto& cell : occupied) occupied_input.push_back({cell.x, cell.y, cell.z});
  std::vector<LtMlsCell> free_input;
  free_input.reserve(known_free.size());
  for (const auto& cell : known_free) free_input.push_back({cell.x, cell.y, cell.z});
  LtMlsUpdateReport report{};
  const auto status = lt_mls_artifact_update(
      handle_, region, occupied_input.empty() ? &kDummyCell : occupied_input.data(),
      occupied_input.size(), free_input.empty() ? &kDummyCell : free_input.data(),
      free_input.size(), &report);
  if (status != 0) throw std::runtime_error("Rust MLS artifact update failed");
  return {report.revision, report.surface_cells_rebuilt, report.affected_nodes,
          report.affected_edges, report.preserved_nodes, report.preserved_edges,
          report.reused_nodes, report.new_nodes, report.removed_nodes,
          report.reused_edges, report.rebuilt_edges,
          report.route_replan_required != 0, report.graph_rebuilt_globally != 0};
}

}  // namespace global_planner::mls
