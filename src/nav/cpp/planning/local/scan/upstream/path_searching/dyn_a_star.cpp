#include "planning/local/scan/upstream/path_searching/dyn_a_star.h"

#include <cstdint>
#include <utility>

#include "lingtu_nav_core.h"

namespace nav_kernel::local::scan::upstream {
namespace {

std::int32_t occBridge(const void *ctx, double x, double y, double z, double yaw) {
  const auto *map = static_cast<const GridMap *>(ctx);
  return map != nullptr
             ? static_cast<std::int32_t>(map->getInflateOccupancy(Eigen::Vector3d(x, y, z), yaw))
             : -1;
}

double timeBridge(const void *ctx) {
  const auto *fn = static_cast<const std::function<double()> *>(ctx);
  return (fn != nullptr && *fn) ? (*fn)() : 0.0;
}

}  // namespace

AStar::~AStar() {
  lt_scan_astar_destroy(rustHandle_);
}

void AStar::initGridMap(GridMap::Ptr occupancyMap,
                        const Eigen::Vector3i &poolSize) {
  if (rustHandle_ == nullptr) {
    rustHandle_ = lt_scan_astar_create();
  }
  if (poolSize.x() <= 0 || poolSize.y() <= 0 || poolSize.z() <= 0) {
    if (rustHandle_ != nullptr) {
      lt_scan_astar_init_pool(rustHandle_, 0, 0, 0);
    }
    poolSize_.setZero();
    gridMap_ = std::move(occupancyMap);
    return;
  }
  poolSize_ = poolSize;
  if (rustHandle_ != nullptr) {
    lt_scan_astar_init_pool(rustHandle_, poolSize.x(), poolSize.y(), poolSize.z());
  }
  gridMap_ = std::move(occupancyMap);
}

void AStar::setGridMap(GridMap::Ptr occupancyMap) noexcept {
  gridMap_ = std::move(occupancyMap);
}

void AStar::setTimeSource(std::function<double()> timeSource) {
  timeSource_ = std::move(timeSource);
}

AStarResult AStar::search(double stepSize, Eigen::Vector3d start,
                          Eigen::Vector3d end) {
  expandedNodes_ = 0;
  if (rustHandle_ == nullptr || poolSize_.x() <= 0 || poolSize_.y() <= 0 ||
      poolSize_.z() <= 0 || gridMap_ == nullptr || stepSize <= 0.0) {
    return AStarResult::InitError;
  }

  const double startXyz[3] = {start.x(), start.y(), start.z()};
  const double endXyz[3] = {end.x(), end.y(), end.z()};
  const LtScanGridHandle *gridHandle = gridMap_->rustGridHandle();
  const bool useCustomTime = static_cast<bool>(timeSource_);

  const std::int32_t rc = lt_scan_astar_search(
      rustHandle_, stepSize, startXyz, endXyz, gridHandle,
      gridHandle == nullptr ? &occBridge : nullptr,
      gridHandle == nullptr ? static_cast<const void *>(gridMap_.get()) : nullptr,
      useCustomTime ? &timeBridge : nullptr,
      useCustomTime ? static_cast<const void *>(&timeSource_) : nullptr);

  expandedNodes_ = static_cast<int>(lt_scan_astar_expanded_nodes(rustHandle_));
  if (rc == 0) return AStarResult::Success;
  if (rc == 1) return AStarResult::InitError;
  return AStarResult::SearchError;
}

std::vector<Eigen::Vector3d> AStar::path() const {
  if (rustHandle_ == nullptr) return {};
  const std::size_t count = lt_scan_astar_path_length(rustHandle_);
  std::vector<Eigen::Vector3d> result(count);
  if (count > 0U) {
    static_assert(sizeof(Eigen::Vector3d) == 3 * sizeof(double));
    (void)lt_scan_astar_copy_path(rustHandle_, result[0].data(), count);
  }
  return result;
}

int AStar::expandedNodes() const noexcept {
  return expandedNodes_;
}

}  // namespace nav_kernel::local::scan::upstream
