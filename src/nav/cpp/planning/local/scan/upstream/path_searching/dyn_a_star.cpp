#include "planning/local/scan/upstream/path_searching/dyn_a_star.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>

namespace nav_kernel::local::scan::upstream {
namespace {

constexpr double kSqrt2 = 1.41421356237309504880;
constexpr double kSqrt3 = 1.73205080756887729353;

struct NeighborOffset {
  int dx;
  int dy;
  double yaw;
  int xyDistSq;
  double flatStepCost;
  double dz1StepCost;
};

// Matches the upstream dx in [-1..1], dy in [-1..1] iteration order and exact
// atan2 headings while eliminating repeated trig/sqrt calls in the search loop.
const std::array<NeighborOffset, 8> &neighborOffsets() {
  static const std::array<NeighborOffset, 8> offsets = {{
      {-1, -1, std::atan2(-1.0, -1.0), 2, kSqrt2, kSqrt3},
      {-1,  0, std::atan2( 0.0, -1.0), 1, 1.0,    kSqrt2},
      {-1,  1, std::atan2( 1.0, -1.0), 2, kSqrt2, kSqrt3},
      { 0, -1, std::atan2(-1.0,  0.0), 1, 1.0,    kSqrt2},
      { 0,  1, std::atan2( 1.0,  0.0), 1, 1.0,    kSqrt2},
      { 1, -1, std::atan2(-1.0,  1.0), 2, kSqrt2, kSqrt3},
      { 1,  0, std::atan2( 0.0,  1.0), 1, 1.0,    kSqrt2},
      { 1,  1, std::atan2( 1.0,  1.0), 2, kSqrt2, kSqrt3},
  }};
  return offsets;
}

}  // namespace

GridNodePtr AStar::nodeAt(int x, int y) noexcept {
  return &gridNodes_[static_cast<std::size_t>(x) *
                         static_cast<std::size_t>(poolSize_.y()) +
                     static_cast<std::size_t>(y)];
}

void AStar::initGridMap(GridMap::Ptr occupancyMap,
                        const Eigen::Vector3i &poolSize) {
  if (poolSize.x() <= 0 || poolSize.y() <= 0 || poolSize.z() <= 0) {
    gridNodes_.clear();
    gridPath_.clear();
    openSet_.clear();
    poolSize_.setZero();
    gridMap_ = std::move(occupancyMap);
    return;
  }
  if (!gridNodes_.empty() && poolSize == poolSize_) {
    gridMap_ = std::move(occupancyMap);
    return;
  }

  gridPath_.clear();
  openSet_.clear();
  poolSize_ = poolSize;
  centerIndex_ = poolSize / 2;
  rounds_ = 0;
  const std::size_t nodeCount =
      static_cast<std::size_t>(poolSize_.x()) *
      static_cast<std::size_t>(poolSize_.y());
  gridNodes_.assign(nodeCount, GridNode{});
  openSet_.reserve(std::min<std::size_t>(1024, nodeCount));
  gridMap_ = std::move(occupancyMap);
}

void AStar::setGridMap(GridMap::Ptr occupancyMap) noexcept {
  gridMap_ = std::move(occupancyMap);
}

void AStar::setTimeSource(std::function<double()> timeSource) {
  timeSource_ = std::move(timeSource);
}

double AStar::getDiagHeuristic(GridNodePtr node1,
                               GridNodePtr node2) const {
  int a = std::abs(node1->index.x() - node2->index.x());
  int b = std::abs(node1->index.y() - node2->index.y());
  int c = std::abs(node1->index.z() - node2->index.z());
  if (a > b) std::swap(a, b);
  if (b > c) std::swap(b, c);
  if (a > b) std::swap(a, b);
  return kSqrt3 * static_cast<double>(a) +
         kSqrt2 * static_cast<double>(b - a) +
         static_cast<double>(c - b);
}

double AStar::getHeuristic(GridNodePtr node1, GridNodePtr node2) const {
  return kTieBreaker * getDiagHeuristic(node1, node2);
}

Eigen::Vector3d AStar::indexToCoordinate(
    const Eigen::Vector3i &index) const {
  return ((index - centerIndex_).cast<double>() * stepSize_) + center_;
}

bool AStar::coordinateToIndex(const Eigen::Vector3d &point,
                              Eigen::Vector3i &index) const {
  // Truncating (offset + .5) moves negative offsets toward the centre.
  for (int axis = 0; axis < 3; ++axis)
    index(axis) = static_cast<int>(std::round(
        (point(axis) - center_(axis)) * inverseStepSize_)) + centerIndex_(axis);
  return index.x() >= 0 && index.x() < poolSize_.x() && index.y() >= 0 &&
         index.y() < poolSize_.y() && index.z() >= 0 &&
         index.z() < poolSize_.z();
}

int AStar::occupancy(const Eigen::Vector3d &position, double yaw) const {
  return gridMap_ != nullptr ? gridMap_->getInflateOccupancy(position, yaw)
                             : -1;
}

bool AStar::convertAndAdjust(Eigen::Vector3d start, Eigen::Vector3d end,
                             Eigen::Vector3i &startIndex,
                             Eigen::Vector3i &endIndex) const {
  if (!coordinateToIndex(start, startIndex) ||
      !coordinateToIndex(end, endIndex)) {
    return false;
  }

  Eigen::Vector3d direction = end - start;
  if (direction.norm() < 1e-6) return false;
  const double pathYaw = std::atan2(direction.y(), direction.x());
  direction.normalize();

  const Eigen::Vector3d originalStart = start;
  const Eigen::Vector3i originalStartIndex = startIndex;
  int occupied = occupancy(indexToCoordinate(startIndex), pathYaw);
  if (occupied != 0) {
    bool found = false;
    while (true) {
      start -= direction * stepSize_;
      if (!coordinateToIndex(start, startIndex)) break;
      occupied = occupancy(indexToCoordinate(startIndex), pathYaw);
      if (occupied == -1) break;
      if (occupied == 0) {
        found = true;
        break;
      }
    }
    if (!found) {
      // When the start sits in a wall's clearance halo parallel to the route,
      // backing along -direction stays inside the halo; search nearby XY rings.
      constexpr int kMaxAdjustRadiusCells = 12;
      double bestDistSq = std::numeric_limits<double>::infinity();
      for (int radius = 1; radius <= kMaxAdjustRadiusCells && !found; ++radius) {
        for (int dx = -radius; dx <= radius; ++dx) {
          for (int dy = -radius; dy <= radius; ++dy) {
            if (std::max(std::abs(dx), std::abs(dy)) != radius) continue;
            const Eigen::Vector3i candidate(
                originalStartIndex.x() + dx, originalStartIndex.y() + dy,
                originalStartIndex.z());
            if (candidate.x() < 1 || candidate.x() >= poolSize_.x() - 1 ||
                candidate.y() < 1 || candidate.y() >= poolSize_.y() - 1 ||
                candidate.z() < 0 || candidate.z() >= poolSize_.z()) {
              continue;
            }
            const Eigen::Vector3d world = indexToCoordinate(candidate);
            if (occupancy(world, pathYaw) != 0) continue;
            const double distSq = (world - originalStart).head<2>().squaredNorm();
            if (distSq < bestDistSq) {
              bestDistSq = distSq;
              startIndex = candidate;
              found = true;
            }
          }
        }
      }
      if (!found) return false;
    }
  }

  const auto &offsets = neighborOffsets();
  const auto endOccupancy = [&] {
    const auto point = indexToCoordinate(endIndex);
    const int state = occupancy(point, pathYaw);
    if (state != 0) return state;
    // A guide endpoint must also admit one of the search's eight incoming headings.
    for (const auto &offset : offsets)
      if (occupancy(point, offset.yaw) == 0)
        return 0;
    return 1;
  };
  occupied = endOccupancy();
  if (occupied != 0) {
    do {
      end += direction * stepSize_;
      if (!coordinateToIndex(end, endIndex)) return false;
      occupied = endOccupancy();
      if (occupied == -1) return false;
    } while (occupied != 0);
  }
  return true;
}

std::vector<GridNodePtr> AStar::retrievePath(GridNodePtr current) const {
  std::vector<GridNodePtr> result;
  result.push_back(current);
  while (current->cameFrom != nullptr) {
    current = current->cameFrom;
    result.push_back(current);
  }
  return result;
}

AStarResult AStar::search(double stepSize, Eigen::Vector3d start,
                         Eigen::Vector3d end) {
  const bool useCustomTime = static_cast<bool>(timeSource_);
  const auto steadyStarted = useCustomTime
                                 ? std::chrono::steady_clock::time_point{}
                                 : std::chrono::steady_clock::now();
  const double started = useCustomTime ? timeSource_() : 0.0;
  ++rounds_;
  expandedNodes_ = 0;
  gridPath_.clear();
  stepSize_ = stepSize;
  inverseStepSize_ = 1.0 / stepSize;
  center_ = (start + end) / 2.0;

  Eigen::Vector3i startIndex;
  Eigen::Vector3i endIndex;
  if (gridNodes_.empty() || gridMap_ == nullptr || stepSize <= 0.0 ||
      !convertAndAdjust(start, end, startIndex, endIndex)) {
    return AStarResult::InitError;
  }

  const Eigen::Vector3d searchStart = indexToCoordinate(startIndex);
  const Eigen::Vector3d searchEnd = indexToCoordinate(endIndex);
  const Eigen::Vector2d searchStartXY = searchStart.head<2>();
  const Eigen::Vector2d searchDeltaXY = searchEnd.head<2>() - searchStartXY;
  const double searchLengthSquared = searchDeltaXY.squaredNorm();
  const bool flatZ =
      startIndex.z() == endIndex.z() || searchLengthSquared < 1e-8;
  const double ratioScaleX =
      flatZ ? 0.0 : searchDeltaXY.x() * (stepSize_ / searchLengthSquared);
  const double ratioScaleY =
      flatZ ? 0.0 : searchDeltaXY.y() * (stepSize_ / searchLengthSquared);
  const double startZOffset =
      static_cast<double>(startIndex.z() - centerIndex_.z());
  const double deltaZIndex =
      static_cast<double>(endIndex.z() - startIndex.z());

  const auto interpolateZIndex = [&](int xIndex, int yIndex) {
    if (flatZ) return startIndex.z();
    const double ratio = std::clamp(
        static_cast<double>(xIndex - startIndex.x()) * ratioScaleX +
            static_cast<double>(yIndex - startIndex.y()) * ratioScaleY,
        0.0, 1.0);
    return static_cast<int>(std::round(startZOffset + ratio * deltaZIndex)) +
           centerIndex_.z();
  };

  GridNodePtr startNode = nodeAt(startIndex.x(), startIndex.y());
  GridNode endNode{};
  endNode.index = endIndex;
  openSet_.clear();

  const NodeComparator heapLess{};
  const auto pushOpen = [&](GridNodePtr node, double fScore) {
    openSet_.push_back({node, fScore});
    std::push_heap(openSet_.begin(), openSet_.end(), heapLess);
  };

  startNode->index = startIndex;
  startNode->rounds = rounds_;
  startNode->gScore = 0.0;
  startNode->fScore = getHeuristic(startNode, &endNode);
  startNode->state = GridNode::State::OpenSet;
  startNode->cameFrom = nullptr;
  pushOpen(startNode, startNode->fScore);

  const auto &offsets = neighborOffsets();
  const int maxX = poolSize_.x() - 1;
  const int maxY = poolSize_.y() - 1;
  const int maxZ = poolSize_.z() - 1;

  while (!openSet_.empty()) {
    const OpenSetEntry entry = openSet_.front();
    std::pop_heap(openSet_.begin(), openSet_.end(), heapLess);
    openSet_.pop_back();
    GridNodePtr current = entry.node;
    if (current->state == GridNode::State::ClosedSet ||
        entry.fScore != current->fScore) {
      continue;
    }
    ++expandedNodes_;

    if (current->index == endNode.index) {
      gridPath_ = retrievePath(current);
      return AStarResult::Success;
    }
    current->state = GridNode::State::ClosedSet;

    for (const auto &offset : offsets) {
      const int nx = current->index.x() + offset.dx;
      const int ny = current->index.y() + offset.dy;
      if (nx < 1 || nx >= maxX || ny < 1 || ny >= maxY) continue;
      const int nz = interpolateZIndex(nx, ny);
      if (nz < 1 || nz >= maxZ) continue;

      GridNodePtr neighbor = nodeAt(nx, ny);
      const bool explored = neighbor->rounds == rounds_;
      if (explored && neighbor->state == GridNode::State::ClosedSet) continue;

      const Eigen::Vector3i neighborIndex(nx, ny, nz);
      if (occupancy(indexToCoordinate(neighborIndex), offset.yaw) != 0) continue;

      const int absDz = std::abs(nz - current->index.z());
      const double stepCost =
          absDz == 0 ? offset.flatStepCost
          : (absDz == 1 ? offset.dz1StepCost
                        : std::sqrt(static_cast<double>(offset.xyDistSq +
                                                        absDz * absDz)));
      const double tentativeScore = current->gScore + stepCost;
      if (!explored) {
        neighbor->index = neighborIndex;
        neighbor->rounds = rounds_;
        neighbor->state = GridNode::State::OpenSet;
        neighbor->cameFrom = current;
        neighbor->gScore = tentativeScore;
        neighbor->fScore = tentativeScore + getHeuristic(neighbor, &endNode);
        pushOpen(neighbor, neighbor->fScore);
      } else if (tentativeScore < neighbor->gScore) {
        neighbor->cameFrom = current;
        neighbor->gScore = tentativeScore;
        neighbor->fScore = tentativeScore + getHeuristic(neighbor, &endNode);
        pushOpen(neighbor, neighbor->fScore);
      }
    }

    if (useCustomTime) {
      if (timeSource_() - started > 0.2) return AStarResult::SearchError;
    } else if ((expandedNodes_ & 63) == 0) {
      if (std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                        steadyStarted)
              .count() > 0.2) {
        return AStarResult::SearchError;
      }
    }
  }
  return AStarResult::SearchError;
}

std::vector<Eigen::Vector3d> AStar::path() const {
  std::vector<Eigen::Vector3d> result;
  result.reserve(gridPath_.size());
  for (GridNodePtr node : gridPath_) result.push_back(indexToCoordinate(node->index));
  std::reverse(result.begin(), result.end());
  return result;
}

int AStar::expandedNodes() const noexcept {
  return expandedNodes_;
}

}  // namespace nav_kernel::local::scan::upstream
