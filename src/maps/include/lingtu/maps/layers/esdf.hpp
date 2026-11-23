#pragma once

#include "lingtu/maps/layers/grid.hpp"

#include <cstdint>
#include <limits>

namespace lingtu::maps::layers {

struct EsdfResult {
  Grid2D distance;
  Grid2D gradX;
  Grid2D gradY;
};

namespace detail {

struct Edt1DScratch {
  std::vector<int> features;
  std::vector<int> v;
  std::vector<double> z;
};

inline void distanceTransform1DInto(
    const float* f,
    int n,
    float* d,
    Edt1DScratch& scratch) {
  const float inf = 1e20f;
  std::fill(d, d + n, inf);
  if (n == 0) {
    return;
  }
  scratch.features.clear();
  for (int i = 0; i < n; ++i) {
    const float val = f[static_cast<size_t>(i)];
    if (std::isfinite(val) && val < inf * 0.5f) {
      scratch.features.push_back(i);
    }
  }
  if (scratch.features.empty()) {
    return;
  }

  constexpr double kPosInf = std::numeric_limits<double>::infinity();
  const size_t featureCount = scratch.features.size();
  if (scratch.v.size() < featureCount) {
    scratch.v.resize(featureCount);
  }
  if (scratch.z.size() < featureCount + 1U) {
    scratch.z.resize(featureCount + 1U);
  }
  int* v = scratch.v.data();
  double* z = scratch.z.data();
  const int* features = scratch.features.data();

  int k = 0;
  v[0] = features[0];
  z[0] = -kPosInf;
  z[1] = kPosInf;
  for (size_t qi = 1; qi < featureCount; ++qi) {
    const int q = features[qi];
    const double dq = static_cast<double>(q);
    const double fq = static_cast<double>(f[static_cast<size_t>(q)]);
    double s = 0.0;
    while (true) {
      const int vk = v[static_cast<size_t>(k)];
      const double dvk = static_cast<double>(vk);
      const double fvk = static_cast<double>(f[static_cast<size_t>(vk)]);
      s = (fq - fvk) / (2.0 * (dq - dvk)) + 0.5 * (dq + dvk);
      if (s <= z[static_cast<size_t>(k)] && k > 0) {
        --k;
      } else {
        break;
      }
    }
    ++k;
    v[static_cast<size_t>(k)] = q;
    z[static_cast<size_t>(k)] = s;
    z[static_cast<size_t>(k + 1)] = kPosInf;
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    const double dq = static_cast<double>(q);
    while (z[static_cast<size_t>(k + 1)] < dq) {
      ++k;
    }
    const int vk = v[static_cast<size_t>(k)];
    const double diff = static_cast<double>(q - vk);
    d[static_cast<size_t>(q)] =
        static_cast<float>(diff * diff + static_cast<double>(f[static_cast<size_t>(vk)]));
  }
}

}  // namespace detail

inline std::vector<float> distanceTransform1D(const std::vector<float>& f) {
  const int n = static_cast<int>(f.size());
  std::vector<float> d(static_cast<size_t>(n));
  detail::Edt1DScratch scratch;
  scratch.features.reserve(static_cast<size_t>(n));
  detail::distanceTransform1DInto(f.data(), n, d.data(), scratch);
  return d;
}

inline std::vector<float> distanceTransform2D(
    const std::vector<uint8_t>& feature,
    int rows,
    int cols) {
  if (rows <= 0 || cols <= 0 || static_cast<int>(feature.size()) != rows * cols) {
    throw std::invalid_argument("distanceTransform2D: invalid geometry");
  }
  const float inf = 1e20f;
  const size_t maxDim = static_cast<size_t>(std::max(rows, cols));
  std::vector<float> temp(static_cast<size_t>(rows) * static_cast<size_t>(cols), inf);
  std::vector<float> line(maxDim, inf);
  std::vector<float> lineOut(maxDim, inf);
  detail::Edt1DScratch scratch;
  scratch.features.reserve(maxDim);
  scratch.v.resize(maxDim, 0);
  scratch.z.resize(maxDim + 1U, 0.0);

  for (int row = 0; row < rows; ++row) {
    const size_t rowOffset = static_cast<size_t>(row) * static_cast<size_t>(cols);
    for (int col = 0; col < cols; ++col) {
      line[static_cast<size_t>(col)] = feature[rowOffset + static_cast<size_t>(col)] ? 0.0f : inf;
    }
    detail::distanceTransform1DInto(line.data(), cols, temp.data() + rowOffset, scratch);
  }

  std::vector<float> out(static_cast<size_t>(rows) * static_cast<size_t>(cols), inf);
  for (int col = 0; col < cols; ++col) {
    for (int row = 0; row < rows; ++row) {
      line[static_cast<size_t>(row)] =
          temp[static_cast<size_t>(row) * static_cast<size_t>(cols) + static_cast<size_t>(col)];
    }
    detail::distanceTransform1DInto(line.data(), rows, lineOut.data(), scratch);
    for (int row = 0; row < rows; ++row) {
      out[static_cast<size_t>(row) * static_cast<size_t>(cols) + static_cast<size_t>(col)] =
          lineOut[static_cast<size_t>(row)];
    }
  }
  return out;
}

inline float gradientAt(const Grid2D& g, int row, int col, bool alongX) {
  const auto value = [&](int r, int c) -> float {
    const float v = g.data[static_cast<size_t>(g.index(r, c))];
    return std::isfinite(v) ? v : 0.0f;
  };
  if (alongX) {
    if (g.cols <= 1) return 0.0f;
    if (col == 0) return (value(row, 1) - value(row, 0)) / static_cast<float>(g.resolution);
    if (col == g.cols - 1) {
      return (value(row, col) - value(row, col - 1)) / static_cast<float>(g.resolution);
    }
    return (value(row, col + 1) - value(row, col - 1)) / static_cast<float>(2.0 * g.resolution);
  }
  if (g.rows <= 1) return 0.0f;
  if (row == 0) return (value(1, col) - value(0, col)) / static_cast<float>(g.resolution);
  if (row == g.rows - 1) {
    return (value(row, col) - value(row - 1, col)) / static_cast<float>(g.resolution);
  }
  return (value(row + 1, col) - value(row - 1, col)) / static_cast<float>(2.0 * g.resolution);
}

inline EsdfResult computeEsdf(const Grid2D& occupancy, float obstacleThreshold = 50.0f) {
  occupancy.validate("occupancy");
  EsdfResult out;
  out.distance = makeGrid2D(
      occupancy.rows, occupancy.cols, occupancy.resolution, occupancy.originX, occupancy.originY, 0.0f);
  out.gradX = makeGrid2D(
      occupancy.rows, occupancy.cols, occupancy.resolution, occupancy.originX, occupancy.originY, 0.0f);
  out.gradY = makeGrid2D(
      occupancy.rows, occupancy.cols, occupancy.resolution, occupancy.originX, occupancy.originY, 0.0f);

  const int n = occupancy.rows * occupancy.cols;
  std::vector<uint8_t> obstacles(static_cast<size_t>(n), 0);
  std::vector<uint8_t> freeCells(static_cast<size_t>(n), 0);
  bool anyObstacle = false;
  bool anyFree = false;
  for (int i = 0; i < n; ++i) {
    const bool obstacle = occupancy.data[static_cast<size_t>(i)] >= obstacleThreshold;
    obstacles[static_cast<size_t>(i)] = obstacle ? 1 : 0;
    freeCells[static_cast<size_t>(i)] = obstacle ? 0 : 1;
    anyObstacle = anyObstacle || obstacle;
    anyFree = anyFree || !obstacle;
  }

  if (!anyObstacle || !anyFree) {
    const float value = !anyObstacle
        ? std::numeric_limits<float>::infinity()
        : -std::numeric_limits<float>::infinity();
    std::fill(out.distance.data.begin(), out.distance.data.end(), value);
    return out;
  }

  const auto distObsSq = distanceTransform2D(obstacles, occupancy.rows, occupancy.cols);
  const auto distFreeSq = distanceTransform2D(freeCells, occupancy.rows, occupancy.cols);
  for (int i = 0; i < n; ++i) {
    const bool obstacle = obstacles[static_cast<size_t>(i)] != 0;
    const float cellDist = std::sqrt(obstacle ? distFreeSq[static_cast<size_t>(i)]
                                              : distObsSq[static_cast<size_t>(i)]);
    out.distance.data[static_cast<size_t>(i)] =
        (obstacle ? -cellDist : cellDist) * static_cast<float>(occupancy.resolution);
  }

  for (int row = 0; row < occupancy.rows; ++row) {
    for (int col = 0; col < occupancy.cols; ++col) {
      const int idx = out.distance.index(row, col);
      out.gradX.data[static_cast<size_t>(idx)] = gradientAt(out.distance, row, col, true);
      out.gradY.data[static_cast<size_t>(idx)] = gradientAt(out.distance, row, col, false);
    }
  }
  return out;
}

}  // namespace lingtu::maps::layers
