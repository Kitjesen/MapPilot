/**
 * nav_kernel/terrain_core.hpp -- ROS-free terrain analysis core.
 *
 * Owns rolling voxel terrain analysis around the robot:
 *   1. Rolling voxel grid around robot
 *   2. Stack incoming scans into voxels
 *   3. Downsample + time decay
 *   4. Local ground estimate from observed points
 *   5. Dynamic obstacle filtering (optional)
 *   6. Terrain map generation (obstacle height above ground)
 *
 * Runtime modules own transport, frames, and point cloud packing.
 */
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#if defined(_OPENMP)
#include <omp.h>
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace nav_kernel {



struct TerrainParams {
  // Voxel grid
  double scanVoxelSize = 0.05;
  double terrainVoxelSize = 1.0;
  int terrainVoxelHalfWidth = 10;   // grid is (2*half+1)^2
  std::size_t maxPointsPerVoxel = 512;
  std::size_t maxStoredPoints = 0;

  // Decay
  double decayTime = 2.0;
  double noDecayDis = 4.0;
  double clearingDis = 8.0;

  // Ground estimation
  bool considerDrop = false;

  // Reachable-ground extraction. A height surface is usable only when it is
  // connected to the support surface below the robot. Disconnected high
  // surfaces are retained as diagnostics but never emitted as traversable
  // terrain when this gate is enabled.
  bool checkTerrainConnectivity = false;
  double terrainUnderVehicle = -0.75;
  double terrainConnectionHeight = 0.50;
  double ceilingFilteringHeight = 2.00;
  int terrainConnectivityRadiusCells = 2;
  int groundSeedSearchRadiusCells = 10;  // 2 m at the default 20 cm resolution.
  double maxGroundSeedError = 1.00;

  // Dynamic obstacle
  bool clearDyObs = false;
  double minDyObsDis = 0.3;
  double minDyObsAngle = 0.0;
  double minDyObsRelZ = -0.5;
  double absDyObsRelZThre = 0.2;
  double minDyObsVFOV = -16.0;
  double maxDyObsVFOV = 16.0;
  int minDyObsPointNum = 1;
  int minOutOfFovPointNum = 2;

  // Obstacle thresholds
  double obstacleHeightThre = 0.2;
  bool noDataObstacle = false;
  int noDataBlockSkipNum = 0;
  int minBlockPointNum = 10;
  double vehicleHeight = 1.5;

  // Update thresholds
  int voxelPointUpdateThre = 100;
  double voxelTimeUpdateThre = 2.0;
  double minRelZ = -1.5;
  double maxRelZ = 0.2;
  double disRatioZ = 0.2;

  // Planar grid (finer resolution for ground estimation)
  double planarVoxelSize = 0.2;
  int planarVoxelHalfWidth = 25;  // grid is (2*half+1)^2
  int workerThreads = 2;
};

// ── Result ──

struct TerrainResult {
  // Terrain cloud: each point is (x, y, z, height_above_ground)
  // Stored flat: [x0, y0, z0, h0, x1, y1, z1, h1, ...]
  std::vector<float> terrain_points;
  int n_points = 0;

  // Ground elevation map (planarVoxelWidth x planarVoxelWidth)
  std::vector<float> elevation_map;
  // 0=unobserved/disconnected, 1=connected support surface, -1=ceiling.
  std::vector<std::int8_t> connectivity_map;
  int connected_cells = 0;
  int ceiling_cells = 0;
  int map_width = 0;

  // Vehicle-centric origin of elevation map
  float map_origin_x = 0;
  float map_origin_y = 0;
  float map_resolution = 0;
};

// ── Core Algorithm (stateful --maintains rolling voxel grid) ──

class TerrainAnalysisCore {
public:
  explicit TerrainAnalysisCore(const TerrainParams& params = TerrainParams())
    : p_(params)
  {
    terrainVoxelWidth_ = 2 * p_.terrainVoxelHalfWidth + 1;
    terrainVoxelNum_ = terrainVoxelWidth_ * terrainVoxelWidth_;
    planarVoxelWidth_ = 2 * p_.planarVoxelHalfWidth + 1;
    planarVoxelNum_ = planarVoxelWidth_ * planarVoxelWidth_;

    // Allocate voxel storage
    terrainVoxelCloud_.resize(terrainVoxelNum_);
    terrainVoxelUpdateNum_.resize(terrainVoxelNum_, 0);
    terrainVoxelUpdateTime_.resize(terrainVoxelNum_, 0.0);

    planarVoxelElev_.resize(planarVoxelNum_, 0.0f);
    planarGradientX_.resize(planarVoxelNum_, 0.0f);
    planarGradientY_.resize(planarVoxelNum_, 0.0f);
    planarObserved_.resize(planarVoxelNum_, 0);
    planarVoxelEdge_.resize(planarVoxelNum_, 0);
    planarVoxelDyObs_.resize(planarVoxelNum_, 0);
    planarVoxelConn_.resize(planarVoxelNum_, 0);
    planarPointCount_.resize(planarVoxelNum_, 0);
    paddedCellCount_.resize((planarVoxelWidth_ + 2) * (planarVoxelWidth_ + 2), 0);
    cellOffsets_.resize(planarVoxelNum_ + 1, 0);
    cellWritePos_.resize(planarVoxelNum_, 0);
  }

  /// Update vehicle pose (call before process)
  void updateVehicle(double x, double y, double z,
                     double roll, double pitch, double yaw) {
    vx_ = x; vy_ = y; vz_ = z;
    vroll_ = roll; vpitch_ = pitch; vyaw_ = yaw;

    // Precompute rotation matrix (ZYX euler)
    double cr = std::cos(roll), sr = std::sin(roll);
    double cp = std::cos(pitch), sp = std::sin(pitch);
    double cy = std::cos(yaw), sy = std::sin(yaw);
    R_[0][0] = cy*cp; R_[0][1] = cy*sp*sr - sy*cr; R_[0][2] = cy*sp*cr + sy*sr;
    R_[1][0] = sy*cp; R_[1][1] = sy*sp*sr + cy*cr; R_[1][2] = sy*sp*cr - cy*sr;
    R_[2][0] = -sp;   R_[2][1] = cp*sr;             R_[2][2] = cp*cr;

    // Precompute inverse rotation trig for body-frame FOV check
    dyaw_c_ = static_cast<float>(cy);  dyaw_s_ = static_cast<float>(sy);
    dpitch_c_ = static_cast<float>(cp); dpitch_s_ = static_cast<float>(sp);
    droll_c_ = static_cast<float>(cr);  droll_s_ = static_cast<float>(sr);

    if (noDataInited_ == 0) {
      vrecx_ = vx_; vrecy_ = vy_;
      noDataInited_ = 1;
    }
    if (noDataInited_ == 1) {
      double d = std::hypot(vx_ - vrecx_, vy_ - vrecy_);
      if (d >= p_.noDecayDis) noDataInited_ = 2;
    }
  }

  /// Process a point cloud. Points are Nx4 float (x, y, z, intensity).
  /// timestamp: monotonic time in seconds.
  /// Returns terrain result with obstacle cloud + elevation map.
  TerrainResult process(const float* cloud_xyzi, int n_points, double timestamp) {
    if (!systemInited_) {
      systemInitTime_ = timestamp;
      terrainVoxelShiftX_ =
          static_cast<int>(std::llround(vx_ / p_.terrainVoxelSize));
      terrainVoxelShiftY_ =
          static_cast<int>(std::llround(vy_ / p_.terrainVoxelSize));
      systemInited_ = true;
    }
    double relTime = timestamp - systemInitTime_;

    // 1. Crop points by height + distance
    cropped_.clear();
    float fvx = static_cast<float>(vx_), fvy = static_cast<float>(vy_), fvz = static_cast<float>(vz_);
    float maxDis = static_cast<float>(p_.terrainVoxelSize * (p_.terrainVoxelHalfWidth + 1));
    float maxDisSq = maxDis * maxDis;
    float fRelTime = static_cast<float>(relTime);
    float minRelZ = static_cast<float>(p_.minRelZ);
    float maxRelZ = static_cast<float>(p_.maxRelZ);
    float disRatioZ = static_cast<float>(p_.disRatioZ);

    // Quick reject: if disRatioZ==0, avoid sqrt entirely
    if (disRatioZ == 0.0f) {
      for (int i = 0; i < n_points; i++) {
        float px = cloud_xyzi[i*4 + 0];
        float py = cloud_xyzi[i*4 + 1];
        float pz = cloud_xyzi[i*4 + 2];
        float rx = px - fvx, ry = py - fvy;
        if (rx * rx + ry * ry >= maxDisSq) continue;
        float relz = pz - fvz;
        if (relz > minRelZ && relz < maxRelZ) {
          cropped_.push_back({px, py, pz, fRelTime});
        }
      }
    } else {
      // Use fast inverse-sqrt approximation to avoid per-point sqrt
      for (int i = 0; i < n_points; i++) {
        float px = cloud_xyzi[i*4 + 0];
        float py = cloud_xyzi[i*4 + 1];
        float pz = cloud_xyzi[i*4 + 2];
        float rx = px - fvx, ry = py - fvy;
        float disSq = rx * rx + ry * ry;
        if (disSq >= maxDisSq) continue;
        float dis = std::sqrt(disSq);
        float relz = pz - fvz;
        float margin = disRatioZ * dis;
        if (relz > minRelZ - margin && relz < maxRelZ + margin) {
          cropped_.push_back({px, py, pz, fRelTime});
        }
      }
    }

    // 2. Rolling voxel grid shift
    shiftGrid();

    // 3. Stack cropped points into voxels anchored at world-snapped grid center
    const double cenX = p_.terrainVoxelSize * terrainVoxelShiftX_;
    const double cenY = p_.terrainVoxelSize * terrainVoxelShiftY_;
    for (auto& pt : cropped_) {
      const int ix = voxelIndex(pt.x, cenX, p_.terrainVoxelSize, p_.terrainVoxelHalfWidth);
      const int iy = voxelIndex(pt.y, cenY, p_.terrainVoxelSize, p_.terrainVoxelHalfWidth);
      if (ix >= 0 && ix < terrainVoxelWidth_ && iy >= 0 && iy < terrainVoxelWidth_) {
        int idx = terrainVoxelWidth_ * ix + iy;
        terrainVoxelCloud_[idx].push_back(pt);
        terrainVoxelUpdateNum_[idx]++;
      }
    }

    // 4. Filter voxels (downsample + decay)
    filterVoxels(relTime);

    // 5. Ground estimation (iterates nearby +/-5 voxels directly)
    estimateGround();

    // 6. Generate terrain result
    return generateResult(relTime);
  }

  /// Clear all accumulated data
  void clear() {
    for (auto& vc : terrainVoxelCloud_) vc.clear();
    std::fill(terrainVoxelUpdateNum_.begin(), terrainVoxelUpdateNum_.end(), 0);
    std::fill(terrainVoxelUpdateTime_.begin(), terrainVoxelUpdateTime_.end(), 0.0);
    noDataInited_ = 0;
    systemInited_ = false;
    terrainVoxelShiftX_ = 0;
    terrainVoxelShiftY_ = 0;
  }

  const TerrainParams& params() const { return p_; }

  std::size_t storedPointCount() const {
    std::size_t count = 0;
    for (const auto& voxel : terrainVoxelCloud_) {
      count += voxel.size();
    }
    return count;
  }

private:
  struct Point4 { float x, y, z, t; };

  struct CompactEntry {
    int kx = 0;
    int ky = 0;
    int kz = 0;
    std::uint32_t idx = 0;

    bool operator<(const CompactEntry& other) const {
      if (kx != other.kx) return kx < other.kx;
      if (ky != other.ky) return ky < other.ky;
      if (kz != other.kz) return kz < other.kz;
      return idx < other.idx;
    }
  };

  struct CellEntry {
    int ix = 0;
    int iy = 0;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
  };

  struct NeighborSample {
    double x{0.0};
    double y{0.0};
    double z{0.0};
  };

  TerrainParams p_;

  // Grid dimensions
  int terrainVoxelWidth_ = 0;
  int terrainVoxelNum_ = 0;
  int planarVoxelWidth_ = 0;
  int planarVoxelNum_ = 0;

  // Rolling voxel grid
  std::vector<std::vector<Point4>> terrainVoxelCloud_;
  std::vector<int> terrainVoxelUpdateNum_;
  std::vector<double> terrainVoxelUpdateTime_;
  int terrainVoxelShiftX_ = 0;
  int terrainVoxelShiftY_ = 0;

  // Planar grid for ground estimation
  std::vector<float> planarVoxelElev_;
  std::vector<float> planarGradientX_;
  std::vector<float> planarGradientY_;
  std::vector<std::uint8_t> planarObserved_;
  std::vector<int> planarVoxelEdge_;
  std::vector<int> planarVoxelDyObs_;
  std::vector<std::int8_t> planarVoxelConn_;
  std::vector<int> planarPointCount_;
  std::vector<int> paddedCellCount_;
  std::vector<int> cellOffsets_;
  std::vector<int> cellWritePos_;
  std::vector<std::array<float, 3>> flatCellPoints_;
  std::vector<CellEntry> cellEntries_;
  std::vector<float> medianScratch_;
  std::vector<int> bfsQueue_;

  // Vehicle state
  double vx_ = 0, vy_ = 0, vz_ = 0;
  double vroll_ = 0, vpitch_ = 0, vyaw_ = 0;
  double R_[3][3] = {};
  double vrecx_ = 0, vrecy_ = 0;
  int noDataInited_ = 0;

  // Precomputed body-frame rotation (inverse ZYX) for dynamic obstacle FOV check
  float dyaw_c_ = 1, dyaw_s_ = 0;
  float dpitch_c_ = 1, dpitch_s_ = 0;
  float droll_c_ = 1, droll_s_ = 0;

  // System time
  bool systemInited_ = false;
  double systemInitTime_ = 0;

  // Scratch buffers
  std::vector<Point4> cropped_;

  static float median(std::vector<float>& values) {
    if (values.empty()) return std::numeric_limits<float>::quiet_NaN();
    const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2U);
    std::nth_element(values.begin(), middle, values.end());
    if (values.size() % 2U != 0U) return *middle;
    const auto lower = std::max_element(values.begin(), middle);
    return 0.5F * (*lower + *middle);
  }

  // Two-pass centered planar least-squares fit with zero heap allocations.
  static bool fitCellGroundPlane(
      const std::array<float, 3>* cell_begin,
      const std::array<float, 3>* cell_end,
      double center_x,
      double center_y,
      double cell_elev,
      double height_thre,
      const NeighborSample* neighbors,
      int neighbor_count,
      float& out_grad_x,
      float& out_grad_y) {
    double mx = 0.0;
    double my = 0.0;
    double mz = 0.0;
    int count = 0;
    for (const auto* it = cell_begin; it != cell_end; ++it) {
      const double pz = static_cast<double>((*it)[2]);
      if (std::abs(pz - cell_elev) > height_thre) continue;
      mx += static_cast<double>((*it)[0]) - center_x;
      my += static_cast<double>((*it)[1]) - center_y;
      mz += pz;
      ++count;
    }
    for (int j = 0; j < neighbor_count; ++j) {
      mx += neighbors[j].x;
      my += neighbors[j].y;
      mz += neighbors[j].z;
      ++count;
    }
    if (count < 3) return false;

    const double dcount = static_cast<double>(count);
    mx /= dcount;
    my /= dcount;
    mz /= dcount;

    double xx = 0.0;
    double yy = 0.0;
    double xy = 0.0;
    double xz = 0.0;
    double yz = 0.0;
    for (const auto* it = cell_begin; it != cell_end; ++it) {
      const double pz = static_cast<double>((*it)[2]);
      if (std::abs(pz - cell_elev) > height_thre) continue;
      const double x = (static_cast<double>((*it)[0]) - center_x) - mx;
      const double y = (static_cast<double>((*it)[1]) - center_y) - my;
      const double z = pz - mz;
      xx += x * x;
      yy += y * y;
      xy += x * y;
      xz += x * z;
      yz += y * z;
    }
    for (int j = 0; j < neighbor_count; ++j) {
      const double x = neighbors[j].x - mx;
      const double y = neighbors[j].y - my;
      const double z = neighbors[j].z - mz;
      xx += x * x;
      yy += y * y;
      xy += x * y;
      xz += x * z;
      yz += y * z;
    }
    const double determinant = xx * yy - xy * xy;
    if (determinant < 1e-9) return false;
    const double gx = (xz * yy - yz * xy) / determinant;
    const double gy = (yz * xx - xz * xy) / determinant;
    const double gz = mz - gx * mx - gy * my;
    if (!std::isfinite(gx) || !std::isfinite(gy) || !std::isfinite(gz)) return false;
    out_grad_x = static_cast<float>(gx);
    out_grad_y = static_cast<float>(gy);
    return true;
  }
  static int voxelIndex(double coord, double origin, double size, int half_width) {
    return static_cast<int>(std::floor((coord - origin + 0.5 * size) / size)) + half_width;
  }

  void shiftGrid() {
    double cenX = p_.terrainVoxelSize * terrainVoxelShiftX_;
    double cenY = p_.terrainVoxelSize * terrainVoxelShiftY_;
    int w = terrainVoxelWidth_;

    while (vx_ - cenX < -p_.terrainVoxelSize) {
      for (int iy = 0; iy < w; iy++) {
        auto tmp = std::move(terrainVoxelCloud_[w * (w - 1) + iy]);
        for (int ix = w - 1; ix >= 1; ix--) {
          const int dst = w * ix + iy;
          const int src = w * (ix - 1) + iy;
          terrainVoxelCloud_[dst] = std::move(terrainVoxelCloud_[src]);
          terrainVoxelUpdateNum_[dst] = terrainVoxelUpdateNum_[src];
          terrainVoxelUpdateTime_[dst] = terrainVoxelUpdateTime_[src];
        }
        tmp.clear();
        terrainVoxelCloud_[iy] = std::move(tmp);
        terrainVoxelUpdateNum_[iy] = 0;
        terrainVoxelUpdateTime_[iy] = 0.0;
      }
      terrainVoxelShiftX_--;
      cenX = p_.terrainVoxelSize * terrainVoxelShiftX_;
    }
    while (vx_ - cenX > p_.terrainVoxelSize) {
      for (int iy = 0; iy < w; iy++) {
        auto tmp = std::move(terrainVoxelCloud_[iy]);
        for (int ix = 0; ix < w - 1; ix++) {
          const int dst = w * ix + iy;
          const int src = w * (ix + 1) + iy;
          terrainVoxelCloud_[dst] = std::move(terrainVoxelCloud_[src]);
          terrainVoxelUpdateNum_[dst] = terrainVoxelUpdateNum_[src];
          terrainVoxelUpdateTime_[dst] = terrainVoxelUpdateTime_[src];
        }
        tmp.clear();
        const int edge = w * (w - 1) + iy;
        terrainVoxelCloud_[edge] = std::move(tmp);
        terrainVoxelUpdateNum_[edge] = 0;
        terrainVoxelUpdateTime_[edge] = 0.0;
      }
      terrainVoxelShiftX_++;
      cenX = p_.terrainVoxelSize * terrainVoxelShiftX_;
    }
    while (vy_ - cenY < -p_.terrainVoxelSize) {
      for (int ix = 0; ix < w; ix++) {
        auto tmp = std::move(terrainVoxelCloud_[w * ix + (w - 1)]);
        for (int iy = w - 1; iy >= 1; iy--) {
          const int dst = w * ix + iy;
          const int src = w * ix + (iy - 1);
          terrainVoxelCloud_[dst] = std::move(terrainVoxelCloud_[src]);
          terrainVoxelUpdateNum_[dst] = terrainVoxelUpdateNum_[src];
          terrainVoxelUpdateTime_[dst] = terrainVoxelUpdateTime_[src];
        }
        tmp.clear();
        const int edge = w * ix;
        terrainVoxelCloud_[edge] = std::move(tmp);
        terrainVoxelUpdateNum_[edge] = 0;
        terrainVoxelUpdateTime_[edge] = 0.0;
      }
      terrainVoxelShiftY_--;
      cenY = p_.terrainVoxelSize * terrainVoxelShiftY_;
    }
    while (vy_ - cenY > p_.terrainVoxelSize) {
      for (int ix = 0; ix < w; ix++) {
        auto tmp = std::move(terrainVoxelCloud_[w * ix]);
        for (int iy = 0; iy < w - 1; iy++) {
          const int dst = w * ix + iy;
          const int src = w * ix + (iy + 1);
          terrainVoxelCloud_[dst] = std::move(terrainVoxelCloud_[src]);
          terrainVoxelUpdateNum_[dst] = terrainVoxelUpdateNum_[src];
          terrainVoxelUpdateTime_[dst] = terrainVoxelUpdateTime_[src];
        }
        tmp.clear();
        const int edge = w * ix + (w - 1);
        terrainVoxelCloud_[edge] = std::move(tmp);
        terrainVoxelUpdateNum_[edge] = 0;
        terrainVoxelUpdateTime_[edge] = 0.0;
      }
      terrainVoxelShiftY_++;
      cenY = p_.terrainVoxelSize * terrainVoxelShiftY_;
    }
  }

  void filterVoxels(double relTime) {
    // Hoist constants outside the loop
    float fvx = static_cast<float>(vx_), fvy = static_cast<float>(vy_), fvz = static_cast<float>(vz_);
    float noDecayDisSq = static_cast<float>(p_.noDecayDis * p_.noDecayDis);
    float decayTime = static_cast<float>(p_.decayTime);
    float fRelTime = static_cast<float>(relTime);
    float minRelZ = static_cast<float>(p_.minRelZ);
    float maxRelZ = static_cast<float>(p_.maxRelZ);
    float disRatioZ = static_cast<float>(p_.disRatioZ);
    int pointThre = p_.voxelPointUpdateThre;
    double timeThre = p_.voxelTimeUpdateThre;

    // Each voxel is independent -- parallel-safe with thread-local scratch buffers.
    const int workerThreads = std::clamp(p_.workerThreads, 1, 4);
    (void)workerThreads;
    #pragma omp parallel num_threads(workerThreads) if(terrainVoxelNum_ >= 100 && workerThreads > 1)
    {
      std::vector<Point4> filtered;
      std::vector<CompactEntry> compact_scratch;
      std::vector<Point4> compact_out;
      #pragma omp for schedule(static, 16)
      for (int idx = 0; idx < terrainVoxelNum_; idx++) {
        auto& vc = terrainVoxelCloud_[idx];
        const bool over_limit =
            p_.maxPointsPerVoxel > 0 && vc.size() > p_.maxPointsPerVoxel;
        if (!over_limit && terrainVoxelUpdateNum_[idx] < pointThre &&
            relTime - terrainVoxelUpdateTime_[idx] < timeThre)
          continue;

        filtered.clear();
        filtered.reserve(vc.size());
        if (disRatioZ == 0.0f) {
          for (const auto& pt : vc) {
            float dx = pt.x - fvx, dy = pt.y - fvy;
            float disSq = dx * dx + dy * dy;
            if (fRelTime - pt.t >= decayTime && disSq >= noDecayDisSq) continue;
            float relz = pt.z - fvz;
            if (relz > minRelZ && relz < maxRelZ) {
              filtered.push_back(pt);
            }
          }
        } else {
          for (const auto& pt : vc) {
            float dx = pt.x - fvx, dy = pt.y - fvy;
            float disSq = dx * dx + dy * dy;
            if (fRelTime - pt.t >= decayTime && disSq >= noDecayDisSq) continue;
            float dis = std::sqrt(disSq);
            float relz = pt.z - fvz;
            float margin = disRatioZ * dis;
            if (relz > minRelZ - margin && relz < maxRelZ + margin) {
              filtered.push_back(pt);
            }
          }
        }
        compactPointsTo(filtered, p_.maxPointsPerVoxel, p_.maxPointsPerVoxel > 0,
                        compact_scratch, compact_out);
        vc.assign(filtered.begin(), filtered.end());
        terrainVoxelUpdateNum_[idx] = 0;
        terrainVoxelUpdateTime_[idx] = relTime;
      }
    }
    enforceGlobalPointLimit();
  }

  void compactPointsTo(
      std::vector<Point4>& points,
      std::size_t limit,
      bool bounded,
      std::vector<CompactEntry>& scratch,
      std::vector<Point4>& out) const {
    if (points.empty()) {
      return;
    }
    if (bounded && limit == 0) {
      points.clear();
      return;
    }
    double leaf = std::max(0.01, p_.scanVoxelSize);
    std::size_t previous_size = std::numeric_limits<std::size_t>::max();
    for (;;) {
      const double inv = 1.0 / leaf;
      scratch.resize(points.size());
      for (std::size_t i = 0; i < points.size(); ++i) {
        const auto& point = points[i];
        scratch[i] = CompactEntry{
            static_cast<int>(std::floor(static_cast<double>(point.x) * inv)),
            static_cast<int>(std::floor(static_cast<double>(point.y) * inv)),
            static_cast<int>(std::floor(static_cast<double>(point.z) * inv)),
            static_cast<std::uint32_t>(i),
        };
      }
      std::sort(scratch.begin(), scratch.end());

      std::size_t unique_count = 1;
      for (std::size_t i = 1; i < scratch.size(); ++i) {
        if (scratch[i].kx != scratch[i - 1].kx ||
            scratch[i].ky != scratch[i - 1].ky ||
            scratch[i].kz != scratch[i - 1].kz) {
          ++unique_count;
        }
      }
      if (!bounded || unique_count <= limit) {
        out.clear();
        out.reserve(unique_count);
        std::size_t run_start = 0;
        while (run_start < scratch.size()) {
          const auto& first = scratch[run_start];
          Point4 best = points[first.idx];
          std::size_t i = run_start + 1;
          while (i < scratch.size() &&
                 scratch[i].kx == first.kx &&
                 scratch[i].ky == first.ky &&
                 scratch[i].kz == first.kz) {
            const Point4& point = points[scratch[i].idx];
            const bool higher = point.z > best.z + 1e-4f;
            const bool same_height = std::abs(point.z - best.z) <= 1e-4f;
            if (higher || (same_height && point.t > best.t)) {
              best = point;
            }
            ++i;
          }
          out.push_back(best);
          run_start = i;
        }
        points.swap(out);
        return;
      }
      const double ratio = std::cbrt(
          static_cast<double>(unique_count) / static_cast<double>(limit));
      leaf *= unique_count >= previous_size ? 2.0 : std::max(1.15, ratio);
      previous_size = unique_count;
    }
  }

  void enforceGlobalPointLimit() {
    const std::size_t limit = p_.maxStoredPoints;
    if (limit == 0) {
      return;
    }
    const std::size_t total = storedPointCount();
    if (total <= limit) {
      return;
    }

    std::vector<int> active;
    active.reserve(terrainVoxelCloud_.size());
    for (int idx = 0; idx < terrainVoxelNum_; ++idx) {
      if (!terrainVoxelCloud_[idx].empty()) {
        active.push_back(idx);
      }
    }
    std::sort(active.begin(), active.end(), [&](int a, int b) {
      const int ax = a / terrainVoxelWidth_ - p_.terrainVoxelHalfWidth;
      const int ay = a % terrainVoxelWidth_ - p_.terrainVoxelHalfWidth;
      const int bx = b / terrainVoxelWidth_ - p_.terrainVoxelHalfWidth;
      const int by = b % terrainVoxelWidth_ - p_.terrainVoxelHalfWidth;
      const int ad = ax * ax + ay * ay;
      const int bd = bx * bx + by * by;
      return ad == bd ? a < b : ad < bd;
    });

    std::vector<std::size_t> targets(terrainVoxelCloud_.size(), 0);
    if (limit < active.size()) {
      for (std::size_t i = 0; i < limit; ++i) {
        targets[active[i]] = 1;
      }
    } else {
      std::size_t remaining = limit - active.size();
      std::size_t extra_total = total - active.size();
      for (const int idx : active) {
        targets[idx] = 1;
        if (extra_total == 0) {
          continue;
        }
        const std::size_t capacity = terrainVoxelCloud_[idx].size() - 1;
        const std::size_t extra = capacity * remaining / extra_total;
        targets[idx] += std::min(capacity, extra);
      }
      std::size_t assigned = 0;
      for (const int idx : active) {
        assigned += targets[idx];
      }
      remaining = limit - std::min(limit, assigned);
      for (const int idx : active) {
        if (remaining == 0) {
          break;
        }
        if (targets[idx] < terrainVoxelCloud_[idx].size()) {
          ++targets[idx];
          --remaining;
        }
      }
    }

    std::vector<CompactEntry> compact_scratch;
    std::vector<Point4> compact_out;
    for (const int idx : active) {
      compactPointsTo(terrainVoxelCloud_[idx], targets[idx], true, compact_scratch, compact_out);
    }
  }

  void estimateGround() {
    const int pw = planarVoxelWidth_;
    const int paddedW = pw + 2;
    std::fill(planarVoxelElev_.begin(), planarVoxelElev_.end(),
              std::numeric_limits<float>::quiet_NaN());
    std::fill(planarGradientX_.begin(), planarGradientX_.end(), 0.0f);
    std::fill(planarGradientY_.begin(), planarGradientY_.end(), 0.0f);
    std::fill(planarObserved_.begin(), planarObserved_.end(), std::uint8_t{0});
    if (p_.clearDyObs) {
      std::fill(planarVoxelDyObs_.begin(), planarVoxelDyObs_.end(), 0);
    }
    std::fill(paddedCellCount_.begin(), paddedCellCount_.end(), 0);
    cellEntries_.clear();

    const int hw = p_.terrainVoxelHalfWidth;
    const int ix_min = std::max(0, hw - 5);
    const int ix_max = std::min(terrainVoxelWidth_ - 1, hw + 5);
    const float fvz = static_cast<float>(vz_);

    for (int vx_idx = ix_min; vx_idx <= ix_max; ++vx_idx) {
      for (int vy_idx = ix_min; vy_idx <= ix_max; ++vy_idx) {
        const auto& vc = terrainVoxelCloud_[terrainVoxelWidth_ * vx_idx + vy_idx];
        for (const auto& pt : vc) {
          const float relz = pt.z - fvz;
          if (relz <= p_.minRelZ || relz >= p_.maxRelZ) continue;
          const int ix = voxelIndex(pt.x, vx_, p_.planarVoxelSize, p_.planarVoxelHalfWidth);
          const int iy = voxelIndex(pt.y, vy_, p_.planarVoxelSize, p_.planarVoxelHalfWidth);
          // Count 1-cell border halo too so edge cells keep exact 3x3 neighborhood density.
          if (ix >= -1 && ix <= pw && iy >= -1 && iy <= pw) {
            paddedCellCount_[(ix + 1) * paddedW + (iy + 1)]++;
          }
          if (ix >= 0 && ix < pw && iy >= 0 && iy < pw) {
            const int index = pw * ix + iy;
            planarObserved_[index] = 1;
            cellEntries_.push_back({ix, iy, pt.x, pt.y, pt.z});
            if (p_.clearDyObs) {
              accumulateDynamicObstacleEvidence(pt, index);
            }
          }
        }
      }
    }

    int offset = 0;
    for (int nx = 0; nx < pw; ++nx) {
      const int r0 = nx * paddedW;
      const int r1 = (nx + 1) * paddedW;
      const int r2 = (nx + 2) * paddedW;
      const int row_base = pw * nx;
      for (int ny = 0; ny < pw; ++ny) {
        const int idx = row_base + ny;
        cellOffsets_[idx] = offset;
        cellWritePos_[idx] = offset;
        offset += paddedCellCount_[r1 + ny + 1];
        planarPointCount_[idx] =
            paddedCellCount_[r0 + ny] + paddedCellCount_[r0 + ny + 1] + paddedCellCount_[r0 + ny + 2] +
            paddedCellCount_[r1 + ny] + paddedCellCount_[r1 + ny + 1] + paddedCellCount_[r1 + ny + 2] +
            paddedCellCount_[r2 + ny] + paddedCellCount_[r2 + ny + 1] + paddedCellCount_[r2 + ny + 2];
      }
    }
    cellOffsets_[planarVoxelNum_] = offset;
    flatCellPoints_.resize(static_cast<std::size_t>(offset));
    for (const auto& entry : cellEntries_) {
      const int idx = pw * entry.ix + entry.iy;
      flatCellPoints_[static_cast<std::size_t>(cellWritePos_[idx]++)] = {entry.x, entry.y, entry.z};
    }

    if (p_.clearDyObs) {
      for (const auto& pt : cropped_) {
        const int ix = voxelIndex(pt.x, vx_, p_.planarVoxelSize, p_.planarVoxelHalfWidth);
        const int iy = voxelIndex(pt.y, vy_, p_.planarVoxelSize, p_.planarVoxelHalfWidth);
        if (ix < 0 || ix >= pw || iy < 0 || iy >= pw) continue;

        const float dx = pt.x - static_cast<float>(vx_);
        const float dy = pt.y - static_cast<float>(vy_);
        const float dz = pt.z - static_cast<float>(vz_);
        const float dis = std::sqrt(dx * dx + dy * dy);
        const float angle = std::atan2(
            dz - static_cast<float>(p_.minDyObsRelZ),
            std::max(dis, 1e-6f)) * 180.0f / static_cast<float>(M_PI);
        if (angle > static_cast<float>(p_.minDyObsAngle)) {
          planarVoxelDyObs_[pw * ix + iy] = 0;
        }
      }
    }

    for (int i = 0; i < planarVoxelNum_; ++i) {
      if (planarObserved_[i] != 0) {
        const int begin = cellOffsets_[i];
        const int end = cellOffsets_[i + 1];
        medianScratch_.resize(static_cast<std::size_t>(end - begin));
        for (int k = begin; k < end; ++k) {
          medianScratch_[static_cast<std::size_t>(k - begin)] =
              flatCellPoints_[static_cast<std::size_t>(k)][2];
        }
        planarVoxelElev_[i] = median(medianScratch_);
      }
    }

    // Estimate only the support height and its local direction. The planner
    // does not expose a second surface result or residual map.
    const int radius = 1;
    for (int index = 0; index < planarVoxelNum_; ++index) {
      if (planarObserved_[index] == 0 || !std::isfinite(planarVoxelElev_[index])) continue;
      const int cell_x = index / pw;
      const int cell_y = index % pw;
      const double center_x = vx_ + (cell_x - p_.planarVoxelHalfWidth) * p_.planarVoxelSize;
      const double center_y = vy_ + (cell_y - p_.planarVoxelHalfWidth) * p_.planarVoxelSize;
      NeighborSample neighbors[8];
      int neighbor_count = 0;
      for (int dx = -radius; dx <= radius; ++dx) {
        for (int dy = -radius; dy <= radius; ++dy) {
          if (dx == 0 && dy == 0) continue;
          const int x = cell_x + dx;
          const int y = cell_y + dy;
          if (x < 0 || x >= pw || y < 0 || y >= pw) continue;
          const int neighbor = pw * x + y;
          if (planarObserved_[neighbor] == 0 || !std::isfinite(planarVoxelElev_[neighbor])) continue;
          neighbors[neighbor_count++] = {
              static_cast<double>(dx) * p_.planarVoxelSize,
              static_cast<double>(dy) * p_.planarVoxelSize,
              static_cast<double>(planarVoxelElev_[neighbor]),
          };
        }
      }
      const std::array<float, 3>* cell_begin =
          flatCellPoints_.data() + cellOffsets_[index];
      const std::array<float, 3>* cell_end =
          flatCellPoints_.data() + cellOffsets_[index + 1];
      float gx = 0.0f;
      float gy = 0.0f;
      if (fitCellGroundPlane(
              cell_begin, cell_end, center_x, center_y,
              static_cast<double>(planarVoxelElev_[index]),
              p_.obstacleHeightThre, neighbors, neighbor_count, gx, gy)) {
        // Keep the cell's observed median as the height anchor. The fit only
        // supplies the local direction, so one sparse return cannot pull the
        // whole support surface down or up.
        planarGradientX_[index] = gx;
        planarGradientY_[index] = gy;
      } else {
        planarVoxelElev_[index] = std::numeric_limits<float>::quiet_NaN();
      }
    }
    computeTerrainConnectivity();
  }

  bool hasGroundSupport(int index) const {
    return planarObserved_[index] != 0 && std::isfinite(planarVoxelElev_[index]);
  }

  void computeTerrainConnectivity() {
    std::fill(planarVoxelConn_.begin(), planarVoxelConn_.end(), 0);
    if (!p_.checkTerrainConnectivity) {
      for (int index = 0; index < planarVoxelNum_; ++index) {
        if (hasGroundSupport(index)) {
          planarVoxelConn_[index] = 1;
        }
      }
      return;
    }

    const int width = planarVoxelWidth_;
    const int half = p_.planarVoxelHalfWidth;
    const float expected_ground =
        static_cast<float>(vz_ + p_.terrainUnderVehicle);
    const int seed_radius = std::max(0, p_.groundSeedSearchRadiusCells);
    int seed = -1;
    float seed_error = std::numeric_limits<float>::infinity();
    for (int dx = -seed_radius; dx <= seed_radius; ++dx) {
      for (int dy = -seed_radius; dy <= seed_radius; ++dy) {
        const int x = half + dx;
        const int y = half + dy;
        if (x < 0 || x >= width || y < 0 || y >= width) {
          continue;
        }
        const int index = width * x + y;
        if (!hasGroundSupport(index)) {
          continue;
        }
        const float error = std::fabs(planarVoxelElev_[index] - expected_ground);
        if (error < seed_error) {
          seed = index;
          seed_error = error;
        }
      }
    }
    if (seed >= 0 && seed_error > static_cast<float>(p_.maxGroundSeedError)) {
      seed = -1;
    }
    if (seed < 0) {
      // An expected body height is a reference for unknown obstacles, not an
      // observation from which modeled support connectivity can originate.
      return;
    }

    const int radius = std::max(1, p_.terrainConnectivityRadiusCells);
    const int radius_sq = radius * radius;
    const float max_step = static_cast<float>(
        std::max(0.0, p_.terrainConnectionHeight));
    bfsQueue_.clear();
    planarVoxelConn_[seed] = 1;
    bfsQueue_.push_back(seed);
    for (std::size_t head = 0; head < bfsQueue_.size(); ++head) {
      const int current = bfsQueue_[head];
      const int current_x = current / width;
      const int current_y = current % width;
      for (int dx = -radius; dx <= radius; ++dx) {
        for (int dy = -radius; dy <= radius; ++dy) {
          if ((dx == 0 && dy == 0) || dx * dx + dy * dy > radius_sq) {
            continue;
          }
          const int x = current_x + dx;
          const int y = current_y + dy;
          if (x < 0 || x >= width || y < 0 || y >= width) {
            continue;
          }
          const int next = width * x + y;
          if (planarVoxelConn_[next] != 0 || !hasGroundSupport(next)) {
            continue;
          }
          if (std::fabs(planarVoxelElev_[current] - planarVoxelElev_[next]) <=
              max_step) {
            planarVoxelConn_[next] = 1;
            bfsQueue_.push_back(next);
          }
        }
      }
    }

    const float ceiling_step = static_cast<float>(
        std::max(p_.terrainConnectionHeight, p_.ceilingFilteringHeight));
    for (int index = 0; index < planarVoxelNum_; ++index) {
      if (planarVoxelConn_[index] != 0 || !hasGroundSupport(index)) {
        continue;
      }
      const int cell_x = index / width;
      const int cell_y = index % width;
      float nearest_connected_delta = std::numeric_limits<float>::infinity();
      for (int dx = -radius; dx <= radius; ++dx) {
        for (int dy = -radius; dy <= radius; ++dy) {
          if (dx * dx + dy * dy > radius_sq) {
            continue;
          }
          const int x = cell_x + dx;
          const int y = cell_y + dy;
          if (x < 0 || x >= width || y < 0 || y >= width) {
            continue;
          }
          const int neighbor = width * x + y;
          if (planarVoxelConn_[neighbor] == 1) {
            nearest_connected_delta = std::min(
                nearest_connected_delta,
                std::fabs(planarVoxelElev_[index] - planarVoxelElev_[neighbor]));
          }
        }
      }
      if (nearest_connected_delta >= ceiling_step &&
          std::isfinite(nearest_connected_delta)) {
        planarVoxelConn_[index] = -1;
      }
    }
  }

  TerrainResult generateResult(double relTime) {
    (void)relTime;
    TerrainResult res;
    int pw = planarVoxelWidth_;
    res.map_width = pw;
    res.map_origin_x = (float)vx_;
    res.map_origin_y = (float)vy_;
    res.map_resolution = (float)p_.planarVoxelSize;
    res.elevation_map.assign(planarVoxelElev_.begin(), planarVoxelElev_.end());
    res.connectivity_map.assign(planarVoxelConn_.begin(), planarVoxelConn_.end());
    if (p_.checkTerrainConnectivity) {
      const float nan = std::numeric_limits<float>::quiet_NaN();
      for (int index = 0; index < planarVoxelNum_; ++index) {
        if (planarVoxelConn_[index] == 1) {
          if (hasGroundSupport(index)) {
            ++res.connected_cells;
          }
        } else {
          res.elevation_map[index] = nan;
          if (planarVoxelConn_[index] < 0) {
            ++res.ceiling_cells;
          }
        }
      }
    }

    res.terrain_points.reserve(cellEntries_.size() * 4U);
    for (const auto& entry : cellEntries_) {
      const int ix = entry.ix;
      const int iy = entry.iy;
      const int vidx = pw * ix + iy;
      const bool unsupported = !hasGroundSupport(vidx);
      if (!unsupported && p_.checkTerrainConnectivity && planarVoxelConn_[vidx] != 1) {
        continue;
      }
      if (p_.clearDyObs && planarVoxelDyObs_[vidx] >= p_.minDyObsPointNum) {
        continue;
      }
      float disZ;
      if (unsupported) {
        // A sparse return cannot certify ground, but remains obstacle
        // evidence. Keep it separate from the observed support elevation.
        const float height = entry.z - static_cast<float>(vz_ + p_.terrainUnderVehicle);
        if (p_.checkTerrainConnectivity && height >= p_.ceilingFilteringHeight) continue;
        disZ = std::max(static_cast<float>(p_.obstacleHeightThre),
                       std::min(height, static_cast<float>(p_.vehicleHeight)));
      } else {
        const double center_x = vx_ + (ix - p_.planarVoxelHalfWidth) * p_.planarVoxelSize;
        const double center_y = vy_ + (iy - p_.planarVoxelHalfWidth) * p_.planarVoxelSize;
        const float ground_z = planarVoxelElev_[vidx] +
            planarGradientX_[vidx] * static_cast<float>(entry.x - center_x) +
            planarGradientY_[vidx] * static_cast<float>(entry.y - center_y);
        disZ = entry.z - ground_z;
        if (disZ < 0.0F && disZ >= -0.04F) disZ = 0.0F;
        if (p_.considerDrop) disZ = std::fabs(disZ);
      }

      const int nPts = planarPointCount_[vidx];
      if (disZ >= 0 && (unsupported || disZ < p_.vehicleHeight) &&
          nPts >= p_.minBlockPointNum) {
        res.terrain_points.push_back(entry.x);
        res.terrain_points.push_back(entry.y);
        res.terrain_points.push_back(entry.z);
        res.terrain_points.push_back(disZ);  // height above ground
        res.n_points++;
      }
    }
    appendNoDataObstacles(res);
    return res;
  }

  void accumulateDynamicObstacleEvidence(const Point4& pt, int voxel_idx) {
    const float dx = pt.x - static_cast<float>(vx_);
    const float dy = pt.y - static_cast<float>(vy_);
    const float dz = pt.z - static_cast<float>(vz_);
    const float dis = std::sqrt(dx * dx + dy * dy);
    if (dis > static_cast<float>(p_.minDyObsDis)) {
      const float angle = std::atan2(
          dz - static_cast<float>(p_.minDyObsRelZ),
          std::max(dis, 1e-6f)) * 180.0f / static_cast<float>(M_PI);
      if (angle <= static_cast<float>(p_.minDyObsAngle)) {
        return;
      }
      // Use precomputed body-frame rotation (constant per frame)
      const float x2 = dx * dyaw_c_ + dy * dyaw_s_;
      const float y2 = -dx * dyaw_s_ + dy * dyaw_c_;
      const float z2 = dz;
      const float x3 = x2 * dpitch_c_ - z2 * dpitch_s_;
      const float y3 = y2;
      const float z3 = x2 * dpitch_s_ + z2 * dpitch_c_;
      const float x4 = x3;
      const float y4 = y3 * droll_c_ + z3 * droll_s_;
      const float z4 = -y3 * droll_s_ + z3 * droll_c_;
      const float dis4 = std::sqrt(x4 * x4 + y4 * y4);
      const float angle4 =
          std::atan2(z4, std::max(dis4, 1e-6f)) * 180.0f / static_cast<float>(M_PI);
      if ((angle4 > static_cast<float>(p_.minDyObsVFOV) &&
           angle4 < static_cast<float>(p_.maxDyObsVFOV)) ||
          std::fabs(z4) < static_cast<float>(p_.absDyObsRelZThre)) {
        planarVoxelDyObs_[voxel_idx]++;
      }
    } else {
      planarVoxelDyObs_[voxel_idx] += p_.minDyObsPointNum;
    }
  }

  void appendNoDataObstacles(TerrainResult& res) {
    if (!p_.noDataObstacle || noDataInited_ != 2) {
      return;
    }
    std::fill(planarVoxelEdge_.begin(), planarVoxelEdge_.end(), 0);
    const int pw = planarVoxelWidth_;
    for (int i = 0; i < planarVoxelNum_; ++i) {
      if (planarPointCount_[i] < p_.minBlockPointNum) {
        planarVoxelEdge_[i] = 1;
      }
    }
    for (int skip = 0; skip < p_.noDataBlockSkipNum; ++skip) {
      for (int i = 0; i < planarVoxelNum_; ++i) {
        if (planarVoxelEdge_[i] < 1) {
          continue;
        }
        const int ix = i / pw;
        const int iy = i % pw;
        bool edge_voxel = false;
        for (int dx = -1; dx <= 1; ++dx) {
          for (int dy = -1; dy <= 1; ++dy) {
            const int nx = ix + dx;
            const int ny = iy + dy;
            if (nx >= 0 && nx < pw && ny >= 0 && ny < pw &&
                planarVoxelEdge_[pw * nx + ny] < planarVoxelEdge_[i]) {
              edge_voxel = true;
            }
          }
        }
        if (!edge_voxel) {
          planarVoxelEdge_[i]++;
        }
      }
    }
    for (int i = 0; i < planarVoxelNum_; ++i) {
      if (planarVoxelEdge_[i] <= p_.noDataBlockSkipNum) {
        continue;
      }
      const int ix = i / pw;
      const int iy = i % pw;
      const float cx = static_cast<float>(
          p_.planarVoxelSize * (ix - p_.planarVoxelHalfWidth) + vx_);
      const float cy = static_cast<float>(
          p_.planarVoxelSize * (iy - p_.planarVoxelHalfWidth) + vy_);
      const float z = static_cast<float>(vz_);
      const float h = static_cast<float>(p_.vehicleHeight);
      const float d = static_cast<float>(p_.planarVoxelSize * 0.25);
      appendTerrainPoint(res, cx - d, cy - d, z, h);
      appendTerrainPoint(res, cx + d, cy - d, z, h);
      appendTerrainPoint(res, cx + d, cy + d, z, h);
      appendTerrainPoint(res, cx - d, cy + d, z, h);
    }
  }

  static void appendTerrainPoint(
      TerrainResult& res, float x, float y, float z, float height) {
    res.terrain_points.push_back(x);
    res.terrain_points.push_back(y);
    res.terrain_points.push_back(z);
    res.terrain_points.push_back(height);
    res.n_points++;
  }
};

}  // namespace nav_kernel
