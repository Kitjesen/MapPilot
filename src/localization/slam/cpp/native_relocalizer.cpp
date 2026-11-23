#include "native_relocalizer.hpp"

#include "bbs3d_global_localizer.h"
#include "map_chunks.hpp"
#include "map_icp.hpp"

#include <Eigen/Geometry>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <sstream>
#include <thread>
#include <vector>

namespace lingtu::slam {
namespace {

using LocalizerCloud = pcl::PointCloud<pcl::PointXYZI>;

constexpr std::size_t kBbs3dDownsampleTriggerPoints = 500000U;
constexpr float kBbs3dDownsampleLeafSizeM = 0.25F;
constexpr double kSafeCoreMarginM = 15.0;

double envDouble(const char* name, double fallback) {
  const char* raw = std::getenv(name);
  if (raw == nullptr || raw[0] == '\0') return fallback;
  char* end = nullptr;
  const double parsed = std::strtod(raw, &end);
  if (end == raw || !std::isfinite(parsed)) return fallback;
  return parsed;
}

std::size_t envSize(const char* name, std::size_t fallback) {
  const char* raw = std::getenv(name);
  if (raw == nullptr || raw[0] == '\0') return fallback;
  char* end = nullptr;
  const unsigned long long parsed = std::strtoull(raw, &end, 10);
  if (end == raw) return fallback;
  return static_cast<std::size_t>(parsed);
}

Eigen::Matrix4f poseToMatrix(const Pose3d& pose) {
  Eigen::Quaterniond q(pose.qw, pose.qx, pose.qy, pose.qz);
  if (!std::isfinite(q.norm()) || q.norm() <= 0.0) {
    q = Eigen::Quaterniond::Identity();
  }
  q.normalize();
  Eigen::Matrix4f out = Eigen::Matrix4f::Identity();
  out.block<3, 3>(0, 0) = q.toRotationMatrix().cast<float>();
  out(0, 3) = static_cast<float>(pose.x);
  out(1, 3) = static_cast<float>(pose.y);
  out(2, 3) = static_cast<float>(pose.z);
  return out;
}

Eigen::Matrix3d bodyToGravityFrame(const Pose3d& odom_body) {
  const Eigen::Matrix3d odom_body_rotation =
      poseToMatrix(odom_body).block<3, 3>(0, 0).cast<double>();
  const double yaw = std::atan2(odom_body_rotation(1, 0), odom_body_rotation(0, 0));
  return Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix()
      * odom_body_rotation;
}

Eigen::Matrix4f withMeasuredTilt(Eigen::Matrix4f map_body, const Pose3d& odom_body) {
  const double yaw = std::atan2(map_body(1, 0), map_body(0, 0));
  map_body.block<3, 3>(0, 0) = (
      Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix()
      * bodyToGravityFrame(odom_body)).cast<float>();
  return map_body;
}

Pose3d matrixToPose(const Eigen::Matrix4f& matrix) {
  Eigen::Matrix3d rotation = matrix.block<3, 3>(0, 0).cast<double>();
  Eigen::Quaterniond q(rotation);
  q.normalize();
  Pose3d out;
  out.x = matrix(0, 3);
  out.y = matrix(1, 3);
  out.z = matrix(2, 3);
  out.qx = q.x();
  out.qy = q.y();
  out.qz = q.z();
  out.qw = q.w();
  return out;
}

LocalizerCloud::Ptr toLocalizerCloud(const Cloud& cloud) {
  LocalizerCloud::Ptr out(new LocalizerCloud);
  out->reserve(cloud.points.size());
  for (const auto& src : cloud.points) {
    if (!std::isfinite(src.x) || !std::isfinite(src.y) || !std::isfinite(src.z)) {
      continue;
    }
    pcl::PointXYZI point;
    point.x = src.x;
    point.y = src.y;
    point.z = src.z;
    point.intensity = src.intensity;
    out->push_back(point);
  }
  out->width = static_cast<std::uint32_t>(out->points.size());
  out->height = 1;
  out->is_dense = false;
  return out;
}

std::vector<Pose3d> savedPoseCandidates(const std::filesystem::path& map_path) {
  std::ifstream input(map_path.parent_path() / "poses.txt");
  if (!input) return {};
  std::vector<Pose3d> endpoints;
  std::string line;
  while (std::getline(input, line)) {
    std::istringstream row(line);
    std::string name;
    Pose3d pose;
    if (!(row >> name >> pose.x >> pose.y >> pose.z >> pose.qw >> pose.qx
              >> pose.qy >> pose.qz) ||
        !std::isfinite(pose.x) || !std::isfinite(pose.y) ||
        !std::isfinite(pose.z) || !std::isfinite(pose.qw) ||
        !std::isfinite(pose.qx) || !std::isfinite(pose.qy) ||
        !std::isfinite(pose.qz)) {
      return {};
    }
    if (endpoints.empty()) endpoints.push_back(pose);
    else if (endpoints.size() == 1U) endpoints.push_back(pose);
    else endpoints.back() = pose;
  }
  if (!input.eof()) return {};
  if (endpoints.size() == 2U) std::swap(endpoints.front(), endpoints.back());
  return endpoints;
}

void fillMapIcpDiagnostics(
    NativeRelocalizationResult& result,
    const MapIcpDiagnostics& diagnostics) {
  result.quality = diagnostics.quality;
  result.refine_backend = diagnostics.refine_backend;
  result.refine_iterations = diagnostics.refine_iterations;
  result.refine_inliers = diagnostics.refine_inliers;
  result.input_points = diagnostics.input_points;
  result.evaluated_points = diagnostics.evaluated_points;
  result.support_ratio = diagnostics.support_ratio;
  result.overlap_inlier_ratio = diagnostics.overlap_inlier_ratio;
  result.refine_converged = diagnostics.refine_converged;
  result.refine_pos_cov_trace = diagnostics.refine_pos_cov_trace;
}

template <typename MapCloud>
LoadedMapMetadata computeMapMetadata(const MapCloud& cloud) {
  LoadedMapMetadata meta;
  meta.point_count = cloud.points.size();
  double min_x = std::numeric_limits<double>::infinity();
  double min_y = std::numeric_limits<double>::infinity();
  double min_z = std::numeric_limits<double>::infinity();
  double max_x = -std::numeric_limits<double>::infinity();
  double max_y = -std::numeric_limits<double>::infinity();
  double max_z = -std::numeric_limits<double>::infinity();
  for (const auto& point : cloud.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    min_x = std::min(min_x, static_cast<double>(point.x));
    min_y = std::min(min_y, static_cast<double>(point.y));
    min_z = std::min(min_z, static_cast<double>(point.z));
    max_x = std::max(max_x, static_cast<double>(point.x));
    max_y = std::max(max_y, static_cast<double>(point.y));
    max_z = std::max(max_z, static_cast<double>(point.z));
    meta.bounds_valid = true;
  }
  if (meta.bounds_valid) {
    meta.min_x = min_x;
    meta.min_y = min_y;
    meta.min_z = min_z;
    meta.max_x = max_x;
    meta.max_y = max_y;
    meta.max_z = max_z;
  }
  return meta;
}

LocalizerCloud::Ptr downsampleForBbs3dIfHuge(const LocalizerCloud::Ptr& cloud) {
  if (!cloud || cloud->points.size() <= kBbs3dDownsampleTriggerPoints) {
    return cloud;
  }
  LocalizerCloud::Ptr filtered(new LocalizerCloud);
  pcl::VoxelGrid<pcl::PointXYZI> voxel;
  voxel.setInputCloud(cloud);
  voxel.setLeafSize(
      kBbs3dDownsampleLeafSizeM,
      kBbs3dDownsampleLeafSizeM,
      kBbs3dDownsampleLeafSizeM);
  voxel.filter(*filtered);
  return filtered->empty() ? cloud : filtered;
}

}  // namespace

struct NativeRelocalizer::Impl {
  Impl() : active_icp(makeMapIcp()) {}

  ~Impl() { stopPrefetchThread(); }

  std::shared_ptr<MapIcp> makeMapIcp() const {
    auto icp = std::make_shared<MapIcp>(ICPConfig{});
    icp->setCancelFlag(&cancel_requested);
    return icp;
  }

  std::shared_ptr<MapIcp> snapshotIcp() const {
    std::lock_guard<std::mutex> lock(icp_ptr_mutex);
    return active_icp;
  }

  void startPrefetchThread() {
    if (prefetch_thread.joinable()) return;
    {
      std::lock_guard<std::mutex> lock(prefetch_mutex);
      prefetch_stop = false;
      prefetch_pending = false;
    }
    prefetch_thread = std::thread([this]() { prefetchWorkerLoop(); });
  }

  void stopPrefetchThread() {
    {
      std::lock_guard<std::mutex> lock(prefetch_mutex);
      prefetch_stop = true;
      prefetch_pending = false;
    }
    prefetch_cv.notify_all();
    if (prefetch_thread.joinable()) {
      prefetch_thread.join();
    }
  }

  double recenterThresholdM() const noexcept {
    return std::max(5.0, 0.5 * static_cast<double>(chunk_size_m));
  }

  double safeCoreRadiusM() const noexcept {
    return std::max(5.0, load_radius_m - kSafeCoreMarginM);
  }

  void schedulePrefetch(double x, double y) const {
    if (!chunked.load(std::memory_order_acquire) || !std::isfinite(x) || !std::isfinite(y)) {
      return;
    }
    const double cx = active_center_x.load(std::memory_order_acquire);
    const double cy = active_center_y.load(std::memory_order_acquire);
    if (std::hypot(x - cx, y - cy) < recenterThresholdM()) {
      return;
    }
    {
      std::lock_guard<std::mutex> lock(prefetch_mutex);
      if (prefetch_stop) return;
      prefetch_target_x = x;
      prefetch_target_y = y;
      prefetch_pending = true;
    }
    prefetch_cv.notify_one();
  }

  bool swapWindowUnlocked(double x, double y, std::uint64_t expected_epoch) const {
    auto window = chunk_store.loadRadius(x, y, load_radius_m);
    if (!window || window->empty()) {
      return false;
    }
    // Build the KD-tree off-lock on a fresh MapIcp, then atomically publish the pointer.
    auto staged = makeMapIcp();
    if (!staged->setMap(window)) {
      return false;
    }
    std::lock_guard<std::mutex> lock(icp_ptr_mutex);
    if (store_epoch.load(std::memory_order_acquire) != expected_epoch ||
        !chunked.load(std::memory_order_acquire)) {
      return false;
    }
    active_icp = std::move(staged);
    active_center_x.store(x, std::memory_order_release);
    active_center_y.store(y, std::memory_order_release);
    active_window_points.store(window->points.size(), std::memory_order_release);
    return true;
  }

  void ensureWindowForPoint(double x, double y) const {
    if (!chunked.load(std::memory_order_acquire) || !std::isfinite(x) || !std::isfinite(y)) {
      return;
    }
    const double cx = active_center_x.load(std::memory_order_acquire);
    const double cy = active_center_y.load(std::memory_order_acquire);
    const double dist = std::hypot(x - cx, y - cy);
    if (dist <= safeCoreRadiusM()) {
      if (dist >= recenterThresholdM()) {
        schedulePrefetch(x, y);
      }
      return;
    }
    const std::uint64_t epoch = store_epoch.load(std::memory_order_acquire);
    (void)swapWindowUnlocked(x, y, epoch);
  }

  void prefetchWorkerLoop() {
    while (true) {
      double tx = 0.0;
      double ty = 0.0;
      {
        std::unique_lock<std::mutex> lock(prefetch_mutex);
        prefetch_cv.wait(lock, [this]() { return prefetch_stop || prefetch_pending; });
        if (prefetch_stop) return;
        tx = prefetch_target_x;
        ty = prefetch_target_y;
        prefetch_pending = false;
      }
      const std::uint64_t epoch = store_epoch.load(std::memory_order_acquire);
      if (!chunked.load(std::memory_order_acquire)) continue;
      const double cx = active_center_x.load(std::memory_order_acquire);
      const double cy = active_center_y.load(std::memory_order_acquire);
      if (std::hypot(tx - cx, ty - cy) < recenterThresholdM()) continue;
      (void)swapWindowUnlocked(tx, ty, epoch);
    }
  }

  // Lazy BBS3D initialization avoids reading/duplicating the whole map on loadMap()
  // when localization is seeded or uses saved poses.
  bool ensureBbs3dLoadedLocked() const {
    if (bbs3d_map_loaded) return true;
    if (bbs3d_load_attempted || !bbs3d.available()) return false;
    bbs3d_load_attempted = true;

    LocalizerCloud::Ptr cloud = bbs3d_source_cloud;
    if (!cloud && !bbs3d_pcd_path.empty()) {
      cloud.reset(new LocalizerCloud);
      if (pcl::io::loadPCDFile<pcl::PointXYZI>(bbs3d_pcd_path, *cloud) < 0) {
        cloud.reset();
      }
    }
    bbs3d_source_cloud.reset();
    if (!cloud || cloud->empty()) {
      return false;
    }
    cloud = downsampleForBbs3dIfHuge(cloud);
    bbs3d_map_loaded = bbs3d.set_map(cloud);
    return bbs3d_map_loaded;
  }

  mutable std::mutex icp_ptr_mutex;
  mutable std::shared_ptr<MapIcp> active_icp;
  mutable BBS3DGlobalLocalizer bbs3d{};
  mutable std::mutex bbs3d_mutex;
  std::atomic<bool> map_loaded{false};
  std::atomic<bool> global_supported{false};
  std::atomic<bool> cancel_requested{false};
  mutable bool bbs3d_map_loaded = false;
  mutable bool bbs3d_load_attempted = false;
  std::string bbs3d_pcd_path;
  mutable LocalizerCloud::Ptr bbs3d_source_cloud;
  std::vector<Pose3d> saved_pose_candidates;
  LoadedMapMetadata metadata;

  SpatialChunkStore chunk_store;
  std::atomic<bool> chunked{false};
  mutable std::atomic<std::size_t> active_window_points{0U};
  mutable std::atomic<double> active_center_x{0.0};
  mutable std::atomic<double> active_center_y{0.0};
  float chunk_size_m{SpatialChunkStore::kDefaultChunkSizeM};
  double load_radius_m{SpatialChunkStore::kDefaultLoadRadiusM};
  std::atomic<std::uint64_t> store_epoch{0U};

  mutable std::mutex prefetch_mutex;
  mutable std::condition_variable prefetch_cv;
  mutable bool prefetch_stop{false};
  mutable bool prefetch_pending{false};
  mutable double prefetch_target_x{0.0};
  mutable double prefetch_target_y{0.0};
  std::thread prefetch_thread;
};

NativeRelocalizer::NativeRelocalizer() : impl_(std::make_unique<Impl>()) {}

NativeRelocalizer::~NativeRelocalizer() = default;

bool NativeRelocalizer::loadMap(
    const std::string& pcd_path, std::string* message, const Cloud* saved_cloud,
    const std::string& semantic_map_path) {
  if (!impl_) {
    if (message) {
      *message = "native_relocalizer_not_initialized";
    }
    return false;
  }
  impl_->stopPrefetchThread();
  impl_->map_loaded.store(false, std::memory_order_release);
  impl_->global_supported.store(false, std::memory_order_release);
  impl_->chunked.store(false, std::memory_order_release);
  impl_->active_window_points.store(0U, std::memory_order_release);

  const std::filesystem::path pcd(pcd_path);
  const std::filesystem::path semantic_map = semantic_map_path.empty()
      ? pcd.parent_path() / "semantic_map.bin" : std::filesystem::path(semantic_map_path);
  const bool has_semantic_map = std::filesystem::is_regular_file(semantic_map);
  const auto pose_candidates = savedPoseCandidates(pcd);

  LocalizerCloud::Ptr bbs_inline_cloud;
  LoadedMapMetadata metadata;
  bool loaded = false;
  bool using_chunks = false;
  std::string load_error;

  auto next_icp = impl_->makeMapIcp();
  impl_->store_epoch.fetch_add(1U, std::memory_order_acq_rel);

  if (has_semantic_map) {
    LocalizerCloud::Ptr semantic_cloud;
    loaded = next_icp->loadSemanticMap(semantic_map.string(), &semantic_cloud);
    if (!loaded) {
      load_error = next_icp->lastError();
    } else if (semantic_cloud) {
      metadata = computeMapMetadata(*semantic_cloud);
      impl_->active_window_points.store(metadata.point_count, std::memory_order_release);
    }
  } else if (saved_cloud) {
    bbs_inline_cloud = toLocalizerCloud(*saved_cloud);
    loaded = next_icp->setMap(bbs_inline_cloud);
    if (!loaded) {
      load_error = next_icp->lastError();
    } else {
      metadata = computeMapMetadata(*saved_cloud);
      impl_->active_window_points.store(metadata.point_count, std::memory_order_release);
    }
  } else {
    const float chunk_size_m = std::clamp(
        static_cast<float>(envDouble("LINGTU_SLAM_CHUNK_SIZE_M", SpatialChunkStore::kDefaultChunkSizeM)),
        5.0F, 100.0F);
    const double load_radius_m = std::clamp(
        envDouble("LINGTU_SLAM_CHUNK_RADIUS_M", SpatialChunkStore::kDefaultLoadRadiusM),
        15.0, 200.0);
    const std::size_t min_points = envSize(
        "LINGTU_SLAM_CHUNK_MIN_POINTS", SpatialChunkStore::kDefaultMinPointsForChunking);

    auto opened = impl_->chunk_store.openOrBuild(pcd, chunk_size_m, min_points);
    if (!opened.ok) {
      load_error = opened.error;
    } else {
      metadata = opened.metadata;
      impl_->chunk_size_m = impl_->chunk_store.chunkSizeM();
      impl_->load_radius_m = load_radius_m;
      if (!opened.chunked) {
        loaded = next_icp->setMap(opened.direct_cloud);
        if (!loaded) {
          load_error = next_icp->lastError();
        } else {
          bbs_inline_cloud = opened.direct_cloud;
          impl_->active_window_points.store(metadata.point_count, std::memory_order_release);
        }
      } else {
        double init_x = metadata.bounds_valid ? 0.5 * (metadata.min_x + metadata.max_x) : 0.0;
        double init_y = metadata.bounds_valid ? 0.5 * (metadata.min_y + metadata.max_y) : 0.0;
        if (!pose_candidates.empty()) {
          init_x = pose_candidates.front().x;
          init_y = pose_candidates.front().y;
        }
        auto window = impl_->chunk_store.loadRadius(init_x, init_y, load_radius_m);
        if (!window || window->empty()) {
          if (const auto nearest = impl_->chunk_store.nearestTileCenter(init_x, init_y)) {
            init_x = nearest->first;
            init_y = nearest->second;
            window = impl_->chunk_store.loadRadius(init_x, init_y, load_radius_m);
          }
        }
        loaded = window && !window->empty() && next_icp->setMap(window);
        if (!loaded) {
          load_error = next_icp->lastError().empty()
              ? "map_chunk_window_empty"
              : next_icp->lastError();
        } else {
          using_chunks = true;
          impl_->active_center_x.store(init_x, std::memory_order_release);
          impl_->active_center_y.store(init_y, std::memory_order_release);
          impl_->active_window_points.store(window->points.size(), std::memory_order_release);
          impl_->chunked.store(true, std::memory_order_release);
        }
      }
    }
  }

  if (loaded) {
    std::lock_guard<std::mutex> lock(impl_->icp_ptr_mutex);
    impl_->active_icp = std::move(next_icp);
  }

  if (!loaded) {
    if (message) {
      *message = has_semantic_map
          ? "native_relocalizer_semantic_map_load_failed: " + load_error
          : "native_relocalizer_pcd_map_load_failed: " + load_error;
    }
    return false;
  }

  if (using_chunks) {
    impl_->startPrefetchThread();
  }

  {
    std::lock_guard<std::mutex> lock(impl_->bbs3d_mutex);
    impl_->saved_pose_candidates = pose_candidates;
    impl_->bbs3d_map_loaded = false;
    impl_->bbs3d_load_attempted = false;
    impl_->bbs3d_pcd_path = pcd_path;
    impl_->bbs3d_source_cloud = std::move(bbs_inline_cloud);
    impl_->metadata = metadata;
  }
  const bool bbs_can_load =
      impl_->bbs3d.available() && (!pcd_path.empty() || saved_cloud != nullptr);
  impl_->global_supported.store(
      !pose_candidates.empty() || bbs_can_load,
      std::memory_order_release);
  impl_->map_loaded.store(true, std::memory_order_release);
  if (message) {
    *message = has_semantic_map
        ? "native_relocalizer_semantic_map_loaded"
        : using_chunks
            ? "native_relocalizer_pcd_map_chunked"
            : "native_relocalizer_pcd_map_loaded";
  }
  return true;
}

bool NativeRelocalizer::hasMap() const {
  // Runtime status must not wait on the worker's ICP/BBS computation locks.
  return impl_ && impl_->map_loaded.load(std::memory_order_acquire);
}

LoadedMapMetadata NativeRelocalizer::mapMetadata() const {
  if (!impl_) return {};
  std::lock_guard<std::mutex> lock(impl_->bbs3d_mutex);
  return impl_->metadata;
}

bool NativeRelocalizer::isChunked() const {
  return impl_ && impl_->chunked.load(std::memory_order_acquire);
}

std::size_t NativeRelocalizer::activeWindowPoints() const {
  return impl_ ? impl_->active_window_points.load(std::memory_order_acquire) : 0U;
}

void NativeRelocalizer::prefetchAround(double x, double y) const {
  if (impl_) {
    impl_->schedulePrefetch(x, y);
  }
}

bool NativeRelocalizer::supportsSeededRelocalization() const {
  return impl_ != nullptr;
}

bool NativeRelocalizer::supportsGlobalRelocalization() const {
  return hasMap() && impl_->global_supported.load(std::memory_order_acquire);
}

void NativeRelocalizer::cancel() noexcept {
  if (impl_) {
    impl_->cancel_requested.store(true, std::memory_order_release);
  }
}

void NativeRelocalizer::resetCancel() noexcept {
  if (impl_) {
    impl_->cancel_requested.store(false, std::memory_order_release);
  }
}

NativeRelocalizationResult NativeRelocalizer::relocalize(
    const Cloud& scan_body,
    const Pose3d& map_body_guess,
    const Pose3d& odom_body,
    bool refine_prediction) const {
  NativeRelocalizationResult result;
  result.engine = "seeded_gicp";
  if (!impl_ || !impl_->map_loaded.load(std::memory_order_acquire)) {
    result.message = "native_relocalizer_map_not_loaded";
    return result;
  }
  if (impl_->cancel_requested.load(std::memory_order_acquire)) {
    result.message = "native_relocalizer_cancelled";
    return result;
  }
  auto scan = toLocalizerCloud(scan_body);
  if (!scan || scan->size() < 20) {
    result.message = "native_relocalizer_scan_too_small";
    return result;
  }

  impl_->ensureWindowForPoint(map_body_guess.x, map_body_guess.y);

  Eigen::Matrix4f guess = poseToMatrix(map_body_guess);
  if (!refine_prediction && std::abs(map_body_guess.qx) < 1e-12 &&
      std::abs(map_body_guess.qy) < 1e-12) {
    // The public XY(Z)/yaw hint omits body tilt. Map and odometry are gravity
    // aligned; use measured roll/pitch without copying the odometry altitude
    // into a possibly different map floor. Full-attitude seeds stay intact.
    guess = withMeasuredTilt(guess, odom_body);
  }

  const auto icp = impl_->snapshotIcp();
  const std::uint64_t map_generation = icp->mapGeneration();
  const MapIcpResult icp_result = refine_prediction
      ? icp->refine(scan, guess, map_generation)
      : icp->verifySeed(scan, guess, map_generation);
  if (!icp_result.success) {
    fillMapIcpDiagnostics(result, icp_result.diagnostics);
    result.message = icp_result.message == "map_icp_generation_mismatch"
        ? "native_relocalizer_map_generation_mismatch"
        : icp_result.message == "map_icp_cancelled"
            ? "native_relocalizer_cancelled"
            : icp_result.message == "map_icp_seed_outside_search"
                ? "native_relocalizer_seed_outside_search"
                : "native_relocalizer_icp_failed";
    return result;
  }

  const Eigen::Matrix4f odom_body_matrix = poseToMatrix(odom_body);
  const Eigen::Matrix4f map_odom = icp_result.map_body * odom_body_matrix.inverse();
  result.success = true;
  result.message = icp_result.message == "map_icp_seed_planar_refined"
      ? "native_relocalized_seed_planar_refined"
      : "native_relocalized";
  result.map_body = matrixToPose(icp_result.map_body);
  result.map_odom = matrixToPose(map_odom);
  fillMapIcpDiagnostics(result, icp_result.diagnostics);
  return result;
}

NativeRelocalizationResult NativeRelocalizer::globalRelocalize(
    const Cloud& scan_body,
    const Pose3d& odom_body) const {
  NativeRelocalizationResult result;
  if (!impl_ || !impl_->map_loaded.load(std::memory_order_acquire)) {
    result.message = "native_relocalizer_map_not_loaded";
    return result;
  }
  if (impl_->cancel_requested.load(std::memory_order_acquire)) {
    result.message = "native_relocalizer_cancelled";
    return result;
  }
  auto scan = toLocalizerCloud(scan_body);
  if (!scan || scan->size() < 20) {
    result.message = "native_relocalizer_scan_too_small";
    return result;
  }

  std::vector<Pose3d> saved_candidates;
  {
    std::lock_guard<std::mutex> lock(impl_->bbs3d_mutex);
    saved_candidates = impl_->saved_pose_candidates;
  }
  std::optional<NativeRelocalizationResult> saved_match;
  result.engine = saved_candidates.empty() ? "bbs3d_gicp" : "saved_pose_icp";
  if (!saved_candidates.empty()) {
    if (impl_->cancel_requested.load(std::memory_order_acquire)) {
      result.message = "native_relocalizer_cancelled";
      return result;
    }
    std::vector<MapIcpResult> icp_results;
    if (impl_->chunked.load(std::memory_order_acquire)) {
      icp_results.reserve(saved_candidates.size());
      for (const Pose3d& candidate : saved_candidates) {
        if (impl_->cancel_requested.load(std::memory_order_acquire)) {
          result.message = "native_relocalizer_cancelled";
          return result;
        }
        impl_->ensureWindowForPoint(candidate.x, candidate.y);
        const auto icp = impl_->snapshotIcp();
        const std::uint64_t saved_generation = icp->mapGeneration();
        icp_results.push_back(icp->verifySeed(
            scan, withMeasuredTilt(poseToMatrix(candidate), odom_body), saved_generation));
      }
    } else {
      const auto icp = impl_->snapshotIcp();
      const std::uint64_t saved_generation = icp->mapGeneration();
      std::vector<Eigen::Matrix4f> candidate_guesses;
      candidate_guesses.reserve(saved_candidates.size());
      for (const Pose3d& candidate : saved_candidates) {
        // A saved endpoint suggests position and heading, not the current stance.
        candidate_guesses.push_back(withMeasuredTilt(poseToMatrix(candidate), odom_body));
      }
      icp_results = icp->verifySeeds(scan, candidate_guesses, saved_generation);
    }
    const Eigen::Matrix4f odom_body_inv = poseToMatrix(odom_body).inverse();
    for (const auto& icp_result : icp_results) {
      if (!icp_result.success) {
        if (icp_result.message == "map_icp_generation_mismatch") {
          fillMapIcpDiagnostics(result, icp_result.diagnostics);
          result.message = "native_relocalizer_map_generation_mismatch";
          return result;
        }
        if (icp_result.message == "map_icp_cancelled") {
          result.message = "native_relocalizer_cancelled";
          return result;
        }
        continue;
      }
      NativeRelocalizationResult verified;
      verified.success = true;
      verified.engine = "saved_pose_icp";
      verified.message = "native_relocalized_saved_pose_verified";
      verified.map_body = matrixToPose(icp_result.map_body);
      verified.map_odom = matrixToPose(icp_result.map_body * odom_body_inv);
      fillMapIcpDiagnostics(verified, icp_result.diagnostics);
      if (saved_match) {
        const double separation = std::hypot(
            verified.map_body.x - saved_match->map_body.x,
            verified.map_body.y - saved_match->map_body.y);
        const double orientation_dot = std::abs(
            verified.map_body.qw * saved_match->map_body.qw +
            verified.map_body.qx * saved_match->map_body.qx +
            verified.map_body.qy * saved_match->map_body.qy +
            verified.map_body.qz * saved_match->map_body.qz);
        if (separation > 0.75 ||
            std::abs(verified.map_body.z - saved_match->map_body.z) > 0.2 ||
            orientation_dot < std::cos(0.17453292519943295)) {
          result.message = "native_saved_pose_ambiguous";
          return result;
        }
      }
      if (!saved_match || verified.quality < saved_match->quality) {
        saved_match = std::move(verified);
      }
    }
  }
  if (saved_match) {
    saved_match->message = "native_relocalized_saved_pose_verified";
    saved_match->engine = "saved_pose_icp";
    return *saved_match;
  }

  if (impl_->cancel_requested.load(std::memory_order_acquire)) {
    result.message = "native_global_relocalizer_cancelled";
    return result;
  }
  result.engine = "bbs3d_gicp";
  BBS3DGlobalLocalizer::Result coarse;
  {
    std::lock_guard<std::mutex> lock(impl_->bbs3d_mutex);
    if (!impl_->bbs3d.available()) {
      result.message = "native_global_relocalizer_unavailable";
      return result;
    }
    if (!impl_->ensureBbs3dLoadedLocked()) {
      result.message = "native_global_relocalizer_map_not_loaded";
      return result;
    }
    if (impl_->cancel_requested.load(std::memory_order_acquire)) {
      result.message = "native_global_relocalizer_cancelled";
      return result;
    }
    coarse = impl_->bbs3d.localize(scan, bodyToGravityFrame(odom_body));
  }
  if (!coarse.success) {
    result.message = std::string("native_global_relocalizer_failed: ") + coarse.message;
    return result;
  }
  if (impl_->cancel_requested.load(std::memory_order_acquire)) {
    result.message = "native_global_relocalizer_cancelled";
    return result;
  }

  // Stream the high-res local chunk neighborhood around the coarse BBS3D match
  // before running strict GICP refinement.
  impl_->ensureWindowForPoint(coarse.pose(0, 3), coarse.pose(1, 3));

  const auto icp = impl_->snapshotIcp();
  const std::uint64_t map_generation = icp->mapGeneration();
  const MapIcpResult icp_result = icp->refine(scan, coarse.pose, map_generation);
  if (!icp_result.success) {
    fillMapIcpDiagnostics(result, icp_result.diagnostics);
    result.message = icp_result.message == "map_icp_generation_mismatch"
        ? "native_global_relocalizer_map_generation_mismatch"
        : "native_global_relocalizer_icp_refine_failed";
    return result;
  }
  if (icp_result.diagnostics.quality < 0.0 ||
      icp_result.diagnostics.quality > 0.0144 ||
      icp_result.diagnostics.overlap_inlier_ratio < 0.80) {
    fillMapIcpDiagnostics(result, icp_result.diagnostics);
    result.message = "native_global_relocalizer_quality_rejected";
    return result;
  }

  const Eigen::Matrix4f odom_body_matrix = poseToMatrix(odom_body);
  const Eigen::Matrix4f map_odom = icp_result.map_body * odom_body_matrix.inverse();
  result.success = true;
  result.message = "native_global_relocalized";
  result.map_body = matrixToPose(icp_result.map_body);
  result.map_odom = matrixToPose(map_odom);
  fillMapIcpDiagnostics(result, icp_result.diagnostics);
  return result;
}

}  // namespace lingtu::slam
