#pragma once

#include "slam.hpp"

#include <cstddef>
#include <memory>
#include <string>

namespace lingtu::slam {

struct NativeRelocalizationResult {
  bool success = false;
  std::string message;
  std::string engine;
  Pose3d map_body;
  Pose3d map_odom;
  double quality = -1.0;
  std::string refine_backend;
  int refine_iterations = -1;
  int refine_inliers = -1;
  int input_points = 0;
  int evaluated_points = 0;
  double support_ratio = -1.0;
  double overlap_inlier_ratio = -1.0;
  bool refine_converged = false;
  double refine_pos_cov_trace = -1.0;
};

struct LoadedMapMetadata {
  bool bounds_valid = false;
  double min_x = 0.0;
  double min_y = 0.0;
  double min_z = 0.0;
  double max_x = 0.0;
  double max_y = 0.0;
  double max_z = 0.0;
  std::size_t point_count = 0U;
};

class NativeRelocalizer {
 public:
  NativeRelocalizer();
  ~NativeRelocalizer();

  NativeRelocalizer(const NativeRelocalizer&) = delete;
  NativeRelocalizer& operator=(const NativeRelocalizer&) = delete;

  bool loadMap(const std::string& pcd_path, std::string* message = nullptr,
               const Cloud* saved_cloud = nullptr,
               const std::string& semantic_map_path = "");
  bool hasMap() const;
  LoadedMapMetadata mapMetadata() const;
  bool isChunked() const;
  std::size_t activeWindowPoints() const;
  void prefetchAround(double x, double y) const;
  bool supportsSeededRelocalization() const;
  bool supportsGlobalRelocalization() const;
  void cancel() noexcept;
  void resetCancel() noexcept;

  // Registration is safe to run on copied scan/pose inputs while the SLAM
  // estimator continues on its owning thread. MapIcp serializes its mutable
  // localizer and rejects a result if the loaded-map generation changes.
  // Initial poses use bounded planar alignment with strict final verification;
  // predictions from accepted alignments use the regular drift correction.
  NativeRelocalizationResult relocalize(
      const Cloud& scan_body,
      const Pose3d& map_body_guess,
      const Pose3d& odom_body,
      bool refine_prediction = false) const;

  NativeRelocalizationResult globalRelocalize(
      const Cloud& scan_body,
      const Pose3d& odom_body) const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace lingtu::slam
