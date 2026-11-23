#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "localization/map_optimization/graph.hpp"
#include "localization/map_optimization/map.hpp"
#include "localization/map_optimization/cloud.hpp"

namespace lingtu::localization::map_optimization {

namespace detail {

using Matrix4 = std::array<std::array<double, 4>, 4>;
using Matrix4x6 = std::array<std::array<double, 6>, 4>;
using Matrix6 = std::array<std::array<double, 6>, 6>;

struct PlaneSample {
  std::array<double, 3> source{};
  std::array<double, 3> target{};
  std::array<double, 3> normal{};
};

struct PlaneInformation {
  bool valid = false;
  Pose transform;
  Matrix4 hessian{};
  std::array<double, 4> gradient{};
  std::vector<double> residuals;
  std::size_t rank = 0;
  double sigma = 0.0;
};

std::array<double, 4> point_to_plane_jacobian(const std::array<double, 3> &transformed_source,
                                              const std::array<double, 3> &normal);

PlaneInformation refine_plane_information(const std::vector<PlaneSample> &samples,
                                          const Pose &initial, std::size_t iterations = 3);

PlaneInformation measure_plane_information(const std::vector<PlaneSample> &samples,
                                           const Pose &transform);

Matrix4x6 gravity_left_to_body_right_jacobian(const Pose &gravity_from_to,
                                              const Pose &gravity_body_to);

std::array<double, 21> body_right_information_upper(const Matrix4 &gravity_hessian, double sigma,
                                                    const Pose &gravity_from_to,
                                                    const Pose &gravity_body_to);

class PointKdTree {
 public:
  void build(const std::vector<Point> &cloud);
  bool empty() const { return points_.empty(); }
  std::size_t size() const { return points_.size(); }

  // Exact nearest neighbor with distance_sq < max_distance_sq (strict),
  // breaking distance ties in favor of the smallest original point index.
  bool nearest_within_strict(const Point &query, double max_distance_sq,
                             std::size_t *best_index, double *best_distance_sq) const;

  // All points with distance_sq <= radius_squared (inclusive).
  void radius_search(const Point &query, double radius_squared,
                     std::vector<std::size_t> &out_indices) const;

 private:
  struct KdPoint {
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
    std::uint32_t original_index = 0;
  };
  struct Node {
    float split_value = 0.0F;
    std::uint32_t left_or_start = 0;
    std::uint32_t right_or_end = 0;
    std::uint8_t axis = 3;  // 0:x, 1:y, 2:z, 3:leaf
  };
  std::uint32_t build_node(std::uint32_t begin, std::uint32_t end);
  std::vector<KdPoint> points_;
  std::vector<Node> nodes_;
};

struct NormalEstimate {
  std::array<double, 3> unit{};
  bool valid = false;
};

struct PreparedCloud {
  const std::vector<Point> *points = nullptr;
  PointKdTree match_index;
  std::vector<NormalEstimate> normals;
};

struct PreparedGravityPatch {
  std::vector<Point> gravity_points;
  PreparedCloud prepared;
};

void run_parallel(std::size_t count, const std::function<void(std::size_t)> &fn,
                  std::size_t max_threads = 0);

}  // namespace detail

struct LoopConstraintOptions {
  std::size_t min_index_separation = 20;
  double min_path_separation_m = 8.0;
  double candidate_xy_radius_m = 6.0;
  double candidate_max_abs_z_m = 4.0;
  std::size_t submap_half_window = 2;
  double voxel_size_m = 0.25;
  std::size_t max_points_per_submap = 5000;
  std::size_t angular_bins = 36;
  std::size_t radial_bins = 12;
  std::size_t height_bins = 8;
  double descriptor_max_radius_m = 25.0;
  double descriptor_min_z_m = -3.0;
  double descriptor_max_z_m = 5.0;
  double descriptor_min_similarity = 0.55;
  // Distinguish the best historical place from the next distinct place.
  double descriptor_min_margin = 0.02;
  // Reject rotationally symmetric descriptors before ICP.
  double descriptor_min_yaw_margin = 0.01;
  std::size_t yaw_hypotheses = 3;
  // Bound descriptor work before candidate scoring in revisited map cells.
  std::size_t max_spatial_candidates_per_anchor = 128;
  std::size_t max_candidates_per_anchor = 3;
  std::size_t max_total_candidates = 64;
  double max_correspondence_distance_m = 1.2;
  std::size_t max_icp_iterations = 12;
  double trim_fraction = 0.70;
  std::size_t min_inliers = 80;
  double min_inlier_ratio = 0.25;
  double max_rmse_m = 0.35;
  double max_p95_m = 0.65;
  double min_xy_span_m = 1.5;
  double min_z_span_m = 0.25;
  double normal_radius_m = 0.65;
  std::size_t normal_min_neighbors = 8;
  double normal_max_small_to_middle_ratio = 0.20;
  double normal_min_middle_to_large_ratio = 0.05;
  double normal_min_middle_variance_m2 = 0.005;
  std::size_t min_planar_inliers = 60;
  double min_planar_inlier_ratio = 0.30;
  double min_point_to_plane_eigenvalue = 0.01;
  double max_point_to_plane_condition = 100.0;
  // Retained as a diagnostic-only legacy point-to-point condition gate.
  double max_hessian_condition = 1.0e6;
  double max_correction_xy_m = 3.0;
  double max_correction_z_m = 2.0;
  double max_correction_yaw_rad = 0.70;
  double max_inverse_translation_m = 0.25;
  double max_inverse_yaw_rad = 0.08;
  bool require_consensus = true;
  std::size_t min_consistent_matches = 2;
  std::size_t consensus_anchor_tolerance = 3;
  std::size_t consensus_step_tolerance = 1;
  double consensus_translation_m = 0.40;
  double consensus_yaw_rad = 0.10;
};

struct LoopCandidateDiagnostic {
  std::size_t from_index = 0;
  std::size_t to_index = 0;
  bool accepted = false;
  std::string reason;
  double descriptor_score = 0.0;
  double descriptor_margin = 0.0;
  double descriptor_yaw_margin = 0.0;
  double yaw_hypothesis_rad = 0.0;
  std::size_t source_points = 0;
  std::size_t target_points = 0;
  std::size_t inliers = 0;
  double inlier_ratio = 0.0;
  double rmse_m = -1.0;
  double p50_m = -1.0;
  double p95_m = -1.0;
  double hessian_condition = -1.0;
  std::size_t planar_inliers = 0;
  double planar_inlier_ratio = 0.0;
  std::array<double, 4> point_to_plane_eigenvalues{};
  std::array<double, 4> point_to_plane_weak_mode{};
  double point_to_plane_condition = -1.0;
  double correction_xy_m = -1.0;
  double correction_z_m = -1.0;
  double correction_yaw_rad = -1.0;
  double inverse_translation_error_m = -1.0;
  double inverse_yaw_error_rad = -1.0;
  std::size_t iterations = 0;
};

struct LoopConstraintReport {
  std::string schema_version = "lingtu.loop_constraints.v4";
  std::string algorithm_version = "lingtu.loop_verify.3";
  std::string threshold_version = "lingtu.loop_thresholds.v3";
  std::string frame_convention = "patch=body_local,pose=T_map_body,constraint=T_from_to";
  std::string information_convention =
      "body_right_tangent=[omega,upsilon];information_upper=row_major_6x6;"
      "forward_signed_point_to_plane_only";
  std::string options_fingerprint;
  LoopConstraintOptions options;
  std::string poses_fingerprint;
  std::string patches_fingerprint;
  std::size_t pose_count = 0;
  std::size_t patch_count = 0;
  std::size_t candidate_count = 0;
  std::size_t geometrically_verified_count = 0;
  std::size_t accepted_constraint_count = 0;
  std::size_t consensus_support_count = 0;
  std::size_t rejected_count = 0;
  double elapsed_ms = 0.0;
  std::vector<LoopCandidateDiagnostic> candidates;
};

struct LoopConstraintResult {
  bool ok = false;
  std::string code;
  std::string message;
  std::vector<GeometricConstraint> constraints;
  LoopConstraintReport report;
};

struct SequentialConstraintResult {
  bool ok = false;
  std::string code;
  std::string message;
  GeometricConstraint constraint;
  LoopCandidateDiagnostic diagnostic;
};

// The caller owns an immutable, body-local cloud for each keyframe during a
// verification call. Online and saved-map paths use the same geometric gates.
using PatchCloudSource = std::function<std::vector<Point>(std::size_t)>;

// Append-only keyframes and fixed options for one mapping epoch. Only complete
// submaps are cached; callers reset this object together with their keyframes.
struct CachedLoopVerification {
  std::optional<GeometricConstraint> measurement;
  Pose correction;
  LoopCandidateDiagnostic diagnostic;
};
using LoopVerificationCache =
    std::map<std::pair<std::size_t, std::size_t>, CachedLoopVerification>;

std::vector<Point> sample_mapping_cloud(const std::vector<Point> &cloud,
                                      double voxel_size_m, std::size_t max_points);

SequentialConstraintResult generate_sequential_constraint(
    const PatchCloudSource &cloud_at, const std::vector<Keyframe> &keyframes,
    std::size_t from_index, const LoopConstraintOptions &options = {});

LoopConstraintResult generate_loop_constraints(
    const PatchCloudSource &cloud_at, const std::vector<Keyframe> &keyframes,
    const LoopConstraintOptions &options = {}, std::size_t first_to_index = 0,
    LoopVerificationCache *cache = nullptr);

SequentialConstraintResult generate_sequential_constraint(
    const Map &map, const std::vector<Keyframe> &keyframes, std::size_t from_index,
    const LoopConstraintOptions &options = {});

LoopConstraintResult generate_loop_constraints(const Map &map,
                                               const std::vector<Keyframe> &keyframes,
                                               const LoopConstraintOptions &options = {});

bool write_loop_constraints_report(const std::filesystem::path &path,
                                   const LoopConstraintResult &result,
                                   std::string *error = nullptr);

namespace detail {

std::optional<std::pair<std::string, std::string>> validate_loop_inputs(
    const std::vector<Keyframe> &keyframes, const LoopConstraintOptions &options);

std::unique_ptr<PreparedGravityPatch> make_prepared_gravity_patch(
    const std::vector<Point> &body_cloud, const Pose &map_body_pose,
    const LoopConstraintOptions &options);

SequentialConstraintResult verify_sequential_prepared(
    std::size_t from_index, std::size_t to_index,
    const std::vector<Keyframe> &keyframes,
    const PreparedCloud &prepared_target,
    const std::vector<Point> &source_gravity,
    const std::function<const PreparedCloud &()> &prepare_source,
    const LoopConstraintOptions &options);

LoopConstraintResult generate_loop_constraints_cached(
    const std::vector<std::vector<Point>> &body_clouds,
    const std::vector<Keyframe> &keyframes,
    const LoopConstraintOptions &options);

}  // namespace detail

}  // namespace lingtu::localization::map_optimization
