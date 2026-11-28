#ifndef LINGTU_MAP_OPT_CORE_H_
#define LINGTU_MAP_OPT_CORE_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LT_MAP_OPT_CORE_ABI_VERSION 2u

#define LT_MAP_OPT_OK               0
#define LT_MAP_OPT_ERR_NULL_PTR    (-1)
#define LT_MAP_OPT_ERR_INVALID_ARG (-2)
#define LT_MAP_OPT_ERR_CAPACITY    (-3)
#define LT_MAP_OPT_ERR_DEGENERATE  (-4)
#define LT_MAP_OPT_ERR_PANIC       (-255)

#define LT_MAP_OPT_KERNEL_L2     0u
#define LT_MAP_OPT_KERNEL_HUBER  1u
#define LT_MAP_OPT_KERNEL_CAUCHY 2u

#define LT_MAP_OPT_SOLVER_SPARSE_CHOLESKY 0u
#define LT_MAP_OPT_SOLVER_PCG             1u

#define LT_MAP_OPT_PGO_OK                   0
#define LT_MAP_OPT_PGO_INVALID_INPUT        1
#define LT_MAP_OPT_PGO_NO_CONSTRAINTS       2
#define LT_MAP_OPT_PGO_INVALID_POSE         3
#define LT_MAP_OPT_PGO_INVALID_CONSTRAINT   4
#define LT_MAP_OPT_PGO_DISCONNECTED         5
#define LT_MAP_OPT_PGO_INVALID_GRAVITY_REF  6
#define LT_MAP_OPT_PGO_GRAVITY_INCONSISTENT 7
#define LT_MAP_OPT_PGO_QUALITY_FAILED       8
#define LT_MAP_OPT_PGO_SOLVER_FAILED        9

#define LT_MAP_OPT_ONLINE_REASON_NO_CANDIDATE            0u
#define LT_MAP_OPT_ONLINE_REASON_INSUFFICIENT_GEOMETRY   1u
#define LT_MAP_OPT_ONLINE_REASON_CANDIDATE_BUDGET_PENDING 2u
#define LT_MAP_OPT_ONLINE_REASON_ICP_NOT_CONVERGED       3u
#define LT_MAP_OPT_ONLINE_REASON_NONFINITE_TRANSFORM     4u
#define LT_MAP_OPT_ONLINE_REASON_FITNESS_REJECTED        5u
#define LT_MAP_OPT_ONLINE_REASON_OVERLAP_REJECTED        6u
#define LT_MAP_OPT_ONLINE_REASON_VALID_GEOMETRY          7u
#define LT_MAP_OPT_ONLINE_REASON_AMBIGUOUS_PLACE         8u
#define LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_PENDING    9u
#define LT_MAP_OPT_ONLINE_REASON_CONFIRMATION_INCONSISTENT 10u
#define LT_MAP_OPT_ONLINE_REASON_ACCEPTED                11u

/* ==========================================================================
 * ABI Version, Diagnostic & Struct Size Probes
 * ========================================================================== */

uint32_t lt_map_opt_core_abi_version(void);
const char *lt_map_opt_last_error(void);
void lt_map_opt_clear_error(void);
const char *lt_map_opt_reason_str(uint32_t code);
const char *lt_map_opt_online_reason_str(uint32_t code);

size_t lt_map_opt_pose_size(void);
size_t lt_map_opt_point_size(void);
size_t lt_map_opt_edge_size(void);
size_t lt_map_opt_gravity_prior_size(void);
size_t lt_map_opt_pgo_config_size(void);
size_t lt_map_opt_pgo_report_size(void);
size_t lt_map_opt_loop_options_size(void);
size_t lt_map_opt_plane_sample_size(void);
size_t lt_map_opt_plane_info_size(void);
size_t lt_map_opt_candidate_diag_size(void);
size_t lt_map_opt_icp6_config_size(void);
size_t lt_map_opt_icp6_result_size(void);
size_t lt_map_opt_assembly_config_size(void);
size_t lt_map_opt_assembly_stats_size(void);
size_t lt_map_opt_online_config_size(void);
size_t lt_map_opt_online_loop_result_size(void);

/* ==========================================================================
 * Core POD Structures (Explicit Padding, Fixed-Width Fields)
 * ========================================================================== */

typedef struct LtMapOptPose {
  double x;
  double y;
  double z;
  double qw;
  double qx;
  double qy;
  double qz;
} LtMapOptPose;

typedef struct LtMapOptPoint {
  float x;
  float y;
  float z;
  float intensity;
} LtMapOptPoint;

typedef struct LtMapOptEdge {
  size_t from_index;
  size_t to_index;
  LtMapOptPose pose_from_to;
  double information_upper[21];
  uint32_t robust_kernel;
  uint32_t _pad;
  double robust_delta;
} LtMapOptEdge;

typedef struct LtMapOptGravityPrior {
  size_t node_index;
  double body_gravity[3];
  double weight;
} LtMapOptGravityPrior;

typedef struct LtMapOptPgoConfig {
  size_t max_iterations;
  double relative_error_tol;
  double absolute_error_tol;
  double max_gravity_error_rad;
  double lambda_initial;
  double lambda_factor;
  double robust_delta;
  uint32_t robust_kernel;
  uint32_t linear_solver;
  uint32_t pcg_max_iterations;
  uint32_t _pad;
  double pcg_tolerance;
} LtMapOptPgoConfig;

typedef struct LtMapOptPgoReport {
  int32_t status;
  uint8_t converged;
  uint8_t _pad[3];
  size_t iterations;
  double initial_cost;
  double final_cost;
} LtMapOptPgoReport;

typedef struct LtMapOptLoopOptions {
  size_t min_index_separation;
  double min_path_separation_m;
  double candidate_xy_radius_m;
  double candidate_max_abs_z_m;
  size_t submap_half_window;
  double voxel_size_m;
  size_t max_points_per_submap;
  size_t angular_bins;
  size_t radial_bins;
  size_t height_bins;
  double descriptor_max_radius_m;
  double descriptor_min_z_m;
  double descriptor_max_z_m;
  double descriptor_min_similarity;
  double descriptor_min_margin;
  double descriptor_min_yaw_margin;
  size_t yaw_hypotheses;
  size_t max_spatial_candidates_per_anchor;
  size_t max_candidates_per_anchor;
  size_t max_total_candidates;
  double max_correspondence_distance_m;
  size_t max_icp_iterations;
  double trim_fraction;
  size_t min_inliers;
  double min_inlier_ratio;
  double max_rmse_m;
  double max_p95_m;
  double min_xy_span_m;
  double min_z_span_m;
  double normal_radius_m;
  size_t normal_min_neighbors;
  double normal_max_small_to_middle_ratio;
  double normal_min_middle_to_large_ratio;
  double normal_min_middle_variance_m2;
  size_t min_planar_inliers;
  double min_planar_inlier_ratio;
  double min_point_to_plane_eigenvalue;
  double max_point_to_plane_condition;
  double max_correction_xy_m;
  double max_correction_z_m;
  double max_correction_yaw_rad;
  double max_inverse_translation_m;
  double max_inverse_yaw_rad;
  size_t min_consistent_matches;
  size_t consensus_anchor_tolerance;
  size_t consensus_step_tolerance;
  double consensus_translation_m;
  double consensus_yaw_rad;
  uint8_t require_consensus;
  uint8_t _pad[7];
} LtMapOptLoopOptions;

typedef struct LtMapOptPlaneSample {
  double source[3];
  double target[3];
  double normal[3];
} LtMapOptPlaneSample;

typedef struct LtMapOptPlaneInfo {
  uint8_t valid;
  uint8_t _pad[7];
  LtMapOptPose transform;
  double hessian[16];
  double gradient[4];
  size_t rank;
  double sigma;
} LtMapOptPlaneInfo;

typedef struct LtMapOptCandidateDiag {
  size_t from_index;
  size_t to_index;
  uint8_t accepted;
  uint8_t _pad[3];
  uint32_t reason_code;
  double descriptor_score;
  double descriptor_margin;
  double descriptor_yaw_margin;
  double yaw_hypothesis_rad;
  size_t source_points;
  size_t target_points;
  size_t inliers;
  double inlier_ratio;
  double rmse_m;
  double p50_m;
  double p95_m;
  size_t planar_inliers;
  double planar_inlier_ratio;
  double point_to_plane_eigenvalues[4];
  double point_to_plane_weak_mode[4];
  double point_to_plane_condition;
  double correction_xy_m;
  double correction_z_m;
  double correction_yaw_rad;
  double inverse_translation_error_m;
  double inverse_yaw_error_rad;
  size_t iterations;
} LtMapOptCandidateDiag;

typedef struct LtMapOptIcp6Config {
  double max_correspondence_distance_m;
  size_t max_iterations;
  double huber_delta_m;
  double convergence_translation_m;
  double convergence_rotation_rad;
  double normal_radius_m;
  size_t normal_min_neighbors;
  size_t min_inliers;
} LtMapOptIcp6Config;

typedef struct LtMapOptIcp6Result {
  uint8_t ok;
  uint8_t converged;
  uint8_t _pad[6];
  LtMapOptPose transform;
  size_t iterations;
  size_t inliers;
  double inlier_ratio;
  double rmse_m;
  double information_upper[21];
} LtMapOptIcp6Result;

typedef struct LtMapOptAssemblyConfig {
  double voxel_size_m;
  size_t max_output_points;
  uint32_t min_submap_observations;
  uint32_t min_voxel_points;
  double outlier_radius_m;
  uint32_t outlier_min_neighbors;
  uint32_t _pad;
} LtMapOptAssemblyConfig;

typedef struct LtMapOptAssemblyStats {
  size_t input_points;
  size_t finite_points;
  size_t voxel_count;
  size_t dynamic_pruned_voxels;
  size_t outlier_pruned_points;
  size_t output_points;
} LtMapOptAssemblyStats;

typedef struct LtMapOptOnlineConfig {
  double radius_m;
  double min_time_s;
  int32_t submap_half_window;
  uint32_t _pad;
  double voxel_m;
  double max_fitness;
  double correspondence_m;
  double inlier_distance_m;
  double min_overlap;
  double translation_sigma_m;
  double rotation_sigma_rad;
  double huber_k;
  double confirm_distance_m;
  double consistency_m;
  double consistency_rad;
  double odom_variance[6];
} LtMapOptOnlineConfig;

typedef struct LtMapOptOnlineLoopResult {
  size_t current;
  double stamp_s;
  uint8_t accepted;
  uint8_t _pad0[3];
  int32_t previous;
  uint32_t reason_code;
  uint32_t _pad1;
  double fitness;
  double overlap;
  double inlier_rmse_m;
  double correction_translation_m;
  double correction_rotation_rad;
  double variance[6];
  LtMapOptPose measurement;
  int32_t support_current;
  int32_t support_previous;
  double consistency_translation_m;
  double consistency_rotation_rad;
  size_t candidate_count;
  size_t verified_candidates;
  double elapsed_ms;
  size_t source_points;
  size_t target_points;
  size_t target_frame_count;
} LtMapOptOnlineLoopResult;

/* ==========================================================================
 * 1. SE(3) Lie Algebra & Gravity Factor Evaluation
 * ========================================================================== */

int32_t lt_map_opt_se3_exp(const double xi[6], LtMapOptPose *pose_out);
int32_t lt_map_opt_se3_log(const LtMapOptPose *pose, double xi_out[6]);
int32_t lt_map_opt_se3_right_jacobian_inv(const double xi[6], double jr_inv_rm_out[36]);

int32_t lt_map_opt_se3_between_eval(
    const LtMapOptPose *z_from_to,
    const LtMapOptPose *from_pose,
    const LtMapOptPose *to_pose,
    double err_out[6],
    double h_from_rm_out[36],
    double h_to_rm_out[36]);

int32_t lt_map_opt_evaluate_gravity_relative(
    const LtMapOptPose *relative,
    const LtMapOptPose *from_ref,
    const LtMapOptPose *to_ref,
    const double from_state[4],
    const double to_state[4],
    double err_out[6],
    double h_from_rm_out[24],
    double h_to_rm_out[24]);

/* ==========================================================================
 * 2. Graph Validation, Connectivity & Sparse Pose-Graph Optimization
 * ========================================================================== */

typedef struct LtMapOptPgoSolverHandle LtMapOptPgoSolverHandle;

uint8_t lt_map_opt_valid_information_upper(const double upper21[21]);

int32_t lt_map_opt_connected_pose_indices(
    size_t pose_count,
    const size_t *edge_pairs,
    size_t edge_count,
    size_t root,
    size_t *indices_out,
    size_t out_cap,
    size_t *out_count);

LtMapOptPgoSolverHandle *lt_map_opt_pgo_solver_create(const LtMapOptPgoConfig *config);
void lt_map_opt_pgo_solver_destroy(LtMapOptPgoSolverHandle *handle);
int32_t lt_map_opt_pgo_solver_reset(LtMapOptPgoSolverHandle *handle);
int32_t lt_map_opt_pgo_solver_configure(
    LtMapOptPgoSolverHandle *handle,
    const LtMapOptPgoConfig *config);

int32_t lt_map_opt_solve_gravity_pgo(
    const LtMapOptPose *initial_poses,
    size_t pose_count,
    const LtMapOptPose *gravity_ref,
    size_t gravity_ref_count,
    const LtMapOptEdge *edges,
    size_t edge_count,
    const LtMapOptPgoConfig *config,
    LtMapOptPose *poses_out,
    LtMapOptPgoReport *report_out);

int32_t lt_map_opt_solve_se3_pgo(
    const LtMapOptPose *initial_poses,
    size_t pose_count,
    const LtMapOptEdge *edges,
    size_t edge_count,
    const LtMapOptGravityPrior *gravity_priors,
    size_t gravity_prior_count,
    const LtMapOptPgoConfig *config,
    LtMapOptPose *poses_out,
    LtMapOptPgoReport *report_out);

int32_t lt_map_opt_pgo_solver_step_se3(
    LtMapOptPgoSolverHandle *handle,
    const LtMapOptPose *initial_poses,
    size_t pose_count,
    const LtMapOptEdge *edges,
    size_t edge_count,
    const LtMapOptGravityPrior *gravity_priors,
    size_t gravity_prior_count,
    LtMapOptPose *poses_out,
    LtMapOptPgoReport *report_out);

/* ==========================================================================
 * 3. KD-Tree, PreparedCloud, Plane Information & Loop-Closure ICP
 * ========================================================================== */

typedef struct LtMapOptKdTreeHandle LtMapOptKdTreeHandle;
typedef struct LtMapOptPreparedCloudHandle LtMapOptPreparedCloudHandle;
typedef struct LtMapOptLoopBatchHandle LtMapOptLoopBatchHandle;

LtMapOptKdTreeHandle *lt_map_opt_kdtree_create(const LtMapOptPoint *points, size_t count);
void lt_map_opt_kdtree_destroy(LtMapOptKdTreeHandle *handle);
size_t lt_map_opt_kdtree_size(const LtMapOptKdTreeHandle *handle);

uint8_t lt_map_opt_kdtree_nearest_within_strict(
    const LtMapOptKdTreeHandle *handle,
    LtMapOptPoint query,
    double max_distance_sq,
    size_t *best_index_out,
    double *best_distance_sq_out);

int32_t lt_map_opt_kdtree_radius_search(
    const LtMapOptKdTreeHandle *handle,
    LtMapOptPoint query,
    double radius_squared,
    size_t *indices_out,
    size_t out_cap,
    size_t *out_count);

int32_t lt_map_opt_voxel_downsample(
    const LtMapOptPoint *points_in,
    size_t point_count,
    double voxel_size_m,
    size_t max_points,
    LtMapOptPoint *points_out,
    size_t out_cap,
    size_t *out_count);

int32_t lt_map_opt_validate_loop_inputs(
    const LtMapOptPose *poses,
    size_t pose_count,
    const LtMapOptLoopOptions *options);

int32_t lt_map_opt_point_to_plane_jacobian(
    const double transformed_source[3],
    const double normal[3],
    double jac_out[4]);

int32_t lt_map_opt_refine_plane_information(
    const LtMapOptPlaneSample *samples,
    size_t sample_count,
    const LtMapOptPose *initial,
    size_t iterations,
    LtMapOptPlaneInfo *info_out,
    double *residuals_out,
    size_t residuals_cap);

int32_t lt_map_opt_measure_plane_information(
    const LtMapOptPlaneSample *samples,
    size_t sample_count,
    const LtMapOptPose *transform,
    LtMapOptPlaneInfo *info_out,
    double *residuals_out,
    size_t residuals_cap);

int32_t lt_map_opt_gravity_left_to_body_right_jacobian(
    const LtMapOptPose *gravity_from_to,
    const LtMapOptPose *gravity_body_to,
    double jac_4x6_rm_out[24]);

int32_t lt_map_opt_body_right_information_upper(
    const double gravity_hessian_rm[16],
    double sigma,
    const LtMapOptPose *gravity_from_to,
    const LtMapOptPose *gravity_body_to,
    double upper21_out[21]);

LtMapOptPreparedCloudHandle *lt_map_opt_prepared_patch_create(
    const LtMapOptPoint *body_cloud,
    size_t point_count,
    const LtMapOptPose *map_body_pose,
    const LtMapOptLoopOptions *options);

LtMapOptPreparedCloudHandle *lt_map_opt_prepared_cloud_create(
    const LtMapOptPoint *points,
    size_t point_count,
    const LtMapOptLoopOptions *options);

void lt_map_opt_prepared_cloud_destroy(LtMapOptPreparedCloudHandle *handle);
size_t lt_map_opt_prepared_cloud_point_count(const LtMapOptPreparedCloudHandle *handle);

int32_t lt_map_opt_verify_sequential_prepared(
    size_t from_index,
    size_t to_index,
    const LtMapOptPose *poses,
    size_t pose_count,
    const LtMapOptPreparedCloudHandle *prepared_target,
    const LtMapOptPreparedCloudHandle *prepared_source,
    const LtMapOptLoopOptions *options,
    uint8_t *accepted_out,
    LtMapOptEdge *edge_out,
    LtMapOptCandidateDiag *diag_out);

int32_t lt_map_opt_verify_sequential_body_clouds(
    size_t from_index,
    size_t to_index,
    const LtMapOptPose *poses,
    size_t pose_count,
    const LtMapOptPoint *target_body,
    size_t target_count,
    const LtMapOptPoint *source_body,
    size_t source_count,
    const LtMapOptLoopOptions *options,
    uint8_t *accepted_out,
    LtMapOptEdge *edge_out,
    LtMapOptCandidateDiag *diag_out);

int32_t lt_map_opt_collect_needed_patches(
    const LtMapOptPose *poses,
    size_t pose_count,
    const LtMapOptLoopOptions *options,
    size_t *patches_out,
    size_t out_cap,
    size_t *out_count);

LtMapOptLoopBatchHandle *lt_map_opt_verify_loops_cached(
    const LtMapOptPoint *all_points,
    size_t total_points,
    const size_t *cloud_offsets,
    const LtMapOptPose *poses,
    size_t pose_count,
    const LtMapOptLoopOptions *options);

void lt_map_opt_loop_batch_destroy(LtMapOptLoopBatchHandle *handle);

int32_t lt_map_opt_loop_batch_counts(
    const LtMapOptLoopBatchHandle *handle,
    size_t *candidate_count_out,
    size_t *verified_count_out,
    size_t *accepted_count_out,
    size_t *consensus_support_count_out,
    size_t *rejected_count_out);

int32_t lt_map_opt_loop_batch_copy(
    const LtMapOptLoopBatchHandle *handle,
    LtMapOptEdge *constraints_out,
    size_t constraints_cap,
    LtMapOptCandidateDiag *diagnostics_out,
    size_t diagnostics_cap);

int32_t lt_map_opt_register_6dof(
    const LtMapOptPoint *source,
    size_t source_count,
    const LtMapOptPreparedCloudHandle *prepared_target,
    const LtMapOptPose *initial,
    const LtMapOptIcp6Config *config,
    LtMapOptIcp6Result *result_out);

/* ==========================================================================
 * 4. Point-Cloud Transform, Map Assembly & Constraint Merging
 * ========================================================================== */

int32_t lt_map_opt_transform_cloud(
    const LtMapOptPoint *points_in,
    size_t point_count,
    const LtMapOptPose *pose,
    LtMapOptPoint *points_out,
    size_t out_cap);

int32_t lt_map_opt_assemble_submaps(
    const LtMapOptPoint *all_points,
    size_t total_points,
    const size_t *cloud_offsets,
    const LtMapOptPose *poses,
    size_t submap_count,
    const LtMapOptAssemblyConfig *config,
    LtMapOptPoint *points_out,
    size_t out_cap,
    LtMapOptAssemblyStats *stats_out);

int32_t lt_map_opt_merge_constraints(
    const LtMapOptEdge *sequential,
    size_t sequential_count,
    const LtMapOptEdge *loops,
    size_t loop_count,
    LtMapOptEdge *merged_out,
    size_t out_cap,
    size_t *out_count);

int32_t lt_map_opt_select_sequential_bridges(
    size_t pose_count,
    const size_t *edge_pairs,
    size_t edge_count,
    size_t to_index,
    uint8_t adjacent_ok,
    size_t max_gap_limit,
    size_t *bridges_out,
    size_t out_cap,
    size_t *out_count);

/* ==========================================================================
 * 5. Online Incremental Loop-Closure Backend & Adaptive Preview Grid (ABI v2)
 * ========================================================================== */

typedef struct LtMapOptOnlineBackendHandle LtMapOptOnlineBackendHandle;
typedef struct LtMapOptPreviewGridHandle LtMapOptPreviewGridHandle;

LtMapOptOnlineBackendHandle *lt_map_opt_online_backend_create(
    const LtMapOptOnlineConfig *config);
void lt_map_opt_online_backend_destroy(LtMapOptOnlineBackendHandle *handle);
int32_t lt_map_opt_online_backend_reset(LtMapOptOnlineBackendHandle *handle);
int32_t lt_map_opt_online_backend_configure(
    LtMapOptOnlineBackendHandle *handle,
    const LtMapOptOnlineConfig *config);

int32_t lt_map_opt_online_backend_append(
    LtMapOptOnlineBackendHandle *handle,
    double stamp_s,
    const LtMapOptPose *odom,
    const LtMapOptPoint *points,
    size_t point_count,
    uint8_t relocalized,
    LtMapOptOnlineLoopResult *result_out);

int32_t lt_map_opt_online_backend_append_recorded(
    LtMapOptOnlineBackendHandle *handle,
    double stamp_s,
    const LtMapOptPose *odom,
    const LtMapOptPoint *points,
    size_t point_count,
    uint8_t relocalized,
    const LtMapOptOnlineLoopResult *recorded,
    const size_t *target_frames,
    size_t target_frame_count,
    LtMapOptOnlineLoopResult *result_out);

size_t lt_map_opt_online_backend_pose_count(const LtMapOptOnlineBackendHandle *handle);
int32_t lt_map_opt_online_backend_copy_poses(
    const LtMapOptOnlineBackendHandle *handle,
    LtMapOptPose *poses_out,
    size_t out_cap,
    size_t *out_count);
size_t lt_map_opt_online_backend_loop_count(const LtMapOptOnlineBackendHandle *handle);
double lt_map_opt_online_backend_error(const LtMapOptOnlineBackendHandle *handle);
size_t lt_map_opt_online_backend_filtered_point_bytes(const LtMapOptOnlineBackendHandle *handle);
int32_t lt_map_opt_online_backend_record_target_frames(
    const LtMapOptOnlineBackendHandle *handle,
    size_t record_index,
    size_t *frames_out,
    size_t out_cap,
    size_t *out_count);

LtMapOptPreviewGridHandle *lt_map_opt_preview_create(
    double initial_voxel_m,
    size_t max_points);
void lt_map_opt_preview_destroy(LtMapOptPreviewGridHandle *handle);
int32_t lt_map_opt_preview_reset(
    LtMapOptPreviewGridHandle *handle,
    double initial_voxel_m,
    size_t max_points);
int32_t lt_map_opt_preview_add_transformed(
    LtMapOptPreviewGridHandle *handle,
    const LtMapOptPoint *body_points,
    size_t point_count,
    const LtMapOptPose *pose);
size_t lt_map_opt_preview_point_count(const LtMapOptPreviewGridHandle *handle);
int32_t lt_map_opt_preview_copy_points(
    const LtMapOptPreviewGridHandle *handle,
    LtMapOptPoint *points_out,
    size_t out_cap,
    size_t *out_count);

/* ==========================================================================
 * 6. Cloud, Pose, Patch, Constraints I/O, Pipelines & CLI Entrypoints
 * ========================================================================== */

typedef struct LtMapOptPointVecHandle LtMapOptPointVecHandle;
typedef struct LtMapOptKeyframeVecHandle LtMapOptKeyframeVecHandle;
typedef struct LtMapOptStringVecHandle LtMapOptStringVecHandle;
typedef struct LtMapOptEdgeVecHandle LtMapOptEdgeVecHandle;
typedef struct LtMapOptMapResultHandle LtMapOptMapResultHandle;
typedef struct LtMapOptAssemblyResultHandle LtMapOptAssemblyResultHandle;

LtMapOptPointVecHandle *lt_map_opt_read_pcd(const char *path);
size_t lt_map_opt_point_vec_len(const LtMapOptPointVecHandle *handle);
const LtMapOptPoint *lt_map_opt_point_vec_data(const LtMapOptPointVecHandle *handle);
void lt_map_opt_point_vec_destroy(LtMapOptPointVecHandle *handle);

LtMapOptKeyframeVecHandle *lt_map_opt_read_poses(const char *path);
size_t lt_map_opt_keyframe_vec_len(const LtMapOptKeyframeVecHandle *handle);
int32_t lt_map_opt_keyframe_vec_get(
    const LtMapOptKeyframeVecHandle *handle,
    size_t index,
    const char **name_out,
    LtMapOptPose *pose_out);
void lt_map_opt_keyframe_vec_destroy(LtMapOptKeyframeVecHandle *handle);

LtMapOptStringVecHandle *lt_map_opt_sorted_pcd_files(const char *directory);
size_t lt_map_opt_string_vec_len(const LtMapOptStringVecHandle *handle);
const char *lt_map_opt_string_vec_get(const LtMapOptStringVecHandle *handle, size_t index);
void lt_map_opt_string_vec_destroy(LtMapOptStringVecHandle *handle);

LtMapOptEdgeVecHandle *lt_map_opt_read_constraints(const char *path);
size_t lt_map_opt_edge_vec_len(const LtMapOptEdgeVecHandle *handle);
const LtMapOptEdge *lt_map_opt_edge_vec_data(const LtMapOptEdgeVecHandle *handle);
void lt_map_opt_edge_vec_destroy(LtMapOptEdgeVecHandle *handle);

int32_t lt_map_opt_write_constraints_atomic(
    const char *path,
    const LtMapOptEdge *edges,
    size_t count);

int32_t lt_map_opt_check_map(
    const char *map_dir,
    const char *map_pcd,
    const char *poses_txt,
    const char *patches_dir,
    uint8_t *ok_out,
    size_t *patch_count_out,
    char *code_buf,
    size_t code_cap,
    char *msg_buf,
    size_t msg_cap);

int32_t lt_map_opt_path_is_within(
    const char *candidate,
    const char *directory,
    uint8_t *within_out);

int32_t lt_map_opt_json_escape(
    const char *input,
    char *out_buf,
    size_t out_cap,
    size_t *out_len);

LtMapOptMapResultHandle *lt_map_opt_optimize_map(
    const char *map_dir,
    const char *map_pcd,
    const char *poses_txt,
    const char *patches_dir,
    const char *manifest_path,
    const char *output_dir,
    const char *strategy,
    size_t max_iterations,
    double max_gravity_error_rad,
    const LtMapOptEdge *edges,
    size_t edge_count,
    const char *const *gravity_ref_names,
    const LtMapOptPose *gravity_ref_poses,
    size_t gravity_ref_count);
void lt_map_opt_map_result_destroy(LtMapOptMapResultHandle *handle);
int32_t lt_map_opt_map_result_inspect(
    const LtMapOptMapResultHandle *handle,
    uint8_t *ok_out,
    uint8_t *changed_out,
    size_t *patch_count_out,
    size_t *pose_count_out,
    size_t *factor_count_out,
    size_t *iterations_out,
    const char **code_out,
    const char **message_out,
    const char **report_path_out);

LtMapOptAssemblyResultHandle *lt_map_opt_assemble_map_constraints(
    const char *map_dir,
    const char *map_pcd,
    const char *poses_txt,
    const char *patches_dir,
    const char *manifest_path,
    const LtMapOptLoopOptions *options);
void lt_map_opt_assembly_result_destroy(LtMapOptAssemblyResultHandle *handle);
int32_t lt_map_opt_assembly_result_inspect(
    const LtMapOptAssemblyResultHandle *handle,
    uint8_t *ready_out,
    uint8_t *evidence_insufficient_out,
    size_t *pose_count_out,
    size_t *sequential_count_out,
    size_t *loop_count_out,
    const char **code_out,
    const char **message_out,
    size_t *edge_count_out,
    const LtMapOptEdge **edges_out);

int32_t lt_map_opt_write_loop_report(
    const char *path,
    uint8_t ok,
    const char *code,
    const char *message,
    const LtMapOptLoopOptions *options,
    size_t pose_count,
    size_t patch_count,
    size_t candidate_count,
    size_t geometrically_verified_count,
    size_t accepted_constraint_count,
    size_t consensus_support_count,
    size_t rejected_count,
    double elapsed_ms,
    const LtMapOptEdge *constraints_ptr,
    size_t constraints_count,
    const LtMapOptCandidateDiag *candidates_ptr,
    size_t candidates_count);

int32_t lt_map_opt_pgo_cli_main(int32_t argc, const char *const *argv);
int32_t lt_map_opt_loop_cli_main(int32_t argc, const char *const *argv);

#ifdef __cplusplus
}
#endif

#endif /* LINGTU_MAP_OPT_CORE_H_ */
