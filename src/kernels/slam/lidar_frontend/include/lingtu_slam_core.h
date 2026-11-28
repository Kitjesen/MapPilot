#ifndef LINGTU_SLAM_CORE_H_
#define LINGTU_SLAM_CORE_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LT_SLAM_CORE_ABI_VERSION 6u

#define LT_SLAM_OK               0
#define LT_SLAM_ERR_NULL_PTR    (-1)
#define LT_SLAM_ERR_INVALID_ARG (-2)
#define LT_SLAM_ERR_CAPACITY    (-3)
#define LT_SLAM_ERR_DEGENERATE  (-4)
#define LT_SLAM_ERR_IO          (-5)
#define LT_SLAM_ERR_EMPTY       (-6)
#define LT_SLAM_ERR_PANIC       (-255)

/* ==========================================================================
 * ABI Version, Diagnostic & Struct Size Probes
 * ========================================================================== */

uint32_t lt_slam_core_abi_version(void);
const char *lt_slam_last_error(void);
void lt_slam_clear_error(void);

size_t lt_slam_raw_timed_point_size(void);
size_t lt_slam_point_size(void);
size_t lt_slam_extrinsic_size(void);
size_t lt_slam_imu_pose_size(void);
size_t lt_slam_end_state_size(void);
size_t lt_slam_deskew_config_size(void);
size_t lt_slam_scale_voxel_config_size(void);
size_t lt_slam_scale_voxel_stats_size(void);
size_t lt_slam_adaptive_voxel_config_size(void);
size_t lt_slam_plane_fit_size(void);
size_t lt_slam_probability_plane_size(void);
size_t lt_slam_icp_eval_result_size(void);
size_t lt_slam_icp_planar_config_size(void);
size_t lt_slam_icp_planar_result_size(void);
size_t lt_slam_icp_seed_config_size(void);
size_t lt_slam_icp_seed_result_size(void);
size_t lt_slam_ikd_box_size(void);
size_t lt_slam_ikdtree_config_size(void);
size_t lt_slam_ikdtree_stats_size(void);
size_t lt_slam_eskf_state_size(void);
size_t lt_slam_eskf_noise_size(void);
size_t lt_slam_ikdmap_config_size(void);
size_t lt_slam_ikdmap_add_result_size(void);
size_t lt_slam_hybrid_map_point_size(void);
size_t lt_slam_hybrid_point_bucket_span_size(void);
size_t lt_slam_hybrid_point_match_size(void);
size_t lt_slam_plane_batch_counts_size(void);
size_t lt_slam_localizability_result_size(void);
size_t lt_slam_match_params_size(void);
size_t lt_slam_match_eval_result_size(void);
size_t lt_slam_chunk_point_size(void);
size_t lt_slam_map_metadata_size(void);
size_t lt_slam_pose3d_size(void);
size_t lt_slam_saved_candidate_eval_size(void);
size_t lt_slam_saved_select_result_size(void);
size_t lt_slam_door_config_size(void);
size_t lt_slam_door_output_size(void);
size_t lt_slam_self_exit_config_size(void);
size_t lt_slam_self_exit_frame_size(void);
size_t lt_slam_self_exit_output_size(void);

/* ==========================================================================
 * 1. LiDAR Point Selection & Piecewise IMU Motion Undistortion
 * ========================================================================== */

typedef struct LtSlamRawTimedPoint {
  float x;
  float y;
  float z;
  float intensity;
  uint64_t offset_ns;
  uint8_t line;
  uint8_t tag;
  uint8_t _pad[6];
} LtSlamRawTimedPoint;

typedef struct LtSlamPoint {
  float x;
  float y;
  float z;
  float intensity;
  float normal_x;
  float normal_y;
  float normal_z;
  float curvature;
} LtSlamPoint;

typedef struct LtSlamExtrinsic {
  double r_il[9]; /* Row-major 3x3 imu_from_lidar rotation */
  double t_il[3]; /* imu_from_lidar translation */
} LtSlamExtrinsic;

typedef struct LtSlamImuPose {
  double offset_time;
  double q_wxyz[4];
  double p[3];
  double v[3];
  double gyr[3];
  double acc[3];
} LtSlamImuPose;

typedef struct LtSlamEndState {
  double q_wxyz[4];
  double p[3];
} LtSlamEndState;

typedef struct LtSlamDeskewConfig {
  double blind_m;
  double max_range_m;
  int32_t stride;
  uint8_t skip_first;
  uint8_t check_livox_tag;
  uint8_t _pad[2];
} LtSlamDeskewConfig;

int32_t lt_slam_select_timed_points(
    const LtSlamRawTimedPoint *raw_points,
    size_t raw_count,
    const LtSlamDeskewConfig *config,
    LtSlamPoint *points_out,
    size_t out_cap,
    size_t *out_count);

int32_t lt_slam_undistort_scan_points(
    LtSlamPoint *points_inout,
    size_t point_count,
    const LtSlamExtrinsic *extrinsic,
    const LtSlamImuPose *imu_poses,
    size_t imu_pose_count,
    const LtSlamEndState *end_state);

int32_t lt_slam_undistort_scan_strided(
    float *points_buf,
    size_t point_count,
    size_t stride_floats,
    size_t xyz_offset_floats,
    size_t curvature_offset_floats,
    const LtSlamExtrinsic *extrinsic,
    const LtSlamImuPose *imu_poses,
    size_t imu_pose_count,
    const LtSlamEndState *end_state);

int32_t lt_slam_undistort_scan_raw(
    const float *raw_xyzit,
    size_t raw_count,
    const LtSlamDeskewConfig *config,
    const LtSlamExtrinsic *extrinsic,
    const LtSlamImuPose *imu_poses,
    size_t imu_pose_count,
    const LtSlamEndState *end_state,
    LtSlamPoint *points_out,
    size_t out_cap,
    size_t *out_count);

/* ==========================================================================
 * 2. Scale-Aware Voxel Downsampling, Centroid Filter & Adaptive P-Controller
 * ========================================================================== */

typedef struct LtSlamScaleVoxelizerHandle LtSlamScaleVoxelizerHandle;

typedef struct LtSlamScaleVoxelConfig {
  double initial_leaf;
  int32_t window_size;
  int32_t setpoint_exponent;
  double scale_threshold;
  double min_points;
  double max_points;
  double error_sensitivity;
  double error_rate_sensitivity;
  double p_gain_min;
  double p_gain_max;
  double d_gain_min;
  double d_gain_max;
} LtSlamScaleVoxelConfig;

typedef struct LtSlamScaleVoxelStats {
  double leaf_size;
  double median_range;
  double scale_indicator;
  double setpoint;
  double tracking_error;
  size_t mapping_count;
  size_t estimation_count;
} LtSlamScaleVoxelStats;

typedef struct LtSlamAdaptiveVoxelConfig {
  double target_points;
  double alpha;
  double min_voxel;
  double max_voxel;
} LtSlamAdaptiveVoxelConfig;

LtSlamScaleVoxelizerHandle *lt_slam_scale_voxelizer_create(
    const LtSlamScaleVoxelConfig *config);
void lt_slam_scale_voxelizer_destroy(LtSlamScaleVoxelizerHandle *handle);
int32_t lt_slam_scale_voxelizer_reset(LtSlamScaleVoxelizerHandle *handle);
int32_t lt_slam_scale_voxelizer_configure(
    LtSlamScaleVoxelizerHandle *handle,
    const LtSlamScaleVoxelConfig *config);
double lt_slam_scale_voxelizer_leaf_size(
    const LtSlamScaleVoxelizerHandle *handle);

int32_t lt_slam_scale_voxelize_points(
    LtSlamScaleVoxelizerHandle *handle,
    const LtSlamPoint *points,
    size_t point_count,
    double scan_end_time,
    double blind_distance,
    LtSlamPoint *mapping_out,
    size_t mapping_cap,
    LtSlamPoint *estimation_out,
    size_t estimation_cap,
    LtSlamScaleVoxelStats *stats_out);

int32_t lt_slam_scale_voxelize_strided_indices(
    LtSlamScaleVoxelizerHandle *handle,
    const float *points_buf,
    size_t point_count,
    size_t stride_floats,
    size_t xyz_offset_floats,
    size_t curvature_offset_floats,
    double scan_end_time,
    double blind_distance,
    uint32_t *mapping_indices_out,
    size_t mapping_cap,
    uint32_t *estimation_indices_out,
    size_t estimation_cap,
    LtSlamScaleVoxelStats *stats_out);

int32_t lt_slam_voxel_centroid_filter(
    const LtSlamPoint *points_in,
    size_t point_count,
    double leaf_size,
    double blind_distance,
    LtSlamPoint *points_out,
    size_t out_cap,
    size_t *out_count);

int32_t lt_slam_voxel_centroid_filter_strided(
    const float *points_in,
    size_t point_count,
    size_t stride_floats,
    size_t xyz_offset_floats,
    size_t intensity_offset_floats,
    size_t normal_offset_floats,
    size_t curvature_offset_floats,
    double leaf_size,
    double blind_distance,
    LtSlamPoint *points_out,
    size_t out_cap,
    size_t *out_count);

int32_t lt_slam_adaptive_voxel_clamp(
    double *voxel_inout,
    LtSlamAdaptiveVoxelConfig *config_inout);

double lt_slam_adaptive_voxel_step(
    double current_voxel,
    size_t n_points,
    const LtSlamAdaptiveVoxelConfig *config);

/* ==========================================================================
 * 3. Plane Fitting, Spatial-Voxel / KD-Tree NN & ICP Normal Equations
 * ========================================================================== */

typedef struct LtSlamVoxelIndexHandle LtSlamVoxelIndexHandle;
typedef struct LtSlamKdTreeHandle LtSlamKdTreeHandle;

typedef struct LtSlamPlaneFit {
  double normal[3];
  double center[3];
  double d;
  double rmse;
  double planarity;
  uint32_t valid;
  uint32_t _pad;
} LtSlamPlaneFit;

typedef struct LtSlamProbabilityPlane {
  double normal[3];
  double center[3];
  double covariance[36]; /* Row-major 6x6 [normal, center] covariance */
  double radius;
  size_t support_points;
} LtSlamProbabilityPlane;

typedef struct LtSlamIcpEvalResult {
  double fitness;
  double squared_error;
  double pos_cov_trace;
  int32_t evaluated_points;
  int32_t inliers;
  uint8_t converged;
  uint8_t _pad[7];
} LtSlamIcpEvalResult;

typedef struct LtSlamIcpPlanarConfig {
  double max_correspondence_distance_m;
  double max_xy_m;
  double max_z_m;
  double max_yaw_rad;
  int32_t max_iterations;
  uint8_t compute_covariance;
  uint8_t _pad[3];
} LtSlamIcpPlanarConfig;

typedef struct LtSlamIcpPlanarResult {
  float transform_col_major[16];
  double fitness_score;
  double pos_cov_trace;
  int32_t iterations;
  int32_t inliers;
  int32_t evaluated_points;
  uint8_t ok;
  uint8_t converged;
  uint8_t _pad[2];
} LtSlamIcpPlanarResult;

#define LT_SLAM_SEED_OK               0u
#define LT_SLAM_SEED_INVALID          1u
#define LT_SLAM_SEED_CANCELLED        2u
#define LT_SLAM_SEED_QUALITY_REJECTED 3u
#define LT_SLAM_SEED_OUTSIDE_SEARCH   4u

typedef struct LtSlamIcpSeedConfig {
  double correspondence_distance_m;
  double coarse_distance_m;
  double max_seed_mse;
  double min_overlap_ratio;
  double max_xy_m;
  double max_z_m;
  double max_yaw_rad;
  int32_t coarse_max_iterations;
  int32_t fine_max_iterations;
  int32_t num_threads;
  int32_t _pad;
} LtSlamIcpSeedConfig;

typedef struct LtSlamIcpSeedResult {
  float transform_col_major[16];
  double fitness_score;
  double pos_cov_trace;
  double support_ratio;
  double overlap_inlier_ratio;
  int32_t iterations;
  int32_t inliers;
  int32_t input_points;
  int32_t evaluated_points;
  uint8_t converged;
  uint8_t status;
  uint8_t _pad[6];
} LtSlamIcpSeedResult;

typedef uint8_t (*LtSlamCancelFn)(const void *ctx);

int32_t lt_slam_fit_plane_5pt(
    const double points_xyz[15],
    double max_rmse,
    LtSlamPlaneFit *out);

int32_t lt_slam_fit_plane_pca(
    const double *points_xyz,
    size_t point_count,
    double max_rmse,
    LtSlamPlaneFit *out);

int32_t lt_slam_fit_probability_plane(
    const double *points_xyz,
    const double *point_covs_row_major,
    size_t point_count,
    double max_rmse,
    LtSlamProbabilityPlane *out);

double lt_slam_plane_residual_variance(
    const LtSlamProbabilityPlane *plane,
    const double point_world[3],
    const double meas_cov_row_major[9]);

double lt_slam_scaled_plane_information(
    double prior_scale,
    double residual_variance);

int32_t lt_slam_ieskf_pack_and_accumulate_pose6(
    const double r_wb_row_major[9],
    double prior_scale,
    const double *normals_xyz,
    const double *points_imu_xyz,
    const double *residuals,
    const double *residual_variances,
    size_t count,
    double *h_pose_row_major_out,
    double *inv_var_out,
    double hth_row_major_out[36],
    double htr_out[6]);

LtSlamVoxelIndexHandle *lt_slam_voxel_index_create(
    const float *points_xyz,
    size_t point_count,
    double voxel_size);
void lt_slam_voxel_index_destroy(LtSlamVoxelIndexHandle *handle);

int32_t lt_slam_voxel_index_nearest_within(
    const LtSlamVoxelIndexHandle *handle,
    float qx,
    float qy,
    float qz,
    double max_distance_sq,
    size_t *best_index_out,
    double *best_distance_sq_out);

size_t lt_slam_voxel_index_knn(
    const LtSlamVoxelIndexHandle *handle,
    float qx,
    float qy,
    float qz,
    size_t k,
    double max_distance_sq,
    size_t *indices_out,
    double *distances_sq_out);

LtSlamKdTreeHandle *lt_slam_kdtree_create(
    const float *points_xyz,
    size_t point_count);
void lt_slam_kdtree_destroy(LtSlamKdTreeHandle *handle);
uint8_t lt_slam_kdtree_empty(const LtSlamKdTreeHandle *handle);

int32_t lt_slam_kdtree_nearest_within(
    const LtSlamKdTreeHandle *handle,
    float qx,
    float qy,
    float qz,
    double max_distance_sq,
    size_t *best_index_out,
    double *best_distance_sq_out);

int32_t lt_slam_icp_accumulate_p2plane_6x6(
    const double r_st_row_major[9],
    const double t_st[3],
    const double *src_xyz,
    const double *tgt_xyz,
    const double *tgt_normals_xyz,
    const double *weights,
    size_t count,
    double jtj_row_major_out[36],
    double jtr_out[6],
    double *squared_error_out);

int32_t lt_slam_icp_accumulate_p2point_6x6(
    const double r_st_row_major[9],
    const double t_st[3],
    const double *src_xyz,
    const double *tgt_xyz,
    double huber_delta,
    size_t count,
    double jtj_row_major_out[36],
    double jtr_out[6],
    double *squared_error_out);

int32_t lt_slam_icp_evaluate_fixed(
    const LtSlamKdTreeHandle *tree,
    const float *source_xyz,
    size_t source_count,
    const float *target_xyz,
    size_t target_count,
    const float source_to_target_col_major[16],
    double max_correspondence_distance_m,
    const float target_min_bound[3],
    const float target_max_bound[3],
    uint8_t compute_covariance,
    LtSlamIcpEvalResult *out);

int32_t lt_slam_icp_align_planar(
    const LtSlamKdTreeHandle *tree,
    const float *source_xyz,
    size_t source_count,
    const float *target_xyz,
    size_t target_count,
    const float guess_col_major[16],
    const float target_min_bound[3],
    const float target_max_bound[3],
    const LtSlamIcpPlanarConfig *config,
    LtSlamIcpPlanarResult *out);

int32_t lt_slam_icp_verify_seed_planar(
    const LtSlamKdTreeHandle *tree,
    const float *source_xyz,
    size_t source_count,
    const float *target_xyz,
    size_t target_count,
    const float guess_col_major[16],
    const float target_min_bound[3],
    const float target_max_bound[3],
    const LtSlamIcpSeedConfig *config,
    LtSlamCancelFn cancel_fn,
    const void *cancel_ctx,
    LtSlamIcpSeedResult *out);

/* ==========================================================================
 * 4. Arena-Indexed Dynamic 3D ikd-Tree
 * ========================================================================== */

typedef struct LtSlamIkdTreeHandle LtSlamIkdTreeHandle;

typedef struct LtSlamIkdBox {
  float vertex_min[3];
  float vertex_max[3];
} LtSlamIkdBox;

typedef struct LtSlamIkdTreeConfig {
  float delete_criterion_param;
  float balance_criterion_param;
  float downsample_size;
} LtSlamIkdTreeConfig;

typedef struct LtSlamIkdTreeStats {
  size_t tree_size;
  size_t valid_num;
  size_t removed_points;
  size_t arena_len;
  uint64_t rebuild_count;
} LtSlamIkdTreeStats;

LtSlamIkdTreeHandle *lt_slam_ikdtree_create(const LtSlamIkdTreeConfig *config);
void lt_slam_ikdtree_destroy(LtSlamIkdTreeHandle *handle);
int32_t lt_slam_ikdtree_reset(LtSlamIkdTreeHandle *handle);
int32_t lt_slam_ikdtree_configure(
    LtSlamIkdTreeHandle *handle,
    const LtSlamIkdTreeConfig *config);
int32_t lt_slam_ikdtree_set_balance_param(
    LtSlamIkdTreeHandle *handle,
    float balance_param);
int32_t lt_slam_ikdtree_set_downsample_param(
    LtSlamIkdTreeHandle *handle,
    float downsample_size);
int32_t lt_slam_ikdtree_build(
    LtSlamIkdTreeHandle *handle,
    const LtSlamPoint *points,
    size_t point_count);
int32_t lt_slam_ikdtree_add_points(
    LtSlamIkdTreeHandle *handle,
    const LtSlamPoint *points,
    size_t point_count,
    uint8_t downsample_on,
    size_t *added_out);
int32_t lt_slam_ikdtree_delete_points(
    LtSlamIkdTreeHandle *handle,
    const LtSlamPoint *points,
    size_t point_count,
    size_t *deleted_out);
int32_t lt_slam_ikdtree_delete_point_boxes(
    LtSlamIkdTreeHandle *handle,
    const LtSlamIkdBox *boxes,
    size_t box_count,
    size_t *deleted_out);
int32_t lt_slam_ikdtree_add_point_boxes(
    LtSlamIkdTreeHandle *handle,
    const LtSlamIkdBox *boxes,
    size_t box_count);
int32_t lt_slam_ikdtree_nearest_search(
    const LtSlamIkdTreeHandle *handle,
    float qx,
    float qy,
    float qz,
    size_t k,
    double max_dist,
    LtSlamPoint *points_out,
    float *dist_sq_out,
    size_t *found_out);
int32_t lt_slam_ikdtree_box_search(
    const LtSlamIkdTreeHandle *handle,
    const LtSlamIkdBox *bbox,
    LtSlamPoint *points_out,
    size_t out_cap,
    size_t *out_count);
int32_t lt_slam_ikdtree_radius_search(
    const LtSlamIkdTreeHandle *handle,
    float qx,
    float qy,
    float qz,
    float radius,
    LtSlamPoint *points_out,
    size_t out_cap,
    size_t *out_count);
int32_t lt_slam_ikdtree_snapshot(
    const LtSlamIkdTreeHandle *handle,
    LtSlamPoint *points_out,
    size_t out_cap,
    size_t *out_count);
size_t lt_slam_ikdtree_size(const LtSlamIkdTreeHandle *handle);
size_t lt_slam_ikdtree_validnum(const LtSlamIkdTreeHandle *handle);
size_t lt_slam_ikdtree_removed_points(const LtSlamIkdTreeHandle *handle);
uint8_t lt_slam_ikdtree_empty(const LtSlamIkdTreeHandle *handle);
int32_t lt_slam_ikdtree_stats(
    const LtSlamIkdTreeHandle *handle,
    LtSlamIkdTreeStats *out);

/* ==========================================================================
 * 5. ESEKF 21-State Kinematics Propagation & IEKF / Joseph Update
 * ========================================================================== */

typedef struct LtSlamEskfState {
  double q_wxyz[4];
  double p[3];
  double v[3];
  double bw[3];
  double ba[3];
  double g[3];
  double z;
  double vz;
  double az;
  double time;
  double cov[441]; /* Row-major 21x21 error-state covariance */
  uint8_t in_elevator;
  uint8_t _pad[7];
} LtSlamEskfState;

typedef struct LtSlamEskfNoise {
  double gyro_noise_var;
  double acc_noise_var;
  double gyro_bias_rw_var;
  double acc_bias_rw_var;
  double gravity_noise_var;
  double elevator_acc_noise_var;
} LtSlamEskfNoise;

int32_t lt_slam_esekf_so3_exp(
    const double ang_vel[3],
    double dt,
    double r_out_rm[9]);

int32_t lt_slam_esekf_so3_log(
    const double r_rm[9],
    double phi_out[3]);

int32_t lt_slam_esekf_error_state(
    const LtSlamEskfState *s1,
    const LtSlamEskfState *s2,
    double err_out[21]);

int32_t lt_slam_esekf_predict(
    const LtSlamEskfState *prev,
    const double acc_b[3],
    const double gyr_b[3],
    double dt,
    double stamp,
    const LtSlamEskfNoise *noise,
    LtSlamEskfState *next_out);

int32_t lt_slam_esekf_pose6_iter_step(
    const LtSlamEskfState *prior,
    LtSlamEskfState *s_next_inout,
    const double hth_rm[36],
    const double htr[6],
    double lidar_prior_scale,
    double update_x_out[21],
    double k_x_rm_out[126],
    double p_iter_rm_out[441]);

int32_t lt_slam_esekf_pose6_finalize_cov(
    const double final_update_x[21],
    const double final_iter_p_rm[441],
    const double final_k_x_rm[126],
    double cov_out_rm[441]);

int32_t lt_slam_esekf_full21_iter_step(
    const LtSlamEskfState *prior,
    LtSlamEskfState *s_next_inout,
    const double *h_rm,
    const double *z,
    const double *inv_var,
    size_t meas_count,
    double lidar_prior_scale,
    double update_x_out[21],
    double p_post_rm_out[441]);

int32_t lt_slam_esekf_joseph_update(
    LtSlamEskfState *state_inout,
    size_t meas_dim,
    const double *h_rm,
    const double *r_vec,
    const double *r_cov_rm);

/* ==========================================================================
 * 6. IkdMap 3-Level Adaptive Probability-Plane Octree
 * ========================================================================== */

typedef struct LtSlamIkdMapHandle LtSlamIkdMapHandle;
typedef struct LtSlamPlaneBatchHandle LtSlamPlaneBatchHandle;

typedef struct LtSlamIkdMapConfig {
  int32_t knn;
  int32_t _pad0;
  double default_map_resolution;
  double voxel_half_extent_ratio;
  double local_map_cube_len;
  double local_map_detect_range;
  double local_map_move_threshold;
  double local_map_move_scale;
  size_t max_map_points;
} LtSlamIkdMapConfig;

typedef struct LtSlamIkdMapAddResult {
  size_t submitted_count;
  size_t need_downsample_count;
  size_t no_need_downsample_count;
  size_t pruned_count;
  uint8_t was_initial_build;
  uint8_t _pad[7];
} LtSlamIkdMapAddResult;

typedef struct LtSlamHybridMapPoint {
  double position[3];
  double covariance[9]; /* Row-major 3x3 */
} LtSlamHybridMapPoint;

typedef struct LtSlamHybridPointBucketSpan {
  double minimum[3];
  double maximum[3];
  size_t point_offset;
  size_t point_count;
} LtSlamHybridPointBucketSpan;

typedef struct LtSlamPlaneBatchCounts {
  size_t query_count;
  size_t plane_count;
  size_t candidate_index_count;
  size_t point_bucket_count;
  size_t point_bucket_point_count;
  size_t point_bucket_index_count;
} LtSlamPlaneBatchCounts;

LtSlamIkdMapHandle *lt_slam_ikdmap_create(const LtSlamIkdMapConfig *config);
void lt_slam_ikdmap_destroy(LtSlamIkdMapHandle *handle);
int32_t lt_slam_ikdmap_init(LtSlamIkdMapHandle *handle, double map_resolution);
int32_t lt_slam_ikdmap_enable_voxel_map(
    LtSlamIkdMapHandle *handle,
    double root_voxel_size_m,
    int32_t max_layer,
    size_t max_points_per_cell,
    double plane_fit_rmse_threshold,
    uint8_t hybrid_enabled);
int32_t lt_slam_ikdmap_reset(LtSlamIkdMapHandle *handle);
int32_t lt_slam_ikdmap_add(
    LtSlamIkdMapHandle *handle,
    const LtSlamPoint *points,
    const double *covs_rm,
    size_t point_count,
    LtSlamIkdMapAddResult *result_out);
int32_t lt_slam_ikdmap_last_add_sync(
    const LtSlamIkdMapHandle *handle,
    LtSlamPoint *need_ds_out,
    size_t need_ds_cap,
    LtSlamPoint *no_ds_out,
    size_t no_ds_cap,
    LtSlamPoint *pruned_out,
    size_t pruned_cap);
int32_t lt_slam_ikdmap_remove_far(
    LtSlamIkdMapHandle *handle,
    const double current_pos[3],
    LtSlamIkdBox removed_boxes_out[3],
    size_t *removed_box_count_out);
int32_t lt_slam_ikdmap_point_covariance(
    const LtSlamIkdMapHandle *handle,
    float x,
    float y,
    float z,
    double cov_rm_out[9],
    uint8_t *found_out);
size_t lt_slam_ikdmap_covariance_count(const LtSlamIkdMapHandle *handle);
size_t lt_slam_ikdmap_plane_cache_root_count(const LtSlamIkdMapHandle *handle);
size_t lt_slam_ikdmap_point_bucket_count(const LtSlamIkdMapHandle *handle);
size_t lt_slam_ikdmap_validnum(const LtSlamIkdMapHandle *handle);
int32_t lt_slam_ikdmap_snapshot(
    const LtSlamIkdMapHandle *handle,
    LtSlamPoint *points_out,
    size_t out_cap,
    size_t *out_count);
int32_t lt_slam_ikdmap_fit_plane(
    const LtSlamIkdMapHandle *handle,
    const LtSlamPoint *neighbors,
    size_t neighbor_count,
    double max_rmse,
    LtSlamProbabilityPlane *plane_out,
    uint8_t *valid_out);
int32_t lt_slam_ikdmap_plane_candidates(
    LtSlamIkdMapHandle *handle,
    const LtSlamPoint *query,
    const LtSlamPoint *nearest_points,
    size_t nearest_count,
    double max_rmse,
    LtSlamProbabilityPlane *planes_out,
    size_t out_cap,
    size_t *out_count);
LtSlamPlaneBatchHandle *lt_slam_ikdmap_plane_candidates_batch(
    LtSlamIkdMapHandle *handle,
    const LtSlamPoint *queries,
    size_t query_count,
    const LtSlamPoint *nearest_flat,
    size_t nearest_flat_count,
    const size_t *nearest_offsets,
    const uint8_t *eligible,
    double max_rmse,
    uint8_t include_point_candidates);
int32_t lt_slam_plane_batch_counts(
    const LtSlamPlaneBatchHandle *batch,
    LtSlamPlaneBatchCounts *counts_out);
int32_t lt_slam_plane_batch_read(
    const LtSlamPlaneBatchHandle *batch,
    LtSlamProbabilityPlane *planes_out,
    size_t *cand_offsets_out,
    size_t *cand_indices_out,
    LtSlamHybridPointBucketSpan *buckets_out,
    LtSlamHybridMapPoint *bucket_pts_out,
    size_t *bucket_idx_offsets_out,
    size_t *bucket_indices_out,
    size_t *cand_roots_out);
void lt_slam_plane_batch_destroy(LtSlamPlaneBatchHandle *batch);

/* ==========================================================================
 * 7. Localizability, Hybrid Correspondence & Batch Scan-to-Map Matching
 * ========================================================================== */

#define LT_SLAM_LOCALIZABILITY_OBSERVABLE   0u
#define LT_SLAM_LOCALIZABILITY_PARTIAL      1u
#define LT_SLAM_LOCALIZABILITY_UNOBSERVABLE 2u

typedef struct LtSlamMatchCacheHandle LtSlamMatchCacheHandle;

typedef struct LtSlamLocalizabilityResult {
  double condition_number;
  double min_eigenvalue;
  double max_eigenvalue;
  double rotation_scale_m;
  double eigenvalues[6];
  double principal_directions[36]; /* 6 modes x 6 axes, row-major */
  double support_ratios[6];
  int32_t degenerate_dof_count;
  uint8_t available;
  uint8_t detected;
  uint8_t categories[6]; /* 0=OBSERVABLE, 1=PARTIAL, 2=UNOBSERVABLE */
  uint8_t _pad[4];
} LtSlamLocalizabilityResult;

typedef struct LtSlamHybridPointMatch {
  LtSlamHybridMapPoint target;
  size_t candidate_points;
  size_t visited_buckets;
  size_t evaluated_points;
  uint8_t found;
  uint8_t _pad[7];
} LtSlamHybridPointMatch;

typedef struct LtSlamMatchParams {
  double neighbor_max_dist2;
  double plane_fit_rmse_threshold;
  double lidar_prior_scale;
  double hybrid_point_weight;
  double hybrid_point_initial_threshold_m;
  double matching_deviation_q_wxyz[4];
  double matching_deviation_t[3];
  int32_t knn;
  int32_t iteration_index;
  uint8_t hybrid_enabled;
  uint8_t correspondence_pruning_enabled;
  uint8_t kd_research_en;
  uint8_t _pad[5];
} LtSlamMatchParams;

typedef struct LtSlamMatchEvalResult {
  double hth_rm[36];
  double htr[6];
  size_t effective_count;
  size_t plane_match_count;
  size_t point_match_count;
  uint8_t linearization_all_coincident;
  uint8_t _pad[7];
} LtSlamMatchEvalResult;

int32_t lt_slam_analyze_localizability(
    const double *pose_jacobian_rm,
    const double *inverse_variances,
    size_t row_count,
    const double world_from_imu_rm[9],
    LtSlamLocalizabilityResult *out);

double lt_slam_hybrid_point_gate_squared(
    const double point_lidar[3],
    const double corr_q_wxyz[4],
    const double corr_t[3],
    double initial_threshold);

double lt_slam_hybrid_discretization_variance(
    size_t candidate_roots,
    size_t candidate_points);

int32_t lt_slam_linearize_hybrid_point(
    const double query[3],
    const LtSlamHybridMapPoint *target,
    const double sensor_cov_rm[9],
    double discretization_variance,
    double weight,
    double dir_out[3],
    double *residual_out,
    double *variance_out);

int32_t lt_slam_find_hybrid_point_match(
    const double query[3],
    const LtSlamHybridPointBucketSpan *buckets,
    size_t bucket_count,
    const LtSlamHybridMapPoint *bucket_points,
    size_t bucket_point_count,
    const size_t *candidates,
    size_t candidate_count,
    double max_distance_squared,
    uint8_t prune,
    LtSlamHybridPointMatch *out);

LtSlamMatchCacheHandle *lt_slam_match_cache_create(void);
void lt_slam_match_cache_destroy(LtSlamMatchCacheHandle *handle);
int32_t lt_slam_match_cache_prepare(
    LtSlamMatchCacheHandle *cache,
    const LtSlamPoint *lidar_points,
    size_t point_count,
    const LtSlamExtrinsic *extrinsic);

int32_t lt_slam_match_cache_set_sensor_noise(
    LtSlamMatchCacheHandle *cache,
    double range_sigma_m,
    double angle_sigma_deg);

int32_t lt_slam_ikdmap_evaluate_matches_and_accumulate_pose6(
    LtSlamIkdMapHandle *map,
    LtSlamMatchCacheHandle *cache,
    const LtSlamEskfState *state,
    const LtSlamMatchParams *params,
    LtSlamMatchEvalResult *result_out);

int32_t lt_slam_esekf_full21_iter_step_from_cache(
    LtSlamMatchCacheHandle *cache,
    const LtSlamEskfState *prior,
    LtSlamEskfState *s_next_inout,
    double lidar_prior_scale,
    double update_x_out[21],
    double p_post_rm_out[441]);

int32_t lt_slam_match_cache_analyze_localizability(
    const LtSlamMatchCacheHandle *cache,
    const double world_from_imu_rm[9],
    LtSlamLocalizabilityResult *out);

int32_t lt_slam_match_cache_read_packed(
    const LtSlamMatchCacheHandle *cache,
    double *h_pose_rm_out,
    double *residuals_out,
    double *inv_var_out,
    size_t row_cap,
    size_t *row_count_out);

int32_t lt_slam_map_point_covariances(
    const LtSlamPoint *lidar_points,
    size_t point_count,
    const LtSlamExtrinsic *extrinsic,
    const LtSlamEskfState *state,
    double lidar_prior_scale,
    double *covs_rm_out);

int32_t lt_slam_map_point_covariances_aniso(
    const LtSlamPoint *lidar_points,
    size_t point_count,
    const LtSlamExtrinsic *extrinsic,
    const LtSlamEskfState *state,
    double lidar_prior_scale,
    double range_sigma_m,
    double angle_sigma_deg,
    double *covs_rm_out);

/* ==========================================================================
 * 7. Spatial Chunk Store & Relocalization Pose/Candidate Kernels (ABI v5)
 * ========================================================================== */

typedef struct LtSlamChunkStoreHandle LtSlamChunkStoreHandle;

typedef struct LtSlamChunkPoint {
  float x;
  float y;
  float z;
  float intensity;
} LtSlamChunkPoint;

typedef struct LtSlamMapMetadata {
  double min_x;
  double min_y;
  double min_z;
  double max_x;
  double max_y;
  double max_z;
  uint64_t point_count;
  uint8_t bounds_valid;
  uint8_t _pad[7];
} LtSlamMapMetadata;

LtSlamChunkStoreHandle *lt_slam_chunk_store_create(size_t max_cached_tiles);
void lt_slam_chunk_store_destroy(LtSlamChunkStoreHandle *handle);

int32_t lt_slam_compute_cloud_bounds(
    const LtSlamChunkPoint *points,
    size_t count,
    LtSlamMapMetadata *meta_out);

int32_t lt_slam_chunk_store_open_manifest(
    LtSlamChunkStoreHandle *handle,
    const char *pcd_path_utf8,
    float chunk_size_m,
    size_t min_points_for_chunking,
    LtSlamMapMetadata *meta_out);

int32_t lt_slam_chunk_store_build_from_points(
    LtSlamChunkStoreHandle *handle,
    const char *pcd_path_utf8,
    const LtSlamChunkPoint *points,
    size_t count,
    float chunk_size_m,
    size_t min_points_for_chunking,
    LtSlamMapMetadata *meta_out,
    uint8_t *chunked_out);

size_t lt_slam_chunk_store_estimate_radius(
    const LtSlamChunkStoreHandle *handle,
    double center_x,
    double center_y,
    double radius_m);

int32_t lt_slam_chunk_store_load_radius(
    const LtSlamChunkStoreHandle *handle,
    double center_x,
    double center_y,
    double radius_m,
    LtSlamChunkPoint *points_out,
    size_t capacity,
    size_t *count_out);

int32_t lt_slam_chunk_store_nearest_tile_center(
    const LtSlamChunkStoreHandle *handle,
    double x,
    double y,
    double *out_x,
    double *out_y);

int32_t lt_slam_chunk_store_stats(
    const LtSlamChunkStoreHandle *handle,
    uint8_t *is_open_out,
    float *chunk_size_out,
    size_t *total_tiles_out,
    size_t *cached_tiles_out,
    LtSlamMapMetadata *meta_out);

typedef struct LtSlamPose3d {
  double x;
  double y;
  double z;
  double qx;
  double qy;
  double qz;
  double qw;
} LtSlamPose3d;

#define LT_SLAM_CANDIDATE_FAILED       0u
#define LT_SLAM_CANDIDATE_OK           1u
#define LT_SLAM_CANDIDATE_GEN_MISMATCH 2u
#define LT_SLAM_CANDIDATE_CANCELLED    3u

#define LT_SLAM_SAVED_SELECT_NONE         0u
#define LT_SLAM_SAVED_SELECT_OK           1u
#define LT_SLAM_SAVED_SELECT_AMBIGUOUS    2u
#define LT_SLAM_SAVED_SELECT_GEN_MISMATCH 3u
#define LT_SLAM_SAVED_SELECT_CANCELLED    4u

typedef struct LtSlamSavedCandidateEval {
  float map_body_col_major[16];
  double quality;
  uint8_t status;
  uint8_t _pad[7];
} LtSlamSavedCandidateEval;

typedef struct LtSlamSavedSelectResult {
  LtSlamPose3d map_body;
  LtSlamPose3d map_odom;
  int32_t selected_index;
  uint8_t status;
  uint8_t _pad[3];
} LtSlamSavedSelectResult;

int32_t lt_slam_reloc_pose_to_matrix(
    const LtSlamPose3d *pose,
    float mat_col_major_out[16]);

int32_t lt_slam_reloc_matrix_to_pose(
    const float mat_col_major[16],
    LtSlamPose3d *pose_out);

int32_t lt_slam_reloc_body_to_gravity(
    const LtSlamPose3d *odom_body,
    double rot_row_major_out[9]);

int32_t lt_slam_reloc_with_measured_tilt(
    const float map_body_col_major[16],
    const LtSlamPose3d *odom_body,
    float out_col_major[16]);

int32_t lt_slam_reloc_compose_map_odom(
    const float map_body_col_major[16],
    const LtSlamPose3d *odom_body,
    LtSlamPose3d *map_body_out,
    LtSlamPose3d *map_odom_out);

int32_t lt_slam_reloc_load_saved_poses(
    const char *map_pcd_path_utf8,
    LtSlamPose3d *poses_out,
    size_t capacity,
    size_t *count_out);

int32_t lt_slam_reloc_select_saved_pose(
    const LtSlamSavedCandidateEval *candidates,
    size_t count,
    const LtSlamPose3d *odom_body,
    LtSlamSavedSelectResult *out);

/* ==========================================================================
 * 8. Elevator Door Detector, Transport Transitions & Self-Exit FSM (ABI v6)
 * ========================================================================== */

#define LT_SLAM_ELEV_PHASE_IDLE           0
#define LT_SLAM_ELEV_PHASE_ACCELERATING   1
#define LT_SLAM_ELEV_PHASE_CONSTANT_SPEED 2
#define LT_SLAM_ELEV_PHASE_DECELERATING   3
#define LT_SLAM_ELEV_PHASE_STOP_CHECK     4

typedef struct LtSlamDoorDetectorHandle LtSlamDoorDetectorHandle;
typedef struct LtSlamSelfExitHandle LtSlamSelfExitHandle;

typedef struct LtSlamDoorConfig {
  double filter_percent;
  double dist_threshold;
  double cooldown_time;
  double time_threshold;
  double entry_motion_m;
  uint8_t elevator_enable;
  uint8_t door_detector_enable;
  uint8_t _pad[6];
} LtSlamDoorConfig;

typedef struct LtSlamDoorOutput {
  double filtered_max_distance;
  uint8_t trigger_enter;
  uint8_t _pad[7];
} LtSlamDoorOutput;

typedef struct LtSlamSelfExitConfig {
  double waiting_zupt_vz_abs_thresh;
  double waiting_zupt_az_abs_thresh;
  double waiting_zupt_period_s;
  uint8_t elevator_enable;
  uint8_t zupt_enable;
  uint8_t waiting_zupt_enable;
  uint8_t self_exit_detector;
  uint8_t _pad[4];
} LtSlamSelfExitConfig;

typedef struct LtSlamSelfExitFrame {
  double timestamp;
  double acc_z;
  double vel_z;
  double state_az;
  uint8_t in_elevator;
  uint8_t _pad[7];
} LtSlamSelfExitFrame;

typedef struct LtSlamSelfExitOutput {
  double debug_acc_z;
  double debug_vel_z;
  double debug_std_dev;
  int32_t state;
  int32_t stop_check_lidar_zupt_count;
  uint8_t apply_waiting_zupt;
  uint8_t stop_confirmed;
  uint8_t stop_check_confirmed;
  uint8_t _pad[5];
} LtSlamSelfExitOutput;

LtSlamDoorDetectorHandle *lt_slam_door_detector_create(void);
void lt_slam_door_detector_destroy(LtSlamDoorDetectorHandle *handle);

int32_t lt_slam_door_detector_process(
    LtSlamDoorDetectorHandle *handle,
    const float *points_xyz,
    size_t point_count,
    double timestamp,
    const double state_p[3],
    uint8_t in_elevator,
    uint8_t elevator_trigger,
    uint8_t lidar_process_active,
    const LtSlamDoorConfig *config,
    LtSlamDoorOutput *out);

double lt_slam_door_detector_last_distance(const LtSlamDoorDetectorHandle *handle);

int32_t lt_slam_elevator_mode_enter(
    LtSlamDoorDetectorHandle *handle,
    LtSlamEskfState *state_inout);

int32_t lt_slam_elevator_mode_exit(LtSlamEskfState *state_inout);

int32_t lt_slam_elevator_zupt_z(
    LtSlamEskfState *state_inout,
    double world_from_odom_col_major[16]);

LtSlamSelfExitHandle *lt_slam_self_exit_create(size_t window_size);
void lt_slam_self_exit_destroy(LtSlamSelfExitHandle *handle);

int32_t lt_slam_self_exit_process(
    LtSlamSelfExitHandle *handle,
    const LtSlamSelfExitFrame *frame,
    const LtSlamSelfExitConfig *config,
    LtSlamSelfExitOutput *out);

int32_t lt_slam_self_exit_invalidate_imu(
    LtSlamSelfExitHandle *handle,
    LtSlamSelfExitOutput *out);

int32_t lt_slam_self_exit_reset(
    LtSlamSelfExitHandle *handle,
    LtSlamSelfExitOutput *out);

int32_t lt_slam_self_exit_set_zupt_count(
    LtSlamSelfExitHandle *handle,
    int32_t count);

#ifdef __cplusplus
}
#endif

#endif /* LINGTU_SLAM_CORE_H_ */
