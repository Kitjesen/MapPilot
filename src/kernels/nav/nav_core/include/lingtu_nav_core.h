#ifndef LINGTU_NAV_CORE_H_
#define LINGTU_NAV_CORE_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LT_NAV_CORE_ABI_VERSION 7u

uint32_t lt_nav_core_abi_version(void);
size_t lt_scan_grid_config_size(void);
size_t lt_scan_body_config_size(void);
size_t lt_scan_no_go_box_size(void);
size_t lt_scan_prediction_size(void);
size_t lt_scan_clearance_departure_size(void);
size_t lt_scan_bspline_view_size(void);
size_t lt_motion_layer_config_size(void);
size_t lt_motion_layer_stats_size(void);
size_t lt_motion_cell_query_size(void);
size_t lt_dynamic_cluster_size(void);
size_t lt_predicted_volume_size(void);
size_t lt_scan_opt_rebound_input_size(void);
size_t lt_scan_opt_refine_input_size(void);
size_t lt_scan_opt_constrained_input_size(void);
size_t lt_scan_lbfgs_params_size(void);
size_t lt_scan_opt_solve_output_size(void);
size_t lt_scan_opt_solve_refine_input_size(void);
size_t lt_scan_opt_solve_constrained_input_size(void);
size_t lt_scan_opt_solve_rebound_input_size(void);
size_t lt_nav_body_part_size(void);
size_t lt_nav_prepared_part_size(void);
size_t lt_nav_terrain_surface_size(void);
size_t lt_nav_smoother_config_size(void);
size_t lt_nav_smoother_state_size(void);
size_t lt_nav_smoother_output_size(void);
size_t lt_nav_follower_params_size(void);
size_t lt_nav_follower_state_size(void);
size_t lt_nav_follower_output_size(void);
size_t lt_nav_follower_diagnostics_size(void);
size_t lt_nav_cmd_safety_config_size(void);
size_t lt_nav_cmd_safety_decision_size(void);
size_t lt_nav_final_safety_params_size(void);
size_t lt_scan_bounded_seed_input_size(void);
size_t lt_scan_bounded_seed_output_size(void);
size_t lt_scan_ref_seed_input_size(void);
size_t lt_scan_retime_input_size(void);
size_t lt_scan_retime_output_size(void);
size_t lt_scan_controller_params_size(void);
size_t lt_scan_controller_state_size(void);
size_t lt_scan_controller_output_size(void);
size_t lt_scan_rebound_poly_seed_input_size(void);
size_t lt_scan_rebound_cont_seed_input_size(void);
size_t lt_scan_decelerate_input_size(void);
size_t lt_scan_decelerate_output_size(void);
size_t lt_nav_recovery_config_size(void);
size_t lt_nav_recovery_step_size(void);
size_t lt_nav_blockage_gate_input_size(void);
size_t lt_nav_blockage_gate_output_size(void);
size_t lt_nav_fsm_config_size(void);
size_t lt_nav_fsm_blocked_region_size(void);
size_t lt_nav_final_eval_input_size(void);

/* ==========================================================================
 * 3D Rolling Local Obstacle Map
 * ========================================================================== */

typedef struct LtLocalMapHandle LtLocalMapHandle;

typedef struct LtLocalMapConfig {
  double resolution_m;
  int32_t size_x;
  int32_t size_y;
  int32_t size_z;
  double max_ray_range_m;
  double min_range_m;
  double inflation_radius_m;
  /* Signed vertical inflation bounds relative to an occupied voxel z_occ. */
  double inflate_z_min_m;
  double inflate_z_max_m;
  /* Hysteresis threshold before rolling the window center (0 rolls every cell). */
  double roll_slide_m;
} LtLocalMapConfig;

typedef struct LtHitBounds {
  float min_x;
  float min_y;
  float min_z;
  float max_x;
  float max_y;
  float max_z;
} LtHitBounds;

typedef struct LtClearBox {
  float min_x;
  float min_y;
  float min_z;
  float max_x;
  float max_y;
  float max_z;
} LtClearBox;

typedef struct LtLocalMapSnapshot {
  int32_t size_x;
  int32_t size_y;
  int32_t size_z;
  double resolution_m;
  double min_x;
  double min_y;
  double min_z;
  double max_x;
  double max_y;
  double max_z;
  uint64_t generation;
  size_t occupied_cells;
  size_t inflated_cells;
  size_t known_free_cells;
  size_t bitmap_bytes;
  size_t hit_bounds_count;
} LtLocalMapSnapshot;

LtLocalMapHandle *lt_local_map_create(const LtLocalMapConfig *config);
void lt_local_map_destroy(LtLocalMapHandle *handle);
void lt_local_map_clear(LtLocalMapHandle *handle);

int32_t lt_local_map_clear_boxes(
    LtLocalMapHandle *handle,
    const LtClearBox *boxes,
    size_t box_count);

int64_t lt_local_map_copy_hit_bounds(
    const LtLocalMapHandle *handle,
    LtHitBounds *out,
    size_t cap);

int32_t lt_local_map_update_and_pack(
    LtLocalMapHandle *handle,
    const double sensor_origin[3],
    const float *points_xyzh,
    size_t point_count,
    uint8_t *inflated_out,
    size_t inflated_cap,
    uint8_t *measured_out,
    size_t measured_cap,
    uint8_t *known_free_out,
    size_t known_free_cap,
    LtLocalMapSnapshot *snapshot_out);

typedef struct LtNavTerrainHandle LtNavTerrainHandle;

LtNavTerrainHandle *lt_local_map_build_terrain(const LtLocalMapHandle *handle);

int64_t lt_local_map_overlay_negative_obstacles(
    LtLocalMapHandle *handle,
    double ground_z,
    const double robot_xy[2],
    uint8_t *inflated_inout,
    size_t inflated_cap,
    uint8_t *measured_inout,
    size_t measured_cap,
    const uint8_t *known_free_in,
    size_t known_free_len);

/* ==========================================================================
 * SCAN 3D Grid & Twin-Cylinder Clearance / Swept-Collision Queries
 * ========================================================================== */

typedef struct LtScanGridHandle LtScanGridHandle;
typedef struct LtNavBodyPart LtNavBodyPart;

typedef struct LtScanBodyConfig {
  const LtNavBodyPart *parts;
  size_t part_count;
  double margin_m;
  double horizontal_margin_m;
  const LtNavTerrainHandle *terrain_handle;
} LtScanBodyConfig;

typedef struct LtScanNoGoBox {
  double min[3];
  double max[3];
} LtScanNoGoBox;

typedef struct LtScanPrediction {
  double start_x;
  double start_y;
  double end_x;
  double end_y;
  double radius;
  double min_z;
  double max_z;
} LtScanPrediction;

typedef struct LtScanClearanceSample {
  double distance_m;
  double normal_x;
  double normal_y;
} LtScanClearanceSample;

typedef struct LtScanClearanceDeparture {
  double origin[3];
  double current_yaw;
  double min_clearance_m;
  double max_distance_m;
  double preview_yaw;
  uint8_t has_preview_yaw;
  uint8_t can_start;
  uint8_t started;
  uint8_t active;
} LtScanClearanceDeparture;

typedef struct LtScanGridConfig {
  uint8_t valid;
  uint8_t check_obstacle;
  uint8_t collision_valid;
  uint8_t allow_boundary_departure;
  double configured_resolution;
  double cylinder_offset;
  double cylinder_radius;
  double clearance_below;
  double clearance_above;
  double heading_align_threshold_rad;
  double max_departure_yaw_rate_rad_s;
  double heading_sweep_padding;
  double robot_yaw;
  double robot_pos[3];
  double prediction_age_s;
  double prediction_horizon_s;
  int32_t size_x;
  int32_t size_y;
  int32_t size_z;
  double resolution;
  double aabb_min[3];
  double aabb_max[3];
  double grid_from_planning_translation[3];
  double grid_from_planning_yaw;
  double grid_from_planning_cos;
  double grid_from_planning_sin;
  const uint8_t *inflated_bits;
  size_t inflated_bytes;
  const uint8_t *measured_bits;
  size_t measured_bytes;
  const double *body_headings;
  size_t body_headings_count;
  const LtScanNoGoBox *no_go_boxes;
  size_t no_go_count;
  const LtScanPrediction *predictions;
  size_t prediction_count;
} LtScanGridConfig;

LtScanGridHandle *lt_scan_grid_create_with_body(
    const LtScanGridConfig *config,
    const LtScanBodyConfig *body_config);
LtScanGridHandle *lt_scan_grid_create(const LtScanGridConfig *config);
LtScanGridHandle *lt_scan_grid_clone(const LtScanGridHandle *handle);
void lt_scan_grid_destroy(LtScanGridHandle *handle);

/* Updates per-tick dynamic fields in-place without reallocating the handle,
 * cloning NavTerrain, or invalidating the measured Z-band cache.
 * Caller guarantees static map bitmaps remain valid and unchanged.
 * Returns 0 on success, -1 on invalid arguments. */
int32_t lt_scan_grid_update_dynamic_state(
    LtScanGridHandle *handle,
    const double robot_pos[3],
    double robot_yaw,
    uint8_t allow_boundary_departure,
    double prediction_age_s,
    double prediction_horizon_s,
    const LtScanPrediction *predictions,
    size_t prediction_count);

int32_t lt_scan_grid_cylinder_occupancy(
    const LtScanGridHandle *handle,
    const double center[3],
    double yaw);

int32_t lt_scan_grid_inflated_occupancy(
    const LtScanGridHandle *handle,
    const double center[3],
    double yaw);

int32_t lt_scan_grid_segment_inflated_occupancy(
    const LtScanGridHandle *handle,
    const double start[3],
    double start_yaw,
    const double end[3],
    double end_yaw);

int32_t lt_scan_grid_inflate_occupancy_segment(
    const LtScanGridHandle *handle,
    const double start[3],
    double start_yaw,
    const double end[3],
    double end_yaw);

int32_t lt_scan_grid_prediction_intersects(
    const LtScanGridHandle *handle,
    const double start[3],
    double start_yaw,
    const double end[3],
    double end_yaw);

int32_t lt_scan_grid_measured_clearance_hits(
    const LtScanGridHandle *handle,
    const double center[3],
    double yaw,
    double clearance_m,
    LtScanClearanceSample hits_out[4]);

int32_t lt_scan_grid_begin_clearance_departure(
    const LtScanGridHandle *handle,
    const double position[3],
    double yaw,
    double start_ahead_s,
    uint8_t check_predictions,
    uint8_t has_preview_yaw,
    double preview_yaw,
    LtScanClearanceDeparture *departure_out);

int32_t lt_scan_grid_clearance_departure_step(
    const LtScanGridHandle *handle,
    LtScanClearanceDeparture *departure_inout,
    const double start[3],
    double start_yaw,
    const double end[3],
    double end_yaw,
    double start_ahead_s,
    double end_ahead_s,
    uint8_t check_predictions);

int32_t lt_scan_grid_apply_clearance_departure(
    const LtScanGridHandle *handle,
    int32_t state,
    LtScanClearanceDeparture *departure_inout,
    const double start[3],
    double start_yaw,
    const double end[3],
    double end_yaw,
    double start_ahead_s,
    double end_ahead_s,
    uint8_t check_predictions);

int32_t lt_scan_grid_trajectory_occupancy(
    const LtScanGridHandle *handle,
    const double start[3],
    const double velocity[3],
    const double end[3],
    const double end_velocity[3],
    double start_ahead_s,
    double end_ahead_s,
    uint8_t check_predictions,
    double *prev_heading_inout,
    uint8_t *has_prev_heading_inout,
    LtScanClearanceDeparture *departure_inout);

int32_t lt_scan_grid_upstream_trajectory_occupancy(
    const LtScanGridHandle *handle,
    const double start[3],
    const double velocity[3],
    const double end[3],
    const double end_velocity[3],
    double start_ahead_s,
    double end_ahead_s,
    double *prev_heading_inout,
    uint8_t *has_prev_heading_inout,
    LtScanClearanceDeparture *departure_inout);

int32_t lt_scan_grid_trajectory_prediction_intersects(
    const LtScanGridHandle *handle,
    const double start[3],
    const double velocity[3],
    const double end[3],
    const double end_velocity[3],
    double start_ahead_s,
    double end_ahead_s,
    double *prev_heading_inout,
    uint8_t *has_prev_heading_inout);

int32_t lt_scan_grid_boundary_departure_free(
    const LtScanGridHandle *handle,
    const double start_pos[3],
    double start_yaw,
    const double end[3]);

int32_t lt_scan_grid_braking_occupancy(
    const LtScanGridHandle *handle,
    const double body_pos[3],
    double body_yaw,
    double vx,
    double vy,
    double wz,
    double reaction_s,
    double linear_decel,
    double yaw_decel);

double lt_scan_grid_braking_scale(
    const LtScanGridHandle *handle,
    const double body_pos[3],
    double body_yaw,
    double vx,
    double vy,
    double wz,
    double reaction_s,
    double linear_decel,
    double yaw_decel);

/* ==========================================================================
 * SCAN 3D Dynamic A* Search
 * ========================================================================== */

typedef struct LtScanAStarHandle LtScanAStarHandle;

typedef int32_t (*LtScanOccupancyCallback)(
    const void *ctx, double x, double y, double z, double yaw);
typedef double (*LtScanTimeCallback)(const void *ctx);

LtScanAStarHandle *lt_scan_astar_create(void);
void lt_scan_astar_destroy(LtScanAStarHandle *handle);
void lt_scan_astar_init_pool(
    LtScanAStarHandle *handle, int32_t pool_x, int32_t pool_y, int32_t pool_z);

/* Returns 0 = Success, 1 = InitError, 2 = SearchError. */
int32_t lt_scan_astar_search(
    LtScanAStarHandle *handle,
    double step_size,
    const double start[3],
    const double end[3],
    const LtScanGridHandle *grid_handle,
    LtScanOccupancyCallback occ_cb,
    const void *occ_ctx,
    LtScanTimeCallback time_cb,
    const void *time_ctx);

int32_t lt_scan_astar_expanded_nodes(const LtScanAStarHandle *handle);
size_t lt_scan_astar_path_length(const LtScanAStarHandle *handle);
size_t lt_scan_astar_copy_path(
    const LtScanAStarHandle *handle, double *out_xyz, size_t max_points);

/* ==========================================================================
 * SCAN Uniform B-Spline & Exact-Boundary Retiming Math
 * ========================================================================== */

typedef struct LtScanBsplineView {
  const double *controls;
  int32_t rows;
  int32_t cols;
  int32_t degree;
  int32_t last_knot;
  const double *knots;
  int32_t knots_len;
  double interval;
  double uniform_step;
  uint8_t uniform_knots;
} LtScanBsplineView;

typedef struct LtScanDynamicViolation {
  int32_t kind;
  double value;
  double limit;
  double time_s;
} LtScanDynamicViolation;

int32_t lt_scan_bspline_eval_3d(
    const LtScanBsplineView *view, double u, double out_xyz[3]);

int32_t lt_scan_bspline_eval_nd(
    const LtScanBsplineView *view, double u, double *out_vec, size_t out_cap);

int32_t lt_scan_bspline_derivative_ctrl_pts(
    const LtScanBsplineView *view, double *out_controls, size_t out_cap);

int32_t lt_scan_bspline_heading_direction(
    const LtScanBsplineView *pos_view,
    const LtScanBsplineView *vel_view,
    double time,
    double lookahead_s,
    double out_dir[3]);

int32_t lt_scan_bspline_check_feasibility(
    const LtScanBsplineView *view,
    double velocity_limit,
    double acceleration_limit,
    double feasibility_tolerance,
    double *ratio_out);

int32_t lt_scan_bspline_lengthen_time(
    double *knots_inout, size_t knots_len, double ratio);

int32_t lt_scan_bspline_parameterize_3d(
    double interval,
    const double *points_xyz,
    size_t point_count,
    const double start_end_deriv_xyz[12],
    double *controls_out,
    size_t controls_cap);

double lt_scan_bspline_length_3d(
    const LtScanBsplineView *view, double resolution);

int32_t lt_scan_bspline_set_boundary_3d(
    double *controls_inout,
    size_t cols,
    double interval,
    const double start_xyz[3],
    const double target_xyz[3],
    const double derivs_xyz[12]);

double lt_scan_bspline_dynamic_time_ratio_3d(
    const LtScanBsplineView *view,
    double max_vel,
    double max_acc,
    double max_body_vx,
    double max_body_vy,
    uint8_t has_body_yaw,
    double body_yaw);

int32_t lt_scan_bspline_check_dynamic_feasibility_3d(
    const LtScanBsplineView *view,
    double vel_limit,
    double acc_limit,
    LtScanDynamicViolation *violation_out);

#define LT_SCAN_TRAJ_HIT_INVALID -1
#define LT_SCAN_TRAJ_HIT_CLEAR 0
#define LT_SCAN_TRAJ_HIT_STATIC 1
#define LT_SCAN_TRAJ_HIT_DYNAMIC 2

typedef struct LtScanBsplineCheckResult {
  /* -1 = invalid, 0 = clear, 1 = static_blocked, 2 = dynamic_only_blocked */
  int32_t hit_kind;
  double hit_time_s;
  uint8_t hit_static_checked;
} LtScanBsplineCheckResult;

/* Batch B-spline trajectory collision check matching step-by-step
 * `lt_scan_grid_trajectory_occupancy` over `[start_time, end_time)` at step `dt`.
 * When `check_predictions != 0`:
 * - `dynamic_emergency_horizon_s >= 0.0` classifies hits within that ahead-horizon
 *   into `LT_SCAN_TRAJ_HIT_STATIC` (1) vs `LT_SCAN_TRAJ_HIT_DYNAMIC` (2) with
 *   `hit_static_checked = 1`, and checks static-only beyond that horizon.
 * - `dynamic_emergency_horizon_s < 0.0` checks static + predictions across the full
 *   span and returns immediately on first hit (`hit_kind = 1`, `hit_static_checked = 0`).
 * `departure_inout` and `result_out` may be NULL. Returns `hit_kind`. */
int32_t lt_scan_grid_check_bspline_trajectory(
    const LtScanGridHandle *handle,
    const LtScanBsplineView *pos_view,
    const LtScanBsplineView *vel_view,
    double start_time,
    double end_time,
    double dt,
    double two_thirds_time,
    uint8_t check_two_thirds_stop,
    uint8_t check_predictions,
    double dynamic_emergency_horizon_s,
    LtScanClearanceDeparture *departure_inout,
    LtScanBsplineCheckResult *result_out);

/* Batch timed-prediction intersection check matching step-by-step
 * `lt_scan_grid_trajectory_prediction_intersects` over `[start_time, end_time)` at step `dt`.
 * Returns 1 if any segment intersects a prediction, 0 otherwise. */
int32_t lt_scan_grid_bspline_prediction_intersects(
    const LtScanGridHandle *handle,
    const LtScanBsplineView *pos_view,
    const LtScanBsplineView *vel_view,
    double start_time,
    double end_time,
    double dt);

/* 3D turn/pose/escape clearance and blocked reference-route clustering (ABI v7). */
int32_t lt_scan_grid_turn_clear(
    const LtScanGridHandle *handle,
    const double pos[3],
    double yaw,
    double target_yaw);

int32_t lt_scan_grid_pose_clear(
    const LtScanGridHandle *handle,
    const double pos[3],
    double yaw);

int32_t lt_scan_grid_escape_clear(
    const LtScanGridHandle *handle,
    const double pos[3],
    double yaw,
    const double target_pos[3]);

int32_t lt_scan_grid_blocked_reference_span(
    const LtScanGridHandle *handle,
    const double robot_pos[3],
    const double *route_xyz,
    size_t point_count,
    double voxel_resolution,
    double out_center[3],
    double *out_radius_m);

/* ==========================================================================
 * LiDAR 3D Dynamic Obstacle Engine (`MotionLayer`)
 * ========================================================================== */

typedef struct LtMotionLayerHandle LtMotionLayerHandle;

typedef struct LtMotionLayerConfig {
  double voxel_size_m;
  double decay_s;
  double inflation_radius_m;
  double ray_clear_max_range_m;
  double ray_clearing_interval_s;
  size_t max_clearing_rays;
  int32_t min_hits;
  uint32_t static_min_frames;
  uint32_t free_min_frames;
  uint32_t static_free_min_frames;
  size_t dynamic_min_cells;
  uint32_t dynamic_free_min_frames;
  double dynamic_min_speed_mps;
  double dynamic_max_speed_mps;
  double dynamic_max_z_speed_mps;
  double dynamic_min_dir_cos;
  double dynamic_min_height_m;
  double dynamic_max_height_m;
  uint32_t dynamic_confirm_frames;
  double dynamic_track_ttl_s;
  double dynamic_match_distance_m;
  uint8_t ray_clearing_enabled;
} LtMotionLayerConfig;

typedef struct LtMotionLayerStats {
  size_t cells;
  size_t unknown_cells;
  size_t free_cells;
  size_t occupied_cells;
  size_t static_cells;
  size_t dynamic_cells;
  size_t cleared_cells;
  size_t obstacle_cells;
  size_t raycast_rays;
  size_t raycast_voxels;
  size_t ray_cleared_cells;
  size_t prune_passes;
  size_t predicted_points;
  size_t prediction_clusters;
  double prediction_horizon_s;
} LtMotionLayerStats;

typedef struct LtSensorOrigin {
  double x;
  double y;
  double z;
  uint8_t valid;
} LtSensorOrigin;

typedef struct LtMotionCellQuery {
  int32_t state;
  float x;
  float y;
  float z;
  float height;
  int32_t hits;
  uint32_t hit_frames;
  uint32_t free_frames;
  double last_hit_s;
  double last_free_s;
} LtMotionCellQuery;

typedef struct LtDynamicCluster {
  uint32_t id;
  size_t cells;
  double x;
  double y;
  double z;
  double vx;
  double vy;
  double vz;
  double age_s;
  double confidence;
  double radius_xy;
  double min_z;
  double max_z;
  float height;
} LtDynamicCluster;

typedef struct LtPredictedVolume {
  double start[3];
  double end[3];
  double radius;
  double min_z;
  double max_z;
} LtPredictedVolume;

LtMotionLayerHandle *lt_motion_layer_create(const LtMotionLayerConfig *config);
LtMotionLayerHandle *lt_motion_layer_clone(const LtMotionLayerHandle *handle);
void lt_motion_layer_destroy(LtMotionLayerHandle *handle);

int32_t lt_motion_layer_configure(
    LtMotionLayerHandle *handle, const LtMotionLayerConfig *config);
void lt_motion_layer_clear(LtMotionLayerHandle *handle);
void lt_motion_layer_prune(LtMotionLayerHandle *handle, double now_s);

int32_t lt_motion_layer_update(
    LtMotionLayerHandle *handle,
    const float *xyzh,
    size_t float_count,
    double stamp_s);

int32_t lt_motion_layer_update_from_scan(
    LtMotionLayerHandle *handle,
    const LtSensorOrigin *origin,
    const float *xyzh,
    size_t float_count,
    double stamp_s,
    const float *dynamic_heights,
    size_t dynamic_heights_count);

size_t lt_motion_layer_snapshot(
    LtMotionLayerHandle *handle,
    size_t max_points,
    double now_s,
    float *out_xyzh,
    size_t out_point_cap);

size_t lt_motion_layer_copy_last_points(
    const LtMotionLayerHandle *handle,
    float *out_xyzh,
    size_t out_point_cap);

size_t lt_motion_layer_snapshot_dynamic(
    LtMotionLayerHandle *handle,
    size_t max_points,
    double now_s,
    float *out_xyzh,
    size_t out_point_cap);

size_t lt_motion_layer_snapshot_predicted_dynamic(
    LtMotionLayerHandle *handle,
    size_t max_points,
    double now_s,
    float *out_xyzh,
    size_t out_point_cap);

size_t lt_motion_layer_dynamic_clusters(
    LtMotionLayerHandle *handle,
    size_t max_clusters,
    double now_s,
    LtDynamicCluster *out_clusters,
    size_t out_cluster_cap);

size_t lt_motion_layer_copy_last_clusters(
    const LtMotionLayerHandle *handle,
    LtDynamicCluster *out_clusters,
    size_t out_cluster_cap);

size_t lt_motion_layer_predicted_volumes(
    LtMotionLayerHandle *handle,
    double now_s,
    LtPredictedVolume *out_volumes,
    size_t out_volume_cap);

size_t lt_motion_layer_copy_last_volumes(
    const LtMotionLayerHandle *handle,
    LtPredictedVolume *out_volumes,
    size_t out_volume_cap);

int32_t lt_motion_layer_query(
    const LtMotionLayerHandle *handle,
    float x,
    float y,
    float z,
    double now_s,
    LtMotionCellQuery *out_query);

size_t lt_motion_layer_size(const LtMotionLayerHandle *handle);
int32_t lt_motion_layer_stats(
    const LtMotionLayerHandle *handle, LtMotionLayerStats *out_stats);

size_t lt_motion_layer_filter_predicted_cloud(
    const float *predicted_xyzh,
    size_t predicted_floats,
    size_t max_prediction_points,
    float *out_xyzh,
    size_t out_point_cap);

/* ==========================================================================
 * SCAN B-Spline Optimizer Inner Cost & Gradient Hot Kernels
 * ========================================================================== */

typedef int32_t (*LtScanClearanceCallback)(
    const void *ctx,
    double x,
    double y,
    double z,
    double yaw,
    double clearance_m,
    LtScanClearanceSample *hits_out);

typedef struct LtScanOptReboundInput {
  const double *points;
  int32_t cols;
  int32_t order;
  double bspline_interval;
  double clearance;
  double max_vel;
  double max_acc;
  double lambda1;
  double lambda2;
  double new_lambda2;
  double lambda3;
  const int32_t *pair_offsets;
  const double *base_dirs;
  size_t base_dirs_len;
  const double *rebound_yaws;
  const double *rebound_preview_yaws;
  const uint8_t *rebound_measured;
  const LtScanGridHandle *grid_handle;
  LtScanClearanceCallback clearance_cb;
  const void *clearance_ctx;
} LtScanOptReboundInput;

typedef struct LtScanOptRefineInput {
  const double *points;
  int32_t cols;
  int32_t order;
  double bspline_interval;
  double max_vel;
  double max_acc;
  double lambda1;
  double lambda3;
  double lambda4;
  const double *ref_pts;
  size_t ref_pts_count;
} LtScanOptRefineInput;

typedef struct LtScanOptConstrainedInput {
  LtScanOptRefineInput refine;
  double rho;
  uint8_t use_body_limits;
  double body_cos_yaw;
  double body_sin_yaw;
  double max_body_vx;
  double max_body_vy;
  const double *multipliers;
  size_t constraint_count;
} LtScanOptConstrainedInput;

typedef struct LtScanOptMovingObj {
  double start_x;
  double start_y;
  double vel_x;
  double vel_y;
  double radius;
  double min_z;
  double max_z;
} LtScanOptMovingObj;

int32_t lt_scan_opt_calc_smoothness_cost(
    const double *points,
    size_t cols,
    uint8_t use_jerk,
    double *cost_out,
    double *grad_inout);

int32_t lt_scan_opt_calc_feasibility_cost(
    const double *points,
    size_t cols,
    double bspline_interval,
    double max_vel,
    double max_acc,
    double *cost_out,
    double *grad_inout);

int32_t lt_scan_opt_calc_distance_cost_rebound(
    const LtScanOptReboundInput *input,
    double *cost_out,
    double *grad_inout);

int32_t lt_scan_opt_calc_fitness_cost(
    const double *points,
    size_t cols,
    int32_t order,
    const double *ref_pts,
    size_t ref_pts_count,
    double *cost_out,
    double *grad_inout);

int32_t lt_scan_opt_calc_moving_obj_cost(
    const double *points,
    size_t cols,
    int32_t order,
    double bspline_interval,
    double start_time_s,
    double clearance,
    const LtScanOptMovingObj *objs,
    size_t obj_count,
    double *cost_out,
    double *grad_inout);

int32_t lt_scan_opt_combine_rebound_after_smoothness(
    const LtScanOptReboundInput *input,
    double f_smoothness,
    const double *g_smoothness,
    double *g_distance_scratch,
    double *g_feasibility_scratch,
    double *f_combine_out,
    double *grad_vars_out,
    size_t n_vars);

int32_t lt_scan_opt_combine_cost_rebound(
    const LtScanOptReboundInput *input,
    double *g_smooth_scratch,
    double *g_distance_scratch,
    double *g_feasibility_scratch,
    double *f_combine_out,
    double *grad_vars_out,
    size_t n_vars);

int32_t lt_scan_opt_combine_cost_refine(
    const LtScanOptRefineInput *input,
    double *g_smooth_scratch,
    double *g_fitness_scratch,
    double *g_feasibility_scratch,
    double *f_combine_out,
    double *grad_vars_out,
    size_t n_vars);

int32_t lt_scan_opt_eval_constrained(
    const LtScanOptConstrainedInput *input,
    double *g_smooth_scratch,
    double *g_fitness_scratch,
    double *g_feasibility_scratch,
    double *g_additional_scratch,
    double *constraints_out,
    double *f_combine_out,
    double *grad_vars_out,
    size_t n_vars);

/* ==========================================================================
 * L-BFGS & Outer SCAN B-Spline Optimizer Solvers (ABI v5)
 * ========================================================================== */

#define LT_SCAN_LBFGS_LINESEARCH_MORETHUENTE 0
#define LT_SCAN_LBFGS_LINESEARCH_LEWIS_OVERTON 1

#define LT_SCAN_OPT_REASON_NOT_RUN 0
#define LT_SCAN_OPT_REASON_ACCEPTED 1
#define LT_SCAN_OPT_REASON_OPTIMIZER_ERROR 2
#define LT_SCAN_OPT_REASON_COLLISION_AFTER_REFINE 3
#define LT_SCAN_OPT_REASON_DYNAMIC_CONSTRAINT 4
#define LT_SCAN_OPT_REASON_COLLISION_AT_START 5
#define LT_SCAN_OPT_REASON_COLLISION_RESTART_LIMIT 6
#define LT_SCAN_OPT_REASON_REBOUND_RESTART_LIMIT 7
#define LT_SCAN_OPT_REASON_COLLISION_NO_FREE_EXIT 8
#define LT_SCAN_OPT_REASON_ASTAR_SEARCH_FAILED 9

typedef struct LtScanLbfgsWorkspaceHandle LtScanLbfgsWorkspaceHandle;
typedef struct LtScanOptWorkspaceHandle LtScanOptWorkspaceHandle;

typedef struct LtScanLbfgsParams {
  int32_t mem_size;
  double g_epsilon;
  int32_t past;
  double delta;
  int32_t max_iterations;
  int32_t max_linesearch;
  double min_step;
  double max_step;
  double f_dec_coeff;
  double s_curv_coeff;
  double xtol;
  int32_t line_search_mode;
} LtScanLbfgsParams;

typedef double (*LtScanLbfgsEvalCallback)(
    void *instance, const double *x, double *g, int32_t n);
typedef double (*LtScanLbfgsStepboundCallback)(
    void *instance, const double *xp, const double *d, int32_t n);
typedef int32_t (*LtScanLbfgsProgressCallback)(
    void *instance,
    const double *x,
    const double *g,
    double fx,
    double xnorm,
    double gnorm,
    double step,
    int32_t n,
    int32_t k,
    int32_t ls);

typedef int32_t (*LtScanAStarSearchCallback)(
    void *ctx,
    double step_size,
    const double start_xyz[3],
    const double end_xyz[3],
    double *path_xyz_out,
    size_t path_cap,
    size_t *path_len_out);

typedef struct LtScanOptSolveOutput {
  uint8_t success;
  int32_t reason_code;
  uint8_t optimizer_return_code_valid;
  int32_t optimizer_return_code;
  uint8_t collision_valid;
  double collision_position[3];
  double collision_time_s;
  int32_t collision_state;
  double final_cost;
  int32_t iterations;
} LtScanOptSolveOutput;

typedef struct LtScanOptSolveRefineInput {
  int32_t cols;
  int32_t order;
  double bspline_interval;
  double max_vel;
  double max_acc;
  double lambda1;
  double lambda3;
  double lambda4;
  double heading_preview_time_s;
  const double *ref_pts;
  size_t ref_pts_count;
  const LtScanGridHandle *grid_handle;
  uint8_t check_full_span;
} LtScanOptSolveRefineInput;

typedef struct LtScanOptSolveConstrainedInput {
  LtScanOptSolveRefineInput refine;
  uint8_t use_body_limits;
  double body_yaw;
  double max_body_vx;
  double max_body_vy;
} LtScanOptSolveConstrainedInput;

typedef struct LtScanOptSolveReboundInput {
  int32_t cols;
  int32_t order;
  double bspline_interval;
  double clearance;
  double max_vel;
  double max_acc;
  double lambda1;
  double lambda2;
  double lambda3;
  double heading_preview_time_s;
  const int32_t *pair_offsets;
  const double *base_dirs;
  size_t base_dirs_len;
  const LtScanGridHandle *grid_handle;
  LtScanAStarSearchCallback astar_cb;
  void *astar_ctx;
} LtScanOptSolveReboundInput;

typedef struct LtScanOptInitInput {
  const double *init_points;
  const double *cps_points;
  int32_t cols;
  int32_t order;
  uint8_t flag_first_init;
  const int32_t *existing_pair_offsets;
  const double *existing_base_dirs;
  size_t existing_base_dirs_len;
  const LtScanGridHandle *grid_handle;
  LtScanAStarHandle *astar_handle;
  LtScanAStarSearchCallback astar_cb;
  void *astar_ctx;
} LtScanOptInitInput;

typedef struct LtScanOptInitOutput {
  const int32_t *pair_offsets;
  const double *base_dirs;
  size_t base_dirs_len;
  const uint8_t *flag_temp;
  size_t path_count;
  const size_t *path_offsets;
  const double *path_points_xyz;
} LtScanOptInitOutput;

const char *lt_scan_lbfgs_strerror(int32_t err);
void lt_scan_lbfgs_default_params(LtScanLbfgsParams *out);
LtScanLbfgsWorkspaceHandle *lt_scan_lbfgs_workspace_create(void);
void lt_scan_lbfgs_workspace_destroy(LtScanLbfgsWorkspaceHandle *handle);

int32_t lt_scan_lbfgs_update_trial_interval(
    double *x,
    double *fx,
    double *dx,
    double *y,
    double *fy,
    double *dy,
    double *t,
    double *ft,
    double *dt,
    double tmin,
    double tmax,
    int32_t *brackt);

int32_t lt_scan_lbfgs_optimize(
    int32_t n,
    double *x,
    double *ptr_fx,
    LtScanLbfgsEvalCallback eval_cb,
    LtScanLbfgsStepboundCallback stepbound_cb,
    LtScanLbfgsProgressCallback progress_cb,
    void *instance,
    const LtScanLbfgsParams *params,
    LtScanLbfgsWorkspaceHandle *workspace);

const char *lt_scan_opt_reason_str(int32_t code);
LtScanOptWorkspaceHandle *lt_scan_opt_workspace_create(void);
void lt_scan_opt_workspace_destroy(LtScanOptWorkspaceHandle *handle);

int32_t lt_scan_opt_check_trajectory_collision_free(
    const LtScanBsplineView *view,
    const LtScanGridHandle *grid_handle,
    double heading_preview_time_s,
    uint8_t check_full_span,
    LtScanOptWorkspaceHandle *ws,
    LtScanOptSolveOutput *out);

int32_t lt_scan_opt_solve_refine(
    LtScanOptWorkspaceHandle *ws,
    const LtScanOptSolveRefineInput *input,
    double *points_inout,
    LtScanOptSolveOutput *out);

int32_t lt_scan_opt_solve_constrained(
    LtScanOptWorkspaceHandle *ws,
    const LtScanOptSolveConstrainedInput *input,
    double *points_inout,
    LtScanOptSolveOutput *out);

int32_t lt_scan_opt_init_control_points(
    LtScanOptWorkspaceHandle *ws,
    const LtScanOptInitInput *input,
    LtScanOptInitOutput *out);

int32_t lt_scan_opt_solve_rebound_with_astar(
    LtScanOptWorkspaceHandle *ws,
    const LtScanOptSolveReboundInput *input,
    LtScanAStarHandle *astar_handle,
    double *points_inout,
    LtScanOptSolveOutput *out);

int32_t lt_scan_opt_solve_rebound(
    LtScanOptWorkspaceHandle *ws,
    const LtScanOptSolveReboundInput *input,
    double *points_inout,
    LtScanOptSolveOutput *out);

/* ==========================================================================
 * 3D Robot Body Geometry & Terrain Support Kernels (ABI v4)
 * ========================================================================== */

#define LT_NAV_SHAPE_BOX 0
#define LT_NAV_SHAPE_SPHERE 1
#define LT_NAV_SHAPE_CYLINDER 2
#define LT_NAV_SHAPE_CAPSULE 3

typedef struct LtNavVec3 {
  double x;
  double y;
  double z;
} LtNavVec3;

typedef struct LtNavPose {
  LtNavVec3 position;
  double yaw;
} LtNavPose;

typedef struct LtNavAabb {
  LtNavVec3 center;
  LtNavVec3 half_size;
} LtNavAabb;

typedef struct LtNavBodyPart {
  LtNavVec3 center;
  double rotation[9];
  LtNavVec3 half_size;
  double radius_m;
  double half_length_m;
  int32_t shape;
  uint8_t support_contact;
} LtNavBodyPart;

typedef struct LtNavPreparedPart {
  LtNavVec3 center;
  LtNavVec3 axes[3];
  double half_size[3];
  double radius_m;
  LtNavAabb bounds;
  LtNavAabb primitive_bounds;
  LtNavAabb unpadded_bounds;
  double horizontal_margin_m;
  int32_t shape;
  uint8_t support_contact;
} LtNavPreparedPart;

typedef struct LtNavTerrainSurface {
  LtNavVec3 normal;
  double offset_m;
  LtNavAabb observed_bounds;
  double rms_m;
  double max_positive_residual_m;
} LtNavTerrainSurface;

typedef struct LtNavTerrainHandle LtNavTerrainHandle;

int32_t lt_nav_body_prepare_part(
    const LtNavBodyPart *part,
    const LtNavPose *pose,
    double margin,
    double horizontal_margin,
    LtNavPreparedPart *out_prepared);

int32_t lt_nav_body_part_bounds(
    const LtNavBodyPart *part,
    const LtNavPose *pose,
    double margin,
    double horizontal_margin,
    LtNavAabb *out_aabb);

int32_t lt_nav_body_primitive_bounds(
    const LtNavBodyPart *part,
    const LtNavPose *pose,
    LtNavAabb *out_aabb);

double lt_nav_body_primitive_lowest_z(
    const LtNavBodyPart *part,
    const LtNavPose *pose);

int32_t lt_nav_body_allows_ground_contact(
    const LtNavPreparedPart *prepared,
    const LtNavAabb *occupied);

int32_t lt_nav_body_bounds(
    const LtNavBodyPart *parts,
    size_t part_count,
    double margin_m,
    double horizontal_margin_m,
    const LtNavPose *pose,
    LtNavAabb *out_aabb);

int32_t lt_nav_body_intersects_part(
    const LtNavBodyPart *part,
    const LtNavPose *pose,
    const LtNavAabb *box_aabb,
    double margin,
    double horizontal_margin);

int32_t lt_nav_body_intersects_prepared(
    const LtNavPreparedPart *prepared,
    const LtNavAabb *box_aabb);

double lt_nav_body_shortest_yaw_delta(double from, double to);

double lt_nav_body_sweep_radius(
    const LtNavBodyPart *parts,
    size_t part_count,
    double margin_m,
    double horizontal_margin_m);

double lt_nav_body_sweep_bound(
    double radius,
    const LtNavPose *from,
    const LtNavPose *to);

int32_t lt_nav_body_validate_part(const LtNavBodyPart *part);

double lt_nav_body_primitive_plane_clearance(
    const LtNavBodyPart *part,
    const LtNavPose *pose,
    const LtNavTerrainSurface *surface,
    double margin);

double lt_nav_terrain_surface_height_at(
    const LtNavTerrainSurface *surface,
    double x,
    double y);

LtNavTerrainHandle *lt_nav_terrain_create_points(
    const LtNavVec3 *points,
    size_t count,
    double sample_resolution_m);

LtNavTerrainHandle *lt_nav_terrain_create_hit_bounds(
    const LtNavAabb *boxes,
    size_t count,
    double sample_resolution_m);

void lt_nav_terrain_destroy(LtNavTerrainHandle *handle);

double lt_nav_terrain_resolution(const LtNavTerrainHandle *handle);

int32_t lt_nav_terrain_hit_bounds_clear(
    const LtNavTerrainHandle *handle,
    const LtNavPreparedPart *part,
    const LtNavAabb *occupied);

int32_t lt_nav_terrain_fit_surface(
    const LtNavTerrainHandle *handle,
    const LtNavVec3 *expected,
    double height_tolerance_m,
    double radius_m,
    uint8_t classification,
    LtNavTerrainSurface *out_surface);

int32_t lt_nav_terrain_explains(
    const LtNavTerrainHandle *handle,
    const LtNavAabb *occupied,
    const LtNavTerrainSurface *surface,
    double *max_positive_residual_out);

/* ==========================================================================
 * Velocity Smoother, Path Follower & Command Safety Kernels (ABI v4)
 * ========================================================================== */

#define LT_NAV_FEEDBACK_OPEN_LOOP 0
#define LT_NAV_FEEDBACK_CLOSED_LOOP 1

typedef struct LtNavTwist {
  double vx;
  double vy;
  double wz;
} LtNavTwist;

typedef struct LtNavAxisLimits {
  double minimum;
  double maximum;
  double acceleration;
  double deceleration;
  double deadband;
} LtNavAxisLimits;

typedef struct LtNavSmootherConfig {
  LtNavAxisLimits x;
  LtNavAxisLimits y;
  LtNavAxisLimits yaw;
  int32_t feedback_mode;
  uint8_t scale_velocities;
  double target_timeout_s;
  double feedback_timeout_s;
  double max_step_s;
  double future_tolerance_s;
} LtNavSmootherConfig;

typedef struct LtNavSmootherState {
  LtNavSmootherConfig config;
  LtNavTwist target;
  double target_stamp_s;
  LtNavTwist feedback;
  double feedback_stamp_s;
  LtNavTwist last_output;
  double last_step_s;
  uint8_t configured;
  uint8_t has_target;
  uint8_t has_feedback;
  uint8_t has_last_step;
} LtNavSmootherState;

typedef struct LtNavSmootherOutput {
  LtNavTwist command;
  int32_t reason_code;
  uint8_t valid;
  uint8_t limited;
  uint8_t timed_out;
  uint8_t feedback_used;
  uint8_t dt_clamped;
} LtNavSmootherOutput;

typedef struct LtNavSmootherHandle LtNavSmootherHandle;

const char *lt_nav_smoother_error_str(int32_t code);
const char *lt_nav_smoother_reason_str(int32_t code);

LtNavSmootherHandle *lt_nav_smoother_create(const LtNavSmootherConfig *config);
void lt_nav_smoother_destroy(LtNavSmootherHandle *handle);
int32_t lt_nav_smoother_configure(
    LtNavSmootherHandle *handle, const LtNavSmootherConfig *config);
void lt_nav_smoother_reset(LtNavSmootherHandle *handle);
int32_t lt_nav_smoother_set_target(
    LtNavSmootherHandle *handle, const LtNavTwist *target, double timestamp_s);
int32_t lt_nav_smoother_set_feedback(
    LtNavSmootherHandle *handle, const LtNavTwist *velocity, double timestamp_s);
int32_t lt_nav_smoother_commit_applied(
    LtNavSmootherHandle *handle, const LtNavTwist *applied, double timestamp_s);
int32_t lt_nav_smoother_step(
    LtNavSmootherHandle *handle, double now_s, LtNavSmootherOutput *out);
int32_t lt_nav_smoother_stop(
    LtNavSmootherHandle *handle, double now_s, LtNavSmootherOutput *out);
int32_t lt_nav_smoother_last_output(
    const LtNavSmootherHandle *handle, LtNavTwist *out_twist);

int32_t lt_nav_smoother_state_configure(
    LtNavSmootherState *state, const LtNavSmootherConfig *config);
void lt_nav_smoother_state_reset(LtNavSmootherState *state);
int32_t lt_nav_smoother_state_set_target(
    LtNavSmootherState *state, const LtNavTwist *target, double timestamp_s);
int32_t lt_nav_smoother_state_set_feedback(
    LtNavSmootherState *state, const LtNavTwist *velocity, double timestamp_s);
int32_t lt_nav_smoother_state_commit_applied(
    LtNavSmootherState *state, const LtNavTwist *applied, double timestamp_s);
int32_t lt_nav_smoother_state_step(
    LtNavSmootherState *state, double now_s, LtNavSmootherOutput *out);
int32_t lt_nav_smoother_state_stop(
    LtNavSmootherState *state, double now_s, LtNavSmootherOutput *out);

typedef struct LtNavFollowerParams {
  double time_forward;
  double heading_error_threshold;
  double position_gain;
  double yaw_gain;
  double max_linear_speed;
  double max_vx;
  double max_vy;
  double max_yaw_rate;
  double finish_distance;
} LtNavFollowerParams;

typedef struct LtNavFollowerState {
  double pos_x;
  double pos_y;
  double pos_z;
  double yaw;
  double now_s;
  double desired_heading;
  double desired_yaw_rate;
  uint8_t has_desired_heading;
  uint8_t has_desired_yaw_rate;
  int32_t safety_stop;
} LtNavFollowerState;

typedef struct LtNavFollowerTracking {
  int64_t trajectory_id;
  double execution_time_s;
  double duration_s;
  double position_error_m;
  double heading_error_rad;
  double end_distance_m;
  double speed_limit_mps;
  double sample_time_s;
  uint8_t active;
  uint8_t execution_frozen;
  uint8_t finished;
} LtNavFollowerTracking;

typedef struct LtNavFollowerOutput {
  LtNavTwist cmd;
  double direction_error;
  double end_distance;
  LtNavFollowerTracking tracking;
  uint8_t can_accelerate;
  uint8_t execution_frozen;
  uint8_t finished;
} LtNavFollowerOutput;

typedef struct LtNavFollowerDiagnostics {
  double linear_speed;
  LtNavFollowerTracking tracking;
  uint8_t active;
  uint8_t forward;
} LtNavFollowerDiagnostics;

typedef struct LtNavFollowerHandle LtNavFollowerHandle;

LtNavFollowerHandle *lt_nav_follower_create(void);
void lt_nav_follower_destroy(LtNavFollowerHandle *handle);
void lt_nav_follower_reset(LtNavFollowerHandle *handle);
void lt_nav_follower_stop_linear(LtNavFollowerHandle *handle);
int32_t lt_nav_follower_has_trajectory(const LtNavFollowerHandle *handle);
int64_t lt_nav_follower_trajectory_id(const LtNavFollowerHandle *handle);
int32_t lt_nav_follower_set_trajectory(
    LtNavFollowerHandle *handle,
    const double *controls_xyz,
    size_t cols,
    const double *knots,
    size_t knots_len,
    int32_t order,
    int64_t trajectory_id,
    double start_time_s,
    double now_s);
int32_t lt_nav_follower_step(
    LtNavFollowerHandle *handle,
    const LtNavFollowerState *state,
    const LtNavFollowerParams *params,
    LtNavFollowerOutput *out);
int32_t lt_nav_follower_diagnostics(
    const LtNavFollowerHandle *handle, LtNavFollowerDiagnostics *out_diag);

typedef struct LtNavCmdSafetyConfig {
  double max_speed_mps;
  double max_yaw_rate;
  double min_motion_speed_mps;
  double max_vx_mps;
  double max_vy_mps;
} LtNavCmdSafetyConfig;

typedef struct LtNavCmdSafetyDecision {
  LtNavTwist cmd;
  double obstacle_distance_m;
  double traversability_cost;
  int32_t reason_code;
  uint8_t should_publish;
  uint8_t stopped;
  uint8_t slowed;
  uint8_t limited;
} LtNavCmdSafetyDecision;

typedef struct LtNavFinalSafetyParams {
  double active_max_speed_mps;
  double teleop_cmd_max_age_s;
  double tick_hz;
  double smoother_x_decel;
  double smoother_y_decel;
  uint8_t is_autonomy;
  uint8_t has_route;
  uint8_t operator_takeover;
  uint8_t is_scan_backend;
  uint8_t check_obstacle;
  uint8_t has_no_go_regions;
  uint8_t manual_mode;
  uint8_t teleop_local_planner;
} LtNavFinalSafetyParams;

const char *lt_nav_cmd_safety_reason_str(int32_t code);

int32_t lt_nav_cmd_safety_evaluate(
    const LtNavCmdSafetyConfig *cfg,
    const LtNavTwist *raw_request,
    LtNavCmdSafetyDecision *out_decision);

int32_t lt_nav_cmd_safety_prepare_final(
    const LtNavFinalSafetyParams *params,
    const LtNavCmdSafetyConfig *base_safety,
    const LtNavTwist *command,
    LtNavCmdSafetyDecision *out_decision,
    uint8_t *out_needs_braking,
    double *out_reaction_s,
    double *out_linear_decel);

int32_t lt_nav_cmd_safety_apply_braking(
    LtNavCmdSafetyDecision *decision_inout,
    uint8_t measured_blocked,
    double braking_scale);

int32_t lt_nav_cmd_safety_clamp_direct_yaw(
    double shaped_wz,
    const LtNavTwist *candidate_raw,
    double direct_yaw_accel_rad_s2,
    double applied_yaw_rate,
    uint8_t has_applied_stamp,
    double applied_yaw_stamp_s,
    double now_s,
    double nominal_dt_s,
    double *out_wz,
    uint8_t *out_yaw_limited);

/* ==========================================================================
 * SCAN Polynomial Trajectory, Seeding, Retiming & Plan-Manage Kernels (ABI v6)
 * ========================================================================== */

#define LT_SCAN_RETIME_STAGE_NONE 0
#define LT_SCAN_RETIME_STAGE_REFINE_OPT 1
#define LT_SCAN_RETIME_STAGE_DYNAMIC_FEASIBILITY 2
#define LT_SCAN_RETIME_STAGE_RETIMED_COLLISION 3

#define LT_SCAN_RETIME_REASON_NONE 0
#define LT_SCAN_RETIME_REASON_DYNAMIC_LIMITS_AFTER_RETIMING 1
#define LT_SCAN_RETIME_REASON_SPEED_LIMIT_EXCEEDED 2
#define LT_SCAN_RETIME_REASON_ACC_LIMIT_EXCEEDED 3

typedef struct LtScanControllerHandle LtScanControllerHandle;

typedef struct LtScanBoundedSeedInput {
  double max_vel;
  double max_acc;
  double max_jerk;
  double start[3];
  double start_vel[3];
  double start_acc[3];
  double target[3];
  double target_vel[3];
  double interval_in;
} LtScanBoundedSeedInput;

typedef struct LtScanBoundedSeedOutput {
  uint32_t segment_count;
  double segment_times[3];
  double segment_coeffs[54];
  double duration;
  double interval;
} LtScanBoundedSeedOutput;

typedef struct LtScanRefSeedInput {
  const double *seed_points_xyz;
  size_t seed_point_count;
  const double *planar_ref_xyz;
  size_t planar_ref_count;
  const double *guide_samples_xyz;
  size_t guide_sample_count;
  double start[3];
  double start_vel[3];
  double target[3];
  double spacing;
  const LtScanGridHandle *grid_handle;
  uint8_t has_planar_ref;
  uint8_t random_retry;
} LtScanRefSeedInput;

typedef struct LtScanRetimeInput {
  double start_pt[3];
  double target_pt[3];
  double start_end_derivs[12];
  double max_vel;
  double max_acc;
  double vel_tolerance;
  double acc_tolerance;
  double feasibility_tolerance;
  double max_body_vx;
  double max_body_vy;
  double body_yaw;
  uint8_t has_body_yaw;
  uint8_t preserve_boundary;
  int32_t opt_order;
  double opt_max_vel;
  double opt_max_acc;
  double opt_lambda1;
  double opt_lambda3;
  double opt_lambda4;
  double opt_heading_preview_time_s;
  const LtScanGridHandle *grid_handle;
} LtScanRetimeInput;

typedef struct LtScanRetimeOutput {
  uint8_t success;
  size_t out_cols;
  double out_interval;
  int32_t stage_code;
  int32_t retime_reason_code;
  uint8_t has_opt_output;
  LtScanOptSolveOutput opt_output;
  uint8_t has_candidate;
  double candidate_interval_s;
  LtScanDynamicViolation dynamic_violation;
} LtScanRetimeOutput;

typedef struct LtScanControllerParams {
  double time_forward;
  double heading_error_threshold;
  double position_gain;
  double yaw_gain;
  double max_linear_speed;
  double max_vx;
  double max_vy;
  double max_yaw_rate;
  double finish_distance;
} LtScanControllerParams;

typedef struct LtScanControllerState {
  double position[3];
  double yaw;
  double now_s;
  double desired_heading;
  double desired_yaw_rate;
  uint8_t has_desired_heading;
  uint8_t has_desired_yaw_rate;
} LtScanControllerState;

typedef struct LtScanControllerOutput {
  double vx;
  double vy;
  double wz;
  double yaw_error;
  double end_distance;
  double execution_time_s;
  double duration_s;
  double position_error_m;
  uint8_t execution_frozen;
  uint8_t finished;
} LtScanControllerOutput;

typedef struct LtScanReboundPolySeedInput {
  double start_pt[3];
  double start_vel[3];
  double start_acc[3];
  double target_pt[3];
  double target_vel[3];
  double max_vel;
  double max_acc;
  double max_jerk;
  double ctrl_pt_dist;
  double initial_ts;
  double rand_h;
  double rand_v;
  int32_t continuous_failures_count;
  uint8_t preserve_boundary;
  uint8_t random_poly_traj;
} LtScanReboundPolySeedInput;

typedef struct LtScanReboundContSeedInput {
  LtScanBsplineView pos_view;
  LtScanBsplineView vel_view;
  LtScanBsplineView acc_view;
  double t_cur;
  double duration;
  double ts;
  double target_pt[3];
  double target_vel[3];
  double max_vel;
  double ctrl_pt_dist;
  double planning_horizon;
} LtScanReboundContSeedInput;

typedef struct LtScanDecelerateInput {
  double position[3];
  double velocity[3];
  double acceleration[3];
  double cruise_time_s;
  double max_vel;
  double max_acc;
  double max_jerk;
  double max_body_vx;
  double max_body_vy;
  double body_yaw;
  uint8_t has_body_yaw;
  const LtScanGridHandle *grid_handle;
} LtScanDecelerateInput;

typedef struct LtScanDecelerateOutput {
  size_t cols;
  double interval;
  double transition_end_s;
} LtScanDecelerateOutput;

int32_t lt_scan_poly_one_segment(
    const double start_pt[3],
    const double start_vel[3],
    const double start_acc[3],
    const double end_pt[3],
    const double end_vel[3],
    const double end_acc[3],
    double duration,
    double coeffs_out[18]);

int32_t lt_scan_poly_min_snap(
    const double *positions_xyz,
    size_t position_count,
    const double start_vel[3],
    const double end_vel[3],
    const double start_acc[3],
    const double end_acc[3],
    const double *times,
    size_t seg_count,
    double *coeffs_out,
    size_t coeffs_cap);

int32_t lt_scan_seed_reference_durations(
    const double *points_xyz,
    size_t point_count,
    const double start_vel[3],
    const double end_vel[3],
    double max_vel,
    double max_acc,
    double *times_out,
    size_t times_cap);

int32_t lt_scan_seed_bounded_velocity(
    const LtScanBoundedSeedInput *input,
    LtScanBoundedSeedOutput *out);

int32_t lt_scan_seed_apply_linear_z(
    double *points_xyz_inout,
    size_t point_count,
    double start_z,
    double target_z);

int32_t lt_scan_seed_apply_reference(
    const LtScanRefSeedInput *input,
    double *interval_inout,
    double *reference_progress_inout,
    double *points_out,
    size_t points_out_cap,
    size_t *points_out_count);

const char *lt_scan_retime_stage_str(int32_t code);
const char *lt_scan_retime_reason_str(int32_t code);

int32_t lt_scan_plan_reparam_bspline_3d(
    const LtScanBsplineView *view,
    const double derivs_xyz[12],
    double ratio,
    double *controls_out,
    size_t controls_col_cap,
    size_t *out_cols,
    double *out_dt);

int32_t lt_scan_plan_retime(
    LtScanOptWorkspaceHandle *ws,
    const LtScanRetimeInput *input,
    const double *controls_in,
    size_t cols_in,
    const double *knots_in,
    size_t knots_len,
    double interval_in,
    double *controls_out,
    size_t controls_col_cap,
    LtScanRetimeOutput *out);

LtScanControllerHandle *lt_scan_controller_create(void);
LtScanControllerHandle *lt_scan_controller_clone(
    const LtScanControllerHandle *handle);
void lt_scan_controller_destroy(LtScanControllerHandle *handle);
void lt_scan_controller_reset(LtScanControllerHandle *handle);
int32_t lt_scan_controller_has_trajectory(
    const LtScanControllerHandle *handle);
int64_t lt_scan_controller_trajectory_id(
    const LtScanControllerHandle *handle);
int32_t lt_scan_controller_set_trajectory(
    LtScanControllerHandle *handle,
    const double *controls_xyz,
    size_t cols,
    const double *knots,
    size_t knots_len,
    int32_t order,
    int64_t trajectory_id,
    double start_time_s,
    double now_s);
int32_t lt_scan_controller_step(
    LtScanControllerHandle *handle,
    const LtScanControllerState *state,
    const LtScanControllerParams *params,
    LtScanControllerOutput *out);

int32_t lt_scan_plan_search_pool_size(double resolution, int32_t out_xyz[3]);

int32_t lt_scan_plan_rebound_poly_seed(
    const LtScanReboundPolySeedInput *input,
    double *points_out,
    size_t points_cap,
    size_t *points_count_out,
    double derivs_out[12],
    double *ts_out);

int32_t lt_scan_plan_rebound_cont_seed(
    const LtScanReboundContSeedInput *input,
    double *points_out,
    size_t points_cap,
    size_t *points_count_out,
    double derivs_out[12],
    uint8_t *force_poly_out);

int32_t lt_scan_plan_check_deadend_retreat(
    const LtScanBsplineView *pos_view,
    const double start_pt[3],
    const double target_pt[3],
    const double *ref_waypoints_xyz,
    size_t ref_waypoint_count);

int32_t lt_scan_plan_check_motion_intent_reverses(
    const LtScanBsplineView *pos_view,
    const double start_pt[3],
    double heading,
    double tolerance);

int32_t lt_scan_plan_decelerate(
    const LtScanDecelerateInput *input,
    double *controls_out,
    size_t controls_col_cap,
    LtScanDecelerateOutput *out);

int32_t lt_scan_plan_subdivide_waypoints(
    const double *points_xyz,
    size_t point_count,
    double dist_thresh,
    double *out_xyz,
    size_t out_cap,
    size_t *out_count);

/* ==========================================================================
 * Final Safety + Recovery Margin-Escape, Two-Phase 3D Recovery,
 * Executor Blockage Gate, and Goal/Replan/Recovery FSM (ABI v7)
 * ========================================================================== */

typedef struct LtNavFinalEvalInput {
  LtNavFinalSafetyParams params;
  LtNavCmdSafetyConfig base_safety;
  LtNavTwist command;
  LtNavTwist measured;
  double pose_pos[3];
  double pose_yaw;
  double yaw_decel;
  double recovery_translation_speed_mps;
  uint8_t has_pose;
  uint8_t measured_velocity_valid;
  uint8_t recovery_escaping;
  uint8_t _pad[5];
} LtNavFinalEvalInput;

int32_t lt_nav_cmd_safety_evaluate_final_with_grid(
    const LtNavFinalEvalInput *input,
    const LtScanGridHandle *grid_handle,
    LtNavCmdSafetyDecision *out_decision);

#define LT_RECOVERY_STATUS_IDLE 0
#define LT_RECOVERY_STATUS_RUNNING 1
#define LT_RECOVERY_STATUS_DONE 2
#define LT_RECOVERY_STATUS_BLOCKED 3
#define LT_RECOVERY_STATUS_TIMEOUT 4

#define LT_RECOVERY_PHASE_IDLE 0
#define LT_RECOVERY_PHASE_ESCAPE_TRANSLATE 1
#define LT_RECOVERY_PHASE_ROTATE 2

typedef struct LtNavRecoveryHandle LtNavRecoveryHandle;
typedef struct LtNavBlockageGateHandle LtNavBlockageGateHandle;

typedef struct LtNavRecoveryConfig {
  double rotate_speed;
  double rotate_angle;
  double timeout_s;
  double check_step;
  double translation_speed;
  double min_translation_speed;
  double min_rotate_speed;
  double escape_distance_m;
  double early_exit_angle_rad;
  double escape_timeout_s;
} LtNavRecoveryConfig;

typedef struct LtNavRecoveryStep {
  int32_t status;
  int32_t phase;
  int32_t reason_code;
  int32_t _pad;
  LtNavTwist cmd;
} LtNavRecoveryStep;

const char *lt_nav_recovery_reason_str(int32_t code);
LtNavRecoveryHandle *lt_nav_recovery_create(const LtNavRecoveryConfig *config);
LtNavRecoveryHandle *lt_nav_recovery_clone(const LtNavRecoveryHandle *handle);
void lt_nav_recovery_destroy(LtNavRecoveryHandle *handle);
void lt_nav_recovery_reset(LtNavRecoveryHandle *handle);
void lt_nav_recovery_reset_history(LtNavRecoveryHandle *handle);
uint8_t lt_nav_recovery_active(const LtNavRecoveryHandle *handle);
int32_t lt_nav_recovery_phase(const LtNavRecoveryHandle *handle);
int32_t lt_nav_recovery_step(
    LtNavRecoveryHandle *handle,
    const LtScanGridHandle *grid_handle,
    const double pose_pos[3],
    double pose_yaw,
    double max_yaw_rate,
    double now_s,
    double max_linear_speed,
    LtNavRecoveryStep *out_step);

#define LT_LOCAL_PLAN_STATUS_READY 0
#define LT_LOCAL_PLAN_STATUS_PENDING 1
#define LT_LOCAL_PLAN_STATUS_BLOCKED 2
#define LT_LOCAL_PLAN_STATUS_NEAR_FIELD_STOP 3
#define LT_LOCAL_PLAN_STATUS_NO_PATH 4

#define LT_BLOCKAGE_ACTION_CONTINUE 0
#define LT_BLOCKAGE_ACTION_REPLAN_LOCATED 1
#define LT_BLOCKAGE_ACTION_REPLAN_STUCK 2
#define LT_BLOCKAGE_ACTION_TURN_BLOCKED_STOP 3
#define LT_BLOCKAGE_ACTION_NEED_SPAN 4

typedef struct LtNavBlockageGateInput {
  double timestamp_s;
  double local_block_replan_timeout_s;
  double recovery_check_step;
  double heading_error_threshold;
  double direction_error;
  double heading_error_rad;
  double robot_pos[3];
  double robot_yaw;
  double cmd_vx;
  double cmd_vy;
  double cmd_wz;
  double body_vx;
  double body_vy;
  double voxel_resolution;
  uint64_t prediction_count;
  int32_t plan_status;
  uint8_t body_velocity_valid;
  uint8_t plan_ready;
  uint8_t local_plan_failed;
  uint8_t near_field_stop;
  uint8_t has_stair_override;
  uint8_t stair_ordinary;
  uint8_t execution_frozen;
  uint8_t awaiting_trajectory;
  uint8_t has_reference_route;
  uint8_t _pad[3];
} LtNavBlockageGateInput;

typedef struct LtNavBlockageGateOutput {
  int32_t action;
  uint8_t effective_near_field_stop;
  uint8_t align_turn_blocked;
  uint8_t has_blocked_span;
  uint8_t _pad;
  double cmd_wz;
  double blocked_center[3];
  double blocked_radius_m;
} LtNavBlockageGateOutput;

LtNavBlockageGateHandle *lt_nav_blockage_gate_create(void);
LtNavBlockageGateHandle *lt_nav_blockage_gate_clone(
    const LtNavBlockageGateHandle *handle);
void lt_nav_blockage_gate_destroy(LtNavBlockageGateHandle *handle);
void lt_nav_blockage_gate_reset(LtNavBlockageGateHandle *handle);
void lt_nav_blockage_gate_clear_timer(LtNavBlockageGateHandle *handle);
int32_t lt_nav_blockage_gate_step(
    LtNavBlockageGateHandle *handle,
    const LtNavBlockageGateInput *input,
    const LtScanGridHandle *turn_grid,
    const LtScanGridHandle *plan_grid,
    const double *route_xyz,
    size_t route_point_count,
    LtNavBlockageGateOutput *out);
int32_t lt_nav_blockage_gate_resolve_span(
    LtNavBlockageGateHandle *handle,
    const LtNavBlockageGateInput *input,
    const LtScanGridHandle *plan_grid,
    const double *route_xyz,
    size_t route_point_count,
    LtNavBlockageGateOutput *out);

#define LT_NAV_STATE_IDLE 0
#define LT_NAV_STATE_PLANNING 1
#define LT_NAV_STATE_CONTROLLING 2
#define LT_NAV_STATE_RECOVERING 3
#define LT_NAV_STATE_PAUSED 4
#define LT_NAV_STATE_CANCELLED 5

#define LT_NAV_ACTION_NONE 0
#define LT_NAV_ACTION_HOLD 1
#define LT_NAV_ACTION_START_REPLAN 2
#define LT_NAV_ACTION_START_RECOVERY 3
#define LT_NAV_ACTION_FAIL 4
#define LT_NAV_ACTION_CANCEL 5
#define LT_NAV_ACTION_REJECT 6
#define LT_NAV_ACTION_IGNORE 7

#define LT_TRIGGER_LOCAL_PLANNING_BLOCKED 0
#define LT_TRIGGER_UNLOCATED_BLOCKED 1
#define LT_TRIGGER_RECOVERY_DONE 2

#define LT_FSM_CFG_OK 0
#define LT_FSM_CFG_ERR_BACKOFF 1
#define LT_FSM_CFG_ERR_PROGRESS_RESET 2
#define LT_FSM_CFG_ERR_MAX_RECOVERIES 3

typedef struct LtNavFsmHandle LtNavFsmHandle;

typedef struct LtNavFsmConfig {
  double backoff_s;
  double progress_reset_m;
  int32_t max_recoveries;
  int32_t _pad;
} LtNavFsmConfig;

typedef struct LtNavFsmBlockedRegion {
  double center_x;
  double center_y;
  double center_z;
  double radius_xy_m;
  double min_z;
  double max_z;
} LtNavFsmBlockedRegion;

typedef struct LtNavFsmGoal {
  const char *task_id;
  const char *request_id;
  uint64_t active_goal_epoch;
  const char *map_id;
  int64_t map_content_epoch;
  const char *map_frame_id;
} LtNavFsmGoal;

typedef struct LtNavFsmDecision {
  int32_t action;
  int32_t _pad;
  const char *reason;
} LtNavFsmDecision;

typedef struct LtNavFsmTransition {
  int32_t prev_state;
  int32_t next_state;
  int32_t recoveries;
  int32_t max_recoveries;
  const char *reason;
} LtNavFsmTransition;

typedef struct LtNavFsmSnapshot {
  int32_t state;
  uint8_t backoff_pending;
  uint8_t replan_in_flight;
  uint8_t has_map_identity;
  uint8_t _pad0;
  int32_t recoveries;
  int32_t max_recoveries;
  uint64_t active_goal_epoch;
  int64_t map_content_epoch;
  double deadline_s;
  const char *task_id;
  const char *request_id;
  const char *map_id;
  const char *map_frame_id;
  const char *reason;
} LtNavFsmSnapshot;

typedef struct LtNavFsmOverlay {
  uint64_t revision;
  uint64_t frame_epoch;
  uint64_t obstacle_generation;
  const LtNavFsmBlockedRegion *regions;
  size_t region_count;
} LtNavFsmOverlay;

const char *lt_nav_fsm_state_name(int32_t state);
LtNavFsmHandle *lt_nav_fsm_create(const LtNavFsmConfig *config, int32_t *out_err);
LtNavFsmHandle *lt_nav_fsm_clone(const LtNavFsmHandle *handle);
void lt_nav_fsm_destroy(LtNavFsmHandle *handle);
size_t lt_nav_fsm_transition_count(const LtNavFsmHandle *handle);
int32_t lt_nav_fsm_transition_get(
    const LtNavFsmHandle *handle,
    size_t index,
    LtNavFsmTransition *out);
int32_t lt_nav_fsm_observe_goal(
    LtNavFsmHandle *handle,
    const LtNavFsmGoal *goal,
    double now_s,
    LtNavFsmDecision *out);
int32_t lt_nav_fsm_observe_progress(LtNavFsmHandle *handle, const double pos[3]);
int32_t lt_nav_fsm_on_trigger(
    LtNavFsmHandle *handle,
    const LtNavFsmGoal *goal,
    int32_t kind,
    const double *pos,
    double now_s,
    uint8_t stop_confirmed,
    const char *trigger_reason,
    LtNavFsmDecision *out);
int32_t lt_nav_fsm_arm_replan(
    LtNavFsmHandle *handle,
    const LtNavFsmGoal *goal,
    double now_s,
    uint8_t stop_confirmed,
    double min_backoff_s,
    LtNavFsmDecision *out);
int32_t lt_nav_fsm_tick_planning(
    LtNavFsmHandle *handle,
    const LtNavFsmGoal *goal,
    double now_s,
    LtNavFsmDecision *out);
int32_t lt_nav_fsm_on_plan_done(
    LtNavFsmHandle *handle,
    const LtNavFsmGoal *goal,
    double now_s,
    uint8_t success,
    LtNavFsmDecision *out);
uint8_t lt_nav_fsm_sync_paused(
    LtNavFsmHandle *handle,
    uint8_t has_goal,
    double now_s,
    uint8_t planner_busy);
int32_t lt_nav_fsm_cancel(
    LtNavFsmHandle *handle,
    const LtNavFsmGoal *goal,
    double now_s,
    const char *reason,
    LtNavFsmDecision *out);
void lt_nav_fsm_reset(LtNavFsmHandle *handle);
int32_t lt_nav_fsm_record_blockage(
    LtNavFsmHandle *handle,
    const LtNavFsmGoal *trigger_goal,
    const double *blocked_point,
    uint8_t has_blocked_radius,
    double blocked_radius_m,
    uint64_t obstacle_generation,
    const double robot_pos[3],
    double robot_radius_m,
    double body_offset_m);
int32_t lt_nav_fsm_build_overlay(
    LtNavFsmHandle *handle,
    uint64_t frame_epoch,
    uint64_t obstacle_generation,
    LtNavFsmOverlay *out);
uint8_t lt_nav_fsm_recovering(const LtNavFsmHandle *handle);
uint8_t lt_nav_fsm_recovery_enabled(const LtNavFsmHandle *handle);
uint8_t lt_nav_fsm_attempt_active(const LtNavFsmHandle *handle);
int32_t lt_nav_fsm_snapshot(LtNavFsmHandle *handle, LtNavFsmSnapshot *out);

#ifdef __cplusplus
}
#endif

#endif  // LINGTU_NAV_CORE_H_
