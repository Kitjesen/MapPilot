#ifndef LINGTU_MAP_CORE_H_
#define LINGTU_MAP_CORE_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LT_MAP_CORE_ABI_VERSION 2u

#define LT_MAP_OK               0
#define LT_MAP_ERR_NULL_PTR    (-1)
#define LT_MAP_ERR_INVALID_ARG (-2)
#define LT_MAP_ERR_CAPACITY    (-3)
#define LT_MAP_ERR_OUT_OF_RANGE (-4)
#define LT_MAP_ERR_OVERFLOW    (-5)
#define LT_MAP_ERR_FORMAT      (-6)
#define LT_MAP_ERR_IO          (-7)
#define LT_MAP_ERR_NO_MATCH    (-8)
#define LT_MAP_ERR_PANIC       (-255)

#define LT_MAP_CLOUD_XYZ_F32_INTERLEAVED  0u
#define LT_MAP_CLOUD_XYZI_F32_INTERLEAVED 1u
#define LT_MAP_CLOUD_XYZ_F32_SOA          2u
#define LT_MAP_CLOUD_XYZI_F32_SOA         3u

/* ==========================================================================
 * ABI Version, Diagnostics & Struct Size Probes
 * ========================================================================== */

uint32_t lt_map_core_abi_version(void);
const char *lt_map_last_error(void);
int32_t lt_map_last_error_code(void);
void lt_map_clear_error(void);

size_t lt_map_point_xyz_size(void);
size_t lt_map_bounds_size(void);
size_t lt_map_cloud_view_size(void);
size_t lt_map_no_go_box_size(void);
size_t lt_map_no_go_region_input_size(void);
size_t lt_map_stair_surface_size(void);
size_t lt_map_stair_recognition_options_size(void);
size_t lt_map_stair_geometry_header_size(void);
size_t lt_map_stair_annotation_input_size(void);
size_t lt_map_voxel_config_size(void);
size_t lt_map_voxel_update_stats_size(void);
size_t lt_map_voxel_snapshot_request_size(void);
size_t lt_map_voxel_snapshot_stats_size(void);
size_t lt_map_voxel_frame_params_size(void);
size_t lt_map_block_grid_config_size(void);
size_t lt_map_block_grid_stats_size(void);
size_t lt_map_block_grid_roi_size(void);
size_t lt_map_rolling_occ_config_size(void);
size_t lt_map_rolling_occ_frame_params_size(void);
size_t lt_map_rolling_occ_update_stats_size(void);
size_t lt_map_collision_hit_bounds_size(void);
size_t lt_map_observed_free_params_size(void);
size_t lt_map_pcd_filter_options_size(void);
size_t lt_map_grid_meta_size(void);
size_t lt_map_traversability_params_size(void);
size_t lt_map_chunk_tile_meta_size(void);
size_t lt_map_exploration_projection_config_size(void);
size_t lt_map_rolling_snapshot_view_size(void);
size_t lt_map_exploration_grid_summary_size(void);
size_t lt_map_edit_operation_size(void);

/* ==========================================================================
 * Shared Value Types & Owned Buffer Handles
 * ========================================================================== */

typedef struct LtMapPointXyz {
  float x;
  float y;
  float z;
} LtMapPointXyz;

typedef struct LtMapBounds {
  uint8_t enabled;
  uint8_t _pad[7];
  double min_x;
  double min_y;
  double min_z;
  double max_x;
  double max_y;
  double max_z;
} LtMapBounds;

typedef struct LtMapCloudView {
  size_t point_count;
  uint32_t layout;
  uint32_t _pad;
  const float *interleaved;
  size_t interleaved_len;
  const float *x;
  size_t x_len;
  const float *y;
  size_t y_len;
  const float *z;
  size_t z_len;
  const double *precise_xyz;
  size_t precise_xyz_len;
} LtMapCloudView;

typedef struct LtMapBytesHandle LtMapBytesHandle;
typedef struct LtMapFloatVecHandle LtMapFloatVecHandle;

const uint8_t *lt_map_bytes_data(const LtMapBytesHandle *handle);
size_t lt_map_bytes_len(const LtMapBytesHandle *handle);
void lt_map_bytes_destroy(LtMapBytesHandle *handle);

const float *lt_map_float_vec_data(const LtMapFloatVecHandle *handle);
size_t lt_map_float_vec_len(const LtMapFloatVecHandle *handle);
void lt_map_float_vec_destroy(LtMapFloatVecHandle *handle);

/* ==========================================================================
 * 1. No-Go Geometry, Validation & JSON Codec
 * ========================================================================== */

typedef struct LtMapNoGoBox {
  double min[3];
  double max[3];
} LtMapNoGoBox;

typedef struct LtMapNoGoRegionInput {
  const char *id;
  size_t id_len;
  const char *label;
  size_t label_len;
  const char *kind;
  size_t kind_len;
  double min[3];
  double max[3];
} LtMapNoGoRegionInput;

typedef struct LtMapNoGoListHandle LtMapNoGoListHandle;

int32_t lt_map_no_go_intersects_aabb(
    const LtMapNoGoBox *region,
    const double min_xyz[3],
    const double max_xyz[3]);

int32_t lt_map_no_go_segment_intersects(
    const LtMapNoGoBox *region,
    const double from_xyz[3],
    const double to_xyz[3],
    const double margin_xyz[3]);

int32_t lt_map_no_go_swept_cylinder_intersects(
    const LtMapNoGoBox *region,
    const double from_xyz[3],
    const double to_xyz[3],
    double radius,
    double below,
    double above);

int32_t lt_map_no_go_any_swept_cylinder_intersects(
    const LtMapNoGoBox *regions,
    size_t region_count,
    const double from_xyz[3],
    const double to_xyz[3],
    double radius,
    double below,
    double above);

int32_t lt_map_no_go_validate(const LtMapNoGoRegionInput *region);
LtMapNoGoListHandle *lt_map_no_go_parse_json(const char *json, size_t json_len);
size_t lt_map_no_go_list_count(const LtMapNoGoListHandle *handle);
int32_t lt_map_no_go_list_get(
    const LtMapNoGoListHandle *handle,
    size_t index,
    LtMapNoGoRegionInput *out);
void lt_map_no_go_list_destroy(LtMapNoGoListHandle *handle);
LtMapBytesHandle *lt_map_no_go_to_json(
    const LtMapNoGoRegionInput *regions,
    size_t count);

/* ==========================================================================
 * 2. Stair Recognition, Geometry & Storage Validation/JSON/TSV
 * ========================================================================== */

typedef struct LtMapStairSurface {
  double s_min;
  double s_max;
  double lateral_min;
  double lateral_max;
  double surface_z;
  size_t observed_points;
} LtMapStairSurface;

typedef struct LtMapStairRecognitionOptions {
  double resolution_m;
  double height_tolerance_m;
  double min_tread_depth_m;
  double min_width_m;
  double min_rise_m;
  double max_rise_m;
} LtMapStairRecognitionOptions;

typedef struct LtMapStairGeometryHeader {
  uint8_t recognized;
  uint8_t _pad[3];
  LtMapPointXyz origin;
  LtMapPointXyz lower;
  LtMapPointXyz upper;
  double axis_x;
  double axis_y;
  double width_m;
  double mean_rise_m;
  double mean_run_m;
  size_t surface_count;
} LtMapStairGeometryHeader;

typedef struct LtMapStairPoint {
  double x;
  double y;
  double z;
} LtMapStairPoint;

typedef struct LtMapStairAnnotationInput {
  const char *id;
  size_t id_len;
  const char *name;
  size_t name_len;
  const char *frame_id;
  size_t frame_id_len;
  int64_t content_epoch;
  LtMapStairPoint minimum;
  LtMapStairPoint maximum;
  LtMapStairPoint lower;
  LtMapStairPoint upper;
  uint8_t geom_recognized;
  uint8_t _pad[7];
  const char *geom_reason;
  size_t geom_reason_len;
  LtMapPointXyz geom_origin;
  LtMapPointXyz geom_lower;
  LtMapPointXyz geom_upper;
  uint32_t _pad2;
  double geom_axis_x;
  double geom_axis_y;
  double geom_width_m;
  double geom_mean_rise_m;
  double geom_mean_run_m;
  const LtMapStairSurface *surfaces;
  size_t surface_count;
} LtMapStairAnnotationInput;

typedef struct LtMapStairGeomHandle LtMapStairGeomHandle;
typedef struct LtMapStairListHandle LtMapStairListHandle;

LtMapStairGeomHandle *lt_map_stair_recognize(
    const LtMapPointXyz *points,
    size_t point_count,
    const LtMapBounds *bounds,
    const LtMapPointXyz *lower,
    const LtMapPointXyz *upper,
    const LtMapStairRecognitionOptions *options);
int32_t lt_map_stair_geom_header(
    const LtMapStairGeomHandle *handle,
    LtMapStairGeometryHeader *out);
const char *lt_map_stair_geom_reason(
    const LtMapStairGeomHandle *handle,
    size_t *len_out);
const LtMapStairSurface *lt_map_stair_geom_surfaces(
    const LtMapStairGeomHandle *handle);
void lt_map_stair_geom_destroy(LtMapStairGeomHandle *handle);

int32_t lt_map_stair_surface_contains(
    const LtMapStairSurface *surface,
    double s,
    double t,
    double z,
    double horizontal_tolerance,
    double vertical_tolerance);

int32_t lt_map_stair_validate(const LtMapStairAnnotationInput *input);
LtMapBytesHandle *lt_map_stair_to_json(const LtMapStairAnnotationInput *input);
LtMapStairListHandle *lt_map_stair_parse_tsv(const char *content, size_t content_len);
size_t lt_map_stair_list_count(const LtMapStairListHandle *handle);
int32_t lt_map_stair_list_get(
    const LtMapStairListHandle *handle,
    size_t index,
    LtMapStairAnnotationInput *out);
void lt_map_stair_list_destroy(LtMapStairListHandle *handle);

/* ==========================================================================
 * 3. 3D Voxel Layer
 * ========================================================================== */

typedef struct LtMapVoxelLayerHandle LtMapVoxelLayerHandle;
typedef struct LtMapVoxelSnapshotHandle LtMapVoxelSnapshotHandle;
typedef struct LtMapRollingOccHandle LtMapRollingOccHandle;

typedef struct LtMapVoxelConfig {
  float voxel_size_m;
  float max_range_m;
  float min_z_m;
  float max_z_m;
  float decay_rate;
  float prune_below_count;
  size_t max_voxels;
  uint8_t column_carving;
  uint8_t _pad[7];
} LtMapVoxelConfig;

typedef struct LtMapVoxelUpdateStats {
  size_t input_points;
  size_t accepted_points;
  size_t input_voxels;
  size_t input_columns;
  size_t carved_columns;
  size_t carved_voxels;
  size_t capacity_rejected_voxels;
  size_t total_voxels;
  uint8_t column_carving;
  uint8_t _pad[7];
} LtMapVoxelUpdateStats;

typedef struct LtMapVoxelSnapshotRequest {
  float center_x_m;
  float center_y_m;
  float radius_m;
  float min_z_m;
  float max_z_m;
  uint32_t _pad;
  size_t max_points;
} LtMapVoxelSnapshotRequest;

typedef struct LtMapVoxelSnapshotStats {
  size_t total_voxels;
  size_t eligible_voxels;
  size_t published_points;
  size_t omitted_voxels;
} LtMapVoxelSnapshotStats;

typedef struct LtMapVoxelFrameParams {
  int64_t stamp_ns;
  double sensor_origin_x_m;
  double sensor_origin_y_m;
  double sensor_origin_z_m;
  float column_carving_min_z_m;
  float column_carving_max_z_m;
  uint8_t column_carving_z_range_enabled;
  uint8_t _pad[7];
} LtMapVoxelFrameParams;

LtMapVoxelLayerHandle *lt_map_voxel_create(const LtMapVoxelConfig *config);
void lt_map_voxel_destroy(LtMapVoxelLayerHandle *handle);
int32_t lt_map_voxel_reset(LtMapVoxelLayerHandle *handle);
int32_t lt_map_voxel_update(
    LtMapVoxelLayerHandle *handle,
    const LtMapCloudView *cloud,
    const char *frame_id,
    size_t frame_id_len,
    const LtMapVoxelFrameParams *params,
    const LtMapVoxelSnapshotRequest *window);
LtMapVoxelSnapshotHandle *lt_map_voxel_snapshot_all(const LtMapVoxelLayerHandle *handle);
LtMapVoxelSnapshotHandle *lt_map_voxel_snapshot_roi(
    const LtMapVoxelLayerHandle *handle,
    const LtMapVoxelSnapshotRequest *request);
int32_t lt_map_voxel_snapshot_get(
    const LtMapVoxelSnapshotHandle *handle,
    const char **frame_id_out,
    size_t *frame_id_len_out,
    int64_t *stamp_ns_out,
    const float **x_out,
    const float **y_out,
    const float **z_out,
    size_t *count_out,
    LtMapVoxelSnapshotStats *stats_out);
void lt_map_voxel_snapshot_destroy(LtMapVoxelSnapshotHandle *handle);
LtMapFloatVecHandle *lt_map_voxel_snapshot_xyz_window(
    const LtMapVoxelLayerHandle *handle,
    double origin_x,
    double origin_y,
    double resolution,
    int32_t rows,
    int32_t cols);
int32_t lt_map_voxel_clear_observed_free(
    LtMapVoxelLayerHandle *voxel_handle,
    const LtMapRollingOccHandle *rolling_occ_handle,
    size_t *removed_out);
int32_t lt_map_voxel_decay(LtMapVoxelLayerHandle *handle);
float lt_map_voxel_count_at(
    const LtMapVoxelLayerHandle *handle,
    float x_m,
    float y_m,
    float z_m);
size_t lt_map_voxel_count(const LtMapVoxelLayerHandle *handle);
int32_t lt_map_voxel_last_stats(
    const LtMapVoxelLayerHandle *handle,
    LtMapVoxelUpdateStats *stats_out,
    char *frame_id_buf,
    size_t frame_id_cap,
    size_t *frame_id_len_out);

/* ==========================================================================
 * 4. Sparse Persistent Block Grid
 * ========================================================================== */

typedef struct LtMapBlockGridHandle LtMapBlockGridHandle;
typedef struct LtMapBlockGridSnapshotHandle LtMapBlockGridSnapshotHandle;

typedef struct LtMapBlockGridConfig {
  float cell_size_m;
  int32_t block_size;
  float hit_log_odds;
  float miss_log_odds;
  float min_log_odds;
  float max_log_odds;
  float occupied_threshold;
  float prune_abs_log_odds_below;
  uint64_t max_runtime_cells;
  uint64_t max_runtime_blocks;
  uint64_t max_persisted_cells;
} LtMapBlockGridConfig;

typedef struct LtMapBlockGridStats {
  size_t rays;
  size_t free_updates;
  size_t hit_updates;
  size_t cleared_cells;
  size_t pruned_cells;
  size_t capacity_rejections;
  size_t total_cells;
} LtMapBlockGridStats;

typedef struct LtMapBlockGridRoi {
  float min_x_m;
  float min_y_m;
  float min_z_m;
  float max_x_m;
  float max_y_m;
  float max_z_m;
  size_t max_cells;
  uint8_t enabled;
  uint8_t _pad[7];
} LtMapBlockGridRoi;

LtMapBlockGridHandle *lt_map_block_grid_create(const LtMapBlockGridConfig *config);
void lt_map_block_grid_destroy(LtMapBlockGridHandle *handle);
int32_t lt_map_block_grid_reset(LtMapBlockGridHandle *handle);
int32_t lt_map_block_grid_set_frame(
    LtMapBlockGridHandle *handle,
    const char *frame_id,
    size_t frame_id_len);
int32_t lt_map_block_grid_set_stamp_ns(
    LtMapBlockGridHandle *handle,
    int64_t stamp_ns);
int32_t lt_map_block_grid_insert_hit(
    LtMapBlockGridHandle *handle,
    float x_m,
    float y_m,
    float z_m);
int32_t lt_map_block_grid_insert_rays_multi(
    LtMapBlockGridHandle *handle,
    const float *origins_xyz,
    const float *hits_xyz,
    size_t ray_count,
    float max_range_m,
    LtMapBlockGridStats *stats_out);
int32_t lt_map_block_grid_insert_rays_single(
    LtMapBlockGridHandle *handle,
    float origin_x_m,
    float origin_y_m,
    float origin_z_m,
    const float *hits_xyz,
    size_t ray_count,
    float max_range_m,
    LtMapBlockGridStats *stats_out);
int32_t lt_map_block_grid_clear_columns(
    LtMapBlockGridHandle *handle,
    const float *columns_xy,
    size_t column_count,
    float min_z_m,
    float max_z_m,
    size_t *cleared_out);
int32_t lt_map_block_grid_decay(
    LtMapBlockGridHandle *handle,
    float factor,
    size_t *pruned_out);
int32_t lt_map_block_grid_contains(
    const LtMapBlockGridHandle *handle,
    float x_m,
    float y_m,
    float z_m);
float lt_map_block_grid_occupancy_probability(
    const LtMapBlockGridHandle *handle,
    float x_m,
    float y_m,
    float z_m);
size_t lt_map_block_grid_cell_count(const LtMapBlockGridHandle *handle);
uint64_t lt_map_block_grid_generation(const LtMapBlockGridHandle *handle);
int32_t lt_map_block_grid_last_stats(
    const LtMapBlockGridHandle *handle,
    LtMapBlockGridStats *out);
LtMapBlockGridSnapshotHandle *lt_map_block_grid_snapshot(
    const LtMapBlockGridHandle *handle,
    const LtMapBlockGridRoi *roi);
int32_t lt_map_block_grid_snapshot_get(
    const LtMapBlockGridSnapshotHandle *handle,
    const char **frame_id_out,
    size_t *frame_id_len_out,
    int64_t *stamp_ns_out,
    float *cell_size_m_out,
    uint64_t *generation_out,
    size_t *count_out,
    const int32_t **ix_out,
    const int32_t **iy_out,
    const int32_t **iz_out,
    const float **cx_out,
    const float **cy_out,
    const float **cz_out,
    const float **prob_out,
    const uint16_t **hits_out,
    const uint16_t **misses_out);
void lt_map_block_grid_snapshot_destroy(LtMapBlockGridSnapshotHandle *handle);
LtMapBytesHandle *lt_map_block_grid_encode_binary(const LtMapBlockGridHandle *handle);
LtMapBlockGridHandle *lt_map_block_grid_decode_binary(
    const uint8_t *bytes,
    size_t len,
    const LtMapBlockGridConfig *limits);

/* ==========================================================================
 * 5. Live 3D Rolling Occupancy Grid
 * ========================================================================== */

typedef struct LtMapRollingChunkHandle LtMapRollingChunkHandle;
typedef struct LtMapRollingSnapshotHandle LtMapRollingSnapshotHandle;
typedef struct LtMapRollingInflatedHandle LtMapRollingInflatedHandle;
typedef struct LtMapRollingProject2DHandle LtMapRollingProject2DHandle;

typedef struct LtMapRollingOccConfig {
  int32_t size_x;
  int32_t size_y;
  int32_t size_z;
  int32_t roll_margin_x;
  int32_t roll_margin_y;
  int32_t roll_margin_z;
  double resolution_m;
  double max_ray_range_m;
  double hit_log_odds;
  double miss_log_odds;
  double min_log_odds;
  double max_log_odds;
  double occupied_probability;
  double inflation_radius_m;
  double inflation_z_up_m;
  double inflation_z_down_m;
  double ground_height_m;
  double local_update_range_x_m;
  double local_update_range_y_m;
  double local_update_range_z_m;
  int64_t decay_after_ns;
  double decay_factor;
  uint8_t auto_roll;
  uint8_t reject_out_of_order;
  uint8_t _pad[6];
} LtMapRollingOccConfig;

typedef struct LtMapCollisionHitBounds {
  uint32_t cell_index;
  uint32_t _pad;
  double min_x;
  double min_y;
  double min_z;
  double max_x;
  double max_y;
  double max_z;
} LtMapCollisionHitBounds;

typedef struct LtMapRollingOccUpdateStats {
  size_t input_points;
  size_t accepted_points;
  size_t rejected_points;
  size_t unique_rays;
  size_t free_updates;
  size_t hit_updates;
  size_t rolled_out_cells;
  size_t decayed_cells;
  uint64_t generation;
  uint8_t rolled;
  uint8_t _pad[7];
} LtMapRollingOccUpdateStats;

typedef struct LtMapRollingOccFrameParams {
  int64_t stamp_ns;
  int64_t decay_stamp_ns;
  double sensor_origin_x_m;
  double sensor_origin_y_m;
  double sensor_origin_z_m;
} LtMapRollingOccFrameParams;

typedef struct LtMapObservedFreeParams {
  double half_m;
  double min_bound_x;
  double min_bound_y;
  double min_bound_z;
  double max_bound_x;
  double max_bound_y;
  double max_bound_z;
  int64_t map_min_x;
  int64_t map_min_y;
  int64_t map_min_z;
  int32_t min_key_x;
  int32_t max_key_x;
  int32_t min_key_y;
  int32_t max_key_y;
  int32_t min_key_z;
  int32_t max_key_z;
} LtMapObservedFreeParams;

typedef struct LtMapGridMeta {
  int32_t rows;
  int32_t cols;
  double resolution;
  double origin_x;
  double origin_y;
} LtMapGridMeta;

int32_t lt_map_rolling_occ_validate_config(const LtMapRollingOccConfig *config);
LtMapRollingOccHandle *lt_map_rolling_occ_create(const LtMapRollingOccConfig *config);
void lt_map_rolling_occ_destroy(LtMapRollingOccHandle *handle);
int32_t lt_map_rolling_occ_reset(
    LtMapRollingOccHandle *handle,
    const char *frame_id,
    size_t frame_id_len,
    double center_x_m,
    double center_y_m,
    double center_z_m,
    int64_t stamp_ns);
LtMapRollingChunkHandle *lt_map_rolling_occ_roll_to_center(
    LtMapRollingOccHandle *handle,
    double center_x_m,
    double center_y_m,
    double center_z_m,
    int64_t stamp_ns);
int32_t lt_map_rolling_occ_update(
    LtMapRollingOccHandle *handle,
    const LtMapCloudView *cloud,
    const char *frame_id,
    size_t frame_id_len,
    const LtMapRollingOccFrameParams *params,
    LtMapRollingOccUpdateStats *stats_out);
int32_t lt_map_rolling_occ_decay(
    LtMapRollingOccHandle *handle,
    int64_t now_ns,
    size_t *changed_out);
uint8_t lt_map_rolling_occ_state_at(
    const LtMapRollingOccHandle *handle,
    double x_m,
    double y_m,
    double z_m);
double lt_map_rolling_occ_probability_at(
    const LtMapRollingOccHandle *handle,
    double x_m,
    double y_m,
    double z_m);
int32_t lt_map_rolling_occ_inflated_contains(
    const LtMapRollingOccHandle *handle,
    double x_m,
    double y_m,
    double z_m);
int32_t lt_map_rolling_occ_observed_free_params(
    const LtMapRollingOccHandle *handle,
    float voxel_size_m,
    LtMapObservedFreeParams *out);
int32_t lt_map_rolling_occ_is_center_free(
    const LtMapRollingOccHandle *handle,
    const LtMapObservedFreeParams *params,
    double x_m,
    double y_m,
    double z_m);
LtMapBytesHandle *lt_map_rolling_occ_observed_free_voxels(
    const LtMapRollingOccHandle *handle,
    const LtMapCloudView *centers,
    float voxel_size_m);
LtMapRollingSnapshotHandle *lt_map_rolling_occ_snapshot(const LtMapRollingOccHandle *handle);
int32_t lt_map_rolling_snapshot_get(
    const LtMapRollingSnapshotHandle *handle,
    const char **frame_id_out,
    size_t *frame_id_len_out,
    int64_t *stamp_ns_out,
    uint64_t *generation_out,
    double *resolution_m_out,
    int32_t size_xyz_out[3],
    double origin_xyz_out[3],
    size_t *cell_count_out,
    const uint8_t **state_out,
    const int16_t **log_odds_q8_out);
void lt_map_rolling_snapshot_destroy(LtMapRollingSnapshotHandle *handle);
LtMapRollingProject2DHandle *lt_map_rolling_occ_project_2d(
    const LtMapRollingOccHandle *handle,
    double min_z_m,
    double max_z_m);
int32_t lt_map_rolling_project_2d_get(
    const LtMapRollingProject2DHandle *handle,
    LtMapGridMeta *meta_out,
    const float **data_out,
    size_t *len_out);
void lt_map_rolling_project_2d_destroy(LtMapRollingProject2DHandle *handle);
LtMapRollingInflatedHandle *lt_map_rolling_occ_inflated_snapshot(
    const LtMapRollingOccHandle *handle);
int32_t lt_map_rolling_inflated_get(
    const LtMapRollingInflatedHandle *handle,
    const char **frame_id_out,
    size_t *frame_id_len_out,
    int64_t *stamp_ns_out,
    uint64_t *generation_out,
    double *resolution_m_out,
    int32_t size_xyz_out[3],
    double origin_xyz_out[3],
    size_t *occupied_cells_out,
    size_t *bitmap_bytes_out,
    const uint8_t **occupied_bits_out,
    const uint8_t **measured_bits_out,
    const uint8_t **known_free_bits_out,
    const LtMapCollisionHitBounds **hit_bounds_out,
    size_t *hit_bounds_len_out);
void lt_map_rolling_inflated_destroy(LtMapRollingInflatedHandle *handle);
LtMapRollingChunkHandle *lt_map_rolling_occ_observed_cells(
    const LtMapRollingOccHandle *handle);
LtMapRollingChunkHandle *lt_map_rolling_occ_last_rolled_out(
    const LtMapRollingOccHandle *handle);
int32_t lt_map_rolling_chunk_get(
    const LtMapRollingChunkHandle *handle,
    const char **frame_id_out,
    size_t *frame_id_len_out,
    int64_t *stamp_ns_out,
    uint64_t *generation_out,
    float *resolution_m_out,
    size_t *count_out,
    const float **cx_out,
    const float **cy_out,
    const float **cz_out,
    const int16_t **log_odds_q8_out,
    const uint16_t **hits_out,
    const uint16_t **misses_out,
    const uint8_t **state_out);
void lt_map_rolling_chunk_destroy(LtMapRollingChunkHandle *handle);
int32_t lt_map_rolling_occ_last_stats(
    const LtMapRollingOccHandle *handle,
    LtMapRollingOccUpdateStats *out);
int32_t lt_map_rolling_occ_config(
    const LtMapRollingOccHandle *handle,
    LtMapRollingOccConfig *out);
uint64_t lt_map_rolling_occ_generation(const LtMapRollingOccHandle *handle);

/* ==========================================================================
 * 6. Safe Binary / ASCII / LZF-Compressed PCD I/O & Filtering
 * ========================================================================== */

typedef struct LtMapPcdFilterOptions {
  double voxel_size;
  LtMapBounds bounds;
  uint8_t invert_bounds;
  uint8_t _pad[7];
} LtMapPcdFilterOptions;

typedef struct LtMapPcdPointsHandle LtMapPcdPointsHandle;

LtMapPcdPointsHandle *lt_map_pcd_load_file(const char *path_utf8, size_t path_len);
LtMapPcdPointsHandle *lt_map_pcd_load_sampled_file(
    const char *path_utf8,
    size_t path_len,
    uint64_t max_points);
LtMapPcdPointsHandle *lt_map_pcd_parse_bytes(const uint8_t *bytes, size_t len);
int32_t lt_map_pcd_validate_file(const char *path_utf8, size_t path_len);
int32_t lt_map_pcd_read_point_count_file(
    const char *path_utf8,
    size_t path_len,
    uint64_t *point_count_out);
int32_t lt_map_pcd_write_binary_file(
    const char *path_utf8,
    size_t path_len,
    const LtMapPointXyz *points,
    size_t point_count);
LtMapBytesHandle *lt_map_pcd_encode_binary(
    const LtMapPointXyz *points,
    size_t point_count);
LtMapPcdPointsHandle *lt_map_pcd_filter_points(
    const LtMapPointXyz *points,
    size_t point_count,
    const LtMapPcdFilterOptions *options);
const LtMapPointXyz *lt_map_pcd_points_data(const LtMapPcdPointsHandle *handle);
size_t lt_map_pcd_points_len(const LtMapPcdPointsHandle *handle);
uint64_t lt_map_pcd_points_total(const LtMapPcdPointsHandle *handle);
uint64_t lt_map_pcd_points_stride(const LtMapPcdPointsHandle *handle);
void lt_map_pcd_points_destroy(LtMapPcdPointsHandle *handle);

/* ==========================================================================
 * 7. 2D Grids, CRC32, NPZ/NPY Codecs, ESDF & Traversability Fusion
 * ========================================================================== */

typedef struct LtMapTraversabilityParams {
  float lethal;
  float inscribed;
  float max_slope_deg;
  float soft_slope_start_deg;
  float safe_distance;
  float proximity_cap;
} LtMapTraversabilityParams;

typedef struct LtMapOccupancyArtifactHandle LtMapOccupancyArtifactHandle;
typedef struct LtMapEsdfArtifactHandle LtMapEsdfArtifactHandle;

uint32_t lt_map_crc32(const uint8_t *data, size_t len);
LtMapOccupancyArtifactHandle *lt_map_decode_occupancy_npz(
    const uint8_t *bytes,
    size_t len);
int32_t lt_map_occupancy_artifact_get(
    const LtMapOccupancyArtifactHandle *handle,
    LtMapGridMeta *meta_out,
    const int8_t **grid_out,
    size_t *len_out);
void lt_map_occupancy_artifact_destroy(LtMapOccupancyArtifactHandle *handle);

LtMapEsdfArtifactHandle *lt_map_decode_esdf_npz(const uint8_t *bytes, size_t len);
LtMapEsdfArtifactHandle *lt_map_compute_esdf_from_occupancy(
    const int8_t *occupancy_i8,
    size_t len,
    const LtMapGridMeta *meta,
    float obstacle_threshold);
int32_t lt_map_esdf_artifact_get(
    const LtMapEsdfArtifactHandle *handle,
    LtMapGridMeta *meta_out,
    const float **distance_out,
    const float **grad_x_out,
    const float **grad_y_out,
    size_t *len_out,
    size_t *grad_x_len_out,
    size_t *grad_y_len_out);
void lt_map_esdf_artifact_destroy(LtMapEsdfArtifactHandle *handle);

LtMapBytesHandle *lt_map_encode_occupancy_npz(
    const int8_t *grid,
    size_t len,
    const LtMapGridMeta *meta);
LtMapBytesHandle *lt_map_encode_esdf_npz(
    const float *distance,
    const float *grad_x,
    const float *grad_y,
    size_t len,
    const LtMapGridMeta *meta);
LtMapBytesHandle *lt_map_encode_traversability_from_occ_esdf_npz(
    const int8_t *occupancy_i8,
    const float *esdf_distance,
    size_t len,
    const LtMapGridMeta *meta,
    const LtMapTraversabilityParams *params);
LtMapBytesHandle *lt_map_encode_pgm_p5(
    const int8_t *grid,
    int32_t rows,
    int32_t cols);

/* ==========================================================================
 * 8. Spatial Chunk Bucketing & LTCHNK01 Manifest Encoding
 * ========================================================================== */

typedef struct LtMapChunkTileMeta {
  int32_t cx;
  int32_t cy;
  uint32_t point_count;
  size_t byte_len;
} LtMapChunkTileMeta;

typedef struct LtMapSpatialChunkPlanHandle LtMapSpatialChunkPlanHandle;

LtMapSpatialChunkPlanHandle *lt_map_spatial_chunks_plan_create(
    const LtMapPointXyz *points,
    size_t point_count,
    float chunk_size_m,
    size_t min_points_for_chunking,
    uint64_t pcd_size_bytes,
    int64_t pcd_mtime_ns);
int32_t lt_map_spatial_chunks_plan_summary(
    const LtMapSpatialChunkPlanHandle *handle,
    size_t *finite_points_out,
    uint8_t *should_write_out,
    size_t *tile_count_out,
    const uint8_t **manifest_data_out,
    size_t *manifest_len_out);
int32_t lt_map_spatial_chunks_plan_tile(
    const LtMapSpatialChunkPlanHandle *handle,
    size_t index,
    LtMapChunkTileMeta *meta_out,
    const uint8_t **bytes_out);
void lt_map_spatial_chunks_plan_destroy(LtMapSpatialChunkPlanHandle *handle);

/* ==========================================================================
 * 9. 3D -> 2D Exploration Grid Projection & Obstacle Inflation (ABI v2)
 * ========================================================================== */

typedef struct LtMapExplorationProjectionConfig {
  float robot_z_m;
  float obstacle_min_z_m;
  float obstacle_max_z_m;
  float inflation_radius_m;
} LtMapExplorationProjectionConfig;

typedef struct LtMapRollingSnapshotView {
  double resolution_m;
  int32_t size_x;
  int32_t size_y;
  int32_t size_z;
  uint32_t _pad;
  double origin_x_m;
  double origin_y_m;
  double origin_z_m;
  const uint8_t *state;
  size_t state_len;
} LtMapRollingSnapshotView;

typedef struct LtMapExplorationGridSummary {
  LtMapGridMeta meta;
  size_t free_cells;
  size_t occupied_cells;
  size_t unknown_cells;
} LtMapExplorationGridSummary;

int32_t lt_map_project_exploration_grid(
    const LtMapRollingSnapshotView *snapshot,
    const LtMapExplorationProjectionConfig *config,
    float *grid_data_out,
    uint8_t *observed_out,
    size_t out_len,
    LtMapExplorationGridSummary *summary_out);

/* ==========================================================================
 * 10. Point-Cloud Edit Operations (KD-Tree, Voxel, SOR, Radius, DBSCAN, RANSAC)
 * ========================================================================== */

#define LT_MAP_EDIT_UNKNOWN       0u
#define LT_MAP_EDIT_DELETE_INSIDE 1u
#define LT_MAP_EDIT_KEEP_INSIDE   2u
#define LT_MAP_EDIT_VOXEL         3u
#define LT_MAP_EDIT_STATISTICAL   4u
#define LT_MAP_EDIT_RADIUS        5u
#define LT_MAP_EDIT_CLUSTERS      6u
#define LT_MAP_EDIT_PLANE_CROP    7u
#define LT_MAP_EDIT_ADD_PLANE     8u

#define LT_MAP_EDIT_AXIS_X       0u
#define LT_MAP_EDIT_AXIS_Y       1u
#define LT_MAP_EDIT_AXIS_Z       2u
#define LT_MAP_EDIT_AXIS_INVALID 255u

typedef struct LtMapEditOperation {
  uint32_t kind;
  uint32_t axis;
  LtMapBounds bounds;
  double voxel_size;
  int32_t neighbors;
  int32_t min_points;
  int32_t min_cluster_points;
  int32_t _pad;
  double std_ratio;
  double radius;
  double distance_threshold;
  double margin;
  double offset;
  double spacing;
} LtMapEditOperation;

typedef struct LtMapEditResultHandle LtMapEditResultHandle;

int32_t lt_map_edit_validate(
    const LtMapEditOperation *ops,
    size_t op_count);
LtMapEditResultHandle *lt_map_edit_select(
    const LtMapPointXyz *points,
    size_t point_count,
    const LtMapEditOperation *ops,
    size_t op_count);
LtMapEditResultHandle *lt_map_edit_apply(
    const LtMapPointXyz *points,
    size_t point_count,
    const LtMapEditOperation *ops,
    size_t op_count);
const size_t *lt_map_edit_result_selected_data(const LtMapEditResultHandle *handle);
size_t lt_map_edit_result_selected_len(const LtMapEditResultHandle *handle);
const LtMapPointXyz *lt_map_edit_result_appended_data(const LtMapEditResultHandle *handle);
size_t lt_map_edit_result_appended_len(const LtMapEditResultHandle *handle);
void lt_map_edit_result_destroy(LtMapEditResultHandle *handle);

#ifdef __cplusplus
}
#endif

#include "lingtu_map_core_dufo.h"
#include "lingtu_map_core_semantic_occ.h"
#include "lingtu_map_core_surface.h"

#endif /* LINGTU_MAP_CORE_H_ */
