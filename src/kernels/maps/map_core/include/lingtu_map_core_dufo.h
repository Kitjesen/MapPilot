#ifndef LINGTU_MAP_CORE_DUFO_H_
#define LINGTU_MAP_CORE_DUFO_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * DUFOMap Dynamic-Point Cleaning Kernel (`prune`)
 * ========================================================================== */

typedef struct LtMapDufoPointXyzi {
  float x;
  float y;
  float z;
  float intensity;
} LtMapDufoPointXyzi;

typedef struct LtMapDufoPose {
  double tx;
  double ty;
  double tz;
  double qw;
  double qx;
  double qy;
  double qz;
} LtMapDufoPose;

typedef struct LtMapDufoConfig {
  double resolution_m;
  float max_range_m;
  float min_range_m;
  float inflate_hits_dist_m;
  uint32_t inflate_unknown;
  uint32_t num_threads;
  uint8_t inflate_unknown_compensation;
  uint8_t ray_passthrough_hits;
  uint8_t _pad[2];
} LtMapDufoConfig;

typedef struct LtMapDufoCleanOptions {
  const char *map_dir;
  size_t map_dir_len;
  const char *output_clean_pcd;
  size_t output_clean_pcd_len;
  const char *output_removed_pcd;
  size_t output_removed_pcd_len;
  double voxel_size_m;
  double max_range_m;
  double keyframe_step_m;
  float sensor_origin[3];
  uint8_t has_sensor_origin;
  uint8_t overwrite;
  uint8_t apply_to_map;
  uint8_t dry_run;
  uint32_t num_threads;
  uint32_t _pad;
} LtMapDufoCleanOptions;

typedef struct LtMapDufoSaveOptions {
  const char *map_pcd;
  size_t map_pcd_len;
  const char *clean_pcd;
  size_t clean_pcd_len;
  const char *removed_pcd;
  size_t removed_pcd_len;
  const char *backup_pcd;
  size_t backup_pcd_len;
  const char *tmp_map_pcd;
  size_t tmp_map_pcd_len;
  uint8_t overwrite;
  uint8_t apply_to_map;
  uint8_t _pad[6];
} LtMapDufoSaveOptions;

typedef struct LtMapDufoCleanStats {
  uint8_t success;
  uint8_t dry_run;
  uint8_t applied;
  uint8_t _pad[5];
  uint64_t unmatched_patch_count;
  uint64_t patch_count;
  uint64_t pose_count;
  uint64_t source_points;
  uint64_t kept_points;
  uint64_t removed_points;
} LtMapDufoCleanStats;

typedef struct LtMapDufoHandle LtMapDufoHandle;
typedef struct LtMapDufoPcdHandle LtMapDufoPcdHandle;
typedef struct LtMapDufoCleanResultHandle LtMapDufoCleanResultHandle;

/* Struct size probes */
size_t lt_map_dufo_point_xyzi_size(void);
size_t lt_map_dufo_pose_size(void);
size_t lt_map_dufo_config_size(void);
size_t lt_map_dufo_clean_options_size(void);
size_t lt_map_dufo_save_options_size(void);
size_t lt_map_dufo_clean_stats_size(void);

/* Coordinate-to-key / key-to-coordinate conversion */
int32_t lt_map_dufo_to_key(
    double resolution_m,
    float x,
    float y,
    float z,
    uint32_t out_key[3]);

int32_t lt_map_dufo_to_coord(
    double resolution_m,
    uint32_t kx,
    uint32_t ky,
    uint32_t kz,
    float out_xyz[3]);

/* Streaming DUFOMap accumulator */
LtMapDufoHandle *lt_map_dufo_create(const LtMapDufoConfig *config);
void lt_map_dufo_destroy(LtMapDufoHandle *handle);
int32_t lt_map_dufo_reset(LtMapDufoHandle *handle);

int32_t lt_map_dufo_observe(
    LtMapDufoHandle *handle,
    const LtMapDufoPointXyzi *scan,
    size_t scan_len,
    const LtMapDufoPose *pose,
    const float sensor_origin[3]);

int32_t lt_map_dufo_seen_free(
    const LtMapDufoHandle *handle,
    float x,
    float y,
    float z);

int32_t lt_map_dufo_remove_mask(
    const LtMapDufoHandle *handle,
    const LtMapDufoPointXyzi *source,
    size_t source_len,
    uint8_t *mask_out,
    size_t mask_len);

/* Field-preserving PCD I/O (ASCII, binary, LZF binary_compressed) */
LtMapDufoPcdHandle *lt_map_dufo_read_pcd(const char *path_utf8, size_t path_len);
const LtMapDufoPointXyzi *lt_map_dufo_pcd_data(const LtMapDufoPcdHandle *handle);
size_t lt_map_dufo_pcd_len(const LtMapDufoPcdHandle *handle);
void lt_map_dufo_pcd_destroy(LtMapDufoPcdHandle *handle);

int32_t lt_map_dufo_write_pcd(
    const char *path_utf8,
    size_t path_len,
    const LtMapDufoPointXyzi *points,
    size_t point_count);

int32_t lt_map_dufo_partition_pcd(
    const char *source_utf8,
    size_t source_len,
    const char *clean_utf8,
    size_t clean_len,
    const char *removed_utf8,
    size_t removed_len,
    const uint8_t *remove_mask,
    size_t mask_len);

/* Transactional save & end-to-end saved-map cleaner */
LtMapDufoCleanResultHandle *lt_map_dufo_write_cleaned_map(
    const LtMapDufoSaveOptions *options,
    const uint8_t *remove_mask,
    size_t mask_len);

LtMapDufoCleanResultHandle *lt_map_dufo_clean_static_map(
    const LtMapDufoCleanOptions *options);

int32_t lt_map_dufo_clean_result_get(
    const LtMapDufoCleanResultHandle *handle,
    LtMapDufoCleanStats *stats_out,
    const char **reason_out,
    size_t *reason_len_out,
    const char **message_out,
    size_t *message_len_out,
    const char **clean_pcd_out,
    size_t *clean_pcd_len_out,
    const char **removed_pcd_out,
    size_t *removed_pcd_len_out,
    const char **backup_pcd_out,
    size_t *backup_pcd_len_out);

int32_t lt_map_dufo_clean_result_json(
    const LtMapDufoCleanResultHandle *handle,
    const char **json_out,
    size_t *json_len_out);

void lt_map_dufo_clean_result_destroy(LtMapDufoCleanResultHandle *handle);

#ifdef __cplusplus
}
#endif

#endif /* LINGTU_MAP_CORE_DUFO_H_ */
