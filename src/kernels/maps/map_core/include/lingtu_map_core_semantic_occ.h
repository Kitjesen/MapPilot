#ifndef LINGTU_MAP_CORE_SEMANTIC_OCC_H_
#define LINGTU_MAP_CORE_SEMANTIC_OCC_H_

#include <stddef.h>
#include <stdint.h>

#ifndef LINGTU_MAP_CORE_H_
#include "lingtu_map_core.h"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * Semantic Occupancy Voxel Fusion Layer
 * ========================================================================== */

#define LT_MAP_SEM_OCC_ANY_GENERATION UINT64_MAX

typedef struct LtMapSemOccHandle LtMapSemOccHandle;
typedef struct LtMapSemOccChunkHandle LtMapSemOccChunkHandle;
typedef struct LtMapSemOccMetadataHandle LtMapSemOccMetadataHandle;

typedef struct LtMapSemOccConfig {
  float voxel_size_m;
  float max_range_m;
  float min_z_m;
  float max_z_m;
  float hit_log_odds;
  float miss_log_odds;
  float min_log_odds;
  float max_log_odds;
  float occupied_probability;
  uint8_t raycast_free_space;
  uint8_t _pad0;
  uint16_t unknown_label;
  size_t max_rays_per_update;
  size_t max_ray_voxels_per_ray;
  size_t max_voxels;
  size_t max_query_voxel_checks;
  size_t max_query_results;
} LtMapSemOccConfig;

typedef struct LtMapSemOccVoxel {
  int32_t index_x;
  int32_t index_y;
  int32_t index_z;
  float center_x_m;
  float center_y_m;
  float center_z_m;
  float occupancy_probability;
  uint32_t hit_count;
  uint32_t miss_count;
  uint32_t point_count;
  float mean_x_m;
  float mean_y_m;
  float mean_z_m;
  float covariance_xx;
  float covariance_xy;
  float covariance_xz;
  float covariance_yy;
  float covariance_yz;
  float covariance_zz;
  float semantic_confidence;
  uint16_t dominant_label;
  uint8_t occupied;
  uint8_t _pad;
} LtMapSemOccVoxel;

typedef struct LtMapSemOccUpdateStats {
  size_t input_points;
  size_t accepted_points;
  size_t hit_voxels;
  size_t rays_traced;
  size_t truncated_rays;
  size_t free_voxel_updates;
  size_t pruned_voxels;
  size_t total_voxels;
  uint64_t generation_before;
  uint64_t generation_after;
  uint8_t replaced_full_map;
  uint8_t applied;
  uint8_t duplicate_sequence;
  uint8_t stale_sequence;
  uint8_t _pad[4];
} LtMapSemOccUpdateStats;

typedef struct LtMapSemOccObservationMeta {
  const char *cloud_frame_id;
  size_t cloud_frame_id_len;
  const uint16_t *labels;
  size_t labels_len;
  const char *label_frame_id;
  size_t label_frame_id_len;
  const char *taxonomy;
  size_t taxonomy_len;
  int64_t cloud_stamp_ns;
  int64_t label_stamp_ns;
  double sensor_origin_x_m;
  double sensor_origin_y_m;
  double sensor_origin_z_m;
  uint64_t sequence;
  uint64_t expected_generation;
  uint32_t taxonomy_version;
  uint8_t full_map;
  uint8_t _pad[3];
} LtMapSemOccObservationMeta;

typedef struct LtMapSemOccChunkView {
  uint64_t generation;
  size_t offset;
  size_t total_voxels;
  size_t count;
  float voxel_size_m;
  uint32_t taxonomy_version;
  uint8_t complete;
  uint8_t _pad[7];
  const char *frame_id;
  size_t frame_id_len;
  const char *taxonomy;
  size_t taxonomy_len;
  const int32_t *index_x;
  const int32_t *index_y;
  const int32_t *index_z;
  const float *center_x_m;
  const float *center_y_m;
  const float *center_z_m;
  const float *occupancy_probability;
  const uint32_t *hit_count;
  const uint32_t *miss_count;
  const uint32_t *point_count;
  const float *mean_x_m;
  const float *mean_y_m;
  const float *mean_z_m;
  const float *covariance_xx;
  const float *covariance_xy;
  const float *covariance_xz;
  const float *covariance_yy;
  const float *covariance_yz;
  const float *covariance_zz;
  const uint16_t *dominant_label;
  const float *semantic_confidence;
} LtMapSemOccChunkView;

typedef struct LtMapSemOccMetadataView {
  uint64_t generation;
  size_t voxel_count;
  float voxel_size_m;
  uint32_t taxonomy_version;
  const char *frame_id;
  size_t frame_id_len;
  const char *taxonomy;
  size_t taxonomy_len;
} LtMapSemOccMetadataView;

size_t lt_map_sem_occ_config_size(void);
size_t lt_map_sem_occ_voxel_size(void);
size_t lt_map_sem_occ_update_stats_size(void);
size_t lt_map_sem_occ_observation_meta_size(void);
size_t lt_map_sem_occ_chunk_view_size(void);
size_t lt_map_sem_occ_metadata_view_size(void);

LtMapSemOccHandle *lt_map_sem_occ_create(const LtMapSemOccConfig *config);
void lt_map_sem_occ_destroy(LtMapSemOccHandle *handle);
int32_t lt_map_sem_occ_reset(LtMapSemOccHandle *handle);
int32_t lt_map_sem_occ_update(
    LtMapSemOccHandle *handle,
    const LtMapCloudView *cloud,
    const LtMapSemOccObservationMeta *meta,
    LtMapSemOccUpdateStats *stats_out);
int32_t lt_map_sem_occ_replace(
    LtMapSemOccHandle *handle,
    const LtMapSemOccChunkView *chunk,
    uint64_t expected_generation,
    LtMapSemOccUpdateStats *stats_out);

int32_t lt_map_sem_occ_lookup(
    const LtMapSemOccHandle *handle,
    float x_m,
    float y_m,
    float z_m,
    uint8_t *found_out,
    LtMapSemOccVoxel *voxel_out);
LtMapSemOccChunkHandle *lt_map_sem_occ_query_radius_chunk(
    const LtMapSemOccHandle *handle,
    float center_x_m,
    float center_y_m,
    float center_z_m,
    float radius_m,
    float min_occupancy_probability);
LtMapSemOccChunkHandle *lt_map_sem_occ_snapshot_chunk(
    const LtMapSemOccHandle *handle,
    size_t offset,
    size_t limit,
    float min_occupancy_probability);
int32_t lt_map_sem_occ_chunk_get(
    const LtMapSemOccChunkHandle *handle,
    LtMapSemOccChunkView *out);
void lt_map_sem_occ_chunk_destroy(LtMapSemOccChunkHandle *handle);

LtMapSemOccMetadataHandle *lt_map_sem_occ_metadata(const LtMapSemOccHandle *handle);
int32_t lt_map_sem_occ_metadata_get(
    const LtMapSemOccMetadataHandle *handle,
    LtMapSemOccMetadataView *out);
void lt_map_sem_occ_metadata_destroy(LtMapSemOccMetadataHandle *handle);

uint64_t lt_map_sem_occ_generation(const LtMapSemOccHandle *handle);
size_t lt_map_sem_occ_voxel_count(const LtMapSemOccHandle *handle);
int32_t lt_map_sem_occ_last_stats(
    const LtMapSemOccHandle *handle,
    LtMapSemOccUpdateStats *out);

#ifdef __cplusplus
}
#endif

#endif /* LINGTU_MAP_CORE_SEMANTIC_OCC_H_ */
