#ifndef LINGTU_MAP_CORE_SURFACE_H_
#define LINGTU_MAP_CORE_SURFACE_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct LtMapPointXyz;
struct LtMapBytesHandle;

typedef struct LtMapSurfaceIndexHandle LtMapSurfaceIndexHandle;
typedef struct LtMapSurfaceCellVecHandle LtMapSurfaceCellVecHandle;

typedef struct LtMapSurfaceCell {
  int32_t x;
  int32_t y;
  int32_t z;
} LtMapSurfaceCell;

typedef struct LtMapSurfaceVoxelSpan {
  int32_t x0;
  int32_t y0;
  int32_t z0;
  int32_t span;
} LtMapSurfaceVoxelSpan;

typedef struct LtMapSurfaceBuildOptions {
  double resolution;
  double headroom;
  double radius;
  double max_hole_area_m2;
  double max_slope;
} LtMapSurfaceBuildOptions;

typedef struct LtMapSurfaceStats {
  size_t observed_surfaces;
  size_t inferred_surfaces;
  size_t bounded_holes;
  size_t filled_holes;
  size_t free_rejected;
  double resolution;
} LtMapSurfaceStats;

typedef struct LtMapSurfacePreviewOptions {
  double headroom_m;
  double radius_m;
  double max_hole_area_m2;
  double max_slope;
  int64_t content_epoch;
  size_t max_points;
} LtMapSurfacePreviewOptions;

size_t lt_map_surface_cell_size(void);
size_t lt_map_surface_voxel_span_size(void);
size_t lt_map_surface_build_options_size(void);
size_t lt_map_surface_stats_size(void);
size_t lt_map_surface_preview_options_size(void);

LtMapSurfaceIndexHandle *lt_map_surface_build_from_points(
    const struct LtMapPointXyz *points,
    size_t point_count,
    const LtMapSurfaceBuildOptions *options);

LtMapSurfaceIndexHandle *lt_map_surface_build_from_voxels(
    const LtMapSurfaceVoxelSpan *occupied_spans,
    size_t occupied_span_count,
    const LtMapSurfaceVoxelSpan *free_spans,
    size_t free_span_count,
    const LtMapSurfaceBuildOptions *options);

void lt_map_surface_destroy(LtMapSurfaceIndexHandle *handle);

int32_t lt_map_surface_stats(
    const LtMapSurfaceIndexHandle *handle,
    LtMapSurfaceStats *out);

int32_t lt_map_surface_below(
    const LtMapSurfaceIndexHandle *handle,
    int32_t x,
    int32_t y,
    int32_t z,
    int32_t *z_out);

int32_t lt_map_surface_occupied(
    const LtMapSurfaceIndexHandle *handle,
    int32_t x,
    int32_t y,
    int32_t min_z,
    int32_t max_z);

int32_t lt_map_surface_inferred(
    const LtMapSurfaceIndexHandle *handle,
    int32_t x,
    int32_t y,
    int32_t min_z,
    int32_t max_z);

int32_t lt_map_surface_region_occupied(
    const LtMapSurfaceIndexHandle *handle,
    int32_t min_x,
    int32_t min_y,
    int32_t max_x,
    int32_t max_y,
    int32_t min_z,
    int32_t max_z);

int32_t lt_map_surface_height(
    const LtMapSurfaceIndexHandle *handle,
    const double expected_xyz[3],
    double tolerance,
    double *height_out);

LtMapSurfaceCellVecHandle *lt_map_surface_surfaces(
    const LtMapSurfaceIndexHandle *handle,
    double headroom);

LtMapSurfaceCellVecHandle *lt_map_surface_inferred_points(
    const LtMapSurfaceIndexHandle *handle);

const LtMapSurfaceCell *lt_map_surface_cell_vec_data(
    const LtMapSurfaceCellVecHandle *handle);

size_t lt_map_surface_cell_vec_len(
    const LtMapSurfaceCellVecHandle *handle);

void lt_map_surface_cell_vec_destroy(
    LtMapSurfaceCellVecHandle *handle);

struct LtMapBytesHandle *lt_map_surface_encode_binary(
    const LtMapSurfaceIndexHandle *handle);

LtMapSurfaceIndexHandle *lt_map_surface_decode_binary(
    const uint8_t *bytes,
    size_t len);

struct LtMapBytesHandle *lt_map_surface_preview_json(
    const LtMapSurfaceIndexHandle *handle,
    const char *map_id,
    size_t map_id_len,
    const char *source,
    size_t source_len,
    const char *frame_id,
    size_t frame_id_len,
    const LtMapSurfacePreviewOptions *options);

#ifdef __cplusplus
}
#endif

#endif /* LINGTU_MAP_CORE_SURFACE_H_ */
