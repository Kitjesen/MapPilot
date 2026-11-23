#ifndef LINGTU_NAV_CORE_H_
#define LINGTU_NAV_CORE_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct LtLocalMapHandle LtLocalMapHandle;

typedef struct LtLocalMapConfig {
  double resolution_m;
  int32_t size_x;
  int32_t size_y;
  int32_t size_z;
  double max_ray_range_m;
  double min_range_m;
  double inflation_radius_m;
  /* Signed vertical inflation bounds relative to an occupied voxel z_occ.
   * Ground-hugging mode (z_query = ground_z):
   *   inflate_z_min_m = -body_height_m    (e.g. -0.80)
   *   inflate_z_max_m = -step_clearance_m (e.g. -0.20)
   * Body-center mode (z_query = body_z):
   *   inflate_z_min_m = -clearance_above_m (e.g. -0.35)
   *   inflate_z_max_m = +clearance_below_m (e.g. +0.25)
   */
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

/* Clears occupied voxels inside each world-frame AABB before ingesting the
 * current scan (used to remove vacated dynamic-cluster sky ghosts without
 * decaying unseen static obstacles). Returns 0 on success, -1 on invalid args.
 */
int32_t lt_local_map_clear_boxes(
    LtLocalMapHandle *handle,
    const LtClearBox *boxes,
    size_t box_count);

/* Copies per-cell hit bounds for all currently occupied cells into `out`.
 * Returns the number of entries written, or -1 on invalid arguments / -2 if cap < count.
 */
int64_t lt_local_map_copy_hit_bounds(
    const LtLocalMapHandle *handle,
    LtHitBounds *out,
    size_t cap);

/* Updates the 3D rolling occupancy grid from an interleaved [x, y, z, h]
 * point cloud in map frame (length = point_count * 4) and packs any non-null
 * output bitmaps in logical LSB-first layout:
 *   linear = (z * size_y + y) * size_x + x.
 * Returns 0 on success, negative on invalid arguments or undersized buffers.
 */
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

#ifdef __cplusplus
}
#endif

#endif  // LINGTU_NAV_CORE_H_
