#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct LtMlsCell {
  int32_t x;
  int32_t y;
  int32_t z;
} LtMlsCell;

typedef struct LtMlsConfig {
  int32_t clearance_cells;
  uint32_t closing_passes;
  // Exact closing radius in map cells. Zero keeps the legacy integer radius.
  float closing_radius_cells;
} LtMlsConfig;

typedef struct LtMlsGraphConfig {
  int32_t node_spacing_cells;
  int32_t max_link_cells;
  int32_t wall_clearance_cells;
  int32_t wall_buffer_cells;
  float wall_buffer_weight;
  float step_penalty_weight;
  float max_slope;
  int32_t max_step_cells;
  int32_t horizontal_hop_cells;
} LtMlsGraphConfig;

typedef struct LtMlsGraphNode {
  uint32_t id;
  int32_t x;
  int32_t y;
  int32_t z;
} LtMlsGraphNode;

typedef struct LtMlsGraphEdge {
  // Stable for the lifetime of the endpoint node IDs. The smaller endpoint
  // occupies the high 32 bits, so an undirected edge has one identity.
  uint64_t id;
  uint32_t from;
  uint32_t to;
  float cost;
  uint64_t corridor_offset;
  uint64_t corridor_len;
} LtMlsGraphEdge;

typedef struct LtMlsGraphOutput {
  LtMlsGraphNode* nodes_ptr;
  uint64_t nodes_len;
  uint64_t nodes_cap;
  LtMlsGraphEdge* edges_ptr;
  uint64_t edges_len;
  uint64_t edges_cap;
  LtMlsCell* corridor_ptr;
  uint64_t corridor_len;
  uint64_t corridor_cap;
} LtMlsGraphOutput;

typedef struct LtMlsGraphSummary {
  uint64_t node_count;
  uint64_t edge_count;
  uint64_t component_count;
  uint64_t corridor_cells;
  uint64_t max_corridor_cells;
} LtMlsGraphSummary;

typedef struct LtMlsArtifact LtMlsArtifact;

typedef struct LtMlsArtifactSummary {
  uint64_t revision;
  uint64_t observed_surface_count;
  uint64_t inferred_surface_count;
  uint64_t node_count;
  uint64_t edge_count;
  uint64_t component_count;
} LtMlsArtifactSummary;

typedef struct LtMlsRegion {
  int32_t min_x;
  int32_t max_x;
  int32_t min_y;
  int32_t max_y;
  int32_t min_z;
  int32_t max_z;
} LtMlsRegion;

typedef struct LtMlsUpdateReport {
  uint64_t revision;
  uint64_t surface_cells_rebuilt;
  uint64_t affected_nodes;
  uint64_t affected_edges;
  uint64_t preserved_nodes;
  uint64_t preserved_edges;
  uint64_t reused_nodes;
  uint64_t new_nodes;
  uint64_t removed_nodes;
  uint64_t reused_edges;
  uint64_t rebuilt_edges;
  uint8_t route_replan_required;
  uint8_t graph_rebuilt_globally;
} LtMlsUpdateReport;

typedef struct LtMlsPoint {
  double x;
  double y;
  double z;
} LtMlsPoint;

typedef struct LtMlsMetricRegion {
  LtMlsPoint min;
  LtMlsPoint max;
} LtMlsMetricRegion;

typedef struct LtMlsPose {
  LtMlsPoint point;
  double yaw;
  uint8_t has_yaw;
} LtMlsPose;

typedef struct LtMlsPoseBuffer {
  LtMlsPose* ptr;
  uint64_t len;
  uint64_t cap;
  uint32_t failure_stage;
  int32_t failure_segment;
  LtMlsCell failure_cell;
} LtMlsPoseBuffer;

enum {
  LT_MLS_QUERY_NONE = 0,
  LT_MLS_QUERY_GOAL_ATTACH = 1,
  LT_MLS_QUERY_START_ATTACH = 2,
  LT_MLS_QUERY_ENDPOINT_ATTACH = 3,
  LT_MLS_QUERY_EDGE_SEARCH = 4,
  LT_MLS_QUERY_ROUTE_GEOMETRY = 5,
  LT_MLS_QUERY_BUDGET = 6,
  LT_MLS_QUERY_CANCELLED = 7
};

typedef struct LtMlsMetricConfig {
  double resolution;
  double robot_radius;
  double below;
  double above;
  double support_height;
  double support_tolerance;
  double max_step;
  double max_slope;
  LtMlsPoint min;
  LtMlsPoint max;
  int32_t support_depth_cells;
  int32_t support_patch_radius_cells;
  int32_t support_patch_min_samples;
  uint8_t ground_support;
  uint8_t direct_support_only;
  uint8_t actual_start;
  double body_offset;
  LtMlsPose start;
  uint8_t start_exemption;
  double goal_tolerance;
  double goal_xy_tolerance;
  double goal_z_tolerance;
  uint8_t skip_body_collision;
} LtMlsMetricConfig;

typedef int32_t (*LtMlsCancelCheck)(void* context);
typedef struct LtMlsGeometry {
  LtMlsMetricConfig config;
  const LtMlsMetricRegion* regions;
  uint64_t regions_len;
  const LtMlsCell* preblocked;
  uint64_t preblocked_len;
  LtMlsCancelCheck cancel;
  void* context;
} LtMlsGeometry;

typedef struct LtMlsGroundConfig {
  double resolution;
  double robot_radius;
  double body_height;
  double max_step;
  double max_slope;
  // Vertical tolerance for snapping start/goal to a floor surface. Zero uses max(max_step, resolution).
  double z_tolerance;
  int32_t max_snap_cells;
  int32_t max_iterations;
  // Nonzero runs built-in ground-hugging string-pulling smoothing.
  uint8_t smooth;
} LtMlsGroundConfig;

typedef struct LtMlsSliceConfig {
  int32_t min_x;
  int32_t min_y;
  int32_t ref_z_cell;
  int32_t low_z;
  int32_t high_z;
  int32_t rows;
  int32_t cols;
  double resolution;
  double robot_radius;
  double expected_ground;
  double support_tolerance;
  uint8_t ground_support;
  uint8_t body_collision;
} LtMlsSliceConfig;

typedef struct LtMlsBuffer {
  LtMlsCell* ptr;
  uint64_t len;
  uint64_t cap;
} LtMlsBuffer;

typedef struct LtMlsCacheMeta {
  const char* map_id;
  int64_t content_epoch;
  const char* frame_id;
  uint64_t source_file_size;
  int64_t source_mtime_ns;
  const double* profile;
  uint64_t profile_len;
} LtMlsCacheMeta;

#define LT_MLS_ABI_VERSION 14U

enum {
  LT_MLS_ENDPOINT_FAIL_NONE = 0,
  LT_MLS_ENDPOINT_FAIL_START_SNAP = 1,
  LT_MLS_ENDPOINT_FAIL_GOAL_SNAP = 2
};

enum {
  LT_MLS_TRAV_FAIL_NONE = 0,
  LT_MLS_TRAV_FAIL_OUTSIDE_BOUNDS = 1,
  LT_MLS_TRAV_FAIL_UNKNOWN_SPACE = 2,
  LT_MLS_TRAV_FAIL_GROUND_SUPPORT = 3,
  LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BELOW = 4,
  LT_MLS_TRAV_FAIL_EXTERNAL_PREBLOCKED_BODY = 5,
  LT_MLS_TRAV_FAIL_OCCUPIED_BODY = 6
};

enum {
  LT_MLS_OUTCOME_NOT_STARTED = 0,
  LT_MLS_OUTCOME_FOUND = 1,
  LT_MLS_OUTCOME_EXHAUSTED = 2,
  LT_MLS_OUTCOME_ITERATION_LIMIT = 3,
  LT_MLS_OUTCOME_CANCELLED = 4
};

enum {
  LT_MLS_SLICE_OK = 0,
  LT_MLS_SLICE_NOT_READY = 1,
  LT_MLS_SLICE_GRID_LIMIT = 2,
  LT_MLS_SLICE_CANCELLED = 3
};

typedef struct LtMlsExternalBlockedRegion {
  LtMlsPoint center;
  double radius_xy_m;
  double min_z;
  double max_z;
} LtMlsExternalBlockedRegion;

typedef struct LtMlsPlannerConfig {
  double surface_closing_radius_m;
  double search_resolution_m;
  double robot_radius;
  double body_offset_m;
  double body_clearance_below_m;
  double body_clearance_above_m;
  double terminal_goal_tolerance_m;
  double terminal_goal_xy_tolerance_m;
  double terminal_goal_z_tolerance_m;
  double support_height_m;
  double support_height_tolerance_m;
  double preblocked_costmap_weight;
  double floor_change_penalty;
  double max_step_height;
  double max_slope;
  double same_floor_z_tolerance;
  double obstacle_clearance_weight;
  int32_t max_iterations;
  int32_t snap_search_radius_cells;
  int32_t support_depth_cells;
  int32_t support_patch_radius_cells;
  int32_t support_patch_min_samples;
  int32_t preblocked_costmap_radius_cells;
  int32_t obstacle_clearance_radius_cells;
  int32_t _reserved;
  uint8_t body_collision;
  uint8_t ground_support;
  uint8_t direct_support_only;
  uint8_t enable_preblocked_costmap;
  uint8_t lowest_traversable_only;
  uint8_t same_floor_preference;
  uint8_t _pad[2];
} LtMlsPlannerConfig;

typedef struct LtMlsPlanMeta {
  uint32_t outcome;
  uint32_t endpoint_failure;
  uint32_t start_failure;
  uint32_t failure_stage;
  int32_t failure_segment;
  LtMlsCell failure_cell;
  uint8_t start_raw_outside_bounds;
  uint8_t goal_raw_outside_bounds;
  uint8_t start_snapped;
  uint8_t goal_snapped;
  uint8_t used_surface_graph;
  uint8_t used_rust_graph;
  uint8_t _pad[2];
} LtMlsPlanMeta;

typedef struct LtMlsSliceOutput {
  uint8_t* ptr;
  uint64_t len;
  uint64_t cap;
  LtMlsPoint origin;
  double resolution;
  int32_t rows;
  int32_t cols;
  uint32_t status;
  uint32_t _pad;
} LtMlsSliceOutput;

typedef int32_t (*LtMlsEdgeCheckFn)(LtMlsPose a, LtMlsPose b, void* context);
typedef int32_t (*LtMlsBodyHeightFn)(LtMlsPose point, double* out_z, void* context);
typedef double (*LtMlsEdgeCostFn)(LtMlsPose a, LtMlsPose b, void* context);

typedef struct LtMlsSmoothCallbacks {
  LtMlsEdgeCheckFn valid;
  LtMlsBodyHeightFn height;
  LtMlsEdgeCostFn cost;
  LtMlsCancelCheck cancel;
  void* context;
} LtMlsSmoothCallbacks;

uint32_t lt_mls_abi_version(void);
uint64_t lt_mls_config_size(void);
uint64_t lt_mls_graph_config_size(void);
uint64_t lt_mls_ground_config_size(void);
uint64_t lt_mls_slice_config_size(void);
uint64_t lt_mls_pose_size(void);
uint64_t lt_mls_planner_config_size(void);
uint64_t lt_mls_external_blocked_region_size(void);
uint64_t lt_mls_plan_meta_size(void);
uint64_t lt_mls_slice_output_size(void);
uint64_t lt_mls_smooth_callbacks_size(void);

int32_t lt_mls_extract_surfaces(
    const LtMlsCell* occupied,
    uint64_t occupied_len,
    const LtMlsCell* known_free,
    uint64_t known_free_len,
    const LtMlsConfig* config,
    LtMlsBuffer* observed,
    LtMlsBuffer* inferred);

int32_t lt_mls_build_graph_summary(
    const LtMlsCell* surfaces,
    uint64_t surface_len,
    const LtMlsGraphConfig* config,
    LtMlsGraphSummary* summary);

int32_t lt_mls_build_graph(
    const LtMlsCell* surfaces,
    uint64_t surface_len,
    const LtMlsGraphConfig* config,
    LtMlsGraphOutput* output);

int32_t lt_mls_artifact_create(
    const LtMlsCell* occupied,
    uint64_t occupied_len,
    const LtMlsCell* known_free,
    uint64_t known_free_len,
    const LtMlsConfig* surface_config,
    const LtMlsGraphConfig* graph_config,
    uint64_t revision,
    LtMlsArtifact** out);

// Build an artifact directly from a map.pcd file (ascii, binary, or binary_compressed).
// Returns 0 on success, -5 on PCD read/parse failure.
int32_t lt_mls_artifact_create_from_pcd(
    const char* pcd_path,
    double resolution,
    const LtMlsConfig* surface_config,
    const LtMlsGraphConfig* graph_config,
    uint64_t revision,
    LtMlsArtifact** out);

// Save a prepared artifact and its cache metadata key atomically to `path`.
// Returns 0 on success, negative on ABI/I/O error.
int32_t lt_mls_artifact_save_file(
    const LtMlsArtifact* handle,
    const char* path,
    const LtMlsCacheMeta* meta);

// Load a prepared artifact from `path` if magic, format, endianness, ABI version,
// and `expected_meta` match. Returns 0 on hit (`*out` populated), 1 on miss/mismatch/corrupt,
// or negative on ABI error.
int32_t lt_mls_artifact_load_file(
    const char* path,
    const LtMlsCacheMeta* expected_meta,
    LtMlsArtifact** out);

// Returns 1 when PCD metric bounds are present, 0 when unavailable, < 0 on ABI error.
int32_t lt_mls_artifact_bounds(
    const LtMlsArtifact* handle,
    LtMlsMetricRegion* out_bounds);

int32_t lt_mls_artifact_create_from_surface(
    const LtMlsCell* observed,
    uint64_t observed_len,
    const LtMlsCell* inferred,
    uint64_t inferred_len,
    const LtMlsGraphConfig* graph_config,
    uint64_t revision,
    LtMlsArtifact** out);

int32_t lt_mls_artifact_create_from_graph(
    const LtMlsCell* observed,
    uint64_t observed_len,
    const LtMlsCell* inferred,
    uint64_t inferred_len,
    const LtMlsGraphNode* nodes,
    uint64_t nodes_len,
    const LtMlsGraphEdge* edges,
    uint64_t edges_len,
    const LtMlsCell* corridor,
    uint64_t corridor_len,
    const LtMlsGraphConfig* graph_config,
    uint64_t revision,
    LtMlsArtifact** out);

void lt_mls_artifact_free(LtMlsArtifact* handle);

// Restore raw geometry without rebuilding the prepared surface graph.
int32_t lt_mls_artifact_set_geometry(
    LtMlsArtifact* handle,
    const LtMlsCell* occupied, uint64_t occupied_len,
    const LtMlsCell* known_free, uint64_t known_free_len,
    const LtMlsConfig* config);

int32_t lt_mls_artifact_summary(
    const LtMlsArtifact* handle,
    LtMlsArtifactSummary* summary);

int32_t lt_mls_artifact_surfaces(
    const LtMlsArtifact* handle,
    LtMlsBuffer* observed,
    LtMlsBuffer* inferred);

int32_t lt_mls_artifact_below(
    const LtMlsArtifact* handle,
    int32_t x,
    int32_t y,
    int32_t z,
    int32_t* result);

int32_t lt_mls_artifact_inferred(
    const LtMlsArtifact* handle,
    int32_t x,
    int32_t y,
    int32_t min_z,
    int32_t max_z);

int32_t lt_mls_artifact_occupied(
    const LtMlsArtifact* handle,
    int32_t x,
    int32_t y,
    int32_t min_z,
    int32_t max_z);

int32_t lt_mls_artifact_occupied_below(
    const LtMlsArtifact* handle,
    int32_t x,
    int32_t y,
    int32_t z,
    int32_t* result);

int32_t lt_mls_artifact_region_occupied(
    const LtMlsArtifact* handle,
    LtMlsRegion region);

int32_t lt_mls_artifact_height(
    const LtMlsArtifact* handle,
    int32_t x,
    int32_t y,
    double expected_z,
    double tolerance,
    double resolution,
    double* result);

// Batched 2D planning slice projection (0 = unsupported, 1 = allowed, 2 = blocked).
// Returns 0 on success, 3 on cancelled, negative on ABI/state error.
int32_t lt_mls_artifact_project_slice(
    const LtMlsArtifact* handle,
    const LtMlsSliceConfig* config,
    LtMlsCancelCheck cancel,
    void* context,
    uint8_t* out_cells,
    uint64_t out_cells_len);

int32_t lt_mls_artifact_graph(
    const LtMlsArtifact* handle,
    LtMlsGraphOutput* output);

int32_t lt_mls_artifact_query(
    const LtMlsArtifact* handle,
    LtMlsCell start,
    LtMlsCell goal,
    LtMlsBuffer* route);

int32_t lt_mls_artifact_query_limited(
    const LtMlsArtifact* handle,
    LtMlsCell start,
    LtMlsCell goal,
    int32_t max_snap_cells,
    LtMlsBuffer* route);

int32_t lt_mls_artifact_query_budgeted(
    const LtMlsArtifact* handle,
    LtMlsCell start,
    LtMlsCell goal,
    int32_t max_snap_cells,
    int32_t max_iterations,
    LtMlsBuffer* route);

// Query again after a geometry gate rejects a corridor. Edges whose corridor
// contains one of the blocked cells are skipped; the map artifact itself is
// unchanged.
int32_t lt_mls_artifact_query_avoiding(
    const LtMlsArtifact* handle,
    LtMlsCell start,
    LtMlsCell goal,
    int32_t max_snap_cells,
    int32_t max_iterations,
    const LtMlsCell* blocked_cells,
    uint64_t blocked_cells_len,
    LtMlsBuffer* route);

// Kinds: segment=0, actual start connector=1, actual goal connector=2,
// cancellation poll=3. Return pass=1, blocked=0, cancelled=-1.
typedef int32_t (*LtMlsSegmentCheck)(LtMlsCell from, LtMlsCell to,
                                   uint32_t kind, void* context);

// Status: found=0, exhausted=1, budget=2, cancelled=3; negative is ABI failure.
int32_t lt_mls_artifact_query_checked(
    const LtMlsArtifact* handle,
    LtMlsCell start,
    LtMlsCell goal,
    int32_t max_snap_cells,
    int32_t max_iterations,
    LtMlsSegmentCheck check,
    void* context,
    LtMlsBuffer* route);

// Same query statuses as query_checked, plus 4 when the start and 5 when the
// goal has no admissible surface within the snap radius. Geometry runs in Rust.
int32_t lt_mls_artifact_query_metric(
    const LtMlsArtifact* handle, LtMlsPose start, LtMlsPose goal,
    int32_t max_snap_cells, int32_t max_iterations,
    const LtMlsGeometry* geometry, LtMlsPoseBuffer* route);

// Ground-hugging query outputting exact floor-top ground_z (zero support_height lift).
// blocked_regions unifies static/dynamic no_go boxes and temporary NavFsm blockages.
// Same return status codes as lt_mls_artifact_query_metric.
int32_t lt_mls_artifact_query_ground(
    const LtMlsArtifact* handle,
    LtMlsPose start,
    LtMlsPose goal,
    const LtMlsGroundConfig* config,
    const LtMlsMetricRegion* blocked_regions,
    uint64_t blocked_regions_len,
    LtMlsCancelCheck cancel,
    void* context,
    LtMlsPoseBuffer* route);
void lt_mls_free_pose_buffer(LtMlsPoseBuffer* route);

typedef struct LtMlsClearedColumn {
  int32_t x;
  int32_t y;
  int32_t floor_z;
  int32_t clear_min_z;
  int32_t clear_max_z;
} LtMlsClearedColumn;

// Replaces occupied/free source evidence. Returns -2 for handles created from
// extracted surfaces or a cached graph, leaving the handle and report unchanged.
int32_t lt_mls_artifact_update(
    LtMlsArtifact* handle,
    LtMlsRegion region,
    const LtMlsCell* replacement_occupied,
    uint64_t replacement_occupied_len,
    const LtMlsCell* replacement_known_free,
    uint64_t replacement_known_free_len,
    LtMlsUpdateReport* report);

// Removes confirmed-cleared obstacle voxels above `floor_z` and inserts live
// observed floor support at `floor_z`, repairing only the touched surface graph
// region in memory. Returns 0 on success (including fast no-op when 0 cells change).
int32_t lt_mls_artifact_clear_observed(
    LtMlsArtifact* handle,
    const LtMlsClearedColumn* columns,
    uint64_t columns_len,
    uint64_t* cleared_cells_out,
    LtMlsUpdateReport* report);

void lt_mls_free_graph(LtMlsGraphOutput* output);

void lt_mls_free_buffer(LtMlsBuffer* buffer);

// --- Upper-layer OctoPlanner3D planner, policy, slice & smoothing C ABI ---

int32_t lt_mls_planner_surface_config(
    const LtMlsPlannerConfig* cfg,
    double resolution,
    LtMlsConfig* out_surface,
    LtMlsGraphConfig* out_graph);

int32_t lt_mls_planner_metric_bounds(
    const LtMlsArtifact* handle,
    const LtMlsPlannerConfig* cfg,
    double resolution,
    LtMlsMetricRegion* out_bounds);

int32_t lt_mls_planner_nogo_intersects(
    const LtMlsPlannerConfig* cfg,
    double resolution,
    const LtMlsMetricRegion* regions,
    uint64_t regions_len,
    LtMlsPoint from,
    LtMlsPoint to,
    double radius);

int32_t lt_mls_planner_external_preblocked(
    const LtMlsPlannerConfig* cfg,
    double resolution,
    const LtMlsExternalBlockedRegion* regions,
    uint64_t regions_len,
    LtMlsPoint point);

int32_t lt_mls_planner_has_surface_support(
    const LtMlsArtifact* handle,
    const LtMlsPlannerConfig* cfg,
    double resolution,
    const LtMlsMetricRegion* bounds,
    LtMlsPoint point);

int32_t lt_mls_planner_step_within_limits(
    const LtMlsPlannerConfig* cfg,
    double dx,
    double dy,
    double dz);

int32_t lt_mls_planner_metric_connection_ok(
    const LtMlsArtifact* handle,
    const LtMlsPlannerConfig* cfg,
    double resolution,
    LtMlsPoint from,
    LtMlsPoint to);

int32_t lt_mls_planner_inside_bounds(
    const LtMlsMetricRegion* bounds,
    double resolution,
    LtMlsCell cell);

int32_t lt_mls_planner_plan(
    const LtMlsArtifact* handle,
    const LtMlsPlannerConfig* cfg,
    double resolution,
    const LtMlsMetricRegion* bounds,
    LtMlsPose start,
    LtMlsPose goal,
    const LtMlsMetricRegion* no_go_regions,
    uint64_t no_go_len,
    const LtMlsExternalBlockedRegion* ext_regions,
    uint64_t ext_len,
    LtMlsCancelCheck cancel,
    void* context,
    LtMlsPoseBuffer* out_route,
    LtMlsPlanMeta* out_meta);

int32_t lt_mls_planner_project_slice(
    const LtMlsArtifact* handle,
    const LtMlsPlannerConfig* cfg,
    double resolution,
    const LtMlsMetricRegion* bounds,
    double reference_z,
    uint64_t max_cells,
    const LtMlsMetricRegion* no_go_regions,
    uint64_t no_go_len,
    const LtMlsExternalBlockedRegion* ext_regions,
    uint64_t ext_len,
    LtMlsCancelCheck cancel,
    void* context,
    LtMlsSliceOutput* out_slice);

void lt_mls_free_slice_output(LtMlsSliceOutput* output);

int32_t lt_mls_check_route(
    const LtMlsPose* route,
    uint64_t route_len,
    LtMlsEdgeCheckFn valid,
    LtMlsCancelCheck cancel,
    void* context,
    LtMlsPoseBuffer* out_route);

int32_t lt_mls_smooth_route(
    const LtMlsPose* route,
    uint64_t route_len,
    const LtMlsSmoothCallbacks* callbacks,
    LtMlsPoseBuffer* out_route);

// --- Single-source-of-truth PlannerSession C ABI ---

typedef struct LtMlsSession LtMlsSession;

typedef struct LtMlsObservedClearColumn {
  double x;
  double y;
  double floor_z;
  double clear_min_z;
  double clear_max_z;
} LtMlsObservedClearColumn;

typedef struct LtMlsLiveClearResult {
  uint64_t cleared_cells;
  double resolution_m;
  uint8_t applied;
  uint8_t _pad[7];
} LtMlsLiveClearResult;

typedef struct LtMlsSessionStats {
  uint64_t map_load_count;
  uint64_t prepare_count;
  uint64_t cache_load_count;
} LtMlsSessionStats;

typedef struct LtMlsSessionRunRequest {
  LtMlsPose start;
  LtMlsPose goal;
  LtMlsPlannerConfig config;
  uint64_t overlay_revision;
  uint64_t overlay_frame_epoch;
  uint64_t overlay_obstacle_generation;
  const LtMlsExternalBlockedRegion* overlay_regions;
  uint64_t overlay_regions_len;
  const LtMlsMetricRegion* no_go_regions;
  uint64_t no_go_regions_len;
} LtMlsSessionRunRequest;

typedef struct LtMlsSessionPlanResult {
  LtMlsPose* poses_ptr;
  uint64_t poses_len;
  uint64_t poses_cap;
  LtMlsPlanMeta meta;
  double goal_error_m;
  double goal_xy_error_m;
  double goal_z_error_m;
  double elapsed_ms;
  char* failure_reason;
  char* rust_failure;
  const char* rust_failure_kind;
  const char* rust_failure_stage;
  uint32_t rust_query_failures;
  uint32_t rust_geometry_rejections;
  uint32_t rust_other_failures;
  uint8_t ok;
  uint8_t reached_goal;
  uint8_t cancelled;
  uint8_t rust_fallback;
} LtMlsSessionPlanResult;

typedef struct LtMlsSessionProjection {
  uint8_t* cells_ptr;
  uint64_t cells_len;
  uint64_t cells_cap;
  LtMlsPoint origin;
  double resolution;
  double reference_z;
  char* reason;
  int32_t rows;
  int32_t cols;
  uint8_t available;
  uint8_t _pad[7];
} LtMlsSessionProjection;

uint64_t lt_mls_observed_clear_column_size(void);
uint64_t lt_mls_live_clear_result_size(void);
uint64_t lt_mls_session_stats_size(void);
uint64_t lt_mls_session_run_request_size(void);
uint64_t lt_mls_session_plan_result_size(void);
uint64_t lt_mls_session_projection_size(void);

// `cache_dir` may be NULL or empty to disable persistent `.nav/` caching.
LtMlsSession* lt_mls_session_create(const char* cache_dir);
void lt_mls_session_free(LtMlsSession* session);

// Returns 0 on prepared, 1 on cancelled, < 0 on error (optional `error_out` freed via `lt_mls_free_string`).
int32_t lt_mls_session_prepare(
    LtMlsSession* session,
    const char* map_path,
    const char* map_id,
    int64_t content_epoch,
    const char* frame_id,
    const LtMlsPlannerConfig* config,
    LtMlsCancelCheck cancel,
    void* cancel_context,
    char** error_out);

// Returns 0 on query completion (check `out_result->ok` / `cancelled` / `failure_reason`),
// or < 0 on hard error (missing/non-PCD map, invalid identity, non-finite pose, ABI error).
int32_t lt_mls_session_run(
    LtMlsSession* session,
    const char* map_path,
    const char* map_id,
    int64_t content_epoch,
    const char* frame_id,
    const LtMlsSessionRunRequest* request,
    LtMlsCancelCheck cancel,
    void* cancel_context,
    LtMlsSessionPlanResult* out_result,
    char** error_out);

// `max_cells == 0` uses the default limit (250000).
int32_t lt_mls_session_project(
    LtMlsSession* session,
    const char* map_path,
    const char* map_id,
    int64_t content_epoch,
    const char* frame_id,
    const LtMlsPlannerConfig* config,
    double reference_z,
    uint64_t max_cells,
    const LtMlsMetricRegion* no_go_regions,
    uint64_t no_go_regions_len,
    LtMlsCancelCheck cancel,
    void* cancel_context,
    LtMlsSessionProjection* out_projection,
    char** error_out);

// Non-blocking in-memory clearing of static obstacle voxels confirmed absent by live rays.
int32_t lt_mls_session_clear_observed(
    LtMlsSession* session,
    const char* map_id,
    int64_t content_epoch,
    const LtMlsObservedClearColumn* columns,
    uint64_t columns_len,
    LtMlsLiveClearResult* out_result);

int32_t lt_mls_session_stats(
    const LtMlsSession* session,
    LtMlsSessionStats* out_stats);

// Stateless one-shot planning query matching `runPlan()`.
int32_t lt_mls_run_plan_once(
    const char* map_path,
    const LtMlsSessionRunRequest* request,
    LtMlsCancelCheck cancel,
    void* cancel_context,
    LtMlsSessionPlanResult* out_result,
    char** error_out);

void lt_mls_session_free_plan_result(LtMlsSessionPlanResult* result);
void lt_mls_session_free_projection(LtMlsSessionProjection* projection);
void lt_mls_free_string(char* str);

#ifdef __cplusplus
}
#endif
