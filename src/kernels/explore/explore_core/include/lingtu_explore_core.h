#ifndef LINGTU_EXPLORE_CORE_H_
#define LINGTU_EXPLORE_CORE_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LT_EXPLORE_CORE_ABI_VERSION 1u

#define LT_EXPLORE_OK 0
#define LT_EXPLORE_ERR_NULL_PTR (-1)
#define LT_EXPLORE_ERR_INVALID_ARG (-2)
#define LT_EXPLORE_ERR_CAPACITY (-3)
#define LT_EXPLORE_ERR_REJECTED (-4)
#define LT_EXPLORE_ERR_PANIC (-255)

#define LT_EXPLORE_CELL_FREE 0
#define LT_EXPLORE_CELL_OCCUPIED 100
#define LT_EXPLORE_CELL_UNKNOWN (-1)

/* ==========================================================================
 * Core Shared C ABI Types
 * ========================================================================== */

typedef uint8_t (*LtExploreCancelCallback)(const void *ctx);

typedef struct LtExploreCell {
  int32_t row;
  int32_t col;
} LtExploreCell;

typedef struct LtExplorePose2D {
  double x;
  double y;
  double yaw;
} LtExplorePose2D;

typedef struct LtExploreGridView {
  int32_t width;
  int32_t height;
  double resolution;
  double origin_x;
  double origin_y;
  const int8_t *cells;
  size_t cells_len;
} LtExploreGridView;

typedef struct LtExploreFrontierSummary {
  uint8_t valid;
  uint8_t resource_limited;
  LtExploreCell robot_cell;
  size_t cell_count;
  size_t cluster_count;
  size_t reachable_free_cells;
  size_t frontier_cells;
  char reason[64];
} LtExploreFrontierSummary;

typedef struct LtExploreFrontierClusterMeta {
  uint64_t id;
  LtExploreCell centroid;
  size_t cell_count;
} LtExploreFrontierClusterMeta;

typedef struct LtExploreKeyposeConfig {
  double min_node_distance_m;
  double connect_distance_m;
  size_t max_nodes;
  size_t max_edges;
  size_t max_neighbor_links;
} LtExploreKeyposeConfig;

typedef struct LtExploreKeyposeStats {
  size_t nodes;
  size_t edges;
} LtExploreKeyposeStats;

typedef struct LtExploreTareConfig {
  int32_t min_frontier_size;
  double sensor_range_m;
  double sensor_horizontal_fov_rad;
  double sensor_yaw_offset_rad;
  double candidate_radius_m;
  double min_goal_distance_m;
  double novelty_radius_m;
  int32_t max_candidates;
  double coverage_resolution_m;
  double local_route_radius_m;
  double return_home_distance_m;
  double keypose_min_distance_m;
  double keypose_connect_distance_m;
  double gain_weight;
  double travel_weight;
  double momentum_weight;
  double directed_progress_weight;
  double revisit_weight;
  double max_plan_time_ms;
  int32_t route_2opt_iterations;
  size_t max_grid_cells;
  size_t max_frontier_cells;
  size_t max_frontier_clusters;
  size_t max_coverage_cells;
  size_t max_known_map_candidate_samples;
  size_t max_known_map_gain_checks_per_candidate;
  size_t max_known_map_visibility_checks;
  size_t max_keyposes;
  size_t max_keypose_edges;
  size_t max_keypose_neighbor_links;
  size_t max_route_targets;
  uint8_t known_map_require_line_of_sight;
  uint8_t return_home_when_done;
} LtExploreTareConfig;

typedef struct LtExploreMapIdentityView {
  const char *frame_id;
  size_t frame_id_len;
  const char *session_id;
  size_t session_id_len;
  const char *map_id;
  size_t map_id_len;
  int64_t map_content_epoch;
  uint64_t reset_epoch;
  uint64_t generation;
  uint8_t live;
} LtExploreMapIdentityView;

typedef struct LtExploreInputView {
  LtExploreGridView exploration_grid;
  LtExploreGridView live_observation_grid;
  uint8_t has_live_observation_grid;
  LtExplorePose2D robot_pose;
  const LtExplorePose2D *visited_goals;
  size_t visited_goals_len;
  double stamp_s;
  const char *map_frame;
  size_t map_frame_len;
  double directed_target_x;
  double directed_target_y;
  uint8_t has_directed_target;
  uint64_t directed_intent_revision;
  LtExploreMapIdentityView map;
} LtExploreInputView;

typedef struct LtExploreCandidate {
  double x;
  double y;
  double z;
  double yaw;
  double score;
  double distance_m;
  int32_t frontier_size;
  int32_t covered_frontier_cells;
  double route_cost_m;
  double revisit_penalty;
  uint64_t cluster_id;
} LtExploreCandidate;

typedef struct LtExploreDiagnostics {
  int64_t map_content_epoch;
  uint64_t reset_epoch;
  uint64_t generation;
  uint64_t accepted_generation;
  uint64_t accepted_intent_revision;
  size_t reachable_free_cells;
  size_t frontier_cells;
  size_t frontier_clusters;
  size_t keypose_nodes;
  size_t keypose_edges;
  size_t covered_cells;
  size_t covered_reachable_cells;
  size_t uncovered_reachable_cells;
  size_t route_targets;
  size_t reset_count;
  double coverage_ratio;
  double route_length_m;
  double planning_time_ms;
  uint8_t state_committed;
  char phase[32];
} LtExploreDiagnostics;

typedef struct LtExploreDecisionSummary {
  uint8_t has_goal;
  uint8_t done;
  double goal_x;
  double goal_y;
  double goal_z;
  double goal_yaw;
  size_t candidate_count;
  size_t route_count;
  char reason[64];
  LtExploreDiagnostics diagnostics;
} LtExploreDecisionSummary;

typedef struct LtExploreCameraView {
  LtExplorePose2D pose;
  double range_m;
  double horizontal_fov_rad;
} LtExploreCameraView;

typedef struct LtExploreSemanticSummary {
  uint8_t map_valid;
  uint8_t geometry_exhausted;
  size_t candidate_count;
  char reason[64];
  LtExploreDiagnostics diagnostics;
} LtExploreSemanticSummary;

/* ==========================================================================
 * Opaque RAII Handles
 * ========================================================================== */

typedef struct LtExploreFrontierResultHandle LtExploreFrontierResultHandle;
typedef struct LtExploreKeyposeGraphHandle LtExploreKeyposeGraphHandle;
typedef struct LtExploreTareHandle LtExploreTareHandle;
typedef struct LtExploreSemanticResultHandle LtExploreSemanticResultHandle;

/* ==========================================================================
 * ABI Version, Diagnostic Error & Struct-Size Probes
 * ========================================================================== */

uint32_t lt_explore_core_abi_version(void);
const char *lt_explore_last_error(void);

size_t lt_explore_cell_size(void);
size_t lt_explore_pose2d_size(void);
size_t lt_explore_grid_view_size(void);
size_t lt_explore_frontier_summary_size(void);
size_t lt_explore_frontier_cluster_meta_size(void);
size_t lt_explore_keypose_config_size(void);
size_t lt_explore_keypose_stats_size(void);
size_t lt_explore_tare_config_size(void);
size_t lt_explore_map_identity_view_size(void);
size_t lt_explore_input_view_size(void);
size_t lt_explore_candidate_size(void);
size_t lt_explore_diagnostics_size(void);
size_t lt_explore_decision_summary_size(void);
size_t lt_explore_camera_view_size(void);
size_t lt_explore_semantic_summary_size(void);

/* ==========================================================================
 * Frontier Extraction & Line-of-Sight
 * ========================================================================== */

/* Returns 1 if inside bounds, 0 if invalid/out of bounds, negative on FFI error. */
int32_t lt_explore_world_to_cell(
    const LtExploreGridView *grid,
    double x,
    double y,
    LtExploreCell *out);

int32_t lt_explore_cell_to_world(
    const LtExploreGridView *grid,
    int32_t row,
    int32_t col,
    double *x_out,
    double *y_out);

/* Returns 1 if free LOS exists, 0 if blocked/invalid, negative on FFI error. */
int32_t lt_explore_has_free_los(
    const LtExploreGridView *grid,
    const LtExplorePose2D *from,
    const LtExplorePose2D *to);

LtExploreFrontierResultHandle *lt_explore_analyze_frontiers(
    const LtExploreGridView *grid,
    const LtExplorePose2D *robot,
    int32_t min_frontier_size,
    size_t max_frontier_cells,
    size_t max_frontier_clusters,
    LtExploreCancelCallback cancel_cb,
    const void *cancel_ctx);

void lt_explore_frontier_result_destroy(LtExploreFrontierResultHandle *handle);

int32_t lt_explore_frontier_result_summary(
    const LtExploreFrontierResultHandle *handle,
    LtExploreFrontierSummary *summary_out);

int32_t lt_explore_frontier_result_copy_maps(
    const LtExploreFrontierResultHandle *handle,
    uint8_t *reachable_out,
    size_t reachable_cap,
    double *travel_dist_out,
    size_t travel_dist_cap);

int32_t lt_explore_frontier_result_cluster_meta(
    const LtExploreFrontierResultHandle *handle,
    size_t cluster_index,
    LtExploreFrontierClusterMeta *meta_out);

int32_t lt_explore_frontier_result_copy_cluster_cells(
    const LtExploreFrontierResultHandle *handle,
    size_t cluster_index,
    LtExploreCell *cells_out,
    size_t cap);

/* ==========================================================================
 * Incremental Keypose Topology Graph
 * ========================================================================== */

LtExploreKeyposeGraphHandle *lt_explore_keypose_graph_create(
    const LtExploreKeyposeConfig *config);
LtExploreKeyposeGraphHandle *lt_explore_keypose_graph_clone(
    const LtExploreKeyposeGraphHandle *handle);
void lt_explore_keypose_graph_destroy(LtExploreKeyposeGraphHandle *handle);

int32_t lt_explore_keypose_graph_reset(LtExploreKeyposeGraphHandle *handle);

/* Returns LT_EXPLORE_OK on update, LT_EXPLORE_ERR_REJECTED with reason_out on rejection. */
int32_t lt_explore_keypose_graph_update(
    LtExploreKeyposeGraphHandle *handle,
    const LtExplorePose2D *robot,
    const LtExploreGridView *grid,
    uint64_t generation,
    LtExploreCancelCallback cancel_cb,
    const void *cancel_ctx,
    char *reason_out,
    size_t reason_cap);

/* Returns 1 if home exists, 0 if graph is empty, negative on FFI error. */
int32_t lt_explore_keypose_graph_home(
    const LtExploreKeyposeGraphHandle *handle,
    LtExplorePose2D *home_out);

int32_t lt_explore_keypose_graph_stats(
    const LtExploreKeyposeGraphHandle *handle,
    LtExploreKeyposeStats *stats_out);

/* Returns number of poses written (or required when route_out == NULL), negative on error. */
int64_t lt_explore_keypose_graph_route_home(
    const LtExploreKeyposeGraphHandle *handle,
    LtExplorePose2D *route_out,
    size_t route_cap);

int64_t lt_explore_keypose_graph_shortest_path(
    const LtExploreKeyposeGraphHandle *handle,
    size_t start_index,
    size_t goal_index,
    LtExplorePose2D *route_out,
    size_t route_cap);

/* ==========================================================================
 * TARE Hierarchical Exploration Policy
 * ========================================================================== */

LtExploreTareHandle *lt_explore_tare_create(const LtExploreTareConfig *config);
void lt_explore_tare_destroy(LtExploreTareHandle *handle);
int32_t lt_explore_tare_reset(LtExploreTareHandle *handle);
int32_t lt_explore_tare_configure(
    LtExploreTareHandle *handle,
    const LtExploreTareConfig *config);
const char *lt_explore_tare_name(void);

int32_t lt_explore_tare_plan(
    LtExploreTareHandle *handle,
    const LtExploreInputView *input,
    LtExploreCancelCallback cancel_cb,
    const void *cancel_ctx,
    LtExploreDecisionSummary *summary_out);

int64_t lt_explore_tare_copy_last_candidates(
    const LtExploreTareHandle *handle,
    LtExploreCandidate *out,
    size_t cap);

int64_t lt_explore_tare_copy_last_route(
    const LtExploreTareHandle *handle,
    LtExplorePose2D *out,
    size_t cap);

int32_t lt_explore_tare_diagnostics(
    const LtExploreTareHandle *handle,
    LtExploreDiagnostics *out);

int32_t lt_explore_tare_diagnostics_strings(
    const LtExploreTareHandle *handle,
    char *frame_id_out,
    size_t frame_id_cap,
    char *session_id_out,
    size_t session_id_cap,
    char *map_id_out,
    size_t map_id_cap);

/* ==========================================================================
 * Semantic Search Viewpoint Proposals
 * ========================================================================== */

int32_t lt_explore_propose_semantic_views(
    const LtExploreInputView *input,
    const double *reference_heights_m,
    size_t reference_heights_len,
    const LtExploreMapIdentityView *history_map,
    const LtExploreCameraView *history_views,
    size_t history_views_len,
    const LtExploreTareConfig *config,
    LtExploreCancelCallback cancel_cb,
    const void *cancel_ctx,
    LtExploreSemanticResultHandle **result_out);

void lt_explore_semantic_result_destroy(LtExploreSemanticResultHandle *handle);

int32_t lt_explore_semantic_result_summary(
    const LtExploreSemanticResultHandle *handle,
    LtExploreSemanticSummary *summary_out);

int64_t lt_explore_semantic_result_copy_candidates(
    const LtExploreSemanticResultHandle *handle,
    LtExploreCandidate *out,
    size_t cap);

#ifdef __cplusplus
}
#endif

#endif  /* LINGTU_EXPLORE_CORE_H_ */
