#pragma once

#include <stdint.h>

#include "client_export.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void* lingtu_nav_client_handle;

// Command functions are safe to call concurrently on one handle. The caller
// must finish all active calls before destroying that handle.

enum {
  // Field Products atomically package this library with its Host bindings.
  // Mixed ABI versions fail closed.
  LINGTU_NAV_CLIENT_ABI_VERSION = 15,
};

enum {
  LINGTU_NAV_MAP_SCENE_MAX_POINTS_PER_LAYER = 300000,
  LINGTU_NAV_MAP_SCENE_MAX_TOTAL_POINTS = 800000,
  LINGTU_NAV_MAP_SCENE_MAX_GRID_CELLS_PER_LAYER = 1000000,
  LINGTU_NAV_MAP_SCENE_MAX_TOTAL_GRID_CELLS = 4000000,
  LINGTU_NAV_MAP_SCENE_MAX_PAYLOAD_BYTES = 32 * 1024 * 1024,
  LINGTU_NAV_TRAVERSABILITY_GRID_MAX_CELLS = 1000000,
  LINGTU_NAV_JOINT_STATE_MAX_JOINTS = 12,
  LINGTU_NAV_SEMANTIC_VIEW_MAX_VIEWS = 256,
  LINGTU_NAV_SEMANTIC_VIEW_MAX_CANDIDATES = 16,
};

typedef struct lingtu_nav_semantic_camera_view {
  double x;
  double y;
  double yaw;
  double range_m;
  double horizontal_fov_rad;
} lingtu_nav_semantic_camera_view;

typedef struct lingtu_nav_semantic_view_candidate {
  double x;
  double y;
  double z;
  double yaw;
  double score;
  double route_cost_m;
  uint32_t visible_cells;
} lingtu_nav_semantic_view_candidate;

typedef struct lingtu_nav_semantic_view_result {
  double timestamp_s;
  char frame_id[32];
  char request_id[128];
  char boot_id[128];
  char map_id[128];
  int64_t map_content_epoch;
  unsigned long long frame_epoch;
  double reference_z;
  int32_t available;
  int32_t geometry_exhausted;
  char reason[256];
  uint32_t candidate_count;
  lingtu_nav_semantic_view_candidate candidates[LINGTU_NAV_SEMANTIC_VIEW_MAX_CANDIDATES];
} lingtu_nav_semantic_view_result;

typedef struct lingtu_nav_operator_motion_status {
  double timestamp_s;
  char active_source_id[129];
  uint64_t active_source_epoch;
  int32_t has_active_authority;
  int32_t holding;
  int32_t has_active_sample;
  uint64_t last_sample_sequence;
  uint64_t admitted_sequence;
  uint64_t final_output_sequence;
  char authority_reason[256];
  char input_gate_reason[128];
  double received_age_ms;
  int32_t fresh;
} lingtu_nav_operator_motion_status;

typedef struct lingtu_nav_joint_state {
  double timestamp_s;
  char robot_model[32];
  uint32_t joint_count;
  char names[LINGTU_NAV_JOINT_STATE_MAX_JOINTS][64];
  double position[LINGTU_NAV_JOINT_STATE_MAX_JOINTS];
  double velocity[LINGTU_NAV_JOINT_STATE_MAX_JOINTS];
  double effort[LINGTU_NAV_JOINT_STATE_MAX_JOINTS];
} lingtu_nav_joint_state;

typedef struct lingtu_nav_navigation_state {
  double timestamp_s;
  char frame_id[32];
  char boot_id[128];
  unsigned long long sequence;
  int32_t control_mode;
  int32_t teleop_local_planner;
  int32_t lifecycle_state;
  char active_task_id[128];
  char active_request_id[128];
  unsigned long long goal_epoch;
  char map_id[128];
  int64_t map_content_epoch;
  int32_t planning_state;
  int32_t execution_state;
  int32_t recovery_state;
  float progress;
  char authority[32];
  char hold_reason[128];
  char failure_code[128];
} lingtu_nav_navigation_state;

typedef struct lingtu_nav_navigation_goal_status {
  double timestamp_s;
  char frame_id[32];
  char boot_id[128];
  unsigned long long sequence;
  char task_id[128];
  char request_id[128];
  int32_t state;
  unsigned long long goal_epoch;
  char reason[256];
} lingtu_nav_navigation_goal_status;

typedef struct lingtu_nav_navigation_command_receipt {
  char task_id[128];
  char request_id[128];
  int32_t accepted;
  int32_t kind;
  char reason[256];
  double endpoint_timestamp_s;
} lingtu_nav_navigation_command_receipt;

typedef struct lingtu_nav_inspection_task_event {
  double timestamp_s;
  char frame_id[32];
  char boot_id[128];
  unsigned long long event_sequence;
  int32_t kind;
  char task_id[128];
  char request_id[128];
  int32_t state;
  char map_id[128];
  int64_t map_content_epoch;
  char route_id[128];
  unsigned long long route_revision;
  uint32_t point_index;
  uint32_t point_count;
  uint32_t loop_index;
  uint32_t retry_count;
  char action[128];
  char action_request_id[128];
  char evidence_id[128];
  char reason[256];
} lingtu_nav_inspection_task_event;

typedef struct lingtu_nav_exploration_command_receipt {
  int32_t accepted;
  char request_id[128];
  char exploration_run_id[128];
  char reason[256];
  int32_t duplicate;
} lingtu_nav_exploration_command_receipt;

typedef struct lingtu_nav_exploration_run_event {
  double timestamp_s;
  char frame_id[32];
  char boot_id[128];
  unsigned long long event_sequence;
  int32_t kind;
  char exploration_run_id[128];
  char start_request_id[128];
  char command_request_id[128];
  char product_session_id[128];
  int32_t state;
  char route[32];
  char map_id[128];
  int64_t map_content_epoch;
  char reason[256];
  int32_t motion_stop_confirmed;
  char motion_stop_reason[256];
} lingtu_nav_exploration_run_event;

typedef struct lingtu_nav_path_point {
  double x;
  double y;
  double z;
} lingtu_nav_path_point;

typedef struct lingtu_nav_path_header {
  double timestamp_s;
  char frame_id[32];
  unsigned long long receive_sequence;
  unsigned long long point_count;
} lingtu_nav_path_header;

typedef struct lingtu_nav_plan_result {
  double timestamp_s;
  char frame_id[32];
  char request_id[128];
  int32_t feasible;
  int32_t start_valid;
  char reason[256];
  double elapsed_ms;
  char planner[64];
  lingtu_nav_path_point start;
  lingtu_nav_path_point goal;
  unsigned long long point_count;
} lingtu_nav_plan_result;

typedef struct lingtu_nav_traversability_grid_header {
  double timestamp_s;
  char frame_id[32];
  unsigned long long receive_sequence;
  unsigned long long reset_epoch;
  uint32_t width;
  uint32_t height;
  float resolution;
  double origin_x;
  double origin_y;
  double origin_z;
  double yaw;
  unsigned long long cell_count;
} lingtu_nav_traversability_grid_header;

typedef struct lingtu_nav_operator_motion_receipt {
  int32_t accepted;
  int32_t action;
  char request_id[128];
  char source_id[128];
  unsigned long long source_epoch;
  unsigned long long source_sequence;
  unsigned long long accepted_sequence;
  unsigned long long final_output_sequence;
  double endpoint_timestamp_s;
  char reason[256];
} lingtu_nav_operator_motion_receipt;

typedef struct lingtu_nav_map_scene_point {
  float x;
  float y;
  float z;
  float intensity;
} lingtu_nav_map_scene_point;

typedef struct lingtu_nav_map_scene_grid_header {
  uint32_t width;
  uint32_t height;
  float resolution;
  double origin_x;
  double origin_y;
  double origin_z;
  double origin_qx;
  double origin_qy;
  double origin_qz;
  double origin_qw;
  unsigned long long cell_count;
} lingtu_nav_map_scene_grid_header;

typedef struct lingtu_nav_map_scene_header {
  double timestamp_s;
  char frame_id[32];
  char producer_boot_id[128];
  unsigned long long receive_sequence;
  unsigned long long reset_epoch;
  unsigned long long observation_sequence;
  unsigned long long generation;
  int32_t live;
  double sensor_x;
  double sensor_y;
  double sensor_z;
  double sensor_qx;
  double sensor_qy;
  double sensor_qz;
  double sensor_qw;
  unsigned long long payload_bytes;
  unsigned long long live_point_count;
  unsigned long long voxel_point_count;
  unsigned long long accumulated_point_count;
  lingtu_nav_map_scene_grid_header occupancy;
  lingtu_nav_map_scene_grid_header elevation;
  lingtu_nav_map_scene_grid_header esdf;
  lingtu_nav_map_scene_grid_header surface_projection;
  lingtu_nav_map_scene_grid_header ground_height;
  lingtu_nav_map_scene_grid_header ground_roughness;
  lingtu_nav_map_scene_grid_header ground_support;
} lingtu_nav_map_scene_header;

typedef struct lingtu_nav_map_scene_buffers {
  lingtu_nav_map_scene_point* live_points;
  unsigned long long live_point_capacity;
  lingtu_nav_map_scene_point* voxel_points;
  unsigned long long voxel_point_capacity;
  lingtu_nav_map_scene_point* accumulated_points;
  unsigned long long accumulated_point_capacity;
  float* occupancy_cells;
  unsigned long long occupancy_cell_capacity;
  float* elevation_cells;
  unsigned long long elevation_cell_capacity;
  float* esdf_cells;
  unsigned long long esdf_cell_capacity;
  float* surface_projection_cells;
  unsigned long long surface_projection_cell_capacity;
  float* ground_height_cells;
  unsigned long long ground_height_cell_capacity;
  float* ground_roughness_cells;
  unsigned long long ground_roughness_cell_capacity;
  float* ground_support_cells;
  unsigned long long ground_support_cell_capacity;
} lingtu_nav_map_scene_buffers;

typedef struct lingtu_nav_map_scene_health {
  unsigned long long received_samples;
  unsigned long long valid_samples;
  unsigned long long stale_samples;
  unsigned long long invalid_samples;
  unsigned long long capacity_rejections;
  unsigned long long replaced_samples;
  unsigned long long consumer_buffer_retries;
  unsigned long long last_receive_sequence;
  unsigned long long last_generation;
  double last_sample_timestamp_s;
  int32_t pending;
  char last_error[256];
  unsigned long long state_received_samples;
  unsigned long long state_valid_samples;
  unsigned long long state_stale_samples;
  unsigned long long state_invalid_samples;
  double state_timestamp_s;
  char state_producer_boot_id[128];
  int32_t state_received;
  int32_t state_running;
  int32_t state_live;
  int32_t state_required_publications_ready;
  int32_t state_current_generation_published;
  int32_t state_capacity_limited;
  unsigned long long state_reset_epoch;
  unsigned long long state_observation_sequence;
  unsigned long long state_generation;
  unsigned long long state_scene_published_generation;
  char state_error[256];
} lingtu_nav_map_scene_health;

typedef struct lingtu_nav_external_joint {
  double q;
  double dq;
  double kp;
  double kd;
  double tau;
} lingtu_nav_external_joint;

typedef struct lingtu_nav_slam_command_response {
  int32_t success;
  int32_t map_loaded;
  char request_id[128];
  char action[64];
  char engine[64];
  char state[64];
  char message[256];
  double quality;
} lingtu_nav_slam_command_response;

typedef struct lingtu_nav_external_state {
  char session_id[129];
  uint8_t selected;
  uint8_t active;
  uint8_t motors_enabled;
  uint8_t fresh;
  uint64_t last_sequence;
  uint32_t joint_count;
  char reason[257];
  uint64_t input_window;
  uint8_t motor_disable_confirmed;
} lingtu_nav_external_state;

LINGTU_NAV_CLIENT_API uint32_t lingtu_nav_client_abi_version(void);
LINGTU_NAV_CLIENT_API lingtu_nav_client_handle lingtu_nav_client_create(int domain_id);
LINGTU_NAV_CLIENT_API void lingtu_nav_client_destroy(lingtu_nav_client_handle handle);
LINGTU_NAV_CLIENT_API const char* lingtu_nav_client_last_error(lingtu_nav_client_handle handle);

// Navigation commands return 0 after receiving a correlated ACK (including
// accepted=false); transport, timeout, and argument errors return -1.
LINGTU_NAV_CLIENT_API int lingtu_nav_client_start_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    double x,
    double y,
    double z,
    double yaw,
    const char* map_id,
    int64_t map_content_epoch,
    double max_speed_mps,
    double acceptance_radius_m,
    int continue_motion,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

// Returns 2 with required point_count when buffer is small (retained by
// request_id for retry), 1 after complete copy, and -1 on error.
LINGTU_NAV_CLIENT_API int lingtu_nav_client_preview_plan(
    lingtu_nav_client_handle handle,
    const char* request_id,
    double x,
    double y,
    double z,
    double acceptance_radius_m,
    int timeout_ms,
    lingtu_nav_plan_result* result,
    lingtu_nav_path_point* points,
    unsigned long long point_capacity);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_query_semantic_views(
    lingtu_nav_client_handle handle,
    const char* boot_id,
    const char* map_id,
    int64_t map_content_epoch,
    const char* frame_id,
    unsigned long long frame_epoch,
    double reference_z,
    double camera_range_m,
    double camera_horizontal_fov_rad,
    const lingtu_nav_semantic_camera_view* views,
    uint32_t view_count,
    int timeout_ms,
    lingtu_nav_semantic_view_result* result);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_cancel_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_pause_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_resume_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_select_planner(
    lingtu_nav_client_handle handle,
    const char* name,
    const char* request_id,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_configure_mode(
    lingtu_nav_client_handle handle,
    int32_t control_mode,
    int32_t teleop_local_planner,
    const char* map_path,
    const char* map_id,
    int64_t map_content_epoch,
    const char* map_frame,
    const char* mode_name,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_prewarm_map(
    lingtu_nav_client_handle handle,
    const char* map_path,
    const char* map_id,
    int64_t map_content_epoch,
    const char* map_frame,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_slam_command(
    lingtu_nav_client_handle handle,
    const char* action,
    const char* map_path,
    int32_t has_initial_pose,
    double x,
    double y,
    double z,
    double yaw,
    int timeout_ms,
    const char* request_id,
    lingtu_nav_slam_command_response* response);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_set_task_speed_limit(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    double max_speed_mps,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_stop(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* reason,
    int timeout_ms);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_estop(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* reason,
    int timeout_ms);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_clear_estop(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* reason,
    int timeout_ms);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_resume_autonomy(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* reason,
    int timeout_ms);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_resume_autonomy_with_receipt(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_stand(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_sit(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_enable_motors(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_disable_motors(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_switch_profile(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* name,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_external_control(
    lingtu_nav_client_handle handle,
    int32_t kind,
    const char* session_id,
    const char* request_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_navigation_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_external_frame(
    lingtu_nav_client_handle handle,
    const char* session_id,
    uint64_t sequence,
    uint64_t input_window,
    const lingtu_nav_external_joint* joints,
    uint32_t count);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_external_heartbeat(
    lingtu_nav_client_handle handle,
    const char* session_id);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_external_status(
    lingtu_nav_client_handle handle,
    lingtu_nav_external_state* state);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_start_exploration(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* exploration_run_id,
    const char* product_session_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_exploration_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_pause_exploration(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* exploration_run_id,
    const char* product_session_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_exploration_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_resume_exploration(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* exploration_run_id,
    const char* product_session_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_exploration_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_stop_exploration(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* exploration_run_id,
    const char* product_session_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_exploration_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_set_directed_exploration_target(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* exploration_run_id,
    double x,
    double y,
    double ttl_s,
    const char* product_session_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_exploration_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_clear_directed_exploration_target(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* exploration_run_id,
    const char* product_session_id,
    const char* reason,
    int timeout_ms,
    lingtu_nav_exploration_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_configure_exploration_route(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* route,
    const char* product_session_id,
    const char* map_id,
    int64_t map_content_epoch,
    const char* map_frame,
    const char* occupancy_path,
    const char* reason,
    int timeout_ms,
    lingtu_nav_exploration_command_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_start_inspection_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    const char* route_id,
    unsigned long long route_revision,
    int timeout_ms);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_pause_inspection_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    const char* reason,
    int timeout_ms);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_resume_inspection_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    const char* reason,
    int timeout_ms);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_cancel_inspection_task(
    lingtu_nav_client_handle handle,
    const char* task_id,
    const char* request_id,
    const char* reason,
    int timeout_ms);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_operator_motion_claim(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* source_id,
    unsigned long long source_epoch,
    unsigned long long sequence,
    unsigned int lease_ttl_ms,
    int timeout_ms,
    lingtu_nav_operator_motion_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_operator_motion_sample(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* source_id,
    unsigned long long source_epoch,
    unsigned long long sequence,
    int deadman,
    int manual_mode,
    double vx,
    double vy,
    double wz,
    unsigned int freshness_budget_ms,
    int timeout_ms);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_operator_motion_hold(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* source_id,
    unsigned long long source_epoch,
    unsigned long long sequence,
    const char* reason,
    int timeout_ms,
    lingtu_nav_operator_motion_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_operator_motion_release(
    lingtu_nav_client_handle handle,
    const char* request_id,
    const char* source_id,
    unsigned long long source_epoch,
    unsigned long long sequence,
    const char* reason,
    int timeout_ms,
    lingtu_nav_operator_motion_receipt* receipt);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_read_navigation_state(
    lingtu_nav_client_handle handle,
    lingtu_nav_navigation_state* state);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_read_operator_motion_status(
    lingtu_nav_client_handle handle,
    uint32_t max_age_ms,
    lingtu_nav_operator_motion_status* state);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_take_navigation_goal_status(
    lingtu_nav_client_handle handle,
    lingtu_nav_navigation_goal_status* status);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_take_inspection_task_event(
    lingtu_nav_client_handle handle,
    lingtu_nav_inspection_task_event* event);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_take_exploration_run_event(
    lingtu_nav_client_handle handle,
    lingtu_nav_exploration_run_event* event);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_get_navigation_goal_status(
    lingtu_nav_client_handle handle,
    const char* request_id,
    lingtu_nav_navigation_goal_status* status);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_get_navigation_task_status(
    lingtu_nav_client_handle handle,
    const char* task_id,
    lingtu_nav_navigation_goal_status* status);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_take_global_path(
    lingtu_nav_client_handle handle,
    lingtu_nav_path_header* header,
    lingtu_nav_path_point* points,
    unsigned long long point_capacity);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_take_local_path(
    lingtu_nav_client_handle handle,
    lingtu_nav_path_header* header,
    lingtu_nav_path_point* points,
    unsigned long long point_capacity);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_take_traversability_grid(
    lingtu_nav_client_handle handle,
    lingtu_nav_traversability_grid_header* header,
    uint8_t* cells,
    unsigned long long cell_capacity);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_take_joint_state(
    lingtu_nav_client_handle handle,
    lingtu_nav_joint_state* state);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_take_map_scene(
    lingtu_nav_client_handle handle,
    lingtu_nav_map_scene_header* header,
    const lingtu_nav_map_scene_buffers* buffers);

LINGTU_NAV_CLIENT_API int lingtu_nav_client_read_map_scene_health(
    lingtu_nav_client_handle handle,
    lingtu_nav_map_scene_health* health);

#ifdef __cplusplus
}
#endif
