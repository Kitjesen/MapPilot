#ifndef LINGTU_INSPECTION_CORE_H_
#define LINGTU_INSPECTION_CORE_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LT_INSPECTION_CORE_ABI_VERSION 1u

#define LT_INSPECTION_OK 0
#define LT_INSPECTION_ERR_NULL_PTR (-1)
#define LT_INSPECTION_ERR_INVALID_ARG (-2)
#define LT_INSPECTION_ERR_PANIC (-255)

/* ==========================================================================
 * Value Types & Owned Buffers
 * ========================================================================== */

typedef struct LtInspectionStrView {
  const char *data;
  size_t len;
} LtInspectionStrView;

typedef struct LtInspectionBuf {
  char *data;
  size_t len;
} LtInspectionBuf;

typedef struct LtInspectionPointView {
  LtInspectionStrView id;
  LtInspectionStrView frame_id;
  double x_m;
  double y_m;
  double z_m;
  double yaw_rad;
  uint8_t has_yaw;
  uint8_t enabled;
  uint8_t _pad[6];
  double position_tolerance_m;
  double yaw_tolerance_rad;
  double dwell_s;
  LtInspectionStrView action;
} LtInspectionPointView;

typedef struct LtInspectionRouteView {
  LtInspectionStrView id;
  LtInspectionStrView name;
  LtInspectionStrView map_id;
  int64_t map_content_epoch;
  uint64_t revision;
  uint32_t loop_count;
  int32_t failure_policy;
  uint32_t max_retries;
  uint32_t _pad;
  double loop_interval_s;
  const LtInspectionPointView *points;
  size_t point_count;
} LtInspectionRouteView;

typedef struct LtInspectionRouteMetaView {
  LtInspectionStrView id;
  LtInspectionStrView name;
  LtInspectionStrView map_id;
  int64_t map_content_epoch;
  uint64_t revision;
  uint32_t loop_count;
  int32_t failure_policy;
  uint32_t max_retries;
  uint32_t _pad;
  double loop_interval_s;
  size_t point_count;
} LtInspectionRouteMetaView;

typedef struct LtInspectionRouteSummaryView {
  LtInspectionStrView id;
  LtInspectionStrView name;
  LtInspectionStrView map_id;
  int64_t map_content_epoch;
  uint64_t revision;
  size_t point_count;
} LtInspectionRouteSummaryView;

typedef struct LtInspectionArrivalSample {
  double sample_time_s;
  double linear_speed_mps;
  double angular_speed_radps;
} LtInspectionArrivalSample;

typedef struct LtInspectionActionRequestView {
  LtInspectionStrView request_id;
  LtInspectionStrView task_id;
  LtInspectionStrView route_id;
  uint64_t route_revision;
  size_t point_index;
  LtInspectionStrView action;
} LtInspectionActionRequestView;

typedef struct LtInspectionRunStatusView {
  int32_t state;
  uint32_t _pad;
  LtInspectionStrView task_id;
  LtInspectionStrView request_id;
  LtInspectionStrView map_id;
  int64_t map_content_epoch;
  LtInspectionStrView route_id;
  uint64_t route_revision;
  size_t point_index;
  size_t point_count;
  uint32_t loop_index;
  uint32_t retry_count;
  LtInspectionStrView action;
  LtInspectionStrView action_request_id;
  LtInspectionStrView evidence_id;
  double phase_started_at_s;
  double stable_since_s;
  double deadline_s;
  LtInspectionStrView reason;
} LtInspectionRunStatusView;

typedef struct LtInspectionTaskEventView {
  uint64_t sequence;
  double timestamp_s;
  int32_t kind;
  uint32_t _pad;
  LtInspectionStrView request_id;
  LtInspectionRunStatusView status;
} LtInspectionTaskEventView;

typedef struct LtInspectionTaskEventEnvelopeView {
  LtInspectionStrView boot_id;
  uint64_t sequence;
  LtInspectionTaskEventView event;
} LtInspectionTaskEventEnvelopeView;

typedef struct LtInspectionOutboxDiagnostics {
  uint64_t accepted;
  uint64_t rejected_invalid;
  uint64_t rejected_out_of_order;
  uint64_t rejected_backpressure;
  uint64_t delivered;
  uint64_t delivery_failures;
  size_t pending;
} LtInspectionOutboxDiagnostics;

typedef uint8_t (*LtInspectionEventAcceptFn)(
    const LtInspectionTaskEventView *event,
    void *ctx);
typedef uint8_t (*LtInspectionOutboxWriteFn)(
    const LtInspectionTaskEventEnvelopeView *envelope,
    void *ctx);

/* ==========================================================================
 * Opaque Handles
 * ========================================================================== */

typedef struct LtInspectionExecutorHandle LtInspectionExecutorHandle;
typedef struct LtInspectionOutboxHandle LtInspectionOutboxHandle;
typedef struct LtInspectionStoreHandle LtInspectionStoreHandle;
typedef struct LtInspectionRouteHandle LtInspectionRouteHandle;
typedef struct LtInspectionRouteListHandle LtInspectionRouteListHandle;
typedef struct LtInspectionRestartResultHandle LtInspectionRestartResultHandle;
typedef struct LtInspectionCheckpointResultHandle LtInspectionCheckpointResultHandle;

/* ==========================================================================
 * ABI Probes, Diagnostics & Buffer Ownership
 * ========================================================================== */

uint32_t lt_inspection_core_abi_version(void);
const char *lt_inspection_last_error(void);
void lt_inspection_buf_free(LtInspectionBuf buf);

size_t lt_inspection_str_view_size(void);
size_t lt_inspection_buf_size(void);
size_t lt_inspection_point_view_size(void);
size_t lt_inspection_route_view_size(void);
size_t lt_inspection_route_meta_view_size(void);
size_t lt_inspection_route_summary_view_size(void);
size_t lt_inspection_arrival_sample_size(void);
size_t lt_inspection_action_request_view_size(void);
size_t lt_inspection_run_status_view_size(void);
size_t lt_inspection_task_event_view_size(void);
size_t lt_inspection_task_event_envelope_view_size(void);
size_t lt_inspection_outbox_diagnostics_size(void);

/* ==========================================================================
 * Stateless Predicates, Naming, Validation & JSON Formatting
 * ========================================================================== */

uint8_t lt_inspection_is_known_command_kind(int32_t value);
const char *lt_inspection_command_kind_name(int32_t value);
const char *lt_inspection_failure_policy_name(int32_t value);
const char *lt_inspection_run_state_name(int32_t value);
const char *lt_inspection_task_event_kind_name(int32_t value);
const char *lt_inspection_outbox_record_result_name(uint8_t value);
uint8_t lt_inspection_is_active_run_state(int32_t value);
uint8_t lt_inspection_is_terminal_run_state(int32_t value);

int32_t lt_inspection_validate_route(
    const LtInspectionRouteView *route,
    size_t *enabled_points_out,
    LtInspectionBuf *reason_out);

int32_t lt_inspection_validate_task_event(
    const LtInspectionTaskEventView *event,
    LtInspectionBuf *reason_out);

LtInspectionRestartResultHandle *lt_inspection_reconcile_task_event(
    const LtInspectionTaskEventView *checkpoint,
    double timestamp_s);

int32_t lt_inspection_restart_result_read(
    const LtInspectionRestartResultHandle *handle,
    uint8_t *ok_out,
    uint8_t *replayed_terminal_out,
    uint8_t *synthesized_transition_out,
    LtInspectionStrView *reason_out,
    LtInspectionTaskEventView *event_out);

void lt_inspection_restart_result_destroy(LtInspectionRestartResultHandle *handle);

LtInspectionBuf lt_inspection_route_to_json(const LtInspectionRouteView *route);
LtInspectionBuf lt_inspection_route_list_to_json(
    const LtInspectionRouteSummaryView *routes,
    size_t count);
LtInspectionBuf lt_inspection_run_status_to_json(const LtInspectionRunStatusView *status);
LtInspectionBuf lt_inspection_task_event_to_json(const LtInspectionTaskEventView *event);

int32_t lt_inspection_atomic_publish_file(
    LtInspectionStrView temporary_path,
    LtInspectionStrView target_path,
    LtInspectionBuf *error_out);

/* ==========================================================================
 * TaskEventOutbox
 * ========================================================================== */

LtInspectionOutboxHandle *lt_inspection_outbox_create(
    LtInspectionStrView boot_id,
    size_t capacity);
void lt_inspection_outbox_destroy(LtInspectionOutboxHandle *handle);
int32_t lt_inspection_outbox_init_next_seq(
    LtInspectionOutboxHandle *handle,
    uint64_t next_sequence);
uint8_t lt_inspection_outbox_record(
    LtInspectionOutboxHandle *handle,
    const LtInspectionTaskEventView *event);
size_t lt_inspection_outbox_flush(
    LtInspectionOutboxHandle *handle,
    size_t max_events,
    LtInspectionOutboxWriteFn write_cb,
    void *ctx);
int32_t lt_inspection_outbox_diagnostics(
    const LtInspectionOutboxHandle *handle,
    LtInspectionOutboxDiagnostics *out);
uint64_t lt_inspection_outbox_next_sequence(const LtInspectionOutboxHandle *handle);

/* ==========================================================================
 * Executor
 * ========================================================================== */

LtInspectionExecutorHandle *lt_inspection_executor_create(void);
LtInspectionExecutorHandle *lt_inspection_executor_clone(
    const LtInspectionExecutorHandle *handle);
void lt_inspection_executor_destroy(LtInspectionExecutorHandle *handle);

int32_t lt_inspection_executor_start(
    LtInspectionExecutorHandle *handle,
    const LtInspectionRouteView *route,
    LtInspectionStrView task_id,
    LtInspectionStrView request_id,
    LtInspectionStrView active_map_id,
    int64_t active_map_content_epoch,
    double now_s,
    LtInspectionBuf *error_out);

LtInspectionRestartResultHandle *lt_inspection_executor_restore(
    LtInspectionExecutorHandle *handle,
    const LtInspectionRouteView *route,
    const LtInspectionTaskEventView *checkpoint,
    double now_s);

int32_t lt_inspection_executor_request_pause(
    LtInspectionExecutorHandle *handle,
    LtInspectionStrView reason,
    LtInspectionStrView request_id,
    double now_s);
int32_t lt_inspection_executor_commit_pause(
    LtInspectionExecutorHandle *handle,
    double now_s);
int32_t lt_inspection_executor_request_cancel(
    LtInspectionExecutorHandle *handle,
    LtInspectionStrView reason,
    LtInspectionStrView request_id,
    double now_s);
int32_t lt_inspection_executor_commit_cancel(
    LtInspectionExecutorHandle *handle,
    double now_s);
uint8_t lt_inspection_executor_route_completion_pending(
    const LtInspectionExecutorHandle *handle);
int32_t lt_inspection_executor_commit_route_completion(
    LtInspectionExecutorHandle *handle,
    double now_s);
int32_t lt_inspection_executor_mark_stop_confirmation_failed(
    LtInspectionExecutorHandle *handle,
    LtInspectionStrView reason,
    double now_s);
int32_t lt_inspection_executor_pause(
    LtInspectionExecutorHandle *handle,
    LtInspectionStrView reason);
int32_t lt_inspection_executor_resume(
    LtInspectionExecutorHandle *handle,
    LtInspectionStrView active_map_id,
    int64_t active_map_content_epoch,
    double now_s,
    LtInspectionStrView request_id);
int32_t lt_inspection_executor_cancel(
    LtInspectionExecutorHandle *handle,
    LtInspectionStrView reason);

int32_t lt_inspection_executor_pending_goal(
    const LtInspectionExecutorHandle *handle,
    LtInspectionPointView *out);
int32_t lt_inspection_executor_on_planning_started(
    LtInspectionExecutorHandle *handle,
    double now_s);
int32_t lt_inspection_executor_on_plan_ready(
    LtInspectionExecutorHandle *handle,
    double now_s);
int32_t lt_inspection_executor_on_leg_failed(
    LtInspectionExecutorHandle *handle,
    LtInspectionStrView reason,
    double now_s);
int32_t lt_inspection_executor_on_navigation_failed(
    LtInspectionExecutorHandle *handle,
    LtInspectionStrView reason,
    double now_s);
int32_t lt_inspection_executor_on_goal_reached(
    LtInspectionExecutorHandle *handle,
    double now_s);
int32_t lt_inspection_executor_on_arrival_sample(
    LtInspectionExecutorHandle *handle,
    const LtInspectionArrivalSample *sample,
    double now_s);
int32_t lt_inspection_executor_pending_action(
    const LtInspectionExecutorHandle *handle,
    LtInspectionActionRequestView *out);
int32_t lt_inspection_executor_on_action_started(
    LtInspectionExecutorHandle *handle,
    LtInspectionStrView request_id,
    double now_s);
int32_t lt_inspection_executor_on_action_result(
    LtInspectionExecutorHandle *handle,
    LtInspectionStrView request_id,
    uint8_t success,
    LtInspectionStrView evidence_id,
    LtInspectionStrView reason,
    double now_s);
int32_t lt_inspection_executor_tick(
    LtInspectionExecutorHandle *handle,
    double now_s);
int32_t lt_inspection_executor_on_map_changed(
    LtInspectionExecutorHandle *handle,
    LtInspectionStrView active_map_id,
    int64_t active_map_content_epoch);

uint8_t lt_inspection_executor_active(const LtInspectionExecutorHandle *handle);
int32_t lt_inspection_executor_route_meta(
    const LtInspectionExecutorHandle *handle,
    LtInspectionRouteMetaView *out);
int32_t lt_inspection_executor_route_point_at(
    const LtInspectionExecutorHandle *handle,
    size_t index,
    LtInspectionPointView *out);
int32_t lt_inspection_executor_status(
    const LtInspectionExecutorHandle *handle,
    LtInspectionRunStatusView *out);
size_t lt_inspection_executor_flush_task_events(
    LtInspectionExecutorHandle *handle,
    LtInspectionEventAcceptFn accept_cb,
    void *ctx,
    size_t max_events);
int32_t lt_inspection_executor_set_next_task_event_sequence(
    LtInspectionExecutorHandle *handle,
    uint64_t next_sequence);
uint64_t lt_inspection_executor_next_task_event_sequence(
    const LtInspectionExecutorHandle *handle);
size_t lt_inspection_executor_pending_task_event_count(
    const LtInspectionExecutorHandle *handle);

/* ==========================================================================
 * Store
 * ========================================================================== */

LtInspectionStoreHandle *lt_inspection_store_create(LtInspectionStrView data_dir);
LtInspectionStoreHandle *lt_inspection_store_clone(const LtInspectionStoreHandle *handle);
void lt_inspection_store_destroy(LtInspectionStoreHandle *handle);

int32_t lt_inspection_store_put(
    LtInspectionStoreHandle *handle,
    const LtInspectionRouteView *route,
    LtInspectionBuf *reason_out);
LtInspectionRouteHandle *lt_inspection_store_get(
    const LtInspectionStoreHandle *handle,
    LtInspectionStrView map_id,
    LtInspectionStrView route_id);
int32_t lt_inspection_store_get_json(
    const LtInspectionStoreHandle *handle,
    LtInspectionStrView map_id,
    LtInspectionStrView route_id,
    LtInspectionBuf *json_out);
int32_t lt_inspection_route_handle_meta(
    const LtInspectionRouteHandle *handle,
    LtInspectionRouteMetaView *out);
int32_t lt_inspection_route_handle_point_at(
    const LtInspectionRouteHandle *handle,
    size_t index,
    LtInspectionPointView *out);
void lt_inspection_route_handle_destroy(LtInspectionRouteHandle *handle);

int32_t lt_inspection_store_delete(
    LtInspectionStoreHandle *handle,
    LtInspectionStrView map_id,
    LtInspectionStrView route_id,
    LtInspectionBuf *reason_out);
LtInspectionRouteListHandle *lt_inspection_store_list(
    const LtInspectionStoreHandle *handle,
    LtInspectionStrView map_id);
size_t lt_inspection_route_list_count(const LtInspectionRouteListHandle *handle);
int32_t lt_inspection_route_list_get(
    const LtInspectionRouteListHandle *handle,
    size_t index,
    LtInspectionRouteSummaryView *out);
void lt_inspection_route_list_destroy(LtInspectionRouteListHandle *handle);

LtInspectionBuf lt_inspection_store_list_json(
    const LtInspectionStoreHandle *handle,
    LtInspectionStrView map_id);
LtInspectionBuf lt_inspection_store_status_json(const LtInspectionStoreHandle *handle);

int32_t lt_inspection_store_put_checkpoint(
    LtInspectionStoreHandle *handle,
    const LtInspectionTaskEventView *event,
    LtInspectionBuf *reason_out);
LtInspectionCheckpointResultHandle *lt_inspection_store_load_checkpoint(
    const LtInspectionStoreHandle *handle);
int32_t lt_inspection_checkpoint_result_read(
    const LtInspectionCheckpointResultHandle *handle,
    uint8_t *state_out,
    uint8_t *has_event_out,
    LtInspectionStrView *reason_out,
    LtInspectionTaskEventView *event_out);
void lt_inspection_checkpoint_result_destroy(LtInspectionCheckpointResultHandle *handle);

LtInspectionBuf lt_inspection_store_checkpoint_path(const LtInspectionStoreHandle *handle);
LtInspectionBuf lt_inspection_store_route_dir(
    const LtInspectionStoreHandle *handle,
    LtInspectionStrView map_id);
LtInspectionBuf lt_inspection_store_route_path(
    const LtInspectionStoreHandle *handle,
    LtInspectionStrView map_id,
    LtInspectionStrView route_id);

#ifdef __cplusplus
}
#endif

#endif /* LINGTU_INSPECTION_CORE_H_ */
