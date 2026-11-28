#ifndef LINGTU_RECORDING_CORE_H_
#define LINGTU_RECORDING_CORE_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LT_RECORDING_CORE_ABI_VERSION 1u

#define LT_REC_OK 0
#define LT_REC_ERR_NULL_PTR (-1)
#define LT_REC_ERR_INVALID_ARG (-2)
#define LT_REC_ERR_LOGIC (-3)
#define LT_REC_ERR_RUNTIME (-4)
#define LT_REC_ERR_CATALOG (-5)
#define LT_REC_ERR_PANIC (-255)

/* ==========================================================================
 * Value Types & Owned Buffers
 * ========================================================================== */

typedef struct LtRecStrView {
  const char *data;
  size_t len;
} LtRecStrView;

typedef struct LtRecBytesView {
  const uint8_t *data;
  size_t len;
} LtRecBytesView;

typedef struct LtRecBuf {
  char *data;
  size_t len;
} LtRecBuf;

typedef struct LtRecQueueAccounting {
  size_t capacity_bytes;
  size_t queued_bytes;
  size_t high_watermark_bytes;
  uint64_t dropped_messages;
  uint8_t closed;
  uint8_t _pad[7];
} LtRecQueueAccounting;

typedef struct LtRecChannelDefView {
  LtRecStrView canonical_topic;
  LtRecStrView wire_topic;
  LtRecStrView idl_type;
  LtRecStrView qos_profile;
} LtRecChannelDefView;

typedef struct LtRecMessageView {
  LtRecStrView wire_topic;
  uint64_t log_time_ns;
  uint64_t publish_time_ns;
  uint32_t sequence;
  uint32_t _pad;
  LtRecBytesView payload;
} LtRecMessageView;

typedef struct LtRecInspectionEventView {
  uint64_t observed_time_ns;
  LtRecStrView boot_id;
  uint64_t event_sequence;
  int32_t kind;
  uint32_t _pad0;
  LtRecStrView task_id;
  LtRecStrView request_id;
  LtRecStrView map_id;
  int64_t map_content_epoch;
  LtRecStrView route_id;
  uint64_t route_revision;
  int32_t state;
  uint32_t point_index;
  uint32_t point_count;
  uint32_t loop_index;
  uint32_t retry_count;
  uint32_t _pad1;
  LtRecStrView action;
  LtRecStrView action_request_id;
  LtRecStrView evidence_id;
  LtRecStrView reason;
} LtRecInspectionEventView;

typedef struct LtRecFinalOutputView {
  uint64_t observed_time_ns;
  uint64_t output_sequence;
  double linear_x;
  double linear_y;
  double linear_z;
  double angular_x;
  double angular_y;
  double angular_z;
  LtRecStrView producer_boot_id;
} LtRecFinalOutputView;

typedef struct LtRecDriverControlView {
  uint64_t observed_time_ns;
  uint8_t zero_output;
  uint8_t _pad[7];
} LtRecDriverControlView;

typedef struct LtRecManifestView {
  LtRecStrView session_directory;
  LtRecStrView manifest_json;
  LtRecStrView session_id;
  LtRecStrView state;
  int64_t manager_process_id;
  int64_t modified_unix_secs;
  uint32_t modified_subsec_nanos;
  uint32_t _pad;
} LtRecManifestView;

typedef struct LtRecCameraFrameView {
  uint64_t sequence;
  uint64_t timestamp_ns;
  uint32_t width;
  uint32_t height;
  uint32_t stride;
  uint32_t _pad;
  LtRecStrView encoding;
  LtRecStrView frame_id;
  double fx;
  double fy;
  double cx;
  double cy;
  double depth_scale;
  double dist_k1;
  double dist_k2;
  double dist_p1;
  double dist_p2;
  double dist_k3;
  LtRecBytesView payload;
} LtRecCameraFrameView;

typedef struct LtRecCameraStreamDescView {
  uint32_t width;
  uint32_t height;
  uint32_t stride;
  uint32_t _pad;
  LtRecStrView encoding;
  LtRecStrView frame_id;
  double fx;
  double fy;
  double cx;
  double cy;
  double depth_scale;
  double dist_k1;
  double dist_k2;
  double dist_p1;
  double dist_p2;
  double dist_k3;
  double nominal_fps;
} LtRecCameraStreamDescView;

typedef struct LtRecCameraSegmentView {
  uint32_t index;
  uint32_t width;
  uint32_t height;
  uint32_t crc32;
  LtRecStrView camera_id;
  LtRecStrView relative_path;
  LtRecStrView codec;
  LtRecStrView source_encoding;
  uint64_t start_time_ns;
  uint64_t end_time_ns;
  uint64_t first_sequence;
  uint64_t last_sequence;
  uint64_t frame_count;
  uint64_t dropped_frames;
  uint64_t byte_size;
  LtRecStrView frame_id;
  double fx;
  double fy;
  double cx;
  double cy;
  double depth_scale;
  double dist_k1;
  double dist_k2;
  double dist_p1;
  double dist_p2;
  double dist_k3;
  double nominal_fps;
  const uint64_t *frame_timestamps_ns;
  size_t frame_timestamps_count;
} LtRecCameraSegmentView;

typedef struct LtRecCameraRecordingOptionsView {
  LtRecStrView session_directory;
  LtRecStrView camera_id;
  uint64_t segment_duration_ns;
  double nominal_fps;
} LtRecCameraRecordingOptionsView;

typedef int32_t (*LtRecCameraNextFrameFn)(
    void *ctx,
    LtRecCameraFrameView *out,
    char *err_buf,
    size_t err_cap);
typedef int32_t (*LtRecCameraEncoderBeginFn)(
    void *ctx,
    LtRecStrView temporary_path,
    const LtRecCameraStreamDescView *stream,
    char *err_buf,
    size_t err_cap);
typedef int32_t (*LtRecCameraEncoderWriteFn)(
    void *ctx,
    const LtRecCameraFrameView *frame,
    char *err_buf,
    size_t err_cap);
typedef int32_t (*LtRecCameraEncoderFinishFn)(
    void *ctx,
    char *err_buf,
    size_t err_cap);
typedef void (*LtRecCameraEncoderAbortFn)(void *ctx);

typedef struct LtRecCameraCallbacks {
  void *source_ctx;
  LtRecCameraNextFrameFn next_frame;
  void *encoder_ctx;
  LtRecStrView codec;
  LtRecStrView container_extension;
  LtRecCameraEncoderBeginFn begin;
  LtRecCameraEncoderWriteFn write;
  LtRecCameraEncoderFinishFn finish;
  LtRecCameraEncoderAbortFn abort;
} LtRecCameraCallbacks;

typedef struct LtRecContextView {
  LtRecStrView product;
  LtRecStrView product_session_id;
  LtRecStrView robot_id;
  LtRecStrView task_id;
} LtRecContextView;

typedef struct LtRecChildSpecView {
  LtRecStrView name;
  const LtRecStrView *argv;
  size_t argv_count;
  uint8_t required;
  uint8_t _pad[7];
  const LtRecStrView *artifacts;
  size_t artifacts_count;
  const LtRecStrView *selected_topics;
  size_t selected_topics_count;
  const LtRecStrView *required_topics;
  size_t required_topics_count;
} LtRecChildSpecView;

typedef struct LtRecSpecView {
  LtRecStrView session_directory;
  LtRecStrView session_id;
  LtRecContextView context;
  uint64_t minimum_free_bytes;
  const LtRecChildSpecView *children;
  size_t children_count;
} LtRecSpecView;

typedef struct LtRecProcessSpecView {
  LtRecStrView name;
  const LtRecStrView *argv;
  size_t argv_count;
  LtRecStrView working_directory;
  LtRecStrView stdout_log;
  LtRecStrView stderr_log;
} LtRecProcessSpecView;

typedef struct LtRecProcessSnapshot {
  int64_t process_id;
  uint8_t running;
  uint8_t has_exit_code;
  uint8_t _pad[2];
  int32_t exit_code;
} LtRecProcessSnapshot;

typedef int32_t (*LtRecProcessStartFn)(
    void *factory_ctx,
    const LtRecProcessSpecView *spec,
    void **process_out,
    char *err_buf,
    size_t err_cap);
typedef int32_t (*LtRecProcessSnapshotFn)(
    void *process_handle,
    LtRecProcessSnapshot *out,
    char *err_buf,
    size_t err_cap);
typedef int32_t (*LtRecProcessRequestStopFn)(
    void *process_handle,
    char *err_buf,
    size_t err_cap);
typedef int32_t (*LtRecProcessWaitFn)(
    void *process_handle,
    int64_t timeout_ms,
    int32_t *exit_code_out,
    char *err_buf,
    size_t err_cap);
typedef void (*LtRecProcessDestroyFn)(void *process_handle);
typedef int32_t (*LtRecStorageProbeFn)(
    void *probe_ctx,
    LtRecStrView directory,
    uint64_t *available_bytes_out,
    char *err_buf,
    size_t err_cap);

typedef struct LtRecManagerCallbacks {
  void *factory_ctx;
  LtRecProcessStartFn start;
  LtRecProcessSnapshotFn snapshot;
  LtRecProcessRequestStopFn request_stop;
  LtRecProcessWaitFn wait;
  LtRecProcessDestroyFn destroy;
  void *storage_probe_ctx;
  LtRecStorageProbeFn storage_probe;
} LtRecManagerCallbacks;

typedef struct LtRecChildStatusView {
  LtRecStrView name;
  uint8_t required;
  uint8_t running;
  uint8_t has_exit_code;
  uint8_t _pad;
  int32_t exit_code;
  int64_t process_id;
  LtRecStrView stdout_log;
  LtRecStrView stderr_log;
  size_t argv_count;
  size_t artifacts_count;
  size_t selected_topics_count;
  size_t required_topics_count;
} LtRecChildStatusView;

typedef struct LtRecStatusView {
  LtRecStrView session_id;
  LtRecStrView session_directory;
  LtRecContextView context;
  int64_t manager_process_id;
  int32_t state;
  uint32_t _pad;
  uint64_t created_at_unix_ns;
  uint64_t started_at_unix_ns;
  uint64_t ended_at_unix_ns;
  uint64_t minimum_free_bytes;
  uint64_t available_bytes_at_start;
  size_t children_count;
  LtRecStrView error;
} LtRecStatusView;

/* ==========================================================================
 * Opaque Handles
 * ========================================================================== */

typedef struct LtRecQueueHandle LtRecQueueHandle;
typedef struct LtRecDdsPlanHandle LtRecDdsPlanHandle;
typedef struct LtRecMcapSessionHandle LtRecMcapSessionHandle;
typedef struct LtRecTimelineReportHandle LtRecTimelineReportHandle;
typedef struct LtRecManifestHandle LtRecManifestHandle;
typedef struct LtRecCatalogHandle LtRecCatalogHandle;
typedef struct LtRecCameraSegmentListHandle LtRecCameraSegmentListHandle;
typedef struct LtRecCameraIssueListHandle LtRecCameraIssueListHandle;
typedef struct LtRecPathListHandle LtRecPathListHandle;
typedef struct LtRecManagerHandle LtRecManagerHandle;
typedef struct LtRecStatusHandle LtRecStatusHandle;

/* ==========================================================================
 * ABI Probes, Diagnostics & Buffers
 * ========================================================================== */

uint32_t lt_rec_core_abi_version(void);
const char *lt_rec_last_error(void);
const char *lt_rec_last_error_code(void);
void lt_rec_buf_free(LtRecBuf buf);

size_t lt_rec_queue_accounting_size(void);
size_t lt_rec_channel_def_view_size(void);
size_t lt_rec_message_view_size(void);
size_t lt_rec_inspection_event_view_size(void);
size_t lt_rec_final_output_view_size(void);
size_t lt_rec_driver_control_view_size(void);
size_t lt_rec_manifest_view_size(void);
size_t lt_rec_camera_frame_view_size(void);
size_t lt_rec_camera_stream_desc_view_size(void);
size_t lt_rec_camera_segment_view_size(void);
size_t lt_rec_spec_view_size(void);
size_t lt_rec_status_view_size(void);

/* ==========================================================================
 * Recording Core (Queue, Plans, Replay Safety, IDL Resolution)
 * ========================================================================== */

int32_t lt_rec_queue_validate_capacity(size_t capacity_bytes);
uint8_t lt_rec_queue_accounting_try_admit(
    LtRecQueueAccounting *accounting,
    size_t payload_bytes);
void lt_rec_queue_accounting_release(
    LtRecQueueAccounting *accounting,
    size_t payload_bytes);

LtRecQueueHandle *lt_rec_queue_create(size_t capacity_bytes);
void lt_rec_queue_destroy(LtRecQueueHandle *handle);
uint8_t lt_rec_queue_try_push(LtRecQueueHandle *handle, const LtRecMessageView *msg);
void lt_rec_queue_close(LtRecQueueHandle *handle);
uint64_t lt_rec_queue_dropped_messages(const LtRecQueueHandle *handle);
size_t lt_rec_queue_high_watermark_bytes(const LtRecQueueHandle *handle);
size_t lt_rec_queue_queued_bytes(const LtRecQueueHandle *handle);

int32_t lt_rec_dds_recording_plan(
    LtRecStrView preset,
    const LtRecStrView *explicit_topics,
    size_t explicit_topics_count,
    LtRecDdsPlanHandle **out);
size_t lt_rec_dds_plan_selected_count(const LtRecDdsPlanHandle *handle);
LtRecStrView lt_rec_dds_plan_selected_at(const LtRecDdsPlanHandle *handle, size_t index);
size_t lt_rec_dds_plan_required_count(const LtRecDdsPlanHandle *handle);
LtRecStrView lt_rec_dds_plan_required_at(const LtRecDdsPlanHandle *handle, size_t index);
void lt_rec_dds_plan_destroy(LtRecDdsPlanHandle *handle);

int32_t lt_rec_executable_path(LtRecStrView invocation, LtRecBuf *out);
int32_t lt_rec_resolve_idl(
    LtRecStrView executable_path,
    LtRecStrView compile_time_fallback,
    LtRecBuf *out);
uint8_t lt_rec_is_sensor_replay_topic(LtRecStrView topic);
LtRecBuf lt_rec_validate_replay_domain(int32_t domain_id, uint8_t allow_live_domain);
int32_t lt_rec_replay_offset_ns(
    uint64_t base_log_time_ns,
    uint64_t message_log_time_ns,
    double rate,
    uint64_t *out);

/* ==========================================================================
 * MCAP Session Writer
 * ========================================================================== */

int32_t lt_rec_mcap_session_open(
    LtRecStrView final_path,
    LtRecStrView idl_schema,
    const LtRecChannelDefView *channels,
    size_t channel_count,
    uint64_t chunk_size_bytes,
    LtRecMcapSessionHandle **out);
int32_t lt_rec_mcap_session_write(
    LtRecMcapSessionHandle *handle,
    const LtRecMessageView *message);
int32_t lt_rec_mcap_session_commit(LtRecMcapSessionHandle *handle);
LtRecStrView lt_rec_mcap_session_final_path(const LtRecMcapSessionHandle *handle);
LtRecStrView lt_rec_mcap_session_temporary_path(const LtRecMcapSessionHandle *handle);
void lt_rec_mcap_session_destroy(LtRecMcapSessionHandle *handle);
int32_t lt_rec_read_text_file(LtRecStrView path, LtRecBuf *out);

/* ==========================================================================
 * Inspection Timeline Verifier
 * ========================================================================== */

LtRecTimelineReportHandle *lt_rec_verify_inspection_timeline(
    LtRecStrView task_id,
    const LtRecInspectionEventView *events,
    size_t event_count,
    const LtRecFinalOutputView *outputs,
    size_t output_count,
    const LtRecDriverControlView *driver_states,
    size_t driver_state_count);
uint8_t lt_rec_timeline_report_ok(const LtRecTimelineReportHandle *handle);
size_t lt_rec_timeline_report_event_count(const LtRecTimelineReportHandle *handle);
int32_t lt_rec_timeline_report_terminal_state(const LtRecTimelineReportHandle *handle);
uint64_t lt_rec_timeline_report_final_output_seq(const LtRecTimelineReportHandle *handle);
size_t lt_rec_timeline_report_error_count(const LtRecTimelineReportHandle *handle);
LtRecStrView lt_rec_timeline_report_error_at(
    const LtRecTimelineReportHandle *handle,
    size_t index);
void lt_rec_timeline_report_destroy(LtRecTimelineReportHandle *handle);
LtRecBuf lt_rec_timeline_format_summary(
    uint8_t ok,
    const LtRecStrView *errors,
    size_t error_count);

/* ==========================================================================
 * Recording Catalog
 * ========================================================================== */

uint8_t lt_rec_state_is_active(LtRecStrView state);
uint8_t lt_rec_state_is_terminal(LtRecStrView state);
int32_t lt_rec_read_manifest(
    LtRecStrView session_directory,
    LtRecManifestHandle **out);
int32_t lt_rec_manifest_view(
    const LtRecManifestHandle *handle,
    LtRecManifestView *out);
void lt_rec_manifest_destroy(LtRecManifestHandle *handle);

int32_t lt_rec_inspect_catalog(
    LtRecStrView root,
    size_t maximum_sessions,
    size_t maximum_files,
    LtRecCatalogHandle **out);
LtRecStrView lt_rec_catalog_root(const LtRecCatalogHandle *handle);
size_t lt_rec_catalog_session_count(const LtRecCatalogHandle *handle);
int32_t lt_rec_catalog_session_at(
    const LtRecCatalogHandle *handle,
    size_t index,
    LtRecManifestView *out);
uint8_t lt_rec_catalog_has_selected(const LtRecCatalogHandle *handle);
int32_t lt_rec_catalog_selected(
    const LtRecCatalogHandle *handle,
    LtRecManifestView *out);
uint64_t lt_rec_catalog_selected_size_bytes(const LtRecCatalogHandle *handle);
uint8_t lt_rec_catalog_selected_size_truncated(const LtRecCatalogHandle *handle);
uint64_t lt_rec_catalog_disk_free_bytes(const LtRecCatalogHandle *handle);
uint64_t lt_rec_catalog_disk_total_bytes(const LtRecCatalogHandle *handle);
void lt_rec_catalog_destroy(LtRecCatalogHandle *handle);

/* ==========================================================================
 * Camera Recording
 * ========================================================================== */

int32_t lt_rec_camera_index_path(
    LtRecStrView session_directory,
    LtRecStrView camera_id,
    LtRecBuf *out);
int32_t lt_rec_camera_resolve_segment_path(
    LtRecStrView index_path,
    LtRecStrView relative_path,
    LtRecBuf *out);
int32_t lt_rec_camera_validate_recorder(
    const LtRecCameraRecordingOptionsView *options,
    LtRecStrView codec,
    LtRecStrView container_extension);
int32_t lt_rec_camera_record(
    const LtRecCameraRecordingOptionsView *options,
    const LtRecCameraCallbacks *callbacks,
    LtRecCameraSegmentListHandle **out);
int32_t lt_rec_camera_read_index(
    LtRecStrView index_path,
    LtRecCameraSegmentListHandle **out);
size_t lt_rec_camera_segment_list_count(const LtRecCameraSegmentListHandle *handle);
int32_t lt_rec_camera_segment_list_get(
    const LtRecCameraSegmentListHandle *handle,
    size_t index,
    LtRecCameraSegmentView *out);
void lt_rec_camera_segment_list_destroy(LtRecCameraSegmentListHandle *handle);

int32_t lt_rec_camera_index_json(
    LtRecStrView index_path,
    uint8_t has_selected,
    size_t selected,
    LtRecBuf *out);
int32_t lt_rec_camera_verify_segments(
    LtRecStrView index_path,
    LtRecCameraIssueListHandle **out);
size_t lt_rec_camera_issue_list_count(const LtRecCameraIssueListHandle *handle);
int32_t lt_rec_camera_issue_list_get(
    const LtRecCameraIssueListHandle *handle,
    size_t index,
    LtRecStrView *path_out,
    LtRecStrView *message_out);
void lt_rec_camera_issue_list_destroy(LtRecCameraIssueListHandle *handle);

int32_t lt_rec_camera_extract_window(
    LtRecStrView index_path,
    LtRecStrView output_directory,
    uint64_t start_time_ns,
    uint64_t end_time_ns,
    LtRecPathListHandle **out);
size_t lt_rec_path_list_count(const LtRecPathListHandle *handle);
LtRecStrView lt_rec_path_list_at(const LtRecPathListHandle *handle, size_t index);
void lt_rec_path_list_destroy(LtRecPathListHandle *handle);

/* ==========================================================================
 * Recording Manager
 * ========================================================================== */

const char *lt_rec_state_name(int32_t state);

int32_t lt_rec_manager_create(
    const LtRecManagerCallbacks *callbacks,
    int64_t storage_probe_interval_ms,
    LtRecManagerHandle **out);
void lt_rec_manager_destroy(LtRecManagerHandle *handle);
int32_t lt_rec_manager_start(
    LtRecManagerHandle *handle,
    const LtRecSpecView *spec,
    LtRecStatusHandle **out);
int32_t lt_rec_manager_status(
    LtRecManagerHandle *handle,
    LtRecStatusHandle **out);
int32_t lt_rec_manager_stop(
    LtRecManagerHandle *handle,
    int64_t grace_period_ms,
    LtRecStatusHandle **out);

int32_t lt_rec_status_view(
    const LtRecStatusHandle *handle,
    LtRecStatusView *out);
int32_t lt_rec_status_child_at(
    const LtRecStatusHandle *handle,
    size_t child_index,
    LtRecChildStatusView *out);
LtRecStrView lt_rec_status_child_argv_at(
    const LtRecStatusHandle *handle,
    size_t child_index,
    size_t index);
LtRecStrView lt_rec_status_child_artifact_at(
    const LtRecStatusHandle *handle,
    size_t child_index,
    size_t index);
LtRecStrView lt_rec_status_child_selected_topic_at(
    const LtRecStatusHandle *handle,
    size_t child_index,
    size_t index);
LtRecStrView lt_rec_status_child_required_topic_at(
    const LtRecStatusHandle *handle,
    size_t child_index,
    size_t index);
void lt_rec_status_destroy(LtRecStatusHandle *handle);

#ifdef __cplusplus
}
#endif

#endif /* LINGTU_RECORDING_CORE_H_ */
