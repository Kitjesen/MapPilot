#ifndef LINGTU_MOTION_CORE_H_
#define LINGTU_MOTION_CORE_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LT_MOTION_CORE_ABI_VERSION 1u

#define LT_MOTION_OK                 0
#define LT_MOTION_ERR_NULL_PTR      (-1)
#define LT_MOTION_ERR_INVALID_ARG   (-2)
#define LT_MOTION_ERR_RUNTIME       (-3)
#define LT_MOTION_ERR_IO            (-4)
#define LT_MOTION_ERR_CALLBACK_ABORT (-5)
#define LT_MOTION_ERR_PANIC         (-255)

/* Writer gate reason codes */
#define LT_MOTION_WRITER_MISSING    0u
#define LT_MOTION_WRITER_SINGLE     1u
#define LT_MOTION_WRITER_AMBIGUOUS  2u

/* Command freshness reason codes */
#define LT_MOTION_FRESHNESS_ACCEPTED              0u
#define LT_MOTION_FRESHNESS_BOOT_MISMATCH         1u
#define LT_MOTION_FRESHNESS_PRODUCER_BOOT_MISSING 2u
#define LT_MOTION_FRESHNESS_FUTURE                3u
#define LT_MOTION_FRESHNESS_EXPIRED               4u

/* Action reason codes */
#define LT_MOTION_ACTION_COMMAND       0u
#define LT_MOTION_ACTION_WATCHDOG      1u
#define LT_MOTION_ACTION_INVALID_FRAME 2u
#define LT_MOTION_ACTION_NONFINITE     3u
#define LT_MOTION_ACTION_CONNECT_PROBE 4u
#define LT_MOTION_ACTION_FAULT         5u
#define LT_MOTION_ACTION_SHUTDOWN      6u

/* Body action codes */
#define LT_MOTION_BODY_ACTION_STAND   0u
#define LT_MOTION_BODY_ACTION_SIT     1u
#define LT_MOTION_BODY_ACTION_RECOVER 2u
#define LT_MOTION_BODY_ACTION_DAMP    3u

/* Posture codes */
#define LT_MOTION_POSTURE_UNKNOWN       0u
#define LT_MOTION_POSTURE_STANDING      1u
#define LT_MOTION_POSTURE_SITTING       2u
#define LT_MOTION_POSTURE_LYING         3u
#define LT_MOTION_POSTURE_DAMPING       4u
#define LT_MOTION_POSTURE_RECOVERING    5u
#define LT_MOTION_POSTURE_TRANSITIONING 6u

/* Profile switch stage codes (matches ProfileSwitch::Stage order) */
#define LT_MOTION_STAGE_IDLE             0u
#define LT_MOTION_STAGE_INSPECT          1u
#define LT_MOTION_STAGE_STOP             2u
#define LT_MOTION_STAGE_GROUND           3u
#define LT_MOTION_STAGE_DISABLE          4u
#define LT_MOTION_STAGE_CONFIRM_DISABLED 5u
#define LT_MOTION_STAGE_SWITCH           6u
#define LT_MOTION_STAGE_CONFIRM          7u
#define LT_MOTION_STAGE_ENABLE           8u
#define LT_MOTION_STAGE_CONFIRM_ENABLED  9u
#define LT_MOTION_STAGE_STAND            10u
#define LT_MOTION_STAGE_READY            11u
#define LT_MOTION_STAGE_UNSUPPORTED      12u
#define LT_MOTION_STAGE_FAILED           13u
#define LT_MOTION_STAGE_AWAIT_ENABLE     14u

/* ==========================================================================
 * ABI Version, Diagnostics & Struct Size Probes
 * ========================================================================== */

uint32_t lt_motion_core_abi_version(void);
const char *lt_motion_last_error(void);
int32_t lt_motion_last_error_code(void);
void lt_motion_clear_error(void);

size_t lt_motion_str_size(void);
size_t lt_motion_limits_size(void);
size_t lt_motion_velocity_size(void);
size_t lt_motion_action_size(void);
size_t lt_motion_counters_size(void);
size_t lt_motion_core_state_size(void);
size_t lt_motion_freshness_config_size(void);
size_t lt_motion_freshness_state_size(void);
size_t lt_motion_freshness_input_size(void);
size_t lt_motion_freshness_decision_size(void);
size_t lt_motion_writer_decision_size(void);
size_t lt_motion_config_view_size(void);
size_t lt_motion_control_state_view_size(void);
size_t lt_motion_body_result_view_size(void);
size_t lt_motion_profile_state_in_size(void);
size_t lt_motion_profile_body_ops_size(void);
size_t lt_motion_posture_state_in_size(void);
size_t lt_motion_posture_body_ops_size(void);
size_t lt_motion_status_input_size(void);

/* ==========================================================================
 * Shared Value Types & Owned Byte Handle
 * ========================================================================== */

typedef struct LtMotionStr {
  const char *ptr;
  size_t len;
} LtMotionStr;

typedef struct LtMotionVelocity {
  double vx_mps;
  double vy_mps;
  double yaw_rps;
} LtMotionVelocity;

typedef struct LtMotionLimits {
  double max_linear_mps;
  double max_angular_rps;
  int64_t command_timeout_ns;
} LtMotionLimits;

typedef struct LtMotionAction {
  LtMotionVelocity velocity;
  uint32_t reason;
  uint32_t _pad;
} LtMotionAction;

typedef struct LtMotionCounters {
  uint64_t received;
  uint64_t accepted;
  uint64_t rejected_frame;
  uint64_t rejected_nonfinite;
  uint64_t watchdog_stops;
  uint64_t invalid_stops;
} LtMotionCounters;

typedef struct LtMotionCapabilities {
  uint8_t stand;
  uint8_t sit;
  uint8_t recover;
  uint8_t damp;
  uint8_t motor_power;
  uint8_t external_control;
  uint8_t _pad[2];
} LtMotionCapabilities;

typedef struct LtMotionBodyState {
  uint8_t fresh;
  uint8_t velocity_available;
  uint8_t odometry_position_available;
  uint8_t height_available;
  uint32_t posture;
  int64_t observed_at_ns;
  LtMotionVelocity velocity;
  double odometry_position_m[3];
  double height_m;
} LtMotionBodyState;

typedef struct LtMotionControlStateView {
  uint8_t connected;
  uint8_t ready;
  uint8_t motors_enabled;
  uint8_t critical_fault;
  uint8_t control_assured;
  uint8_t lease_valid;
  uint8_t initial_zero_acknowledged;
  uint8_t _pad;
  uint32_t lease_remaining_ms;
  uint32_t _pad2;
  uint64_t accepted_sequence;
  LtMotionStr fsm;
  LtMotionStr reason;
  LtMotionStr owner;
  LtMotionStr owner_id;
} LtMotionControlStateView;

typedef struct LtMotionBodyResultView {
  uint8_t ok;
  uint8_t transport_ok;
  uint8_t accepted;
  uint8_t stop_confirmed;
  uint32_t calls;
  LtMotionStr error;
  LtMotionControlStateView state;
} LtMotionBodyResultView;

typedef struct LtMotionBytesHandle LtMotionBytesHandle;
const uint8_t *lt_motion_bytes_data(const LtMotionBytesHandle *handle);
size_t lt_motion_bytes_len(const LtMotionBytesHandle *handle);
void lt_motion_bytes_destroy(LtMotionBytesHandle *handle);

/* ==========================================================================
 * 1. CmdVel Writer Exclusivity Gate
 * ========================================================================== */

typedef struct LtMotionWriterDecision {
  uint8_t ready;
  uint8_t requires_stop;
  uint8_t _pad[2];
  uint32_t matched_writers;
  uint32_t reason;
} LtMotionWriterDecision;

uint32_t lt_motion_writer_reason(uint32_t matched_writers);
int32_t lt_motion_writer_gate_update(
    uint8_t *ready_inout,
    uint32_t matched_writers,
    LtMotionWriterDecision *out);
int32_t lt_motion_writer_gate_reset(uint8_t *ready_inout);

/* ==========================================================================
 * 2. Command Freshness Gate
 * ========================================================================== */

typedef struct LtMotionFreshnessConfig {
  int64_t max_age_ns;
  LtMotionStr expected_host_boot_id;
  uint8_t cross_board_clock;
  uint8_t _pad[7];
} LtMotionFreshnessConfig;

typedef struct LtMotionFreshnessState {
  LtMotionStr anchored_producer_boot_id;
  int64_t min_offset_ns;
  int64_t last_source_boottime_ns;
  uint8_t has_offset;
  uint8_t update_anchored_producer;
  uint8_t _pad[6];
} LtMotionFreshnessState;

typedef struct LtMotionFreshnessInput {
  LtMotionStr host_boot_id;
  LtMotionStr producer_boot_id;
  int64_t source_boottime_ns;
  int64_t receive_boottime_ns;
} LtMotionFreshnessInput;

typedef struct LtMotionFreshnessDecision {
  uint8_t accepted;
  uint8_t _pad[3];
  uint32_t reason;
} LtMotionFreshnessDecision;

int32_t lt_motion_freshness_validate_config(
    int64_t max_age_ns,
    LtMotionStr expected_host_boot_id);
int32_t lt_motion_freshness_evaluate(
    const LtMotionFreshnessConfig *cfg,
    LtMotionFreshnessState *state,
    const LtMotionFreshnessInput *input,
    LtMotionFreshnessDecision *out);
const char *lt_motion_freshness_reason_name(uint32_t reason);

/* ==========================================================================
 * 3. Motion Safety Core (State Projection + Opaque Handle Lifecycle)
 * ========================================================================== */

typedef struct LtMotionCoreState {
  LtMotionLimits limits;
  LtMotionCounters counters;
  LtMotionVelocity last_velocity;
  int64_t last_command_ns;
  uint8_t active;
  uint8_t has_pending;
  uint8_t _pad[6];
  LtMotionAction pending;
} LtMotionCoreState;

int32_t lt_motion_core_validate_limits(const LtMotionLimits *limits);
int32_t lt_motion_core_accept_payload(
    LtMotionCoreState *state,
    LtMotionStr frame,
    double vx,
    double vy,
    double wz,
    int64_t now_ns,
    uint8_t *has_action_out,
    LtMotionAction *action_out);
int32_t lt_motion_core_poll(
    LtMotionCoreState *state,
    int64_t now_ns,
    uint8_t *has_action_out,
    LtMotionAction *action_out);
int32_t lt_motion_core_take(
    LtMotionCoreState *state,
    int64_t now_ns,
    uint8_t *has_action_out,
    LtMotionAction *action_out);
int32_t lt_motion_core_force_stop(
    LtMotionCoreState *state,
    uint32_t reason,
    LtMotionAction *action_out);
int32_t lt_motion_core_reset(LtMotionCoreState *state);
int64_t lt_motion_core_transfer_time(
    int64_t received_at_ns,
    int64_t receive_boottime_ns,
    int64_t source_boottime_ns);
uint8_t lt_motion_supported_body_frame(LtMotionStr frame);
const char *lt_motion_action_reason_name(uint32_t reason);

typedef struct LtMotionCoreHandle LtMotionCoreHandle;
LtMotionCoreHandle *lt_motion_core_create(
    const LtMotionLimits *limits,
    LtMotionStr expected_host_boot_id);
void lt_motion_core_destroy(LtMotionCoreHandle *handle);
int32_t lt_motion_core_handle_reset(LtMotionCoreHandle *handle);
int32_t lt_motion_core_handle_accept(
    LtMotionCoreHandle *handle,
    LtMotionStr frame,
    double vx,
    double vy,
    double wz,
    int64_t now_ns,
    uint8_t *has_action_out,
    LtMotionAction *action_out);
int32_t lt_motion_core_handle_accept_fresh(
    LtMotionCoreHandle *handle,
    const LtMotionFreshnessInput *freshness,
    LtMotionStr frame,
    double vx,
    double vy,
    double wz,
    int64_t received_at_ns,
    LtMotionFreshnessDecision *freshness_out,
    uint8_t *has_action_out,
    LtMotionAction *action_out);
int32_t lt_motion_core_handle_poll(
    LtMotionCoreHandle *handle,
    int64_t now_ns,
    uint8_t *has_action_out,
    LtMotionAction *action_out);
int32_t lt_motion_core_handle_take(
    LtMotionCoreHandle *handle,
    int64_t now_ns,
    uint8_t *has_action_out,
    LtMotionAction *action_out);

/* ==========================================================================
 * 4. Configuration Loader
 * ========================================================================== */

typedef const char *(*LtMotionEnvGetFn)(const char *name, void *ctx);

typedef struct LtMotionConfigView {
  LtMotionStr robot;
  LtMotionStr network_interface;
  LtMotionStr host;
  LtMotionStr tls_ca_file;
  LtMotionStr tls_cert_file;
  LtMotionStr tls_key_file;
  LtMotionStr tls_server_name;
  LtMotionStr stairs_up_profile;
  LtMotionStr stairs_down_profile;
  LtMotionStr status_file;
  int32_t domain_id;
  uint16_t port;
  uint8_t help;
  uint8_t _pad;
  LtMotionLimits limits;
  double tilt_limit_deg;
  double poll_hz;
  int64_t rpc_timeout_ms;
  int64_t reconnect_delay_ms;
} LtMotionConfigView;

typedef struct LtMotionConfigHandle LtMotionConfigHandle;
LtMotionConfigHandle *lt_motion_config_load(
    LtMotionEnvGetFn env_get,
    void *env_ctx,
    const char *const *argv,
    size_t argc);
int32_t lt_motion_config_view(
    const LtMotionConfigHandle *handle,
    LtMotionConfigView *out);
void lt_motion_config_destroy(LtMotionConfigHandle *handle);
const char *lt_motion_config_usage(void);

/* ==========================================================================
 * 5. Callback Sinks for Body Interface Vtables
 * ========================================================================== */

typedef struct LtMotionBodyResultSink LtMotionBodyResultSink;
typedef struct LtMotionProfileReadSink LtMotionProfileReadSink;
typedef struct LtMotionExternalStateSink LtMotionExternalStateSink;

void lt_motion_body_result_set(
    LtMotionBodyResultSink *sink,
    const LtMotionBodyResultView *result);

void lt_motion_profile_read_set(
    LtMotionProfileReadSink *sink,
    uint8_t supported,
    uint8_t fresh,
    uint8_t grounded,
    uint8_t requires_grounded,
    uint8_t requires_disabled,
    uint8_t has_motors_enabled,
    uint8_t motors_enabled,
    uint8_t control_free,
    uint8_t critical_fault,
    LtMotionStr current,
    LtMotionStr reason);
void lt_motion_profile_read_push_avail(
    LtMotionProfileReadSink *sink,
    LtMotionStr name);

void lt_motion_external_state_set(
    LtMotionExternalStateSink *sink,
    LtMotionStr session_id,
    uint8_t selected,
    uint8_t active,
    uint8_t motors_enabled,
    uint64_t last_sequence,
    LtMotionStr reason,
    uint64_t input_window,
    uint8_t fresh,
    uint32_t joint_count,
    uint8_t motor_disable_confirmed);

/* ==========================================================================
 * 6. Profile Switch State Machine
 * ========================================================================== */

typedef struct LtMotionProfileStateIn {
  LtMotionStr up;
  LtMotionStr down;
  LtMotionStr previous_profile;
  LtMotionStr task_id;
  LtMotionStr requirement;
  LtMotionStr phase;
  LtMotionStr requested_profile;
  LtMotionStr active_profile;
  LtMotionStr reason;
  uint32_t stage;
  uint8_t posture_requested;
  uint8_t stopped;
  uint8_t motion_changed;
  uint8_t paused;
  int64_t last_request_ns;
  int64_t next_step_ns;
  uint8_t has_initial_motors_enabled;
  uint8_t initial_motors_enabled;
  uint8_t _pad[6];
} LtMotionProfileStateIn;

typedef struct LtMotionProfileBodyOps {
  void *ctx;
  uint8_t (*aborted)(void *ctx);
  void (*read_profile)(void *ctx, LtMotionProfileReadSink *sink);
  uint32_t (*body_posture)(void *ctx);
  void (*stop)(void *ctx, LtMotionBodyResultSink *sink);
  void (*act)(void *ctx, uint32_t action, LtMotionBodyResultSink *sink);
  void (*motor_power)(void *ctx, uint8_t enabled, LtMotionBodyResultSink *sink);
  void (*switch_profile)(void *ctx, LtMotionStr name, LtMotionBodyResultSink *sink);
  void (*refresh)(void *ctx, LtMotionBodyResultSink *sink);
} LtMotionProfileBodyOps;

typedef struct LtMotionProfileOutHandle LtMotionProfileOutHandle;

LtMotionProfileOutHandle *lt_motion_profile_request(
    const LtMotionProfileStateIn *state,
    LtMotionStr task_id,
    LtMotionStr requirement,
    int64_t now_ns);
LtMotionProfileOutHandle *lt_motion_profile_step(
    const LtMotionProfileStateIn *state,
    const LtMotionProfileBodyOps *ops,
    int64_t now_ns,
    uint8_t zero_command);
LtMotionProfileOutHandle *lt_motion_profile_cancel(
    const LtMotionProfileStateIn *state,
    LtMotionStr reason);
LtMotionProfileOutHandle *lt_motion_profile_reset_blocked(
    const LtMotionProfileStateIn *state);
uint8_t lt_motion_profile_holds_motion(uint32_t stage, uint8_t motion_changed);
int32_t lt_motion_profile_out_view(
    const LtMotionProfileOutHandle *handle,
    LtMotionProfileStateIn *out);
void lt_motion_profile_out_destroy(LtMotionProfileOutHandle *handle);

/* ==========================================================================
 * 7. Posture, Motor Gate, Public Profile & External Control State Machine
 * ========================================================================== */

typedef struct LtMotionPostureRequestView {
  LtMotionStr producer_boot_id;
  LtMotionStr client_id;
  LtMotionStr request_id;
  LtMotionStr profile_name;
  LtMotionStr external_session_id;
  int32_t action;
  int32_t phase;
} LtMotionPostureRequestView;

typedef struct LtMotionPostureAckView {
  LtMotionPostureRequestView request;
  LtMotionStr reason;
  uint8_t final_result;
  uint8_t accepted;
  uint8_t _pad[6];
} LtMotionPostureAckView;

typedef struct LtMotionPostureStateIn {
  uint8_t has_preparing;
  uint8_t hold;
  uint8_t resume_when_standing;
  uint8_t _pad[5];
  int64_t accepted_at_ns;
  LtMotionPostureRequestView preparing;
  const LtMotionPostureAckView *completed;
  size_t completed_len;
} LtMotionPostureStateIn;

typedef struct LtMotionPostureBodyOps {
  void *ctx;
  uint8_t (*aborted)(void *ctx);
  int64_t (*now_ns)(void *ctx);
  void (*capabilities)(void *ctx, LtMotionCapabilities *out);
  void (*external_state)(void *ctx, LtMotionExternalStateSink *sink);
  uint8_t (*external_selected)(void *ctx);
  void (*inspect_control)(void *ctx, LtMotionBodyResultSink *sink);
  void (*stop)(void *ctx, LtMotionBodyResultSink *sink);
  void (*act)(void *ctx, uint32_t action, LtMotionBodyResultSink *sink);
  void (*motor_power)(void *ctx, uint8_t enabled, LtMotionBodyResultSink *sink);
  void (*read_profile)(void *ctx, LtMotionProfileReadSink *sink);
  void (*switch_profile)(void *ctx, LtMotionStr name, LtMotionBodyResultSink *sink);
  void (*enter_external)(void *ctx, LtMotionStr session, LtMotionBodyResultSink *sink);
  void (*enable_external)(void *ctx, LtMotionBodyResultSink *sink);
  void (*exit_external)(void *ctx, LtMotionBodyResultSink *sink);
} LtMotionPostureBodyOps;

typedef struct LtMotionPostureOutHandle LtMotionPostureOutHandle;

LtMotionPostureOutHandle *lt_motion_posture_request(
    const LtMotionPostureStateIn *state,
    const LtMotionPostureRequestView *request,
    const LtMotionPostureBodyOps *ops,
    LtMotionStr zero_producer,
    uint8_t fresh_zero,
    uint8_t profile_busy);
int32_t lt_motion_posture_out_reply(
    const LtMotionPostureOutHandle *handle,
    LtMotionPostureAckView *ack_out,
    uint8_t *new_request_out,
    uint8_t *has_result_out,
    LtMotionBodyResultView *result_out);
int32_t lt_motion_posture_out_state(
    const LtMotionPostureOutHandle *handle,
    uint8_t *hold_out,
    uint8_t *resume_out,
    int64_t *accepted_at_ns_out,
    uint8_t *has_preparing_out,
    LtMotionPostureRequestView *preparing_out,
    size_t *completed_len_out);
int32_t lt_motion_posture_out_completed(
    const LtMotionPostureOutHandle *handle,
    size_t index,
    LtMotionPostureAckView *ack_out);
void lt_motion_posture_out_destroy(LtMotionPostureOutHandle *handle);

int32_t lt_motion_posture_observe_body(
    uint8_t *hold_inout,
    uint8_t *resume_inout,
    int64_t accepted_at_ns,
    uint8_t fresh,
    int64_t observed_at_ns,
    uint32_t posture);

/* ==========================================================================
 * 8. Status Telemetry Tracking & Atomic JSON Writer
 * ========================================================================== */

typedef struct LtMotionFreshnessStats {
  uint64_t accepted;
  uint64_t rejected;
  uint64_t boot_mismatch;
  uint64_t producer_boot_missing;
  uint64_t future;
  uint64_t expired;
} LtMotionFreshnessStats;

typedef struct LtMotionVelocityTracking {
  LtMotionVelocity last_motion_command;
  LtMotionVelocity last_observed_velocity;
  uint8_t last_observed_velocity_available;
  uint8_t _pad[7];
  uint64_t velocity_tracking_samples;
  double commanded_linear_speed_sum;
  double observed_linear_speed_sum;
} LtMotionVelocityTracking;

typedef struct LtMotionRunPod {
  uint8_t available;
  uint8_t active;
  uint8_t start_position_available;
  uint8_t end_position_available;
  uint8_t last_observed_velocity_available;
  uint8_t _pad[3];
  uint64_t id;
  double start_s;
  double end_s;
  double start_position_m[3];
  double end_position_m[3];
  uint64_t command_samples;
  uint64_t observed_samples;
  double commanded_distance_m;
  double observed_velocity_distance_m;
  double last_commanded_linear_mps;
  double last_observed_linear_mps;
} LtMotionRunPod;

typedef struct LtMotionOutputState {
  LtMotionVelocityTracking tracking;
  uint64_t motion_run_count;
  LtMotionRunPod current_run;
  LtMotionRunPod last_completed_run;
  uint8_t run_completed;
  uint8_t run_started;
  uint8_t _pad[6];
} LtMotionOutputState;

typedef struct LtMotionHealthView {
  uint8_t fresh;
  uint8_t healthy;
  uint8_t _pad[2];
  uint32_t fault_code;
  LtMotionStr reason;
} LtMotionHealthView;

typedef struct LtMotionAdapterView {
  LtMotionStr name;
  LtMotionStr protocol;
  LtMotionStr target;
  LtMotionStr control_owner;
  LtMotionStr control_owner_id;
  uint8_t state_code_available;
  uint8_t _pad[3];
  uint32_t state_code;
} LtMotionAdapterView;

typedef struct LtMotionStatusInput {
  LtMotionStr dds_topic;
  LtMotionStr dds_wire_topic;
  int32_t domain_id;
  uint32_t matched_cmd_vel_writers;
  int64_t rpc_timeout_ms;
  LtMotionLimits limits;
  uint8_t core_active;
  uint8_t connected;
  uint8_t ready;
  uint8_t cmd_vel_writer_ready;
  uint8_t zero_output;
  uint8_t _pad[3];
  double stamp_s;
  LtMotionCounters core_counters;
  LtMotionVelocity core_last_velocity;
  LtMotionCapabilities capabilities;
  LtMotionControlStateView control;
  LtMotionBodyState body;
  LtMotionHealthView health;
  LtMotionAdapterView adapter;
  uint64_t dds_samples;
  uint64_t backend_calls;
  uint64_t backend_errors;
  uint64_t commands_sent;
  uint64_t zeros_sent;
  uint64_t command_rejections;
  uint64_t lease_refreshes;
  uint64_t lease_rejections;
  uint64_t cmd_vel_writer_faults;
  LtMotionFreshnessStats freshness_stats;
  double last_receive_s;
  double last_send_s;
  LtMotionStr last_reason;
  LtMotionStr last_output_kind;
  LtMotionStr cmd_vel_writer_reason;
  LtMotionStr last_freshness_reason;
  LtMotionStr last_error;
  LtMotionVelocityTracking velocity_tracking;
  LtMotionRunPod current_run;
  LtMotionStr current_run_end_output_kind;
  LtMotionRunPod last_completed_run;
  LtMotionStr last_completed_run_end_output_kind;
} LtMotionStatusInput;

int32_t lt_motion_record_freshness(
    LtMotionFreshnessStats *stats,
    uint8_t accepted,
    uint32_t reason,
    const char **reason_name_out);
int32_t lt_motion_record_velocity_tracking(
    LtMotionVelocityTracking *tracking,
    const LtMotionVelocity *command,
    const LtMotionVelocity *body_vel,
    uint8_t body_vel_available);
int32_t lt_motion_record_motion_output(
    LtMotionOutputState *state,
    const LtMotionVelocity *command,
    const LtMotionBodyState *body,
    double stamp_s);
LtMotionBytesHandle *lt_motion_format_status_json(const LtMotionStatusInput *input);
int32_t lt_motion_write_status_file(
    LtMotionStr path,
    const LtMotionStatusInput *input);

#ifdef __cplusplus
}
#endif

#endif /* LINGTU_MOTION_CORE_H_ */
