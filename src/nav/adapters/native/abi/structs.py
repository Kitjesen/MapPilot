"""C ABI ctypes struct layouts for liblingtu_nav_client."""

from __future__ import annotations

import ctypes

NATIVE_COMMAND_ABI_VERSION = 15

NATIVE_MAP_SCENE_MAX_POINTS_PER_LAYER = 300_000
NATIVE_MAP_SCENE_MAX_TOTAL_POINTS = 800_000
NATIVE_MAP_SCENE_MAX_GRID_CELLS_PER_LAYER = 1_000_000
NATIVE_MAP_SCENE_MAX_TOTAL_GRID_CELLS = 4_000_000
NATIVE_MAP_SCENE_MAX_PAYLOAD_BYTES = 32 * 1024 * 1024
NATIVE_TRAVERSABILITY_MAX_CELLS = 1_000_000
NATIVE_JOINT_STATE_MAX_JOINTS = 12
NATIVE_SEMANTIC_VIEW_MAX_VIEWS = 256
NATIVE_SEMANTIC_VIEW_MAX_CANDIDATES = 16


class _NativeExternalJoint(ctypes.Structure):
    _fields_ = [(k, ctypes.c_double) for k in ("q", "dq", "kp", "kd", "tau")]


class _NativeSlamCommandResponse(ctypes.Structure):
    _fields_ = [
        ("success", ctypes.c_int32),
        ("map_loaded", ctypes.c_int32),
        ("request_id", ctypes.c_char * 128),
        ("action", ctypes.c_char * 64),
        ("engine", ctypes.c_char * 64),
        ("state", ctypes.c_char * 64),
        ("message", ctypes.c_char * 256),
        ("quality", ctypes.c_double),
    ]


class _NativeExternalState(ctypes.Structure):
    _fields_ = [
        ("session_id", ctypes.c_char * 129),
        ("selected", ctypes.c_uint8),
        ("active", ctypes.c_uint8),
        ("motors_enabled", ctypes.c_uint8),
        ("fresh", ctypes.c_uint8),
        ("last_sequence", ctypes.c_uint64),
        ("joint_count", ctypes.c_uint32),
        ("reason", ctypes.c_char * 257),
        ("input_window", ctypes.c_uint64),
        ("motor_disable_confirmed", ctypes.c_uint8),
    ]


class _NativeJointState(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", ctypes.c_double),
        ("robot_model", ctypes.c_char * 32),
        ("joint_count", ctypes.c_uint32),
        ("names", (ctypes.c_char * 64) * NATIVE_JOINT_STATE_MAX_JOINTS),
        ("position", ctypes.c_double * NATIVE_JOINT_STATE_MAX_JOINTS),
        ("velocity", ctypes.c_double * NATIVE_JOINT_STATE_MAX_JOINTS),
        ("effort", ctypes.c_double * NATIVE_JOINT_STATE_MAX_JOINTS),
    ]


class _NativeOperatorMotionStatus(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", ctypes.c_double),
        ("active_source_id", ctypes.c_char * 129),
        ("active_source_epoch", ctypes.c_uint64),
        ("has_active_authority", ctypes.c_int32),
        ("holding", ctypes.c_int32),
        ("has_active_sample", ctypes.c_int32),
        ("last_sample_sequence", ctypes.c_uint64),
        ("admitted_sequence", ctypes.c_uint64),
        ("final_output_sequence", ctypes.c_uint64),
        ("authority_reason", ctypes.c_char * 256),
        ("input_gate_reason", ctypes.c_char * 128),
        ("received_age_ms", ctypes.c_double),
        ("fresh", ctypes.c_int32),
    ]


class _NativeNavigationState(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", ctypes.c_double),
        ("frame_id", ctypes.c_char * 32),
        ("boot_id", ctypes.c_char * 128),
        ("sequence", ctypes.c_ulonglong),
        ("control_mode", ctypes.c_int32),
        ("teleop_local_planner", ctypes.c_int32),
        ("lifecycle_state", ctypes.c_int32),
        ("active_task_id", ctypes.c_char * 128),
        ("active_request_id", ctypes.c_char * 128),
        ("goal_epoch", ctypes.c_ulonglong),
        ("map_id", ctypes.c_char * 128),
        ("map_content_epoch", ctypes.c_int64),
        ("planning_state", ctypes.c_int32),
        ("execution_state", ctypes.c_int32),
        ("recovery_state", ctypes.c_int32),
        ("progress", ctypes.c_float),
        ("authority", ctypes.c_char * 32),
        ("hold_reason", ctypes.c_char * 128),
        ("failure_code", ctypes.c_char * 128),
    ]


class _NativeNavigationGoalStatus(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", ctypes.c_double),
        ("frame_id", ctypes.c_char * 32),
        ("boot_id", ctypes.c_char * 128),
        ("sequence", ctypes.c_ulonglong),
        ("task_id", ctypes.c_char * 128),
        ("request_id", ctypes.c_char * 128),
        ("state", ctypes.c_int32),
        ("goal_epoch", ctypes.c_ulonglong),
        ("reason", ctypes.c_char * 256),
    ]


class _NativeNavigationCommandReceipt(ctypes.Structure):
    _fields_ = [
        ("task_id", ctypes.c_char * 128),
        ("request_id", ctypes.c_char * 128),
        ("accepted", ctypes.c_int32),
        ("kind", ctypes.c_int32),
        ("reason", ctypes.c_char * 256),
        ("endpoint_timestamp_s", ctypes.c_double),
    ]


class _NativeInspectionTaskEvent(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", ctypes.c_double),
        ("frame_id", ctypes.c_char * 32),
        ("boot_id", ctypes.c_char * 128),
        ("event_sequence", ctypes.c_ulonglong),
        ("kind", ctypes.c_int32),
        ("task_id", ctypes.c_char * 128),
        ("request_id", ctypes.c_char * 128),
        ("state", ctypes.c_int32),
        ("map_id", ctypes.c_char * 128),
        ("map_content_epoch", ctypes.c_int64),
        ("route_id", ctypes.c_char * 128),
        ("route_revision", ctypes.c_ulonglong),
        ("point_index", ctypes.c_uint32),
        ("point_count", ctypes.c_uint32),
        ("loop_index", ctypes.c_uint32),
        ("retry_count", ctypes.c_uint32),
        ("action", ctypes.c_char * 128),
        ("action_request_id", ctypes.c_char * 128),
        ("evidence_id", ctypes.c_char * 128),
        ("reason", ctypes.c_char * 256),
    ]


class _NativeExplorationCommandReceipt(ctypes.Structure):
    _fields_ = [
        ("accepted", ctypes.c_int32),
        ("request_id", ctypes.c_char * 128),
        ("exploration_run_id", ctypes.c_char * 128),
        ("reason", ctypes.c_char * 256),
        ("duplicate", ctypes.c_int32),
    ]


class _NativeExplorationRunEvent(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", ctypes.c_double),
        ("frame_id", ctypes.c_char * 32),
        ("boot_id", ctypes.c_char * 128),
        ("event_sequence", ctypes.c_ulonglong),
        ("kind", ctypes.c_int32),
        ("exploration_run_id", ctypes.c_char * 128),
        ("start_request_id", ctypes.c_char * 128),
        ("command_request_id", ctypes.c_char * 128),
        ("product_session_id", ctypes.c_char * 128),
        ("state", ctypes.c_int32),
        ("route", ctypes.c_char * 32),
        ("map_id", ctypes.c_char * 128),
        ("map_content_epoch", ctypes.c_int64),
        ("reason", ctypes.c_char * 256),
        ("motion_stop_confirmed", ctypes.c_int32),
        ("motion_stop_reason", ctypes.c_char * 256),
    ]


class _NativePathPoint(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_double),
        ("y", ctypes.c_double),
        ("z", ctypes.c_double),
    ]


class _NativePathHeader(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", ctypes.c_double),
        ("frame_id", ctypes.c_char * 32),
        ("receive_sequence", ctypes.c_ulonglong),
        ("point_count", ctypes.c_ulonglong),
    ]


class _NativePlanResult(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", ctypes.c_double),
        ("frame_id", ctypes.c_char * 32),
        ("request_id", ctypes.c_char * 128),
        ("feasible", ctypes.c_int32),
        ("start_valid", ctypes.c_int32),
        ("reason", ctypes.c_char * 256),
        ("elapsed_ms", ctypes.c_double),
        ("planner", ctypes.c_char * 64),
        ("start", _NativePathPoint),
        ("goal", _NativePathPoint),
        ("point_count", ctypes.c_ulonglong),
    ]


class _NativeSemanticCameraView(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_double),
        ("y", ctypes.c_double),
        ("yaw", ctypes.c_double),
        ("range_m", ctypes.c_double),
        ("horizontal_fov_rad", ctypes.c_double),
    ]


class _NativeSemanticViewCandidate(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_double),
        ("y", ctypes.c_double),
        ("z", ctypes.c_double),
        ("yaw", ctypes.c_double),
        ("score", ctypes.c_double),
        ("route_cost_m", ctypes.c_double),
        ("visible_cells", ctypes.c_uint32),
    ]


class _NativeSemanticViewResult(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", ctypes.c_double),
        ("frame_id", ctypes.c_char * 32),
        ("request_id", ctypes.c_char * 128),
        ("boot_id", ctypes.c_char * 128),
        ("map_id", ctypes.c_char * 128),
        ("map_content_epoch", ctypes.c_int64),
        ("frame_epoch", ctypes.c_ulonglong),
        ("reference_z", ctypes.c_double),
        ("available", ctypes.c_int32),
        ("geometry_exhausted", ctypes.c_int32),
        ("reason", ctypes.c_char * 256),
        ("candidate_count", ctypes.c_uint32),
        (
            "candidates",
            _NativeSemanticViewCandidate * NATIVE_SEMANTIC_VIEW_MAX_CANDIDATES,
        ),
    ]


class _NativeTraversabilityGridHeader(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", ctypes.c_double),
        ("frame_id", ctypes.c_char * 32),
        ("receive_sequence", ctypes.c_ulonglong),
        ("reset_epoch", ctypes.c_ulonglong),
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
        ("resolution", ctypes.c_float),
        ("origin_x", ctypes.c_double),
        ("origin_y", ctypes.c_double),
        ("origin_z", ctypes.c_double),
        ("yaw", ctypes.c_double),
        ("cell_count", ctypes.c_ulonglong),
    ]


class _NativeMapScenePoint(ctypes.Structure):
    _fields_ = [
        ("x", ctypes.c_float),
        ("y", ctypes.c_float),
        ("z", ctypes.c_float),
        ("intensity", ctypes.c_float),
    ]


class _NativeOperatorMotionReceipt(ctypes.Structure):
    _fields_ = [
        ("accepted", ctypes.c_int32),
        ("action", ctypes.c_int32),
        ("request_id", ctypes.c_char * 128),
        ("source_id", ctypes.c_char * 128),
        ("source_epoch", ctypes.c_ulonglong),
        ("source_sequence", ctypes.c_ulonglong),
        ("accepted_sequence", ctypes.c_ulonglong),
        ("final_output_sequence", ctypes.c_ulonglong),
        ("endpoint_timestamp_s", ctypes.c_double),
        ("reason", ctypes.c_char * 256),
    ]


class _NativeMapSceneGridHeader(ctypes.Structure):
    _fields_ = [
        ("width", ctypes.c_uint32),
        ("height", ctypes.c_uint32),
        ("resolution", ctypes.c_float),
        ("origin_x", ctypes.c_double),
        ("origin_y", ctypes.c_double),
        ("origin_z", ctypes.c_double),
        ("origin_qx", ctypes.c_double),
        ("origin_qy", ctypes.c_double),
        ("origin_qz", ctypes.c_double),
        ("origin_qw", ctypes.c_double),
        ("cell_count", ctypes.c_ulonglong),
    ]


class _NativeMapSceneHeader(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", ctypes.c_double),
        ("frame_id", ctypes.c_char * 32),
        ("producer_boot_id", ctypes.c_char * 128),
        ("receive_sequence", ctypes.c_ulonglong),
        ("reset_epoch", ctypes.c_ulonglong),
        ("observation_sequence", ctypes.c_ulonglong),
        ("generation", ctypes.c_ulonglong),
        ("live", ctypes.c_int32),
        ("sensor_x", ctypes.c_double),
        ("sensor_y", ctypes.c_double),
        ("sensor_z", ctypes.c_double),
        ("sensor_qx", ctypes.c_double),
        ("sensor_qy", ctypes.c_double),
        ("sensor_qz", ctypes.c_double),
        ("sensor_qw", ctypes.c_double),
        ("payload_bytes", ctypes.c_ulonglong),
        ("live_point_count", ctypes.c_ulonglong),
        ("voxel_point_count", ctypes.c_ulonglong),
        ("accumulated_point_count", ctypes.c_ulonglong),
        ("occupancy", _NativeMapSceneGridHeader),
        ("elevation", _NativeMapSceneGridHeader),
        ("esdf", _NativeMapSceneGridHeader),
        ("surface_projection", _NativeMapSceneGridHeader),
        ("ground_height", _NativeMapSceneGridHeader),
        ("ground_roughness", _NativeMapSceneGridHeader),
        ("ground_support", _NativeMapSceneGridHeader),
    ]


class _NativeMapSceneBuffers(ctypes.Structure):
    _fields_ = [
        ("live_points", ctypes.POINTER(_NativeMapScenePoint)),
        ("live_point_capacity", ctypes.c_ulonglong),
        ("voxel_points", ctypes.POINTER(_NativeMapScenePoint)),
        ("voxel_point_capacity", ctypes.c_ulonglong),
        ("accumulated_points", ctypes.POINTER(_NativeMapScenePoint)),
        ("accumulated_point_capacity", ctypes.c_ulonglong),
        ("occupancy_cells", ctypes.POINTER(ctypes.c_float)),
        ("occupancy_cell_capacity", ctypes.c_ulonglong),
        ("elevation_cells", ctypes.POINTER(ctypes.c_float)),
        ("elevation_cell_capacity", ctypes.c_ulonglong),
        ("esdf_cells", ctypes.POINTER(ctypes.c_float)),
        ("esdf_cell_capacity", ctypes.c_ulonglong),
        ("surface_projection_cells", ctypes.POINTER(ctypes.c_float)),
        ("surface_projection_cell_capacity", ctypes.c_ulonglong),
        ("ground_height_cells", ctypes.POINTER(ctypes.c_float)),
        ("ground_height_cell_capacity", ctypes.c_ulonglong),
        ("ground_roughness_cells", ctypes.POINTER(ctypes.c_float)),
        ("ground_roughness_cell_capacity", ctypes.c_ulonglong),
        ("ground_support_cells", ctypes.POINTER(ctypes.c_float)),
        ("ground_support_cell_capacity", ctypes.c_ulonglong),
    ]


class _NativeMapSceneHealth(ctypes.Structure):
    _fields_ = [
        ("received_samples", ctypes.c_ulonglong),
        ("valid_samples", ctypes.c_ulonglong),
        ("stale_samples", ctypes.c_ulonglong),
        ("invalid_samples", ctypes.c_ulonglong),
        ("capacity_rejections", ctypes.c_ulonglong),
        ("replaced_samples", ctypes.c_ulonglong),
        ("consumer_buffer_retries", ctypes.c_ulonglong),
        ("last_receive_sequence", ctypes.c_ulonglong),
        ("last_generation", ctypes.c_ulonglong),
        ("last_sample_timestamp_s", ctypes.c_double),
        ("pending", ctypes.c_int32),
        ("last_error", ctypes.c_char * 256),
        ("state_received_samples", ctypes.c_ulonglong),
        ("state_valid_samples", ctypes.c_ulonglong),
        ("state_stale_samples", ctypes.c_ulonglong),
        ("state_invalid_samples", ctypes.c_ulonglong),
        ("state_timestamp_s", ctypes.c_double),
        ("state_producer_boot_id", ctypes.c_char * 128),
        ("state_received", ctypes.c_int32),
        ("state_running", ctypes.c_int32),
        ("state_live", ctypes.c_int32),
        ("state_required_publications_ready", ctypes.c_int32),
        ("state_current_generation_published", ctypes.c_int32),
        ("state_capacity_limited", ctypes.c_int32),
        ("state_reset_epoch", ctypes.c_ulonglong),
        ("state_observation_sequence", ctypes.c_ulonglong),
        ("state_generation", ctypes.c_ulonglong),
        ("state_scene_published_generation", ctypes.c_ulonglong),
        ("state_error", ctypes.c_char * 256),
    ]


class NativeCommandClientError(RuntimeError):
    """Raised when the native command session cannot be loaded or invoked."""
