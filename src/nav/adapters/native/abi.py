"""Private ctypes session for the native navigation command library.

The process owns one C++ DDS session bound once against an exact matching C ABI
version. External DDS wire payloads are decoded and bounded in C++; Python does
not negotiate capability bits or re-validate decoded struct headers.
"""

from __future__ import annotations

import atexit
import ctypes
import math
import os
import threading
from contextlib import contextmanager
from pathlib import Path
from typing import Any, Iterator

# Field Products atomically package Host bindings and liblingtu_nav_client.so in
# one release. Exact ABI equality intentionally fails closed on mismatch.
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


_CORE_ABI_SIGNATURES: dict[str, tuple[list[Any], Any]] = {
    "lingtu_nav_client_abi_version": ([], ctypes.c_uint32),
    "lingtu_nav_client_create": ([ctypes.c_int], ctypes.c_void_p),
    "lingtu_nav_client_destroy": ([ctypes.c_void_p], None),
    "lingtu_nav_client_last_error": ([ctypes.c_void_p], ctypes.c_char_p),
}

_REASON_ONLY_ARGS = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int]
_REASON_RECEIPT_ARGS = [
    ctypes.c_void_p,
    ctypes.c_char_p,
    ctypes.c_char_p,
    ctypes.c_int,
    ctypes.POINTER(_NativeNavigationCommandReceipt),
]
_TASK_LIFECYCLE_RECEIPT_ARGS = [
    ctypes.c_void_p,
    ctypes.c_char_p,
    ctypes.c_char_p,
    ctypes.c_char_p,
    ctypes.c_int,
    ctypes.POINTER(_NativeNavigationCommandReceipt),
]
_EXPLORATION_RECEIPT_ARGS = [
    ctypes.c_void_p,
    ctypes.c_char_p,
    ctypes.c_char_p,
    ctypes.c_char_p,
    ctypes.c_char_p,
    ctypes.c_int,
    ctypes.POINTER(_NativeExplorationCommandReceipt),
]
_INSPECTION_LIFECYCLE_ARGS = [
    ctypes.c_void_p,
    ctypes.c_char_p,
    ctypes.c_char_p,
    ctypes.c_char_p,
    ctypes.c_int,
]
_PATH_TAKE_ARGS = [
    ctypes.c_void_p,
    ctypes.POINTER(_NativePathHeader),
    ctypes.POINTER(_NativePathPoint),
    ctypes.c_ulonglong,
]
_OPERATOR_MOTION_REASON_RECEIPT_ARGS = [
    ctypes.c_void_p,
    ctypes.c_char_p,
    ctypes.c_char_p,
    ctypes.c_ulonglong,
    ctypes.c_ulonglong,
    ctypes.c_char_p,
    ctypes.c_int,
    ctypes.POINTER(_NativeOperatorMotionReceipt),
]

_ABI_SIGNATURES: dict[str, tuple[list[Any], Any]] = {
    **_CORE_ABI_SIGNATURES,
    "lingtu_nav_client_start_task": (
        [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_char_p,
            ctypes.c_int64,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.POINTER(_NativeNavigationCommandReceipt),
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_preview_plan": (
        [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_int,
            ctypes.POINTER(_NativePlanResult),
            ctypes.POINTER(_NativePathPoint),
            ctypes.c_ulonglong,
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_query_semantic_views": (
        [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_int64,
            ctypes.c_char_p,
            ctypes.c_ulonglong,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.POINTER(_NativeSemanticCameraView),
            ctypes.c_uint32,
            ctypes.c_int,
            ctypes.POINTER(_NativeSemanticViewResult),
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_cancel_task": (_TASK_LIFECYCLE_RECEIPT_ARGS, ctypes.c_int),
    "lingtu_nav_client_pause_task": (_TASK_LIFECYCLE_RECEIPT_ARGS, ctypes.c_int),
    "lingtu_nav_client_resume_task": (_TASK_LIFECYCLE_RECEIPT_ARGS, ctypes.c_int),
    "lingtu_nav_client_select_planner": (
        [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_int,
            ctypes.POINTER(_NativeNavigationCommandReceipt),
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_configure_mode": (
        [
            ctypes.c_void_p,
            ctypes.c_int32,
            ctypes.c_int32,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_int64,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_int,
            ctypes.POINTER(_NativeNavigationCommandReceipt),
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_prewarm_map": (
        [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_int64,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_int,
            ctypes.POINTER(_NativeNavigationCommandReceipt),
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_slam_command": (
        [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_int32,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_int,
            ctypes.c_char_p,
            ctypes.POINTER(_NativeSlamCommandResponse),
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_set_task_speed_limit": (
        [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_double,
            ctypes.c_int,
            ctypes.POINTER(_NativeNavigationCommandReceipt),
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_stop": (_REASON_ONLY_ARGS, ctypes.c_int),
    "lingtu_nav_client_estop": (_REASON_ONLY_ARGS, ctypes.c_int),
    "lingtu_nav_client_clear_estop": (_REASON_ONLY_ARGS, ctypes.c_int),
    "lingtu_nav_client_resume_autonomy": (_REASON_ONLY_ARGS, ctypes.c_int),
    "lingtu_nav_client_resume_autonomy_with_receipt": (_REASON_RECEIPT_ARGS, ctypes.c_int),
    "lingtu_nav_client_stand": (_REASON_RECEIPT_ARGS, ctypes.c_int),
    "lingtu_nav_client_sit": (_REASON_RECEIPT_ARGS, ctypes.c_int),
    "lingtu_nav_client_enable_motors": (_REASON_RECEIPT_ARGS, ctypes.c_int),
    "lingtu_nav_client_disable_motors": (_REASON_RECEIPT_ARGS, ctypes.c_int),
    "lingtu_nav_client_switch_profile": (
        [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_int,
            ctypes.POINTER(_NativeNavigationCommandReceipt),
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_external_control": (
        [
            ctypes.c_void_p,
            ctypes.c_int32,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_int,
            ctypes.POINTER(_NativeNavigationCommandReceipt),
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_external_frame": (
        [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_uint64,
            ctypes.c_uint64,
            ctypes.POINTER(_NativeExternalJoint),
            ctypes.c_uint32,
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_external_heartbeat": (
        [ctypes.c_void_p, ctypes.c_char_p],
        ctypes.c_int,
    ),
    "lingtu_nav_client_external_status": (
        [ctypes.c_void_p, ctypes.POINTER(_NativeExternalState)],
        ctypes.c_int,
    ),
    "lingtu_nav_client_start_exploration": (_EXPLORATION_RECEIPT_ARGS, ctypes.c_int),
    "lingtu_nav_client_pause_exploration": (_EXPLORATION_RECEIPT_ARGS, ctypes.c_int),
    "lingtu_nav_client_resume_exploration": (_EXPLORATION_RECEIPT_ARGS, ctypes.c_int),
    "lingtu_nav_client_stop_exploration": (_EXPLORATION_RECEIPT_ARGS, ctypes.c_int),
    "lingtu_nav_client_set_directed_exploration_target": (
        [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_int,
            ctypes.POINTER(_NativeExplorationCommandReceipt),
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_clear_directed_exploration_target": (
        _EXPLORATION_RECEIPT_ARGS,
        ctypes.c_int,
    ),
    "lingtu_nav_client_configure_exploration_route": (
        [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_int64,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_int,
            ctypes.POINTER(_NativeExplorationCommandReceipt),
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_start_inspection_task": (
        [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_ulonglong,
            ctypes.c_int,
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_pause_inspection_task": (_INSPECTION_LIFECYCLE_ARGS, ctypes.c_int),
    "lingtu_nav_client_resume_inspection_task": (_INSPECTION_LIFECYCLE_ARGS, ctypes.c_int),
    "lingtu_nav_client_cancel_inspection_task": (_INSPECTION_LIFECYCLE_ARGS, ctypes.c_int),
    "lingtu_nav_client_operator_motion_claim": (
        [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_ulonglong,
            ctypes.c_ulonglong,
            ctypes.c_uint,
            ctypes.c_int,
            ctypes.POINTER(_NativeOperatorMotionReceipt),
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_operator_motion_sample": (
        [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_char_p,
            ctypes.c_ulonglong,
            ctypes.c_ulonglong,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_uint,
            ctypes.c_int,
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_operator_motion_hold": (
        _OPERATOR_MOTION_REASON_RECEIPT_ARGS,
        ctypes.c_int,
    ),
    "lingtu_nav_client_operator_motion_release": (
        _OPERATOR_MOTION_REASON_RECEIPT_ARGS,
        ctypes.c_int,
    ),
    "lingtu_nav_client_read_navigation_state": (
        [ctypes.c_void_p, ctypes.POINTER(_NativeNavigationState)],
        ctypes.c_int,
    ),
    "lingtu_nav_client_read_operator_motion_status": (
        [ctypes.c_void_p, ctypes.c_uint32, ctypes.POINTER(_NativeOperatorMotionStatus)],
        ctypes.c_int,
    ),
    "lingtu_nav_client_take_navigation_goal_status": (
        [ctypes.c_void_p, ctypes.POINTER(_NativeNavigationGoalStatus)],
        ctypes.c_int,
    ),
    "lingtu_nav_client_take_inspection_task_event": (
        [ctypes.c_void_p, ctypes.POINTER(_NativeInspectionTaskEvent)],
        ctypes.c_int,
    ),
    "lingtu_nav_client_take_exploration_run_event": (
        [ctypes.c_void_p, ctypes.POINTER(_NativeExplorationRunEvent)],
        ctypes.c_int,
    ),
    "lingtu_nav_client_get_navigation_goal_status": (
        [ctypes.c_void_p, ctypes.c_char_p, ctypes.POINTER(_NativeNavigationGoalStatus)],
        ctypes.c_int,
    ),
    "lingtu_nav_client_get_navigation_task_status": (
        [ctypes.c_void_p, ctypes.c_char_p, ctypes.POINTER(_NativeNavigationGoalStatus)],
        ctypes.c_int,
    ),
    "lingtu_nav_client_take_global_path": (_PATH_TAKE_ARGS, ctypes.c_int),
    "lingtu_nav_client_take_local_path": (_PATH_TAKE_ARGS, ctypes.c_int),
    "lingtu_nav_client_take_traversability_grid": (
        [
            ctypes.c_void_p,
            ctypes.POINTER(_NativeTraversabilityGridHeader),
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.c_ulonglong,
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_take_joint_state": (
        [ctypes.c_void_p, ctypes.POINTER(_NativeJointState)],
        ctypes.c_int,
    ),
    "lingtu_nav_client_take_map_scene": (
        [
            ctypes.c_void_p,
            ctypes.POINTER(_NativeMapSceneHeader),
            ctypes.POINTER(_NativeMapSceneBuffers),
        ],
        ctypes.c_int,
    ),
    "lingtu_nav_client_read_map_scene_health": (
        [ctypes.c_void_p, ctypes.POINTER(_NativeMapSceneHealth)],
        ctypes.c_int,
    ),
}


class NativeCommandClientError(RuntimeError):
    """Raised when the native command session cannot be loaded or invoked."""


class NativeCommandSession:
    """Thread-safe owner of one process-local C++ CycloneDDS client handle."""

    def __init__(
        self,
        library_path: str | os.PathLike[str],
        *,
        domain_id: int = 0,
        timeout_ms: int = 1000,
        goal_timeout_ms: int | None = None,
        cancel_timeout_ms: int | None = None,
        teleop_timeout_ms: int | None = None,
        operator_motion_timeout_ms: int | None = None,
        library: Any | None = None,
    ) -> None:
        path = Path(library_path)
        if library is None and not path.is_file():
            raise NativeCommandClientError(f"native navigation client library missing: {path}")
        self.library_path = path
        self.library = library or ctypes.CDLL(str(path))
        self.timeout_ms = max(1, int(timeout_ms))
        self.goal_timeout_ms = max(
            1,
            int(goal_timeout_ms if goal_timeout_ms is not None else self.timeout_ms),
        )
        self.cancel_timeout_ms = max(
            1,
            int(cancel_timeout_ms if cancel_timeout_ms is not None else self.timeout_ms),
        )
        self.teleop_timeout_ms = max(
            1,
            int(teleop_timeout_ms if teleop_timeout_ms is not None else self.timeout_ms),
        )
        self.operator_motion_timeout_ms = max(
            1,
            int(
                operator_motion_timeout_ms
                if operator_motion_timeout_ms is not None
                else self.teleop_timeout_ms
            ),
        )
        self.lock = threading.RLock()
        self._state_changed = threading.Condition(self.lock)
        self._active_calls = 0
        self._configure_abi(require_all=(library is None))
        self._validate_abi()
        self.handle = self.library.lingtu_nav_client_create(int(domain_id))
        if not self.handle:
            raise NativeCommandClientError(self.last_error(None))

    def _configure_abi(self, *, require_all: bool) -> None:
        for symbol, (argtypes, restype) in _ABI_SIGNATURES.items():
            func = getattr(self.library, symbol, None)
            if func is None:
                if symbol in _CORE_ABI_SIGNATURES:
                    raise NativeCommandClientError(
                        "native navigation client ABI metadata is missing; rebuild liblingtu_nav_client.so"
                    )
                if require_all:
                    raise NativeCommandClientError(
                        f"native navigation client ABI symbol missing: {symbol}"
                    )
                continue
            func.argtypes = argtypes
            func.restype = restype

    def _validate_abi(self) -> None:
        version = int(self.library.lingtu_nav_client_abi_version())
        if version != NATIVE_COMMAND_ABI_VERSION:
            raise NativeCommandClientError(
                f"native navigation client ABI version mismatch: expected {NATIVE_COMMAND_ABI_VERSION}, got {version}"
            )

    def _func(self, symbol: str) -> Any:
        func = getattr(self.library, symbol, None)
        if func is None:
            raise NativeCommandClientError(
                f"native navigation client ABI symbol missing: {symbol}"
            )
        return func

    @contextmanager
    def _call_scope(self) -> Iterator[int]:
        with self.lock:
            self.require_open()
            handle = self.handle
            self._active_calls += 1
        try:
            yield handle
        finally:
            with self.lock:
                self._active_calls -= 1
                if self._active_calls == 0:
                    self._state_changed.notify_all()

    def call(self, function_name: str, *args: object) -> None:
        """Invoke one C ABI command without serializing other active calls."""

        function = self._func(function_name)
        with self._call_scope() as handle:
            result = int(function(handle, *args))
            if result != 0:
                raise NativeCommandClientError(self.last_error(handle))

    def call_with_exploration_receipt(
        self,
        function_name: str,
        *args: object,
    ) -> dict[str, object]:
        """Invoke one exploration command and return its correlated ACK."""

        function = self._func(function_name)
        receipt = _NativeExplorationCommandReceipt()
        with self._call_scope() as handle:
            result = int(function(handle, *args, ctypes.byref(receipt)))
            if result != 0:
                raise NativeCommandClientError(self.last_error(handle))
            return {
                "accepted": bool(receipt.accepted),
                "request_id": self._decode_fixed_text(receipt.request_id),
                "exploration_run_id": self._decode_fixed_text(
                    receipt.exploration_run_id
                ),
                "reason": self._decode_fixed_text(receipt.reason),
                "duplicate": bool(receipt.duplicate),
            }

    def query_semantic_views(
        self,
        *,
        boot_id: str,
        map_id: str,
        map_content_epoch: int,
        frame_id: str,
        frame_epoch: int,
        reference_z: float,
        camera_range_m: float,
        camera_horizontal_fov_rad: float,
        views: list[dict[str, object]] | None,
        timeout_ms: int,
    ) -> dict[str, object]:
        """Query native 3D observation candidates without issuing motion."""

        views = list(views or [])
        if len(views) > NATIVE_SEMANTIC_VIEW_MAX_VIEWS:
            raise ValueError(
                f"semantic view history exceeds {NATIVE_SEMANTIC_VIEW_MAX_VIEWS} views"
            )
        view_buffer = (_NativeSemanticCameraView * len(views))()
        for index, view in enumerate(views):
            view_buffer[index] = _NativeSemanticCameraView(
                float(view["x"]),
                float(view["y"]),
                float(view["yaw"]),
                float(view.get("range_m", camera_range_m)),
                float(view.get("horizontal_fov_rad", camera_horizontal_fov_rad)),
            )
        result = _NativeSemanticViewResult()
        function = self._func("lingtu_nav_client_query_semantic_views")
        with self._call_scope() as handle:
            status = int(
                function(
                    handle,
                    str(boot_id).encode("utf-8"),
                    str(map_id).encode("utf-8"),
                    int(map_content_epoch),
                    str(frame_id or "map").encode("utf-8"),
                    int(frame_epoch),
                    float(reference_z),
                    float(camera_range_m),
                    float(camera_horizontal_fov_rad),
                    view_buffer if views else None,
                    len(views),
                    max(1, int(timeout_ms)),
                    ctypes.byref(result),
                )
            )
            if status < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if status != 0:
                raise NativeCommandClientError(
                    f"native semantic view query returned unexpected status {status}"
                )
            count = int(result.candidate_count)
            if count > NATIVE_SEMANTIC_VIEW_MAX_CANDIDATES:
                raise NativeCommandClientError(
                    "native semantic view query exceeded candidate capacity"
                )
            return {
                "timestamp_s": float(result.timestamp_s),
                "frame_id": self._decode_fixed_text(result.frame_id),
                "request_id": self._decode_fixed_text(result.request_id),
                "boot_id": self._decode_fixed_text(result.boot_id),
                "map_id": self._decode_fixed_text(result.map_id),
                "map_content_epoch": int(result.map_content_epoch),
                "frame_epoch": int(result.frame_epoch),
                "reference_z": float(result.reference_z),
                "available": bool(result.available),
                "geometry_exhausted": bool(result.geometry_exhausted),
                "reason": self._decode_fixed_text(result.reason),
                "candidates": [
                    {
                        "x": float(candidate.x),
                        "y": float(candidate.y),
                        "z": float(candidate.z),
                        "yaw": float(candidate.yaw),
                        "score": float(candidate.score),
                        "route_cost_m": float(candidate.route_cost_m),
                        "visible_cells": int(candidate.visible_cells),
                    }
                    for candidate in result.candidates[:count]
                ],
            }

    def read_navigation_state(self) -> dict[str, object] | None:
        """Return the latest owning native navigation snapshot, if published."""

        function = self._func("lingtu_nav_client_read_navigation_state")
        state = _NativeNavigationState()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(state)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            return {
                "timestamp_s": float(state.timestamp_s),
                "frame_id": self._decode_fixed_text(state.frame_id),
                "boot_id": self._decode_fixed_text(state.boot_id),
                "sequence": int(state.sequence),
                "control_mode": int(state.control_mode),
                "teleop_local_planner": bool(state.teleop_local_planner),
                "lifecycle_state": int(state.lifecycle_state),
                "active_task_id": self._decode_fixed_text(state.active_task_id),
                "active_request_id": self._decode_fixed_text(state.active_request_id),
                "goal_epoch": int(state.goal_epoch),
                "map_id": self._decode_fixed_text(state.map_id),
                "map_content_epoch": int(state.map_content_epoch),
                "planning_state": int(state.planning_state),
                "execution_state": int(state.execution_state),
                "recovery_state": int(state.recovery_state),
                "progress": float(state.progress),
                "authority": self._decode_fixed_text(state.authority),
                "hold_reason": self._decode_fixed_text(state.hold_reason),
                "failure_code": self._decode_fixed_text(state.failure_code),
            }

    def read_operator_motion_status(self, max_age_ms: int = 250) -> dict[str, object] | None:
        """Read source ownership; stale snapshots retain facts with fresh=False."""

        if not 1 <= max_age_ms <= 0xFFFFFFFF:
            raise ValueError("operator motion status age must be a positive uint32")
        function = self._func("lingtu_nav_client_read_operator_motion_status")
        state = _NativeOperatorMotionStatus()
        with self._call_scope() as handle:
            result = int(function(handle, max_age_ms, ctypes.byref(state)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
        if result == 0:
            return None
        flags = (
            state.has_active_authority,
            state.holding,
            state.has_active_sample,
            state.fresh,
        )
        if (
            result != 1
            or any(flag not in (0, 1) for flag in flags)
            or not math.isfinite(state.timestamp_s)
            or state.timestamp_s <= 0
            or not math.isfinite(state.received_age_ms)
            or state.received_age_ms < 0
        ):
            raise NativeCommandClientError("invalid native operator motion status")
        source_id = self._decode_fixed_text(state.active_source_id)
        if state.has_active_authority and (not source_id or state.active_source_epoch == 0):
            raise NativeCommandClientError(
                "native operator motion status has no active source identity"
            )
        return {
            "timestamp_s": float(state.timestamp_s),
            "active_source_id": source_id,
            "active_source_epoch": int(state.active_source_epoch),
            "has_active_authority": bool(state.has_active_authority),
            "holding": bool(state.holding),
            "has_active_sample": bool(state.has_active_sample),
            "last_sample_sequence": int(state.last_sample_sequence),
            "admitted_sequence": int(state.admitted_sequence),
            "final_output_sequence": int(state.final_output_sequence),
            "authority_reason": self._decode_fixed_text(state.authority_reason),
            "input_gate_reason": self._decode_fixed_text(state.input_gate_reason),
            "received_age_ms": float(state.received_age_ms),
            "fresh": bool(state.fresh) and state.received_age_ms <= max_age_ms,
        }

    def take_navigation_goal_status(self) -> dict[str, object] | None:
        """Pop the next buffered native navigation goal status, if available."""

        return self._read_navigation_goal_status(
            self._func("lingtu_nav_client_take_navigation_goal_status"),
        )

    def get_navigation_goal_status(self, request_id: str) -> dict[str, object] | None:
        """Return the retained latest lifecycle state for one request."""

        normalized = str(request_id or "").strip()
        if not normalized:
            raise ValueError("request_id is required")
        return self._read_navigation_goal_status(
            self._func("lingtu_nav_client_get_navigation_goal_status"),
            normalized.encode("utf-8"),
        )

    def get_navigation_task_status(self, task_id: str) -> dict[str, object] | None:
        """Return the retained latest lifecycle state for one logical task."""

        normalized = str(task_id or "").strip()
        if not normalized:
            raise ValueError("task_id is required")
        return self._read_navigation_goal_status(
            self._func("lingtu_nav_client_get_navigation_task_status"),
            normalized.encode("utf-8"),
        )

    def take_inspection_task_event(self) -> dict[str, object] | None:
        """Pop one native inspection task fact without inventing lifecycle state."""

        function = self._func("lingtu_nav_client_take_inspection_task_event")
        event = _NativeInspectionTaskEvent()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(event)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            return {
                "timestamp_s": float(event.timestamp_s),
                "frame_id": self._decode_fixed_text(event.frame_id),
                "boot_id": self._decode_fixed_text(event.boot_id),
                "event_sequence": int(event.event_sequence),
                "kind": int(event.kind),
                "task_id": self._decode_fixed_text(event.task_id),
                "request_id": self._decode_fixed_text(event.request_id),
                "state": int(event.state),
                "map_id": self._decode_fixed_text(event.map_id),
                "map_content_epoch": int(event.map_content_epoch),
                "route_id": self._decode_fixed_text(event.route_id),
                "route_revision": int(event.route_revision),
                "point_index": int(event.point_index),
                "point_count": int(event.point_count),
                "loop_index": int(event.loop_index),
                "retry_count": int(event.retry_count),
                "action": self._decode_fixed_text(event.action),
                "action_request_id": self._decode_fixed_text(
                    event.action_request_id
                ),
                "evidence_id": self._decode_fixed_text(event.evidence_id),
                "reason": self._decode_fixed_text(event.reason),
            }

    def take_exploration_run_event(self) -> dict[str, object] | None:
        """Pop one validated native Explore lifecycle fact."""

        function = self._func("lingtu_nav_client_take_exploration_run_event")
        event = _NativeExplorationRunEvent()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(event)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            return {
                "timestamp_s": float(event.timestamp_s),
                "frame_id": self._decode_fixed_text(event.frame_id),
                "boot_id": self._decode_fixed_text(event.boot_id),
                "event_sequence": int(event.event_sequence),
                "kind": int(event.kind),
                "exploration_run_id": self._decode_fixed_text(
                    event.exploration_run_id
                ),
                "start_request_id": self._decode_fixed_text(event.start_request_id),
                "command_request_id": self._decode_fixed_text(
                    event.command_request_id
                ),
                "product_session_id": self._decode_fixed_text(
                    event.product_session_id
                ),
                "state": int(event.state),
                "route": self._decode_fixed_text(event.route),
                "map_id": self._decode_fixed_text(event.map_id),
                "map_content_epoch": int(event.map_content_epoch),
                "reason": self._decode_fixed_text(event.reason),
                "motion_stop_confirmed": bool(event.motion_stop_confirmed),
                "motion_stop_reason": self._decode_fixed_text(
                    event.motion_stop_reason
                ),
            }

    def start_navigation_task(
        self,
        task_id: str,
        request_id: str,
        x: float,
        y: float,
        z: float,
        yaw: float | None,
        max_speed_mps: float | None = None,
        acceptance_radius_m: float | None = None,
        map_id: str | None = None,
        map_content_epoch: int = 0,
        continue_motion: bool = False,
    ) -> dict[str, object]:
        """Submit one navigation task and return the correlated native ACK."""

        task = str(task_id or "").strip()
        request = str(request_id or "").strip()
        if not task:
            raise ValueError("task_id is required")
        if not request:
            raise ValueError("request_id is required")
        expected_map_id = str(map_id or "").strip()
        expected_map_epoch = int(map_content_epoch)
        if bool(expected_map_id) != (expected_map_epoch > 0):
            raise ValueError(
                "saved-map goal requires map_id and positive map_content_epoch together"
            )
        speed = 0.0 if max_speed_mps is None else float(max_speed_mps)
        radius = 0.0 if acceptance_radius_m is None else float(acceptance_radius_m)
        if not math.isfinite(speed) or speed < 0.0 or not math.isfinite(radius) or radius < 0.0:
            raise ValueError("goal constraints must be nonnegative and finite")
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_start_task"),
            task.encode("utf-8"),
            request.encode("utf-8"),
            float(x),
            float(y),
            float(z),
            math.nan if yaw is None else float(yaw),
            expected_map_id.encode("utf-8"),
            expected_map_epoch,
            speed,
            radius,
            1 if continue_motion else 0,
            self.goal_timeout_ms,
        )

    def cancel_navigation_task(
        self,
        task_id: str,
        request_id: str,
        reason: str,
    ) -> dict[str, object]:
        """Cancel one logical navigation task and return the correlated ACK."""

        task = str(task_id or "").strip()
        request = str(request_id or "").strip()
        if not task:
            raise ValueError("task_id is required")
        if not request:
            raise ValueError("request_id is required")
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_cancel_task"),
            task.encode("utf-8"),
            request.encode("utf-8"),
            str(reason or "cancel").encode("utf-8"),
            self.cancel_timeout_ms,
        )

    def preview_plan(
        self,
        request_id: str,
        x: float,
        y: float,
        z: float,
        *,
        acceptance_radius_m: float | None = None,
    ) -> dict[str, object]:
        """Run the endpoint planner without creating a navigation task."""

        request = str(request_id or "").strip()
        if not request:
            raise ValueError("request_id is required")
        acceptance_radius = (
            0.0 if acceptance_radius_m is None else float(acceptance_radius_m)
        )
        function = self._func("lingtu_nav_client_preview_plan")
        result = _NativePlanResult()
        with self._call_scope() as handle:
            status = int(
                function(
                    handle,
                    request.encode("utf-8"),
                    float(x),
                    float(y),
                    float(z),
                    acceptance_radius,
                    self.goal_timeout_ms,
                    ctypes.byref(result),
                    None,
                    0,
                )
            )
            point_count = int(result.point_count)
            if status == 1:
                if point_count:
                    raise NativeCommandClientError(
                        "native plan preview skipped the required path buffer probe"
                    )
                path: list[dict[str, float]] = []
            elif status == 2:
                point_buffer = (_NativePathPoint * point_count)()
                status = int(
                    function(
                        handle,
                        request.encode("utf-8"),
                        float(x),
                        float(y),
                        float(z),
                        acceptance_radius,
                        self.goal_timeout_ms,
                        ctypes.byref(result),
                        point_buffer,
                        point_count,
                    )
                )
                if status != 1:
                    if status < 0:
                        raise NativeCommandClientError(self.last_error(handle))
                    raise NativeCommandClientError(
                        "native plan preview did not complete its buffered copy"
                    )
                actual_count = int(result.point_count)
                if actual_count < 0 or actual_count > point_count:
                    raise NativeCommandClientError(
                        "native plan preview returned inconsistent point count"
                    )
                path = [
                    {"x": float(point.x), "y": float(point.y), "z": float(point.z)}
                    for point in point_buffer[:actual_count]
                ]
            else:
                if status < 0:
                    raise NativeCommandClientError(self.last_error(handle))
                raise NativeCommandClientError(
                    f"native plan preview returned unexpected status {status}"
                )
            return {
                "timestamp_s": float(result.timestamp_s),
                "frame_id": self._decode_fixed_text(result.frame_id),
                "request_id": self._decode_fixed_text(result.request_id),
                "feasible": bool(result.feasible),
                "start_valid": bool(result.start_valid),
                "reason": self._decode_fixed_text(result.reason),
                "elapsed_ms": float(result.elapsed_ms),
                "planner": self._decode_fixed_text(result.planner),
                "start": {
                    "x": float(result.start.x),
                    "y": float(result.start.y),
                    "z": float(result.start.z),
                },
                "goal": {
                    "x": float(result.goal.x),
                    "y": float(result.goal.y),
                    "z": float(result.goal.z),
                },
                "point_count": int(result.point_count),
                "path": path,
            }

    def select_navigation_planner(self, name: str, request_id: str) -> dict[str, object]:
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_select_planner"),
            name.encode("utf-8"),
            request_id.encode("utf-8"),
            10000,
        )

    def configure_navigation_mode(
        self,
        *,
        control_mode: int,
        teleop_local_planner: bool,
        map_path: str = "",
        map_id: str = "",
        map_content_epoch: int = 0,
        map_frame: str = "map",
        mode_name: str = "",
        request_id: str = "",
        reason: str = "mode_switch",
        timeout_ms: int = 10000,
    ) -> dict[str, object]:
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_configure_mode"),
            int(control_mode),
            1 if teleop_local_planner else 0,
            str(map_path or "").encode("utf-8"),
            str(map_id or "").encode("utf-8"),
            int(map_content_epoch),
            str(map_frame or "map").encode("utf-8"),
            str(mode_name or "").encode("utf-8"),
            str(request_id or "").encode("utf-8"),
            str(reason or "mode_switch").encode("utf-8"),
            max(1, int(timeout_ms)),
        )

    def prewarm_navigation_map(
        self,
        *,
        map_path: str,
        map_id: str,
        map_content_epoch: int,
        map_frame: str = "map",
        request_id: str = "",
        reason: str = "save_map_prewarm",
        timeout_ms: int = 2000,
    ) -> dict[str, object]:
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_prewarm_map"),
            str(map_path or "").encode("utf-8"),
            str(map_id or "").encode("utf-8"),
            int(map_content_epoch),
            str(map_frame or "map").encode("utf-8"),
            str(request_id or "").encode("utf-8"),
            str(reason or "save_map_prewarm").encode("utf-8"),
            max(1, int(timeout_ms)),
        )

    def slam_command(
        self,
        action: str,
        *,
        map_path: str = "",
        initial_pose: tuple[float, ...] | None = None,
        timeout_ms: int = 20000,
        request_id: str = "",
    ) -> dict[str, object]:
        """Issue one SLAM mode/relocalization command over the resident DDS participant."""

        has_pose = initial_pose is not None
        px = float(initial_pose[0]) if has_pose else 0.0
        py = float(initial_pose[1]) if has_pose else 0.0
        if has_pose and len(initial_pose) == 4:
            pz = float(initial_pose[2])
            pyaw = float(initial_pose[3])
        elif has_pose:
            pz = 0.0
            pyaw = float(initial_pose[2])
        else:
            pz = 0.0
            pyaw = 0.0
        # slamd's wire protocol uses underscored action names (e.g. start_odometry),
        # while RuntimeModeController passes CLI-style hyphenated names (start-odometry).
        wire_action = str(action or "").strip().replace("-", "_")
        response = _NativeSlamCommandResponse()
        function = self._func("lingtu_nav_client_slam_command")
        with self._call_scope() as handle:
            status = int(
                function(
                    handle,
                    wire_action.encode("utf-8"),
                    str(map_path or "").encode("utf-8"),
                    1 if has_pose else 0,
                    px,
                    py,
                    pz,
                    pyaw,
                    max(100, int(timeout_ms)),
                    str(request_id or "").encode("utf-8"),
                    ctypes.byref(response),
                )
            )
            if status != 0:
                raise NativeCommandClientError(self.last_error(handle))
            return {
                "success": bool(response.success),
                "map_loaded": bool(response.map_loaded),
                "request_id": self._decode_fixed_text(response.request_id),
                "action": self._decode_fixed_text(response.action),
                "engine": self._decode_fixed_text(response.engine),
                "state": self._decode_fixed_text(response.state),
                "message": self._decode_fixed_text(response.message),
                "quality": float(response.quality),
            }

    def configure_exploration_route(
        self,
        *,
        route: str,
        product_session_id: str,
        map_id: str = "",
        map_content_epoch: int = 0,
        map_frame: str = "map",
        occupancy_path: str = "",
        request_id: str = "",
        reason: str = "mode_switch",
        timeout_ms: int = 5000,
    ) -> dict[str, object]:
        return self.call_with_exploration_receipt(
            "lingtu_nav_client_configure_exploration_route",
            str(request_id or "").encode("utf-8"),
            str(route).encode("utf-8"),
            str(product_session_id).encode("utf-8"),
            str(map_id or "").encode("utf-8"),
            int(map_content_epoch),
            str(map_frame or "map").encode("utf-8"),
            str(occupancy_path or "").encode("utf-8"),
            str(reason or "mode_switch").encode("utf-8"),
            max(1, int(timeout_ms)),
        )

    def set_navigation_task_speed_limit(
        self, task_id: str, request_id: str, max_speed_mps: float,
    ) -> dict[str, object]:
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_set_task_speed_limit"),
            task_id.encode("utf-8"),
            request_id.encode("utf-8"),
            max_speed_mps,
            self.cancel_timeout_ms,
        )

    def pause_navigation_task(
        self,
        task_id: str,
        request_id: str,
        reason: str,
    ) -> dict[str, object]:
        """Request a stop-confirmed pause for one logical task."""

        return self._request_navigation_task_lifecycle(
            "lingtu_nav_client_pause_task",
            task_id=task_id,
            request_id=request_id,
            reason=reason or "operator_pause",
        )

    def resume_navigation_task(
        self,
        task_id: str,
        request_id: str,
        reason: str,
    ) -> dict[str, object]:
        """Request continuation of the same paused logical task."""

        return self._request_navigation_task_lifecycle(
            "lingtu_nav_client_resume_task",
            task_id=task_id,
            request_id=request_id,
            reason=reason or "operator_resume",
        )

    def resume_autonomy_with_receipt(
        self,
        request_id: str,
        reason: str,
    ) -> dict[str, object]:
        """Release manual takeover and return the correlated native ACK."""

        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_resume_autonomy_with_receipt"),
            str(request_id or "").encode("utf-8"),
            str(reason or "resume_autonomy").encode("utf-8"),
            self.cancel_timeout_ms,
        )

    def posture(self, action: str, request_id: str, reason: str) -> dict[str, object]:
        return self._write_navigation_command_receipt(
            self._func(f"lingtu_nav_client_{action}"),
            request_id.encode("utf-8"),
            reason.encode("utf-8"),
            max(10000, self.cancel_timeout_ms),
        )

    def switch_profile(self, name: str, request_id: str, reason: str) -> dict[str, object]:
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_switch_profile"),
            request_id.encode("utf-8"),
            name.encode("utf-8"),
            reason.encode("utf-8"),
            max(10000, self.cancel_timeout_ms),
        )

    def external_control(self, kind, session_id, reason, request_id):
        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_external_control"),
            kind,
            session_id.encode(),
            str(request_id or "").encode(),
            reason.encode(),
            max(10000, self.cancel_timeout_ms),
        )

    def external_frame(self, session_id, sequence, joints, input_window):
        if len(joints) != 16 or not 1 <= sequence <= 0xFFFFFFFFFFFFFFFF:
            raise ValueError("external frame requires 16 joints and positive uint64 sequence")
        targets = (_NativeExternalJoint * 16)(
            *[
                _NativeExternalJoint(
                    *(float(joint[field]) for field in ("q", "dq", "kp", "kd", "tau"))
                )
                for joint in joints
            ]
        )
        function = self._func("lingtu_nav_client_external_frame")
        with self._call_scope() as handle:
            if function(handle, session_id.encode(), sequence, input_window, targets, 16) < 0:
                raise NativeCommandClientError(self.last_error(handle))
        return True

    def external_heartbeat(self, session_id):
        function = self._func("lingtu_nav_client_external_heartbeat")
        with self._call_scope() as handle:
            if function(handle, session_id.encode()) < 0:
                raise NativeCommandClientError(self.last_error(handle))
        return True

    def external_status(self):
        function = self._func("lingtu_nav_client_external_status")
        state = _NativeExternalState()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(state)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
        if result == 0:
            return None
        return {
            "session_id": self._decode_fixed_text(state.session_id),
            "selected": bool(state.selected),
            "active": bool(state.active),
            "motors_enabled": bool(state.motors_enabled),
            "fresh": bool(state.fresh),
            "last_sequence": int(state.last_sequence),
            "joint_count": int(state.joint_count),
            "reason": self._decode_fixed_text(state.reason),
            "input_window": int(state.input_window),
            "motor_disable_confirmed": bool(state.motor_disable_confirmed),
        }

    def _request_navigation_task_lifecycle(
        self,
        symbol: str,
        *,
        task_id: str,
        request_id: str,
        reason: str,
    ) -> dict[str, object]:
        function = self._func(symbol)
        task = str(task_id or "").strip()
        request = str(request_id or "").strip()
        if not task:
            raise ValueError("task_id is required")
        if not request:
            raise ValueError("request_id is required")
        if task == request:
            raise ValueError("task_id and request_id must be distinct")
        return self._write_navigation_command_receipt(
            function,
            task.encode("utf-8"),
            request.encode("utf-8"),
            str(reason).encode("utf-8"),
            self.cancel_timeout_ms,
        )

    def take_global_path(self) -> dict[str, object] | None:
        """Pop the latest complete native global path sample."""

        return self._take_path(self._func("lingtu_nav_client_take_global_path"))

    def take_local_path(self) -> dict[str, object] | None:
        """Pop the latest complete native local path sample."""

        return self._take_path(self._func("lingtu_nav_client_take_local_path"))

    def _take_path(self, function: Any) -> dict[str, object] | None:
        header = _NativePathHeader()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(header), None, 0))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            point_count = int(header.point_count)
            if result == 1:
                if point_count != 0:
                    raise NativeCommandClientError(
                        "native path telemetry returned a non-empty path without a buffer probe"
                    )
                points: list[dict[str, float]] = []
            elif result == 2:
                if point_count <= 0:
                    raise NativeCommandClientError(
                        "native path telemetry requested an invalid point buffer"
                    )
                point_buffer = (_NativePathPoint * point_count)()
                result = int(
                    function(handle, ctypes.byref(header), point_buffer, point_count)
                )
                if result != 1:
                    if result < 0:
                        raise NativeCommandClientError(self.last_error(handle))
                    raise NativeCommandClientError(
                        "native path telemetry did not complete its buffered copy"
                    )
                actual_count = int(header.point_count)
                if actual_count < 0 or actual_count > point_count:
                    raise NativeCommandClientError(
                        "native path telemetry returned inconsistent point count"
                    )
                points = [
                    {"x": float(point.x), "y": float(point.y), "z": float(point.z)}
                    for point in point_buffer[:actual_count]
                ]
            else:
                raise NativeCommandClientError(
                    f"native path telemetry returned unexpected status {result}"
                )
            return {
                "timestamp_s": float(header.timestamp_s),
                "frame_id": self._decode_fixed_text(header.frame_id),
                "receive_sequence": int(header.receive_sequence),
                "points": points,
            }

    def take_map_scene(self) -> dict[str, object] | None:
        """Pop one coherent MapScene validated and bounded by the C++ client."""

        function = self._func("lingtu_nav_client_take_map_scene")
        header = _NativeMapSceneHeader()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(header), None))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            if result == 1:
                return self._map_scene_result(header, {}, {})
            if result != 2:
                raise NativeCommandClientError(
                    f"native map scene returned unexpected status {result}"
                )

            point_counts = {
                "live": int(header.live_point_count),
                "voxel": int(header.voxel_point_count),
                "accumulated": int(header.accumulated_point_count),
            }
            grid_counts = {
                name: int(getattr(header, name).cell_count)
                for name in (
                    "occupancy",
                    "elevation",
                    "esdf",
                    "surface_projection",
                    "ground_height",
                    "ground_roughness",
                    "ground_support",
                )
            }
            point_buffers = {
                name: (_NativeMapScenePoint * count)()
                for name, count in point_counts.items()
                if count
            }
            grid_buffers = {
                name: (ctypes.c_float * count)()
                for name, count in grid_counts.items()
                if count
            }
            buffers = _NativeMapSceneBuffers()
            for name, count in point_counts.items():
                setattr(buffers, f"{name}_points", point_buffers.get(name))
                setattr(buffers, f"{name}_point_capacity", count)
            for name, count in grid_counts.items():
                setattr(buffers, f"{name}_cells", grid_buffers.get(name))
                setattr(buffers, f"{name}_cell_capacity", count)

            result = int(function(handle, ctypes.byref(header), ctypes.byref(buffers)))
            if result != 1:
                if result < 0:
                    raise NativeCommandClientError(self.last_error(handle))
                raise NativeCommandClientError(
                    "native map scene did not complete its buffered copy"
                )
            copied_point_counts = {
                "live": int(header.live_point_count),
                "voxel": int(header.voxel_point_count),
                "accumulated": int(header.accumulated_point_count),
            }
            copied_grid_counts = {
                name: int(getattr(header, name).cell_count)
                for name in grid_counts
            }
            point_stride = ctypes.sizeof(_NativeMapScenePoint)
            point_bytes: dict[str, bytes] = {}
            for name, actual in copied_point_counts.items():
                if actual < 0 or actual > point_counts[name]:
                    raise NativeCommandClientError(
                        f"native map scene returned inconsistent {name} point count"
                    )
                buf = point_buffers.get(name)
                point_bytes[name] = (
                    ctypes.string_at(ctypes.addressof(buf), actual * point_stride)
                    if actual and buf is not None
                    else b""
                )
            grid_stride = ctypes.sizeof(ctypes.c_float)
            grid_bytes: dict[str, bytes] = {}
            for name, actual in copied_grid_counts.items():
                if actual < 0 or actual > grid_counts[name]:
                    raise NativeCommandClientError(
                        f"native map scene returned inconsistent {name} cell count"
                    )
                buf = grid_buffers.get(name)
                grid_bytes[name] = (
                    ctypes.string_at(ctypes.addressof(buf), actual * grid_stride)
                    if actual and buf is not None
                    else b""
                )
            return self._map_scene_result(header, point_bytes, grid_bytes)

    def take_traversability_grid(self) -> dict[str, object] | None:
        """Pop one native traversability-grid sample validated by the C++ client."""

        function = self._func("lingtu_nav_client_take_traversability_grid")
        header = _NativeTraversabilityGridHeader()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(header), None, 0))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            if result != 2:
                raise NativeCommandClientError(
                    "native traversability grid did not provide a capacity probe"
                )
            count = int(header.cell_count)
            cells = (ctypes.c_uint8 * count)()
            result = int(function(handle, ctypes.byref(header), cells, count))
            if result != 1:
                if result < 0:
                    raise NativeCommandClientError(self.last_error(handle))
                raise NativeCommandClientError(
                    "native traversability grid buffered copy was incomplete"
                )
            actual_count = int(header.cell_count)
            if actual_count < 0 or actual_count > count:
                raise NativeCommandClientError(
                    "native traversability grid returned inconsistent cell count"
                )
            return {
                "timestamp_s": float(header.timestamp_s),
                "frame_id": self._decode_fixed_text(header.frame_id),
                "receive_sequence": int(header.receive_sequence),
                "reset_epoch": int(header.reset_epoch),
                "width": int(header.width),
                "height": int(header.height),
                "resolution": float(header.resolution),
                "origin": {
                    "x": float(header.origin_x),
                    "y": float(header.origin_y),
                    "z": float(header.origin_z),
                },
                "yaw": float(header.yaw),
                "cells_u8": bytes(cells)[:actual_count],
            }

    def take_joint_state(self) -> dict[str, object] | None:
        """Pop one latest-only sample without altering its source timestamp."""

        function = self._func("lingtu_nav_client_take_joint_state")
        state = _NativeJointState()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(state)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
        if result == 0:
            return None
        count = int(state.joint_count)
        if result != 1 or not 1 <= count <= NATIVE_JOINT_STATE_MAX_JOINTS:
            raise NativeCommandClientError("native joint state header is invalid")
        return {
            "timestamp_s": float(state.timestamp_s),
            "robot_model": self._decode_fixed_text(state.robot_model),
            "names": [
                self._decode_fixed_text(bytes(state.names[index]))
                for index in range(count)
            ],
            "position": list(state.position[:count]),
            "velocity": list(state.velocity[:count]),
            "effort": list(state.effort[:count]),
        }

    def read_map_scene_health(self) -> dict[str, object]:
        """Return native MapScene receive, rejection, and capacity counters."""

        function = self._func("lingtu_nav_client_read_map_scene_health")
        health = _NativeMapSceneHealth()
        with self._call_scope() as handle:
            result = int(function(handle, ctypes.byref(health)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            return {
                "received_samples": int(health.received_samples),
                "valid_samples": int(health.valid_samples),
                "stale_samples": int(health.stale_samples),
                "invalid_samples": int(health.invalid_samples),
                "capacity_rejections": int(health.capacity_rejections),
                "replaced_samples": int(health.replaced_samples),
                "consumer_buffer_retries": int(health.consumer_buffer_retries),
                "last_receive_sequence": int(health.last_receive_sequence),
                "last_generation": int(health.last_generation),
                "last_sample_timestamp_s": float(health.last_sample_timestamp_s),
                "pending": bool(health.pending),
                "last_error": self._decode_fixed_text(health.last_error),
                "state_received_samples": int(health.state_received_samples),
                "state_valid_samples": int(health.state_valid_samples),
                "state_stale_samples": int(health.state_stale_samples),
                "state_invalid_samples": int(health.state_invalid_samples),
                "state_timestamp_s": float(health.state_timestamp_s),
                "state_producer_boot_id": self._decode_fixed_text(
                    health.state_producer_boot_id
                ),
                "state_received": bool(health.state_received),
                "state_running": bool(health.state_running),
                "state_live": bool(health.state_live),
                "state_required_publications_ready": bool(
                    health.state_required_publications_ready
                ),
                "state_current_generation_published": bool(
                    health.state_current_generation_published
                ),
                "state_capacity_limited": bool(health.state_capacity_limited),
                "state_reset_epoch": int(health.state_reset_epoch),
                "state_observation_sequence": int(health.state_observation_sequence),
                "state_generation": int(health.state_generation),
                "state_scene_published_generation": int(
                    health.state_scene_published_generation
                ),
                "state_error": self._decode_fixed_text(health.state_error),
            }

    @classmethod
    def _map_scene_result(
        cls,
        header: _NativeMapSceneHeader,
        point_bytes: dict[str, bytes],
        grid_bytes: dict[str, bytes],
    ) -> dict[str, object]:
        def grid(name: str, value: _NativeMapSceneGridHeader) -> dict[str, object]:
            return {
                "width": int(value.width),
                "height": int(value.height),
                "resolution": float(value.resolution),
                "origin": {
                    "x": float(value.origin_x),
                    "y": float(value.origin_y),
                    "z": float(value.origin_z),
                    "qx": float(value.origin_qx),
                    "qy": float(value.origin_qy),
                    "qz": float(value.origin_qz),
                    "qw": float(value.origin_qw),
                },
                "cell_count": int(value.cell_count),
                "values_f32": grid_bytes.get(name, b""),
            }

        return {
            "timestamp_s": float(header.timestamp_s),
            "frame_id": cls._decode_fixed_text(header.frame_id),
            "producer_boot_id": cls._decode_fixed_text(header.producer_boot_id),
            "receive_sequence": int(header.receive_sequence),
            "reset_epoch": int(header.reset_epoch),
            "observation_sequence": int(header.observation_sequence),
            "generation": int(header.generation),
            "live": bool(header.live),
            "sensor_pose": {
                "x": float(header.sensor_x),
                "y": float(header.sensor_y),
                "z": float(header.sensor_z),
                "qx": float(header.sensor_qx),
                "qy": float(header.sensor_qy),
                "qz": float(header.sensor_qz),
                "qw": float(header.sensor_qw),
            },
            "payload_bytes": int(header.payload_bytes),
            "clouds": {
                "live": {
                    "point_count": int(header.live_point_count),
                    "points_xyzi_f32": point_bytes.get("live", b""),
                },
                "voxel": {
                    "point_count": int(header.voxel_point_count),
                    "points_xyzi_f32": point_bytes.get("voxel", b""),
                },
                "accumulated": {
                    "point_count": int(header.accumulated_point_count),
                    "points_xyzi_f32": point_bytes.get("accumulated", b""),
                },
            },
            "grids": {
                "occupancy": grid("occupancy", header.occupancy),
                "elevation": grid("elevation", header.elevation),
                "esdf": grid("esdf", header.esdf),
                "surface_projection": grid("surface_projection", header.surface_projection),
                "ground_height": grid("ground_height", header.ground_height),
                "ground_roughness": grid("ground_roughness", header.ground_roughness),
                "ground_support": grid("ground_support", header.ground_support),
            },
        }

    def _read_navigation_goal_status(
        self,
        function: Any,
        *arguments: object,
    ) -> dict[str, object] | None:
        status = _NativeNavigationGoalStatus()
        with self._call_scope() as handle:
            result = int(function(handle, *arguments, ctypes.byref(status)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            return {
                "timestamp_s": float(status.timestamp_s),
                "frame_id": self._decode_fixed_text(status.frame_id),
                "boot_id": self._decode_fixed_text(status.boot_id),
                "sequence": int(status.sequence),
                "task_id": self._decode_fixed_text(status.task_id),
                "request_id": self._decode_fixed_text(status.request_id),
                "state": int(status.state),
                "goal_epoch": int(status.goal_epoch),
                "reason": self._decode_fixed_text(status.reason),
            }

    def _write_navigation_command_receipt(
        self,
        function: Any,
        *arguments: object,
    ) -> dict[str, object]:
        receipt = _NativeNavigationCommandReceipt()
        with self._call_scope() as handle:
            result = int(function(handle, *arguments, ctypes.byref(receipt)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            return {
                "accepted": bool(receipt.accepted),
                "kind": int(receipt.kind),
                "task_id": self._decode_fixed_text(receipt.task_id),
                "request_id": self._decode_fixed_text(receipt.request_id),
                "endpoint_timestamp_s": float(receipt.endpoint_timestamp_s),
                "reason": self._decode_fixed_text(receipt.reason),
            }

    @staticmethod
    def _decode_fixed_text(value: bytes | bytearray | memoryview) -> str:
        return bytes(value).split(b"\0", 1)[0].decode("utf-8", errors="replace")

    def last_error(self, handle: int | None = None) -> str:
        """Read the calling thread's latest native command error."""

        resolved = self.handle if handle is None and hasattr(self, "handle") else handle
        raw = self.library.lingtu_nav_client_last_error(resolved)
        if not raw:
            return "native navigation command failed"
        return bytes(raw).decode("utf-8", errors="replace")

    def require_open(self) -> None:
        """Raise when the shared native handle has already been closed."""

        if not self.handle:
            raise NativeCommandClientError("native navigation client is closed")

    def close(self) -> None:
        """Stop new calls, wait for active calls, and destroy the C++ handle."""

        with self.lock:
            if not self.handle:
                return
            handle = self.handle
            self.handle = None
            while self._active_calls:
                self._state_changed.wait()
        self.library.lingtu_nav_client_destroy(handle)


_SESSIONS: dict[tuple[str, int, int, int, int, int, int], NativeCommandSession] = {}
_SESSIONS_LOCK = threading.Lock()


def get_native_command_session(*, required: bool = False) -> NativeCommandSession | None:
    """Return the process-wide C++ command session configured by the active RunPlan."""

    raw_path = os.environ.get("LINGTU_NAV_CLIENT_LIB", "").strip()
    if not raw_path:
        if required:
            raise NativeCommandClientError("LINGTU_NAV_CLIENT_LIB is not configured")
        return None
    try:
        domain_id = int(os.environ.get("LINGTU_DDS_DOMAIN_ID", "0") or "0")
        timeout_ms = int(os.environ.get("LINGTU_NAV_CLIENT_TIMEOUT_MS", "1000") or "1000")
        goal_timeout_ms = int(os.environ.get("LINGTU_NAV_GOAL_TIMEOUT_MS", "10000") or "10000")
        cancel_timeout_ms = int(os.environ.get("LINGTU_NAV_CANCEL_TIMEOUT_MS", "2000") or "2000")
        teleop_timeout_ms = int(os.environ.get("LINGTU_NAV_TELEOP_TIMEOUT_MS", "1000") or "1000")
        operator_motion_timeout_ms = int(
            os.environ.get("LINGTU_NAV_OPERATOR_MOTION_TIMEOUT_MS", str(teleop_timeout_ms))
            or str(teleop_timeout_ms)
        )
    except ValueError as exc:
        raise NativeCommandClientError("invalid native navigation client configuration") from exc
    key = (
        str(Path(raw_path).resolve()),
        domain_id,
        max(1, timeout_ms),
        max(1, goal_timeout_ms),
        max(1, cancel_timeout_ms),
        max(1, teleop_timeout_ms),
        max(1, operator_motion_timeout_ms),
    )
    with _SESSIONS_LOCK:
        session = _SESSIONS.get(key)
        if session is None:
            session = NativeCommandSession(
                raw_path,
                domain_id=domain_id,
                timeout_ms=timeout_ms,
                goal_timeout_ms=goal_timeout_ms,
                cancel_timeout_ms=cancel_timeout_ms,
                teleop_timeout_ms=teleop_timeout_ms,
                operator_motion_timeout_ms=operator_motion_timeout_ms,
            )
            _SESSIONS[key] = session
        return session


def _close_sessions() -> None:
    with _SESSIONS_LOCK:
        sessions = list(_SESSIONS.values())
        _SESSIONS.clear()
    for session in sessions:
        session.close()


atexit.register(_close_sessions)
