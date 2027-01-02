"""Private ctypes session for the native navigation command library.

The process owns one native command session bound once against an exact matching
C ABI version. Wire payloads are decoded and bounded in Rust; Python does not
negotiate capability bits or re-validate decoded struct headers.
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

NATIVE_JOINT_STATE_MAX_JOINTS = 12
NATIVE_SEMANTIC_VIEW_MAX_VIEWS = 256
NATIVE_SEMANTIC_VIEW_MAX_CANDIDATES = 16

_VP = ctypes.c_void_p
_CP = ctypes.c_char_p
_I32 = ctypes.c_int32
_INT = ctypes.c_int
_U8 = ctypes.c_uint8
_U32 = ctypes.c_uint32
_UINT = ctypes.c_uint
_I64 = ctypes.c_int64
_U64 = ctypes.c_uint64
_ULL = ctypes.c_ulonglong
_F32 = ctypes.c_float
_F64 = ctypes.c_double
_PTR = ctypes.POINTER

_MAP_SCENE_CLOUDS = ("live", "voxel", "accumulated")
_MAP_SCENE_GRIDS = (
    "occupancy",
    "elevation",
    "esdf",
    "surface_projection",
    "ground_height",
    "ground_roughness",
    "ground_support",
)


class _NativeExternalJoint(ctypes.Structure):
    _fields_ = [(k, _F64) for k in ("q", "dq", "kp", "kd", "tau")]


class _NativeSlamCommandResponse(ctypes.Structure):
    _fields_ = [
        ("success", _I32),
        ("map_loaded", _I32),
        ("request_id", ctypes.c_char * 128),
        ("action", ctypes.c_char * 64),
        ("engine", ctypes.c_char * 64),
        ("state", ctypes.c_char * 64),
        ("message", ctypes.c_char * 256),
        ("quality", _F64),
    ]


class _NativeExternalState(ctypes.Structure):
    _fields_ = [
        ("session_id", ctypes.c_char * 129),
        ("selected", _U8),
        ("active", _U8),
        ("motors_enabled", _U8),
        ("fresh", _U8),
        ("last_sequence", _U64),
        ("joint_count", _U32),
        ("reason", ctypes.c_char * 257),
        ("input_window", _U64),
        ("motor_disable_confirmed", _U8),
    ]


class _NativeJointState(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", _F64),
        ("robot_model", ctypes.c_char * 32),
        ("joint_count", _U32),
        ("names", (ctypes.c_char * 64) * NATIVE_JOINT_STATE_MAX_JOINTS),
        ("position", _F64 * NATIVE_JOINT_STATE_MAX_JOINTS),
        ("velocity", _F64 * NATIVE_JOINT_STATE_MAX_JOINTS),
        ("effort", _F64 * NATIVE_JOINT_STATE_MAX_JOINTS),
    ]


class _NativeOperatorMotionStatus(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", _F64),
        ("active_source_id", ctypes.c_char * 129),
        ("active_source_epoch", _U64),
        ("has_active_authority", _I32),
        ("holding", _I32),
        ("has_active_sample", _I32),
        ("last_sample_sequence", _U64),
        ("admitted_sequence", _U64),
        ("final_output_sequence", _U64),
        ("authority_reason", ctypes.c_char * 256),
        ("input_gate_reason", ctypes.c_char * 128),
        ("received_age_ms", _F64),
        ("fresh", _I32),
    ]


class _NativeNavigationState(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", _F64),
        ("frame_id", ctypes.c_char * 32),
        ("boot_id", ctypes.c_char * 128),
        ("sequence", _ULL),
        ("control_mode", _I32),
        ("teleop_local_planner", _I32),
        ("lifecycle_state", _I32),
        ("active_task_id", ctypes.c_char * 128),
        ("active_request_id", ctypes.c_char * 128),
        ("goal_epoch", _ULL),
        ("map_id", ctypes.c_char * 128),
        ("map_content_epoch", _I64),
        ("planning_state", _I32),
        ("execution_state", _I32),
        ("recovery_state", _I32),
        ("progress", _F32),
        ("authority", ctypes.c_char * 32),
        ("hold_reason", ctypes.c_char * 128),
        ("failure_code", ctypes.c_char * 128),
    ]


class _NativeNavigationGoalStatus(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", _F64),
        ("frame_id", ctypes.c_char * 32),
        ("boot_id", ctypes.c_char * 128),
        ("sequence", _ULL),
        ("task_id", ctypes.c_char * 128),
        ("request_id", ctypes.c_char * 128),
        ("state", _I32),
        ("goal_epoch", _ULL),
        ("reason", ctypes.c_char * 256),
    ]


class _NativeNavigationCommandReceipt(ctypes.Structure):
    _fields_ = [
        ("task_id", ctypes.c_char * 128),
        ("request_id", ctypes.c_char * 128),
        ("accepted", _I32),
        ("kind", _I32),
        ("reason", ctypes.c_char * 256),
        ("endpoint_timestamp_s", _F64),
    ]


class _NativeInspectionTaskEvent(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", _F64),
        ("frame_id", ctypes.c_char * 32),
        ("boot_id", ctypes.c_char * 128),
        ("event_sequence", _ULL),
        ("kind", _I32),
        ("task_id", ctypes.c_char * 128),
        ("request_id", ctypes.c_char * 128),
        ("state", _I32),
        ("map_id", ctypes.c_char * 128),
        ("map_content_epoch", _I64),
        ("route_id", ctypes.c_char * 128),
        ("route_revision", _ULL),
        ("point_index", _U32),
        ("point_count", _U32),
        ("loop_index", _U32),
        ("retry_count", _U32),
        ("action", ctypes.c_char * 128),
        ("action_request_id", ctypes.c_char * 128),
        ("evidence_id", ctypes.c_char * 128),
        ("reason", ctypes.c_char * 256),
    ]


class _NativeExplorationCommandReceipt(ctypes.Structure):
    _fields_ = [
        ("accepted", _I32),
        ("request_id", ctypes.c_char * 128),
        ("exploration_run_id", ctypes.c_char * 128),
        ("reason", ctypes.c_char * 256),
        ("duplicate", _I32),
    ]


class _NativeExplorationRunEvent(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", _F64),
        ("frame_id", ctypes.c_char * 32),
        ("boot_id", ctypes.c_char * 128),
        ("event_sequence", _ULL),
        ("kind", _I32),
        ("exploration_run_id", ctypes.c_char * 128),
        ("start_request_id", ctypes.c_char * 128),
        ("command_request_id", ctypes.c_char * 128),
        ("product_session_id", ctypes.c_char * 128),
        ("state", _I32),
        ("route", ctypes.c_char * 32),
        ("map_id", ctypes.c_char * 128),
        ("map_content_epoch", _I64),
        ("reason", ctypes.c_char * 256),
        ("motion_stop_confirmed", _I32),
        ("motion_stop_reason", ctypes.c_char * 256),
    ]


class _NativePathPoint(ctypes.Structure):
    _fields_ = [("x", _F64), ("y", _F64), ("z", _F64)]


class _NativePathHeader(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", _F64),
        ("frame_id", ctypes.c_char * 32),
        ("receive_sequence", _ULL),
        ("point_count", _ULL),
    ]


class _NativePlanResult(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", _F64),
        ("frame_id", ctypes.c_char * 32),
        ("request_id", ctypes.c_char * 128),
        ("feasible", _I32),
        ("start_valid", _I32),
        ("reason", ctypes.c_char * 256),
        ("elapsed_ms", _F64),
        ("planner", ctypes.c_char * 64),
        ("start", _NativePathPoint),
        ("goal", _NativePathPoint),
        ("point_count", _ULL),
    ]


class _NativeSemanticCameraView(ctypes.Structure):
    _fields_ = [
        ("x", _F64),
        ("y", _F64),
        ("yaw", _F64),
        ("range_m", _F64),
        ("horizontal_fov_rad", _F64),
    ]


class _NativeSemanticViewCandidate(ctypes.Structure):
    _fields_ = [
        ("x", _F64),
        ("y", _F64),
        ("z", _F64),
        ("yaw", _F64),
        ("score", _F64),
        ("route_cost_m", _F64),
        ("visible_cells", _U32),
    ]


class _NativeSemanticViewResult(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", _F64),
        ("frame_id", ctypes.c_char * 32),
        ("request_id", ctypes.c_char * 128),
        ("boot_id", ctypes.c_char * 128),
        ("map_id", ctypes.c_char * 128),
        ("map_content_epoch", _I64),
        ("frame_epoch", _ULL),
        ("reference_z", _F64),
        ("available", _I32),
        ("geometry_exhausted", _I32),
        ("reason", ctypes.c_char * 256),
        ("candidate_count", _U32),
        ("candidates", _NativeSemanticViewCandidate * NATIVE_SEMANTIC_VIEW_MAX_CANDIDATES),
    ]


class _NativeTraversabilityGridHeader(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", _F64),
        ("frame_id", ctypes.c_char * 32),
        ("receive_sequence", _ULL),
        ("reset_epoch", _ULL),
        ("width", _U32),
        ("height", _U32),
        ("resolution", _F32),
        ("origin_x", _F64),
        ("origin_y", _F64),
        ("origin_z", _F64),
        ("yaw", _F64),
        ("cell_count", _ULL),
    ]


class _NativeMapScenePoint(ctypes.Structure):
    _fields_ = [("x", _F32), ("y", _F32), ("z", _F32), ("intensity", _F32)]


class _NativeOperatorMotionReceipt(ctypes.Structure):
    _fields_ = [
        ("accepted", _I32),
        ("action", _I32),
        ("request_id", ctypes.c_char * 128),
        ("source_id", ctypes.c_char * 128),
        ("source_epoch", _ULL),
        ("source_sequence", _ULL),
        ("accepted_sequence", _ULL),
        ("final_output_sequence", _ULL),
        ("endpoint_timestamp_s", _F64),
        ("reason", ctypes.c_char * 256),
    ]


class _NativeMapSceneGridHeader(ctypes.Structure):
    _fields_ = [
        ("width", _U32),
        ("height", _U32),
        ("resolution", _F32),
        ("origin_x", _F64),
        ("origin_y", _F64),
        ("origin_z", _F64),
        ("origin_qx", _F64),
        ("origin_qy", _F64),
        ("origin_qz", _F64),
        ("origin_qw", _F64),
        ("cell_count", _ULL),
    ]


class _NativeMapSceneHeader(ctypes.Structure):
    _fields_ = [
        ("timestamp_s", _F64),
        ("frame_id", ctypes.c_char * 32),
        ("producer_boot_id", ctypes.c_char * 128),
        ("receive_sequence", _ULL),
        ("reset_epoch", _ULL),
        ("observation_sequence", _ULL),
        ("generation", _ULL),
        ("live", _I32),
        ("sensor_x", _F64),
        ("sensor_y", _F64),
        ("sensor_z", _F64),
        ("sensor_qx", _F64),
        ("sensor_qy", _F64),
        ("sensor_qz", _F64),
        ("sensor_qw", _F64),
        ("payload_bytes", _ULL),
        *[(f"{name}_point_count", _ULL) for name in _MAP_SCENE_CLOUDS],
        *[(name, _NativeMapSceneGridHeader) for name in _MAP_SCENE_GRIDS],
    ]


class _NativeMapSceneBuffers(ctypes.Structure):
    _fields_ = [
        *[
            field
            for name in _MAP_SCENE_CLOUDS
            for field in ((f"{name}_points", _PTR(_NativeMapScenePoint)), (f"{name}_point_capacity", _ULL))
        ],
        *[
            field
            for name in _MAP_SCENE_GRIDS
            for field in ((f"{name}_cells", _PTR(_F32)), (f"{name}_cell_capacity", _ULL))
        ],
    ]


class _NativeMapSceneHealth(ctypes.Structure):
    _fields_ = [
        ("received_samples", _ULL),
        ("valid_samples", _ULL),
        ("stale_samples", _ULL),
        ("invalid_samples", _ULL),
        ("capacity_rejections", _ULL),
        ("replaced_samples", _ULL),
        ("consumer_buffer_retries", _ULL),
        ("last_receive_sequence", _ULL),
        ("last_generation", _ULL),
        ("last_sample_timestamp_s", _F64),
        ("pending", _I32),
        ("last_error", ctypes.c_char * 256),
        ("state_received_samples", _ULL),
        ("state_valid_samples", _ULL),
        ("state_stale_samples", _ULL),
        ("state_invalid_samples", _ULL),
        ("state_timestamp_s", _F64),
        ("state_producer_boot_id", ctypes.c_char * 128),
        ("state_received", _I32),
        ("state_running", _I32),
        ("state_live", _I32),
        ("state_required_publications_ready", _I32),
        ("state_current_generation_published", _I32),
        ("state_capacity_limited", _I32),
        ("state_reset_epoch", _ULL),
        ("state_observation_sequence", _ULL),
        ("state_generation", _ULL),
        ("state_scene_published_generation", _ULL),
        ("state_error", ctypes.c_char * 256),
    ]


_CORE_ABI_SIGNATURES: dict[str, tuple[list[Any], Any]] = {
    "lingtu_nav_client_abi_version": ([], _U32),
    "lingtu_nav_client_create": ([_INT], _VP),
    "lingtu_nav_client_destroy": ([_VP], None),
    "lingtu_nav_client_last_error": ([_VP], _CP),
}

_NAV_RECEIPT_P = _PTR(_NativeNavigationCommandReceipt)
_EXP_RECEIPT_P = _PTR(_NativeExplorationCommandReceipt)
_OP_RECEIPT_P = _PTR(_NativeOperatorMotionReceipt)
_GOAL_STATUS_P = _PTR(_NativeNavigationGoalStatus)

_REASON_ONLY_ARGS = [_VP, _CP, _CP, _INT]
_REASON_RECEIPT_ARGS = [_VP, _CP, _CP, _INT, _NAV_RECEIPT_P]
_TASK_LIFECYCLE_RECEIPT_ARGS = [_VP, _CP, _CP, _CP, _INT, _NAV_RECEIPT_P]
_EXPLORATION_RECEIPT_ARGS = [_VP, _CP, _CP, _CP, _CP, _INT, _EXP_RECEIPT_P]
_INSPECTION_LIFECYCLE_ARGS = [_VP, _CP, _CP, _CP, _INT]
_PATH_TAKE_ARGS = [_VP, _PTR(_NativePathHeader), _PTR(_NativePathPoint), _ULL]
_OPERATOR_MOTION_REASON_RECEIPT_ARGS = [_VP, _CP, _CP, _ULL, _ULL, _CP, _INT, _OP_RECEIPT_P]

_ABI_SIGNATURES: dict[str, tuple[list[Any], Any]] = {
    **_CORE_ABI_SIGNATURES,
    "lingtu_nav_client_start_task": (
        [_VP, _CP, _CP, _F64, _F64, _F64, _F64, _CP, _I64, _F64, _F64, _INT, _INT, _NAV_RECEIPT_P],
        _INT,
    ),
    "lingtu_nav_client_preview_plan": (
        [_VP, _CP, _F64, _F64, _F64, _F64, _INT, _PTR(_NativePlanResult), _PTR(_NativePathPoint), _ULL],
        _INT,
    ),
    "lingtu_nav_client_query_semantic_views": (
        [
            _VP, _CP, _CP, _I64, _CP, _ULL, _F64, _F64, _F64,
            _PTR(_NativeSemanticCameraView), _U32, _INT, _PTR(_NativeSemanticViewResult),
        ],
        _INT,
    ),
    "lingtu_nav_client_cancel_task": (_TASK_LIFECYCLE_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_pause_task": (_TASK_LIFECYCLE_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_resume_task": (_TASK_LIFECYCLE_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_select_planner": ([_VP, _CP, _CP, _INT, _NAV_RECEIPT_P], _INT),
    "lingtu_nav_client_configure_mode": (
        [_VP, _I32, _I32, _CP, _CP, _I64, _CP, _CP, _CP, _CP, _INT, _NAV_RECEIPT_P],
        _INT,
    ),
    "lingtu_nav_client_prewarm_map": (
        [_VP, _CP, _CP, _I64, _CP, _CP, _CP, _INT, _NAV_RECEIPT_P],
        _INT,
    ),
    "lingtu_nav_client_slam_command": (
        [_VP, _CP, _CP, _I32, _F64, _F64, _F64, _F64, _INT, _CP, _PTR(_NativeSlamCommandResponse)],
        _INT,
    ),
    "lingtu_nav_client_set_task_speed_limit": ([_VP, _CP, _CP, _F64, _INT, _NAV_RECEIPT_P], _INT),
    "lingtu_nav_client_stop": (_REASON_ONLY_ARGS, _INT),
    "lingtu_nav_client_estop": (_REASON_ONLY_ARGS, _INT),
    "lingtu_nav_client_clear_estop": (_REASON_ONLY_ARGS, _INT),
    "lingtu_nav_client_resume_autonomy": (_REASON_ONLY_ARGS, _INT),
    "lingtu_nav_client_resume_autonomy_with_receipt": (_REASON_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_stand": (_REASON_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_sit": (_REASON_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_enable_motors": (_REASON_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_disable_motors": (_REASON_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_switch_profile": ([_VP, _CP, _CP, _CP, _INT, _NAV_RECEIPT_P], _INT),
    "lingtu_nav_client_external_control": ([_VP, _I32, _CP, _CP, _CP, _INT, _NAV_RECEIPT_P], _INT),
    "lingtu_nav_client_external_frame": ([_VP, _CP, _U64, _U64, _PTR(_NativeExternalJoint), _U32], _INT),
    "lingtu_nav_client_external_heartbeat": ([_VP, _CP], _INT),
    "lingtu_nav_client_external_status": ([_VP, _PTR(_NativeExternalState)], _INT),
    "lingtu_nav_client_start_exploration": (_EXPLORATION_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_pause_exploration": (_EXPLORATION_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_resume_exploration": (_EXPLORATION_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_stop_exploration": (_EXPLORATION_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_set_directed_exploration_target": (
        [_VP, _CP, _CP, _F64, _F64, _F64, _CP, _CP, _INT, _EXP_RECEIPT_P],
        _INT,
    ),
    "lingtu_nav_client_clear_directed_exploration_target": (_EXPLORATION_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_configure_exploration_route": (
        [_VP, _CP, _CP, _CP, _CP, _I64, _CP, _CP, _CP, _INT, _EXP_RECEIPT_P],
        _INT,
    ),
    "lingtu_nav_client_start_inspection_task": ([_VP, _CP, _CP, _CP, _ULL, _INT], _INT),
    "lingtu_nav_client_pause_inspection_task": (_INSPECTION_LIFECYCLE_ARGS, _INT),
    "lingtu_nav_client_resume_inspection_task": (_INSPECTION_LIFECYCLE_ARGS, _INT),
    "lingtu_nav_client_cancel_inspection_task": (_INSPECTION_LIFECYCLE_ARGS, _INT),
    "lingtu_nav_client_operator_motion_claim": (
        [_VP, _CP, _CP, _ULL, _ULL, _UINT, _INT, _OP_RECEIPT_P],
        _INT,
    ),
    "lingtu_nav_client_operator_motion_sample": (
        [_VP, _CP, _CP, _ULL, _ULL, _INT, _INT, _F64, _F64, _F64, _UINT, _INT],
        _INT,
    ),
    "lingtu_nav_client_operator_motion_hold": (_OPERATOR_MOTION_REASON_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_operator_motion_release": (_OPERATOR_MOTION_REASON_RECEIPT_ARGS, _INT),
    "lingtu_nav_client_read_navigation_state": ([_VP, _PTR(_NativeNavigationState)], _INT),
    "lingtu_nav_client_read_operator_motion_status": (
        [_VP, _U32, _PTR(_NativeOperatorMotionStatus)],
        _INT,
    ),
    "lingtu_nav_client_take_navigation_goal_status": ([_VP, _GOAL_STATUS_P], _INT),
    "lingtu_nav_client_take_inspection_task_event": ([_VP, _PTR(_NativeInspectionTaskEvent)], _INT),
    "lingtu_nav_client_take_exploration_run_event": ([_VP, _PTR(_NativeExplorationRunEvent)], _INT),
    "lingtu_nav_client_get_navigation_goal_status": ([_VP, _CP, _GOAL_STATUS_P], _INT),
    "lingtu_nav_client_get_navigation_task_status": ([_VP, _CP, _GOAL_STATUS_P], _INT),
    "lingtu_nav_client_take_global_path": (_PATH_TAKE_ARGS, _INT),
    "lingtu_nav_client_take_local_path": (_PATH_TAKE_ARGS, _INT),
    "lingtu_nav_client_take_traversability_grid": (
        [_VP, _PTR(_NativeTraversabilityGridHeader), _PTR(_U8), _ULL],
        _INT,
    ),
    "lingtu_nav_client_take_joint_state": ([_VP, _PTR(_NativeJointState)], _INT),
    "lingtu_nav_client_take_map_scene": (
        [_VP, _PTR(_NativeMapSceneHeader), _PTR(_NativeMapSceneBuffers)],
        _INT,
    ),
    "lingtu_nav_client_read_map_scene_health": ([_VP, _PTR(_NativeMapSceneHealth)], _INT),
}

_NAV_STATE_BOOLS = frozenset({"teleop_local_planner"})
_NAV_RECEIPT_BOOLS = frozenset({"accepted"})
_EXP_RECEIPT_BOOLS = frozenset({"accepted", "duplicate"})
_EXP_EVENT_BOOLS = frozenset({"motion_stop_confirmed"})
_SLAM_RESP_BOOLS = frozenset({"success", "map_loaded"})
_EXT_STATE_BOOLS = frozenset(
    {"selected", "active", "motors_enabled", "fresh", "motor_disable_confirmed"}
)
_OP_STATUS_BOOLS = frozenset({"has_active_authority", "holding", "has_active_sample", "fresh"})
_MAP_HEALTH_BOOLS = frozenset(
    {
        "pending",
        "state_received",
        "state_running",
        "state_live",
        "state_required_publications_ready",
        "state_current_generation_published",
        "state_capacity_limited",
    }
)


def _decode_fixed_text(value: bytes | bytearray | memoryview) -> str:
    return bytes(value).split(b"\0", 1)[0].decode("utf-8", errors="replace")


def _unpack_struct(
    obj: ctypes.Structure,
    bools: frozenset[str] = frozenset(),
) -> dict[str, object]:
    out: dict[str, object] = {}
    for name, _ in obj._fields_:
        val = getattr(obj, name)
        if name in bools:
            out[name] = bool(val)
        elif isinstance(val, (bytes, bytearray, memoryview)):
            out[name] = _decode_fixed_text(val)
        else:
            out[name] = val
    return out


def _pos_ms(value: int | None, default: int) -> int:
    return max(1, int(default if value is None else value))


def _encode(value: object, default: str = "") -> bytes:
    return str(value or default).encode("utf-8")


class NativeCommandClientError(RuntimeError):
    """Raised when the native command session cannot be loaded or invoked."""


class NativeCommandSession:
    """Thread-safe owner of one process-local native command client handle."""

    _decode_fixed_text = staticmethod(_decode_fixed_text)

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
        self.timeout_ms = _pos_ms(timeout_ms, 1000)
        self.goal_timeout_ms = _pos_ms(goal_timeout_ms, self.timeout_ms)
        self.cancel_timeout_ms = _pos_ms(cancel_timeout_ms, self.timeout_ms)
        self.teleop_timeout_ms = _pos_ms(teleop_timeout_ms, self.timeout_ms)
        self.operator_motion_timeout_ms = _pos_ms(operator_motion_timeout_ms, self.teleop_timeout_ms)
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
            raise NativeCommandClientError(f"native navigation client ABI symbol missing: {symbol}")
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
            if int(function(handle, *args)) != 0:
                raise NativeCommandClientError(self.last_error(handle))

    def _take_struct(
        self,
        function: Any,
        struct_cls: type[ctypes.Structure],
        *args: object,
        bools: frozenset[str] = frozenset(),
    ) -> dict[str, object] | None:
        out = struct_cls()
        with self._call_scope() as handle:
            result = int(function(handle, *args, ctypes.byref(out)))
            if result < 0:
                raise NativeCommandClientError(self.last_error(handle))
            if result == 0:
                return None
            return _unpack_struct(out, bools)

    def _call_struct(
        self,
        function: Any,
        struct_cls: type[ctypes.Structure],
        *args: object,
        bools: frozenset[str] = frozenset(),
        require_zero: bool = True,
    ) -> dict[str, object]:
        out = struct_cls()
        with self._call_scope() as handle:
            result = int(function(handle, *args, ctypes.byref(out)))
            if (result != 0) if require_zero else (result < 0):
                raise NativeCommandClientError(self.last_error(handle))
            return _unpack_struct(out, bools)

    def call_with_exploration_receipt(
        self,
        function_name: str,
        *args: object,
    ) -> dict[str, object]:
        """Invoke one exploration command and return its correlated ACK."""

        return self._call_struct(
            self._func(function_name),
            _NativeExplorationCommandReceipt,
            *args,
            bools=_EXP_RECEIPT_BOOLS,
        )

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
            raise ValueError(f"semantic view history exceeds {NATIVE_SEMANTIC_VIEW_MAX_VIEWS} views")
        view_buffer = (_NativeSemanticCameraView * len(views))(
            *[
                _NativeSemanticCameraView(
                    float(view["x"]),
                    float(view["y"]),
                    float(view["yaw"]),
                    float(view.get("range_m", camera_range_m)),
                    float(view.get("horizontal_fov_rad", camera_horizontal_fov_rad)),
                )
                for view in views
            ]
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
                    _encode(frame_id, "map"),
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
                raise NativeCommandClientError("native semantic view query exceeded candidate capacity")
            return {
                "timestamp_s": float(result.timestamp_s),
                "frame_id": _decode_fixed_text(result.frame_id),
                "request_id": _decode_fixed_text(result.request_id),
                "boot_id": _decode_fixed_text(result.boot_id),
                "map_id": _decode_fixed_text(result.map_id),
                "map_content_epoch": int(result.map_content_epoch),
                "frame_epoch": int(result.frame_epoch),
                "reference_z": float(result.reference_z),
                "available": bool(result.available),
                "geometry_exhausted": bool(result.geometry_exhausted),
                "reason": _decode_fixed_text(result.reason),
                "candidates": [_unpack_struct(c) for c in result.candidates[:count]],
            }

    def read_navigation_state(self) -> dict[str, object] | None:
        """Return the latest owning native navigation snapshot, if published."""

        return self._take_struct(
            self._func("lingtu_nav_client_read_navigation_state"),
            _NativeNavigationState,
            bools=_NAV_STATE_BOOLS,
        )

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
        flags = (state.has_active_authority, state.holding, state.has_active_sample, state.fresh)
        if (
            result != 1
            or any(flag not in (0, 1) for flag in flags)
            or not math.isfinite(state.timestamp_s)
            or state.timestamp_s <= 0
            or not math.isfinite(state.received_age_ms)
            or state.received_age_ms < 0
        ):
            raise NativeCommandClientError("invalid native operator motion status")
        out = _unpack_struct(state, _OP_STATUS_BOOLS)
        if out["has_active_authority"] and (
            not out["active_source_id"] or out["active_source_epoch"] == 0
        ):
            raise NativeCommandClientError(
                "native operator motion status has no active source identity"
            )
        out["fresh"] = bool(state.fresh) and state.received_age_ms <= max_age_ms
        return out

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

        return self._take_struct(
            self._func("lingtu_nav_client_take_inspection_task_event"),
            _NativeInspectionTaskEvent,
        )

    def take_exploration_run_event(self) -> dict[str, object] | None:
        """Pop one validated native Explore lifecycle fact."""

        return self._take_struct(
            self._func("lingtu_nav_client_take_exploration_run_event"),
            _NativeExplorationRunEvent,
            bools=_EXP_EVENT_BOOLS,
        )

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

        task, request = str(task_id or "").strip(), str(request_id or "").strip()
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

        return self._request_navigation_task_lifecycle(
            "lingtu_nav_client_cancel_task",
            task_id=task_id,
            request_id=request_id,
            reason=reason or "cancel",
            require_distinct=False,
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
        acceptance_radius = 0.0 if acceptance_radius_m is None else float(acceptance_radius_m)
        function = self._func("lingtu_nav_client_preview_plan")
        result = _NativePlanResult()
        fixed_args = (request.encode("utf-8"), float(x), float(y), float(z), acceptance_radius, self.goal_timeout_ms)
        with self._call_scope() as handle:
            status = int(function(handle, *fixed_args, ctypes.byref(result), None, 0))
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
                    function(handle, *fixed_args, ctypes.byref(result), point_buffer, point_count)
                )
                if status != 1:
                    if status < 0:
                        raise NativeCommandClientError(self.last_error(handle))
                    raise NativeCommandClientError(
                        "native plan preview did not complete its buffered copy"
                    )
                actual_count = int(result.point_count)
                if actual_count < 0 or actual_count > point_count:
                    raise NativeCommandClientError("native plan preview returned inconsistent point count")
                path = [{"x": float(p.x), "y": float(p.y), "z": float(p.z)} for p in point_buffer[:actual_count]]
            else:
                if status < 0:
                    raise NativeCommandClientError(self.last_error(handle))
                raise NativeCommandClientError(f"native plan preview returned unexpected status {status}")
            return {
                "timestamp_s": float(result.timestamp_s),
                "frame_id": _decode_fixed_text(result.frame_id),
                "request_id": _decode_fixed_text(result.request_id),
                "feasible": bool(result.feasible),
                "start_valid": bool(result.start_valid),
                "reason": _decode_fixed_text(result.reason),
                "elapsed_ms": float(result.elapsed_ms),
                "planner": _decode_fixed_text(result.planner),
                "start": {"x": float(result.start.x), "y": float(result.start.y), "z": float(result.start.z)},
                "goal": {"x": float(result.goal.x), "y": float(result.goal.y), "z": float(result.goal.z)},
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
            _encode(map_path),
            _encode(map_id),
            int(map_content_epoch),
            _encode(map_frame, "map"),
            _encode(mode_name),
            _encode(request_id),
            _encode(reason, "mode_switch"),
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
            _encode(map_path),
            _encode(map_id),
            int(map_content_epoch),
            _encode(map_frame, "map"),
            _encode(request_id),
            _encode(reason, "save_map_prewarm"),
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
        """Issue one SLAM mode/relocalization command over the resident native session."""

        has_pose = initial_pose is not None
        px = float(initial_pose[0]) if has_pose else 0.0
        py = float(initial_pose[1]) if has_pose else 0.0
        pz = float(initial_pose[2]) if has_pose and len(initial_pose) == 4 else 0.0
        pyaw = float(initial_pose[-1]) if has_pose else 0.0
        # slamd's wire protocol uses underscored action names (e.g. start_odometry),
        # while RuntimeModeController passes CLI-style hyphenated names (start-odometry).
        wire_action = str(action or "").strip().replace("-", "_")
        return self._call_struct(
            self._func("lingtu_nav_client_slam_command"),
            _NativeSlamCommandResponse,
            wire_action.encode("utf-8"),
            _encode(map_path),
            1 if has_pose else 0,
            px,
            py,
            pz,
            pyaw,
            max(100, int(timeout_ms)),
            _encode(request_id),
            bools=_SLAM_RESP_BOOLS,
        )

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
            _encode(request_id),
            str(route).encode("utf-8"),
            str(product_session_id).encode("utf-8"),
            _encode(map_id),
            int(map_content_epoch),
            _encode(map_frame, "map"),
            _encode(occupancy_path),
            _encode(reason, "mode_switch"),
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
        self, task_id: str, request_id: str, reason: str,
    ) -> dict[str, object]:
        """Request a stop-confirmed pause for one logical task."""

        return self._request_navigation_task_lifecycle(
            "lingtu_nav_client_pause_task",
            task_id=task_id,
            request_id=request_id,
            reason=reason or "operator_pause",
        )

    def resume_navigation_task(
        self, task_id: str, request_id: str, reason: str,
    ) -> dict[str, object]:
        """Request continuation of the same paused logical task."""

        return self._request_navigation_task_lifecycle(
            "lingtu_nav_client_resume_task",
            task_id=task_id,
            request_id=request_id,
            reason=reason or "operator_resume",
        )

    def resume_autonomy_with_receipt(self, request_id: str, reason: str) -> dict[str, object]:
        """Release manual takeover and return the correlated native ACK."""

        return self._write_navigation_command_receipt(
            self._func("lingtu_nav_client_resume_autonomy_with_receipt"),
            _encode(request_id),
            _encode(reason, "resume_autonomy"),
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
                _NativeExternalJoint(*(float(joint[f]) for f in ("q", "dq", "kp", "kd", "tau")))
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
        return self._take_struct(
            self._func("lingtu_nav_client_external_status"),
            _NativeExternalState,
            bools=_EXT_STATE_BOOLS,
        )

    def _request_navigation_task_lifecycle(
        self,
        symbol: str,
        *,
        task_id: str,
        request_id: str,
        reason: str,
        require_distinct: bool = True,
    ) -> dict[str, object]:
        function = self._func(symbol)
        task, request = str(task_id or "").strip(), str(request_id or "").strip()
        if not task:
            raise ValueError("task_id is required")
        if not request:
            raise ValueError("request_id is required")
        if require_distinct and task == request:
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
                    raise NativeCommandClientError("native path telemetry requested an invalid point buffer")
                point_buffer = (_NativePathPoint * point_count)()
                result = int(function(handle, ctypes.byref(header), point_buffer, point_count))
                if result != 1:
                    if result < 0:
                        raise NativeCommandClientError(self.last_error(handle))
                    raise NativeCommandClientError("native path telemetry did not complete its buffered copy")
                actual_count = int(header.point_count)
                if actual_count < 0 or actual_count > point_count:
                    raise NativeCommandClientError("native path telemetry returned inconsistent point count")
                points = [{"x": float(p.x), "y": float(p.y), "z": float(p.z)} for p in point_buffer[:actual_count]]
            else:
                raise NativeCommandClientError(f"native path telemetry returned unexpected status {result}")
            return {
                "timestamp_s": float(header.timestamp_s),
                "frame_id": _decode_fixed_text(header.frame_id),
                "receive_sequence": int(header.receive_sequence),
                "points": points,
            }

    @staticmethod
    def _slice_scene_buffers(
        expected: dict[str, int],
        actual: dict[str, int],
        buffers: dict[str, Any],
        stride: int,
        unit: str,
    ) -> dict[str, bytes]:
        out: dict[str, bytes] = {}
        for name, count in actual.items():
            if count < 0 or count > expected[name]:
                raise NativeCommandClientError(
                    f"native map scene returned inconsistent {name} {unit} count"
                )
            buf = buffers.get(name)
            out[name] = (
                ctypes.string_at(ctypes.addressof(buf), count * stride)
                if count and buf is not None
                else b""
            )
        return out

    def take_map_scene(self) -> dict[str, object] | None:
        """Pop one coherent MapScene validated and bounded by the native client."""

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
                raise NativeCommandClientError(f"native map scene returned unexpected status {result}")

            point_counts = {n: int(getattr(header, f"{n}_point_count")) for n in _MAP_SCENE_CLOUDS}
            grid_counts = {n: int(getattr(header, n).cell_count) for n in _MAP_SCENE_GRIDS}
            point_buffers = {n: (_NativeMapScenePoint * c)() for n, c in point_counts.items() if c}
            grid_buffers = {n: (_F32 * c)() for n, c in grid_counts.items() if c}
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
                raise NativeCommandClientError("native map scene did not complete its buffered copy")
            copied_points = {n: int(getattr(header, f"{n}_point_count")) for n in _MAP_SCENE_CLOUDS}
            copied_grids = {n: int(getattr(header, n).cell_count) for n in _MAP_SCENE_GRIDS}
            point_bytes = self._slice_scene_buffers(
                point_counts, copied_points, point_buffers, ctypes.sizeof(_NativeMapScenePoint), "point"
            )
            grid_bytes = self._slice_scene_buffers(
                grid_counts, copied_grids, grid_buffers, ctypes.sizeof(_F32), "cell"
            )
            return self._map_scene_result(header, point_bytes, grid_bytes)

    def take_traversability_grid(self) -> dict[str, object] | None:
        """Pop one native traversability-grid sample validated by the native client."""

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
            cells = (_U8 * count)()
            result = int(function(handle, ctypes.byref(header), cells, count))
            if result != 1:
                if result < 0:
                    raise NativeCommandClientError(self.last_error(handle))
                raise NativeCommandClientError("native traversability grid buffered copy was incomplete")
            actual_count = int(header.cell_count)
            if actual_count < 0 or actual_count > count:
                raise NativeCommandClientError("native traversability grid returned inconsistent cell count")
            return {
                "timestamp_s": float(header.timestamp_s),
                "frame_id": _decode_fixed_text(header.frame_id),
                "receive_sequence": int(header.receive_sequence),
                "reset_epoch": int(header.reset_epoch),
                "width": int(header.width),
                "height": int(header.height),
                "resolution": float(header.resolution),
                "origin": {"x": float(header.origin_x), "y": float(header.origin_y), "z": float(header.origin_z)},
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
            "robot_model": _decode_fixed_text(state.robot_model),
            "names": [_decode_fixed_text(bytes(state.names[i])) for i in range(count)],
            "position": list(state.position[:count]),
            "velocity": list(state.velocity[:count]),
            "effort": list(state.effort[:count]),
        }

    def read_map_scene_health(self) -> dict[str, object]:
        """Return native MapScene receive, rejection, and capacity counters."""

        return self._call_struct(
            self._func("lingtu_nav_client_read_map_scene_health"),
            _NativeMapSceneHealth,
            bools=_MAP_HEALTH_BOOLS,
            require_zero=False,
        )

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
                    k: float(getattr(value, f"origin_{k}"))
                    for k in ("x", "y", "z", "qx", "qy", "qz", "qw")
                },
                "cell_count": int(value.cell_count),
                "values_f32": grid_bytes.get(name, b""),
            }

        return {
            "timestamp_s": float(header.timestamp_s),
            "frame_id": _decode_fixed_text(header.frame_id),
            "producer_boot_id": _decode_fixed_text(header.producer_boot_id),
            "receive_sequence": int(header.receive_sequence),
            "reset_epoch": int(header.reset_epoch),
            "observation_sequence": int(header.observation_sequence),
            "generation": int(header.generation),
            "live": bool(header.live),
            "sensor_pose": {
                k: float(getattr(header, f"sensor_{k}"))
                for k in ("x", "y", "z", "qx", "qy", "qz", "qw")
            },
            "payload_bytes": int(header.payload_bytes),
            "clouds": {
                name: {
                    "point_count": int(getattr(header, f"{name}_point_count")),
                    "points_xyzi_f32": point_bytes.get(name, b""),
                }
                for name in _MAP_SCENE_CLOUDS
            },
            "grids": {name: grid(name, getattr(header, name)) for name in _MAP_SCENE_GRIDS},
        }

    def _read_navigation_goal_status(
        self,
        function: Any,
        *arguments: object,
    ) -> dict[str, object] | None:
        return self._take_struct(function, _NativeNavigationGoalStatus, *arguments)

    def _write_navigation_command_receipt(
        self,
        function: Any,
        *arguments: object,
    ) -> dict[str, object]:
        return self._call_struct(
            function,
            _NativeNavigationCommandReceipt,
            *arguments,
            bools=_NAV_RECEIPT_BOOLS,
            require_zero=False,
        )

    def last_error(self, handle: int | None = None) -> str:
        """Read the calling thread's latest native command error."""

        resolved = self.handle if handle is None and hasattr(self, "handle") else handle
        raw = self.library.lingtu_nav_client_last_error(resolved)
        return bytes(raw).decode("utf-8", errors="replace") if raw else "native navigation command failed"

    def require_open(self) -> None:
        """Raise when the shared native handle has already been closed."""

        if not self.handle:
            raise NativeCommandClientError("native navigation client is closed")

    def close(self) -> None:
        """Stop new calls, wait for active calls, and destroy the native handle."""

        with self.lock:
            if not self.handle:
                return
            handle = self.handle
            self.handle = None
            while self._active_calls:
                self._state_changed.wait()
        self.library.lingtu_nav_client_destroy(handle)


class _SessionView:
    """Shared lifecycle for typed views over a NativeCommandSession."""

    def __init__(self, library_path: str | os.PathLike[str], **session_kwargs: Any) -> None:
        self._session = NativeCommandSession(library_path, **session_kwargs)
        self._owns_session = True

    @classmethod
    def _from_session(cls, session: NativeCommandSession):
        instance = cls.__new__(cls)
        instance._session = session
        instance._owns_session = False
        session.require_open()
        return instance

    def close(self) -> None:
        """Close a directly owned session; factory views leave it shared."""

        if self._owns_session:
            self._session.close()


def _session_view(cls: type[Any], *, required: bool = False) -> Any | None:
    session = get_native_command_session(required=required)
    return None if session is None else cls._from_session(session)


_SESSIONS: dict[tuple[str, int, int, int, int, int, int], NativeCommandSession] = {}
_SESSIONS_LOCK = threading.Lock()


def get_native_command_session(*, required: bool = False) -> NativeCommandSession | None:
    """Return the process-wide native command session configured by the active RunPlan."""

    raw_path = os.environ.get("LINGTU_NAV_CLIENT_LIB", "").strip()
    if not raw_path:
        if required:
            raise NativeCommandClientError("LINGTU_NAV_CLIENT_LIB is not configured")
        return None
    try:
        def _env_int(name: str, default: int) -> int:
            return int(os.environ.get(name, str(default)) or str(default))

        domain_id = _env_int("LINGTU_DDS_DOMAIN_ID", 0)
        timeout_ms = _env_int("LINGTU_NAV_CLIENT_TIMEOUT_MS", 1000)
        goal_timeout_ms = _env_int("LINGTU_NAV_GOAL_TIMEOUT_MS", 10000)
        cancel_timeout_ms = _env_int("LINGTU_NAV_CANCEL_TIMEOUT_MS", 2000)
        teleop_timeout_ms = _env_int("LINGTU_NAV_TELEOP_TIMEOUT_MS", 1000)
        operator_motion_timeout_ms = _env_int("LINGTU_NAV_OPERATOR_MOTION_TIMEOUT_MS", teleop_timeout_ms)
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
