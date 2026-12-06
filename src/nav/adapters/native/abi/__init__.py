"""Private ctypes session for the native navigation command library."""

from __future__ import annotations

import atexit
import ctypes
import math
import os
import threading
from contextlib import contextmanager
from pathlib import Path
from typing import Any, Iterator

from .structs import (
    NATIVE_COMMAND_ABI_VERSION,
    NativeCommandClientError,
    NATIVE_JOINT_STATE_MAX_JOINTS,
    NATIVE_MAP_SCENE_MAX_GRID_CELLS_PER_LAYER,
    NATIVE_MAP_SCENE_MAX_PAYLOAD_BYTES,
    NATIVE_MAP_SCENE_MAX_POINTS_PER_LAYER,
    NATIVE_MAP_SCENE_MAX_TOTAL_GRID_CELLS,
    NATIVE_MAP_SCENE_MAX_TOTAL_POINTS,
    NATIVE_SEMANTIC_VIEW_MAX_CANDIDATES,
    NATIVE_SEMANTIC_VIEW_MAX_VIEWS,
    NATIVE_TRAVERSABILITY_MAX_CELLS,
    _NativeExternalJoint,
    _NativeSlamCommandResponse,
    _NativeExternalState,
    _NativeJointState,
    _NativeOperatorMotionStatus,
    _NativeNavigationState,
    _NativeNavigationGoalStatus,
    _NativeNavigationCommandReceipt,
    _NativeInspectionTaskEvent,
    _NativeExplorationCommandReceipt,
    _NativeExplorationRunEvent,
    _NativePathPoint,
    _NativePathHeader,
    _NativePlanResult,
    _NativeSemanticCameraView,
    _NativeSemanticViewCandidate,
    _NativeSemanticViewResult,
    _NativeTraversabilityGridHeader,
    _NativeMapScenePoint,
    _NativeOperatorMotionReceipt,
    _NativeMapSceneGridHeader,
    _NativeMapSceneHeader,
    _NativeMapSceneBuffers,
    _NativeMapSceneHealth,
)
from .signatures import (
    _ABI_SIGNATURES,
    _CORE_ABI_SIGNATURES,
    _EXPLORATION_RECEIPT_ARGS,
    _INSPECTION_LIFECYCLE_ARGS,
    _OPERATOR_MOTION_REASON_RECEIPT_ARGS,
    _PATH_TAKE_ARGS,
    _REASON_ONLY_ARGS,
    _REASON_RECEIPT_ARGS,
    _TASK_LIFECYCLE_RECEIPT_ARGS,
)
from .commands import _CommandsMixin
from .readers import _ReadersMixin


class NativeCommandSession(_CommandsMixin, _ReadersMixin):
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
