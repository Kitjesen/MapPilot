"""Zero-dependency Python bindings to LingTu's native Rust ``lingtu_zenoh_bus`` cdylib.

Exposes Zenoh 1.x Session, Publisher, Subscriber, Liveliness, and Queryable/Get
RPC over ``ctypes`` without adding third-party Python dependencies.
"""

from __future__ import annotations

import atexit
import ctypes
import json
import os
import sys
import threading
from collections.abc import Callable
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path
from typing import Any

LT_ZBUS_OK = 0
LT_ZBUS_ERR_INVALID_ARG = -1
LT_ZBUS_ERR_TRANSPORT = -2
LT_ZBUS_ERR_TIMEOUT = -3
LT_ZBUS_ERR_NO_DATA = -4

_REPO_ROOT = Path(__file__).resolve().parents[2]


class QosProfile(IntEnum):
    """Named QoS profiles matching ``lingtu_zenoh_bus::qos::QosProfile`` 1:1."""

    DEFAULT = 0
    SENSOR_STREAM = 1
    RAW_LIDAR_STREAM = 2
    HIGH_FREQ_STATE = 3
    LOCALIZATION_HEALTH = 4
    CONTROL_COMMAND = 5
    FINAL_VELOCITY_COMMAND = 6
    COMMAND_REQUEST = 7
    COMMAND_ACK = 8
    OPERATOR_MOTION_CONTROL = 9
    OPERATOR_MOTION_SAMPLE = 10
    OPERATOR_MOTION_ACK = 11
    OPERATOR_MOTION_STATUS = 12
    INSPECTION_EVIDENCE = 13
    TASK_EVENT = 14
    CAMERA_STREAM = 15
    CAMERA_INFO = 16
    GLOBAL_PATH = 17
    SYSTEM_STATUS = 18
    EVENT = 19
    MAP_GRID = 20
    LOCAL_RISK_GRID = 21
    TF_DYNAMIC = 22
    TF_STATIC = 23
    LIDAR_POINTCLOUD = 24
    MAP_CLOUD = 25
    MAP_SCENE = 26


@dataclass(frozen=True)
class ZenohSample:
    """One received sample popped from a ``ZenohSubscriber`` ring buffer."""

    payload: bytes
    recv_ns: int
    source_ns: int = 0


class ZenohBusUnavailableError(RuntimeError):
    """Raised when the native ``lingtu_zenoh_bus`` shared library cannot be loaded."""


class ZenohBusError(RuntimeError):
    """Raised when a native ``lingtu_zenoh_bus`` operation fails."""


class _OwnedBytes(ctypes.Structure):
    _fields_ = [
        ("data", ctypes.POINTER(ctypes.c_uint8)),
        ("len", ctypes.c_size_t),
        ("cap", ctypes.c_size_t),
    ]


_QUERY_HANDLER_CB = ctypes.CFUNCTYPE(
    ctypes.c_int32,
    ctypes.c_char_p,
    ctypes.c_size_t,
    ctypes.POINTER(ctypes.c_uint8),
    ctypes.c_size_t,
    ctypes.POINTER(_OwnedBytes),
    ctypes.c_void_p,
)

_LIB_LOCK = threading.Lock()
_CACHED_LIB: ctypes.CDLL | None = None
_SESSIONS_LOCK = threading.Lock()
_SHARED_SESSIONS: dict[int, ZenohSession] = {}


def _candidate_library_paths() -> list[Path]:
    names = (
        ["lingtu_zenoh_bus.dll"]
        if sys.platform == "win32"
        else ["liblingtu_zenoh_bus.dylib"]
        if sys.platform == "darwin"
        else ["liblingtu_zenoh_bus.so"]
    )
    candidates: list[Path] = []
    for env_key in ("LINGTU_ZENOH_BUS_LIB", "DOSO_ZENOH_BUS_LIB"):
        if explicit := os.environ.get(env_key):
            candidates.append(Path(explicit).expanduser())
    search_dirs = [
        _REPO_ROOT / "build" / "kernels",
        _REPO_ROOT / "build" / "cargo-target" / "release",
        _REPO_ROOT / "build" / "cargo-target" / "debug",
        Path("/opt/doso/lib"),
        Path("/opt/lingtu/current/lib"),
    ]
    if target_dir := os.environ.get("CARGO_TARGET_DIR"):
        base = Path(target_dir).expanduser()
        search_dirs.insert(0, base / "debug")
        search_dirs.insert(0, base / "release")
    for directory in search_dirs:
        for name in names:
            candidates.append(directory / name)
    return candidates


def load_zenoh_bus_lib() -> ctypes.CDLL:
    """Load and bind the native ``lingtu_zenoh_bus`` shared library."""
    global _CACHED_LIB
    with _LIB_LOCK:
        if _CACHED_LIB is not None:
            return _CACHED_LIB
        last_error: Exception | None = None
        for path in _candidate_library_paths():
            if not path.is_file():
                continue
            try:
                lib = ctypes.CDLL(str(path))
                _bind_signatures(lib)
                _CACHED_LIB = lib
                return lib
            except OSError as exc:
                last_error = exc
        detail = f" ({last_error})" if last_error is not None else ""
        raise ZenohBusUnavailableError(
            f"lingtu_zenoh_bus shared library not found; build with cargo build -p lingtu_zenoh_bus{detail}"
        )


def _bind_signatures(lib: ctypes.CDLL) -> None:
    lib.lt_zbus_last_error.argtypes = []
    lib.lt_zbus_last_error.restype = ctypes.c_char_p

    lib.lt_zbus_bytes_alloc.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_size_t]
    lib.lt_zbus_bytes_alloc.restype = _OwnedBytes
    lib.lt_zbus_bytes_free.argtypes = [_OwnedBytes]
    lib.lt_zbus_bytes_free.restype = None

    lib.lt_zbus_session_open.argtypes = [ctypes.c_int32, ctypes.c_char_p]
    lib.lt_zbus_session_open.restype = ctypes.c_void_p
    lib.lt_zbus_session_close.argtypes = [ctypes.c_void_p]
    lib.lt_zbus_session_close.restype = None
    lib.lt_zbus_session_domain_id.argtypes = [ctypes.c_void_p]
    lib.lt_zbus_session_domain_id.restype = ctypes.c_int32
    lib.lt_zbus_session_shm_enabled.argtypes = [ctypes.c_void_p]
    lib.lt_zbus_session_shm_enabled.restype = ctypes.c_uint8

    lib.lt_zbus_publisher_create.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_uint32]
    lib.lt_zbus_publisher_create.restype = ctypes.c_void_p
    lib.lt_zbus_publisher_publish.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.c_size_t,
    ]
    lib.lt_zbus_publisher_publish.restype = ctypes.c_int32
    lib.lt_zbus_publisher_publish_ts.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.c_size_t,
        ctypes.c_uint64,
    ]
    lib.lt_zbus_publisher_publish_ts.restype = ctypes.c_int32
    lib.lt_zbus_publisher_matched_subscribers.argtypes = [ctypes.c_void_p]
    lib.lt_zbus_publisher_matched_subscribers.restype = ctypes.c_uint32
    lib.lt_zbus_publisher_destroy.argtypes = [ctypes.c_void_p]
    lib.lt_zbus_publisher_destroy.restype = None

    lib.lt_zbus_subscriber_create.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_uint32]
    lib.lt_zbus_subscriber_create.restype = ctypes.c_void_p
    lib.lt_zbus_subscriber_take_meta.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(_OwnedBytes),
        ctypes.POINTER(ctypes.c_uint64),
        ctypes.POINTER(ctypes.c_uint64),
    ]
    lib.lt_zbus_subscriber_take_meta.restype = ctypes.c_int32
    lib.lt_zbus_subscriber_wait_take_meta.argtypes = [
        ctypes.c_void_p,
        ctypes.c_uint64,
        ctypes.POINTER(_OwnedBytes),
        ctypes.POINTER(ctypes.c_uint64),
        ctypes.POINTER(ctypes.c_uint64),
    ]
    lib.lt_zbus_subscriber_wait_take_meta.restype = ctypes.c_int32
    lib.lt_zbus_subscriber_pending.argtypes = [ctypes.c_void_p]
    lib.lt_zbus_subscriber_pending.restype = ctypes.c_size_t
    lib.lt_zbus_subscriber_matched_publishers.argtypes = [ctypes.c_void_p]
    lib.lt_zbus_subscriber_matched_publishers.restype = ctypes.c_uint32
    lib.lt_zbus_subscriber_destroy.argtypes = [ctypes.c_void_p]
    lib.lt_zbus_subscriber_destroy.restype = None

    lib.lt_zbus_queryable_create.argtypes = [
        ctypes.c_void_p,
        ctypes.c_char_p,
        _QUERY_HANDLER_CB,
        ctypes.c_void_p,
    ]
    lib.lt_zbus_queryable_create.restype = ctypes.c_void_p
    lib.lt_zbus_queryable_destroy.argtypes = [ctypes.c_void_p]
    lib.lt_zbus_queryable_destroy.restype = None

    lib.lt_zbus_get.argtypes = [
        ctypes.c_void_p,
        ctypes.c_char_p,
        ctypes.POINTER(ctypes.c_uint8),
        ctypes.c_size_t,
        ctypes.c_uint64,
        ctypes.POINTER(_OwnedBytes),
    ]
    lib.lt_zbus_get.restype = ctypes.c_int32

    if hasattr(lib, "lt_zbus_liveliness_declare"):
        lib.lt_zbus_liveliness_declare.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
        lib.lt_zbus_liveliness_declare.restype = ctypes.c_void_p
        lib.lt_zbus_liveliness_destroy.argtypes = [ctypes.c_void_p]
        lib.lt_zbus_liveliness_destroy.restype = None
        lib.lt_zbus_liveliness_get.argtypes = [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_uint64,
            ctypes.POINTER(_OwnedBytes),
        ]
        lib.lt_zbus_liveliness_get.restype = ctypes.c_int32


def _last_error(lib: ctypes.CDLL) -> str:
    raw = lib.lt_zbus_last_error()
    return raw.decode("utf-8", errors="replace") if raw else "unknown zenoh_bus error"


def _bytes_buf(data: bytes) -> tuple[Any, Any, int]:
    """Return ``(keepalive_buf, uint8_ptr, length)``; caller must hold ``keepalive_buf`` across FFI."""
    if not data:
        return None, None, 0
    buf = (ctypes.c_uint8 * len(data)).from_buffer_copy(data)
    return buf, ctypes.cast(buf, ctypes.POINTER(ctypes.c_uint8)), len(data)


def _consume_owned_bytes(lib: ctypes.CDLL, buf: _OwnedBytes) -> bytes:
    try:
        if not buf.data or buf.len == 0:
            return b""
        return ctypes.string_at(buf.data, buf.len)
    finally:
        lib.lt_zbus_bytes_free(buf)


class ZenohPublisher:
    """Active Zenoh Publisher backed by ``lingtu_zenoh_bus`` (auto SHM >= 4KB)."""

    def __init__(self, lib: ctypes.CDLL, raw: int, session: ZenohSession) -> None:
        self._lib = lib
        self._raw = raw
        self._session = session

    def publish_bytes(self, data: bytes, *, source_ts_ns: int = 0) -> None:
        if not self._raw:
            raise ZenohBusError("zenoh publisher is closed")
        _keep, ptr, length = _bytes_buf(data)
        if source_ts_ns > 0:
            rc = self._lib.lt_zbus_publisher_publish_ts(
                ctypes.c_void_p(self._raw), ptr, length, int(source_ts_ns)
            )
        else:
            rc = self._lib.lt_zbus_publisher_publish(ctypes.c_void_p(self._raw), ptr, length)
        if rc != LT_ZBUS_OK:
            raise ZenohBusError(f"zenoh publish failed: {_last_error(self._lib)}")

    def publish_json(self, payload: Any, *, source_ts_ns: int = 0) -> None:
        encoded = json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
        self.publish_bytes(encoded, source_ts_ns=source_ts_ns)

    @property
    def matched_subscribers(self) -> int:
        if not self._raw:
            return 0
        return int(self._lib.lt_zbus_publisher_matched_subscribers(ctypes.c_void_p(self._raw)))

    def close(self) -> None:
        raw = self._raw
        self._raw = 0
        if raw:
            self._lib.lt_zbus_publisher_destroy(ctypes.c_void_p(raw))
        self._session = None  # type: ignore[assignment]

    def __enter__(self) -> ZenohPublisher:
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.close()

    def __del__(self) -> None:
        self.close()


class ZenohSubscriber:
    """Ring-buffered Zenoh Subscriber with TRANSIENT_LOCAL late-joiner support."""

    def __init__(self, lib: ctypes.CDLL, raw: int, session: ZenohSession) -> None:
        self._lib = lib
        self._raw = raw
        self._session = session

    def take(self) -> ZenohSample | None:
        if not self._raw:
            return None
        buf = _OwnedBytes()
        recv_ns = ctypes.c_uint64(0)
        source_ns = ctypes.c_uint64(0)
        rc = self._lib.lt_zbus_subscriber_take_meta(
            ctypes.c_void_p(self._raw),
            ctypes.byref(buf),
            ctypes.byref(recv_ns),
            ctypes.byref(source_ns),
        )
        if rc == LT_ZBUS_ERR_NO_DATA:
            return None
        if rc != LT_ZBUS_OK:
            self._lib.lt_zbus_bytes_free(buf)
            raise ZenohBusError(f"zenoh take failed: {_last_error(self._lib)}")
        return ZenohSample(
            payload=_consume_owned_bytes(self._lib, buf),
            recv_ns=int(recv_ns.value),
            source_ns=int(source_ns.value),
        )

    def take_json(self) -> Any | None:
        sample = self.take()
        if sample is None:
            return None
        return json.loads(sample.payload.decode("utf-8"))

    def wait_take(self, timeout_ms: int = 1000) -> ZenohSample | None:
        if not self._raw:
            return None
        buf = _OwnedBytes()
        recv_ns = ctypes.c_uint64(0)
        source_ns = ctypes.c_uint64(0)
        rc = self._lib.lt_zbus_subscriber_wait_take_meta(
            ctypes.c_void_p(self._raw),
            max(1, int(timeout_ms)),
            ctypes.byref(buf),
            ctypes.byref(recv_ns),
            ctypes.byref(source_ns),
        )
        if rc in (LT_ZBUS_ERR_TIMEOUT, LT_ZBUS_ERR_NO_DATA):
            return None
        if rc != LT_ZBUS_OK:
            self._lib.lt_zbus_bytes_free(buf)
            raise ZenohBusError(f"zenoh wait_take failed: {_last_error(self._lib)}")
        return ZenohSample(
            payload=_consume_owned_bytes(self._lib, buf),
            recv_ns=int(recv_ns.value),
            source_ns=int(source_ns.value),
        )

    def wait_take_json(self, timeout_ms: int = 1000) -> Any | None:
        sample = self.wait_take(timeout_ms=timeout_ms)
        if sample is None:
            return None
        return json.loads(sample.payload.decode("utf-8"))

    @property
    def pending(self) -> int:
        if not self._raw:
            return 0
        return int(self._lib.lt_zbus_subscriber_pending(ctypes.c_void_p(self._raw)))

    @property
    def matched_publishers(self) -> int:
        if not self._raw:
            return 0
        return int(self._lib.lt_zbus_subscriber_matched_publishers(ctypes.c_void_p(self._raw)))

    def close(self) -> None:
        raw = self._raw
        self._raw = 0
        if raw:
            self._lib.lt_zbus_subscriber_destroy(ctypes.c_void_p(raw))
        self._session = None  # type: ignore[assignment]

    def __enter__(self) -> ZenohSubscriber:
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.close()

    def __del__(self) -> None:
        self.close()


class ZenohLivelinessToken:
    """Active Zenoh service presence token (auto-revoked on close or process exit)."""

    def __init__(self, lib: ctypes.CDLL, raw: int, session: ZenohSession) -> None:
        self._lib = lib
        self._raw = raw
        self._session = session

    def close(self) -> None:
        raw = self._raw
        self._raw = 0
        if raw:
            self._lib.lt_zbus_liveliness_destroy(ctypes.c_void_p(raw))
        self._session = None  # type: ignore[assignment]

    def __enter__(self) -> ZenohLivelinessToken:
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.close()

    def __del__(self) -> None:
        self.close()


class ZenohQueryable:
    """Active Zenoh Queryable registered on a ``ZenohSession``."""

    def __init__(self, lib: ctypes.CDLL, raw: int, cb_ref: Any, session: ZenohSession) -> None:
        self._lib = lib
        self._raw = raw
        self._cb_ref = cb_ref
        self._session = session

    def close(self) -> None:
        raw = self._raw
        self._raw = 0
        if raw:
            self._lib.lt_zbus_queryable_destroy(ctypes.c_void_p(raw))
        self._cb_ref = None
        self._session = None  # type: ignore[assignment]

    def __enter__(self) -> ZenohQueryable:
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.close()

    def __del__(self) -> None:
        self.close()


class ZenohSession:
    """Scoped Zenoh 1.x session backed by native Rust ``lingtu_zenoh_bus``."""

    def __init__(self, domain_id: int = 0, config_json: str | None = None) -> None:
        self._raw = 0
        self._lib = load_zenoh_bus_lib()
        cfg = config_json.encode("utf-8") if config_json else None
        raw = self._lib.lt_zbus_session_open(int(domain_id), cfg)
        if not raw:
            raise ZenohBusError(f"zenoh session open failed: {_last_error(self._lib)}")
        self._raw = raw
        self._domain_id = int(self._lib.lt_zbus_session_domain_id(ctypes.c_void_p(raw)))

    @property
    def domain_id(self) -> int:
        return self._domain_id

    @property
    def shm_enabled(self) -> bool:
        return bool(self._raw and self._lib.lt_zbus_session_shm_enabled(ctypes.c_void_p(self._raw)))

    def declare_publisher(
        self,
        key_expr: str,
        qos_profile: int = QosProfile.DEFAULT,
    ) -> ZenohPublisher:
        if not self._raw:
            raise ZenohBusError("zenoh session is closed")
        raw_pub = self._lib.lt_zbus_publisher_create(
            ctypes.c_void_p(self._raw),
            key_expr.encode("utf-8"),
            int(qos_profile),
        )
        if not raw_pub:
            raise ZenohBusError(f"zenoh publisher({key_expr}) failed: {_last_error(self._lib)}")
        return ZenohPublisher(self._lib, raw_pub, self)

    def declare_subscriber(
        self,
        key_expr: str,
        qos_profile: int = QosProfile.DEFAULT,
    ) -> ZenohSubscriber:
        if not self._raw:
            raise ZenohBusError("zenoh session is closed")
        raw_sub = self._lib.lt_zbus_subscriber_create(
            ctypes.c_void_p(self._raw),
            key_expr.encode("utf-8"),
            int(qos_profile),
        )
        if not raw_sub:
            raise ZenohBusError(f"zenoh subscriber({key_expr}) failed: {_last_error(self._lib)}")
        return ZenohSubscriber(self._lib, raw_sub, self)

    def declare_liveliness(self, key_expr: str) -> ZenohLivelinessToken:
        if not self._raw:
            raise ZenohBusError("zenoh session is closed")
        if not hasattr(self._lib, "lt_zbus_liveliness_declare"):
            raise ZenohBusError("lingtu_zenoh_bus build does not export liveliness symbols; rebuild cdylib")
        raw_tok = self._lib.lt_zbus_liveliness_declare(
            ctypes.c_void_p(self._raw),
            key_expr.encode("utf-8"),
        )
        if not raw_tok:
            raise ZenohBusError(f"zenoh liveliness({key_expr}) failed: {_last_error(self._lib)}")
        return ZenohLivelinessToken(self._lib, raw_tok, self)

    def liveliness_keys(self, key_expr: str, *, timeout_ms: int = 500) -> list[str]:
        if not self._raw:
            raise ZenohBusError("zenoh session is closed")
        if not hasattr(self._lib, "lt_zbus_liveliness_get"):
            return []
        buf = _OwnedBytes()
        rc = self._lib.lt_zbus_liveliness_get(
            ctypes.c_void_p(self._raw),
            key_expr.encode("utf-8"),
            max(1, int(timeout_ms)),
            ctypes.byref(buf),
        )
        if rc != LT_ZBUS_OK:
            self._lib.lt_zbus_bytes_free(buf)
            raise ZenohBusError(f"zenoh liveliness_get({key_expr}) failed: {_last_error(self._lib)}")
        raw = _consume_owned_bytes(self._lib, buf)
        if not raw:
            return []
        decoded = json.loads(raw.decode("utf-8"))
        return [str(k) for k in decoded] if isinstance(decoded, list) else []

    def get_bytes(self, key_expr: str, payload: bytes = b"", *, timeout_ms: int = 5000) -> bytes | None:
        if not self._raw:
            raise ZenohBusError("zenoh session is closed")
        _keep, ptr, length = _bytes_buf(payload)
        reply = _OwnedBytes()
        rc = self._lib.lt_zbus_get(
            ctypes.c_void_p(self._raw),
            key_expr.encode("utf-8"),
            ptr,
            length,
            max(1, int(timeout_ms)),
            ctypes.byref(reply),
        )
        if rc in (LT_ZBUS_ERR_TIMEOUT, LT_ZBUS_ERR_NO_DATA):
            return None
        if rc != LT_ZBUS_OK:
            raise ZenohBusError(f"zenoh get({key_expr}) failed: {_last_error(self._lib)}")
        return _consume_owned_bytes(self._lib, reply)

    def get_json(
        self,
        key_expr: str,
        request: dict[str, Any] | None = None,
        *,
        timeout_ms: int = 5000,
    ) -> dict[str, Any] | None:
        raw_req = (
            json.dumps(request, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
            if request is not None
            else b""
        )
        reply = self.get_bytes(key_expr, raw_req, timeout_ms=timeout_ms)
        if reply is None:
            return None
        decoded = json.loads(reply.decode("utf-8"))
        if not isinstance(decoded, dict):
            raise ZenohBusError(f"zenoh get_json({key_expr}) returned non-object JSON")
        return decoded

    def declare_queryable(
        self,
        key_expr: str,
        handler: Callable[[str, bytes], bytes],
    ) -> ZenohQueryable:
        if not self._raw:
            raise ZenohBusError("zenoh session is closed")
        lib = self._lib

        @_QUERY_HANDLER_CB
        def _trampoline(key_ptr, key_len, payload_ptr, payload_len, reply_out, _user_data) -> int:
            try:
                key_str = ctypes.string_at(key_ptr, key_len).decode("utf-8", errors="replace") if key_ptr else ""
                req_bytes = ctypes.string_at(payload_ptr, payload_len) if (payload_ptr and payload_len) else b""
                resp = handler(key_str, req_bytes)
                _keep, ptr, n = _bytes_buf(resp)
                reply_out[0] = lib.lt_zbus_bytes_alloc(ptr, n)
                return LT_ZBUS_OK
            except Exception:
                return LT_ZBUS_ERR_TRANSPORT

        raw_q = lib.lt_zbus_queryable_create(
            ctypes.c_void_p(self._raw),
            key_expr.encode("utf-8"),
            _trampoline,
            None,
        )
        if not raw_q:
            raise ZenohBusError(f"zenoh queryable({key_expr}) failed: {_last_error(lib)}")
        return ZenohQueryable(lib, raw_q, _trampoline, self)

    def declare_queryable_json(
        self,
        key_expr: str,
        handler: Callable[[str, dict[str, Any]], dict[str, Any]],
    ) -> ZenohQueryable:
        def _wrapped(key: str, raw: bytes) -> bytes:
            req = json.loads(raw.decode("utf-8")) if raw else {}
            if not isinstance(req, dict):
                req = {}
            resp = handler(key, req)
            return json.dumps(resp, separators=(",", ":"), ensure_ascii=False).encode("utf-8")

        return self.declare_queryable(key_expr, _wrapped)

    def close(self) -> None:
        raw = self._raw
        self._raw = 0
        if raw:
            self._lib.lt_zbus_session_close(ctypes.c_void_p(raw))

    def __enter__(self) -> ZenohSession:
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.close()

    def __del__(self) -> None:
        self.close()


def shared_session(domain_id: int = 0) -> ZenohSession:
    """Return a cached process-wide ZenohSession for ``domain_id``."""
    with _SESSIONS_LOCK:
        session = _SHARED_SESSIONS.get(domain_id)
        if session is None or not session._raw:
            session = ZenohSession(domain_id=domain_id)
            _SHARED_SESSIONS[domain_id] = session
        return session


def _close_shared_sessions() -> None:
    with _SESSIONS_LOCK:
        for session in _SHARED_SESSIONS.values():
            session.close()
        _SHARED_SESSIONS.clear()


atexit.register(_close_shared_sessions)
