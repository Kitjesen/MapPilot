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
    is_shm: bool = False


@dataclass(frozen=True)
class ZenohPubStats:
    """Publish and explicit SHM counters for a ``ZenohPublisher``."""

    published: int
    shm_published: int
    heap_fallback: int
    shm_alloc_failed: int


@dataclass(frozen=True)
class ZenohSubStats:
    """Receive, drop, SHM/network delivery, and latency counters for a ``ZenohSubscriber``."""

    received: int
    dropped: int
    shm_received: int
    net_received: int
    last_latency_ns: int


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


class _LtZbusPubStats(ctypes.Structure):
    _fields_ = [
        ("published", ctypes.c_uint64),
        ("shm_published", ctypes.c_uint64),
        ("heap_fallback", ctypes.c_uint64),
        ("shm_alloc_failed", ctypes.c_uint64),
    ]


class _LtZbusSubStats(ctypes.Structure):
    _fields_ = [
        ("received", ctypes.c_uint64),
        ("dropped", ctypes.c_uint64),
        ("shm_received", ctypes.c_uint64),
        ("net_received", ctypes.c_uint64),
        ("last_latency_ns", ctypes.c_uint64),
    ]


_QUERY_HANDLER_CB = ctypes.CFUNCTYPE(
    ctypes.c_int32,
    ctypes.c_void_p,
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
_SHARED_QUERIERS: dict[tuple[int, str, int], ZenohQuerier] = {}
_MAX_SHARED_QUERIERS = 16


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
        _REPO_ROOT / "lib",
        Path("/opt/lingtu/current/lib"),
        Path("/opt/doso/lib"),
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

    if hasattr(lib, "lt_zbus_subscriber_take_sample"):
        lib.lt_zbus_subscriber_take_sample.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_void_p),
        ]
        lib.lt_zbus_subscriber_take_sample.restype = ctypes.c_int32
        lib.lt_zbus_subscriber_wait_take_sample.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint64,
            ctypes.POINTER(ctypes.c_void_p),
        ]
        lib.lt_zbus_subscriber_wait_take_sample.restype = ctypes.c_int32
        lib.lt_zbus_sample_data.argtypes = [ctypes.c_void_p]
        lib.lt_zbus_sample_data.restype = ctypes.c_void_p
        lib.lt_zbus_sample_len.argtypes = [ctypes.c_void_p]
        lib.lt_zbus_sample_len.restype = ctypes.c_size_t
        lib.lt_zbus_sample_recv_ns.argtypes = [ctypes.c_void_p]
        lib.lt_zbus_sample_recv_ns.restype = ctypes.c_uint64
        lib.lt_zbus_sample_source_ns.argtypes = [ctypes.c_void_p]
        lib.lt_zbus_sample_source_ns.restype = ctypes.c_uint64
        lib.lt_zbus_sample_is_shm.argtypes = [ctypes.c_void_p]
        lib.lt_zbus_sample_is_shm.restype = ctypes.c_uint8
        lib.lt_zbus_sample_free.argtypes = [ctypes.c_void_p]
        lib.lt_zbus_sample_free.restype = None

    if hasattr(lib, "lt_zbus_publisher_alloc_shm"):
        lib.lt_zbus_publisher_alloc_shm.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
        lib.lt_zbus_publisher_alloc_shm.restype = ctypes.c_void_p
        lib.lt_zbus_shm_buf_data.argtypes = [ctypes.c_void_p]
        lib.lt_zbus_shm_buf_data.restype = ctypes.c_void_p
        lib.lt_zbus_shm_buf_len.argtypes = [ctypes.c_void_p]
        lib.lt_zbus_shm_buf_len.restype = ctypes.c_size_t
        lib.lt_zbus_publisher_publish_shm.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_uint64,
        ]
        lib.lt_zbus_publisher_publish_shm.restype = ctypes.c_int32
        lib.lt_zbus_shm_buf_free.argtypes = [ctypes.c_void_p]
        lib.lt_zbus_shm_buf_free.restype = None

    if hasattr(lib, "lt_zbus_publisher_stats"):
        lib.lt_zbus_publisher_stats.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(_LtZbusPubStats),
        ]
        lib.lt_zbus_publisher_stats.restype = ctypes.c_int32
        lib.lt_zbus_subscriber_stats.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(_LtZbusSubStats),
        ]
        lib.lt_zbus_subscriber_stats.restype = ctypes.c_int32

    if hasattr(lib, "lt_zbus_querier_create"):
        lib.lt_zbus_querier_create.argtypes = [
            ctypes.c_void_p,
            ctypes.c_char_p,
            ctypes.c_uint64,
        ]
        lib.lt_zbus_querier_create.restype = ctypes.c_void_p
        lib.lt_zbus_querier_get.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_uint8),
            ctypes.c_size_t,
            ctypes.POINTER(_OwnedBytes),
        ]
        lib.lt_zbus_querier_get.restype = ctypes.c_int32
        lib.lt_zbus_querier_matching.argtypes = [ctypes.c_void_p]
        lib.lt_zbus_querier_matching.restype = ctypes.c_uint8
        lib.lt_zbus_querier_destroy.argtypes = [ctypes.c_void_p]
        lib.lt_zbus_querier_destroy.restype = None


def _last_error(lib: ctypes.CDLL) -> str:
    raw = lib.lt_zbus_last_error()
    return raw.decode("utf-8", errors="replace") if raw else "unknown zenoh_bus error"


def _bytes_buf(data: bytes | bytearray | memoryview) -> tuple[Any, Any, int]:
    """Return ``(keepalive_buf, uint8_ptr, length)``; caller must hold ``keepalive_buf`` across FFI."""
    if not data:
        return None, None, 0
    if isinstance(data, bytearray):
        buf = (ctypes.c_uint8 * len(data)).from_buffer(data)
        return buf, ctypes.cast(buf, ctypes.POINTER(ctypes.c_uint8)), len(data)
    if isinstance(data, memoryview) and not data.readonly and data.c_contiguous:
        raw_mv = data.cast("B")
        buf = (ctypes.c_uint8 * len(raw_mv)).from_buffer(raw_mv)
        return buf, ctypes.cast(buf, ctypes.POINTER(ctypes.c_uint8)), len(raw_mv)
    buf = (ctypes.c_uint8 * len(data)).from_buffer_copy(data)
    return buf, ctypes.cast(buf, ctypes.POINTER(ctypes.c_uint8)), len(data)


def _consume_owned_bytes(lib: ctypes.CDLL, buf: _OwnedBytes) -> bytes:
    try:
        if not buf.data or buf.len == 0:
            return b""
        return ctypes.string_at(buf.data, buf.len)
    finally:
        lib.lt_zbus_bytes_free(buf)


class ZenohSampleView:
    """Context-managed zero-copy view pinning a native Zenoh SHM / ZBytes sample."""

    def __init__(self, lib: ctypes.CDLL, raw: int, subscriber: ZenohSubscriber) -> None:
        self._lib = lib
        self._raw = raw
        self._subscriber: ZenohSubscriber | None = subscriber
        self._nbytes = int(lib.lt_zbus_sample_len(ctypes.c_void_p(raw)))
        self._recv_ns = int(lib.lt_zbus_sample_recv_ns(ctypes.c_void_p(raw)))
        self._source_ns = int(lib.lt_zbus_sample_source_ns(ctypes.c_void_p(raw)))
        self._is_shm = bool(lib.lt_zbus_sample_is_shm(ctypes.c_void_p(raw)))
        ptr = lib.lt_zbus_sample_data(ctypes.c_void_p(raw)) if self._nbytes > 0 else None
        if self._nbytes > 0 and ptr:
            arr = (ctypes.c_uint8 * self._nbytes).from_address(ptr)
            self._view: memoryview | None = memoryview(arr).cast("B").toreadonly()
        else:
            self._view = memoryview(b"")

    @property
    def view(self) -> memoryview:
        if self._view is None or not self._raw:
            raise ValueError("ZenohSampleView has been closed")
        return self._view

    @property
    def nbytes(self) -> int:
        return self._nbytes

    @property
    def recv_ns(self) -> int:
        return self._recv_ns

    @property
    def source_ns(self) -> int:
        return self._source_ns

    @property
    def is_shm(self) -> bool:
        return self._is_shm

    def close(self) -> None:
        if self._view is not None:
            try:
                self._view.release()
            except BufferError:
                pass
            self._view = None
        raw = self._raw
        self._raw = 0
        if raw:
            self._lib.lt_zbus_sample_free(ctypes.c_void_p(raw))
        self._subscriber = None

    def __enter__(self) -> ZenohSampleView:
        return self

    def __exit__(self, *_exc: Any) -> None:
        self.close()

    def __del__(self) -> None:
        self.close()


class ZenohPublisher:
    """Active Zenoh Publisher backed by ``lingtu_zenoh_bus`` (auto SHM >= 4KB)."""

    def __init__(self, lib: ctypes.CDLL, raw: int, session: ZenohSession) -> None:
        self._lib = lib
        self._raw = raw
        self._session = session

    def publish_bytes(
        self, data: bytes | bytearray | memoryview, *, source_ts_ns: int = 0
    ) -> None:
        if not self._raw:
            raise ZenohBusError("zenoh publisher is closed")
        ts = max(0, int(source_ts_ns))
        raw_mv = memoryview(data).cast("B")
        try:
            length = len(raw_mv)
            if length >= 4096 and hasattr(self._lib, "lt_zbus_publisher_alloc_shm"):
                shm_ptr = self._lib.lt_zbus_publisher_alloc_shm(ctypes.c_void_p(self._raw), length)
                if shm_ptr:
                    data_addr = self._lib.lt_zbus_shm_buf_data(ctypes.c_void_p(shm_ptr))
                    dst_mv: memoryview | None = memoryview(
                        (ctypes.c_uint8 * length).from_address(data_addr)
                    ).cast("B")
                    consumed = False
                    try:
                        dst_mv[:] = raw_mv
                        dst_mv.release()
                        dst_mv = None
                        consumed = True
                        rc = self._lib.lt_zbus_publisher_publish_shm(
                            ctypes.c_void_p(self._raw), ctypes.c_void_p(shm_ptr), ts
                        )
                        if rc != LT_ZBUS_OK:
                            raise ZenohBusError(
                                f"zenoh publish_shm failed: {_last_error(self._lib)}"
                            )
                        return
                    finally:
                        if dst_mv is not None:
                            try:
                                dst_mv.release()
                            except BufferError:
                                pass
                        if not consumed:
                            self._lib.lt_zbus_shm_buf_free(ctypes.c_void_p(shm_ptr))
        finally:
            raw_mv.release()
        _keep, ptr, length = _bytes_buf(data)
        if ts > 0:
            rc = self._lib.lt_zbus_publisher_publish_ts(
                ctypes.c_void_p(self._raw), ptr, length, ts
            )
        else:
            rc = self._lib.lt_zbus_publisher_publish(ctypes.c_void_p(self._raw), ptr, length)
        if rc != LT_ZBUS_OK:
            raise ZenohBusError(f"zenoh publish failed: {_last_error(self._lib)}")

    def publish_in_place(
        self,
        size: int,
        writer: Callable[[memoryview], Any],
        *,
        source_ts_ns: int = 0,
    ) -> bool:
        """Allocate SHM (when >= 4 KiB) or heap buffer, pass writable memoryview to ``writer``, and publish."""
        if not self._raw:
            raise ZenohBusError("zenoh publisher is closed")
        n = int(size)
        if n < 0:
            raise ValueError("size must be non-negative")
        ts = max(0, int(source_ts_ns))
        if n >= 4096 and hasattr(self._lib, "lt_zbus_publisher_alloc_shm"):
            shm_ptr = self._lib.lt_zbus_publisher_alloc_shm(ctypes.c_void_p(self._raw), n)
            if shm_ptr:
                data_addr = self._lib.lt_zbus_shm_buf_data(ctypes.c_void_p(shm_ptr))
                mv: memoryview | None = memoryview(
                    (ctypes.c_uint8 * n).from_address(data_addr)
                ).cast("B")
                consumed = False
                try:
                    writer(mv)
                    mv.release()
                    mv = None
                    consumed = True
                    rc = self._lib.lt_zbus_publisher_publish_shm(
                        ctypes.c_void_p(self._raw), ctypes.c_void_p(shm_ptr), ts
                    )
                    if rc != LT_ZBUS_OK:
                        raise ZenohBusError(f"zenoh publish_shm failed: {_last_error(self._lib)}")
                    return True
                finally:
                    if mv is not None:
                        try:
                            mv.release()
                        except BufferError:
                            pass
                    if not consumed:
                        self._lib.lt_zbus_shm_buf_free(ctypes.c_void_p(shm_ptr))
        buf = bytearray(n)
        mv = memoryview(buf)
        try:
            writer(mv)
        finally:
            mv.release()
        self.publish_bytes(buf, source_ts_ns=ts)
        return False

    def publish_json(self, payload: Any, *, source_ts_ns: int = 0) -> None:
        encoded = json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
        self.publish_bytes(encoded, source_ts_ns=source_ts_ns)

    @property
    def matched_subscribers(self) -> int:
        if not self._raw:
            return 0
        return int(self._lib.lt_zbus_publisher_matched_subscribers(ctypes.c_void_p(self._raw)))

    def stats(self) -> ZenohPubStats:
        if not self._raw or not hasattr(self._lib, "lt_zbus_publisher_stats"):
            return ZenohPubStats(0, 0, 0, 0)
        raw_stats = _LtZbusPubStats()
        rc = self._lib.lt_zbus_publisher_stats(ctypes.c_void_p(self._raw), ctypes.byref(raw_stats))
        if rc != LT_ZBUS_OK:
            return ZenohPubStats(0, 0, 0, 0)
        return ZenohPubStats(
            published=int(raw_stats.published),
            shm_published=int(raw_stats.shm_published),
            heap_fallback=int(raw_stats.heap_fallback),
            shm_alloc_failed=int(raw_stats.shm_alloc_failed),
        )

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

    def take_view(self) -> ZenohSampleView | None:
        """Pop oldest sample without copying bytes into Python; close via ``with``."""
        if not self._raw or not hasattr(self._lib, "lt_zbus_subscriber_take_sample"):
            return None
        sample_ptr = ctypes.c_void_p(0)
        rc = self._lib.lt_zbus_subscriber_take_sample(
            ctypes.c_void_p(self._raw), ctypes.byref(sample_ptr)
        )
        if rc == LT_ZBUS_ERR_NO_DATA:
            return None
        if rc != LT_ZBUS_OK or not sample_ptr.value:
            if sample_ptr.value:
                self._lib.lt_zbus_sample_free(sample_ptr)
            raise ZenohBusError(f"zenoh take_view failed: {_last_error(self._lib)}")
        return ZenohSampleView(self._lib, int(sample_ptr.value), self)

    def wait_take_view(self, timeout_ms: int = 1000) -> ZenohSampleView | None:
        """Wait for one sample and return a zero-copy ``ZenohSampleView``."""
        if not self._raw or not hasattr(self._lib, "lt_zbus_subscriber_wait_take_sample"):
            return None
        sample_ptr = ctypes.c_void_p(0)
        rc = self._lib.lt_zbus_subscriber_wait_take_sample(
            ctypes.c_void_p(self._raw),
            max(1, int(timeout_ms)),
            ctypes.byref(sample_ptr),
        )
        if rc in (LT_ZBUS_ERR_TIMEOUT, LT_ZBUS_ERR_NO_DATA):
            return None
        if rc != LT_ZBUS_OK or not sample_ptr.value:
            if sample_ptr.value:
                self._lib.lt_zbus_sample_free(sample_ptr)
            raise ZenohBusError(f"zenoh wait_take_view failed: {_last_error(self._lib)}")
        return ZenohSampleView(self._lib, int(sample_ptr.value), self)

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

    def stats(self) -> ZenohSubStats:
        if not self._raw or not hasattr(self._lib, "lt_zbus_subscriber_stats"):
            return ZenohSubStats(0, 0, 0, 0, 0)
        raw_stats = _LtZbusSubStats()
        rc = self._lib.lt_zbus_subscriber_stats(
            ctypes.c_void_p(self._raw), ctypes.byref(raw_stats)
        )
        if rc != LT_ZBUS_OK:
            return ZenohSubStats(0, 0, 0, 0, 0)
        return ZenohSubStats(
            received=int(raw_stats.received),
            dropped=int(raw_stats.dropped),
            shm_received=int(raw_stats.shm_received),
            net_received=int(raw_stats.net_received),
            last_latency_ns=int(raw_stats.last_latency_ns),
        )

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


class ZenohQuerier:
    """Persistent Zenoh Querier with pre-established routing and matching status."""

    def __init__(self, lib: ctypes.CDLL, raw: int, session: ZenohSession) -> None:
        self._lib = lib
        self._raw = raw
        self._session = session
        self._lock = threading.Lock()
        self._inflight = 0
        self._closing = False

    def _acquire_raw(self) -> int:
        with self._lock:
            if not self._raw or self._closing:
                return 0
            self._inflight += 1
            return self._raw

    def _release_raw(self) -> None:
        raw_to_destroy = 0
        with self._lock:
            self._inflight -= 1
            if self._closing and self._inflight == 0 and self._raw:
                raw_to_destroy = self._raw
                self._raw = 0
                self._session = None  # type: ignore[assignment]
        if raw_to_destroy:
            self._lib.lt_zbus_querier_destroy(ctypes.c_void_p(raw_to_destroy))

    @property
    def has_matching_queryables(self) -> bool:
        raw = self._acquire_raw()
        if not raw:
            return False
        try:
            return bool(self._lib.lt_zbus_querier_matching(ctypes.c_void_p(raw)))
        finally:
            self._release_raw()

    def get_bytes(self, payload: bytes = b"") -> bytes | None:
        raw = self._acquire_raw()
        if not raw:
            raise ZenohBusError("zenoh querier is closed")
        try:
            _keep, ptr, length = _bytes_buf(payload)
            reply = _OwnedBytes()
            rc = self._lib.lt_zbus_querier_get(
                ctypes.c_void_p(raw),
                ptr,
                length,
                ctypes.byref(reply),
            )
            if rc in (LT_ZBUS_ERR_TIMEOUT, LT_ZBUS_ERR_NO_DATA):
                return None
            if rc != LT_ZBUS_OK:
                raise ZenohBusError(f"zenoh querier get failed: {_last_error(self._lib)}")
            return _consume_owned_bytes(self._lib, reply)
        finally:
            self._release_raw()

    def get_json(self, request: dict[str, Any] | None = None) -> dict[str, Any] | None:
        raw_req = (
            json.dumps(request, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
            if request is not None
            else b""
        )
        reply = self.get_bytes(raw_req)
        if reply is None:
            return None
        decoded = json.loads(reply.decode("utf-8"))
        if not isinstance(decoded, dict):
            raise ZenohBusError("zenoh querier get_json returned non-object JSON")
        return decoded

    def close(self) -> None:
        raw_to_destroy = 0
        with self._lock:
            self._closing = True
            if self._inflight == 0 and self._raw:
                raw_to_destroy = self._raw
                self._raw = 0
                self._session = None  # type: ignore[assignment]
        if raw_to_destroy:
            self._lib.lt_zbus_querier_destroy(ctypes.c_void_p(raw_to_destroy))

    def __enter__(self) -> ZenohQuerier:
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

    def declare_querier(self, key_expr: str, *, timeout_ms: int = 5000) -> ZenohQuerier:
        if not self._raw:
            raise ZenohBusError("zenoh session is closed")
        if not hasattr(self._lib, "lt_zbus_querier_create"):
            raise ZenohBusError("lingtu_zenoh_bus build does not export querier symbols; rebuild cdylib")
        raw_q = self._lib.lt_zbus_querier_create(
            ctypes.c_void_p(self._raw),
            key_expr.encode("utf-8"),
            max(1, int(timeout_ms)),
        )
        if not raw_q:
            raise ZenohBusError(f"zenoh querier({key_expr}) failed: {_last_error(self._lib)}")
        return ZenohQuerier(self._lib, raw_q, self)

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


def _get_shared_session_locked(domain_id: int) -> ZenohSession:
    session = _SHARED_SESSIONS.get(domain_id)
    if session is None or not session._raw:
        session = ZenohSession(domain_id=domain_id)
        _SHARED_SESSIONS[domain_id] = session
    return session


def shared_session(domain_id: int = 0) -> ZenohSession:
    """Return a cached process-wide ZenohSession for ``domain_id``."""
    with _SESSIONS_LOCK:
        return _get_shared_session_locked(domain_id)


def _bucket_querier_timeout(timeout_ms: int) -> int:
    """Quantize long dynamic deadlines (e.g. gRPC remaining ms) to prevent LRU churn."""
    ttl = max(1, int(timeout_ms))
    if ttl < 500:
        return ttl
    if ttl <= 10_000:
        return ((ttl + 499) // 500) * 500
    return ((ttl + 4999) // 5000) * 5000


def shared_querier(domain_id: int, key_expr: str, *, timeout_ms: int = 5000) -> ZenohQuerier:
    """Return a cached process-wide ZenohQuerier scoped to ``(domain_id, key_expr, bucketed_timeout)``."""
    ttl = _bucket_querier_timeout(timeout_ms)
    cache_key = (int(domain_id), str(key_expr), ttl)
    with _SESSIONS_LOCK:
        session = _get_shared_session_locked(cache_key[0])
        querier = _SHARED_QUERIERS.get(cache_key)
        if querier is not None and querier._raw and not querier._closing and querier._session is session:
            # Refresh LRU order so hot queriers stay resident.
            _SHARED_QUERIERS[cache_key] = _SHARED_QUERIERS.pop(cache_key)
            return querier
        if len(_SHARED_QUERIERS) >= _MAX_SHARED_QUERIERS:
            oldest_key = next(iter(_SHARED_QUERIERS))
            # Drop only the cache entry; active callers keep a Python reference and
            # __del__ closes the native querier once no blocking FFI call remains.
            _SHARED_QUERIERS.pop(oldest_key)
        querier = session.declare_querier(cache_key[1], timeout_ms=ttl)
        _SHARED_QUERIERS[cache_key] = querier
        return querier


def _close_shared_sessions() -> None:
    with _SESSIONS_LOCK:
        for querier in _SHARED_QUERIERS.values():
            querier.close()
        _SHARED_QUERIERS.clear()
        for session in _SHARED_SESSIONS.values():
            session.close()
        _SHARED_SESSIONS.clear()


atexit.register(_close_shared_sessions)
