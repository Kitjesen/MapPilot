"""Shared ctypes adapter for the native inspection route store.

This module performs ABI marshalling only; validation, persistence, and
execution stay in Rust (`lingtu_inspection_core_rs`).
"""

from __future__ import annotations

import ctypes
import json
import os
import platform
from pathlib import Path
from typing import Any

NATIVE_INSPECTION_STORE_ABI_VERSION = 2

_VP = ctypes.c_void_p
_CP = ctypes.c_char_p
_I32 = ctypes.c_int32
_U32 = ctypes.c_uint32
_I64 = ctypes.c_int64
_U64 = ctypes.c_uint64
_F64 = ctypes.c_double


class InspectionNativeError(RuntimeError):
    """Raised when the native inspection ABI rejects an operation."""


class _Point(ctypes.Structure):
    _fields_ = [
        ("id", _CP),
        ("x_m", _F64),
        ("y_m", _F64),
        ("z_m", _F64),
        ("yaw_rad", _F64),
        ("has_yaw", _I32),
        ("position_tolerance_m", _F64),
        ("yaw_tolerance_rad", _F64),
        ("dwell_s", _F64),
        ("action", _CP),
        ("enabled", _I32),
    ]


class _Route(ctypes.Structure):
    _fields_ = [
        ("id", _CP),
        ("name", _CP),
        ("map_id", _CP),
        ("map_content_epoch", _I64),
        ("revision", _U64),
        ("loop_count", _U32),
        ("failure_policy", _I32),
        ("max_retries", _U32),
        ("points", ctypes.POINTER(_Point)),
        ("point_count", _U64),
        ("loop_interval_s", _F64),
    ]


_STORE_SIGNATURES: dict[str, tuple[list[Any], Any]] = {
    "lingtu_inspection_store_create": ([_CP], _VP),
    "lingtu_inspection_store_destroy": ([_VP], None),
    "lingtu_inspection_store_put": ([_VP, ctypes.POINTER(_Route)], _I32),
    "lingtu_inspection_store_delete": ([_VP, _CP, _CP], _I32),
    "lingtu_inspection_store_get_json": ([_VP, _CP, _CP], _VP),
    "lingtu_inspection_store_list_json": ([_VP, _CP], _VP),
    "lingtu_inspection_store_status_json": ([_VP], _VP),
    "lingtu_inspection_store_last_error": ([_VP], _CP),
    "lingtu_inspection_string_free": ([_VP], None),
}


def _library_names() -> tuple[str, ...]:
    system = platform.system()
    if system == "Windows":
        return ("lingtu_inspection.dll",)
    if system == "Darwin":
        return ("liblingtu_inspection.dylib",)
    return ("liblingtu_inspection.so",)


def _library_candidates() -> list[Path]:
    explicit = os.environ.get("LINGTU_INSPECTION_LIBRARY", "").strip()
    root = Path(__file__).resolve().parents[4]
    candidates = [Path(explicit)] if explicit else []
    for name in _library_names():
        candidates.extend(
            [
                root / "build" / "nav_endpoint" / "inspection" / name,
                root / "build" / "nav_endpoint" / "inspection" / "Release" / name,
                Path("/opt/lingtu/current/lib") / name,
            ]
        )
    return candidates


def _load_library() -> ctypes.CDLL:
    for candidate in _library_candidates():
        if candidate.is_file():
            return ctypes.CDLL(str(candidate))
    raise InspectionNativeError("native inspection library not found; set LINGTU_INSPECTION_LIBRARY")


class NativeInspectionStore:
    """Typed owner of one native route-store handle."""

    def __init__(self, data_dir: str | os.PathLike[str]) -> None:
        self._lib = _load_library()
        self._configure_core_abi()
        self._validate_abi()
        self._configure_abi()
        self._handle = self._lib.lingtu_inspection_store_create(os.fspath(data_dir).encode("utf-8"))
        if not self._handle:
            raise InspectionNativeError("failed to create native inspection store")

    def _configure_core_abi(self) -> None:
        try:
            self._lib.lingtu_inspection_store_abi_version.argtypes = []
            self._lib.lingtu_inspection_store_abi_version.restype = _U32
        except AttributeError as exc:
            raise InspectionNativeError(
                "native inspection store ABI metadata is missing; rebuild liblingtu_inspection.so"
            ) from exc

    def _validate_abi(self) -> None:
        version = int(self._lib.lingtu_inspection_store_abi_version())
        if version != NATIVE_INSPECTION_STORE_ABI_VERSION:
            raise InspectionNativeError(
                "native inspection store ABI version mismatch: "
                f"expected {NATIVE_INSPECTION_STORE_ABI_VERSION}, got {version}"
            )

    def _configure_abi(self) -> None:
        for name, (argtypes, restype) in _STORE_SIGNATURES.items():
            fn = getattr(self._lib, name)
            fn.argtypes = argtypes
            fn.restype = restype

    def close(self) -> None:
        if self._handle:
            self._lib.lingtu_inspection_store_destroy(self._handle)
            self._handle = None

    def __enter__(self) -> NativeInspectionStore:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass

    def _error(self) -> str:
        raw = self._lib.lingtu_inspection_store_last_error(self._handle)
        return bytes(raw or b"native inspection operation failed").decode("utf-8", errors="replace")

    def _json_result(self, pointer: int | None) -> dict[str, Any]:
        if not pointer:
            raise InspectionNativeError(self._error())
        try:
            result = json.loads(ctypes.string_at(pointer).decode("utf-8"))
            if not isinstance(result, dict):
                raise InspectionNativeError("native inspection response is not an object")
            return result
        finally:
            self._lib.lingtu_inspection_string_free(pointer)

    def put(self, route: dict[str, Any]) -> dict[str, Any]:
        raw_points = route.get("points")
        if not isinstance(raw_points, list):
            raise InspectionNativeError("route points must be a list")
        point_array = (_Point * len(raw_points))()
        encoded: list[bytes] = []

        def text(value: Any) -> bytes:
            item = str(value or "").encode("utf-8")
            encoded.append(item)
            return item

        for index, item in enumerate(raw_points):
            if not isinstance(item, dict):
                raise InspectionNativeError("route point must be an object")
            yaw = item.get("yaw")
            point_array[index] = _Point(
                text(item.get("id")),
                float(item.get("x", 0.0)),
                float(item.get("y", 0.0)),
                float(item.get("z", 0.0)),
                float(yaw or 0.0),
                int(yaw is not None),
                float(item.get("position_tolerance_m", 0.35)),
                float(item.get("yaw_tolerance_rad", 0.35)),
                float(item.get("dwell_s", 0.0)),
                text(item.get("action")),
                int(bool(item.get("enabled", True))),
            )
        policy = {"stop": 0, "retry": 1, "skip": 2}.get(str(route.get("failure_policy", "stop")).lower(), 0)
        native = _Route(
            text(route.get("id")),
            text(route.get("name") or route.get("id")),
            text(route.get("map_id")),
            int(route.get("map_content_epoch", 0)),
            int(route.get("revision", 1)),
            int(route.get("loop_count", 1)),
            policy,
            int(route.get("max_retries", 0)),
            point_array,
            len(raw_points),
            float(route.get("loop_interval_s", 0.0)),
        )
        if self._lib.lingtu_inspection_store_put(self._handle, ctypes.byref(native)) != 0:
            raise InspectionNativeError(self._error())
        return self.get(str(route.get("map_id", "")), str(route.get("id", "")))

    def get(self, map_id: str, route_id: str) -> dict[str, Any]:
        return self._json_result(
            self._lib.lingtu_inspection_store_get_json(
                self._handle, map_id.encode("utf-8"), route_id.encode("utf-8"),
            )
        )

    def list(self, map_id: str) -> dict[str, Any]:
        return self._json_result(
            self._lib.lingtu_inspection_store_list_json(self._handle, map_id.encode("utf-8"))
        )

    def status(self) -> dict[str, Any]:
        return self._json_result(self._lib.lingtu_inspection_store_status_json(self._handle))

    def delete(self, map_id: str, route_id: str) -> None:
        if (
            self._lib.lingtu_inspection_store_delete(
                self._handle, map_id.encode("utf-8"), route_id.encode("utf-8"),
            )
            != 0
        ):
            raise InspectionNativeError(self._error())
