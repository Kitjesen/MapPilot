"""Native ctypes bindings for viewer grid downsampling operations."""

from __future__ import annotations

import asyncio
import base64
import ctypes
import math
import os
import sys
import threading
from functools import lru_cache
from typing import Any, Callable

from gateway.services.viewer.cloud_scene_cache import CloudSceneCache
from gateway.services.viewer.cloud_ws import CloudSubscription, CloudWs
from gateway.services.viewer.traffic import DEFAULT_CLOUD_QUEUE_MAXSIZE
from message.topics import TOPICS
from runtime.msgs.map import MapObservationFrame
from runtime.msgs.numpy_compat import np
from runtime.msgs.sensor import PointCloud2
from runtime.tf.frames import normalize_frame_id, runtime_topic_allowed_frame_ids, topic_default_frame_id
from runtime.utils.binary_codec import encode_pointcloud, load_pointcloud_codec_cdll


def _pkg() -> Any:
    return sys.modules[__package__]

class _LtMinZDownsampleStats(ctypes.Structure):
    _fields_ = [
        ("out_rows", ctypes.c_uint32),
        ("out_cols", ctypes.c_uint32),
        ("valid_count", ctypes.c_uint32),
        ("has_valid", ctypes.c_uint32),
        ("min_z", ctypes.c_float),
        ("max_z", ctypes.c_float),
    ]


class _LtOccupancyGridSummary(ctypes.Structure):
    _fields_ = [
        ("out_rows", ctypes.c_uint32),
        ("out_cols", ctypes.c_uint32),
        ("factor", ctypes.c_uint32),
        ("unknown_count", ctypes.c_uint32),
        ("free_count", ctypes.c_uint32),
        ("occupied_count", ctypes.c_uint32),
    ]


class _NativeViewerOpsLib:
    """ctypes binding for viewer raster and semantic ops in `lingtu_pointcloud_codec`."""

    def __init__(self, lib: ctypes.CDLL) -> None:
        self._lib = lib

        self.grid_downsample_factor = lib.lt_grid_downsample_factor
        self.grid_downsample_factor.argtypes = [
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_uint32,
        ]
        self.grid_downsample_factor.restype = ctypes.c_uint32

        self.downsample_min_z_f32 = lib.lt_downsample_min_observed_z_f32
        self.downsample_min_z_f32.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.POINTER(_LtMinZDownsampleStats),
        ]
        self.downsample_min_z_f32.restype = ctypes.c_int

        occ_argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_uint32,
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.POINTER(_LtOccupancyGridSummary),
        ]
        self.occupancy_f32 = lib.lt_occupancy_grid_downsample_f32
        self.occupancy_f32.argtypes = occ_argtypes
        self.occupancy_f32.restype = ctypes.c_int

        self.occupancy_i8 = lib.lt_occupancy_grid_downsample_i8
        self.occupancy_i8.argtypes = occ_argtypes
        self.occupancy_i8.restype = ctypes.c_int

        self.occupancy_f64 = lib.lt_occupancy_grid_downsample_f64
        self.occupancy_f64.argtypes = occ_argtypes
        self.occupancy_f64.restype = ctypes.c_int

        self.semantic_colors_i32 = lib.lt_semantic_colors_rgb_i32
        self.semantic_colors_i32.argtypes = [
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_uint32,
            ctypes.c_void_p,
            ctypes.c_uint32,
        ]
        self.semantic_colors_i32.restype = ctypes.c_int


def _native_codec_disabled() -> bool:
    return (
        os.environ.get("LINGTU_POINTCLOUD_CODEC_DISABLE") in ("1", "true", "TRUE")
        or os.environ.get("LINGTU_DISABLE_NATIVE_CODEC") in ("1", "true", "TRUE")
    )


@lru_cache(maxsize=1)
def _load_native_viewer_ops_lib() -> _NativeViewerOpsLib | None:
    lib = load_pointcloud_codec_cdll()
    if lib is None or getattr(lib, "lt_downsample_min_observed_z_f32", None) is None:
        return None
    try:
        return _NativeViewerOpsLib(lib)
    except AttributeError:
        return None


def _native_viewer_ops_lib() -> _NativeViewerOpsLib | None:
    if _native_codec_disabled():
        return None
    return _load_native_viewer_ops_lib()
