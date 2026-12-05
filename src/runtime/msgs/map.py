"""Map data messages for spatial map streams.

These messages describe map data after a SLAM or map-building component has
already interpreted raw sensor input. They are transport-agnostic and can move
over local callbacks, SHM, DDS, LCM, or another adapter.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, ClassVar

from runtime.tf.frames import map_frame_id

from .geometry import Pose, Transform, Vector3
from .numpy_compat import is_numpy_array, np, numpy_import_is_safe
from .sensor import PointCloud2

MAP_FRAME_ID = map_frame_id()
MAP_CLOUD_FRAME_SCHEMA = "map.cloud_frame"
MAP_OBSERVATION_FRAME_SCHEMA = "map.observation_frame"
SEMANTIC_LABELS_FRAME_SCHEMA = "map.semantic_labels_frame"
MAP_SCENE_FRAME_SCHEMA = "map.scene_frame"
VALID_MAP_CLOUD_MODES = frozenset({"FULL", "KEYFRAME", "INCREMENTAL"})
VALID_MAP_OBSERVATION_KINDS = frozenset({"INCREMENTAL"})


@dataclass
class MapCloudFrame:
    """Map point-cloud frame.

    This is the Host map data-plane shape: callers say whether the points are a
    complete map replacement, a keyframe, or an incremental update. Native DDS
    adapters may translate to or from ``PointCloud2`` only at their boundary.
    """

    msg_name: ClassVar[str] = "map.MapCloudFrame"

    points: Any = field(default_factory=list)
    mode: str = "FULL"
    ts: float = field(default_factory=time.time)
    frame_id: str = field(default=MAP_FRAME_ID)
    map_id: str = ""
    source: str = ""
    sequence: int = 0
    metadata: dict[str, Any] = field(default_factory=dict)
    schema_version: str = MAP_CLOUD_FRAME_SCHEMA

    def __post_init__(self) -> None:
        if self.schema_version != MAP_CLOUD_FRAME_SCHEMA:
            raise ValueError(f"schema_version must be {MAP_CLOUD_FRAME_SCHEMA!r}, got {self.schema_version!r}")

        self.mode = str(self.mode or "FULL").strip().upper()
        if self.mode not in VALID_MAP_CLOUD_MODES:
            valid = ", ".join(sorted(VALID_MAP_CLOUD_MODES))
            raise ValueError(f"mode must be one of {valid}, got {self.mode!r}")

        self.frame_id = str(self.frame_id or MAP_FRAME_ID)
        self.map_id = str(self.map_id or "")
        self.source = str(self.source or "")
        self.sequence = int(self.sequence or 0)
        if not isinstance(self.metadata, dict):
            raise TypeError("metadata must be a dict")
        if not self.ts:
            self.ts = time.time()

        if not is_numpy_array(self.points):
            if self.points or numpy_import_is_safe():
                self.points = np.asarray(self.points, dtype=np.float32)
        if is_numpy_array(self.points):
            if self.points.ndim == 1 and self.points.size == 0:
                self.points = self.points.reshape(0, 3)
            if self.points.ndim != 2 or self.points.shape[1] < 3:
                raise ValueError(f"points must have shape Nx3 or wider, got {self.points.shape}")
            self.points = self.points.astype(np.float32, copy=False)
        elif self.points:
            raise ImportError("NumPy import is unsafe in this host interpreter")

    @property
    def num_points(self) -> int:
        if is_numpy_array(self.points):
            return int(self.points.shape[0])
        return len(self.points) if isinstance(self.points, list) else 0

    @property
    def point_columns(self) -> int:
        if is_numpy_array(self.points) and self.points.ndim == 2:
            return int(self.points.shape[1])
        return 3

    def finite_xyz(self, *, max_abs: float = 500.0) -> np.ndarray:
        """Return finite XYZ points in map frame for map builders."""
        pts = np.asarray(self.points, dtype=np.float32)
        if pts.ndim != 2 or pts.shape[1] < 3:
            return np.empty((0, 3), dtype=np.float32)
        xyz = pts[:, :3]
        valid = np.isfinite(xyz).all(axis=1) & (np.abs(xyz) < max_abs).all(axis=1)
        return xyz[valid].astype(np.float32, copy=True)

    def to_pointcloud2(self) -> PointCloud2:
        """Encode this frame for a PointCloud2 transport or point-cloud kernel."""
        return PointCloud2.from_numpy(
            np.asarray(self.points, dtype=np.float32),
            frame_id=self.frame_id,
            ts=self.ts,
        )

    @classmethod
    def from_pointcloud2(
        cls,
        cloud: PointCloud2,
        *,
        mode: str = "FULL",
        map_id: str = "",
        source: str = "pointcloud2",
        sequence: int = 0,
        metadata: dict[str, Any] | None = None,
    ) -> MapCloudFrame:
        return cls(
            points=cloud.points,
            mode=mode,
            ts=float(getattr(cloud, "ts", 0.0) or time.time()),
            frame_id=str(getattr(cloud, "frame_id", MAP_FRAME_ID) or MAP_FRAME_ID),
            map_id=map_id,
            source=source,
            sequence=sequence,
            metadata=dict(metadata or {}),
        )

    def to_dict(self, *, include_points: bool = False) -> dict[str, Any]:
        data: dict[str, Any] = {
            "schema_version": self.schema_version,
            "mode": self.mode,
            "ts": float(self.ts),
            "frame_id": self.frame_id,
            "map_id": self.map_id,
            "source": self.source,
            "sequence": int(self.sequence),
            "metadata": dict(self.metadata),
            "num_points": self.num_points,
            "point_columns": self.point_columns,
        }
        if include_points:
            data["points"] = self.points.tolist() if is_numpy_array(self.points) else self.points
        return data

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> MapCloudFrame:
        return cls(
            points=data.get("points", []),
            mode=str(data.get("mode", "FULL")),
            ts=float(data.get("ts", 0.0) or time.time()),
            frame_id=str(data.get("frame_id", MAP_FRAME_ID) or MAP_FRAME_ID),
            map_id=str(data.get("map_id", "") or ""),
            source=str(data.get("source", "") or ""),
            sequence=int(data.get("sequence", 0) or 0),
            metadata=dict(data.get("metadata") or {}),
            schema_version=str(data.get("schema_version", MAP_CLOUD_FRAME_SCHEMA)),
        )


@dataclass
class MapObservationFrame:
    """Scan-frame pose and physical ray origin, both resolved by the producer.

    Body-frame scans retain the mounted LiDAR origin; that origin need not equal
    the translation of the scan-frame transform.
    """

    msg_name: ClassVar[str] = "map.MapObservationFrame"

    points: Any = field(default_factory=list)
    sequence: int = 0
    reset_epoch: int = 1
    ts: float = field(default_factory=time.time)
    frame_id: str = field(default=MAP_FRAME_ID)
    sensor_frame_id: str = "body"
    sensor_origin: Vector3 = field(default_factory=Vector3)
    map_sensor_pose: Pose = field(default_factory=Pose)
    map_sensor_transform: Transform = field(default_factory=Transform)
    pose_quality: dict[str, Any] = field(default_factory=dict)
    source: str = ""
    observation_kind: str = "INCREMENTAL"
    metadata: dict[str, Any] = field(default_factory=dict)
    schema_version: str = MAP_OBSERVATION_FRAME_SCHEMA

    def __post_init__(self) -> None:
        if self.schema_version != MAP_OBSERVATION_FRAME_SCHEMA:
            raise ValueError(f"schema_version must be {MAP_OBSERVATION_FRAME_SCHEMA!r}, got {self.schema_version!r}")
        self.observation_kind = str(self.observation_kind or "").strip().upper()
        if self.observation_kind not in VALID_MAP_OBSERVATION_KINDS:
            raise ValueError("MapObservationFrame only accepts INCREMENTAL data")
        self.sequence = int(self.sequence)
        if self.sequence <= 0:
            raise ValueError("sequence must be a positive incremental scan sequence")
        self.reset_epoch = int(self.reset_epoch)
        if self.reset_epoch <= 0:
            raise ValueError("reset_epoch must be a positive SLAM source epoch")
        self.ts = float(self.ts or time.time())
        if not np.isfinite(self.ts):
            raise ValueError("ts must be finite")
        self.frame_id = str(self.frame_id or MAP_FRAME_ID)
        self.sensor_frame_id = str(self.sensor_frame_id or "")
        if not self.frame_id or not self.sensor_frame_id:
            raise ValueError("frame_id and sensor_frame_id are required")
        self.source = str(self.source or "")
        if not isinstance(self.pose_quality, dict):
            raise TypeError("pose_quality must be a dict")
        if not isinstance(self.metadata, dict):
            raise TypeError("metadata must be a dict")

        self.sensor_origin = (
            self.sensor_origin if isinstance(self.sensor_origin, Vector3) else Vector3.from_dict(self.sensor_origin)
        )
        self.map_sensor_pose = (
            self.map_sensor_pose if isinstance(self.map_sensor_pose, Pose) else Pose.from_dict(self.map_sensor_pose)
        )
        self.map_sensor_transform = (
            self.map_sensor_transform
            if isinstance(self.map_sensor_transform, Transform)
            else Transform.from_dict(self.map_sensor_transform)
        )
        if (
            self.map_sensor_transform.frame_id != self.frame_id
            or self.map_sensor_transform.child_frame_id != self.sensor_frame_id
        ):
            raise ValueError("map_sensor_transform frame ids must match the observation")

        if not is_numpy_array(self.points):
            if self.points or numpy_import_is_safe():
                self.points = np.asarray(self.points, dtype=np.float32)
        if is_numpy_array(self.points):
            if self.points.ndim != 2 or self.points.shape[1] not in (3, 4):
                raise ValueError(f"points must have geometry-only Nx3 or XYZI Nx4 shape, got {self.points.shape}")
            if self.points.shape[0] <= 0:
                raise ValueError("points must contain at least one accepted scan point")
            self.points = self.points.astype(np.float32, copy=False)
        elif self.points:
            raise ImportError("NumPy import is unsafe in this host interpreter")
        else:
            raise ValueError("points must contain at least one accepted scan point")

    @property
    def num_points(self) -> int:
        return int(self.points.shape[0]) if is_numpy_array(self.points) else 0

    @property
    def point_columns(self) -> int:
        return int(self.points.shape[1]) if is_numpy_array(self.points) else 3

    def map_points(self) -> np.ndarray:
        """Transform the accepted sensor-frame scan into the map frame."""
        points = np.asarray(self.points, dtype=np.float32)
        q = self.map_sensor_transform.rotation
        qx, qy, qz, qw = float(q.x), float(q.y), float(q.z), float(q.w)
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        x, y, z, w = qx / norm, qy / norm, qz / norm, qw / norm
        rotation_t = np.array(
            [
                [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + z * w), 2.0 * (x * z - y * w)],
                [2.0 * (x * y - z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z + x * w)],
                [2.0 * (x * z + y * w), 2.0 * (y * z - x * w), 1.0 - 2.0 * (x * x + y * y)],
            ],
            dtype=np.float64,
        )
        translation = np.array(
            [
                self.map_sensor_transform.translation.x,
                self.map_sensor_transform.translation.y,
                self.map_sensor_transform.translation.z,
            ],
            dtype=np.float64,
        )
        xyz = points[:, :3].astype(np.float64, copy=False) @ rotation_t
        xyz += translation
        if points.shape[1] == 3:
            return xyz.astype(np.float32)
        mapped = np.empty_like(points)
        mapped[:, :3] = xyz
        mapped[:, 3:] = points[:, 3:]
        return mapped

    def to_map_pointcloud2(self) -> PointCloud2:
        return PointCloud2.from_numpy(self.map_points(), frame_id=self.frame_id, ts=self.ts)

    def to_dict(self, *, include_points: bool = False) -> dict[str, Any]:
        data: dict[str, Any] = {
            "schema_version": self.schema_version,
            "observation_kind": self.observation_kind,
            "sequence": int(self.sequence),
            "reset_epoch": int(self.reset_epoch),
            "ts": float(self.ts),
            "frame_id": self.frame_id,
            "sensor_frame_id": self.sensor_frame_id,
            "sensor_origin": self.sensor_origin.to_dict(),
            "map_sensor_pose": self.map_sensor_pose.to_dict(),
            "map_sensor_transform": self.map_sensor_transform.to_dict(),
            "pose_quality": dict(self.pose_quality),
            "source": self.source,
            "metadata": dict(self.metadata),
            "num_points": self.num_points,
            "point_columns": self.point_columns,
        }
        if include_points:
            data["points"] = self.points.tolist()
        return data

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> MapObservationFrame:
        return cls(
            points=data.get("points", []),
            sequence=int(data.get("sequence", 0) or 0),
            reset_epoch=int(data.get("reset_epoch", 1) or 1),
            ts=float(data.get("ts", 0.0) or time.time()),
            frame_id=str(data.get("frame_id", MAP_FRAME_ID) or MAP_FRAME_ID),
            sensor_frame_id=str(data.get("sensor_frame_id", "") or ""),
            sensor_origin=Vector3.from_dict(data.get("sensor_origin", {})),
            map_sensor_pose=Pose.from_dict(data.get("map_sensor_pose", {})),
            map_sensor_transform=Transform.from_dict(data.get("map_sensor_transform", {})),
            pose_quality=dict(data.get("pose_quality") or {}),
            source=str(data.get("source", "") or ""),
            observation_kind=str(data.get("observation_kind", "INCREMENTAL")),
            metadata=dict(data.get("metadata") or {}),
            schema_version=str(data.get("schema_version", MAP_OBSERVATION_FRAME_SCHEMA)),
        )


@dataclass
class SemanticLabelsFrame:
    """Strict per-point uint16 semantic labels for one accepted scan."""

    msg_name: ClassVar[str] = "map.SemanticLabelsFrame"

    labels: Any = field(default_factory=list)
    confidence: Any = field(default_factory=list)
    sequence: int = 0
    ts: float = field(default_factory=time.time)
    frame_id: str = ""
    taxonomy: str = ""
    taxonomy_version: int = 0
    source: str = ""
    metadata: dict[str, Any] = field(default_factory=dict)
    schema_version: str = SEMANTIC_LABELS_FRAME_SCHEMA

    def __post_init__(self) -> None:
        if self.schema_version != SEMANTIC_LABELS_FRAME_SCHEMA:
            raise ValueError(f"schema_version must be {SEMANTIC_LABELS_FRAME_SCHEMA!r}, got {self.schema_version!r}")
        self.sequence = int(self.sequence)
        self.ts = float(self.ts)
        self.frame_id = str(self.frame_id or "")
        self.taxonomy = str(self.taxonomy or "")
        self.taxonomy_version = int(self.taxonomy_version)
        self.source = str(self.source or "")
        if self.sequence <= 0:
            raise ValueError("sequence must be positive")
        if not np.isfinite(self.ts):
            raise ValueError("ts must be finite")
        if not self.frame_id:
            raise ValueError("frame_id is required")
        if not self.taxonomy or self.taxonomy_version <= 0:
            raise ValueError("taxonomy and positive taxonomy_version are required")
        if not isinstance(self.metadata, dict):
            raise TypeError("metadata must be a dict")

        raw_labels = np.asarray(self.labels)
        if raw_labels.ndim != 1 or raw_labels.size <= 0:
            raise ValueError("labels must be a non-empty one-dimensional uint16 array")
        if not np.issubdtype(raw_labels.dtype, np.integer):
            if not np.isfinite(raw_labels).all() or not np.equal(raw_labels, np.floor(raw_labels)).all():
                raise ValueError("labels must contain uint16 integer values")
        if (raw_labels < 0).any() or (raw_labels > 65535).any():
            raise ValueError("labels must contain uint16 values in [0, 65535]")
        self.labels = raw_labels.astype(np.uint16, copy=False)

        raw_confidence = np.asarray(self.confidence, dtype=np.float32)
        if raw_confidence.size == 0:
            self.confidence = np.empty((0,), dtype=np.float32)
        else:
            if raw_confidence.ndim != 1 or raw_confidence.size != self.labels.size:
                raise ValueError("confidence must be empty or match the label count")
            if not np.isfinite(raw_confidence).all() or ((raw_confidence < 0.0) | (raw_confidence > 1.0)).any():
                raise ValueError("confidence values must be finite and within [0, 1]")
            self.confidence = raw_confidence

    @property
    def num_labels(self) -> int:
        return int(self.labels.size)

    def to_dict(self, *, include_labels: bool = False) -> dict[str, Any]:
        data: dict[str, Any] = {
            "schema_version": self.schema_version,
            "sequence": self.sequence,
            "ts": self.ts,
            "frame_id": self.frame_id,
            "taxonomy": self.taxonomy,
            "taxonomy_version": self.taxonomy_version,
            "source": self.source,
            "metadata": dict(self.metadata),
            "num_labels": self.num_labels,
            "has_confidence": bool(self.confidence.size),
        }
        if include_labels:
            data["labels"] = self.labels.tolist()
            data["confidence"] = self.confidence.tolist()
        return data


@dataclass
class MapSceneFrame:
    """Layered map visualization/product snapshot.

    This is the map-domain scene contract consumed by Gateway and future
    visualization adapters. Heavy point payloads may stay as native message
    objects inside layer dictionaries while Module delivery is in-process.
    ``to_dict(include_payload=False)`` keeps status/debug payloads small.
    """

    msg_name: ClassVar[str] = "map.MapSceneFrame"

    layers: list[dict[str, Any]] = field(default_factory=list)
    ts: float = field(default_factory=time.time)
    frame_id: str = field(default=MAP_FRAME_ID)
    map_id: str = ""
    source: str = ""
    sequence: int = 0
    metadata: dict[str, Any] = field(default_factory=dict)
    schema_version: str = MAP_SCENE_FRAME_SCHEMA

    def __post_init__(self) -> None:
        if self.schema_version != MAP_SCENE_FRAME_SCHEMA:
            raise ValueError(f"schema_version must be {MAP_SCENE_FRAME_SCHEMA!r}, got {self.schema_version!r}")
        self.frame_id = str(self.frame_id or MAP_FRAME_ID)
        self.map_id = str(self.map_id or "")
        self.source = str(self.source or "")
        self.sequence = int(self.sequence or 0)
        if not self.ts:
            self.ts = time.time()
        if not isinstance(self.metadata, dict):
            raise TypeError("metadata must be a dict")
        normalized_layers: list[dict[str, Any]] = []
        for layer in self.layers:
            if not isinstance(layer, dict):
                raise TypeError("MapSceneFrame layers must be dict objects")
            normalized = dict(layer)
            normalized.setdefault("frame_id", self.frame_id)
            normalized.setdefault("ts", self.ts)
            normalized_layers.append(normalized)
        self.layers = normalized_layers

    def to_dict(self, *, include_payload: bool = False) -> dict[str, Any]:
        layers: list[dict[str, Any]] = []
        for layer in self.layers:
            item = dict(layer)
            if not include_payload:
                item.pop("payload", None)
                item.pop("cloud", None)
                item.pop("grid", None)
            layers.append(item)
        return {
            "schema_version": self.schema_version,
            "ts": float(self.ts),
            "frame_id": self.frame_id,
            "map_id": self.map_id,
            "source": self.source,
            "sequence": int(self.sequence),
            "metadata": dict(self.metadata),
            "layers": layers,
        }
