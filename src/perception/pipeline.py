"""Deep single-frame semantic perception pipeline."""

from __future__ import annotations

import json
import logging
import math
from dataclasses import dataclass
from typing import Any, Literal, TypeAlias

import numpy as np

from perception.backends import (
    DetectorSpec,
    ObservationBatch,
    ObservationSource,
    create_observation_source,
)
from perception.tracking.projection import Detection3D
from runtime.msgs.geometry import Pose, PoseStamped, Quaternion, Vector3
from runtime.msgs.semantic import Detection3D as CoreDetection3D
from runtime.msgs.semantic import Region, Relation, SceneGraph

logger = logging.getLogger(__name__)

PerceptionStatus: TypeAlias = Literal[
    "positive",
    "negative",
    "dropped",
    "degraded",
    "failed",
]
DiscardedStatus: TypeAlias = Literal["dropped", "failed"]
CompleteStatus: TypeAlias = Literal["positive", "negative", "degraded"]


@dataclass(frozen=True)
class PerceptionSettings:
    """Resolved, immutable settings for one perception pipeline."""

    default_classes: str = "door . chair . person . desk . stairs . elevator . sign"
    min_depth: float = 0.3
    max_depth: float = 6.0
    u16_depth_scale: float = 0.001
    laplacian_threshold: float = 100.0
    merge_distance: float = 0.5
    tracking_iou_threshold: float = 0.3
    max_objects: int = 200


@dataclass(frozen=True)
class PerceptionOutcome:
    """One atomic set of values for the runtime Module to publish."""

    status: PerceptionStatus
    reason: str
    robot_pose: PoseStamped | None
    detections: tuple[CoreDetection3D, ...] | None
    scene_graph: SceneGraph | None


@dataclass(frozen=True)
class PerceptionStage:
    """Fast per-frame result before scene-graph association and serialization."""

    frame: Any
    robot_pose: PoseStamped
    map_id: str
    content_epoch: int
    projected_3d: tuple[Detection3D, ...]
    runtime_3d: tuple[CoreDetection3D, ...]
    runtime_all: tuple[CoreDetection3D, ...]
    status: CompleteStatus
    reason: str
    outcome: PerceptionOutcome | None = None
    glass_observations: tuple[Any, ...] = ()
    glass_throttled: bool = False


class PerceptionPipeline:
    """Detect, project, track and assemble a scene graph behind one interface."""

    def __init__(
        self,
        settings: PerceptionSettings,
        detector: DetectorSpec | ObservationSource,
    ) -> None:
        self._settings = settings
        self._detector_spec = detector if isinstance(detector, DetectorSpec) else None
        self._source = None if isinstance(detector, DetectorSpec) else detector
        self._tracker: Any | None = None
        self._ready = False
        self._closed = False
        self._processed_frames = 0
        self._status_counts: dict[str, int] = {
            "positive": 0,
            "negative": 0,
            "dropped": 0,
            "degraded": 0,
            "failed": 0,
        }
        self._last_status = ""
        self._last_reason = ""
        self._last_valid_timestamp = 0.0
        self._latest_detection_count = 0

    def setup(self) -> None:
        """Load the configured source and create the canonical instance tracker."""
        if self._closed:
            raise RuntimeError("perception_pipeline_closed")
        if self._ready:
            return

        source = self._source
        if source is None:
            assert self._detector_spec is not None
            source = create_observation_source(
                self._detector_spec,
                min_depth=self._settings.min_depth,
                max_depth=self._settings.max_depth,
                u16_depth_scale=self._settings.u16_depth_scale,
            )
            self._source = source

        try:
            source.load()
            self._tracker = self._new_tracker()
        except Exception:
            source.close()
            self._source = None
            self._tracker = None
            raise
        self._ready = True

    def reset_spatial_context(self) -> None:
        """Discard map-relative object state without reloading vision models."""

        if not self._ready:
            return
        previous = self._tracker
        self._tracker = self._new_tracker()
        _close_resource(previous)

    def reset_camera_tracking(self) -> None:
        """Reset 2-D tracker state when the active camera stream restarts."""

        if not self._ready or self._source is None:
            return
        reset_fn = getattr(self._source, "reset_tracking", None)
        if callable(reset_fn):
            reset_fn()

    def observe_frame(self, frame: Any) -> PerceptionStage:
        """Run blur gate, 2-D detection/tracking, and RGB-D projection without scene-graph work."""
        if not self._ready or self._source is None or self._tracker is None:
            raise RuntimeError("perception_pipeline_not_ready")

        robot_pose = _robot_pose(frame.map_from_body, frame.timestamp, frame.frame_id)
        map_id = str(getattr(frame, "map_id", "") or "")
        content_epoch = int(getattr(frame, "content_epoch", 0) or 0)
        if self._source.name != "sim_scene":
            try:
                color_fmt = getattr(frame.color, "format", None)
                blur_input = (
                    frame.color.luma_plane()
                    if getattr(color_fmt, "name", None) == "NV12"
                    else frame.color.to_bgr().data
                )
                if _image_is_blurry(blur_input, threshold=self._settings.laplacian_threshold):
                    glass_obs: tuple[Any, ...] = ()
                    glass_throttled = False
                    glass_only = getattr(self._source, "observe_glass_only", None)
                    if callable(glass_only) and not bool(
                        getattr(self._source, "_defer_glass_recon", False)
                    ):
                        try:
                            glass_obs, glass_throttled = glass_only(frame)
                        except Exception:
                            glass_obs, glass_throttled = (), True
                    return PerceptionStage(
                        frame=frame,
                        robot_pose=robot_pose,
                        map_id=map_id,
                        content_epoch=content_epoch,
                        projected_3d=(),
                        runtime_3d=(),
                        runtime_all=(),
                        status="negative",
                        reason="blurry_image",
                        outcome=self._discard("dropped", "blurry_image", frame.timestamp),
                        glass_observations=tuple(glass_obs or ()),
                        glass_throttled=bool(glass_throttled),
                    )
            except (TypeError, ValueError):
                return PerceptionStage(
                    frame=frame,
                    robot_pose=robot_pose,
                    map_id=map_id,
                    content_epoch=content_epoch,
                    projected_3d=(),
                    runtime_3d=(),
                    runtime_all=(),
                    status="negative",
                    reason="invalid_color_image",
                    outcome=self._discard("dropped", "invalid_color_image", frame.timestamp),
                )

        try:
            raw_batch = self._source.observe(frame, self._settings.default_classes)
            batch = (
                raw_batch
                if isinstance(raw_batch, ObservationBatch)
                else ObservationBatch(tuple(raw_batch), observed_count=len(raw_batch))
            )
        except ValueError as exc:
            reason = str(exc)
            if reason.startswith(("unsupported_depth_format", "invalid_u16_depth_scale")):
                outcome = self._discard("dropped", reason, frame.timestamp)
            else:
                logger.warning("Perception observation rejected: %s", exc)
                outcome = self._discard("failed", "detector_error", frame.timestamp)
            return PerceptionStage(
                frame=frame,
                robot_pose=robot_pose,
                map_id=map_id,
                content_epoch=content_epoch,
                projected_3d=(),
                runtime_3d=(),
                runtime_all=(),
                status="negative",
                reason=outcome.reason,
                outcome=outcome,
            )
        except Exception as exc:
            logger.warning("Perception observation failed: %s", exc)
            outcome = self._discard("failed", "detector_error", frame.timestamp)
            return PerceptionStage(
                frame=frame,
                robot_pose=robot_pose,
                map_id=map_id,
                content_epoch=content_epoch,
                projected_3d=(),
                runtime_3d=(),
                runtime_all=(),
                status="negative",
                reason="detector_error",
                outcome=outcome,
            )

        unprojected_people = tuple(getattr(batch, "unprojected_people", ()) or ())
        glass_observations = tuple(getattr(batch, "glass_observations", ()) or ())
        glass_throttled = bool(getattr(batch, "glass_throttled", False))
        if batch.observed_count > 0 and not batch.detections and not unprojected_people:
            return PerceptionStage(
                frame=frame,
                robot_pose=robot_pose,
                map_id=map_id,
                content_epoch=content_epoch,
                projected_3d=(),
                runtime_3d=(),
                runtime_all=(),
                status="negative",
                reason="projection_empty",
                outcome=self._discard("dropped", "projection_empty", frame.timestamp),
                glass_observations=glass_observations,
                glass_throttled=glass_throttled,
            )

        detections = tuple(batch.detections)
        runtime_3d = to_runtime_detections(detections, source_ts=frame.timestamp)
        unprojected_runtime = to_unprojected_runtime_detections(
            unprojected_people,
            source_ts=frame.timestamp,
        )
        runtime_all = (*runtime_3d, *unprojected_runtime)
        if not detections and unprojected_runtime:
            status: CompleteStatus = "degraded"
            reason = "projection_empty"
        else:
            status = "positive" if detections else "negative"
            reason = ""
        return PerceptionStage(
            frame=frame,
            robot_pose=robot_pose,
            map_id=map_id,
            content_epoch=content_epoch,
            projected_3d=detections,
            runtime_3d=runtime_3d,
            runtime_all=runtime_all,
            status=status,
            reason=reason,
            glass_observations=glass_observations,
            glass_throttled=glass_throttled,
        )

    def finalize_scene_graph(self, stage: PerceptionStage) -> PerceptionOutcome:
        """Update InstanceTracker and build SceneGraph after Follow observations are emitted."""
        if stage.outcome is not None:
            return stage.outcome

        frame = stage.frame
        detections = stage.projected_3d
        runtime_3d = stage.runtime_3d
        runtime_all = stage.runtime_all
        robot_pose = stage.robot_pose
        map_id = stage.map_id
        content_epoch = stage.content_epoch

        try:
            observed_objects = self._tracker.update(
                list(detections),
                camera_pos=frame.map_from_camera[:3, 3],
                camera_forward=frame.map_from_camera[:3, 2],
                intrinsics_fx=float(frame.intrinsics.fx),
                source_ts=frame.timestamp,
            )
        except Exception as exc:
            logger.warning("Instance tracking failed; publishing current observations: %s", exc)
            return self._complete(
                "degraded",
                "tracker_error",
                robot_pose,
                runtime_all,
                _fallback_scene_graph(
                    runtime_3d,
                    frame_id=frame.frame_id,
                    source_ts=frame.timestamp,
                    map_id=map_id,
                    content_epoch=content_epoch,
                ),
                frame.timestamp,
            )

        observed_by_object_id: dict[str, CoreDetection3D] = {}
        if detections and len(observed_objects) == len(runtime_3d):
            for obj, det_3d in zip(observed_objects, runtime_3d):
                observed_by_object_id[str(obj.object_id)] = det_3d

        try:
            scene_graph = _scene_graph_from_tracker(
                self._tracker,
                runtime_3d,
                observed_ids={str(obj.object_id) for obj in observed_objects} if detections else set(),
                observed_by_object_id=observed_by_object_id,
                frame_id=frame.frame_id,
                source_ts=frame.timestamp,
                map_id=map_id,
                content_epoch=content_epoch,
            )
        except Exception as exc:
            logger.warning("Scene-graph serialization failed; using current observations: %s", exc)
            return self._complete(
                "degraded",
                "scene_graph_error",
                robot_pose,
                runtime_all,
                _fallback_scene_graph(
                    runtime_3d,
                    frame_id=frame.frame_id,
                    source_ts=frame.timestamp,
                    map_id=map_id,
                    content_epoch=content_epoch,
                ),
                frame.timestamp,
            )

        return self._complete(
            stage.status,
            stage.reason,
            robot_pose,
            runtime_all,
            scene_graph,
            frame.timestamp,
        )

    def process(self, frame: Any) -> PerceptionOutcome:
        """Process one synchronized frame without publishing side effects."""
        stage = self.observe_frame(frame)
        return self.finalize_scene_graph(stage)

    def _new_tracker(self) -> Any:
        from perception.tracking.instance_tracker import InstanceTracker

        return InstanceTracker(
            merge_distance=self._settings.merge_distance,
            iou_threshold=self._settings.tracking_iou_threshold,
            max_objects=self._settings.max_objects,
        )

    def health(self) -> dict[str, Any]:
        source_health = self._source.health() if self._source is not None else {}
        tracked_objects = 0
        if self._tracker is not None:
            tracked_objects = len(getattr(self._tracker, "objects", {}))
        return {
            "detector_type": (
                self._source.name
                if self._source is not None
                else self._detector_spec.name if self._detector_spec is not None else ""
            ),
            "detector_ready": self._ready and bool(source_health.get("loaded", False)),
            "tracker_ready": self._tracker is not None,
            "processed_frames": self._processed_frames,
            "status_counts": dict(self._status_counts),
            "last_status": self._last_status,
            "last_reason": self._last_reason,
            "last_valid_timestamp": self._last_valid_timestamp,
            "latest_detections": self._latest_detection_count,
            "tracked_objects": tracked_objects,
            "source": source_health,
        }

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._ready = False
        if self._source is not None:
            self._source.close()
        _close_resource(self._tracker)
        self._tracker = None

    def _record(self, outcome: PerceptionOutcome, timestamp: float) -> PerceptionOutcome:
        self._processed_frames += 1
        self._status_counts[outcome.status] += 1
        self._last_status = outcome.status
        self._last_reason = outcome.reason
        self._latest_detection_count = (
            len(outcome.detections) if outcome.detections is not None else 0
        )
        if outcome.status in {"positive", "negative", "degraded"}:
            self._last_valid_timestamp = float(timestamp)
        return outcome

    def _discard(
        self,
        status: DiscardedStatus,
        reason: str,
        timestamp: float,
    ) -> PerceptionOutcome:
        return self._record(
            PerceptionOutcome(status, reason, None, None, None),
            timestamp,
        )

    def _complete(
        self,
        status: CompleteStatus,
        reason: str,
        robot_pose: PoseStamped,
        detections: tuple[CoreDetection3D, ...],
        scene_graph: SceneGraph,
        timestamp: float,
    ) -> PerceptionOutcome:
        return self._record(
            PerceptionOutcome(
                status,
                reason,
                robot_pose,
                detections,
                scene_graph,
            ),
            timestamp,
        )


def to_runtime_detections(
    detections: list[Any] | tuple[Any, ...],
    *,
    source_ts: float,
) -> tuple[CoreDetection3D, ...]:
    """Convert projection/simulation detections to runtime messages."""
    converted: list[CoreDetection3D] = []
    for detection in detections:
        position = detection.position
        feature = getattr(detection, "features", None)
        has_feature = feature is not None and np.asarray(feature).size > 0
        dino_feature = getattr(detection, "dino_feature", None)
        track_id = getattr(detection, "track_id", None)
        converted.append(
            CoreDetection3D(
                id=f"track_{track_id}" if track_id is not None else "",
                label=str(detection.label),
                confidence=float(detection.score),
                position=Vector3(
                    float(position[0]),
                    float(position[1]),
                    float(position[2]),
                ),
                bbox_2d=[float(value) for value in detection.bbox_2d],
                clip_feature=np.asarray(feature) if has_feature else None,
                dino_feature=(
                    np.asarray(dino_feature, dtype=np.float32)
                    if dino_feature is not None
                    else None
                ),
                ts=float(source_ts),
            )
        )
    return tuple(converted)


def to_unprojected_runtime_detections(
    detections: list[Any] | tuple[Any, ...],
    *,
    source_ts: float,
) -> tuple[CoreDetection3D, ...]:
    """Convert 2-D detections whose depth failed into 2-D-only selection candidates."""
    converted: list[CoreDetection3D] = []
    for detection in detections:
        feature = getattr(detection, "features", None)
        has_feature = feature is not None and np.asarray(feature).size > 0
        dino_feature = getattr(detection, "dino_feature", None)
        track_id = getattr(detection, "track_id", None)
        converted.append(
            CoreDetection3D(
                id=f"track_{track_id}" if track_id is not None else "",
                label=str(getattr(detection, "label", "")),
                confidence=float(getattr(detection, "score", 0.0)),
                position=None,
                bbox_2d=[float(value) for value in detection.bbox],
                clip_feature=np.asarray(feature) if has_feature else None,
                dino_feature=(
                    np.asarray(dino_feature, dtype=np.float32)
                    if dino_feature is not None
                    else None
                ),
                ts=float(source_ts),
            )
        )
    return tuple(converted)


def _robot_pose(matrix: np.ndarray, source_ts: float, frame_id: str) -> PoseStamped:
    yaw = float(np.arctan2(matrix[1, 0], matrix[0, 0]))
    return PoseStamped(
        pose=Pose(
            position=Vector3(
                float(matrix[0, 3]),
                float(matrix[1, 3]),
                float(matrix[2, 3]),
            ),
            orientation=Quaternion.from_yaw(yaw),
        ),
        ts=float(source_ts),
        frame_id=frame_id,
    )


def _image_is_blurry(image: np.ndarray, *, threshold: float) -> bool:
    try:
        from perception.detection.laplacian_filter import is_blurry

        return bool(is_blurry(image, threshold=threshold))
    except ImportError:
        if image.ndim == 3:
            b, g, r = image[..., 0], image[..., 1], image[..., 2]
            gray = 0.114 * b + 0.587 * g + 0.299 * r
        elif image.ndim == 2:
            gray = image.astype(np.float64, copy=False)
        else:
            raise ValueError("image must be HxW or HxWx3") from None
        padded = np.pad(gray.astype(np.float64, copy=False), 1, mode="edge")
        laplacian = (
            padded[:-2, 1:-1]
            + padded[2:, 1:-1]
            + padded[1:-1, :-2]
            + padded[1:-1, 2:]
            - 4.0 * padded[1:-1, 1:-1]
        )
        return float(laplacian.var()) < float(threshold)


def _scene_graph_from_tracker(
    tracker: Any,
    latest_detections: tuple[CoreDetection3D, ...],
    *,
    observed_ids: set[str],
    observed_by_object_id: dict[str, CoreDetection3D] | None = None,
    frame_id: str,
    source_ts: float,
    map_id: str,
    content_epoch: int,
) -> SceneGraph:
    data = (
        tracker.get_scene_graph_dict()
        if hasattr(tracker, "get_scene_graph_dict")
        else json.loads(tracker.get_scene_graph_json())
    )
    objects: list[CoreDetection3D] = []
    id_lookup = observed_by_object_id or {}
    for raw in data.get("objects", []):
        position = raw.get("position", [0.0, 0.0, 0.0])
        if isinstance(position, dict):
            px = float(position.get("x", 0.0))
            py = float(position.get("y", 0.0))
            pz = float(position.get("z", 0.0))
        else:
            px, py, pz = (float(position[index]) for index in range(3))
        label = str(raw.get("label", ""))
        object_id = str(raw.get("id", ""))
        matched = None
        if object_id in observed_ids:
            matched = id_lookup.get(object_id) or _match_detection(latest_detections, label, px, py, pz)
        bbox_2d: list[float] = []
        clip_feature = None
        dino_feature = None
        if matched is not None:
            bbox_2d = list(matched.bbox_2d)
            if matched.clip_feature is not None:
                clip_feature = np.array(matched.clip_feature, copy=True)
            if matched.dino_feature is not None:
                dino_feature = np.array(matched.dino_feature, copy=True)
        objects.append(
            CoreDetection3D(
                id=object_id,
                label=label,
                confidence=float(raw.get("confidence", raw.get("score", 0.0))),
                position=Vector3(px, py, pz),
                bbox_2d=bbox_2d,
                clip_feature=clip_feature,
                dino_feature=dino_feature,
                # Zero would be replaced with wall-clock time by Detection3D.
                ts=float(raw["last_observed_time"]) or -1.0,
            )
        )

    relations = [
        Relation(
            subject_id=str(raw.get("subject_id", raw.get("subject", ""))),
            predicate=str(raw.get("predicate", raw.get("relation", ""))),
            object_id=str(raw.get("object_id", raw.get("object", ""))),
            confidence=float(raw.get("confidence", 1.0)),
        )
        for raw in data.get("relations", [])
    ]
    room_records = data.get("rooms", data.get("regions", []))
    regions = []
    for raw in room_records:
        if not isinstance(raw, dict):
            continue
        center_value = raw.get("center")
        center = None
        if isinstance(center_value, dict):
            center = Vector3(
                float(center_value.get("x", 0.0)),
                float(center_value.get("y", 0.0)),
                float(center_value.get("z", 0.0)),
            )
        elif isinstance(center_value, (list, tuple)) and len(center_value) >= 3:
            center = Vector3(float(center_value[0]), float(center_value[1]), float(center_value[2]))
        regions.append(
            Region(
                name=str(raw.get("name", raw.get("room_type", ""))),
                object_ids=[str(value) for value in raw.get("object_ids", [])],
                center=center,
            )
        )

    def copy_records(key: str) -> list[dict[str, Any]]:
        return [dict(value) for value in data.get(key, []) if isinstance(value, dict)]

    raw_posteriors = data.get("room_type_posteriors", [])
    if isinstance(raw_posteriors, dict):
        room_type_posteriors = [
            {"room_id": str(room_id), "hypotheses": dict(hypotheses) if isinstance(hypotheses, dict) else hypotheses}
            for room_id, hypotheses in raw_posteriors.items()
        ]
    else:
        room_type_posteriors = copy_records("room_type_posteriors")

    return SceneGraph(
        objects=objects,
        relations=relations,
        regions=regions,
        ts=float(source_ts),
        frame_id=frame_id,
        graph_level=str(data.get("graph_level", "flat")),
        graph_version=str(data.get("graph_version", "1.0")),
        map_id=map_id,
        content_epoch=content_epoch,
        floors=copy_records("floors"),
        rooms=copy_records("rooms"),
        groups=copy_records("groups"),
        views=copy_records("views"),
        hierarchy_edges=copy_records("hierarchy_edges"),
        topology_edges=copy_records("topology_edges"),
        frontier_nodes=copy_records("frontier_nodes"),
        subgraphs=copy_records("subgraphs"),
        phantom_nodes=copy_records("phantom_nodes"),
        room_type_posteriors=room_type_posteriors,
        belief_propagation=(
            dict(data.get("belief_propagation", {}))
            if isinstance(data.get("belief_propagation", {}), dict)
            else {}
        ),
    )


def _fallback_scene_graph(
    detections: tuple[CoreDetection3D, ...],
    *,
    frame_id: str,
    source_ts: float,
    map_id: str,
    content_epoch: int,
) -> SceneGraph:
    return SceneGraph(
        objects=[_clone_detection(detection) for detection in detections],
        relations=[],
        regions=[],
        ts=float(source_ts),
        frame_id=frame_id,
        map_id=map_id,
        content_epoch=content_epoch,
    )


def _clone_detection(detection: CoreDetection3D) -> CoreDetection3D:
    return CoreDetection3D(
        id=detection.id,
        label=detection.label,
        confidence=detection.confidence,
        position=(
            Vector3(
                detection.position.x,
                detection.position.y,
                detection.position.z,
            )
            if detection.position is not None
            else None
        ),
        bbox_2d=list(detection.bbox_2d),
        clip_feature=(
            np.array(detection.clip_feature, copy=True)
            if detection.clip_feature is not None
            else None
        ),
        dino_feature=(
            np.array(detection.dino_feature, copy=True)
            if detection.dino_feature is not None
            else None
        ),
        ts=detection.ts,
    )


def _match_detection(
    detections: tuple[CoreDetection3D, ...],
    label: str,
    px: float,
    py: float,
    pz: float,
) -> CoreDetection3D | None:
    best = None
    best_distance = 1.5
    label_lower = label.lower() if label else ""
    for detection in detections:
        if detection.position is None:
            continue
        if label_lower and detection.label.lower() != label_lower:
            continue
        distance = math.hypot(
            detection.position.x - px,
            detection.position.y - py,
            detection.position.z - pz,
        )
        if distance < best_distance:
            best_distance = distance
            best = detection
    return best


def _close_resource(resource: Any | None) -> None:
    if resource is None:
        return
    for method_name in ("shutdown", "close", "reset"):
        method = getattr(resource, method_name, None)
        if callable(method):
            try:
                method()
            except Exception as exc:
                logger.warning("%s.%s() failed: %s", type(resource).__name__, method_name, exc)
            return
