"""Canonical perception backend providers and observation adapters."""

from __future__ import annotations

import logging
from collections.abc import Iterator, Mapping, Sequence
from dataclasses import dataclass
from typing import Any, Protocol, cast, overload

import numpy as np

from perception.glass_observation import GlassInstance2D, extract_glass_instances
from perception.tracking.projection import (
    Detection3D,
    bbox_center_depth,
    depth_scale_for_image,
    mask_to_pointcloud,
    person_depth_sample,
    pointcloud_centroid,
    project_to_3d,
    transform_point,
)
from runtime.registry import get, register

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class DetectorSpec:
    """All construction data needed by a detector provider."""

    name: str = "yoloe"
    model_size: str = "l"
    confidence: float = 0.3
    iou_threshold: float = 0.45
    max_detections: int = 64
    min_box_size_px: int = 12
    device: str = ""
    model_path: str = ""
    server_url: str = ""
    world: str = ""
    scenario_entities: tuple[Mapping[str, Any], ...] = ()

    def __post_init__(self) -> None:
        object.__setattr__(self, "name", self.name.strip().lower())
        object.__setattr__(self, "scenario_entities", tuple(self.scenario_entities))


@dataclass(frozen=True)
class ObservationBatch(Sequence[Detection3D]):
    """Projected observations plus the pre-projection observation count."""

    detections: tuple[Detection3D, ...]
    observed_count: int
    unprojected_people: tuple[Any, ...] = ()
    glass_observations: tuple[GlassInstance2D, ...] = ()

    def __iter__(self) -> Iterator[Detection3D]:
        return iter(self.detections)

    def __len__(self) -> int:
        return len(self.detections)

    @overload
    def __getitem__(self, index: int) -> Detection3D: ...

    @overload
    def __getitem__(self, index: slice) -> tuple[Detection3D, ...]: ...

    def __getitem__(
        self,
        index: int | slice,
    ) -> Detection3D | tuple[Detection3D, ...]:
        return self.detections[index]


class ObservationSource(Protocol):
    """Real seam between the RGB-D and simulation observation adapters."""

    @property
    def name(self) -> str: ...

    def load(self) -> None: ...

    def observe(self, frame: Any, text_prompt: str) -> ObservationBatch: ...

    def health(self) -> dict[str, Any]: ...

    def close(self) -> None: ...


class RgbdObservationSource:
    """Run a 2-D detector and project its observations into the map frame."""

    def __init__(
        self,
        detector: Any,
        *,
        min_depth: float,
        max_depth: float,
        u16_depth_scale: float,
        detector_tracker: Any | None = None,
        name: str = "rgbd",
    ) -> None:
        self._detector = detector
        self._detector_tracker = detector_tracker
        self._min_depth = float(min_depth)
        self._max_depth = float(max_depth)
        self._u16_depth_scale = float(u16_depth_scale)
        self._name = name
        self._loaded = False
        self._closed = False
        self._tracker_fallbacks = 0

    @property
    def name(self) -> str:
        return self._name

    def load(self) -> None:
        load_model = getattr(self._detector, "load_model", None)
        if callable(load_model):
            load_model()
        self._loaded = True

    def observe(self, frame: Any, text_prompt: str) -> ObservationBatch:
        if not self._loaded:
            raise RuntimeError("observation_source_not_loaded")

        color = frame.color
        depth = frame.depth
        intrinsics = frame.intrinsics
        depth_scale = depth_scale_for_image(
            depth,
            intrinsics,
            u16_fallback=self._u16_depth_scale,
        )
        detections_2d: list[Any]
        set_source_ts = getattr(self._detector, "set_source_ts", None)
        if callable(set_source_ts):
            set_source_ts(float(color.ts))
        set_stream_context = getattr(self._detector, "set_stream_context", None)
        if callable(set_stream_context):
            set_stream_context(
                str(getattr(color, "frame_id", "") or "default"),
                int(getattr(frame, "source_generation", 0) or 0),
            )
        use_nv12 = (
            getattr(self._detector, "supports_nv12", False)
            and getattr(getattr(color, "format", None), "name", None) == "NV12"
        )
        det_input = color if use_nv12 else color.to_bgr().data
        from_stale_cache = False
        if self._detector_tracker is not None:
            try:
                try:
                    detections_2d = list(
                        self._detector_tracker.track(
                            det_input,
                            text_prompt,
                            source_ts=float(color.ts),
                        )
                    )
                except TypeError:
                    detections_2d = list(self._detector_tracker.track(det_input, text_prompt))
            except Exception as exc:
                self._tracker_fallbacks += 1
                logger.warning("2-D tracker failed; using raw detector output: %s", exc)
                cached = list(getattr(self._detector_tracker, "_last_dets", ()) or ())
                if cached:
                    detections_2d = cached
                    from_stale_cache = True
                elif use_nv12 and hasattr(self._detector, "detect_nv12"):
                    detections_2d = list(
                        self._detector.detect_nv12(
                            color.data, text_prompt, height=color.height, width=color.width
                        )
                    )
                else:
                    detections_2d = list(self._detector.detect(color.to_bgr().data, text_prompt))
        elif use_nv12 and hasattr(self._detector, "detect_nv12"):
            detections_2d = list(
                self._detector.detect_nv12(
                    color.data, text_prompt, height=color.height, width=color.width
                )
            )
        else:
            detections_2d = list(self._detector.detect(det_input, text_prompt))

        if not detections_2d:
            return ObservationBatch((), observed_count=0)

        glass_observations = (
            ()
            if from_stale_cache
            else extract_glass_instances(
                detections_2d,
                width=int(color.width),
                height=int(color.height),
            )
        )
        transform = np.asarray(frame.map_from_camera, dtype=np.float64)
        K = intrinsics.K_matrix
        D = intrinsics.D_vector
        projected: list[Detection3D] = []
        unprojected_people: list[Any] = []
        for detection in detections_2d:
            result = self._project_detection(
                detection,
                depth.data,
                intrinsics,
                transform,
                depth_scale,
                K,
                D,
            )
            if result is not None:
                projected.append(result)
            elif str(getattr(detection, "label", "")).strip().casefold() in {
                "person",
                "people",
                "human",
                "pedestrian",
            }:
                unprojected_people.append(detection)
        return ObservationBatch(
            tuple(projected),
            observed_count=len(detections_2d),
            unprojected_people=tuple(unprojected_people),
            glass_observations=glass_observations,
        )

    def _project_detection(
        self,
        detection: Any,
        depth: np.ndarray,
        intrinsics: Any,
        transform: np.ndarray,
        depth_scale: float,
        K: np.ndarray,
        D: np.ndarray,
    ) -> Detection3D | None:
        centroid = None
        center_depth = None
        points = None
        mask = getattr(detection, "mask", None)
        is_person = str(getattr(detection, "label", "")).strip().casefold() == "person"
        if mask is not None:
            points = mask_to_pointcloud(
                mask=mask,
                depth_image=depth,
                intrinsics=intrinsics,
                tf_camera_to_world=transform,
                depth_scale=depth_scale,
                min_depth=self._min_depth,
                max_depth=self._max_depth,
                K=K,
                D=D,
            )
            if points is None or len(points) == 0:
                # A supplied mask defines the target. Its missing depth cannot
                # be replaced by unrelated background at the box centre.
                return None
            if is_person:
                sample = person_depth_sample(
                    depth,
                    detection.bbox,
                    mask=mask,
                    depth_scale=depth_scale,
                    min_depth=self._min_depth,
                    max_depth=self._max_depth,
                )
                if sample is None:
                    return None
                u, v, center_depth = sample
                camera_point = project_to_3d(u, v, center_depth, intrinsics, K=K, D=D)
                centroid = transform_point(camera_point, transform)
            else:
                centroid = pointcloud_centroid(points)
                center_depth = float(np.linalg.norm(centroid - transform[:3, 3]))
        else:
            if is_person:
                sample = person_depth_sample(
                    depth,
                    detection.bbox,
                    depth_scale=depth_scale,
                    min_depth=self._min_depth,
                    max_depth=self._max_depth,
                )
                if sample is None:
                    return None
                cx, cy, center_depth = sample
            else:
                center_depth = bbox_center_depth(
                    depth,
                    detection.bbox,
                    depth_scale=depth_scale,
                )
                cx = (detection.bbox[0] + detection.bbox[2]) / 2.0
                cy = (detection.bbox[1] + detection.bbox[3]) / 2.0
            if (
                center_depth is None
                or center_depth < self._min_depth
                or center_depth > self._max_depth
            ):
                return None
            camera_point = project_to_3d(
                cx,
                cy,
                center_depth,
                intrinsics,
                K=K,
                D=D,
            )
            centroid = transform_point(camera_point, transform)

        if center_depth is None:
            return None
        return Detection3D(
            position=centroid,
            label=detection.label,
            score=float(detection.score),
            bbox_2d=np.asarray(detection.bbox),
            depth=float(center_depth),
            features=np.asarray(getattr(detection, "features", np.array([]))),
            dino_feature=(
                np.asarray(detection.dino_feature, dtype=np.float32)
                if getattr(detection, "dino_feature", None) is not None
                else None
            ),
            points=points if points is not None else np.empty((0, 3)),
            track_id=getattr(detection, "track_id", None),
        )

    def reset_tracking(self) -> None:
        if self._detector_tracker is not None:
            reset_fn = getattr(self._detector_tracker, "reset", None)
            if callable(reset_fn):
                reset_fn()
        reset_internal = getattr(self._detector, "reset_tracker", None)
        if callable(reset_internal):
            reset_internal()

    def health(self) -> dict[str, Any]:
        internal_tracker = bool(getattr(self._detector, "has_internal_tracker", False))
        info: dict[str, Any] = {
            "backend": self._name,
            "loaded": self._loaded and not self._closed,
            "detector_tracker_ready": bool(self._detector_tracker is not None or internal_tracker),
            "detector_tracker_fallbacks": self._tracker_fallbacks,
        }
        if self._detector_tracker is not None:
            info["detector_tracker_backend"] = getattr(
                self._detector_tracker,
                "backend_name",
                "unknown",
            )
            info["person_tracking"] = getattr(
                self._detector_tracker,
                "person_counts",
                {},
            )
        elif internal_tracker:
            info["detector_tracker_backend"] = getattr(
                self._detector,
                "tracker_backend_name",
                "internal",
            )
        return info

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        _close_resources(self._detector_tracker, self._detector)


class SimSceneObservationSource:
    """Read semantic observations directly from simulation scene metadata."""

    def __init__(self, observer: Any, *, name: str = "sim_scene") -> None:
        self._observer = observer
        self._name = name
        self._loaded = False
        self._closed = False

    @property
    def name(self) -> str:
        return self._name

    def load(self) -> None:
        load_model = getattr(self._observer, "load_model", None)
        if callable(load_model):
            load_model()
        self._loaded = True

    def observe(self, frame: Any, text_prompt: str) -> ObservationBatch:
        if not self._loaded:
            raise RuntimeError("observation_source_not_loaded")
        detections = tuple(
            self._observer.observe(
                tf_camera_to_world=frame.map_from_camera,
                intrinsics=frame.intrinsics,
                text_prompt=text_prompt,
            )
        )
        return ObservationBatch(detections, observed_count=len(detections))

    def health(self) -> dict[str, Any]:
        return {
            "backend": self._name,
            "loaded": self._loaded and not self._closed,
            "detector_tracker_ready": False,
            "detector_tracker_fallbacks": 0,
        }

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        _close_resources(self._observer)


@register("detector", "yoloe", description="YOLO-E open-vocabulary instance detector")
class YOLOEDetectorProvider:
    label = "YOLOEDetector"

    @staticmethod
    def create(spec: DetectorSpec) -> Any:
        from perception.detection.yoloe_detector import YOLOEDetector

        return YOLOEDetector(
            model_size=spec.model_size,
            confidence=spec.confidence,
            iou_threshold=spec.iou_threshold,
            device=spec.device,
            model_path=spec.model_path,
            max_detections=spec.max_detections,
        )


@register("detector", "yolo_world", description="YOLO-World open-vocabulary detector")
class YOLOWorldDetectorProvider:
    label = "YOLOWorldDetector"

    @staticmethod
    def create(spec: DetectorSpec) -> Any:
        from perception.detection.yolo_world_detector import YOLOWorldDetector

        return YOLOWorldDetector(
            model_size=spec.model_size,
            confidence=spec.confidence,
            iou_threshold=spec.iou_threshold,
            device=spec.device,
            model_path=spec.model_path or None,
        )


@register("detector", "yolo_trt", description="Robot-side fixed-person TensorRT YOLO")
class YoloTensorRTDetectorProvider:
    label = "YoloTensorRTDetector"

    @staticmethod
    def create(spec: DetectorSpec) -> Any:
        from perception.detection.yolo_trt import YoloTensorRTDetector

        return YoloTensorRTDetector(
            model_path=spec.model_path,
            confidence=spec.confidence,
            iou_threshold=spec.iou_threshold,
            max_detections=spec.max_detections,
            min_box_size_px=spec.min_box_size_px,
        )


@register("detector", "bpu", description="D-Robotics Nash BPU detector")
class BPUDetectorProvider:
    label = "BPUDetector"

    @staticmethod
    def create(spec: DetectorSpec) -> Any:
        from perception.detection.bpu_detector import BPUDetector

        return BPUDetector(
            model_path=spec.model_path or None,
            confidence=spec.confidence,
            iou_threshold=spec.iou_threshold,
            max_detections=spec.max_detections,
            min_box_size_px=spec.min_box_size_px,
        )


@register("detector", "remote", description="Shared remote RGB detector")
class RemoteDetectorProvider:
    label = "RemoteDetector"

    @staticmethod
    def create(spec: DetectorSpec) -> Any:
        from perception.remote import RemoteDetector

        return RemoteDetector(server_url=spec.server_url, confidence=spec.confidence)


@register("detector", "sim_scene", description="Simulation scene observer")
class SimSceneDetectorProvider:
    label = "SimSceneObserver"

    @staticmethod
    def create(spec: DetectorSpec) -> Any:
        from perception.detection.sim_scene_observer import SimSceneObserver

        return SimSceneObserver(
            world=spec.world,
            scenario_entities=spec.scenario_entities,
        )


@register("encoder", "clip", description="CLIP image/text encoder")
class CLIPEncoderProvider:
    label = "CLIPEncoder"

    @staticmethod
    def create(
        *, model_name: str | None = None, model_path: str | None = None, device: str = "auto",
    ) -> Any:
        from perception.encoding.clip_encoder import CLIPEncoder

        return CLIPEncoder(model_name=model_name, model_path=model_path, device=device)


@register("encoder", "mobileclip", description="OpenCLIP label and image encoder")
class MobileCLIPEncoderProvider:
    label = "MobileCLIPEncoder"

    @staticmethod
    def create(*, model_name: str = "ViT-B-32", device: str = "auto") -> Any:
        from perception.encoding.mobileclip_encoder import MobileCLIPEncoder

        return MobileCLIPEncoder(model_name=model_name, device=device)


@register("encoder", "dino", description="DINOv3 person crop appearance encoder")
class DinoEncoderProvider:
    @staticmethod
    def create(
        *, model_path: str = "", device: str = "auto", cpu_threads: int = 4
    ) -> Any:
        from perception.encoding.dino import DinoEncoder

        return DinoEncoder(
            model_path=model_path,
            device=device,
            cpu_threads=cpu_threads,
        )


@register("encoder", "clip_remote", description="Remote CLIP encoder")
class RemoteCLIPEncoderProvider:
    @staticmethod
    def create(*, server_url: str, **_: Any) -> Any:
        from perception.remote import RemoteCLIPEncoder

        return RemoteCLIPEncoder(server_url)


@register("encoder", "dino_remote", description="Remote DINO encoder")
class RemoteDinoEncoderProvider:
    @staticmethod
    def create(*, server_url: str, **_: Any) -> Any:
        from perception.remote import RemoteDinoEncoder

        return RemoteDinoEncoder(server_url)


@register("vlm", "remote", description="Remote vision-language client")
class RemoteVisionClientProvider:
    @staticmethod
    def create(*, server_url: str, **_: Any) -> Any:
        from perception.remote import RemoteVisionClient

        return RemoteVisionClient(server_url)


def create_observation_source(
    spec: DetectorSpec,
    *,
    min_depth: float,
    max_depth: float,
    u16_depth_scale: float,
) -> ObservationSource:
    """Construct the configured observation adapter; loading remains explicit."""
    if not spec.name:
        raise ValueError("detector name must not be empty")
    provider = get("detector", spec.name)
    backend = cast(Any, provider).create(spec)
    if spec.name == "sim_scene":
        return SimSceneObservationSource(backend, name=spec.name)

    detector_tracker = None
    if spec.name == "bpu":
        try:
            from perception.tracking.bpu_tracker import BPUTracker

            detector_tracker = BPUTracker(backend, tracker_type="botsort")
        except Exception as exc:
            logger.warning("BPU 2-D tracker unavailable; using raw detector: %s", exc)
    return RgbdObservationSource(
        backend,
        min_depth=min_depth,
        max_depth=max_depth,
        u16_depth_scale=u16_depth_scale,
        detector_tracker=detector_tracker,
        name=spec.name,
    )


def _close_resources(*resources: Any | None) -> None:
    seen: set[int] = set()
    for resource in resources:
        if resource is None or id(resource) in seen:
            continue
        seen.add(id(resource))
        for method_name in ("shutdown", "close", "reset"):
            method = getattr(resource, method_name, None)
            if not callable(method):
                continue
            try:
                method()
            except Exception as exc:
                logger.warning("%s.%s() failed: %s", type(resource).__name__, method_name, exc)
            break
