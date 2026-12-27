"""Scene perception stack.

PerceptionModule is the default RGB-D scene-perception boundary. It owns the
detector, projection, and tracker capabilities needed to publish scene_graph
and detections_3d.
"""

from __future__ import annotations

import math
import os

import numpy as np

from perception.backends import DetectorSpec
from perception.pipeline import PerceptionSettings
from runtime.config import get_config
from runtime.contracts import (
    CAMERA_BACKEND_DDS,
    CAMERA_CONFIG_FORCE,
    CAMERA_ROLE,
)
from runtime.host import HostBuilder
from runtime.plugin_resolution import (
    optional_stack_module,
    stack_module,
)


def _camera(config: dict, *, robot_config=None) -> HostBuilder:
    """Build only the canonical camera source for non-semantic products."""
    bp = HostBuilder()
    camera_enabled = bool(config.get("enable_camera", True))
    force_camera = bool(config.get(CAMERA_CONFIG_FORCE))
    use_driver_camera = bool(config.get("use_driver_camera", False))
    needs_camera = camera_enabled and (force_camera or not use_driver_camera)

    if needs_camera:
        backend = str(config.get("camera_backend", CAMERA_BACKEND_DDS))
        if backend != CAMERA_BACKEND_DDS:
            raise ValueError(f"unsupported camera backend: {backend}")
        CameraModule = stack_module(
            CAMERA_ROLE,
            backend,
            seed_group="camera",
            fallback="drivers.real.camera.dds_module.DdsCameraModule",
        )
        if os.environ.get("LINGTU_CAMERA_PRE_ROTATED", "").strip().lower() in {"1", "true", "yes", "on"}:
            cam_rotate = 0
        else:
            cam_rotate = config.get("camera_rotate")
            if cam_rotate is None:
                if robot_config is None:
                    robot_config = get_config()
                cam_rotate = robot_config.camera.rotate
        bp.add(CameraModule, alias=CAMERA_ROLE, rotate=int(cam_rotate))

    return bp


def camera(**config) -> HostBuilder:
    """Build only the canonical camera source for non-semantic products."""
    return _camera(config)


def _explicit(config: dict, key: str, default, *aliases: str):
    for candidate in (key, *aliases):
        if candidate in config and config[candidate] is not None:
            return config[candidate]
    return default


def _perception_runtime_config(robot_config, detector_name: str, config: dict):
    perception_config = robot_config.perception
    detector_config = perception_config.detector
    tracking_config = perception_config.tracking

    settings = PerceptionSettings(
        default_classes=str(
            _explicit(config, "default_classes", perception_config.default_classes)
        ),
        min_depth=float(_explicit(config, "min_depth", perception_config.min_depth)),
        max_depth=float(_explicit(config, "max_depth", perception_config.max_depth)),
        u16_depth_scale=float(robot_config.camera.depth_scale),
        laplacian_threshold=float(
            _explicit(
                config,
                "laplacian_threshold",
                perception_config.laplacian_threshold,
            )
        ),
        merge_distance=float(
            _explicit(config, "merge_distance", tracking_config.merge_distance)
        ),
        tracking_iou_threshold=float(
            _explicit(
                config,
                "tracking_iou_threshold",
                tracking_config.iou_threshold,
                "iou_threshold",
            )
        ),
        max_objects=int(_explicit(config, "max_objects", tracking_config.max_objects)),
    )
    configured_backend = str(getattr(detector_config, "backend", "") or "")
    same_backend = (not configured_backend) or (detector_name == configured_backend)
    detector = DetectorSpec(
        name=detector_name,
        model_size=str(_explicit(config, "model_size", detector_config.model_size)),
        confidence=float(
            _explicit(
                config,
                "confidence",
                detector_config.confidence_threshold if same_backend else 0.25,
            )
        ),
        iou_threshold=float(
            _explicit(
                config,
                "detector_iou_threshold",
                detector_config.iou_threshold,
                "iou_threshold",
            )
        ),
        max_detections=int(
            _explicit(
                config,
                "detector_max_detections",
                detector_config.max_detections,
                "max_detections",
            )
        ),
        min_box_size_px=int(
            _explicit(
                config,
                "detector_min_box_size_px",
                detector_config.min_box_size_px,
                "min_box_size_px",
            )
        ),
        device=str(_explicit(config, "device", detector_config.device)),
        model_path=str(
            _explicit(
                config,
                "detector_model_path",
                detector_config.model_path if same_backend else "",
                "model_path",
            )
        ),
        server_url=str(config.get("vision_service_url", "")),
        world=str(config.get("world", "")),
        scenario_entities=tuple(config.get("scenario_entities", ())),
    )
    frame_config = {
        "skip_frames": int(
            _explicit(
                config,
                "perception_skip_frames",
                perception_config.skip_frames,
            )
        ),
        "max_rgbd_skew_s": float(
            _explicit(
                config,
                "max_rgbd_skew_s",
                perception_config.max_rgbd_skew_s,
            )
        ),
        "max_odom_age_s": float(
            _explicit(config, "max_odom_age_s", perception_config.max_odom_age_s)
        ),
        "max_map_odom_age_s": float(
            _explicit(
                config,
                "max_map_odom_age_s",
                perception_config.max_map_odom_age_s,
            )
        ),
    }
    return settings, detector, frame_config


def _camera_to_body_matrix(robot_config) -> np.ndarray:
    """Resolve optical->body transform, keeping Python aligned with navd in sim/real."""
    raw = os.environ.get("LINGTU_NAV_CAMERA_TO_BODY", "").strip()
    if raw:
        parts = [p.strip() for p in raw.split(",")]
        if len(parts) == 6:
            try:
                tx, ty, tz, roll, pitch, yaw = (float(p) for p in parts)
                if all(math.isfinite(v) for v in (tx, ty, tz, roll, pitch, yaw)):
                    sr, cr = math.sin(roll), math.cos(roll)
                    sp, cp = math.sin(pitch), math.cos(pitch)
                    sy, cy = math.sin(yaw), math.cos(yaw)
                    mat = np.eye(4, dtype=np.float64)
                    mat[:3, :3] = np.array(
                        [
                            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                            [-sp, cp * sr, cp * cr],
                        ],
                        dtype=np.float64,
                    )
                    mat[:3, 3] = [tx, ty, tz]
                    return mat
            except ValueError:
                pass
    return robot_config.camera.T_camera_body


def perception(detector: str = "yoloe", **config) -> HostBuilder:
    """RGB-D scene perception plus optional inspection evidence."""
    if "encoder" in config:
        raise ValueError("PerceptionModule no longer owns an encoder")
    robot_config = get_config()
    bp = _camera(config, robot_config=robot_config)

    PerceptionModule = stack_module(
        "perception",
        "scene",
        seed_group="perception",
        fallback="perception.module.PerceptionModule",
    )

    env_detector = os.environ.get("LINGTU_PERCEPTION_DETECTOR", "").strip()
    effective_detector = env_detector or detector
    settings, detector_spec, frame_config = _perception_runtime_config(
        robot_config,
        effective_detector,
        config,
    )

    bp.add(
        PerceptionModule,
        alias="PerceptionModule",
        settings=settings,
        detector=detector_spec,
        camera_to_body=_camera_to_body_matrix(robot_config),
        product_session_id=str(config.get("product_session_id", "") or os.environ.get("LINGTU_PRODUCT_SESSION_ID", "")),
        **frame_config,
    )

    if config.get("enable_inspection_evidence", False):
        InspectionEvidenceModule = optional_stack_module(
            "inspection_evidence",
            "native_bridge",
            seed_group="perception",
            fallback="perception.inspection.bridge_module.InspectionEvidenceModule",
        )
        if InspectionEvidenceModule is not None:
            measurement_config = {}
            if config.get("enable_measurements", False):
                measurement_config = {
                    "product_session_id": str(config.get("product_session_id", "") or os.environ.get("LINGTU_PRODUCT_SESSION_ID", "")),
                    "measurement_sensors": config["measurement_sensors"],
                    "measurement_rules": config.get("measurement_rules", {}),
                    "capture_sensor_ids": config.get("capture_sensor_ids", {}),
                    "max_measurement_age_s": config.get("inspection_measurement_max_age_s", 2.0),
                    "max_measurement_skew_s": config.get("inspection_measurement_max_skew_s", 0.2),
                }
            bp.add(
                InspectionEvidenceModule,
                alias="InspectionEvidenceModule",
                domain_id=int(os.environ.get("LINGTU_DDS_DOMAIN_ID", "0") or "0"),
                evidence_root=config.get("inspection_evidence_root"),
                status_file=config.get("inspection_evidence_status_file"),
                vision_service_url=config.get("vision_service_url", ""),
                max_rgb_odom_skew_s=float(
                    config.get("inspection_evidence_max_rgb_odom_skew_s", 0.2)
                ),
                **measurement_config,
            )
        else:
            raise ImportError("inspection evidence module not available")

    return bp
