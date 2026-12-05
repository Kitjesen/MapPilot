"""Message, topic, and runtime contract helpers."""

from .camera import (
    CAMERA_ALIAS,
    CAMERA_BACKEND_DDS,
    CAMERA_BACKEND_ORBBEC,
    CAMERA_BACKEND_SIM,
    CAMERA_BACKENDS,
    CAMERA_CONFIG_FORCE,
    CAMERA_PORTS,
    CAMERA_ROLE,
)

LIDAR_ROLE = "lidar"

__all__ = [
    "CAMERA_ALIAS",
    "CAMERA_BACKENDS",
    "CAMERA_BACKEND_DDS",
    "CAMERA_BACKEND_ORBBEC",
    "CAMERA_BACKEND_SIM",
    "CAMERA_CONFIG_FORCE",
    "CAMERA_PORTS",
    "CAMERA_ROLE",
    "LIDAR_ROLE",
]
