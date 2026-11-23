"""Generic camera contract.

This file defines the runtime-facing camera boundary. Hardware details such as
Orbbec stay below this contract.
"""

from __future__ import annotations

CAMERA_ROLE = "camera"
CAMERA_ALIAS = CAMERA_ROLE
CAMERA_CONFIG_FORCE = "force_camera"

CAMERA_BACKEND_ORBBEC = "orbbec"
CAMERA_BACKEND_SIM = "sim"
CAMERA_BACKEND_DDS = "dds"
CAMERA_BACKENDS = (
    CAMERA_BACKEND_ORBBEC,
    CAMERA_BACKEND_SIM,
    CAMERA_BACKEND_DDS,
)

CAMERA_PORTS = ("color_image", "depth_image", "camera_info", "alive")
