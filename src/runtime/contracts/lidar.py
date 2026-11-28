"""Generic LiDAR contract."""

from __future__ import annotations

LIDAR_ROLE = "lidar"
LIDAR_ALIAS = LIDAR_ROLE
LIDAR_CONFIG_ENABLE = "enable_lidar"
LIDAR_CONFIG_BACKEND = "lidar_backend"

LIDAR_BACKEND_MID360 = "mid360"
LIDAR_BACKEND_MUJOCO = "mujoco"
LIDAR_BACKEND_DDS = "dds"
LIDAR_BACKENDS = (
    LIDAR_BACKEND_MID360,
    LIDAR_BACKEND_MUJOCO,
    LIDAR_BACKEND_DDS,
)

LIDAR_PORTS = ("scan", "raw_scan", "imu", "alive")
