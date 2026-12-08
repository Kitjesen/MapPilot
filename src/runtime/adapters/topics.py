"""Explicit native endpoint topic aliases normalized into the LingTu runtime contract."""

from dataclasses import dataclass

from message.topics import TOPICS


@dataclass(frozen=True)
class AdapterTopicAlias:
    """Native endpoint topic mapped into the LingTu runtime contract."""

    source: str
    target: str
    msg_format: str
    scope: str = "adapter_only"
    note: str = ""


ADAPTER_TOPIC_ALIASES = {
    "livox_driver": (
        AdapterTopicAlias(
            source="/livox/lidar",
            target=TOPICS.lidar_scan,
            msg_format="raw_livox_custom",
            note="Livox driver output normalized for LingTu SLAM input.",
        ),
        AdapterTopicAlias(
            source="/livox/imu",
            target=TOPICS.imu,
            msg_format="imu",
            note="Livox IMU output normalized for LingTu SLAM input.",
        ),
    ),
    "ltlio": (
        AdapterTopicAlias(
            source="/cloud_registered",
            target=TOPICS.registered_cloud,
            msg_format="registered_cloud",
            note="LTLIO current scan in body frame.",
        ),
        AdapterTopicAlias(
            source="/cloud_map",
            target=TOPICS.map_cloud,
            msg_format="map_cloud",
            note="LTLIO local/world map cloud.",
        ),
        AdapterTopicAlias(
            source="/Odometry",
            target=TOPICS.odometry,
            msg_format="odometry",
            note="LTLIO odometry normalized to odom->body.",
        ),
        AdapterTopicAlias(
            source="/imu/data",
            target=TOPICS.imu,
            msg_format="imu",
            note="Canonical IMU input for LTLIO launch/service paths.",
        ),
        AdapterTopicAlias(
            source="/lidar/scan",
            target=TOPICS.lidar_scan,
            msg_format="raw_livox_custom",
            note="Canonical LiDAR input for LTLIO launch/service paths.",
        ),
    ),
}


def adapter_aliases(surface: str) -> tuple[AdapterTopicAlias, ...]:
    """Return adapter-only native aliases for one endpoint surface."""

    try:
        return ADAPTER_TOPIC_ALIASES[surface]
    except KeyError as exc:
        available = ", ".join(sorted(ADAPTER_TOPIC_ALIASES))
        raise ValueError(f"unknown adapter alias surface {surface!r}; available: {available}") from exc
