"""Real service installation and readiness metadata.

Product roles and their systemd targets come from the real environment declaration.
ProductControl owns process selection and lifecycle.
"""

from __future__ import annotations

import sys
from collections.abc import Mapping
from dataclasses import dataclass, replace
from functools import lru_cache
from pathlib import Path
from typing import Any

from message.topics import TOPICS, dds_topic_name
from runtime import yaml_helpers

_REAL_ENV_PATH = Path(__file__).resolve().parents[3] / "config" / "system" / "envs" / "real.yaml"

_CAMERA_CAPTURE_BINARIES: dict[str, tuple[str, str, str]] = {
    "orbbec_native": (
        "orbbec_capture",
        "LINGTU_ORBBEC_CAPTURE_BIN",
        "/opt/lingtu/current/bin/orbbec_capture",
    ),
    "realsense_native": (
        "realsense_capture",
        "LINGTU_REALSENSE_CAPTURE_BIN",
        "/opt/lingtu/current/bin/realsense_capture",
    ),
}


def _dds(*topics: str) -> tuple[str, ...]:
    return tuple(dds_topic_name(topic) for topic in topics)


@dataclass(frozen=True)
class ServiceSpec:
    name: str
    role: str
    units: tuple[str, ...]
    group: str
    retired_units: tuple[str, ...] = ()
    start_units: tuple[str, ...] | None = None
    product_default: bool = False
    experimental: bool = False
    optional: bool = False
    checks: tuple[str, ...] = ("systemd",)
    topics: tuple[str, ...] = ()
    dds_topics: tuple[str, ...] | None = None
    shm_topics: tuple[str, ...] = ()
    shm_channel_env: tuple[str, ...] = ()
    files: tuple[str, ...] = ()
    status_max_age_s: float | None = None
    binaries: tuple[tuple[str, str, str], ...] = ()
    description: str = ""

    def __post_init__(self) -> None:
        if self.start_units is None:
            object.__setattr__(self, "start_units", self.units)
        if self.dds_topics is None:
            object.__setattr__(self, "dds_topics", _dds(*self.topics))

    def shm_channels(self, environment: Mapping[str, str]) -> list[str]:
        return [environment[key] for key in self.shm_channel_env if key in environment]

    def metadata(self, environment: Mapping[str, str]) -> dict[str, Any]:
        return {
            "role": self.role,
            "group": self.group,
            "retired_units": list(self.retired_units),
            "product_default": self.product_default,
            "experimental": self.experimental,
            "optional": self.optional,
            "checks": list(self.checks),
            "topics": list(self.topics),
            "dds_topics": list(self.dds_topics),
            "shm_topics": list(self.shm_topics),
            "shm_channels": self.shm_channels(environment),
            "files": list(self.files),
            "status_max_age_s": self.status_max_age_s,
            "binaries": [{"name": name, "env": env, "path": path} for name, env, path in self.binaries],
            "description": self.description,
        }


GROUP_ORDER: dict[str, tuple[str, ...]] = {
    "native_dds": (
        "lidar",
        "slam",
        "maps",
        "traversability",
        "nav",
        "driver",
        "explore",
    ),
    "host": ("gateway", "lingtu"),
    "hardware": ("camera", "video", "surface", "gnss", "brainstem"),
}

RUNTIME_INSTALL_ORDER: tuple[str, ...] = (
    "lidar",
    "camera",
    "video",
    "surface",
    "slam",
    "maps",
    "traversability",
    "nav",
    "driver",
    "explore",
    "lingtu",
)

INSTALL_MODE_ALIASES: dict[str, str] = {
    "host": "lingtu",
}

RUNTIME_MODE_ALIASES: frozenset[str] = frozenset({"field-cpp"})


@lru_cache(maxsize=1)
def _real_units() -> dict[str, tuple[str, ...]]:
    return {
        name: (process["target"],)
        for name, process in yaml_helpers.load_yaml(_REAL_ENV_PATH)["processes"].items()
    }


@lru_cache(maxsize=1)
def _catalog() -> tuple[ServiceSpec, ...]:
    units = _real_units()
    lingtu_spec = ServiceSpec(
        name="lingtu",
        role="orchestrator_runtime",
        units=units["host"],
        group="host",
        retired_units=("lingtu.service", "lt-control.service"),
        product_default=True,
        checks=("systemd", "http"),
        description="LingTu persistent Python runtime service.",
    )
    gateway_spec = replace(
        lingtu_spec,
        name="gateway",
        role="interface_runtime",
        description="LingTu persistent Python runtime and Gateway process (port 5050).",
    )
    return (
        ServiceSpec(
            name="lidar",
            role="sensor_input",
            units=units["lidar"],
            group="native_dds",
            retired_units=(
                "lingtu-livox-dds.service",
                "robot-lidar.service",
                "lidar.service",
            ),
            product_default=True,
            checks=("systemd", "native_binary", "dds"),
            topics=(TOPICS.lidar_scan, TOPICS.imu),
            binaries=(
                ("livox_dds", "LINGTU_LIVOX_BIN", "/opt/lingtu/current/bin/livox_sdk2_stream"),
            ),
            description="Native Livox DDS LiDAR input.",
        ),
        ServiceSpec(
            name="driver",
            role="motion_output",
            units=units["driver"],
            group="native_dds",
            retired_units=("lingtu-driver.service",),
            product_default=True,
            checks=("systemd", "native_binary", "status_file"),
            topics=(TOPICS.cmd_vel, "/driver/control_state"),
            dds_topics=(_dds(TOPICS.cmd_vel)[0], "rt/driver/control_state"),
            files=("/dev/shm/lingtu/driver_status.json",),
            status_max_age_s=3.0,
            binaries=(
                ("driver", "LINGTU_DRIVER_BIN", "/opt/lingtu/current/bin/lingtu_driver"),
            ),
            description="Native DDS motion driver using the RobotConfig-selected backend.",
        ),
        ServiceSpec(
            name="camera",
            role="sensor_input",
            units=units["camera"],
            group="hardware",
            retired_units=("lingtu-camera-dds.service",),
            optional=True,
            checks=("systemd", "native_binary", "dds", "status_file"),
            topics=(TOPICS.camera_info,),
            shm_topics=(TOPICS.camera_color, TOPICS.camera_depth, TOPICS.camera_info),
            shm_channel_env=(
                "LINGTU_CAMERA_COLOR_SHM",
                "LINGTU_CAMERA_DEPTH_SHM",
                "LINGTU_CAMERA_INFO_SHM",
            ),
            files=("/dev/shm/lingtu/camera_status.json",),
            binaries=(
                ("camera_dds", "LINGTU_CAMERA_DDS_BIN", "/opt/lingtu/current/bin/lingtu_camera_dds"),
                _CAMERA_CAPTURE_BINARIES["orbbec_native"],
            ),
            description="Optional native camera service using SHM for frames and DDS for camera metadata.",
        ),
        ServiceSpec(
            name="video",
            role="operator_video",
            units=units["video"],
            group="hardware",
            optional=True,
            checks=("systemd", "native_binary", "status_file", "whep"),
            shm_topics=(TOPICS.camera_color,),
            shm_channel_env=("LINGTU_VIDEO_COLOR_SHM",),
            files=("/dev/shm/lingtu/video_status.json",),
            status_max_age_s=3.0,
            binaries=(
                ("camera_webrtc", "LINGTU_VIDEO_BIN", "/opt/lingtu/current/bin/lingtu_camera_webrtc"),
            ),
            description="Optional native WebRTC preview consuming the existing color SHM.",
        ),
        ServiceSpec(
            name="surface",
            role="surface_semantics",
            units=units["surface"],
            group="hardware",
            optional=True,
            checks=("systemd", "native_binary", "status_file"),
            files=("/dev/shm/lingtu/surface_status.json",),
            status_max_age_s=5.0,
            binaries=(
                ("surfaced", "LINGTU_SURFACE_BIN", "/opt/lingtu/current/bin/surfaced"),
            ),
            description="Optional pure-Rust surface semantics perception daemon.",
        ),
        ServiceSpec(
            name="brainstem",
            role="hardware_bridge",
            units=("robot-brainstem.service", "brainstem.service", "brainstem"),
            start_units=(),
            group="hardware",
            description="Thunder brainstem bridge.",
        ),
        ServiceSpec(
            name="gnss",
            role="sensor_input",
            units=("lt-gnss.service",),
            group="hardware",
            retired_units=("lingtu-gnss-dds.service",),
            optional=True,
            checks=("systemd", "native_binary", "dds", "status_file"),
            topics=(TOPICS.gnss_fix, TOPICS.gnss_status),
            files=("/dev/shm/lingtu/gnss_status.json",),
            binaries=(
                ("gnss_dds", "LINGTU_GNSS_DDS_BIN", "/opt/lingtu/current/bin/lingtu_gnss_dds"),
            ),
            description="Optional native WTRTK-980 GNSS stream service.",
        ),
        ServiceSpec(
            name="nav",
            role="navigation_runtime",
            units=units["nav"],
            group="native_dds",
            retired_units=(
                "lingtu-nav-dds.service",
                "nav-dds.service",
                "nav.service",
            ),
            product_default=True,
            checks=("systemd", "native_binary", "status_file"),
            files=("/dev/shm/lingtu/nav_endpoint_status.json",),
            binaries=(
                ("nav_dds", "LINGTU_NAV_DDS_BIN", "/opt/lingtu/current/bin/navd"),
            ),
            description="Native DDS navigation runtime.",
        ),
        ServiceSpec(
            name="traversability",
            role="terrain_runtime",
            units=units["traversability"],
            group="native_dds",
            retired_units=(
                "lingtu-traversability-dds.service",
                "traversability-dds.service",
                "traversability.service",
            ),
            product_default=True,
            checks=("systemd", "native_binary", "dds", "status_file"),
            topics=(TOPICS.traversability,),
            files=("/dev/shm/lingtu/traversability_status.json",),
            binaries=(
                (
                    "traversability_dds",
                    "LINGTU_TRAVERSABILITY_DDS_BIN",
                    "/opt/lingtu/current/bin/lingtu_traversability_dds",
                ),
            ),
            description="Native DDS traversability producer.",
        ),
        ServiceSpec(
            name="explore",
            role="exploration_runtime",
            units=units["explore"],
            group="native_dds",
            retired_units=(
                "lingtu-explore-dds.service",
                "explore-dds.service",
                "explore.service",
            ),
            optional=True,
            checks=("systemd", "native_binary", "dds", "status_file"),
            topics=(
                TOPICS.odometry,
                TOPICS.exploration_snapshot,
                TOPICS.exploration_command,
                TOPICS.exploration_ack,
                TOPICS.nav_command_request,
                TOPICS.nav_command_ack,
                TOPICS.nav_goal_status,
                TOPICS.exploration_segment_request,
                TOPICS.exploration_segment_ack,
                TOPICS.exploration_segment_status,
            ),
            # Startup readiness observes only periodic inputs. Command/ack traffic begins
            # after START and must not create a circular launcher dependency.
            dds_topics=_dds(TOPICS.odometry, TOPICS.exploration_snapshot),
            files=("/dev/shm/lingtu/explore_status.json",),
            status_max_age_s=6.0,
            binaries=(
                ("explore_dds", "LINGTU_EXPLORE_DDS_BIN", "/opt/lingtu/current/bin/lingtu_explore_dds"),
            ),
            description=(
                "Native hierarchical exploration endpoint over identity-versioned "
                "rolling occupancy snapshots and typed navigation commands."
            ),
        ),
        gateway_spec,
        lingtu_spec,
        ServiceSpec(
            name="slam",
            role="localization_runtime",
            units=units["slam"],
            group="native_dds",
            retired_units=(
                "lingtu-slam-dds.service",
                "robot-localizer.service",
                "robot-fastlio2.service",
                "localization.service",
                "slam.service",
            ),
            product_default=True,
            checks=("systemd", "native_binary", "dds", "status_file"),
            topics=(
                TOPICS.odometry,
                TOPICS.map_cloud,
                TOPICS.localization_health,
            ),
            files=("/tmp/lingtu_slam_status.json",),
            binaries=(
                ("slam_dds", "LINGTU_SLAM_BIN", "/opt/lingtu/current/bin/slamd"),
            ),
            description="Native DDS SLAM/localization owner.",
        ),
        ServiceSpec(
            name="maps",
            role="maps_runtime",
            units=units["maps"],
            group="native_dds",
            retired_units=("mapd.service",),
            product_default=True,
            checks=("systemd", "native_binary", "dds", "status_file"),
            topics=(
                TOPICS.maps_state,
                TOPICS.maps_live_cloud,
                TOPICS.maps_voxel_cloud,
                TOPICS.maps_local_collision,
                TOPICS.maps_accumulated_cloud,
                TOPICS.maps_occupancy,
                TOPICS.maps_elevation,
                TOPICS.maps_esdf,
                TOPICS.maps_scene,
            ),
            files=("/dev/shm/lingtu/mapd_status.json",),
            status_max_age_s=3.0,
            binaries=(
                ("mapd", "LINGTU_MAPD_BIN", "/opt/lingtu/current/bin/mapd"),
            ),
            description="Native live maps, bounded scene, and map service runtime.",
        ),
    )


@lru_cache(maxsize=1)
def _specs_by_name() -> dict[str, ServiceSpec]:
    return {spec.name: spec for spec in _catalog()}


def service_spec(name: str, *, camera_driver: str = "orbbec_native") -> ServiceSpec | None:
    spec = _specs_by_name().get(INSTALL_MODE_ALIASES.get(name, name))
    if spec is None or spec.name != "camera":
        return spec
    capture = _CAMERA_CAPTURE_BINARIES.get(camera_driver)
    if capture is None:
        raise ValueError(f"unsupported camera driver in readiness: {camera_driver}")
    if camera_driver == "orbbec_native":
        return spec
    return replace(
        spec,
        binaries=tuple(capture if binary[0] == "orbbec_capture" else binary for binary in spec.binaries),
    )


def service_metadata(
    *, camera_driver: str = "orbbec_native", environment: Mapping[str, str] | None = None
) -> dict[str, dict[str, Any]]:
    environment = environment or {}
    return {
        spec.name: service_spec(spec.name, camera_driver=camera_driver).metadata(environment)
        for spec in _catalog()
    }


def service_install_unit(name: str) -> str:
    spec = service_spec(name)
    if spec is None or not spec.start_units:
        return ""
    return spec.start_units[0]


def install_services(mode: str = "field-cpp") -> tuple[str, ...]:
    """Logical service names to install for a product install mode."""
    mode = (mode or "field-cpp").strip()
    if mode in RUNTIME_MODE_ALIASES:
        return RUNTIME_INSTALL_ORDER
    spec = service_spec(mode)
    if spec is None or not spec.start_units:
        return ()
    return (spec.name,)


def runtime_services() -> tuple[str, ...]:
    """Logical short service names expected in the native field stack."""
    return RUNTIME_INSTALL_ORDER


def runtime_status_files() -> dict[str, str]:
    """Status files that prove product service readiness beyond systemd."""
    files: dict[str, str] = {}
    for name in runtime_services():
        spec = service_spec(name)
        if spec is None:
            continue
        for index, path in enumerate(spec.files):
            key = name if index == 0 else f"{name}_{index + 1}"
            files[key] = path
    return files


def runtime_native_binaries(*, camera_driver: str = "orbbec_native") -> dict[str, dict[str, str]]:
    """Native binaries that must exist for product field services."""
    binaries: dict[str, dict[str, str]] = {}
    for service in runtime_services():
        spec = service_spec(service, camera_driver=camera_driver)
        if spec is None:
            continue
        for name, env, path in spec.binaries:
            binaries[name] = {
                "service": service,
                "env": env,
                "path": path,
            }
    return binaries


def runtime_dds_topics() -> dict[str, dict[str, tuple[str, ...]]]:
    """DDS topic contracts expected from field product services."""
    topics: dict[str, dict[str, tuple[str, ...]]] = {}
    for name in runtime_services():
        spec = service_spec(name)
        if spec is None or not spec.dds_topics:
            continue
        topics[name] = {
            "topics": spec.topics,
            "dds_topics": spec.dds_topics,
        }
    return topics


def service_groups() -> dict[str, list[str]]:
    collected: dict[str, list[str]] = {group: [] for group in GROUP_ORDER}
    for spec in _catalog():
        collected.setdefault(spec.group, []).append(spec.name)
    return {
        group: [
            *(name for name in preferred_order if name in collected[group]),
            *(name for name in collected[group] if name not in preferred_order),
        ]
        for group, preferred_order in GROUP_ORDER.items()
    }


def slam_status_services() -> tuple[str, ...]:
    return (
        "lidar",
        "slam",
        "maps",
        "traversability",
        "nav",
        "explore",
    )


def _main(argv: list[str]) -> int:
    command = argv[1] if len(argv) > 1 else "install-services"
    mode = argv[2] if len(argv) > 2 else "field-cpp"
    if command == "install-services":
        items: tuple[str, ...] | list[str] = install_services(mode)
        if not items:
            return 2
    elif command == "install-modes":
        items = sorted(
            {spec.name for spec in _catalog() if spec.start_units}
            | set(INSTALL_MODE_ALIASES)
            | set(RUNTIME_MODE_ALIASES)
        )
    elif command == "install-unit":
        unit = service_install_unit(mode)
        if not unit:
            return 2
        items = (unit,)
    elif command == "retired-units":
        spec = service_spec(mode)
        if spec is None:
            return 2
        items = spec.retired_units
    else:
        return 2
    for item in items:
        print(item)
    return 0


if __name__ == "__main__":
    raise SystemExit(_main(sys.argv))
