"""Loader for persistent startup hardware Profiles and online Mode declarations."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

from runtime.yaml_helpers import load_yaml

_SYSTEM_CONFIG_ROOT = Path(__file__).resolve().parents[3] / "config" / "system"


@dataclass(frozen=True)
class ProfileSpec:
    name: str
    summary: str
    default_mode: str
    gateway_port: int
    processes: tuple[str, ...]
    optional_processes: tuple[str, ...]
    topics: tuple[str, ...]
    capabilities: tuple[str, ...]


@dataclass(frozen=True)
class ModeSpec:
    name: str
    summary: str
    session_mode: str
    slam_mode: str
    nav_control_mode: str
    teleop_local_planner: bool
    requires_map: bool
    map_save_allowed: bool


def load_profile(name: str, *, config_root: Path = _SYSTEM_CONFIG_ROOT) -> ProfileSpec:
    clean = str(name or "standard").strip().lower()
    raw = _load_profile_chain(clean, config_root / "profiles", seen=set())
    return ProfileSpec(
        name=str(raw["name"]),
        summary=str(raw.get("summary") or ""),
        default_mode=raw["default_mode"],
        gateway_port=int(raw.get("gateway_port") or 5050),
        processes=tuple(raw["processes"]),
        optional_processes=tuple(raw["optional_processes"]),
        topics=tuple(raw["topics"]),
        capabilities=tuple(raw["capabilities"]),
    )


def load_mode(name: str, *, config_root: Path = _SYSTEM_CONFIG_ROOT) -> ModeSpec:
    clean = str(name or "").strip().lower()
    path = config_root / "modes" / f"{clean}.yaml"
    if not path.is_file():
        raise ValueError(f"unknown runtime mode: {name!r}")
    data = load_yaml(path)
    control_mode = str(data.get("control_mode") or data.get("nav_control_mode") or "teleop")
    return ModeSpec(
        name=str(data["name"]),
        summary=str(data.get("summary") or ""),
        session_mode=str(data["session_mode"]),
        slam_mode=str(data["slam_mode"]),
        nav_control_mode=control_mode,
        teleop_local_planner=bool(data.get("teleop_local_planner", control_mode != "teleop")),
        requires_map=bool(data.get("requires_map", False)),
        map_save_allowed=bool(data.get("map_save_allowed", False)),
    )


def _load_profile_chain(name: str, profiles_dir: Path, *, seen: set[str]) -> dict[str, Any]:
    if name in seen:
        raise ValueError(f"cyclic profile inheritance involving {name!r}")
    seen.add(name)
    path = profiles_dir / f"{name}.yaml"
    if not path.is_file():
        raise ValueError(f"unknown hardware profile: {name!r}")
    data = dict(load_yaml(path))
    host = dict(data.get("host") or {})
    if data.get("extends"):
        base = _load_profile_chain(str(data["extends"]).strip().lower(), profiles_dir, seen=seen)
        processes = list(dict.fromkeys([*base["processes"], *list(data.get("processes_add") or ())]))
        optional = list(dict.fromkeys([*base["optional_processes"], *list(data.get("optional_processes_add") or ())]))
        topics = list(dict.fromkeys([*base["topics"], *list(data.get("topics_add") or ())]))
        caps = list(dict.fromkeys([*base["capabilities"], *list(data.get("capabilities_add") or ()), *list(host.get("capabilities_add") or ())]))
    else:
        processes = list(dict.fromkeys(data.get("processes") or ()))
        optional = list(dict.fromkeys(data.get("optional_processes") or ()))
        topics = list(dict.fromkeys(data.get("topics") or ()))
        caps = list(dict.fromkeys(host.get("capabilities") or ()))
    return {
        "name": str(data.get("name") or name),
        "summary": str(data.get("summary") or ""),
        "default_mode": str(data.get("default_mode") or "teleop"),
        "gateway_port": int(data.get("gateway_port") or 5050),
        "processes": processes,
        "optional_processes": optional,
        "topics": topics,
        "capabilities": caps,
    }
