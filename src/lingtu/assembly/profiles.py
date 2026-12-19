"""Loader for persistent startup hardware Profiles and online Mode declarations."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

from runtime.yaml_helpers import load_yaml

_SYSTEM_CONFIG_ROOT = Path(__file__).resolve().parents[3] / "config" / "system"
_MODE_CACHE: dict[Path, tuple[tuple[int, int], ModeSpec]] = {}
_PROFILE_CACHE: dict[tuple[str, Path], tuple[tuple[tuple[str, int, int], ...], ProfileSpec]] = {}


def _file_sig(path: Path) -> tuple[int, int]:
    st = path.stat()
    return (st.st_mtime_ns, st.st_size)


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
    slam_mode_with_map: str | None = None
    map_save_allowed_with_map: bool | None = None


def load_profile(name: str, *, config_root: Path = _SYSTEM_CONFIG_ROOT) -> ProfileSpec:
    clean = str(name or "standard").strip().lower()
    profiles_dir = config_root / "profiles"
    cache_key = (clean, profiles_dir)
    cached = _PROFILE_CACHE.get(cache_key)
    if cached is not None:
        sig, spec = cached
        try:
            if all(_file_sig(Path(p)) == (mtime, size) for p, mtime, size in sig):
                return spec
        except OSError:
            pass
    paths: list[Path] = []
    raw = _load_profile_chain(clean, profiles_dir, seen=set(), paths=paths)
    spec = ProfileSpec(
        name=str(raw["name"]),
        summary=str(raw.get("summary") or ""),
        default_mode=str(raw.get("default_mode") or "teleop_avoid"),
        gateway_port=int(raw.get("gateway_port") or 5050),
        processes=tuple(raw["processes"]),
        optional_processes=tuple(raw["optional_processes"]),
        topics=tuple(raw["topics"]),
        capabilities=tuple(raw["capabilities"]),
    )
    try:
        sig = tuple((str(p), *_file_sig(p)) for p in paths)
        _PROFILE_CACHE[cache_key] = (sig, spec)
    except OSError:
        pass
    return spec


def load_mode(name: str, *, config_root: Path = _SYSTEM_CONFIG_ROOT) -> ModeSpec:
    clean = str(name or "").strip().lower()
    path = config_root / "modes" / f"{clean}.yaml"
    try:
        sig = _file_sig(path)
    except OSError as exc:
        raise ValueError(f"unknown runtime mode: {name!r}") from exc
    cached = _MODE_CACHE.get(path)
    if cached is not None and cached[0] == sig:
        return cached[1]
    data = load_yaml(path)
    map_save_raw = data.get("map_save_allowed", data.get("map_save_allowed_live", False))
    slam_with_map = data.get("slam_mode_with_map")
    map_save_with_map = data.get("map_save_allowed_with_map")
    spec = ModeSpec(
        name=str(data["name"]),
        summary=str(data.get("summary") or ""),
        session_mode=str(data["session_mode"]),
        slam_mode=str(data["slam_mode"]),
        nav_control_mode=str(data.get("control_mode") or data.get("nav_control_mode") or "teleop_avoid"),
        teleop_local_planner=bool(data.get("teleop_local_planner", True)),
        requires_map=bool(data.get("requires_map", False)),
        map_save_allowed=bool(map_save_raw),
        slam_mode_with_map=str(slam_with_map) if slam_with_map is not None else None,
        map_save_allowed_with_map=bool(map_save_with_map) if map_save_with_map is not None else None,
    )
    _MODE_CACHE[path] = (sig, spec)
    return spec


def _load_profile_chain(
    name: str,
    profiles_dir: Path,
    *,
    seen: set[str],
    paths: list[Path] | None = None,
) -> dict[str, Any]:
    if name in seen:
        raise ValueError(f"cyclic profile inheritance involving {name!r}")
    seen.add(name)
    path = profiles_dir / f"{name}.yaml"
    if not path.is_file():
        raise ValueError(f"unknown hardware profile: {name!r}")
    if paths is not None:
        paths.append(path)
    data = dict(load_yaml(path))
    host = dict(data.get("host") or {})
    if data.get("extends"):
        base = _load_profile_chain(
            str(data["extends"]).strip().lower(), profiles_dir, seen=seen, paths=paths
        )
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
        "default_mode": str(data.get("default_mode") or "teleop_avoid"),
        "gateway_port": int(data.get("gateway_port") or 5050),
        "processes": processes,
        "optional_processes": optional,
        "topics": topics,
        "capabilities": caps,
    }
