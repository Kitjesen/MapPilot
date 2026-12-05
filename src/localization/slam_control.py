"""Shared native client lookup, action normalization, and fallback discovery for SLAM control."""

from __future__ import annotations

import json
import os
import platform
import shutil
from pathlib import Path
from typing import Any

_ACTION_ALIASES = {
    "load": "load_map",
    "load-map": "load_map",
    "relocalize-saved-map": "relocalize",
    "relocalize_saved_map": "relocalize",
    "global-relocalize": "global_relocalize",
    "global_relocalize": "global_relocalize",
    "status": "query_status",
    "query-status": "query_status",
    "query_status": "query_status",
    "track-against-map": "track_against_map",
    "track_against_map": "track_against_map",
}


def normalize_slam_action(action: str) -> str:
    """Normalize CLI-style SLAM subcommands to slamd wire action names."""
    raw = str(action or "").strip()
    if raw in _ACTION_ALIASES:
        return _ACTION_ALIASES[raw]
    return raw.replace("-", "_")


def native_slam_client(client: Any | None = None) -> Any | None:
    """Return an injected or process-wide native nav_client session when configured."""
    if client is not None:
        return client
    from nav.adapters.native.abi import get_native_command_session

    return get_native_command_session(required=False)


def explicit_slam_control_binary(binary: str | None = None) -> str | None:
    """Return an explicitly configured slamctl binary override, or None."""
    if binary is not None:
        cleaned = str(binary).strip()
        return cleaned or None
    explicit = os.environ.get("LINGTU_SLAM_CONTROL", "").strip()
    return explicit or None


def slam_control_binary() -> str:
    """Return the configured native SLAM control executable."""
    explicit = explicit_slam_control_binary()
    if explicit:
        return explicit

    repo_root = Path(__file__).resolve().parents[2]
    windows = platform.system() == "Windows"
    if windows:
        candidates = (
            repo_root / "build" / "slam-core-windows-x64" / "stage" / "bin" / "slamctl.exe",
            repo_root / "build" / "slam-core-windows-x64" / "Release" / "slamctl.exe",
        )
    else:
        candidates = (
            repo_root / "build" / "slam_core" / "slamctl",
            Path("/opt/lingtu/current/bin/slamctl"),
        )
    for candidate in candidates:
        if candidate.exists():
            return str(candidate)

    resolved = shutil.which("slamctl.exe" if windows else "slamctl")
    if resolved:
        return resolved
    raise FileNotFoundError(
        "native SLAM control binary not found; build lingtu_slam_rt (scripts/build/build_slam_core.sh) "
        "with LINGTU_SLAM_BUILD_DDS_RUNTIME=ON or set LINGTU_SLAM_CONTROL"
    )


def last_json_object(text: str) -> dict[str, Any]:
    """Return the last JSON object emitted by a line-oriented control tool."""
    for line in reversed([item.strip() for item in text.splitlines()]):
        if not line:
            continue
        try:
            value = json.loads(line)
        except json.JSONDecodeError:
            continue
        if isinstance(value, dict):
            return value
    return {}
