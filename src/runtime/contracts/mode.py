"""Online mode-control contracts, status path resolvers, and provider lookup."""

from __future__ import annotations

import json
import os
from collections.abc import Mapping
from pathlib import Path
from typing import Any

from runtime.plugin_seed import seed_registered_plugins
from runtime.registry import get as get_registered_plugin

MODES: tuple[str, ...] = ("teleop", "teleop_avoid", "map", "nav", "explore")
DEFAULT_MODE = "teleop_avoid"
PROFILES: tuple[str, ...] = ("standard", "camera", "semantic")
DEFAULT_PROFILE = "standard"
DESIRED_STATE_SCHEMA = "lingtu.desired_state.v1"


class ModeSwitchError(RuntimeError):
    """Structured failure raised when an online mode transition is rejected or fails."""

    def __init__(
        self,
        code: str,
        message: str,
        *,
        status_code: int = 409,
        detail: dict[str, Any] | None = None,
    ) -> None:
        super().__init__(message)
        self.code = code
        self.message = message
        self.status_code = int(status_code)
        self.detail = dict(detail or {})

    def to_dict(self) -> dict[str, Any]:
        payload: dict[str, Any] = {"ok": False, "error": self.code, "message": self.message}
        if self.detail:
            payload["detail"] = self.detail
        return payload


def explore_snapshot_active(snapshot: Mapping[str, Any]) -> bool:
    """Return True when an explore status snapshot indicates an active run."""

    if snapshot.get("active") is True or snapshot.get("paused") is True:
        return True
    if snapshot.get("pending_goal") is not None or snapshot.get("pending_segment") is not None:
        return True
    state = str(snapshot.get("state") or "").strip().lower()
    return state not in {"", "idle", "completed", "cancelled", "failed", "stopped"}


def resolve_slam_status_path(
    *,
    env: str | None = None,
    environment: Mapping[str, str] | None = None,
) -> Path:
    """Resolve slamd's status JSON path matching slamd_runtime.rs."""

    mapping = environment if environment is not None else os.environ
    for key in ("LINGTU_SLAM_STATUS_FILE", "LINGTU_SLAM_STATUS_JSON"):
        configured = str(mapping.get(key) or "").strip()
        if configured:
            return Path(configured).expanduser()
    runtime_env = str(env or mapping.get("LINGTU_ENV") or "").strip().lower()
    if runtime_env == "sim":
        session_root = str(mapping.get("LINGTU_SESSION_ROOT") or "").strip()
        if session_root:
            return Path(session_root).expanduser() / "slam.status.json"
    return Path("/tmp/lingtu_slam_status.json")


def resolve_nav_status_path(
    *,
    env: str | None = None,
    environment: Mapping[str, str] | None = None,
) -> Path:
    """Resolve navd's status JSON path matching native_status.py."""

    mapping = environment if environment is not None else os.environ
    configured = str(mapping.get("LINGTU_NAV_STATUS_FILE") or "").strip()
    if configured:
        return Path(configured).expanduser()
    runtime_env = str(env or mapping.get("LINGTU_ENV") or "").strip().lower()
    if runtime_env == "sim":
        session_root = str(mapping.get("LINGTU_SESSION_ROOT") or "").strip()
        if session_root:
            return Path(session_root).expanduser() / "nav.status.json"
    return Path("/dev/shm/lingtu/nav_endpoint_status.json")


def resolve_explore_status_path(
    environment: Mapping[str, str] | None = None,
    *,
    env: str | None = None,
) -> Path:
    """Resolve lingtu_explore_dds status path matching lingtu_explore_dds.rs."""

    mapping = environment if environment is not None else os.environ
    configured = str(mapping.get("LINGTU_EXPLORE_STATUS_FILE") or "").strip()
    if configured:
        return Path(configured).expanduser()
    runtime_env = str(env or mapping.get("LINGTU_ENV") or "").strip().lower()
    if runtime_env == "sim":
        session_root = str(mapping.get("LINGTU_SESSION_ROOT") or "").strip()
        if session_root:
            return Path(session_root).expanduser() / "explore.status.json"
    return Path("/dev/shm/lingtu/explore_status.json")


def resolve_desired_state_path(
    *,
    env: str | None = None,
    environment: Mapping[str, str] | None = None,
) -> Path | None:
    """Resolve persisted desired-state path without touching host /run in unit tests."""

    mapping = environment if environment is not None else os.environ
    configured = str(mapping.get("LINGTU_DESIRED_STATE_FILE") or "").strip()
    if configured:
        return Path(configured).expanduser()
    session_root = str(mapping.get("LINGTU_SESSION_ROOT") or "").strip()
    if session_root:
        return Path(session_root).expanduser() / "desired_state.json"
    runtime_env = str(env or mapping.get("LINGTU_ENV") or "").strip().lower()
    if runtime_env == "real":
        run_dir = Path("/run/lingtu")
        if run_dir.is_dir() and os.access(run_dir, os.W_OK):
            return run_dir / "desired_state.json"
    return None


def load_desired_state(path: Path) -> dict[str, Any] | None:
    """Load persisted desired_state.json when schema and mode are valid."""

    try:
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError, json.JSONDecodeError):
        return None
    if not isinstance(payload, Mapping):
        return None
    if payload.get("schema_version") != DESIRED_STATE_SCHEMA:
        return None
    mode = str(payload.get("mode") or "").strip().lower()
    if mode not in MODES:
        return None
    return dict(payload)


def get_mode_control_provider() -> Any:
    """Resolve the registered mode-control provider without importing L6 directly."""

    try:
        return get_registered_plugin("mode_control", "lingtu")
    except KeyError:
        seed_registered_plugins(groups=("gateway",), reload_loaded=False)
    try:
        return get_registered_plugin("mode_control", "lingtu")
    except KeyError as exc:
        raise RuntimeError(
            "mode_control/lingtu provider is not registered; initialize the Host "
            "via lingtu.real.host, lingtu.sim.host, or lingtu.assembly.host.stacks.gateway"
        ) from exc


def get_product_graph_provider() -> Any:
    """Resolve the registered Runtime Graph provider without importing L6 directly."""

    try:
        return get_registered_plugin("product_graph", "lingtu")
    except KeyError:
        seed_registered_plugins(groups=("gateway",), reload_loaded=False)
    try:
        return get_registered_plugin("product_graph", "lingtu")
    except KeyError as exc:
        raise RuntimeError(
            "product_graph/lingtu provider is not registered; initialize the Host "
            "via lingtu.real.host, lingtu.sim.host, or lingtu.assembly.host.stacks.gateway"
        ) from exc


__all__ = [
    "DEFAULT_MODE",
    "DEFAULT_PROFILE",
    "DESIRED_STATE_SCHEMA",
    "MODES",
    "PROFILES",
    "ModeSwitchError",
    "explore_snapshot_active",
    "get_mode_control_provider",
    "get_product_graph_provider",
    "load_desired_state",
    "resolve_desired_state_path",
    "resolve_explore_status_path",
    "resolve_nav_status_path",
    "resolve_slam_status_path",
]
