"""Unified online mode controller for persistent real and sim stacks.

Hardware assembly (Profile) is launched once at startup and stays resident.
This module owns runtime transitions across the five operator modes:
  teleop | teleop_avoid (default) | map | nav | explore
"""

from __future__ import annotations

import json
import logging
import math
import os
import shutil
import subprocess
import threading
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any
from uuid import uuid4

from lingtu.switch_contracts import (
    MAP_ACTIVATION_TOKEN_SCHEMA,
    InitialPose,
    MapArtifactIdentity,
    MapIdentity,
    map_identity_from_native,
    occupancy_artifact,
    pointcloud_artifact,
)
from message.generated.enums import NavigationControlMode

logger = logging.getLogger(__name__)

MODES: tuple[str, ...] = ("teleop", "teleop_avoid", "map", "nav", "explore")
DEFAULT_MODE = "teleop_avoid"
PROFILES: tuple[str, ...] = ("standard", "camera", "semantic")
DEFAULT_PROFILE = "standard"

SESSION_MODE_FOR_MODE: Mapping[str, str] = {
    "teleop": "idle",
    "teleop_avoid": "idle",
    "map": "mapping",
    "nav": "navigating",
    "explore": "exploring",
}

SLAM_PROFILE_FOR_MODE: Mapping[str, str] = {
    "teleop": "odometry",
    "teleop_avoid": "odometry",
    "map": "mapping",
    "nav": "localization",
    "explore": "mapping",
}

_ACTIVE_RECORDING_STATES = frozenset({"preparing", "recording", "stopping"})
_TERMINAL_RECORDING_STATES = frozenset({"idle", "completed", "failed"})
_MAX_RECORDING_STATUS_BYTES = 5 * 1024 * 1024
_STOP_CONFIRMATION_TIMEOUT_S = 4.0
_STOP_STATUS_MAX_AGE_S = 1.0
_STOP_POLL_INTERVAL_S = 0.05
_RELOC_READY_STATES = frozenset({"completed", "localized"})
_RELOC_FAILED_STATES = frozenset({"failed", "ambiguous", "cancelled"})
# Seeded ICP rejection codes that precede slamd's automatic global BBS3D fallback.
_RELOC_TRANSIENT_SEED_REASONS: tuple[str, ...] = (
    "seed_quality_rejected",
    "seed_outside_search_window",
)
# Match global BBS3D relocalization budget (45 s) so slow global search does not strand navd HELD.
_RELOC_HOLD_TIMEOUT_S = 45.0
_RELOC_POLL_INTERVAL_S = 0.1
_RELOC_SETTLE_DELAY_S = 0.25
DESIRED_STATE_SCHEMA = "lingtu.desired_state.v1"
_RECONCILE_DEFAULT_INTERVAL_S = 1.5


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


@dataclass(frozen=True)
class ModeState:
    """Authoritative in-memory state of the persistent runtime stack."""

    mode: str = DEFAULT_MODE
    profile: str = DEFAULT_PROFILE
    env: str = "real"
    map_name: str | None = None
    map_identity: MapIdentity | None = None
    teleop_avoid: bool = True
    explore_route: str | None = None
    session_id: str = "persistent"
    switching: bool = False
    target_mode: str | None = None
    relocalization_pending: bool = False
    last_error: str | None = None
    updated_at: float = field(default_factory=time.time)

    @property
    def session_mode(self) -> str:
        return SESSION_MODE_FOR_MODE.get(self.mode, "idle")

    @property
    def slam_mode(self) -> str:
        if self.mode == "explore" and self.explore_route == "map":
            return "localization"
        if self.mode == "nav" and self.map_name is None:
            return "odometry"
        return SLAM_PROFILE_FOR_MODE.get(self.mode, "odometry")

    @property
    def control_mode(self) -> str:
        if self.mode in {"nav", "explore"}:
            return "autonomy"
        return "teleop_avoid" if self.teleop_avoid else "teleop"

    @property
    def map_save_allowed(self) -> bool:
        return self.mode == "map" or (self.mode == "explore" and self.explore_route == "live")

    def to_dict(self) -> dict[str, Any]:
        return {
            "mode": self.mode,
            "session_mode": self.session_mode,
            "control_mode": self.control_mode,
            "slam_mode": self.slam_mode,
            "profile": self.profile,
            "env": self.env,
            "active_map": self.map_name,
            "map_name": self.map_name,
            "map_identity": (
                {
                    "map_id": self.map_identity.map_id,
                    "content_epoch": self.map_identity.content_epoch,
                    "frame_id": self.map_identity.frame_id,
                }
                if self.map_identity is not None
                else None
            ),
            "teleop_avoid": self.teleop_avoid,
            "explore_route": self.explore_route,
            "map_save_allowed": self.map_save_allowed,
            "session_id": self.session_id,
            "switching": self.switching,
            "target_mode": self.target_mode,
            "relocalization_pending": self.relocalization_pending,
            "last_error": self.last_error,
            "updated_at": self.updated_at,
            "available_modes": list(MODES),
        }


def parse_initial_pose(value: Any) -> InitialPose | None:
    """Validate an optional (x, y, yaw) or (x, y, z, yaw) pose tuple/list/dict."""

    if value is None:
        return None
    if isinstance(value, Mapping):
        if not {"x", "y", "yaw"}.issubset(value):
            raise ModeSwitchError("invalid_initial_pose", "initial_pose mapping must contain x, y, and yaw", status_code=400)
        raw: tuple[Any, ...] = (
            (value["x"], value["y"], value["z"], value["yaw"])
            if value.get("z") is not None
            else (value["x"], value["y"], value["yaw"])
        )
    elif isinstance(value, (tuple, list)):
        raw = tuple(value)
    else:
        raise ModeSwitchError(
            "invalid_initial_pose",
            "initial_pose must be [x, y, yaw], [x, y, z, yaw], or {x, y, [z,] yaw}",
            status_code=400,
        )
    if len(raw) not in {3, 4}:
        raise ModeSwitchError("invalid_initial_pose", "initial_pose must have 3 (x, y, yaw) or 4 (x, y, z, yaw) numbers", status_code=400)
    parsed: list[float] = []
    for item in raw:
        if isinstance(item, bool):
            raise ModeSwitchError("invalid_initial_pose", "initial_pose components must be finite numbers", status_code=400)
        try:
            num = float(item)
        except (TypeError, ValueError) as exc:
            raise ModeSwitchError("invalid_initial_pose", "initial_pose components must be finite numbers", status_code=400) from exc
        if not math.isfinite(num):
            raise ModeSwitchError("invalid_initial_pose", "initial_pose components must be finite numbers", status_code=400)
        parsed.append(num)
    return (parsed[0], parsed[1], parsed[2]) if len(parsed) == 3 else (parsed[0], parsed[1], parsed[2], parsed[3])


def _normalize_mode_request(
    mode: str,
    *,
    map_name: str | None,
    initial_pose: Any,
    teleop_avoid: bool | None,
    allow_mapless: bool = False,
) -> tuple[str, str | None, InitialPose | None, bool, str | None]:
    clean_mode = str(mode or "").strip().lower()
    if clean_mode not in MODES:
        raise ModeSwitchError("invalid_mode", f"Unsupported mode {mode!r}; expected one of {', '.join(MODES)}", status_code=400)

    resolved_map = (str(map_name).strip() or None) if map_name is not None else None
    parsed_pose = parse_initial_pose(initial_pose)

    if clean_mode == "nav" and resolved_map is None and not allow_mapless:
        raise ModeSwitchError("map_name_required", "nav mode requires map_name", status_code=400)
    if clean_mode in {"teleop", "teleop_avoid"} and resolved_map is not None:
        raise ModeSwitchError("map_name_not_allowed", f"{clean_mode} mode does not accept map_name", status_code=400)
    if parsed_pose is not None and resolved_map is None:
        raise ModeSwitchError("initial_pose_requires_map", "initial_pose requires map_name", status_code=400)
    if teleop_avoid is not None and not isinstance(teleop_avoid, bool):
        raise ModeSwitchError("invalid_teleop_avoid", "teleop_avoid must be a boolean", status_code=400)

    if clean_mode == "teleop":
        if teleop_avoid is True:
            raise ModeSwitchError("conflicting_teleop_avoid", "Use mode='teleop_avoid' to enable obstacle-avoiding teleop", status_code=400)
        effective_avoid = False
    elif clean_mode == "teleop_avoid":
        if teleop_avoid is False:
            raise ModeSwitchError("conflicting_teleop_avoid", "Use mode='teleop' to disable obstacle-avoiding teleop", status_code=400)
        effective_avoid = True
    elif clean_mode == "map":
        effective_avoid = True if teleop_avoid is None else teleop_avoid
    else:
        effective_avoid = True

    explore_route = ("map" if resolved_map else "live") if clean_mode == "explore" else None
    return clean_mode, resolved_map, parsed_pose, effective_avoid, explore_route


def _nav_control_mode_enum(mode: str, teleop_avoid: bool) -> int:
    if mode in {"nav", "explore"}:
        return int(NavigationControlMode.AUTONOMY)
    return int(NavigationControlMode.TELEOP_AVOID if teleop_avoid else NavigationControlMode.TELEOP)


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


def monotonic_boottime_ns() -> int:
    """Host monotonic boottime in nanoseconds matching native status snapshots."""

    if hasattr(time, "CLOCK_BOOTTIME"):
        return time.clock_gettime_ns(time.CLOCK_BOOTTIME)
    if os.name == "nt":
        # Matches QueryPerformanceCounter used by native Rust now_boottime_ns().
        return time.perf_counter_ns()
    return time.monotonic_ns()


def _optional_int(value: Any) -> int | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, int):
        return value
    return None


def _optional_float(value: Any) -> float | None:
    if isinstance(value, bool):
        return None
    try:
        parsed = float(value)
    except (TypeError, ValueError):
        return None
    return parsed if math.isfinite(parsed) else None


def _read_slam_marker(path: Path) -> dict[str, Any] | None:
    try:
        stat = path.stat()
        payload = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError, json.JSONDecodeError):
        return None
    if not isinstance(payload, Mapping):
        return None
    reloc_state = str(payload.get("relocalization_state") or "").strip().lower()
    was_localized = (
        payload.get("mode") == "localization"
        and payload.get("map_loaded") is True
        and reloc_state in _RELOC_READY_STATES
    )
    return {
        "was_localized": was_localized,
        "source_epoch": _optional_int(payload.get("source_epoch")),
        "saved_map_revision": _optional_int(payload.get("saved_map_revision")),
        "map_frame_jump_sequence": _optional_int(payload.get("map_frame_jump_sequence")),
        "stamp_s": _optional_float(payload.get("stamp_s")),
        "mtime_ns": stat.st_mtime_ns,
    }


def _slam_status_advanced(
    pre_marker: Mapping[str, Any] | None,
    current: Mapping[str, Any],
    cur_mtime_ns: int,
) -> bool:
    """Confirm localization status reflects the new map instead of a stale pre-switch map."""

    if pre_marker is None or not pre_marker.get("was_localized"):
        return True
    pre_rev = pre_marker.get("saved_map_revision")
    cur_rev = _optional_int(current.get("saved_map_revision"))
    pre_epoch = pre_marker.get("source_epoch")
    cur_epoch = _optional_int(current.get("source_epoch"))
    pre_jump = pre_marker.get("map_frame_jump_sequence")
    cur_jump = _optional_int(current.get("map_frame_jump_sequence"))

    has_version = False
    if pre_rev is not None and cur_rev is not None:
        has_version = True
        if cur_rev > pre_rev:
            return True
    if pre_epoch is not None and cur_epoch is not None:
        has_version = True
        if cur_epoch > pre_epoch:
            return True
    if pre_jump is not None and cur_jump is not None:
        if cur_jump > pre_jump:
            return True
    if has_version:
        return False
    pre_stamp = pre_marker.get("stamp_s")
    cur_stamp = _optional_float(current.get("stamp_s"))
    if pre_stamp is not None and cur_stamp is not None and cur_stamp > pre_stamp:
        return True
    return cur_mtime_ns > int(pre_marker.get("mtime_ns") or 0)


def _explore_snapshot_active(snapshot: Mapping[str, Any]) -> bool:
    if snapshot.get("active") is True or snapshot.get("paused") is True:
        return True
    if snapshot.get("pending_goal") is not None or snapshot.get("pending_segment") is not None:
        return True
    state = str(snapshot.get("state") or "").strip().lower()
    return state not in {"", "idle", "completed", "cancelled", "failed", "stopped"}


def stop_native_exploration(
    nav: Any,
    reason: str,
    *,
    env: str | None = None,
    environment: Mapping[str, str] | None = None,
    default_session_id: str = "persistent",
) -> bool:
    """Stop active lingtu_explore_dds using the run identity from its status snapshot."""

    status_path = resolve_explore_status_path(environment, env=env)
    try:
        snapshot = json.loads(status_path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        return False
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        raise ModeSwitchError(
            "explore_stop_failed",
            f"Failed to read native exploration status before mode switch: {exc}",
            status_code=503,
        ) from exc
    if not isinstance(snapshot, Mapping) or not _explore_snapshot_active(snapshot):
        return False
    stop_fn = getattr(nav, "stop_exploration", None) if nav is not None else None
    if not callable(stop_fn):
        raise ModeSwitchError(
            "explore_stop_failed",
            "Active exploration cannot be stopped: stop_exploration command is unavailable",
            status_code=503,
        )
    run_id = str(snapshot.get("exploration_run_id") or "").strip()
    session_id = str(snapshot.get("product_session_id") or default_session_id).strip()
    if not run_id or not session_id:
        raise ModeSwitchError(
            "explore_stop_failed",
            "Active exploration cannot be stopped: exploration run identity is missing",
            status_code=409,
        )
    RuntimeModeController._call_native_receipt(
        lambda: stop_fn(run_id, session_id, reason=reason),
        fail_code="explore_stop_failed",
        reject_code="explore_stop_rejected",
        label="lingtu_explore_dds stop",
    )
    return True


class RuntimeModeController:
    """Serialize online mode transitions across mapd, slamd, navd, and explore."""

    def __init__(
        self,
        *,
        env: str = "real",
        profile: str = DEFAULT_PROFILE,
        session_id: str = "persistent",
        initial_mode: str = DEFAULT_MODE,
        initial_map_name: str | None = None,
        initial_teleop_avoid: bool | None = None,
        nav_commands: Any | None = None,
        nav_commands_provider: Callable[[], Any | None] | None = None,
        map_activator: Callable[[str, str | None, float], Mapping[str, Any]] | None = None,
        map_validator: Callable[[str, bool], None] | None = None,
        map_save_check: Callable[[], None] | None = None,
        recording_check: Callable[[], None] | None = None,
        estop_check: Callable[[], bool] | None = None,
        explore_stop: Callable[[str], None] | None = None,
        visual_servo_stop: Callable[[str], None] | None = None,
        on_mode_changed: Callable[[ModeState], None] | None = None,
        on_map_cleared: Callable[[str], None] | None = None,
        environment: Mapping[str, str] | None = None,
        runner: Callable[..., Any] = subprocess.run,
        wall_clock: Callable[[], float] = time.time,
        boottime_clock: Callable[[], int] = monotonic_boottime_ns,
        desired_state_path: Path | str | None = None,
    ) -> None:
        clean_env = str(env or "real").strip().lower()
        if clean_env not in {"real", "sim"}:
            raise ValueError(f"env must be 'real' or 'sim', got {env!r}")
        clean_profile = str(profile or DEFAULT_PROFILE).strip().lower()
        if clean_profile not in PROFILES:
            raise ValueError(f"profile must be one of {PROFILES}, got {profile!r}")
        clean_initial = str(initial_mode or DEFAULT_MODE).strip().lower()
        if clean_initial not in MODES:
            raise ValueError(f"initial_mode must be one of {MODES}, got {initial_mode!r}")

        self._lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._hold_release_cancel: threading.Event | None = None
        self._state_dirty = False
        self._environment = environment if environment is not None else os.environ
        self._runner = runner
        self._wall_clock = wall_clock
        self._boottime_clock = boottime_clock
        self._nav_commands = nav_commands
        self._nav_commands_provider = nav_commands_provider
        self._map_activator = map_activator
        self._map_validator = map_validator
        self._map_save_check = map_save_check
        self._recording_check = recording_check
        self._estop_check = estop_check
        self._explore_stop = explore_stop
        self._visual_servo_stop = visual_servo_stop
        self._on_mode_changed = on_mode_changed
        self._on_map_cleared = on_map_cleared
        self._binary_cache: dict[tuple[str, str | None], Path | None] = {}
        self._controller_boot_id = f"mode-ctrl-{os.getpid()}-{self._boottime_clock()}"
        self._desired_state_path: Path | None = (
            Path(desired_state_path).expanduser()
            if desired_state_path is not None
            else resolve_desired_state_path(env=clean_env, environment=self._environment)
        )
        self._observed_nav_boot_id: str | None = None
        self._observed_slam_instance_id: str | None = None
        self._observed_explore_boot_id: str | None = None
        self._reconcile_count = 0
        self._last_reconcile_reason: str | None = None
        self._last_reconcile_at_s: float | None = None
        self._last_reconcile_error: str | None = None
        self._last_drifts: list[str] = []
        self._reconciler_stop: threading.Event | None = None
        self._reconciler_thread: threading.Thread | None = None
        clean_map = (str(initial_map_name).strip() or None) if initial_map_name is not None else None
        if clean_initial == "teleop":
            resolved_avoid = False
        elif clean_initial == "map" and initial_teleop_avoid is not None:
            resolved_avoid = bool(initial_teleop_avoid)
        else:
            resolved_avoid = True
        self._state = ModeState(
            mode=clean_initial,
            profile=clean_profile,
            env=clean_env,
            map_name=clean_map if clean_initial in {"nav", "explore", "map"} else None,
            teleop_avoid=resolved_avoid,
            explore_route=(("map" if clean_map else "live") if clean_initial == "explore" else None),
            session_id=str(session_id or "persistent").strip() or "persistent",
            updated_at=self._wall_clock(),
        )
        self._record_observed_identities()
        self._persist_desired_state(self._state)

    def current_mode(self) -> ModeState:
        with self._state_lock:
            return self._state

    def commands_available(self) -> bool:
        return (self._nav_commands or (self._nav_commands_provider() if self._nav_commands_provider else None)) is not None

    def switch_mode(
        self,
        mode: str,
        *,
        map_name: str | None = None,
        initial_pose: Any = None,
        teleop_avoid: bool | None = None,
        reset_map: bool = False,
        allow_mapless: bool = False,
        preserve_visual_servo: bool = False,
        preserve_odometry: bool = False,
        reason: str = "operator_switch",
        _confirm_stop_on_noop: bool = False,
    ) -> ModeState:
        """Execute one serialized online mode switch across native daemons."""

        target_mode, target_map, parsed_pose, effective_avoid, explore_route = _normalize_mode_request(
            mode,
            map_name=map_name,
            initial_pose=initial_pose,
            teleop_avoid=teleop_avoid,
            allow_mapless=allow_mapless,
        )
        clean_reason = str(reason or "operator_switch").strip() or "operator_switch"

        if not self._lock.acquire(blocking=False):
            raise ModeSwitchError("mode_switch_in_progress", "Another mode switch is already in progress", status_code=409)

        mutated_runtime = False
        try:
            current = self.current_mode()
            explore_running = self._native_explore_active()
            native_explore_active = target_mode != "explore" and explore_running
            # Preserve active SLAM state when only toggling obstacle avoidance inside map
            # mode or between mapless teleop <-> teleop_avoid.
            map_avoid_toggle = (
                current.mode == "map"
                and target_mode == "map"
                and not reset_map
                and target_map == current.map_name
                and parsed_pose is None
                and not native_explore_active
            )
            teleop_avoid_toggle = (
                current.mode in {"teleop", "teleop_avoid"}
                and target_mode in {"teleop", "teleop_avoid"}
                and current.mode != target_mode
                and not reset_map
                and current.map_name is None
                and current.map_identity is None
                and target_map is None
                and parsed_pose is None
                and not native_explore_active
            )
            avoid_toggle_candidate = map_avoid_toggle or teleop_avoid_toggle
            # Keep live odometry and local rolling map intact across mapless standby <-> nav switches.
            preserve_odometry_candidate = (
                preserve_odometry
                and not reset_map
                and current.mode in {"teleop", "teleop_avoid", "nav"}
                and current.map_name is None
                and current.map_identity is None
                and current.slam_mode == "odometry"
                and target_mode in {"teleop", "teleop_avoid", "nav"}
                and target_map is None
                and parsed_pose is None
                and not native_explore_active
            )
            same_mode_request = (
                not self._state_dirty
                and current.mode == target_mode
                and current.map_name == target_map
                and current.teleop_avoid == effective_avoid
                and parsed_pose is None
                and not reset_map
            )
            slam_in_sync = (
                self._slam_in_sync(current, target_mode=target_mode, target_map=target_map)
                if (same_mode_request or avoid_toggle_candidate or preserve_odometry_candidate)
                else True
            )
            avoid_toggle_in_place = avoid_toggle_candidate and slam_in_sync
            skip_stop_motion = map_avoid_toggle and slam_in_sync
            preserve_odometry_in_place = preserve_odometry_candidate and slam_in_sync
            nav_in_sync = (
                self._nav_in_sync(
                    current,
                    target_mode=target_mode,
                    effective_avoid=effective_avoid,
                    target_map=target_map,
                )
                if same_mode_request
                else True
            )
            if same_mode_request and slam_in_sync and nav_in_sync and not native_explore_active:
                if _confirm_stop_on_noop:
                    if not preserve_visual_servo and self._visual_servo_stop is not None:
                        try:
                            self._visual_servo_stop(clean_reason)
                        except Exception as exc:
                            logger.warning("Stopping active visual servo on standby stop raised: %s", exc)
                    nav = self._nav_commands or (self._nav_commands_provider() if self._nav_commands_provider else None)
                    if nav is None:
                        raise ModeSwitchError(
                            "nav_stop_failed",
                            "Resident navigation command client is unavailable for stop",
                            status_code=503,
                        )
                    self._confirm_motion_stop(nav, clean_reason)
                return current
            nav_resync_only = (
                same_mode_request and slam_in_sync and not nav_in_sync and not native_explore_active
            )

            # Step 1: Safety preconditions (E-stop, SaveMap, recording, target map read-only check).
            self._assert_not_estopped()
            self._assert_map_save_idle()
            self._assert_recording_idle()
            nav = self._nav_commands or (self._nav_commands_provider() if self._nav_commands_provider else None)
            if nav is None:
                raise ModeSwitchError("nav_commands_unavailable", "Native navigation command client is unavailable", status_code=503)
            if target_map is not None and not avoid_toggle_in_place and not preserve_odometry_in_place and not nav_resync_only:
                self._prevalidate_target_map(target_map, require_occupancy=(target_mode == "explore"))

            self._set_state(
                replace(
                    current,
                    switching=True,
                    target_mode=target_mode,
                    relocalization_pending=False,
                    last_error=None,
                    updated_at=self._wall_clock(),
                ),
                notify=True,
            )

            # Step 2: Motion stop gate (stop active visual follow / exploration first, then zero-speed confirm).
            # For map_avoid_toggle, mapd/slamd and visual tasks are untouched and navd's ConfigureMode
            # stops motion atomically. For teleop <-> teleop_avoid, visual servo still cancels first
            # while mapd/slamd stay untouched.
            if self._visual_servo_stop is not None and not preserve_visual_servo and not (avoid_toggle_in_place and map_avoid_toggle):
                try:
                    self._visual_servo_stop(f"mode_switch:{target_mode}")
                except Exception as exc:
                    logger.warning("Stopping active visual servo before mode switch raised: %s", exc)
            if not skip_stop_motion:
                if current.mode == "explore" or explore_running:
                    self._stop_active_exploration(nav, clean_reason)
                self._confirm_motion_stop(nav, f"mode_switch:{target_mode}")

            if self._hold_release_cancel is not None:
                self._hold_release_cancel.set()
                self._hold_release_cancel = None

            # Step 3: Map & SLAM online reconfiguration.
            # Set mutated_runtime only after mapd/slamd/navd state is actually altered so
            # failed map staging never triggers destructive fallback that wipes an unsaved map.
            map_identity: MapIdentity | None = (
                current.map_identity if (avoid_toggle_in_place or nav_resync_only) else None
            )
            pcd_path = ""
            occupancy_path = ""
            slam_status_path = resolve_slam_status_path(env=current.env, environment=self._environment)
            pre_slam = (
                _read_slam_marker(slam_status_path)
                if target_mode in {"nav", "explore"} and target_map is not None and not nav_resync_only
                else None
            )

            if nav_resync_only:
                if target_map is not None:
                    if map_identity is None:
                        map_identity = self._stage_map(target_map)
                    pcd_path = self._artifact_path(pointcloud_artifact(map_identity), map_identity.map_id)
                    if target_mode == "explore":
                        occupancy_path = self._artifact_path(occupancy_artifact(map_identity), map_identity.map_id)
            elif not avoid_toggle_in_place and not preserve_odometry_in_place:
                if target_mode in {"teleop", "teleop_avoid"}:
                    self._mapctl("clear")
                    mutated_runtime = True
                    self._slamctl("start-odometry", nav=nav)
                elif target_mode == "map" and target_map is None:
                    self._mapctl("clear")
                    mutated_runtime = True
                    self._slamctl("start-mapping", nav=nav)
                elif target_mode == "map":
                    assert target_map is not None
                    map_identity = self._stage_map(target_map)
                    mutated_runtime = True
                    pcd_path = self._artifact_path(pointcloud_artifact(map_identity), map_identity.map_id)
                    self._slamctl("restore-mapping", pcd_path, initial_pose=parsed_pose, timeout_s=30.0, nav=nav)
                elif target_mode == "nav" and target_map is None:
                    self._mapctl("clear")
                    mutated_runtime = True
                    self._slamctl("start-odometry", nav=nav)
                elif target_mode == "nav":
                    assert target_map is not None
                    map_identity = self._stage_map(target_map)
                    mutated_runtime = True
                    pcd_path = self._artifact_path(pointcloud_artifact(map_identity), map_identity.map_id)
                    self._prewarm_nav_map(nav, map_identity, pcd_path, reason=f"mode_switch:{target_mode}")
                    self._slamctl("start-localization", pcd_path, initial_pose=parsed_pose, timeout_s=30.0, nav=nav)
                elif target_mode == "explore" and target_map is None:
                    self._mapctl("clear")
                    mutated_runtime = True
                    self._slamctl("start-mapping", nav=nav)
                elif target_mode == "explore":
                    assert target_map is not None
                    map_identity = self._stage_map(target_map)
                    mutated_runtime = True
                    pcd_path = self._artifact_path(pointcloud_artifact(map_identity), map_identity.map_id)
                    occupancy_path = self._artifact_path(occupancy_artifact(map_identity), map_identity.map_id)
                    self._prewarm_nav_map(nav, map_identity, pcd_path, reason=f"mode_switch:{target_mode}")
                    self._slamctl("start-localization", pcd_path, initial_pose=parsed_pose, timeout_s=30.0, nav=nav)

            # Step 4: Reconfigure navd (and explore endpoint when entering explore).
            use_nav_map = target_mode in {"nav", "explore"} and map_identity is not None and bool(pcd_path)
            self._call_native_receipt(
                lambda: nav.configure_mode(
                    control_mode=_nav_control_mode_enum(target_mode, effective_avoid),
                    teleop_local_planner=effective_avoid,
                    map_path=pcd_path if use_nav_map else "",
                    map_id=map_identity.map_id if use_nav_map and map_identity else "",
                    map_content_epoch=map_identity.content_epoch if use_nav_map and map_identity else 0,
                    map_frame=map_identity.frame_id if use_nav_map and map_identity else "map",
                    mode_name=target_mode,
                    reason=clean_reason,
                ),
                fail_code="nav_configure_mode_failed",
                reject_code="nav_configure_mode_rejected",
                label="navd mode switch",
            )
            mutated_runtime = True

            if target_mode == "explore":
                assert explore_route is not None
                self._call_native_receipt(
                    lambda: nav.configure_exploration_route(
                        route=explore_route,
                        product_session_id=current.session_id,
                        map_id=map_identity.map_id if map_identity is not None else "",
                        map_content_epoch=map_identity.content_epoch if map_identity is not None else 0,
                        map_frame=map_identity.frame_id if map_identity is not None else "map",
                        occupancy_path=occupancy_path,
                        reason=clean_reason,
                    ),
                    fail_code="explore_configure_route_failed",
                    reject_code="explore_configure_route_rejected",
                    label="lingtu_explore_dds route switch",
                )

            wait_reloc = (not avoid_toggle_in_place) and use_nav_map and not nav_resync_only
            resume_fn = getattr(nav, "resume_autonomy_with_receipt", None)
            nav_status_path = resolve_nav_status_path(env=current.env, environment=self._environment)
            reloc_pending = bool(
                wait_reloc
                and callable(resume_fn)
                and (slam_status_path.is_file() or nav_status_path.is_file())
            )

            # Step 5: Commit in-memory state and notify observers before starting async hold watcher.
            self._state_dirty = False
            committed = ModeState(
                mode=target_mode,
                profile=current.profile,
                env=current.env,
                map_name=target_map,
                map_identity=map_identity,
                teleop_avoid=effective_avoid,
                explore_route=explore_route,
                session_id=current.session_id,
                switching=False,
                target_mode=None,
                relocalization_pending=reloc_pending,
                last_error=None,
                updated_at=self._wall_clock(),
            )
            self._set_state(committed, notify=True)
            self._record_observed_identities()

            if not avoid_toggle_in_place:
                self._release_mode_switch_hold(
                    nav,
                    target_mode=target_mode,
                    wait_relocalization=wait_reloc,
                    pre_slam=pre_slam,
                )
            return self.current_mode()
        except Exception as exc:
            switch_err = (
                exc
                if isinstance(exc, ModeSwitchError)
                else ModeSwitchError("mode_switch_failed", str(exc) or type(exc).__name__, status_code=500)
            )
            if mutated_runtime:
                self._fallback_to_safe_standby(switch_err.message)
            else:
                current = self.current_mode()
                if current.switching:
                    self._set_state(
                        replace(current, switching=False, target_mode=None, last_error=switch_err.message, updated_at=self._wall_clock()),
                        notify=True,
                    )
            raise switch_err from exc
        finally:
            self._lock.release()

    def stop_to_standby(self, *, reason: str = "operator_stop") -> ModeState:
        """Stop active autonomy/mapping and enter safe teleop_avoid standby."""

        return self.switch_mode(DEFAULT_MODE, reason=reason, _confirm_stop_on_noop=True)

    def notify_relocalization_succeeded(
        self,
        *,
        reason: str = "manual_relocalize",
    ) -> ModeState:
        """Release navd's hold and clear relocalization error after manual relocalization."""

        with self._lock:
            prev_cancel = self._hold_release_cancel
            if prev_cancel is not None:
                prev_cancel.set()
                self._hold_release_cancel = None

            current = self.current_mode()
            if current.mode not in {"nav", "explore", "map"} or (
                current.map_name is None and not current.relocalization_pending
            ):
                return current

            nav = self._nav_commands
            if nav is None and self._nav_commands_provider is not None:
                try:
                    nav = self._nav_commands_provider()
                except Exception:
                    nav = None
            resume_fn = getattr(nav, "resume_autonomy_with_receipt", None) if nav is not None else None
            if not callable(resume_fn):
                return current

            if _RELOC_SETTLE_DELAY_S > 0.0:
                time.sleep(_RELOC_SETTLE_DELAY_S)

            try:
                receipt = resume_fn(reason)
            except Exception as exc:
                logger.warning("Manual relocalization hold release failed: %s", exc)
                failed = replace(
                    current,
                    relocalization_pending=True,
                    last_error=f"relocalization_hold_release_failed: {exc}",
                    updated_at=self._wall_clock(),
                )
                self._set_state(failed, notify=True)
                return failed

            if isinstance(receipt, Mapping) and receipt.get("accepted") is False:
                reject = str(receipt.get("reason") or "rejected")
                logger.warning("Manual relocalization hold release rejected: %s", reject)
                rejected = replace(
                    current,
                    relocalization_pending=True,
                    last_error=f"relocalization_hold_release_rejected: {reject}",
                    updated_at=self._wall_clock(),
                )
                self._set_state(rejected, notify=True)
                return rejected

            cleared_error = (
                None
                if current.last_error and current.last_error.startswith("relocalization_")
                else current.last_error
            )
            updated = replace(
                current,
                relocalization_pending=False,
                last_error=cleared_error,
                updated_at=self._wall_clock(),
            )
            self._set_state(updated, notify=True)
            return updated

    def _set_state(self, new_state: ModeState, *, notify: bool, persist: bool = True) -> None:
        with self._state_lock:
            self._state = new_state
        if persist and not new_state.switching:
            self._persist_desired_state(new_state)
        if notify and self._on_mode_changed is not None:
            try:
                self._on_mode_changed(new_state)
            except Exception:
                logger.debug("mode change callback failed", exc_info=True)

    def _persist_desired_state(self, state: ModeState) -> None:
        path = self._desired_state_path
        if path is None:
            return
        payload = {
            "schema_version": DESIRED_STATE_SCHEMA,
            "mode": state.mode,
            "profile": state.profile,
            "env": state.env,
            "map_name": state.map_name,
            "map_identity": (
                {
                    "map_id": state.map_identity.map_id,
                    "content_epoch": state.map_identity.content_epoch,
                    "frame_id": state.map_identity.frame_id,
                }
                if state.map_identity is not None
                else None
            ),
            "teleop_avoid": state.teleop_avoid,
            "explore_route": state.explore_route,
            "session_id": state.session_id,
            "controller_boot_id": self._controller_boot_id,
            "updated_at": state.updated_at,
            "updated_boottime_ns": self._boottime_clock(),
        }
        tmp = path.with_suffix(".json.tmp")
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            tmp.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            os.replace(tmp, path)
        except OSError:
            logger.debug("Failed to persist desired_state.json at %s", path, exc_info=True)

    def _read_status_snapshot(
        self,
        path: Path,
        *,
        wall_keys: tuple[str, ...],
        max_age_s: float,
    ) -> tuple[Mapping[str, Any] | None, bool, bool]:
        """Read a daemon status JSON; returns (payload, exists, fresh)."""

        try:
            stat = path.stat()
            payload = json.loads(path.read_text(encoding="utf-8"))
        except FileNotFoundError:
            return None, False, False
        except (OSError, ValueError, json.JSONDecodeError):
            return None, True, False
        if not isinstance(payload, Mapping):
            return None, True, False
        age_s, _ = self._snapshot_age_s(payload, wall_keys=wall_keys, stat_mtime=stat.st_mtime)
        fresh = age_s is not None and -0.5 <= age_s <= max_age_s
        return payload, True, fresh

    def _record_observed_identities(self) -> None:
        current = self.current_mode()
        nav_path = resolve_nav_status_path(env=current.env, environment=self._environment)
        nav_max = _optional_float(self._environment.get("LINGTU_NAV_STATUS_MAX_AGE_S") or 2.0) or 2.0
        nav_snap, _, nav_fresh = self._read_status_snapshot(nav_path, wall_keys=("stamp_s",), max_age_s=nav_max)
        if nav_fresh and nav_snap is not None:
            bid = str(nav_snap.get("boot_id") or "").strip()
            if bid:
                self._observed_nav_boot_id = bid

        slam_path = resolve_slam_status_path(env=current.env, environment=self._environment)
        slam_max = _optional_float(self._environment.get("LINGTU_SLAM_STATUS_MAX_AGE_S") or 5.0) or 5.0
        slam_snap, _, slam_fresh = self._read_status_snapshot(
            slam_path,
            wall_keys=("snapshot_written_at_s",),
            max_age_s=slam_max,
        )
        if slam_fresh and slam_snap is not None:
            iid = str(slam_snap.get("runtime_instance_id") or "").strip()
            if iid:
                self._observed_slam_instance_id = iid

        explore_path = resolve_explore_status_path(self._environment, env=current.env)
        explore_max = _optional_float(self._environment.get("LINGTU_EXPLORE_STATUS_MAX_AGE_S") or 6.0) or 6.0
        explore_snap, _, explore_fresh = self._read_status_snapshot(
            explore_path,
            wall_keys=("stamp_s",),
            max_age_s=explore_max,
        )
        if explore_fresh and explore_snap is not None:
            ebid = str(explore_snap.get("boot_id") or "").strip()
            if ebid:
                self._observed_explore_boot_id = ebid

    def observe_runtime_sync(self) -> dict[str, Any]:
        """Compare desired ModeState against live navd/slamd/explore status snapshots."""

        current = self.current_mode()
        drifts: list[str] = []
        nav_boot_id: str | None = None
        slam_instance_id: str | None = None
        explore_boot_id: str | None = None

        nav_path = resolve_nav_status_path(env=current.env, environment=self._environment)
        nav_max = _optional_float(self._environment.get("LINGTU_NAV_STATUS_MAX_AGE_S") or 2.0) or 2.0
        nav_snap, nav_exists, nav_fresh = self._read_status_snapshot(
            nav_path, wall_keys=("stamp_s",), max_age_s=nav_max
        )
        if nav_exists:
            if not nav_fresh or nav_snap is None:
                drifts.append("nav_heartbeat_stale")
            else:
                nav_boot_id = str(nav_snap.get("boot_id") or "").strip() or None
                if (
                    nav_boot_id is not None
                    and self._observed_nav_boot_id is not None
                    and nav_boot_id != self._observed_nav_boot_id
                ):
                    drifts.append("nav_restarted")
                expected_ctrl = (
                    "autonomy"
                    if current.mode in {"nav", "explore"}
                    else ("teleop_avoid" if current.teleop_avoid else "teleop")
                )
                live_ctrl = str(nav_snap.get("control_mode") or "").strip().lower()
                if live_ctrl != expected_ctrl:
                    drifts.append("nav_mode_drift")
                elif current.mode in {"nav", "explore"} and current.map_name is not None:
                    live_map_path = str(nav_snap.get("map_path") or "").strip()
                    live_map_id = str(nav_snap.get("map_id") or "").strip()
                    if not live_map_path or (live_map_id and live_map_id != current.map_name):
                        drifts.append("nav_map_drift")

        slam_path = resolve_slam_status_path(env=current.env, environment=self._environment)
        slam_max = _optional_float(self._environment.get("LINGTU_SLAM_STATUS_MAX_AGE_S") or 5.0) or 5.0
        slam_snap, slam_exists, slam_fresh = self._read_status_snapshot(
            slam_path, wall_keys=("snapshot_written_at_s",), max_age_s=slam_max
        )
        if slam_exists:
            if not slam_fresh or slam_snap is None or slam_snap.get("alive") is False:
                drifts.append("slam_heartbeat_stale")
            else:
                slam_instance_id = str(slam_snap.get("runtime_instance_id") or "").strip() or None
                if (
                    slam_instance_id is not None
                    and self._observed_slam_instance_id is not None
                    and slam_instance_id != self._observed_slam_instance_id
                ):
                    drifts.append("slam_restarted")
                live_mode = str(slam_snap.get("mode") or "").strip().lower()
                if live_mode and live_mode != current.slam_mode:
                    if not (current.mode == "map" and current.map_name is not None and live_mode == "localization"):
                        drifts.append("slam_mode_drift")
                if current.map_name is not None and slam_snap.get("map_loaded") is not True:
                    drifts.append("slam_map_unloaded")

        if current.mode == "explore":
            explore_path = resolve_explore_status_path(self._environment, env=current.env)
            explore_max = _optional_float(self._environment.get("LINGTU_EXPLORE_STATUS_MAX_AGE_S") or 6.0) or 6.0
            explore_snap, explore_exists, explore_fresh = self._read_status_snapshot(
                explore_path,
                wall_keys=("stamp_s",),
                max_age_s=explore_max,
            )
            if explore_exists:
                if not explore_fresh or explore_snap is None:
                    drifts.append("explore_heartbeat_stale")
                else:
                    explore_boot_id = str(explore_snap.get("boot_id") or "").strip() or None
                    if (
                        explore_boot_id is not None
                        and self._observed_explore_boot_id is not None
                        and explore_boot_id != self._observed_explore_boot_id
                    ):
                        drifts.append("explore_restarted")
                    expected_route = current.explore_route or ("map" if current.map_name else "live")
                    live_route = str(explore_snap.get("route") or "").strip().lower()
                    exp_map = explore_snap.get("map")
                    live_map_id = str(exp_map.get("map_id") or "").strip() if isinstance(exp_map, Mapping) else ""
                    if live_route != expected_route or (
                        expected_route == "map" and current.map_name and live_map_id and live_map_id != current.map_name
                    ):
                        drifts.append("explore_route_drift")

        with self._state_lock:
            self._last_drifts = list(drifts)
            return {
                "in_sync": not drifts and not self._state_dirty,
                "drifts": drifts,
                "nav_boot_id": nav_boot_id,
                "slam_instance_id": slam_instance_id,
                "explore_boot_id": explore_boot_id,
                "reconcile_count": self._reconcile_count,
                "last_reconcile_reason": self._last_reconcile_reason,
                "last_reconcile_at_s": self._last_reconcile_at_s,
                "last_reconcile_error": self._last_reconcile_error,
            }

    def reconcile_status(self) -> dict[str, Any]:
        """Return latest reconciler telemetry without mutating daemons."""

        with self._state_lock:
            return {
                "in_sync": not self._last_drifts and not self._state_dirty,
                "drifts": list(self._last_drifts),
                "nav_boot_id": self._observed_nav_boot_id,
                "slam_instance_id": self._observed_slam_instance_id,
                "explore_boot_id": self._observed_explore_boot_id,
                "reconcile_count": self._reconcile_count,
                "last_reconcile_reason": self._last_reconcile_reason,
                "last_reconcile_at_s": self._last_reconcile_at_s,
                "last_reconcile_error": self._last_reconcile_error,
            }

    def reconcile_once(self) -> dict[str, Any]:
        """Converge drifted or restarted daemons back to desired ModeState (fail-safe)."""

        if not self._lock.acquire(blocking=False):
            return self.reconcile_status()
        try:
            current = self.current_mode()
            if current.switching or not self.commands_available():
                return self.reconcile_status()

            obs = self.observe_runtime_sync()
            drifts: list[str] = obs["drifts"]
            if obs["nav_boot_id"] and self._observed_nav_boot_id is None:
                self._observed_nav_boot_id = obs["nav_boot_id"]
            if obs["slam_instance_id"] and self._observed_slam_instance_id is None:
                self._observed_slam_instance_id = obs["slam_instance_id"]
            if obs["explore_boot_id"] and self._observed_explore_boot_id is None:
                self._observed_explore_boot_id = obs["explore_boot_id"]

            if not drifts and not self._state_dirty:
                if current.relocalization_pending:
                    self._clear_pending_relocalization_if_converged(current)
                return obs

            # Do not issue RPCs while a daemon heartbeat is absent (still restarting).
            actionable = [d for d in drifts if not d.endswith("_heartbeat_stale")]
            if not actionable and not self._state_dirty:
                return obs

            # Respect motion/data safety gates: never disrupt E-STOP, SaveMap, or recording.
            try:
                self._assert_not_estopped()
                self._assert_map_save_idle()
                self._assert_recording_idle()
            except ModeSwitchError as exc:
                with self._state_lock:
                    self._last_reconcile_error = exc.code
                return self.reconcile_status()

            nav = self._nav_commands or (
                self._nav_commands_provider() if self._nav_commands_provider else None
            )
            if nav is None:
                return self.reconcile_status()

            reason = f"reconcile:{','.join(actionable) or 'dirty'}"
            need_slam = any(d.startswith("slam_") for d in actionable) or self._state_dirty
            nav_restarted = "nav_restarted" in actionable
            need_nav = any(d.startswith("nav_") for d in actionable) or need_slam

            try:
                if "nav_heartbeat_stale" not in drifts:
                    self._confirm_motion_stop(nav, reason)

                map_identity = current.map_identity
                pcd_path = ""
                if need_slam and "slam_heartbeat_stale" not in drifts:
                    if current.map_name is not None:
                        map_identity = self._stage_map(current.map_name)
                        pcd_path = self._artifact_path(
                            pointcloud_artifact(map_identity), map_identity.map_id
                        )
                        if current.mode in {"nav", "explore"}:
                            self._prewarm_nav_map(nav, map_identity, pcd_path, reason=reason)
                            self._slamctl("start-localization", pcd_path, timeout_s=30.0, nav=nav)
                        elif current.mode == "map":
                            self._slamctl("restore-mapping", pcd_path, timeout_s=30.0, nav=nav)
                    else:
                        self._mapctl("clear")
                        slam_action = "start-mapping" if current.slam_mode == "mapping" else "start-odometry"
                        self._slamctl(slam_action, nav=nav)
                elif current.mode in {"nav", "explore"} and current.map_name is not None:
                    if map_identity is None:
                        map_identity = self._stage_map(current.map_name)
                    pcd_path = self._artifact_path(
                        pointcloud_artifact(map_identity), map_identity.map_id
                    )

                if need_nav and "nav_heartbeat_stale" not in drifts:
                    use_nav_map = (
                        current.mode in {"nav", "explore"}
                        and map_identity is not None
                        and bool(pcd_path)
                    )
                    self._call_native_receipt(
                        lambda: nav.configure_mode(
                            control_mode=_nav_control_mode_enum(current.mode, current.teleop_avoid),
                            teleop_local_planner=current.teleop_avoid,
                            map_path=pcd_path if use_nav_map else "",
                            map_id=map_identity.map_id if use_nav_map and map_identity else "",
                            map_content_epoch=(
                                map_identity.content_epoch if use_nav_map and map_identity else 0
                            ),
                            map_frame=map_identity.frame_id if use_nav_map and map_identity else "map",
                            mode_name=current.mode,
                            reason=reason,
                        ),
                        fail_code="reconcile_nav_failed",
                        reject_code="reconcile_nav_rejected",
                        label="reconcile navd mode",
                    )

                if current.mode == "explore" and "explore_heartbeat_stale" not in drifts:
                    explore_route = current.explore_route or ("map" if current.map_name else "live")
                    occupancy_path = (
                        self._artifact_path(occupancy_artifact(map_identity), map_identity.map_id)
                        if explore_route == "map" and map_identity is not None
                        else ""
                    )
                    self._call_native_receipt(
                        lambda: nav.configure_exploration_route(
                            route=explore_route,
                            product_session_id=current.session_id,
                            map_id=map_identity.map_id if map_identity is not None else "",
                            map_content_epoch=(
                                map_identity.content_epoch if map_identity is not None else 0
                            ),
                            map_frame=map_identity.frame_id if map_identity is not None else "map",
                            occupancy_path=occupancy_path,
                            reason=reason,
                        ),
                        fail_code="reconcile_explore_failed",
                        reject_code="reconcile_explore_rejected",
                        label="reconcile lingtu_explore_dds route",
                    )

                # Fail-safe reboot invariant: after navd restarts in autonomy, keep motion HELD
                # rather than calling resume_autonomy; after slamd-only restart, keep reloc pending.
                reloc_pending = current.relocalization_pending or (
                    need_slam and current.mode in {"nav", "explore"} and current.map_name is not None
                )
                reconcile_note = (
                    "nav_restarted_hold_required"
                    if nav_restarted and current.mode in {"nav", "explore"}
                    else current.last_error
                )
                self._state_dirty = False
                if obs["nav_boot_id"]:
                    self._observed_nav_boot_id = obs["nav_boot_id"]
                if obs["slam_instance_id"]:
                    self._observed_slam_instance_id = obs["slam_instance_id"]
                if obs["explore_boot_id"]:
                    self._observed_explore_boot_id = obs["explore_boot_id"]
                with self._state_lock:
                    self._reconcile_count += 1
                    self._last_reconcile_reason = reason
                    self._last_reconcile_at_s = self._wall_clock()
                    self._last_reconcile_error = None
                    self._last_drifts = []
                self._set_state(
                    replace(
                        current,
                        map_identity=map_identity,
                        relocalization_pending=reloc_pending,
                        last_error=reconcile_note,
                        updated_at=self._wall_clock(),
                    ),
                    notify=True,
                )
                if reloc_pending and not need_slam and not nav_restarted:
                    self._clear_pending_relocalization_if_converged(self.current_mode())
            except Exception as exc:
                self._state_dirty = True
                logger.warning("Mode reconciler convergence failed (%s): %s", reason, exc)
                with self._state_lock:
                    self._last_reconcile_reason = reason
                    self._last_reconcile_at_s = self._wall_clock()
                    self._last_reconcile_error = str(exc)
            return self.reconcile_status()
        finally:
            self._lock.release()

    def _clear_pending_relocalization_if_converged(self, current: ModeState) -> None:
        """Clear relocalization_pending and release navd hold once slamd reports converged localization."""

        if not current.relocalization_pending or current.last_error == "nav_restarted_hold_required":
            return
        slam_path = resolve_slam_status_path(env=current.env, environment=self._environment)
        slam_max = _optional_float(self._environment.get("LINGTU_SLAM_STATUS_MAX_AGE_S") or 5.0) or 5.0
        slam_snap, _, slam_fresh = self._read_status_snapshot(
            slam_path,
            wall_keys=("snapshot_written_at_s",),
            max_age_s=slam_max,
        )
        if not slam_fresh or slam_snap is None or slam_snap.get("alive") is False:
            return
        live_mode = str(slam_snap.get("mode") or "").strip().lower()
        reloc_state = str(slam_snap.get("relocalization_state") or "").strip().lower()
        if (
            live_mode != "localization"
            or slam_snap.get("map_loaded") is not True
            or reloc_state not in _RELOC_READY_STATES
        ):
            return
        try:
            self._assert_not_estopped()
        except ModeSwitchError:
            return
        nav = self._nav_commands or (
            self._nav_commands_provider() if self._nav_commands_provider else None
        )
        resume_fn = getattr(nav, "resume_autonomy_with_receipt", None) if nav is not None else None
        if callable(resume_fn):
            try:
                receipt = resume_fn(f"reconcile_relocalized:{current.mode}")
            except Exception as exc:
                logger.warning("Reconciler relocalization hold release failed: %s", exc)
                return
            if isinstance(receipt, Mapping) and receipt.get("accepted") is False:
                logger.warning(
                    "Reconciler relocalization hold release rejected: %s",
                    receipt.get("reason") or "rejected",
                )
                return
        prev_cancel = self._hold_release_cancel
        if prev_cancel is not None:
            prev_cancel.set()
            self._hold_release_cancel = None
        cleared_error = (
            None
            if current.last_error and current.last_error.startswith("relocalization_")
            else current.last_error
        )
        self._set_state(
            replace(
                current,
                relocalization_pending=False,
                last_error=cleared_error,
                updated_at=self._wall_clock(),
            ),
            notify=True,
        )

    def start_reconciler(self, *, interval_s: float = _RECONCILE_DEFAULT_INTERVAL_S) -> None:
        """Start the background desired-vs-observed reconciliation loop."""

        if self._reconciler_thread is not None and self._reconciler_thread.is_alive():
            return
        period = max(0.25, float(interval_s))
        stop_ev = threading.Event()
        self._reconciler_stop = stop_ev

        def _loop() -> None:
            while not stop_ev.wait(period):
                try:
                    self.reconcile_once()
                except Exception:
                    logger.debug("Reconciler tick failed", exc_info=True)

        thread = threading.Thread(target=_loop, name="lingtu-mode-reconciler", daemon=True)
        self._reconciler_thread = thread
        thread.start()

    def stop_reconciler(self) -> None:
        """Stop the background reconciliation loop cleanly."""

        stop_ev = self._reconciler_stop
        thread = self._reconciler_thread
        self._reconciler_stop = None
        self._reconciler_thread = None
        if stop_ev is not None:
            stop_ev.set()
        if thread is not None and thread.is_alive():
            thread.join(timeout=2.0)

    @staticmethod
    def _call_native_receipt(call: Callable[[], Any], *, fail_code: str, reject_code: str, label: str) -> None:
        try:
            receipt = call()
        except Exception as exc:
            raise ModeSwitchError(fail_code, f"{label} failed: {exc}", status_code=503) from exc
        if isinstance(receipt, Mapping) and receipt.get("accepted") is False:
            reject_reason = str(receipt.get("reason") or "rejected")
            raise ModeSwitchError(reject_code, f"{label} rejected: {reject_reason}", status_code=409, detail={"reason": reject_reason})

    def _snapshot_age_s(
        self,
        snapshot: Mapping[str, Any],
        *,
        wall_keys: tuple[str, ...],
        stat_mtime: float | None = None,
    ) -> tuple[float | None, bool]:
        """Compute snapshot age preferring monotonic boottime_ns over wall-clock fields."""

        raw_bt = _optional_int(snapshot.get("boottime_ns"))
        if raw_bt is not None and raw_bt > 0:
            return (self._boottime_clock() - raw_bt) / 1e9, True
        for key in wall_keys:
            wall_ts = _optional_float(snapshot.get(key))
            if wall_ts is not None:
                return self._wall_clock() - wall_ts, False
        if stat_mtime is not None:
            return self._wall_clock() - stat_mtime, False
        return None, False

    def _nav_in_sync(
        self,
        current: ModeState,
        *,
        target_mode: str,
        effective_avoid: bool,
        target_map: str | None,
    ) -> bool:
        """Return False when a live navd status snapshot drifted or is stale/missing when configured."""

        nav_path = resolve_nav_status_path(env=current.env, environment=self._environment)
        explicit_path = bool(str(self._environment.get("LINGTU_NAV_STATUS_FILE") or "").strip())
        try:
            raw = nav_path.read_text(encoding="utf-8")
        except FileNotFoundError:
            return not explicit_path
        except OSError:
            return False
        try:
            snapshot = json.loads(raw)
        except (ValueError, json.JSONDecodeError):
            return False
        if not isinstance(snapshot, Mapping):
            return False
        max_age_s = _optional_float(self._environment.get("LINGTU_NAV_STATUS_MAX_AGE_S") or 2.0)
        age_s, _ = self._snapshot_age_s(snapshot, wall_keys=("stamp_s",))
        if age_s is None or max_age_s is None or max_age_s < 0.0:
            return False
        if not (-0.5 <= age_s <= max_age_s):
            return False
        expected_ctrl = (
            "autonomy"
            if target_mode in {"nav", "explore"}
            else ("teleop_avoid" if effective_avoid else "teleop")
        )
        live_ctrl = str(snapshot.get("control_mode") or "").strip().lower()
        if not live_ctrl or live_ctrl != expected_ctrl:
            return False
        if target_mode in {"nav", "explore"} and target_map is not None:
            live_map_path = str(snapshot.get("map_path") or "").strip()
            live_map_id = str(snapshot.get("map_id") or "").strip()
            if not live_map_path or (live_map_id and live_map_id != target_map):
                return False
        return True

    def _slam_in_sync(
        self,
        current: ModeState,
        *,
        target_mode: str,
        target_map: str | None,
    ) -> bool:
        """Return False when a fresh slamd status snapshot drifted (e.g. after lt-slam restart)."""

        slam_path = resolve_slam_status_path(env=current.env, environment=self._environment)
        try:
            stat = slam_path.stat()
            snapshot = json.loads(slam_path.read_text(encoding="utf-8"))
        except (OSError, ValueError, json.JSONDecodeError):
            return True
        if not isinstance(snapshot, Mapping):
            return True
        max_age_s = _optional_float(self._environment.get("LINGTU_SLAM_STATUS_MAX_AGE_S") or 5.0)
        if max_age_s is None or max_age_s < 0.0:
            return True
        age_s, _ = self._snapshot_age_s(
            snapshot,
            wall_keys=("snapshot_written_at_s",),
            stat_mtime=stat.st_mtime,
        )
        if age_s is None or not (-0.5 <= age_s <= max_age_s):
            return True
        if snapshot.get("alive") is False:
            return False
        live_mode = str(snapshot.get("mode") or "").strip().lower()
        if not live_mode:
            return True
        if live_mode != current.slam_mode:
            # Restored map mode starts in localization until initial alignment resumes mapping.
            if not (target_mode == "map" and target_map is not None and live_mode == "localization"):
                return False
        if target_map is not None and snapshot.get("map_loaded") is not True:
            return False
        return True

    def _native_explore_active(self) -> bool:
        """Return True when a fresh explore status snapshot shows active exploration."""

        status_path = resolve_explore_status_path(self._environment, env=self._state.env)
        try:
            stat = status_path.stat()
            snapshot = json.loads(status_path.read_text(encoding="utf-8"))
        except (OSError, ValueError, json.JSONDecodeError):
            return False
        if not isinstance(snapshot, Mapping) or not _explore_snapshot_active(snapshot):
            return False
        max_age_s = _optional_float(self._environment.get("LINGTU_EXPLORE_STATUS_MAX_AGE_S") or 6.0)
        if max_age_s is None or max_age_s <= 0.0:
            return False
        age_s, _ = self._snapshot_age_s(
            snapshot,
            wall_keys=("stamp_s",),
            stat_mtime=stat.st_mtime,
        )
        return age_s is not None and -0.5 <= age_s <= max_age_s

    def _assert_not_estopped(self) -> None:
        if self._estop_check is not None:
            try:
                latched = bool(self._estop_check())
            except ModeSwitchError:
                raise
            except Exception as exc:
                raise ModeSwitchError("estop_status_unavailable", f"Failed to verify E-STOP status: {exc}", status_code=503) from exc
            if latched:
                raise ModeSwitchError("estop_latched", "Mode switch blocked while E-STOP is latched; clear E-STOP first", status_code=409)
            return

        nav_path = resolve_nav_status_path(env=self._state.env, environment=self._environment)
        try:
            snapshot = json.loads(nav_path.read_text(encoding="utf-8"))
        except (OSError, ValueError, json.JSONDecodeError):
            return
        if not isinstance(snapshot, Mapping):
            return
        max_age_s = _optional_float(self._environment.get("LINGTU_NAV_STATUS_MAX_AGE_S") or 1.0)
        age_s, _ = self._snapshot_age_s(snapshot, wall_keys=("stamp_s",))
        if age_s is None or max_age_s is None or max_age_s < 0.0:
            return
        if not (-0.05 <= age_s <= max_age_s):
            return
        authority = snapshot.get("control_authority")
        estop_latched = isinstance(authority, Mapping) and authority.get("estop_latched") is True
        active_source = str(snapshot.get("active_cmd_source") or "").strip().lower()
        if estop_latched or active_source == "estop":
            raise ModeSwitchError("estop_latched", "Mode switch blocked while E-STOP is latched; clear E-STOP first", status_code=409)

    def _confirm_motion_stop(self, nav: Any, reason: str) -> None:
        request_id = uuid4().hex
        try:
            accepted = nav.stop_motion(reason, request_id=request_id)
        except Exception as exc:
            raise ModeSwitchError("motion_stop_failed", f"Failed to send navigation STOP: {exc}", status_code=503) from exc
        if accepted is not True:
            raise ModeSwitchError("motion_stop_failed", "Navigation STOP was not acknowledged", status_code=503)
        self._wait_for_stop(request_id)

    def _wait_for_stop(self, request_id: str) -> None:
        path = resolve_nav_status_path(env=self._state.env, environment=self._environment)
        deadline = time.monotonic() + _STOP_CONFIRMATION_TIMEOUT_S
        poll_s = min(0.005, _STOP_POLL_INTERVAL_S)
        while time.monotonic() < deadline:
            try:
                snapshot = json.loads(path.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                snapshot = None
            if isinstance(snapshot, Mapping):
                age_s, used_mono = self._snapshot_age_s(snapshot, wall_keys=("stamp_s",))
                evidence = snapshot.get("motion_stop_evidence")
                min_age_s = -0.05 if used_mono else 0.0
                if (
                    age_s is not None
                    and min_age_s <= age_s <= _STOP_STATUS_MAX_AGE_S
                    and isinstance(evidence, Mapping)
                    and evidence.get("request_id") == request_id
                    and evidence.get("state") == "CONFIRMED"
                ):
                    return
            time.sleep(min(poll_s, max(0.0, deadline - time.monotonic())))
            poll_s = min(_STOP_POLL_INTERVAL_S, poll_s * 2.0)
        raise ModeSwitchError(
            "motion_stop_failed",
            "Timed out waiting for driver zero-speed confirmation of navigation STOP",
            status_code=503,
            detail={"request_id": request_id},
        )

    def _assert_map_save_idle(self) -> None:
        if self._map_save_check is None:
            return
        try:
            self._map_save_check()
        except ModeSwitchError:
            raise
        except Exception as exc:
            msg = str(exc) or "SaveMap check failed"
            code = "map_save_in_progress" if "map_save_in_progress" in msg else "map_save_status_unavailable"
            raise ModeSwitchError(code, msg, status_code=409 if code == "map_save_in_progress" else 503) from exc

    def _prevalidate_target_map(self, map_name: str, *, require_occupancy: bool) -> None:
        """Read-only target map & artifact validation before stopping motion or mutating state."""

        if self._map_validator is not None:
            try:
                self._map_validator(map_name, require_occupancy)
            except ModeSwitchError:
                raise
            except Exception as exc:
                msg = str(exc) or f"Target map {map_name!r} validation failed"
                status = 404 if "not found" in msg.lower() or "missing" in msg.lower() else 409
                raise ModeSwitchError("map_prevalidation_failed", msg, status_code=status) from exc
            return
        if self._map_activator is not None:
            return

        from runtime.endpoints.mapd import MapClientError

        client = self._make_map_client(timeout_s=5.0)
        try:
            payload = client.service("get_record", map_id=map_name)
        except MapClientError as exc:
            if exc.response:
                payload = exc.response
            else:
                raise ModeSwitchError("map_prevalidation_failed", f"mapd get_record failed: {exc}", status_code=503) from exc
        except OSError as exc:
            raise ModeSwitchError("map_prevalidation_failed", f"mapd get_record socket error: {exc}", status_code=503) from exc

        if not isinstance(payload, Mapping) or payload.get("success") is not True:
            detail = str((payload or {}).get("message") if isinstance(payload, Mapping) else "rejected").strip() or "rejected"
            reason_code = str((payload or {}).get("reason_code") if isinstance(payload, Mapping) else "").strip()
            lower = f"{reason_code} {detail}".lower()
            status = 404 if "not_found" in lower or "not found" in lower or "missing" in lower else 400 if "invalid" in lower else 409
            raise ModeSwitchError(reason_code or "map_not_ready", f"Target map {map_name!r} unavailable: {detail}", status_code=status)

        record = payload.get("record")
        if not isinstance(record, Mapping):
            raise ModeSwitchError("map_not_ready", f"Target map {map_name!r} returned an invalid record", status_code=503)
        health = record.get("health")
        if isinstance(health, Mapping) and health.get("activation_ready") is False:
            blockers = [str(item) for item in (health.get("blockers") or []) if str(item)]
            suffix = f" ({', '.join(blockers)})" if blockers else ""
            raise ModeSwitchError("map_not_ready", f"Target map {map_name!r} is not ready for activation{suffix}", status_code=409)
        scope = record.get("scope")
        frame_id = str(scope.get("frame_id") or "map") if isinstance(scope, Mapping) else "map"
        try:
            identity = map_identity_from_native(
                {
                    "present": True,
                    "map_id": record.get("map_id") or map_name,
                    "content_epoch": record.get("content_epoch"),
                    "frame_id": frame_id,
                    "artifacts": record.get("artifacts"),
                },
                field_name="target map",
            )
            self._artifact_path(pointcloud_artifact(identity), identity.map_id)
            if require_occupancy:
                self._artifact_path(occupancy_artifact(identity), identity.map_id)
        except ModeSwitchError:
            raise
        except Exception as exc:
            raise ModeSwitchError("map_artifacts_incomplete", f"Target map {map_name!r} artifacts are incomplete: {exc}", status_code=409) from exc

    def _assert_recording_idle(self) -> None:
        if self._recording_check is not None:
            try:
                self._recording_check()
            except ModeSwitchError:
                raise
            except Exception as exc:
                msg = str(exc) or "Recording check failed"
                code = "recording_in_progress" if "recording" in msg.lower() else "recording_status_unavailable"
                raise ModeSwitchError(code, msg, status_code=409) from exc
            return

        binary = self._find_binary("LINGTU_RECORDING_BIN", Path("/opt/lingtu/current/bin/lingtu_recorder"), None, "lingtu_recorder")
        if binary is None:
            return
        configured_root = str(self._environment.get("LINGTU_RECORDING_ROOT") or "").strip()
        root = Path(configured_root).expanduser() if configured_root else Path(self._environment.get("HOME") or Path.home()) / "data" / "lingtu" / "recordings"
        result = self._runner([str(binary), "status", "--root", str(root)], check=False, capture_output=True, text=True, timeout=5.0)
        output = str(result.stdout or "")
        if not output or len(output.encode("utf-8", errors="replace")) > _MAX_RECORDING_STATUS_BYTES:
            raise ModeSwitchError("recording_status_invalid", "Native recorder returned no valid status", status_code=503)
        try:
            payload = json.loads(output)
        except json.JSONDecodeError as exc:
            raise ModeSwitchError("recording_status_invalid", "Native recorder returned invalid JSON", status_code=503) from exc
        if not isinstance(payload, Mapping) or payload.get("ok") is not True:
            raise ModeSwitchError("recording_status_unavailable", "Native recorder rejected status query", status_code=503)
        state = str(payload.get("state") or "").strip().lower()
        if state in _ACTIVE_RECORDING_STATES:
            raise ModeSwitchError("recording_in_progress", f"Mode switch blocked while native recording is active (state={state}); stop recording first", status_code=409)
        if state not in _TERMINAL_RECORDING_STATES:
            raise ModeSwitchError("recording_status_invalid", f"Unsupported native recorder state {state!r}", status_code=503)

    def _release_mode_switch_hold(
        self,
        nav: Any,
        *,
        target_mode: str,
        wait_relocalization: bool,
        pre_slam: Mapping[str, Any] | None = None,
    ) -> None:
        """Clear navd's map_frame_jump hold caused by SLAM's mode-switch TF rebase."""

        resume_fn = getattr(nav, "resume_autonomy_with_receipt", None)
        if not callable(resume_fn):
            return
        reason = f"mode_switch:{target_mode}"
        try:
            resume_fn(reason)
        except Exception:
            logger.debug("Initial mode-switch hold release failed", exc_info=True)
        if not wait_relocalization:
            return

        env_name = self.current_mode().env
        slam_path = resolve_slam_status_path(env=env_name, environment=self._environment)
        nav_path = resolve_nav_status_path(env=env_name, environment=self._environment)
        if not slam_path.is_file() and not nav_path.is_file():
            return

        deadline = time.monotonic() + _RELOC_HOLD_TIMEOUT_S
        cancel_event = threading.Event()
        self._hold_release_cancel = cancel_event

        def _update_reloc_state(*, pending: bool, error: str | None) -> None:
            updated: ModeState | None = None
            with self._state_lock:
                if cancel_event.is_set() or self._state.switching or self._state.mode != target_mode:
                    return
                updated = replace(
                    self._state,
                    relocalization_pending=pending,
                    last_error=error,
                    updated_at=self._wall_clock(),
                )
                self._state = updated
            if updated is not None and self._on_mode_changed is not None:
                try:
                    self._on_mode_changed(updated)
                except Exception:
                    logger.debug("mode change callback failed", exc_info=True)

        def _wait_and_release() -> None:
            while not cancel_event.is_set() and time.monotonic() < deadline:
                reloc_outcome: str | None = None
                reloc_detail = ""
                try:
                    stat = slam_path.stat()
                    slam = json.loads(slam_path.read_text(encoding="utf-8"))
                    reloc_state = str(slam.get("relocalization_state") or "").strip().lower()
                    if (
                        isinstance(slam, Mapping)
                        and slam.get("mode") == "localization"
                        and slam.get("map_loaded") is True
                        and _slam_status_advanced(pre_slam, slam, stat.st_mtime_ns)
                    ):
                        if reloc_state in _RELOC_READY_STATES:
                            reloc_outcome = "ready"
                        elif reloc_state in _RELOC_FAILED_STATES:
                            reloc_detail = str(slam.get("last_relocalization_message") or "").strip()
                            detail_lower = reloc_detail.lower()
                            # Seeded ICP rejection is transient while global BBS3D fallback is pending.
                            transient_seed = (
                                reloc_state == "failed"
                                and slam.get("global_relocalization_supported") is not False
                                and any(tok in detail_lower for tok in _RELOC_TRANSIENT_SEED_REASONS)
                            )
                            if not transient_seed:
                                reloc_outcome = reloc_state
                except (OSError, ValueError, json.JSONDecodeError):
                    pass
                if reloc_outcome == "ready":
                    if cancel_event.wait(_RELOC_SETTLE_DELAY_S):
                        return
                    try:
                        receipt = resume_fn(reason)
                    except Exception as exc:
                        logger.warning("Post-relocalization hold release failed: %s", exc)
                        _update_reloc_state(pending=True, error=f"relocalization_hold_release_failed: {exc}")
                        return
                    if isinstance(receipt, Mapping) and receipt.get("accepted") is False:
                        reject = str(receipt.get("reason") or "rejected")
                        logger.warning("Post-relocalization hold release rejected: %s", reject)
                        _update_reloc_state(pending=True, error=f"relocalization_hold_release_rejected: {reject}")
                        return
                    _update_reloc_state(pending=False, error=None)
                    return
                if reloc_outcome is not None:
                    err = (
                        f"relocalization_{reloc_outcome}: {reloc_detail}"
                        if reloc_detail
                        else f"relocalization_{reloc_outcome}"
                    )
                    logger.warning("Keeping navd HELD after relocalization outcome=%s", err)
                    _update_reloc_state(pending=True, error=err)
                    return
                cancel_event.wait(_RELOC_POLL_INTERVAL_S)
            if not cancel_event.is_set():
                logger.warning("Relocalization timed out in mode=%s; navd remains HELD", target_mode)
                _update_reloc_state(pending=True, error="relocalization_timeout")

        threading.Thread(
            target=_wait_and_release,
            name=f"mode-hold-release-{target_mode}",
            daemon=True,
        ).start()

    def _stop_active_exploration(self, nav: Any, reason: str) -> None:
        if self._explore_stop is not None:
            try:
                self._explore_stop(reason)
            except ModeSwitchError:
                raise
            except Exception as exc:
                raise ModeSwitchError(
                    "explore_stop_failed",
                    f"Failed to stop active exploration before mode switch: {exc}",
                    status_code=503,
                ) from exc
            return
        stop_native_exploration(
            nav,
            reason,
            env=self._state.env,
            environment=self._environment,
            default_session_id=self.current_mode().session_id,
        )

    @staticmethod
    def _prewarm_nav_map(nav: Any, map_identity: MapIdentity, pcd_path: str, *, reason: str) -> None:
        """Overlap navd .nav cache loading with slamd's cold map load."""

        prewarm_fn = getattr(nav, "prewarm_map", None)
        if not callable(prewarm_fn) or not pcd_path:
            return
        try:
            prewarm_fn(
                map_path=pcd_path,
                map_id=map_identity.map_id,
                map_content_epoch=map_identity.content_epoch,
                map_frame=map_identity.frame_id,
                reason=reason,
            )
        except Exception:
            logger.debug("Best-effort navd map prewarm failed", exc_info=True)

    def _stage_map(self, map_name: str) -> MapIdentity:
        payload = self._mapctl("stage", map_name, timeout_s=20.0)
        target = map_identity_from_native(payload.get("target"), field_name="target map")
        active = map_identity_from_native(payload.get("active"), field_name="active map")
        if target.map_id != map_name or active != target:
            raise ModeSwitchError("map_stage_mismatch", f"mapd activated unexpected map identity for {map_name!r}", status_code=500)
        return active

    def _mapd_socket_path(self) -> Path:
        configured = str(self._environment.get("LINGTU_MAPD_QUERY_SOCKET") or "").strip()
        if configured:
            return Path(configured).expanduser()
        session_root = str(self._environment.get("LINGTU_SESSION_ROOT") or "").strip()
        if session_root:
            return Path(session_root).expanduser() / "mapd.sock"
        return Path("/run/lingtu-mapd/mapd.sock")

    def _make_map_client(self, *, timeout_s: float) -> Any:
        from runtime.endpoints.mapd import MapClient

        raw_domain = str(
            self._environment.get("LINGTU_DDS_DOMAIN_ID")
            or self._environment.get("LINGTU_DDS_DOMAIN")
            or ""
        ).strip()
        kwargs: dict[str, Any] = {
            "socket_path": str(self._mapd_socket_path()),
            "timeout_s": timeout_s,
        }
        if raw_domain.lstrip("-").isdigit():
            kwargs["domain_id"] = int(raw_domain)
        return MapClient(**kwargs)

    def _activate_map_uds(self, operation: str, operand: str | None, timeout_s: float) -> Mapping[str, Any]:
        from runtime.endpoints.mapd import MapClientError

        client = self._make_map_client(timeout_s=timeout_s)
        try:
            return client.service(
                "activate_map",
                operation=operation,
                map_id=operand or "",
                caller="mode-controller",
                reason="product switch map activation",
            )
        except MapClientError as exc:
            if exc.response:
                return exc.response
            raise ModeSwitchError(
                f"mapctl_{operation}_failed",
                f"mapd {operation} failed: {exc}",
                status_code=503,
            ) from exc
        except OSError as exc:
            raise ModeSwitchError(
                f"mapctl_{operation}_failed",
                f"mapd {operation} socket error: {exc}",
                status_code=503,
            ) from exc

    def _mapctl(self, operation: str, operand: str | None = None, *, timeout_s: float = 15.0) -> Mapping[str, Any]:
        activator = self._map_activator or self._activate_map_uds
        payload = activator(operation, operand, timeout_s)
        if (
            not isinstance(payload, Mapping)
            or payload.get("schema_version") != MAP_ACTIVATION_TOKEN_SCHEMA
            or payload.get("operation") != operation
            or payload.get("accepted") is not True
        ):
            detail = str((payload or {}).get("message") if isinstance(payload, Mapping) else "rejected").strip() or "rejected"
            status = 404 if "not found" in detail.lower() or "missing" in detail.lower() else 409
            raise ModeSwitchError(f"mapctl_{operation}_rejected", f"mapd {operation} rejected: {detail}", status_code=status)
        if operation == "clear" and self._on_map_cleared is not None:
            try:
                self._on_map_cleared("map_cleared")
            except Exception as exc:
                logger.warning("Map-clear observer hook failed: %s", exc)
        return payload

    def _slamctl(
        self,
        action: str,
        map_path: str | None = None,
        *,
        initial_pose: InitialPose | None = None,
        timeout_s: float = 20.0,
        nav: Any | None = None,
    ) -> Mapping[str, Any]:
        slam_fn = getattr(nav, "slam_command", None) if nav is not None else None
        if not callable(slam_fn):
            raise ModeSwitchError(
                f"slamctl_{action}_failed",
                f"Resident SLAM command client is unavailable for {action}",
                status_code=503,
            )
        try:
            payload = slam_fn(
                action,
                map_path=map_path or "",
                initial_pose=initial_pose,
                timeout_ms=max(1000, int(timeout_s * 1000)),
            )
        except Exception as exc:
            raise ModeSwitchError(
                f"slamctl_{action}_failed",
                f"slamd {action} failed: {exc}",
                status_code=503,
            ) from exc
        if not isinstance(payload, Mapping) or payload.get("success") is not True:
            detail = str((payload or {}).get("message") if isinstance(payload, Mapping) else payload or "rejected").strip()
            raise ModeSwitchError(
                f"slamctl_{action}_rejected",
                f"slamd {action} failed: {detail}",
                status_code=409,
            )
        return payload

    def _fallback_to_safe_standby(self, error_message: str) -> None:
        """Best-effort fail-safe fallback to stationary teleop_avoid after a partial switch failure."""

        current = self.current_mode()
        nav = self._nav_commands
        if nav is None and self._nav_commands_provider is not None:
            try:
                nav = self._nav_commands_provider()
            except Exception:
                nav = None

        failed_steps: list[str] = []
        steps: list[tuple[str, Callable[[], Any]]] = []
        if nav is None:
            failed_steps.append("nav_commands_unavailable")
        else:
            if self._native_explore_active():
                try:
                    self._stop_active_exploration(nav, "mode_switch_fallback")
                except ModeSwitchError as exc:
                    failed_steps.append(f"stop_exploration: {exc}")
                    logger.warning("Fallback explore stop failed: %s", exc)
            try:
                self._confirm_motion_stop(nav, "mode_switch_fallback")
            except ModeSwitchError as exc:
                failed_steps.append(f"stop_motion: {exc}")
                logger.warning("Fallback STOP not confirmed: %s", exc)
        if not failed_steps:
            steps.append(("mapctl clear", lambda: self._mapctl("clear")))
            steps.append(("slamctl start-odometry", lambda: self._slamctl("start-odometry", timeout_s=10.0, nav=nav)))
            steps.append(
                (
                    "navd configure_mode",
                    lambda: nav.configure_mode(
                        control_mode=int(NavigationControlMode.TELEOP_AVOID),
                        teleop_local_planner=True,
                        map_path="",
                        map_id="",
                        map_content_epoch=0,
                        map_frame="map",
                        mode_name=DEFAULT_MODE,
                        reason="mode_switch_fallback",
                    ),
                )
            )
        for label, action in steps:
            try:
                result = action()
                if isinstance(result, Mapping) and result.get("accepted") is False:
                    reject = str(result.get("reason") or "rejected")
                    failed_steps.append(f"{label}: {reject}")
                    logger.warning("Fallback %s rejected: %s", label, reject)
            except Exception as exc:
                failed_steps.append(f"{label}: {exc}")
                logger.warning("Fallback %s failed", label, exc_info=True)

        if failed_steps:
            self._state_dirty = True
            combined_error = f"{error_message}; standby fallback incomplete ({'; '.join(failed_steps)})"
            now_s = self._wall_clock()
            self._set_state(
                replace(
                    current,
                    switching=False,
                    target_mode=None,
                    last_error=combined_error,
                    updated_at=now_s,
                ),
                notify=True,
                persist=False,
            )
            # Persist safe standby on disk so a host restart never resurrects a failed mode.
            self._persist_desired_state(
                ModeState(
                    mode=DEFAULT_MODE,
                    profile=current.profile,
                    env=current.env,
                    map_name=None,
                    map_identity=None,
                    teleop_avoid=True,
                    explore_route=None,
                    session_id=current.session_id,
                    switching=False,
                    target_mode=None,
                    relocalization_pending=False,
                    last_error=combined_error,
                    updated_at=now_s,
                )
            )
            return

        self._state_dirty = False
        self._set_state(
            ModeState(
                mode=DEFAULT_MODE,
                profile=current.profile,
                env=current.env,
                map_name=None,
                map_identity=None,
                teleop_avoid=True,
                explore_route=None,
                session_id=current.session_id,
                switching=False,
                target_mode=None,
                relocalization_pending=False,
                last_error=error_message,
                updated_at=self._wall_clock(),
            ),
            notify=True,
        )

    @staticmethod
    def _artifact_path(artifact: MapArtifactIdentity, map_id: str) -> str:
        raw = str(artifact.uri or "").strip()
        if raw.startswith("file://localhost/"):
            raw = raw[len("file://localhost") :]
        elif raw.startswith("file://"):
            raw = raw[len("file://") :]
        if os.name == "nt" and len(raw) >= 3 and raw[0] == "/" and raw[1].isalpha() and raw[2] == ":":
            raw = raw[1:]
        is_abs = raw.startswith("/") or (
            os.name == "nt" and len(raw) >= 3 and raw[0].isalpha() and raw[1] == ":" and raw[2] in ("\\", "/")
        )
        if not is_abs:
            raise ModeSwitchError("invalid_map_artifact", f"Map {map_id!r} artifact path must be an absolute path", status_code=500)
        return raw

    def _find_binary(self, env_key: str, install_path: Path, build_path: Path | None, executable_name: str) -> Path | None:
        raw_env = self._environment.get(env_key)
        cache_key = (env_key, None if raw_env is None else str(raw_env))
        if cache_key in self._binary_cache:
            return self._binary_cache[cache_key]
        resolved: Path | None = None
        if raw_env is not None:
            configured = str(raw_env).strip()
            resolved = Path(configured).expanduser() if configured else None
        else:
            for candidate in (install_path, *([build_path] if build_path is not None else [])):
                if candidate.is_file() and os.access(candidate, os.X_OK):
                    resolved = candidate
                    break
            if resolved is None:
                which_path = shutil.which(executable_name)
                resolved = Path(which_path) if which_path else None
        self._binary_cache[cache_key] = resolved
        return resolved


__all__ = [
    "DEFAULT_MODE",
    "DEFAULT_PROFILE",
    "MODES",
    "PROFILES",
    "SESSION_MODE_FOR_MODE",
    "SLAM_PROFILE_FOR_MODE",
    "ModeState",
    "ModeSwitchError",
    "RuntimeModeController",
    "parse_initial_pose",
    "resolve_explore_status_path",
    "resolve_nav_status_path",
    "resolve_slam_status_path",
    "stop_native_exploration",
]
