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
        nav_commands: Any | None = None,
        nav_commands_provider: Callable[[], Any | None] | None = None,
        map_activator: Callable[[str, str | None, float], Mapping[str, Any]] | None = None,
        map_save_check: Callable[[], None] | None = None,
        recording_check: Callable[[], None] | None = None,
        explore_stop: Callable[[str], None] | None = None,
        visual_servo_stop: Callable[[str], None] | None = None,
        on_mode_changed: Callable[[ModeState], None] | None = None,
        environment: Mapping[str, str] | None = None,
        runner: Callable[..., Any] = subprocess.run,
        wall_clock: Callable[[], float] = time.time,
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
        self._environment = environment if environment is not None else os.environ
        self._runner = runner
        self._wall_clock = wall_clock
        self._nav_commands = nav_commands
        self._nav_commands_provider = nav_commands_provider
        self._map_activator = map_activator
        self._map_save_check = map_save_check
        self._recording_check = recording_check
        self._explore_stop = explore_stop
        self._visual_servo_stop = visual_servo_stop
        self._on_mode_changed = on_mode_changed
        self._binary_cache: dict[tuple[str, str | None], Path | None] = {}
        clean_map = (str(initial_map_name).strip() or None) if initial_map_name is not None else None
        self._state = ModeState(
            mode=clean_initial,
            profile=clean_profile,
            env=clean_env,
            map_name=clean_map if clean_initial in {"nav", "explore", "map"} else None,
            teleop_avoid=(clean_initial != "teleop"),
            explore_route=(("map" if clean_map else "live") if clean_initial == "explore" else None),
            session_id=str(session_id or "persistent").strip() or "persistent",
            updated_at=self._wall_clock(),
        )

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
            # Preserve active SLAM mapping when only toggling obstacle avoidance inside map mode.
            avoid_toggle_in_place = (
                current.mode == "map"
                and target_mode == "map"
                and not reset_map
                and target_map == current.map_name
                and parsed_pose is None
            )
            # Keep live odometry and local rolling map intact across mapless standby <-> nav switches.
            preserve_odometry_in_place = (
                preserve_odometry
                and not reset_map
                and current.mode in {"teleop", "teleop_avoid", "nav"}
                and current.map_name is None
                and current.map_identity is None
                and current.slam_mode == "odometry"
                and target_mode in {"teleop", "teleop_avoid", "nav"}
                and target_map is None
                and parsed_pose is None
            )
            if (
                current.mode == target_mode
                and current.map_name == target_map
                and current.teleop_avoid == effective_avoid
                and parsed_pose is None
                and not reset_map
            ):
                return current

            # Step 1: Safety preconditions (SaveMap & recording must be idle).
            self._assert_map_save_idle()
            self._assert_recording_idle()
            nav = self._nav_commands or (self._nav_commands_provider() if self._nav_commands_provider else None)
            if nav is None:
                raise ModeSwitchError("nav_commands_unavailable", "Native navigation command client is unavailable", status_code=503)

            self._set_state(
                replace(current, switching=True, target_mode=target_mode, last_error=None, updated_at=self._wall_clock()),
                notify=True,
            )

            # Step 2: Motion stop gate (stop active visual follow / exploration first, then zero-speed confirm).
            # For avoid_toggle_in_place, mapd/slamd are untouched and navd's ConfigureMode
            # executes handle_stop() atomically before updating control_mode.
            if not avoid_toggle_in_place:
                if self._visual_servo_stop is not None and not preserve_visual_servo:
                    try:
                        self._visual_servo_stop(f"mode_switch:{target_mode}")
                    except Exception as exc:
                        logger.warning("Stopping active visual servo before mode switch raised: %s", exc)
                if current.mode == "explore":
                    self._stop_active_exploration(nav, clean_reason)
                try:
                    nav.stop_motion(f"mode_switch:{target_mode}")
                except Exception as exc:
                    raise ModeSwitchError("motion_stop_failed", f"Failed to confirm zero-speed stop before mode switch: {exc}", status_code=503) from exc
                mutated_runtime = True

            # Step 3: Map & SLAM online reconfiguration.
            map_identity: MapIdentity | None = current.map_identity if avoid_toggle_in_place else None
            pcd_path = ""
            occupancy_path = ""

            if not avoid_toggle_in_place and not preserve_odometry_in_place:
                if target_mode in {"teleop", "teleop_avoid"}:
                    self._mapctl("clear")
                    self._slamctl("start-odometry", nav=nav)
                elif target_mode == "map" and target_map is None:
                    self._mapctl("clear")
                    self._slamctl("start-mapping", nav=nav)
                elif target_mode == "map":
                    assert target_map is not None
                    map_identity = self._stage_map(target_map)
                    pcd_path = self._artifact_path(pointcloud_artifact(map_identity), map_identity.map_id)
                    self._slamctl("restore-mapping", pcd_path, initial_pose=parsed_pose, timeout_s=30.0, nav=nav)
                elif target_mode == "nav" and target_map is None:
                    self._mapctl("clear")
                    self._slamctl("start-odometry", nav=nav)
                elif target_mode == "nav":
                    assert target_map is not None
                    map_identity = self._stage_map(target_map)
                    pcd_path = self._artifact_path(pointcloud_artifact(map_identity), map_identity.map_id)
                    self._slamctl("start-localization", pcd_path, initial_pose=parsed_pose, timeout_s=30.0, nav=nav)
                elif target_mode == "explore" and target_map is None:
                    self._mapctl("clear")
                    self._slamctl("start-mapping", nav=nav)
                elif target_mode == "explore":
                    assert target_map is not None
                    map_identity = self._stage_map(target_map)
                    pcd_path = self._artifact_path(pointcloud_artifact(map_identity), map_identity.map_id)
                    occupancy_path = self._artifact_path(occupancy_artifact(map_identity), map_identity.map_id)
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

            if not avoid_toggle_in_place:
                self._release_mode_switch_hold(
                    nav,
                    target_mode=target_mode,
                    wait_relocalization=use_nav_map,
                )

            # Step 5: Commit in-memory state and notify observers (SSE).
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
                last_error=None,
                updated_at=self._wall_clock(),
            )
            self._set_state(committed, notify=True)
            return committed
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

        return self.switch_mode(DEFAULT_MODE, reason=reason)

    def _set_state(self, new_state: ModeState, *, notify: bool) -> None:
        with self._state_lock:
            self._state = new_state
        if notify and self._on_mode_changed is not None:
            try:
                self._on_mode_changed(new_state)
            except Exception:
                logger.debug("mode change callback failed", exc_info=True)

    @staticmethod
    def _call_native_receipt(call: Callable[[], Any], *, fail_code: str, reject_code: str, label: str) -> None:
        try:
            receipt = call()
        except Exception as exc:
            raise ModeSwitchError(fail_code, f"{label} failed: {exc}", status_code=503) from exc
        if isinstance(receipt, Mapping) and receipt.get("accepted") is False:
            reject_reason = str(receipt.get("reason") or "rejected")
            raise ModeSwitchError(reject_code, f"{label} rejected: {reject_reason}", status_code=409, detail={"reason": reject_reason})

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

        slam_path = Path(str(self._environment.get("LINGTU_SLAM_STATUS_JSON") or "/tmp/lingtu_slam_status.json"))
        nav_path = Path(str(self._environment.get("LINGTU_NAV_STATUS_FILE") or "/dev/shm/lingtu/nav_endpoint_status.json"))
        if not slam_path.is_file() and not nav_path.is_file():
            return

        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            reloc_done = False
            try:
                slam = json.loads(slam_path.read_text(encoding="utf-8"))
                reloc_state = str(slam.get("relocalization_state") or "").strip().lower()
                if (
                    slam.get("mode") == "localization"
                    and slam.get("map_loaded") is True
                    and reloc_state in {"completed", "localized", "failed", "idle"}
                ):
                    reloc_done = True
            except (OSError, ValueError, json.JSONDecodeError):
                pass
            if reloc_done:
                time.sleep(0.25)
                try:
                    resume_fn(reason)
                except Exception:
                    logger.debug("Post-relocalization hold release failed", exc_info=True)
                return
            time.sleep(0.1)

    def _stop_active_exploration(self, nav: Any, reason: str) -> None:
        if self._explore_stop is not None:
            try:
                self._explore_stop(reason)
            except Exception as exc:
                logger.warning("Stopping active exploration before mode switch raised: %s", exc)
            return
        stop_fn = getattr(nav, "stop_exploration", None)
        if not callable(stop_fn):
            return
        status_path = Path(str(self._environment.get("LINGTU_EXPLORE_STATUS_FILE") or "/dev/shm/lingtu/explore_status.json"))
        try:
            snapshot = json.loads(status_path.read_text(encoding="utf-8"))
        except (OSError, ValueError, json.JSONDecodeError):
            return
        if isinstance(snapshot, Mapping) and snapshot.get("active") is True:
            run_id = str(snapshot.get("exploration_run_id") or "").strip()
            session_id = str(snapshot.get("product_session_id") or self.current_mode().session_id).strip()
            if run_id and session_id:
                try:
                    stop_fn(run_id, session_id, reason=reason)
                except Exception as exc:
                    logger.warning("Native stop_exploration before mode switch raised: %s", exc)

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

    def _activate_map_uds(self, operation: str, operand: str | None, timeout_s: float) -> Mapping[str, Any]:
        from runtime.endpoints.mapd import MapClient, MapClientError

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
        client = MapClient(**kwargs)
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

        steps: list[tuple[str, Callable[[], Any]]] = []
        if nav is not None:
            steps.append(("stop_motion", lambda: nav.stop_motion("mode_switch_fallback")))
        steps.append(("mapctl clear", lambda: self._mapctl("clear")))
        steps.append(("slamctl start-odometry", lambda: self._slamctl("start-odometry", timeout_s=10.0, nav=nav)))
        if nav is not None:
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
                action()
            except Exception:
                logger.warning("Fallback %s failed", label, exc_info=True)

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
]
