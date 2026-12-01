"""Unit tests for RuntimeModeController online mode switching."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import pytest

from lingtu.mode_controller import (
    DEFAULT_MODE,
    MODES,
    ModeState,
    ModeSwitchError,
    RuntimeModeController,
)
from lingtu.switch_contracts import MAP_ACTIVATION_TOKEN_SCHEMA
from message.generated.enums import NavigationControlMode


def _map_identity_payload(map_id: str, map_root: str = "/var/lib/lingtu/maps", epoch: int = 3) -> dict[str, Any]:
    return {
        "present": True,
        "map_id": map_id,
        "content_epoch": epoch,
        "frame_id": "map",
        "artifacts": [
            {"type": "POINTCLOUD", "uri": f"file://{map_root}/{map_id}/map.pcd"},
            {"type": "OCCUPANCY_2D", "uri": f"file://{map_root}/{map_id}/occupancy.bin"},
        ],
    }


@dataclass
class _FakeNavCommands:
    calls: list[tuple[str, dict[str, Any]]] = field(default_factory=list)
    fail_configure_mode: str | None = None
    reject_configure_mode: str | None = None
    reject_explore_route: str | None = None
    fail_slam_action: str | None = None

    def stop_motion(self, reason: str = "stop") -> bool:
        self.calls.append(("stop_motion", {"reason": reason}))
        return True

    def configure_mode(self, **kwargs: Any) -> dict[str, Any]:
        self.calls.append(("configure_mode", dict(kwargs)))
        if self.fail_configure_mode:
            raise RuntimeError(self.fail_configure_mode)
        if self.reject_configure_mode:
            return {"accepted": False, "reason": self.reject_configure_mode}
        return {"accepted": True, "reason": "ok"}

    def configure_exploration_route(self, **kwargs: Any) -> dict[str, Any]:
        self.calls.append(("configure_exploration_route", dict(kwargs)))
        if self.reject_explore_route:
            return {"accepted": False, "reason": self.reject_explore_route}
        return {"accepted": True, "reason": "ok"}

    def slam_command(
        self,
        action: str,
        *,
        map_path: str = "",
        initial_pose: tuple[float, ...] | None = None,
        timeout_ms: int = 20000,
    ) -> dict[str, Any]:
        self.calls.append(
            (
                "slam_command",
                {
                    "action": action,
                    "map_path": map_path,
                    "initial_pose": initial_pose,
                    "timeout_ms": timeout_ms,
                },
            )
        )
        if self.fail_slam_action == action:
            return {"success": False, "message": "map_load_failed"}
        return {"success": True, "action": action, "message": "ok"}


class _FakeMapActivator:
    def __init__(self, *, map_root: str = "/var/lib/lingtu/maps") -> None:
        self.map_root = map_root
        self.calls: list[tuple[str, str | None]] = []

    def __call__(self, operation: str, map_name: str | None, _timeout_s: float) -> dict[str, Any]:
        self.calls.append((operation, map_name))
        if operation == "clear":
            return {
                "schema_version": MAP_ACTIVATION_TOKEN_SCHEMA,
                "operation": "clear",
                "accepted": True,
                "message": "cleared",
            }
        if operation == "stage":
            assert map_name
            identity = _map_identity_payload(map_name, map_root=self.map_root)
            return {
                "schema_version": MAP_ACTIVATION_TOKEN_SCHEMA,
                "operation": "stage",
                "accepted": True,
                "target": identity,
                "active": identity,
                "changed": True,
            }
        raise AssertionError(f"Unexpected map activation op: {operation}")


def _make_controller(
    *,
    nav: _FakeNavCommands | None = None,
    activator: _FakeMapActivator | None = None,
    map_save_check: Any = None,
    recording_check: Any = None,
    explore_stop: Any = None,
    visual_servo_stop: Any = None,
    events: list[ModeState] | None = None,
) -> tuple[RuntimeModeController, _FakeNavCommands, _FakeMapActivator]:
    nav_obj = nav or _FakeNavCommands()
    act_obj = activator or _FakeMapActivator()
    controller = RuntimeModeController(
        env="sim",
        profile="standard",
        nav_commands=nav_obj,
        map_activator=act_obj,
        map_save_check=map_save_check,
        recording_check=recording_check,
        explore_stop=explore_stop,
        visual_servo_stop=visual_servo_stop,
        on_mode_changed=events.append if events is not None else None,
        environment={"NAV_MAP_DIR": "/var/lib/lingtu/maps", "LINGTU_RECORDING_BIN": ""},
    )
    return controller, nav_obj, act_obj


def test_default_state_is_teleop_avoid():
    controller, _, _ = _make_controller()
    state = controller.current_mode()
    assert state.mode == DEFAULT_MODE == "teleop_avoid"
    assert state.teleop_avoid is True
    assert state.control_mode == "teleop_avoid"
    assert state.session_mode == "idle"
    assert state.map_name is None
    assert state.to_dict()["available_modes"] == list(MODES)


def test_full_five_mode_cycle_and_map_avoid_toggle_preserves_slam():
    events: list[ModeState] = []
    stopped_explore: list[str] = []
    controller, nav, act = _make_controller(
        explore_stop=stopped_explore.append,
        events=events,
    )

    # 1. teleop_avoid -> map (live, default teleop_avoid=True)
    s_map = controller.switch_mode("map")
    assert s_map.mode == "map"
    assert s_map.teleop_avoid is True
    assert s_map.map_save_allowed is True
    assert nav.calls[0] == ("stop_motion", {"reason": "mode_switch:map"})
    assert nav.calls[1] == (
        "slam_command",
        {"action": "start-mapping", "map_path": "", "initial_pose": None, "timeout_ms": 20000},
    )
    assert nav.calls[2][1]["control_mode"] == int(NavigationControlMode.TELEOP_AVOID)
    assert nav.calls[2][1]["teleop_local_planner"] is True
    assert act.calls[-1] == ("clear", None)

    # 2. Toggle teleop_avoid off inside map mode WITHOUT resetting SLAM or calling mapd!
    act_count_before = len(act.calls)
    slam_count_before = sum(1 for name, _ in nav.calls if name == "slam_command")
    s_map_raw = controller.switch_mode("map", teleop_avoid=False)
    assert s_map_raw.mode == "map"
    assert s_map_raw.teleop_avoid is False
    assert s_map_raw.control_mode == "teleop"
    assert len(act.calls) == act_count_before
    assert sum(1 for name, _ in nav.calls if name == "slam_command") == slam_count_before
    assert nav.calls[-1][1]["control_mode"] == int(NavigationControlMode.TELEOP)
    assert nav.calls[-1][1]["teleop_local_planner"] is False

    # 3. Resume mapping from existing saved map with initial pose
    s_resume = controller.switch_mode("map", map_name="office", initial_pose=(1.0, 2.0, 0.5))
    assert s_resume.mode == "map"
    assert s_resume.map_name == "office"
    assert act.calls[-1] == ("stage", "office")
    slam_calls = [args for name, args in nav.calls if name == "slam_command"]
    assert slam_calls[-1] == {
        "action": "restore-mapping",
        "map_path": "/var/lib/lingtu/maps/office/map.pcd",
        "initial_pose": (1.0, 2.0, 0.5),
        "timeout_ms": 30000,
    }

    # 4. Switch to nav on saved map
    s_nav = controller.switch_mode("nav", map_name="office")
    assert s_nav.mode == "nav"
    assert s_nav.map_name == "office"
    assert s_nav.map_identity is not None and s_nav.map_identity.content_epoch == 3
    assert s_nav.map_save_allowed is False
    assert nav.calls[-1][1]["control_mode"] == int(NavigationControlMode.AUTONOMY)
    assert nav.calls[-1][1]["teleop_local_planner"] is True
    assert nav.calls[-1][1]["map_path"] == "/var/lib/lingtu/maps/office/map.pcd"
    assert nav.calls[-1][1]["map_id"] == "office"
    assert nav.calls[-1][1]["map_content_epoch"] == 3

    # 5. Switch to explore (live route)
    s_exp_live = controller.switch_mode("explore")
    assert s_exp_live.mode == "explore"
    assert s_exp_live.explore_route == "live"
    assert s_exp_live.map_save_allowed is True
    assert nav.calls[-1][0] == "configure_exploration_route"
    assert nav.calls[-1][1]["route"] == "live"
    assert nav.calls[-1][1]["occupancy_path"] == ""

    # 6. Switch from explore(live) to explore(map) -> stops explore first
    s_exp_map = controller.switch_mode("explore", map_name="office")
    assert stopped_explore == ["operator_switch"]
    assert s_exp_map.explore_route == "map"
    assert s_exp_map.map_save_allowed is False
    assert nav.calls[-1][0] == "configure_exploration_route"
    assert nav.calls[-1][1]["route"] == "map"
    assert nav.calls[-1][1]["occupancy_path"] == "/var/lib/lingtu/maps/office/occupancy.bin"

    # 7. Switch to pure teleop
    s_teleop = controller.switch_mode("teleop")
    assert s_teleop.mode == "teleop"
    assert s_teleop.teleop_avoid is False
    assert nav.calls[-1][1]["control_mode"] == int(NavigationControlMode.TELEOP)
    assert nav.calls[-1][1]["teleop_local_planner"] is False

    # 8. stop_to_standby returns to teleop_avoid
    s_standby = controller.stop_to_standby()
    assert s_standby.mode == "teleop_avoid"
    assert s_standby.teleop_avoid is True
    assert len(events) >= 8


def test_validation_and_safety_preconditions_block_switch():
    controller, nav, _ = _make_controller()
    with pytest.raises(ModeSwitchError) as exc_nav:
        controller.switch_mode("nav")
    assert exc_nav.value.code == "map_name_required"
    assert exc_nav.value.status_code == 400
    assert nav.calls == []

    with pytest.raises(ModeSwitchError) as exc_pose:
        controller.switch_mode("map", initial_pose=(1.0, 2.0, 0.0))
    assert exc_pose.value.code == "initial_pose_requires_map"

    with pytest.raises(ModeSwitchError) as exc_conflict:
        controller.switch_mode("teleop", teleop_avoid=True)
    assert exc_conflict.value.code == "conflicting_teleop_avoid"

    def _save_busy() -> None:
        raise RuntimeError("map_save_in_progress: active save")

    c_save, nav_save, _ = _make_controller(map_save_check=_save_busy)
    with pytest.raises(ModeSwitchError) as exc_save:
        c_save.switch_mode("map")
    assert exc_save.value.code == "map_save_in_progress"
    assert exc_save.value.status_code == 409
    assert nav_save.calls == []

    def _rec_busy() -> None:
        raise RuntimeError("recording_in_progress: active")

    c_rec, nav_rec, _ = _make_controller(recording_check=_rec_busy)
    with pytest.raises(ModeSwitchError) as exc_rec:
        c_rec.switch_mode("map")
    assert exc_rec.value.code == "recording_in_progress"
    assert nav_rec.calls == []


def test_failure_during_switch_falls_back_to_safe_teleop_avoid():
    nav = _FakeNavCommands(fail_slam_action="start-localization")
    controller, _, act = _make_controller(nav=nav)

    with pytest.raises(ModeSwitchError) as exc:
        controller.switch_mode("nav", map_name="office")
    assert exc.value.code == "slamctl_start-localization_rejected"

    state = controller.current_mode()
    assert state.mode == "teleop_avoid"
    assert state.teleop_avoid is True
    assert state.map_name is None
    assert state.switching is False
    assert state.last_error is not None
    assert nav.calls[-1][0] == "configure_mode"
    assert nav.calls[-1][1]["control_mode"] == int(NavigationControlMode.TELEOP_AVOID)
    assert nav.calls[-1][1]["teleop_local_planner"] is True
    assert act.calls[-1] == ("clear", None)
    assert nav.calls[-2][0] == "slam_command"
    assert nav.calls[-2][1]["action"] == "start-odometry"


def test_find_binary_caches_which_lookup_and_respects_empty_override(monkeypatch: pytest.MonkeyPatch):
    which_calls: list[str] = []

    def _fake_which(name: str) -> str | None:
        which_calls.append(name)
        return None

    monkeypatch.setattr("lingtu.mode_controller.shutil.which", _fake_which)

    controller_disabled = RuntimeModeController(
        env="sim",
        profile="standard",
        nav_commands=_FakeNavCommands(),
        map_activator=_FakeMapActivator(),
        environment={"LINGTU_RECORDING_BIN": ""},
    )
    assert controller_disabled._find_binary(
        "LINGTU_RECORDING_BIN", Path("/nonexistent/lingtu_recorder"), None, "lingtu_recorder"
    ) is None
    assert which_calls == []

    controller_unset = RuntimeModeController(
        env="sim",
        profile="standard",
        nav_commands=_FakeNavCommands(),
        map_activator=_FakeMapActivator(),
        environment={},
    )
    assert controller_unset._find_binary(
        "LINGTU_RECORDING_BIN", Path("/nonexistent/lingtu_recorder"), None, "lingtu_recorder"
    ) is None
    assert controller_unset._find_binary(
        "LINGTU_RECORDING_BIN", Path("/nonexistent/lingtu_recorder"), None, "lingtu_recorder"
    ) is None
    assert which_calls == ["lingtu_recorder"]


def test_default_map_activator_calls_mapd_uds(monkeypatch: pytest.MonkeyPatch, tmp_path: Path):
    fake_sock = tmp_path / "mapd.sock"
    uds_calls: list[tuple[str, dict[str, Any]]] = []

    class _FakeMapClient:
        def __init__(self, socket_path: str | None = None, *, timeout_s: float = 1.0) -> None:
            self.socket_path = socket_path
            self.timeout_s = timeout_s

        def service(self, action: str, **kwargs: Any) -> dict[str, Any]:
            uds_calls.append((action, dict(kwargs)))
            identity = _map_identity_payload(str(kwargs.get("map_id") or ""))
            if action == "get_record":
                return {
                    "action": "get_record",
                    "success": True,
                    "record": {
                        "map_id": identity["map_id"],
                        "content_epoch": identity["content_epoch"],
                        "scope": {"frame_id": identity["frame_id"]},
                        "health": {"activation_ready": True, "blockers": []},
                        "artifacts": identity["artifacts"],
                    },
                }
            return {
                "schema_version": MAP_ACTIVATION_TOKEN_SCHEMA,
                "operation": "stage",
                "accepted": True,
                "target": identity,
                "active": identity,
                "changed": True,
            }

    monkeypatch.setattr("runtime.endpoints.mapd.MapClient", _FakeMapClient)
    controller = RuntimeModeController(
        env="sim",
        profile="standard",
        nav_commands=_FakeNavCommands(),
        environment={
            "NAV_MAP_DIR": "/var/lib/lingtu/maps",
            "LINGTU_MAPD_QUERY_SOCKET": str(fake_sock),
            "LINGTU_RECORDING_BIN": "",
        },
    )
    state = controller.switch_mode("nav", map_name="office")
    assert state.mode == "nav" and state.map_name == "office"
    assert uds_calls == [
        ("get_record", {"map_id": "office"}),
        (
            "activate_map",
            {
                "operation": "stage",
                "map_id": "office",
                "caller": "mode-controller",
                "reason": "product switch map activation",
            },
        ),
    ]


def test_mode_switch_cancels_visual_servo_before_stop_motion_except_in_place_avoid_toggle():
    order: list[tuple[str, str]] = []

    class _OrderedNavCommands(_FakeNavCommands):
        def stop_motion(self, reason: str = "stop") -> bool:
            order.append(("stop_motion", reason))
            return super().stop_motion(reason=reason)

    nav = _OrderedNavCommands()
    controller, _, _ = _make_controller(
        nav=nav,
        visual_servo_stop=lambda reason: order.append(("visual_servo_stop", reason)),
    )

    controller.switch_mode("nav", map_name="office")
    assert order == [
        ("visual_servo_stop", "mode_switch:nav"),
        ("stop_motion", "mode_switch:nav"),
    ]

    order.clear()
    controller.switch_mode("map")
    assert order == [
        ("visual_servo_stop", "mode_switch:map"),
        ("stop_motion", "mode_switch:map"),
    ]

    # Toggling teleop_avoid in place inside map mode does not reset motion or visual tasks.
    order.clear()
    controller.switch_mode("map", teleop_avoid=False)
    assert order == []

    controller.stop_to_standby(reason="operator_stop")
    assert order == [
        ("visual_servo_stop", "mode_switch:teleop_avoid"),
        ("stop_motion", "mode_switch:teleop_avoid"),
    ]


# Verify SLAM-reconfiguration switches release navd's map_frame_jump hold after configure_mode.
def test_switch_releases_frame_jump_hold():
    resumed: list[str] = []

    class _HoldAwareNav(_FakeNavCommands):
        def resume_autonomy_with_receipt(self, reason: str = "resume") -> dict[str, Any]:
            resumed.append(reason)
            return {"accepted": True, "reason": "autonomy_resume_ready"}

    controller, _, _ = _make_controller(nav=_HoldAwareNav())
    controller.switch_mode("nav", map_name="office")
    assert resumed == ["mode_switch:nav"]

    resumed.clear()
    controller.switch_mode("map")
    assert resumed == ["mode_switch:map"]

    # In-place avoid toggle inside map mode does not rebase SLAM or call resume.
    resumed.clear()
    controller.switch_mode("map", teleop_avoid=False)
    assert resumed == []


# Explicit allow_mapless enters live-odometry nav autonomy without a saved map,
# while bare switch_mode("nav") keeps requiring map_name.
def test_nav_mode_allow_mapless():
    controller, nav, act = _make_controller()
    with pytest.raises(ModeSwitchError) as exc:
        controller.switch_mode("nav")
    assert exc.value.code == "map_name_required"

    state = controller.switch_mode("nav", allow_mapless=True)
    assert state.mode == "nav"
    assert state.map_name is None
    assert state.slam_mode == "odometry"
    assert state.control_mode == "autonomy"
    assert act.calls[-1] == ("clear", None)
    assert ("slam_command", {"action": "start-odometry", "map_path": "", "initial_pose": None, "timeout_ms": 20000}) in nav.calls
    cfg_call = [args for name, args in nav.calls if name == "configure_mode"][-1]
    assert cfg_call["control_mode"] == int(NavigationControlMode.AUTONOMY)
    assert cfg_call["map_path"] == ""
    assert cfg_call["map_id"] == ""


# In-place mapless follow switch preserves live odometry and active visual servo.
def test_preserve_odometry_and_visual_servo_for_follow():
    stopped_servo: list[str] = []
    controller, nav, act = _make_controller(visual_servo_stop=stopped_servo.append)

    state = controller.switch_mode(
        "nav",
        allow_mapless=True,
        preserve_visual_servo=True,
        preserve_odometry=True,
        reason="visual_follow_auto_start",
    )
    assert state.mode == "nav"
    assert state.map_name is None
    assert state.slam_mode == "odometry"
    assert stopped_servo == []
    assert act.calls == []
    assert not any(name == "slam_command" for name, _ in nav.calls)
    assert nav.calls[-1][0] == "configure_mode"
    assert nav.calls[-1][1]["control_mode"] == int(NavigationControlMode.AUTONOMY)

    restored = controller.switch_mode(
        "teleop_avoid",
        preserve_visual_servo=True,
        preserve_odometry=True,
        reason="visual_follow_stopped",
    )
    assert restored.mode == "teleop_avoid"
    assert act.calls == []
    assert not any(name == "slam_command" for name, _ in nav.calls)
    assert nav.calls[-1][1]["control_mode"] == int(NavigationControlMode.TELEOP_AVOID)


# Post-relocalization hold release runs asynchronously so nav switch returns immediately.
def test_nav_switch_releases_hold_async(tmp_path):
    import json
    import time

    slam_status = tmp_path / "slam_status.json"
    slam_status.write_text(
        json.dumps({"mode": "odometry", "map_loaded": False, "relocalization_state": "idle"}),
        encoding="utf-8",
    )
    resumed: list[str] = []

    class _HoldAwareNav(_FakeNavCommands):
        def resume_autonomy_with_receipt(self, reason: str = "resume") -> dict[str, Any]:
            resumed.append(reason)
            return {"accepted": True, "reason": "autonomy_resume_ready"}

    controller = RuntimeModeController(
        env="sim",
        profile="standard",
        nav_commands=_HoldAwareNav(),
        map_activator=_FakeMapActivator(),
        environment={
            "NAV_MAP_DIR": "/var/lib/lingtu/maps",
            "LINGTU_RECORDING_BIN": "",
            "LINGTU_SLAM_STATUS_FILE": str(slam_status),
        },
    )
    t0 = time.monotonic()
    state = controller.switch_mode("nav", map_name="office")
    elapsed = time.monotonic() - t0
    assert state.mode == "nav"
    assert elapsed < 0.8
    assert resumed == ["mode_switch:nav"]

    # Advancing slam_status to localized triggers the background second hold release.
    slam_status.write_text(
        json.dumps({"mode": "localization", "map_loaded": True, "relocalization_state": "localized", "stamp_s": 42.0}),
        encoding="utf-8",
    )
    deadline = time.monotonic() + 2.0
    while len(resumed) < 2 and time.monotonic() < deadline:
        time.sleep(0.05)
    assert len(resumed) == 2




