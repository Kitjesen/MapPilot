"""Unit tests for RuntimeModeController online mode switching."""

from __future__ import annotations

import json
import time
from collections.abc import Callable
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

pytestmark = pytest.mark.usefixtures("mock_nav_stop_confirmation")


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
    stop_status: Callable[[str, str], bool] | None = None

    def stop_motion(self, reason: str = "stop", *, request_id: str = "") -> bool:
        self.calls.append(("stop_motion", {"reason": reason}))
        return self.stop_status(reason, request_id) if self.stop_status is not None else True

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
    nav_status: Path | None = None,
    desired_state_path: Path | None = None,
) -> tuple[RuntimeModeController, _FakeNavCommands, _FakeMapActivator]:
    nav_obj = nav or _FakeNavCommands()
    act_obj = activator or _FakeMapActivator()
    environment = {"NAV_MAP_DIR": "/var/lib/lingtu/maps", "LINGTU_RECORDING_BIN": ""}
    if nav_status is not None:
        environment["LINGTU_NAV_STATUS_FILE"] = str(nav_status)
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
        environment=environment,
        desired_state_path=desired_state_path,
    )
    return controller, nav_obj, act_obj


@pytest.fixture
def live_stop_confirmation(monkeypatch, mock_nav_stop_confirmation):
    import lingtu.mode_controller as mc

    monkeypatch.setattr(RuntimeModeController, "_wait_for_stop", mock_nav_stop_confirmation)
    monkeypatch.setattr(mc, "_STOP_CONFIRMATION_TIMEOUT_S", 0.1)


def _write_stop_evidence(path: Path, request_id: str, state: str = "CONFIRMED", *, age_s: float = 0.0) -> None:
    payload = {
        "stamp_s": time.time() - age_s,
        "motion_stop_evidence": {"request_id": request_id, "state": state},
    }
    path.write_text(json.dumps(payload), encoding="utf-8")


@pytest.mark.parametrize("result", ["old_request", "pending", "stale", "missing", "rejected"])
def test_switch_requires_stop_proof(result, tmp_path, live_stop_confirmation):
    status_path = tmp_path / "nav.status.json"

    def publish_stop(_reason: str, request_id: str) -> bool:
        assert request_id
        if result == "rejected":
            return False
        if result == "old_request":
            _write_stop_evidence(status_path, "previous-stop")
        elif result == "pending":
            _write_stop_evidence(status_path, request_id, "PENDING")
        elif result == "stale":
            _write_stop_evidence(status_path, request_id, age_s=2.0)
        return True

    nav = _FakeNavCommands(stop_status=publish_stop)
    controller, _, activator = _make_controller(nav=nav, nav_status=status_path)
    with pytest.raises(ModeSwitchError) as exc:
        controller.switch_mode("map")

    assert exc.value.code == "motion_stop_failed"
    assert nav.calls == [("stop_motion", {"reason": "mode_switch:map"})]
    assert activator.calls == []
    assert controller.current_mode().mode == "teleop_avoid"
    assert controller.current_mode().last_error == exc.value.message
    assert controller.current_mode().switching is False


def test_fallback_requires_new_stop(tmp_path, live_stop_confirmation):
    status_path = tmp_path / "nav.status.json"
    stop_ids = []

    def publish_stop(reason: str, request_id: str) -> bool:
        stop_ids.append(request_id)
        if reason != "mode_switch_fallback":
            _write_stop_evidence(status_path, request_id)
        return True

    nav = _FakeNavCommands(stop_status=publish_stop)
    controller, _, activator = _make_controller(nav=nav, nav_status=status_path)
    assert controller.switch_mode("map").mode == "map"
    nav.fail_configure_mode = "navd_error"
    nav.calls.clear()
    activator.calls.clear()

    with pytest.raises(ModeSwitchError, match="navd_error"):
        controller.switch_mode("nav", allow_mapless=True)

    assert len(set(stop_ids)) == len(stop_ids) == 3
    assert [name for name, _ in nav.calls] == ["stop_motion", "slam_command", "configure_mode", "stop_motion"]
    assert activator.calls == [("clear", None)]
    state = controller.current_mode()
    assert state.mode == "map"
    assert state.last_error is not None
    assert "standby fallback incomplete" in state.last_error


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
        def stop_motion(self, reason: str = "stop", *, request_id: str = "") -> bool:
            order.append(("stop_motion", reason))
            return super().stop_motion(reason=reason, request_id=request_id)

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


# Same-mode switch re-configures navd without resetting SLAM when navd restarted into standby.
def test_same_mode_resyncs_restarted_navd(tmp_path):
    import json
    import time

    nav_status = tmp_path / "nav_status.json"
    nav = _FakeNavCommands()
    act = _FakeMapActivator()
    controller = RuntimeModeController(
        env="real",
        profile="semantic",
        nav_commands=nav,
        map_activator=act,
        environment={
            "NAV_MAP_DIR": "/var/lib/lingtu/maps",
            "LINGTU_RECORDING_BIN": "",
            "LINGTU_NAV_STATUS_FILE": str(nav_status),
        },
    )
    controller.switch_mode("nav", map_name="office")
    nav.calls.clear()
    act.calls.clear()

    # Simulate lt-nav restart: navd reverted to teleop_avoid with empty map_path.
    nav_status.write_text(
        json.dumps({
            "control_mode": "teleop_avoid",
            "map_path": "",
            "map_id": "office",
            "stamp_s": time.time(),
        }),
        encoding="utf-8",
    )
    resynced = controller.switch_mode("nav", map_name="office", reason="resync_check")
    assert resynced.mode == "nav"
    assert resynced.map_name == "office"
    assert act.calls == []
    assert not any(name == "slam_command" for name, _ in nav.calls)
    cfg_calls = [args for name, args in nav.calls if name == "configure_mode"]
    assert len(cfg_calls) == 1
    assert cfg_calls[0]["control_mode"] == int(NavigationControlMode.AUTONOMY)
    assert cfg_calls[0]["map_path"].endswith("/office/map.pcd")


# Re-selecting nav or map reconfigures slamd and navd when lt-slam restarted into odometry.
def test_same_mode_resyncs_restarted_slam(tmp_path):
    import json
    import time

    slam_status = tmp_path / "slam_status.json"
    nav_status = tmp_path / "nav_status.json"
    nav = _FakeNavCommands()
    act = _FakeMapActivator()
    controller = RuntimeModeController(
        env="real",
        profile="semantic",
        nav_commands=nav,
        map_activator=act,
        environment={
            "NAV_MAP_DIR": "/var/lib/lingtu/maps",
            "LINGTU_RECORDING_BIN": "",
            "LINGTU_SLAM_STATUS_FILE": str(slam_status),
            "LINGTU_NAV_STATUS_FILE": str(nav_status),
        },
    )
    controller.switch_mode("nav", map_name="office")
    nav.calls.clear()
    act.calls.clear()

    # navd looks in sync on office, while lt-slam restarted into odometry without map_loaded.
    now = time.time()
    nav_status.write_text(
        json.dumps({
            "control_mode": "autonomy",
            "map_path": "/var/lib/lingtu/maps/office/map.pcd",
            "map_id": "office",
            "stamp_s": now,
        }),
        encoding="utf-8",
    )
    slam_status.write_text(
        json.dumps({
            "alive": True,
            "mode": "odometry",
            "map_loaded": False,
            "snapshot_written_at_s": now,
        }),
        encoding="utf-8",
    )
    recovered = controller.switch_mode("nav", map_name="office", reason="slam_recover")
    assert recovered.mode == "nav"
    assert recovered.map_name == "office"
    assert act.calls == [("stage", "office")]
    slam_calls = [args for name, args in nav.calls if name == "slam_command"]
    assert len(slam_calls) == 1
    assert slam_calls[0]["action"] == "start-localization"
    assert any(name == "configure_mode" for name, _ in nav.calls)

    # Also recover map mode when lt-slam restarted into odometry (must not no-op or skip SLAM).
    controller.switch_mode("map")
    nav.calls.clear()
    act.calls.clear()
    now = time.time()
    nav_status.write_text(
        json.dumps({"control_mode": "teleop_avoid", "map_path": "", "map_id": "", "stamp_s": now}),
        encoding="utf-8",
    )
    slam_status.write_text(
        json.dumps({"alive": True, "mode": "odometry", "map_loaded": False, "snapshot_written_at_s": now}),
        encoding="utf-8",
    )
    recovered_map = controller.switch_mode("map", reason="slam_map_recover")
    assert recovered_map.mode == "map"
    assert act.calls == [("clear", None)]
    slam_calls = [args for name, args in nav.calls if name == "slam_command"]
    assert len(slam_calls) == 1
    assert slam_calls[0]["action"] == "start-mapping"


# Non-explore switches and stop_to_standby must stop active native explore even if controller mode drifted.
def test_switch_stops_active_native_explore(tmp_path):
    import json
    import time

    explore_status = tmp_path / "explore_status.json"

    class _ExploreNav(_FakeNavCommands):
        def stop_exploration(self, run_id: str, session_id: str, *, reason: str = "stop") -> dict[str, Any]:
            self.calls.append(("stop_exploration", {"run_id": run_id, "session_id": session_id, "reason": reason}))
            return {"accepted": True, "reason": "ok"}

    # 1. With explore_stop callback, leaving nav stops active native exploration first.
    hook_calls: list[str] = []
    nav1 = _ExploreNav()
    ctrl1 = RuntimeModeController(
        env="real",
        profile="standard",
        initial_mode="nav",
        initial_map_name="office",
        nav_commands=nav1,
        map_activator=_FakeMapActivator(),
        explore_stop=hook_calls.append,
        environment={
            "NAV_MAP_DIR": "/var/lib/lingtu/maps",
            "LINGTU_RECORDING_BIN": "",
            "LINGTU_EXPLORE_STATUS_FILE": str(explore_status),
        },
    )
    explore_status.write_text(
        json.dumps({
            "active": True,
            "state": "executing",
            "exploration_run_id": "run-1",
            "product_session_id": "persistent",
            "stamp_s": time.time(),
        }),
        encoding="utf-8",
    )
    ctrl1.stop_to_standby(reason="operator_stop")
    assert hook_calls == ["operator_stop"]

    # 2. Standalone without explore_stop callback: even in teleop_avoid, stop_to_standby stops active explorer.
    nav2 = _ExploreNav()
    ctrl2 = RuntimeModeController(
        env="real",
        profile="standard",
        initial_mode="teleop_avoid",
        nav_commands=nav2,
        map_activator=_FakeMapActivator(),
        environment={
            "NAV_MAP_DIR": "/var/lib/lingtu/maps",
            "LINGTU_RECORDING_BIN": "",
            "LINGTU_EXPLORE_STATUS_FILE": str(explore_status),
        },
    )
    explore_status.write_text(
        json.dumps({
            "active": True,
            "state": "planning",
            "exploration_run_id": "run-7",
            "product_session_id": "persistent",
            "stamp_s": time.time(),
        }),
        encoding="utf-8",
    )
    ctrl2.stop_to_standby(reason="operator_stop")
    assert nav2.calls[0] == (
        "stop_exploration",
        {"run_id": "run-7", "session_id": "persistent", "reason": "operator_stop"},
    )
    assert nav2.calls[1] == ("stop_motion", {"reason": "mode_switch:teleop_avoid"})

    # 3. Stale explore status is ignored: same-mode switch stays a no-op, while stop_to_standby confirms stop.
    nav2.calls.clear()
    explore_status.write_text(
        json.dumps({
            "active": True,
            "state": "planning",
            "exploration_run_id": "run-old",
            "product_session_id": "persistent",
            "stamp_s": time.time() - 60.0,
        }),
        encoding="utf-8",
    )
    ctrl2.switch_mode("teleop_avoid")
    assert nav2.calls == []
    ctrl2.stop_to_standby(reason="operator_stop")
    assert nav2.calls == [("stop_motion", {"reason": "operator_stop"})]


# Failed or timed-out relocalization keeps navd HELD and surfaces explicit error state.
def test_reloc_fail_timeout_keep_hold(tmp_path, monkeypatch):
    import json
    import time

    import lingtu.mode_controller as mc

    monkeypatch.setattr(mc, "_RELOC_HOLD_TIMEOUT_S", 0.35)
    monkeypatch.setattr(mc, "_RELOC_POLL_INTERVAL_S", 0.03)
    monkeypatch.setattr(mc, "_RELOC_SETTLE_DELAY_S", 0.03)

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

    # 1. relocalization_state="failed" must NOT release hold and must expose relocalization_failed.
    state = controller.switch_mode("nav", map_name="office")
    assert state.relocalization_pending is True
    slam_status.write_text(
        json.dumps({
            "mode": "localization",
            "map_loaded": True,
            "relocalization_state": "failed",
            "last_relocalization_message": "icp_diverged",
            "stamp_s": 10.0,
        }),
        encoding="utf-8",
    )
    deadline = time.monotonic() + 1.5
    while controller.current_mode().last_error is None and time.monotonic() < deadline:
        time.sleep(0.03)
    failed_state = controller.current_mode()
    assert failed_state.relocalization_pending is True
    assert failed_state.last_error == "relocalization_failed: icp_diverged"
    assert len(resumed) == 1

    # 2. Relocalization timeout keeps hold and records relocalization_timeout.
    resumed.clear()
    slam_status.write_text(
        json.dumps({"mode": "odometry", "map_loaded": False, "relocalization_state": "running"}),
        encoding="utf-8",
    )
    controller.switch_mode("teleop_avoid")
    resumed.clear()
    controller.switch_mode("nav", map_name="office")
    deadline = time.monotonic() + 1.5
    while controller.current_mode().last_error is None and time.monotonic() < deadline:
        time.sleep(0.03)
    timeout_state = controller.current_mode()
    assert timeout_state.relocalization_pending is True
    assert timeout_state.last_error == "relocalization_timeout"
    assert len(resumed) == 1

    # 3. Manual relocalization success releases navd hold and clears timeout error.
    released = controller.notify_relocalization_succeeded(reason="manual_relocalize:global")
    assert released.relocalization_pending is False
    assert released.last_error is None
    assert resumed[-1] == "manual_relocalize:global"
    assert len(resumed) == 2


# Incomplete standby fallback preserves error state instead of writing clean teleop_avoid.
def test_fallback_failure_keeps_error():
    nav = _FakeNavCommands(fail_configure_mode="navd_down")
    controller, _, _ = _make_controller(nav=nav)

    # Switch to map first so current mode is not teleop_avoid.
    nav.fail_configure_mode = None
    controller.switch_mode("map")
    assert controller.current_mode().mode == "map"

    # Now fail configure_mode on switch AND during fallback.
    nav.fail_configure_mode = "navd_down"
    with pytest.raises(ModeSwitchError):
        controller.switch_mode("nav", map_name="office")

    state = controller.current_mode()
    assert state.mode == "map"
    assert state.switching is False
    assert state.last_error is not None
    assert "standby fallback incomplete" in state.last_error

    # Once navd recovers, retrying the same mode reconfigures daemons instead of no-oping.
    nav.fail_configure_mode = None
    nav.calls.clear()
    recovered = controller.switch_mode("map")
    assert recovered.mode == "map"
    assert recovered.last_error is None
    assert any(name == "configure_mode" for name, _ in nav.calls)


# Configured nav status path that is missing or stale must not false-positive as in sync.
def test_nav_sync_rejects_missing_stale(tmp_path):
    import json
    import time

    nav_status = tmp_path / "nav_status.json"
    nav = _FakeNavCommands()
    controller = RuntimeModeController(
        env="real",
        profile="standard",
        nav_commands=nav,
        map_activator=_FakeMapActivator(),
        environment={
            "NAV_MAP_DIR": "/var/lib/lingtu/maps",
            "LINGTU_RECORDING_BIN": "",
            "LINGTU_NAV_STATUS_FILE": str(nav_status),
        },
    )

    # Missing file on explicit status path triggers resync instead of no-op.
    controller.switch_mode("teleop_avoid")
    assert len([c for c in nav.calls if c[0] == "configure_mode"]) == 1

    # Stale file also triggers resync.
    nav.calls.clear()
    nav_status.write_text(
        json.dumps({"control_mode": "teleop_avoid", "stamp_s": time.time() - 30.0}),
        encoding="utf-8",
    )
    controller.switch_mode("teleop_avoid")
    assert len([c for c in nav.calls if c[0] == "configure_mode"]) == 1

    # Fresh matching file stays a no-op.
    nav.calls.clear()
    nav_status.write_text(
        json.dumps({"control_mode": "teleop_avoid", "stamp_s": time.time()}),
        encoding="utf-8",
    )
    controller.switch_mode("teleop_avoid")
    assert nav.calls == []


# Switching teleop <-> teleop_avoid confirms zero-speed stop and toggles navd without resetting mapd/slamd.
def test_teleop_avoid_toggle_in_place():
    controller, nav, act = _make_controller()

    s_raw = controller.switch_mode("teleop", reason="operator_switch")
    assert s_raw.mode == "teleop"
    assert s_raw.teleop_avoid is False
    assert act.calls == []
    assert [name for name, _ in nav.calls] == ["stop_motion", "configure_mode"]
    assert nav.calls[1][1]["control_mode"] == int(NavigationControlMode.TELEOP)

    nav.calls.clear()
    s_avoid = controller.switch_mode("teleop_avoid", reason="operator_switch")
    assert s_avoid.mode == "teleop_avoid"
    assert s_avoid.teleop_avoid is True
    assert act.calls == []
    assert [name for name, _ in nav.calls] == ["stop_motion", "configure_mode"]
    assert nav.calls[1][1]["control_mode"] == int(NavigationControlMode.TELEOP_AVOID)

    # Explicit stop_to_standby from teleop also confirms zero-speed stop without redundant map/slam reset.
    controller.switch_mode("teleop", reason="operator_switch")
    nav.calls.clear()
    s_stop = controller.stop_to_standby(reason="operator_stop")
    assert s_stop.mode == "teleop_avoid"
    assert act.calls == []
    assert [name for name, _ in nav.calls] == ["stop_motion", "configure_mode"]


# Entering nav with a saved map prewarms navd before waiting on slamd map loading.
def test_nav_switch_prewarms_before_slam():
    class _PrewarmNav(_FakeNavCommands):
        def prewarm_map(self, **kwargs: Any) -> dict[str, Any]:
            self.calls.append(("prewarm_map", dict(kwargs)))
            return {"accepted": True, "reason": "prewarm_scheduled"}

    nav = _PrewarmNav()
    controller, _, _ = _make_controller(nav=nav)
    controller.switch_mode("nav", map_name="office")
    names = [name for name, _ in nav.calls]
    assert names.index("prewarm_map") < names.index("slam_command")
    assert names.index("slam_command") < names.index("configure_mode")


# Idempotent same-mode switch must not cancel a live relocalization hold-release watcher.
def test_idempotent_switch_preserves_reloc_watcher(tmp_path, monkeypatch):
    import lingtu.mode_controller as mc

    monkeypatch.setattr(mc, "_RELOC_POLL_INTERVAL_S", 0.03)
    monkeypatch.setattr(mc, "_RELOC_SETTLE_DELAY_S", 0.03)
    slam_status = tmp_path / "slam_status.json"
    slam_status.write_text(
        json.dumps({"mode": "odometry", "map_loaded": False, "relocalization_state": "idle"}),
        encoding="utf-8",
    )
    resumed: list[str] = []

    class _HoldNav(_FakeNavCommands):
        def resume_autonomy_with_receipt(self, reason: str = "resume") -> dict[str, Any]:
            resumed.append(reason)
            return {"accepted": True, "reason": "ok"}

    controller = RuntimeModeController(
        env="sim",
        profile="standard",
        nav_commands=_HoldNav(),
        map_activator=_FakeMapActivator(),
        environment={
            "NAV_MAP_DIR": "/var/lib/lingtu/maps",
            "LINGTU_RECORDING_BIN": "",
            "LINGTU_SLAM_STATUS_FILE": str(slam_status),
        },
    )
    state = controller.switch_mode("nav", map_name="office")
    assert state.relocalization_pending is True
    assert controller._hold_release_cancel is not None

    # Keep slamd in localization/relocalizing so the repeated request hits the idempotent no-op path.
    slam_status.write_text(
        json.dumps({
            "alive": True,
            "mode": "localization",
            "map_loaded": True,
            "relocalization_state": "running",
            "source_epoch": 1,
            "stamp_s": time.time(),
        }),
        encoding="utf-8",
    )
    watcher_cancel = controller._hold_release_cancel
    same = controller.switch_mode("nav", map_name="office")
    assert same.relocalization_pending is True
    assert watcher_cancel.is_set() is False

    # Now simulate relocalization completion and confirm the preserved watcher releases hold.
    slam_status.write_text(
        json.dumps({
            "mode": "localization",
            "map_loaded": True,
            "relocalization_state": "localized",
            "source_epoch": 2,
            "stamp_s": time.time(),
        }),
        encoding="utf-8",
    )
    deadline = time.monotonic() + 2.0
    while controller.current_mode().relocalization_pending and time.monotonic() < deadline:
        time.sleep(0.03)
    assert controller.current_mode().relocalization_pending is False
    assert resumed == ["mode_switch:nav", "mode_switch:nav"]


# Monotonic boottime_ns keeps stop confirmation and sync checks immune to NTP wall-clock jumps.
def test_boottime_resists_wall_clock_jump(tmp_path: Path, live_stop_confirmation) -> None:
    nav_status = tmp_path / "nav_status.json"
    bt_ns = 500_000_000_000
    wall_s = 1_700_000_000.0

    def write_stop(_reason: str, req_id: str) -> bool:
        # Deliberately write a stale wall-clock stamp (+600s behind jumped wall_clock)
        # while boottime_ns stays fresh.
        nav_status.write_text(
            json.dumps({
                "stamp_s": wall_s - 600.0,
                "boottime_ns": bt_ns - 50_000_000,
                "boot_id": "nav-boot-1",
                "control_mode": "teleop",
                "motion_stop_evidence": {"request_id": req_id, "state": "CONFIRMED"},
            }),
            encoding="utf-8",
        )
        return True

    nav = _FakeNavCommands(stop_status=write_stop)
    ctrl = RuntimeModeController(
        nav_commands=nav,
        map_activator=_FakeMapActivator(),
        environment={
            "LINGTU_NAV_STATUS_FILE": str(nav_status),
            "LINGTU_RECORDING_BIN": "",
        },
        wall_clock=lambda: wall_s,
        boottime_clock=lambda: bt_ns,
    )
    state = ctrl.switch_mode("map")
    assert state.mode == "map"
    assert ctrl.observe_runtime_sync()["drifts"] == ["nav_mode_drift"]


# Committed switches persist desired_state.json atomically and reload cleanly.
def test_desired_state_persisted(tmp_path: Path) -> None:
    from lingtu.mode_controller import load_desired_state

    desired_path = tmp_path / "desired_state.json"
    ctrl, _, _ = _make_controller(desired_state_path=desired_path)
    ctrl.switch_mode("nav", map_name="hall")
    saved = load_desired_state(desired_path)
    assert saved is not None
    assert saved["mode"] == "nav"
    assert saved["map_name"] == "hall"
    assert saved["updated_boottime_ns"] > 0


# Reconciler detects slamd restart back to odometry and reloads active map with reloc pending.
def test_reconcile_slam_restart(tmp_path: Path) -> None:
    nav_status = tmp_path / "nav_status.json"
    slam_status = tmp_path / "slam_status.json"
    bt_ns = 900_000_000_000

    def write_stop(_reason: str, req_id: str) -> bool:
        nav_status.write_text(
            json.dumps({
                "stamp_s": 100.0,
                "boottime_ns": bt_ns,
                "boot_id": "nav-1",
                "control_mode": "autonomy",
                "map_id": "office",
                "map_path": "/var/lib/lingtu/maps/office/map.pcd",
                "motion_stop_evidence": {"request_id": req_id, "state": "CONFIRMED"},
            }),
            encoding="utf-8",
        )
        return True

    slam_status.write_text(
        json.dumps({
            "alive": True,
            "mode": "localization",
            "map_loaded": True,
            "runtime_instance_id": "slam-1",
            "boottime_ns": bt_ns,
        }),
        encoding="utf-8",
    )
    nav = _FakeNavCommands(stop_status=write_stop)
    maps = _FakeMapActivator()
    ctrl = RuntimeModeController(
        nav_commands=nav,
        map_activator=maps,
        environment={
            "LINGTU_NAV_STATUS_FILE": str(nav_status),
            "LINGTU_SLAM_STATUS_FILE": str(slam_status),
            "LINGTU_RECORDING_BIN": "",
        },
        boottime_clock=lambda: bt_ns,
    )
    ctrl.switch_mode("nav", map_name="office")
    nav.calls.clear()
    maps.calls.clear()

    # Simulate lt-slam crash + restart into default odometry mode without map loaded.
    slam_status.write_text(
        json.dumps({
            "alive": True,
            "mode": "odometry",
            "map_loaded": False,
            "runtime_instance_id": "slam-2",
            "boottime_ns": bt_ns,
        }),
        encoding="utf-8",
    )
    rec = ctrl.reconcile_once()
    assert rec["reconcile_count"] == 1
    assert "slam_restarted" in (rec["last_reconcile_reason"] or "")
    assert ("stage", "office") in maps.calls
    assert any(name == "slam_command" and args["action"] == "start-localization" for name, args in nav.calls)
    assert ctrl.current_mode().relocalization_pending is True


# Reconciler re-syncs restarted navd in autonomy while keeping fail-safe hold (no auto-resume).
def test_reconcile_nav_restart_holds(tmp_path: Path) -> None:
    nav_status = tmp_path / "nav_status.json"
    bt_ns = 900_000_000_000
    resumed: list[str] = []

    class _Nav(_FakeNavCommands):
        def resume_autonomy_with_receipt(self, reason: str = "") -> dict[str, Any]:
            resumed.append(reason)
            return {"accepted": True}

    def write_stop(_reason: str, req_id: str) -> bool:
        nav_status.write_text(
            json.dumps({
                "stamp_s": 100.0,
                "boottime_ns": bt_ns,
                "boot_id": "nav-1",
                "control_mode": "autonomy",
                "map_id": "office",
                "map_path": "/var/lib/lingtu/maps/office/map.pcd",
                "motion_stop_evidence": {"request_id": req_id, "state": "CONFIRMED"},
            }),
            encoding="utf-8",
        )
        return True

    nav = _Nav(stop_status=write_stop)
    ctrl = RuntimeModeController(
        nav_commands=nav,
        map_activator=_FakeMapActivator(),
        environment={
            "LINGTU_NAV_STATUS_FILE": str(nav_status),
            "LINGTU_RECORDING_BIN": "",
        },
        boottime_clock=lambda: bt_ns,
    )
    ctrl.switch_mode("nav", map_name="office")
    resumed.clear()
    nav.calls.clear()

    # Simulate lt-nav restart with new boot_id in default teleop mode.
    nav_status.write_text(
        json.dumps({
            "stamp_s": 101.0,
            "boottime_ns": bt_ns,
            "boot_id": "nav-2",
            "control_mode": "teleop",
            "map_id": "",
            "map_path": "",
            "motion_stop_evidence": {"request_id": "", "state": "CONFIRMED"},
        }),
        encoding="utf-8",
    )
    rec = ctrl.reconcile_once()
    assert rec["reconcile_count"] == 1
    assert any(name == "configure_mode" and args["mode_name"] == "nav" for name, args in nav.calls)
    assert resumed == []
    assert ctrl.current_mode().last_error == "nav_restarted_hold_required"


# Reconciler stays fail-closed when E-STOP is latched.
def test_reconcile_skips_during_estop(tmp_path: Path) -> None:
    nav_status = tmp_path / "nav_status.json"
    bt_ns = 900_000_000_000
    nav_status.write_text(
        json.dumps({
            "stamp_s": 100.0,
            "boottime_ns": bt_ns,
            "boot_id": "nav-2",
            "control_mode": "teleop",
        }),
        encoding="utf-8",
    )
    nav = _FakeNavCommands()
    ctrl = RuntimeModeController(
        initial_mode="map",
        nav_commands=nav,
        map_activator=_FakeMapActivator(),
        estop_check=lambda: True,
        environment={
            "LINGTU_NAV_STATUS_FILE": str(nav_status),
            "LINGTU_RECORDING_BIN": "",
        },
        boottime_clock=lambda: bt_ns,
    )
    rec = ctrl.reconcile_once()
    assert rec["reconcile_count"] == 0
    assert rec["last_reconcile_error"] == "estop_latched"
    assert nav.calls == []


# Real env uses /dev/shm explore status even when session root is set; sim uses session root.
def test_explore_status_path_by_env(tmp_path: Path) -> None:
    from lingtu.mode_controller import resolve_explore_status_path

    env_map = {"LINGTU_SESSION_ROOT": str(tmp_path)}
    assert resolve_explore_status_path(env_map, env="real") == Path("/dev/shm/lingtu/explore_status.json")
    assert resolve_explore_status_path(env_map, env="sim") == tmp_path / "explore.status.json"


# Reconciler detects lingtu_explore_dds restart/route drift and re-applies saved-map route.
def test_reconcile_explore_route_drift(tmp_path: Path) -> None:
    explore_status = tmp_path / "explore_status.json"
    bt_ns = 900_000_000_000
    explore_status.write_text(
        json.dumps({
            "boot_id": "exp-1",
            "route": "map",
            "map": {"map_id": "office"},
            "boottime_ns": bt_ns,
        }),
        encoding="utf-8",
    )
    nav = _FakeNavCommands()
    ctrl = RuntimeModeController(
        nav_commands=nav,
        map_activator=_FakeMapActivator(),
        environment={
            "NAV_MAP_DIR": "/var/lib/lingtu/maps",
            "LINGTU_EXPLORE_STATUS_FILE": str(explore_status),
            "LINGTU_RECORDING_BIN": "",
        },
        boottime_clock=lambda: bt_ns,
    )
    ctrl.switch_mode("explore", map_name="office")
    nav.calls.clear()

    # Simulate lt-explore restart defaulting back to live route.
    explore_status.write_text(
        json.dumps({
            "boot_id": "exp-2",
            "route": "live",
            "map": {"map_id": ""},
            "boottime_ns": bt_ns,
        }),
        encoding="utf-8",
    )
    rec = ctrl.reconcile_once()
    assert rec["reconcile_count"] == 1
    assert "explore_restarted" in (rec["last_reconcile_reason"] or "")
    assert "explore_route_drift" in (rec["last_reconcile_reason"] or "")
    route_calls = [args for name, args in nav.calls if name == "configure_exploration_route"]
    assert len(route_calls) == 1
    assert route_calls[0]["route"] == "map"
    assert route_calls[0]["map_id"] == "office"


# Standby fallback stops active native exploration before confirming motion stop.
def test_fallback_stops_active_explore(tmp_path: Path) -> None:
    explore_status = tmp_path / "explore_status.json"

    class _ExploreNav(_FakeNavCommands):
        def stop_exploration(self, run_id: str, session_id: str, *, reason: str = "stop") -> dict[str, Any]:
            self.calls.append(("stop_exploration", {"run_id": run_id, "session_id": session_id, "reason": reason}))
            return {"accepted": True, "reason": "ok"}

    nav = _ExploreNav(reject_explore_route="route_busy")
    ctrl = RuntimeModeController(
        env="sim",
        nav_commands=nav,
        map_activator=_FakeMapActivator(),
        environment={
            "NAV_MAP_DIR": "/var/lib/lingtu/maps",
            "LINGTU_EXPLORE_STATUS_FILE": str(explore_status),
            "LINGTU_RECORDING_BIN": "",
        },
    )
    explore_status.write_text(
        json.dumps({
            "active": True,
            "state": "segment_executing",
            "exploration_run_id": "run-9",
            "product_session_id": "persistent",
            "stamp_s": time.time(),
        }),
        encoding="utf-8",
    )
    with pytest.raises(ModeSwitchError, match="route_busy"):
        ctrl.switch_mode("explore")

    stop_calls = [args for name, args in nav.calls if name == "stop_exploration"]
    assert len(stop_calls) == 2
    assert stop_calls[-1] == {"run_id": "run-9", "session_id": "persistent", "reason": "mode_switch_fallback"}
    assert ctrl.current_mode().mode == "teleop_avoid"


# RuntimeModeController invokes on_map_cleared when mapd clear resets a mapless session.
def test_mode_map_clear_callback() -> None:
    cleared: list[str] = []
    nav = _FakeNavCommands()
    maps = _FakeMapActivator()
    ctrl = RuntimeModeController(
        nav_commands=nav,
        map_activator=maps,
        on_map_cleared=lambda reason: cleared.append(reason),
        environment={"LINGTU_RECORDING_BIN": ""},
    )
    ctrl.switch_mode("explore", allow_mapless=True)
    ctrl.switch_mode("nav", allow_mapless=True)
    assert cleared == ["map_cleared", "map_cleared"]


