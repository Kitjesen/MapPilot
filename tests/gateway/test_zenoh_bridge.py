"""Live GatewayZenohBridge tests: state pub, RPC actions, snapshot, liveliness."""

from __future__ import annotations

import threading
import time
from typing import Any

import pytest

from gateway.services.zenoh_bridge import (
    KEY_NAV_RPC,
    KEY_NAV_SNAPSHOT,
    KEY_NAV_STATE,
    KEY_SVC_NAV,
    GatewayZenohBridge,
)
from lingtu.mode_controller import RuntimeModeController
from transport.zenoh_client import (
    QosProfile,
    ZenohBusUnavailableError,
    ZenohSession,
    load_zenoh_bus_lib,
)

_ZENOH_UNAVAILABLE_REASON: str | None = None
try:
    load_zenoh_bus_lib()
except ZenohBusUnavailableError as exc:
    _ZENOH_UNAVAILABLE_REASON = str(exc)

pytestmark = pytest.mark.skipif(
    _ZENOH_UNAVAILABLE_REASON is not None,
    reason=_ZENOH_UNAVAILABLE_REASON or "",
)


class _FakeNav:
    def stop_motion(self, reason: str = "stop", *, request_id: str = "") -> bool:
        return True

    def configure_mode(self, **kwargs: Any) -> dict[str, Any]:
        return {"accepted": True, "reason": "ok"}

    def configure_exploration_route(self, **kwargs: Any) -> dict[str, Any]:
        return {"accepted": True, "reason": "ok"}

    def slam_command(self, action: str, **kwargs: Any) -> dict[str, Any]:
        return {"success": True, "action": action, "message": "ok"}


class _FakeCloudViewer:
    def map_summary(self) -> dict[str, Any]:
        return {"live_points": 0, "live_cloud_frames": 0}


class _FakeGateway:
    """Minimal GatewayModule facade exercising real snapshot/status/mode helpers."""

    def __init__(self, jpeg: bytes) -> None:
        self._state_lock = threading.Lock()
        self._jpeg_lock = threading.Lock()
        self._latest_jpeg = jpeg
        self._latest_jpeg_seq = 1
        self._webrtc_status_file = ""
        self._all_modules: dict[str, Any] = {}
        self._cloud_viewer = _FakeCloudViewer()
        self._compiled_env = "sim"
        self._compiled_product = "nav"
        self._compiled_product_session_id = "test"
        self._exploring = False
        self._odom: dict[str, Any] | None = {"x": 1.25, "y": -0.5, "z": 0.0, "yaw": 0.25, "frame_id": "map"}
        self._icp_quality = 0.05
        self._localization_status: dict[str, Any] = {"state": "TRACKING", "ready": True, "pose_fresh": True}
        self._navigation_state: dict[str, Any] = {}
        self._navigation_goal_status: dict[str, Any] = {}
        self._visual_servo_status: dict[str, Any] = {}
        self._sg_json = "{}"
        self._last_path: list[Any] = []
        self._odom_timestamps: list[float] = [time.time()]
        self._teleop_active = False
        self._session_mode = "navigating"
        self._session_map = "office_1f"
        self._session_slam_profile = "native_dds"
        self._mode_controller = RuntimeModeController(
            env="sim",
            profile="standard",
            initial_mode="nav",
            nav_commands=_FakeNav(),
            environment={"NAV_MAP_DIR": "/var/lib/lingtu/maps", "LINGTU_RECORDING_BIN": ""},
        )

    def _teleop_client_count(self) -> int:
        return 0

    def _session_snapshot(self) -> dict[str, Any]:
        return {"mode": self._session_mode, "map": self._session_map, "product": self._compiled_product}

    def push_event(self, _event: dict[str, Any]) -> None:
        pass


def test_gateway_zenoh_bridge() -> None:
    """GatewayZenohBridge serves liveliness, state pub, RPC, and JPEG snapshot."""
    domain = 194
    fake_jpeg = b"\xff\xd8" + (b"\x42" * 8192) + b"\xff\xd9"
    gw = _FakeGateway(fake_jpeg)

    bridge = GatewayZenohBridge(gw, domain_id=domain, publish_interval_s=0.5)
    bridge.start()
    try:
        with ZenohSession(domain_id=domain) as cli:
            time.sleep(0.12)

            # Liveliness presence
            alive = False
            for _ in range(15):
                if KEY_SVC_NAV in cli.liveliness_keys(KEY_SVC_NAV, timeout_ms=200):
                    alive = True
                    break
                time.sleep(0.05)
            assert alive

            # TRANSIENT_LOCAL state snapshot
            with cli.declare_subscriber(KEY_NAV_STATE, QosProfile.SYSTEM_STATUS) as sub:
                state_msg = sub.wait_take_json(timeout_ms=2000)
                assert isinstance(state_msg, dict)
                assert "localization" in state_msg
                assert "navigation" in state_msg

            # RPC actions
            ping = cli.get_json(KEY_NAV_RPC, {"action": "ping"}, timeout_ms=2000)
            assert ping is not None and ping["ok"] is True
            assert ping["data"]["service"] == "lingtu-gateway"

            state = cli.get_json(KEY_NAV_RPC, {"action": "state"}, timeout_ms=2000)
            assert state is not None and state["ok"] is True
            assert "navigation" in state["data"]

            loc = cli.get_json(KEY_NAV_RPC, {"action": "localization_status"}, timeout_ms=2000)
            assert loc is not None and loc["ok"] is True

            cam = cli.get_json(KEY_NAV_RPC, {"action": "camera_diagnostics"}, timeout_ms=2000)
            assert cam is not None and cam["ok"] is True
            assert "camera" in cam["data"]

            mode = cli.get_json(KEY_NAV_RPC, {"action": "mode_get"}, timeout_ms=2000)
            assert mode is not None and mode["ok"] is True
            assert mode["data"]["mode"] == "nav"

            missing = cli.get_json(KEY_NAV_RPC, {"action": "no_such_op"}, timeout_ms=2000)
            assert missing is not None and missing["ok"] is False and missing["status_code"] == 404

            # SHM binary JPEG snapshot
            snap = cli.get_bytes(KEY_NAV_SNAPSHOT, timeout_ms=2000)
            assert snap == fake_jpeg
    finally:
        bridge.stop()


# Zenoh mode_switch enforces control lease and E-STOP identically to HTTP /api/v1/mode/switch.
@pytest.mark.usefixtures("mock_nav_stop_confirmation")
def test_zenoh_mode_switch_guards() -> None:
    from gateway.services.commands import ControlLease
    from lingtu.switch_contracts import MAP_ACTIVATION_TOKEN_SCHEMA

    gw = _FakeGateway(b"\xff\xd8\xff\xd9")
    gw._mode_controller._map_activator = lambda op, _map_name, _t: {
        "schema_version": MAP_ACTIVATION_TOKEN_SCHEMA,
        "operation": op,
        "accepted": True,
        "message": "ok",
    }
    gw._lease = ControlLease()
    gw._lease.acquire("web-owner", 30.0)
    gw._navigation_state = {}
    bridge = GatewayZenohBridge(gw, domain_id=195)

    blocked = bridge._dispatch_action("mode_switch", {"mode": "teleop", "client_id": "other-client"})
    assert blocked["ok"] is False
    assert blocked["status_code"] == 403
    assert blocked["error"] == "control_lease"

    gw._navigation_state = {"estop_latched": True, "authority": "estop", "ts": time.time()}
    estop_res = bridge._dispatch_action("mode_switch", {"mode": "teleop", "client_id": "web-owner"})
    assert estop_res["ok"] is False
    assert estop_res["status_code"] == 409
    assert estop_res["error"] == "estop_latched"

    stop_res = bridge._dispatch_action("mode_stop", {"reason": "zenoh_stop"})
    assert stop_res["ok"] is False
    assert stop_res["status_code"] == 409
    assert stop_res["error"] == "estop_latched"

    gw._navigation_state = {}
    gw._mode = "manual"
    allowed = bridge._dispatch_action("mode_switch", {"mode": "teleop", "client_id": "web-owner"})
    assert allowed["ok"] is True
    assert allowed["status_code"] == 200
    assert allowed["data"]["mode"] == "teleop"

    mode_get = bridge._dispatch_action("mode_get", {})
    assert mode_get["ok"] is True
    assert "control_state" in mode_get["data"]


def test_default_domain_id_reads_dds_env(monkeypatch) -> None:
    """GatewayZenohBridge honors LINGTU_DDS_DOMAIN_ID when DOSO_ZENOH_DOMAIN is unset."""
    from gateway.services.zenoh_bridge import _default_domain_id

    monkeypatch.delenv("DOSO_ZENOH_DOMAIN", raising=False)
    monkeypatch.delenv("LINGTU_DDS_DOMAIN", raising=False)
    monkeypatch.setenv("LINGTU_DDS_DOMAIN_ID", "42")
    assert _default_domain_id() == 42


def test_querier_defers_destroy_while_inflight() -> None:
    """Closing a ZenohQuerier during an active FFI call defers native destruction until return."""
    import threading

    from transport import zenoh_client as zc

    entered = threading.Event()
    release = threading.Event()
    destroyed: list[int] = []

    class _FakeLib:
        def lt_zbus_querier_get(self, raw_ptr, _ptr, _len, _out_reply):
            entered.set()
            release.wait(2.0)
            return zc.LT_ZBUS_ERR_TIMEOUT

        def lt_zbus_querier_destroy(self, raw_ptr):
            destroyed.append(int(raw_ptr.value))

    q = zc.ZenohQuerier(_FakeLib(), 0x1234, None)  # type: ignore[arg-type]
    done = threading.Event()

    def _caller():
        assert q.get_bytes(b"ping") is None
        done.set()

    t = threading.Thread(target=_caller)
    t.start()
    assert entered.wait(1.0)
    q.close()
    assert destroyed == [], "native querier freed while FFI call still active"
    release.set()
    assert done.wait(1.0)
    t.join(1.0)
    assert destroyed == [0x1234]
    assert zc._bucket_querier_timeout(4987) == zc._bucket_querier_timeout(4999) == 5000
