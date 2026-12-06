"""Unit tests for unified control_state, ControlLease.takeover, and Web teleop takeover."""

from __future__ import annotations

import threading
from types import SimpleNamespace

from gateway.services.control.commands import ControlLease
from gateway.services.control.control_state import build_control_state
from gateway.services.control.teleop import NativeTeleopSession


class _FakeBridge:
    def __init__(self, snap: dict):
        self._snap = snap

    def snapshot(self) -> dict:
        return dict(self._snap)


def _fake_gw(
    *,
    mode: str = "teleop_avoid",
    teleop_avoid: bool = True,
    bridge_snap: dict | None = None,
    estop: bool = False,
) -> SimpleNamespace:
    state = SimpleNamespace(mode=mode, teleop_avoid=teleop_avoid)
    return SimpleNamespace(
        _mode_controller=SimpleNamespace(current_mode=lambda: state),
        _yunzhuo_avoid_bridge=_FakeBridge(bridge_snap) if bridge_snap is not None else None,
        _estop=estop,
        _navigation_state={"estop_latched": estop},
    )


# Priority order: estop > yunzhuo_direct > yunzhuo_avoid > web_teleop > autonomy > idle.
def test_control_state_priority_ladder():
    # 1. E-stop overrides everything.
    gw = _fake_gw(
        mode="nav",
        estop=True,
        bridge_snap={"available": True, "delegated": True, "claimed": True, "brainstem_owner": "yunzhuo"},
    )
    snap = build_control_state(gw, nav_status={"active_cmd_source": "estop"})
    assert snap["effective_owner"] == "estop"
    assert snap["motion_ready"] is False

    # 2. Physical Yunzhuo direct control overrides delegated / web / autonomy.
    gw = _fake_gw(
        mode="teleop",
        teleop_avoid=False,
        bridge_snap={
            "available": True,
            "delegated": False,
            "claimed": False,
            "stick_active": True,
            "brainstem_owner": "yunzhuo",
            "cms_state": "walking",
            "motor_output_enabled": True,
        },
    )
    snap = build_control_state(gw, nav_status={"active_cmd_source": "teleop"})
    assert snap["effective_owner"] == "yunzhuo_direct"
    assert snap["delegated"] is False
    assert snap["motion_ready"] is True

    # 3. Delegated Yunzhuo avoidance claim wins over web/autonomy.
    gw = _fake_gw(
        mode="nav",
        bridge_snap={
            "available": True,
            "delegated": True,
            "claimed": True,
            "stick_active": True,
            "brainstem_owner": "grpc",
            "cms_state": "walking",
            "motor_output_enabled": True,
        },
    )
    snap = build_control_state(
        gw,
        nav_status={
            "active_cmd_source": "teleop",
            "control_authority": {"active_source_id": "yunzhuo:rc"},
        },
    )
    assert snap["effective_owner"] == "yunzhuo_avoid"

    # 4. Web teleop active when physical RC is idle.
    gw = _fake_gw(
        mode="teleop_avoid",
        bridge_snap={"available": True, "delegated": True, "claimed": False, "stick_active": False},
    )
    snap = build_control_state(
        gw,
        nav_status={
            "active_cmd_source": "teleop",
            "control_authority": {"active_source_id": "web:42"},
        },
    )
    assert snap["effective_owner"] == "web_teleop"

    # 5. Autonomy active when no operator holds control.
    snap = build_control_state(gw, nav_status={"active_cmd_source": "autonomy"})
    assert snap["effective_owner"] == "autonomy"

    # 6. Idle when nothing is commanding motion.
    snap = build_control_state(gw, nav_status={"active_cmd_source": "none"})
    assert snap["effective_owner"] == "idle"


# Unavailable bridge must not report delegated=True on avoidance modes.
def test_unavailable_bridge_not_delegated():
    gw = _fake_gw(
        mode="nav",
        teleop_avoid=True,
        bridge_snap={"available": False, "delegated": False},
    )
    snap = build_control_state(gw, nav_status={"active_cmd_source": "none"})
    assert snap["delegated"] is False
    assert snap["delegation_degraded"] is True

    # Explicit bridge delegation_degraded flag controls degradation state accurately.
    gw_transient = _fake_gw(
        mode="nav",
        teleop_avoid=True,
        bridge_snap={"available": False, "delegated": False, "delegation_degraded": False},
    )
    assert build_control_state(gw_transient, nav_status={})["delegation_degraded"] is False

    gw_teleop = _fake_gw(
        mode="teleop",
        teleop_avoid=False,
        bridge_snap={"available": False, "delegated": False},
    )
    assert build_control_state(gw_teleop, nav_status={})["delegation_degraded"] is False

    # Before the controller starts, standby uses direct RC control.
    boot = build_control_state(SimpleNamespace(), nav_status={})
    assert boot["mode"] == "teleop"
    assert boot["delegated"] is False

    # Without a bridge (e.g. sim), mode policy fallback still applies.
    gw_no_bridge = _fake_gw(mode="nav", teleop_avoid=True, bridge_snap=None)
    no_bridge_snap = build_control_state(gw_no_bridge, nav_status={})
    assert no_bridge_snap["delegated"] is True
    assert no_bridge_snap["delegation_degraded"] is False

    # Policy-refused delegation surfaces diagnostic reason and active profile only while degraded.
    gw_refused = _fake_gw(
        mode="teleop_avoid",
        teleop_avoid=True,
        bridge_snap={
            "available": True,
            "delegated": False,
            "delegation_degraded": True,
            "delegation_reason": "policy_disables_delegation",
            "active_profile": "thunder_handstand_v2_13_3501_wkd22_rl10",
        },
    )
    refused_snap = build_control_state(gw_refused, nav_status={})
    assert refused_snap["delegation_degraded"] is True
    assert refused_snap["delegation_reason"] == "policy_disables_delegation"
    assert refused_snap["active_profile"] == "thunder_handstand_v2_13_3501_wkd22_rl10"
    assert "delegation_reason" not in no_bridge_snap


def test_control_lease_takeover_displaces_holder():
    lease = ControlLease()
    assert lease.acquire("tab-a", 30.0) is True
    assert lease.acquire("tab-b", 30.0) is False

    displaced = lease.takeover("tab-b", 30.0)
    assert displaced == "tab-a"
    assert lease.check("tab-b") is True
    assert lease.check("tab-a") is False


def test_web_teleop_session_takeover_displaces_old_tab():
    displaced_calls: list[str] = []
    released_sources: list[str] = []

    class _FakeGw:
        def __init__(self) -> None:
            self._web_teleop_owner_lock = threading.Lock()
            self._web_teleop_owner = None
            self._web_teleop_displace_cb = None
            self._web_teleop_session = None

        def _teleop_release(self, *, source_id: str, **_kwargs):
            released_sources.append(source_id)
            return None

    gw = _FakeGw()
    s1 = NativeTeleopSession(gw, "web:1")
    assert s1.open(on_displace=lambda: displaced_calls.append("web:1")).accepted is True
    s1._owns_native_authority = True

    s2 = NativeTeleopSession(gw, "web:2")
    assert s2.open().accepted is False
    assert s2.open(takeover=True).accepted is True
    assert displaced_calls == ["web:1"]
    assert released_sources == ["web:1"]
    assert gw._web_teleop_owner == "web:2"

    # Disconnecting displaced s1 must not clobber s2's ownership.
    s1.disconnect(request_id="disc-1")
    assert gw._web_teleop_owner == "web:2"


# Web takeover maps authority_held_by:* and forwards :takeover: on first native claim.
def test_teleop_takeover_claim_and_authority_rejection():
    from gateway.routes.realtime import _public_control_rejection
    from gateway.services.control.teleop import TeleopSessionResult
    from runtime.msgs.nav import OperatorMotionAction, OperatorMotionReceipt

    rejected = _public_control_rejection(
        TeleopSessionResult(False, "authority_held_by:operator-keyboard"),
        request_id="req-1",
    )
    assert rejected["error"] == "external_control_in_use"

    claim_ids: list[str] = []

    class _ClaimGw:
        def __init__(self) -> None:
            self._web_teleop_owner_lock = threading.Lock()
            self._web_teleop_owner = None
            self._web_teleop_displace_cb = None
            self._web_teleop_session = None

        def _teleop_claim(self, *, source_id: str, source_epoch: int, sequence: int, request_id: str, **_kwargs):
            claim_ids.append(request_id)
            return OperatorMotionReceipt(
                accepted=True,
                action=int(OperatorMotionAction.CLAIM),
                request_id=request_id,
                source_id=source_id,
                source_epoch=source_epoch,
                source_sequence=sequence,
                accepted_sequence=sequence,
                final_output_sequence=sequence,
                endpoint_timestamp_s=1.0,
                reason="claimed",
            )

    gw = _ClaimGw()
    session = NativeTeleopSession(gw, "web:9")
    assert session.open(takeover=True).accepted is True
    assert session.claim().accepted is True
    assert session.claim().accepted is True
    assert ":takeover:" in claim_ids[0]
    assert ":claim:" in claim_ids[1]


# WS takeover releases a foreign HTTP lease without creating a new 30 s self-lock.
def test_ws_teleop_takeover_avoids_minting_http_lease(monkeypatch):
    from fastapi.testclient import TestClient

    from gateway.gateway_module import GatewayModule

    monkeypatch.setenv("LINGTU_COMMAND_OUTPUT_MODE", "endpoint_only")
    gw = GatewayModule()
    gw.setup()
    try:
        client = TestClient(gw._app)
        # Case 1: no active HTTP lease -> takeover=1 must keep _lease inactive.
        with client.websocket_connect("/ws/teleop?client_id=web-dashboard&takeover=1"):
            assert gw._lease.to_dict()["active"] is False

        # Case 2: foreign active HTTP lease -> takeover=1 clears it instead of locking.
        assert gw._lease.acquire("mobile-app", 30.0) is True
        with client.websocket_connect("/ws/teleop?client_id=web-dashboard&takeover=1"):
            assert gw._lease.to_dict()["active"] is False
            assert gw._lease.check("web-dashboard") is True
            assert gw._lease.check("mobile-app") is True
    finally:
        gw.stop()
