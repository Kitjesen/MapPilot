from __future__ import annotations

import threading
import time
from contextlib import contextmanager

from gateway.gateway_module import GatewayModule
from gateway.services.telemetry.brainstem_telemetry import (
    THUNDER_V4_JOINT_NAMES,
    BrainstemTelemetryBridge,
    battery_from_voltages,
    build_robot_status_event,
    build_thunder_joint_state,
    start_brainstem_telemetry,
    stop_brainstem_telemetry,
)
from gateway.services.runtime.state_snapshot import build_state_snapshot


class _FakeBrainstemSource:
    def __init__(self) -> None:
        self.cancelled = False

    def capabilities(self):
        return {
            "provider": "brainstem",
            "sensors": {
                "joints": {"joint_count": 16},
                "motors": {"motor_count": 16},
                "voltages": {"motor_count": 16},
            },
        }

    def sample(self, sensor: str, timeout: float = 2.0):
        if sensor == "voltages":
            return {"volts": [49.56] * 16}
        if sensor == "motors":
            return {
                "motors": [
                    {
                        "id": idx,
                        "online": True,
                        "status_code": 0,
                        "temperature_c": 29.0 + (idx % 3),
                        "errors": [],
                    }
                    for idx in range(16)
                ]
            }
        raise ValueError(sensor)

    @contextmanager
    def stream(self, sensor: str):
        assert sensor == "joints"
        done = threading.Event()

        def cancel():
            self.cancelled = True
            done.set()

        def _gen():
            yield {
                "joints": [
                    {
                        "id": idx,
                        "position_rad": round(idx * 0.01, 4),
                        "velocity_rad_s": 0.0,
                        "torque_nm": 0.0,
                        "status_code": 0,
                    }
                    for idx in range(16)
                ]
            }
            done.wait(timeout=2.0)

        yield (_gen(), cancel)


def test_battery_curve_maps_14s_voltage_range():
    pct, v_mean, v_min = battery_from_voltages([50.4, 50.4])
    assert pct == 50.0
    assert v_mean == 50.4
    assert v_min == 50.4
    assert battery_from_voltages([40.0])[0] == 0.0
    assert battery_from_voltages([56.28])[0] == 85.0
    assert battery_from_voltages([58.8])[0] == 100.0
    assert battery_from_voltages([60.0])[0] == 100.0
    assert battery_from_voltages([]) == (None, None, None)


def test_build_robot_status_combines_driver_voltage_and_motors():
    payload = build_robot_status_event(
        driver_info={
            "connected": True,
            "stale": False,
            "fsm": "grounded",
            "motors_enabled": False,
            "critical_fault": False,
        },
        voltages={"volts": [49.53] * 16},
        motors={
            "motors": [
                {"id": i, "online": True, "temperature_c": 28.0 + (i == 3) * 3.5, "errors": []}
                for i in range(16)
            ]
        },
        ts=1234.5,
    )
    assert payload is not None
    assert payload["type"] == "robot_status"
    assert payload["battery"] == 44.8
    assert payload["voltage_v"] == 49.53
    assert payload["vbus_min_v"] == 49.53
    assert payload["temperature"] == 31.5
    assert payload["motors_online"] == 16
    assert payload["motors_total"] == 16
    assert payload["motors_enabled"] is False
    assert payload["fsm"] == "grounded"
    assert payload["connected"] is True
    assert payload["fault"] is False

    # External handheld RC holding control lease leaves driver connected=False,
    # while live Brainstem telemetry still proves chassis is online.
    rc_payload = build_robot_status_event(
        driver_info={"connected": False, "stale": False, "fsm": "grounded", "motors_enabled": True},
        voltages={"volts": [45.1] * 16},
        motors={"motors": [{"id": i, "online": True, "temperature_c": 45.0, "errors": []} for i in range(16)]},
        telemetry_live=True,
    )
    assert rc_payload is not None
    assert rc_payload["connected"] is True
    offline_payload = build_robot_status_event(
        driver_info={"connected": False, "stale": True, "fsm": "grounded"},
        voltages={"volts": [45.1] * 16},
        telemetry_live=False,
    )
    assert offline_payload is not None
    assert offline_payload["connected"] is False


def test_build_thunder_joint_state_validates_16_joints():
    slots = {idx: (idx * 0.05, 0.0, 0.0) for idx in range(16)}
    state = build_thunder_joint_state(slots, ts=100.0, robot_model="thunder_v4")
    assert state is not None
    assert state.robot_model == "thunder_v4"
    assert tuple(state.names) == THUNDER_V4_JOINT_NAMES
    assert len(state.position) == 16
    assert build_thunder_joint_state({0: (0.0, 0.0, 0.0)}, ts=100.0) is None


def test_bridge_publishes_status_health_cache_and_joint_stream(monkeypatch):
    gw = GatewayModule(observations=_FakeBrainstemSource())
    gw.setup()
    pushed: list[dict] = []
    monkeypatch.setattr(gw, "push_event", pushed.append)
    monkeypatch.setattr(
        "gateway.services.telemetry.brainstem_telemetry._probe_brainstem_safely",
        lambda: {
            "status": "connected",
            "connected": True,
            "stale": False,
            "fsm": "grounded",
            "motors_enabled": False,
            "critical_fault": False,
        },
    )

    bridge = BrainstemTelemetryBridge(
        gw,
        gw._observations,
        robot_model="thunder_v4",
        status_interval_s=0.5,
        joint_interval_s=0.02,
    )
    status = bridge.poll_status_once()
    assert status is not None
    assert gw._brainstem_health_cache["status"] == "connected"
    snapshot = build_state_snapshot(gw)
    assert snapshot["robot_status"]["fsm"] == "grounded"
    assert snapshot["robot_status"]["motors_online"] == 16

    bridge.start()
    try:
        deadline = time.monotonic() + 2.0
        while getattr(gw, "_latest_joint_state", None) is None and time.monotonic() < deadline:
            time.sleep(0.02)
        joint = getattr(gw, "_latest_joint_state", None)
        assert joint is not None
        assert joint.robot_model == "thunder_v4"
        assert len(joint.names) == 16
        assert any(evt.get("type") == "joint_state" for evt in pushed)
        assert any(evt.get("type") == "robot_status" for evt in pushed)
    finally:
        bridge.stop()


def test_start_skips_when_observations_missing():
    gw = GatewayModule()
    gw.setup()
    assert start_brainstem_telemetry(gw) is None
    stop_brainstem_telemetry(gw)


def test_start_normalizes_vendor_prefixed_robot_model(monkeypatch):
    gw = GatewayModule(observations=_FakeBrainstemSource())
    gw.setup()
    monkeypatch.setattr("gateway.services.telemetry.brainstem_telemetry.gateway_robot_model", lambda _gw: "doso/thunder_v4")
    monkeypatch.setattr(
        "gateway.services.telemetry.brainstem_telemetry._probe_brainstem_safely",
        lambda: {"status": "connected", "connected": True, "stale": False, "fsm": "grounded"},
    )
    bridge = start_brainstem_telemetry(gw)
    try:
        assert bridge is not None
        assert bridge._robot_model == "thunder_v4"
    finally:
        stop_brainstem_telemetry(gw)
