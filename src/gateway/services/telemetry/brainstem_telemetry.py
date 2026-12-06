"""Stream real Brainstem robot status and joint telemetry into Gateway."""

from __future__ import annotations

import logging
import math
import threading
import time
from collections.abc import Mapping
from typing import Any

from gateway.routes.health import _probe_brainstem_safely, _store_brainstem_health
from gateway.services.runtime.runtime_status import robot_model as gateway_robot_model
from runtime.msgs.sensor import JointState

logger = logging.getLogger(__name__)

# Canonical 16-joint hardware order for DOSO Thunder V4 (matches thunderv4.xml).
THUNDER_V4_JOINT_NAMES: tuple[str, ...] = (
    "FR_hip_joint",
    "FR_thigh_joint",
    "FR_calf_joint",
    "FL_hip_joint",
    "FL_thigh_joint",
    "FL_calf_joint",
    "RR_hip_joint",
    "RR_thigh_joint",
    "RR_calf_joint",
    "RL_hip_joint",
    "RL_thigh_joint",
    "RL_calf_joint",
    "FR_foot_joint",
    "FL_foot_joint",
    "RR_foot_joint",
    "RL_foot_joint",
)

THUNDER_BATTERY_EMPTY_V = 42.0
THUNDER_BATTERY_FULL_V = 58.8
DEFAULT_STATUS_INTERVAL_S = 1.5
DEFAULT_JOINT_INTERVAL_S = 1.0 / 15.0
_RECONNECT_BACKOFF_S = 1.5


def battery_from_voltages(volts: Any) -> tuple[float | None, float | None, float | None]:
    """Compute (battery_pct, mean_v, min_v) from 16-motor bus voltages (14S 42.0-58.8 V)."""
    if not isinstance(volts, (list, tuple)):
        return None, None, None
    finite = [float(v) for v in volts if isinstance(v, (int, float)) and math.isfinite(float(v))]
    valid = [v for v in finite if v > 5.0] or [v for v in finite if v > 0.0]
    if not valid:
        return None, None, None
    v_mean = sum(valid) / len(valid)
    v_min = min(valid)
    span = THUNDER_BATTERY_FULL_V - THUNDER_BATTERY_EMPTY_V
    pct = max(0.0, min(100.0, (v_mean - THUNDER_BATTERY_EMPTY_V) / span * 100.0))
    return round(pct, 1), round(v_mean, 2), round(v_min, 2)


def motor_summary(motors_payload: Any) -> tuple[float | None, int | None, int | None, int]:
    """Extract (max_temp_c, online_count, total_count, faulted_count) from motor status."""
    if not isinstance(motors_payload, Mapping):
        return None, None, None, 0
    rows = motors_payload.get("motors")
    if not isinstance(rows, (list, tuple)) or not rows:
        return None, None, None, 0
    temps: list[float] = []
    online = 0
    faulted = 0
    for row in rows:
        if not isinstance(row, Mapping):
            continue
        if row.get("online") is True:
            online += 1
        temp = row.get("temperature_c")
        if isinstance(temp, (int, float)) and math.isfinite(float(temp)):
            temps.append(float(temp))
        errors = row.get("errors")
        if isinstance(errors, (list, tuple)) and any(errors):
            faulted += 1
    max_temp = round(max(temps), 1) if temps else None
    return max_temp, online, len(rows), faulted


def build_robot_status_event(
    *,
    driver_info: Mapping[str, Any] | None = None,
    voltages: Mapping[str, Any] | None = None,
    motors: Mapping[str, Any] | None = None,
    telemetry_live: bool | None = None,
    ts: float | None = None,
) -> dict[str, Any] | None:
    """Build one SSE robot_status payload combining voltage, motor, and driver state."""
    battery, v_mean, v_min = battery_from_voltages(
        voltages.get("volts") if isinstance(voltages, Mapping) else None
    )
    max_temp, motors_online, motors_total, faulted_motors = motor_summary(motors)
    driver = driver_info if isinstance(driver_info, Mapping) else {}
    fsm = str(driver.get("fsm") or "").strip().lower() or None
    motors_enabled = driver.get("motors_enabled") if isinstance(driver.get("motors_enabled"), bool) else None
    driver_connected = driver.get("connected") is True and driver.get("stale") is not True
    has_live_telemetry = (
        telemetry_live
        if telemetry_live is not None
        else (battery is not None or motors_online is not None)
    )
    connected = bool(driver_connected or has_live_telemetry)
    critical_fault = driver.get("critical_fault") is True
    fault = bool(critical_fault or faulted_motors > 0)

    if battery is None and max_temp is None and fsm is None and motors_online is None:
        return None

    payload: dict[str, Any] = {
        "type": "robot_status",
        "ts": float(ts if ts is not None else time.time()),
        "connected": connected,
        "fault": fault,
    }
    if battery is not None:
        payload["battery"] = battery
    if v_mean is not None:
        payload["voltage_v"] = v_mean
    if v_min is not None:
        payload["vbus_min_v"] = v_min
    if max_temp is not None:
        payload["temperature"] = max_temp
    if motors_online is not None and motors_total is not None:
        payload["motors_online"] = motors_online
        payload["motors_total"] = motors_total
    if motors_enabled is not None:
        payload["motors_enabled"] = motors_enabled
    if fsm is not None:
        payload["fsm"] = fsm
    return payload


def build_thunder_joint_state(
    slots: Mapping[int, tuple[float, float, float]],
    *,
    ts: float,
    robot_model: str = "thunder_v4",
) -> JointState | None:
    """Assemble a validated 16-joint JointState once all joint IDs 0..15 are populated."""
    expected = len(THUNDER_V4_JOINT_NAMES)
    if len(slots) < expected:
        return None
    positions: list[float] = []
    velocities: list[float] = []
    efforts: list[float] = []
    for idx in range(expected):
        row = slots.get(idx)
        if row is None:
            return None
        pos, vel, eff = row
        if not (math.isfinite(pos) and math.isfinite(vel) and math.isfinite(eff)):
            return None
        positions.append(pos)
        velocities.append(vel)
        efforts.append(eff)
    return JointState(
        ts=ts,
        robot_model=robot_model,
        names=list(THUNDER_V4_JOINT_NAMES),
        position=positions,
        velocity=velocities,
        effort=efforts,
    )


class BrainstemTelemetryBridge:
    """Streams live Brainstem joints and polls bus voltage/motors/driver state."""

    def __init__(
        self,
        gw: Any,
        source: Any,
        *,
        robot_model: str = "thunder_v4",
        status_interval_s: float = DEFAULT_STATUS_INTERVAL_S,
        joint_interval_s: float = DEFAULT_JOINT_INTERVAL_S,
    ) -> None:
        self._gw = gw
        self._source = source
        self._robot_model = (robot_model or "thunder_v4").strip() or "thunder_v4"
        self._status_interval_s = max(0.5, float(status_interval_s))
        self._joint_interval_s = max(0.02, float(joint_interval_s))
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._joint_cancel: Any = None
        self._stopping = False
        self._last_joint_ts = 0.0
        self._last_voltages: Mapping[str, Any] | None = None
        self._last_motors: Mapping[str, Any] | None = None
        self._status_thread: threading.Thread | None = None
        self._joint_thread: threading.Thread | None = None

    def start(self) -> None:
        if self._status_thread is not None and self._status_thread.is_alive():
            return
        self._stop.clear()
        self._stopping = False
        self._status_thread = threading.Thread(
            target=self._status_loop,
            name="brainstem-status-poll",
            daemon=True,
        )
        self._joint_thread = threading.Thread(
            target=self._joint_loop,
            name="brainstem-joint-stream",
            daemon=True,
        )
        self._status_thread.start()
        self._joint_thread.start()
        logger.info("BrainstemTelemetryBridge started (robot=%s)", self._robot_model)

    def stop(self) -> None:
        self._stopping = True
        self._stop.set()
        with self._lock:
            cancel = self._joint_cancel
        if callable(cancel):
            try:
                cancel()
            except Exception:
                pass
        for thread in (self._status_thread, self._joint_thread):
            if thread is not None and thread is not threading.current_thread() and thread.is_alive():
                thread.join(timeout=2.0)
        self._status_thread = None
        self._joint_thread = None

    def poll_status_once(self) -> dict[str, Any] | None:
        """Read driver_status.json + Brainstem voltages/motors and publish robot_status."""
        driver_info = _probe_brainstem_safely()
        _store_brainstem_health(self._gw, driver_info)

        voltages = self._sample_optional("voltages")
        if voltages is not None:
            self._last_voltages = voltages
        motors = self._sample_optional("motors")
        if motors is not None:
            self._last_motors = motors

        payload = build_robot_status_event(
            driver_info=driver_info,
            voltages=voltages if voltages is not None else self._last_voltages,
            motors=motors if motors is not None else self._last_motors,
            telemetry_live=bool(voltages is not None or motors is not None),
        )
        if payload is None:
            return None

        try:
            from gateway.services.control.control_state import build_control_state

            payload["control_state"] = build_control_state(self._gw, driver_info=driver_info)
        except Exception:
            logger.debug("BrainstemTelemetryBridge: control_state attach skipped", exc_info=True)

        state_lock = getattr(self._gw, "_state_lock", None)
        if state_lock is not None:
            with state_lock:
                self._gw._latest_robot_status = dict(payload)
        else:
            self._gw._latest_robot_status = dict(payload)
        self._gw.push_event(payload)
        voice_bridge = getattr(self._gw, "_voice_cue_bridge", None)
        observe_robot = getattr(voice_bridge, "observe_robot_status", None)
        if callable(observe_robot):
            try:
                observe_robot(payload)
            except Exception:
                logger.debug("BrainstemTelemetryBridge: voice robot_status notify skipped", exc_info=True)
        return payload

    def _sample_optional(self, sensor: str) -> Mapping[str, Any] | None:
        try:
            result = self._source.sample(sensor, timeout=1.5)
            return result if isinstance(result, Mapping) else None
        except Exception:
            logger.debug("BrainstemTelemetryBridge: sample(%s) failed", sensor, exc_info=True)
            return None

    def _status_loop(self) -> None:
        while not self._stop.is_set():
            try:
                self.poll_status_once()
            except Exception:
                logger.debug("BrainstemTelemetryBridge status tick failed", exc_info=True)
            self._stop.wait(self._status_interval_s)

    def _joint_loop(self) -> None:
        slots: dict[int, tuple[float, float, float]] = {}
        last_publish = 0.0
        while not self._stop.is_set():
            try:
                with self._source.stream("joints") as (samples, cancel):
                    with self._lock:
                        self._joint_cancel = cancel
                    for frame in samples:
                        if self._stop.is_set():
                            break
                        joints = frame.get("joints") if isinstance(frame, Mapping) else None
                        if not isinstance(joints, (list, tuple)):
                            continue
                        for row in joints:
                            if not isinstance(row, Mapping):
                                continue
                            idx = row.get("id")
                            if not isinstance(idx, int) or not 0 <= idx < len(THUNDER_V4_JOINT_NAMES):
                                continue
                            slots[idx] = (
                                float(row.get("position_rad", 0.0)),
                                float(row.get("velocity_rad_s", 0.0)),
                                float(row.get("torque_nm", 0.0)),
                            )
                        now_mono = time.monotonic()
                        if now_mono - last_publish < self._joint_interval_s:
                            continue
                        ts = max(time.time(), self._last_joint_ts + 1e-6)
                        state = build_thunder_joint_state(slots, ts=ts, robot_model=self._robot_model)
                        if state is None:
                            continue
                        self._last_joint_ts = ts
                        last_publish = now_mono
                        self._gw._on_joint_state(state)
            except Exception:
                if not self._stopping and not self._stop.is_set():
                    logger.debug("BrainstemTelemetryBridge joint stream interrupted", exc_info=True)
            finally:
                with self._lock:
                    self._joint_cancel = None
            if not self._stop.is_set():
                self._stop.wait(_RECONNECT_BACKOFF_S)


def _normalize_robot_model(raw: str | None) -> str:
    value = str(raw or "").strip().lower()
    if "/" in value:
        value = value.rsplit("/", 1)[-1]
    return value or "thunder_v4"


def start_brainstem_telemetry(gw: Any) -> BrainstemTelemetryBridge | None:
    """Start live Brainstem telemetry when the gateway has a Brainstem observations adapter."""
    existing = getattr(gw, "_brainstem_telemetry", None)
    if existing is not None:
        return existing
    source = getattr(gw, "_observations", None)
    if source is None:
        return None
    try:
        caps = source.capabilities()
    except Exception:
        return None
    if not isinstance(caps, Mapping) or caps.get("provider") != "brainstem":
        return None
    model = _normalize_robot_model(gateway_robot_model(gw))
    bridge = BrainstemTelemetryBridge(gw, source, robot_model=model)
    bridge.start()
    gw._brainstem_telemetry = bridge
    return bridge


def stop_brainstem_telemetry(gw: Any) -> None:
    bridge = getattr(gw, "_brainstem_telemetry", None)
    if bridge is None:
        return
    try:
        bridge.stop()
    finally:
        gw._brainstem_telemetry = None
