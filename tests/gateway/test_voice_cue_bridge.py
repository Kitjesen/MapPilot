from __future__ import annotations

import io
import json
import time
import urllib.error
from types import SimpleNamespace

from gateway.services.agent.voice_cue_bridge import (
    VoiceCueBridge,
    start_voice_cue_bridge,
    stop_voice_cue_bridge,
)


def _snapshot(**overrides):
    base = {
        "control_mode": "teleop_avoid",
        "estop": False,
        "control_authority": {"estop_latched": False},
        "counters": {
            "safety_brakes": 0,
            "local_detours": 0,
            "goals_reached": 0,
            "plans_failed": 0,
        },
        "last_local": {
            "near_field_stop": False,
            "final_safety": {"stopped": False},
        },
        "localization_health": {"state": "TRACKING"},
    }
    base.update(overrides)
    return base


def _drain(bridge: VoiceCueBridge) -> list[tuple[str, dict]]:
    out = []
    while not bridge._queue.empty():
        out.append(bridge._queue.get_nowait())
    return out


def _http_error(code: int, body: dict | None = None) -> urllib.error.HTTPError:
    raw = json.dumps(body).encode("utf-8") if body is not None else b""
    return urllib.error.HTTPError(
        "http://127.0.0.1:8780/api/earcon",
        code,
        "Error",
        {},
        io.BytesIO(raw),
    )


def test_bridge_disabled_without_env(monkeypatch):
    monkeypatch.delenv("LINGTU_VOICE_AUDIO_URL", raising=False)
    gw = SimpleNamespace()
    assert start_voice_cue_bridge(gw) is None
    assert not hasattr(gw, "_voice_cue_bridge")
    stop_voice_cue_bridge(gw)


# First snapshot seeds baseline silently; subsequent nav transitions emit dedicated cues and priorities.
def test_nav_cues_and_priorities():
    bridge = VoiceCueBridge("http://127.0.0.1:8780", enable_tts=False, sender=lambda _p, _d: None)

    bridge.observe_nav_status(
        _snapshot(counters={"safety_brakes": 5, "local_detours": 2, "goals_reached": 1, "plans_failed": 0})
    )
    assert _drain(bridge) == []

    # Obstacle brake emits ambient obstacle_warn with mic preservation and debounces rapid repeats.
    bridge.observe_nav_status(
        _snapshot(counters={"safety_brakes": 6, "local_detours": 2, "goals_reached": 1, "plans_failed": 0})
    )
    assert _drain(bridge) == [
        ("/api/earcon", {"id": "obstacle_warn", "priority": "ambient", "preserve_mic": True})
    ]
    bridge.observe_nav_status(
        _snapshot(counters={"safety_brakes": 7, "local_detours": 2, "goals_reached": 1, "plans_failed": 0})
    )
    assert _drain(bridge) == []

    # Local detour emits subtle ambient detour_chime.
    bridge.observe_nav_status(
        _snapshot(counters={"safety_brakes": 7, "local_detours": 3, "goals_reached": 1, "plans_failed": 0})
    )
    assert _drain(bridge) == [
        ("/api/earcon", {"id": "detour_chime", "priority": "ambient", "preserve_mic": True})
    ]

    # E-STOP activate interrupts speech and ignores quiet mode; clear plays normal estop_clear.
    bridge.observe_nav_status(
        _snapshot(
            estop=True,
            counters={"safety_brakes": 7, "local_detours": 3, "goals_reached": 1, "plans_failed": 0},
        )
    )
    assert _drain(bridge) == [
        (
            "/api/earcon",
            {
                "id": "estop_alarm",
                "priority": "critical",
                "interrupt": True,
                "ignore_quiet": True,
            },
        )
    ]

    # Goal increments during E-STOP stay suppressed.
    bridge.observe_nav_status(
        _snapshot(
            estop=True,
            counters={"safety_brakes": 7, "local_detours": 3, "goals_reached": 2, "plans_failed": 0},
        )
    )
    assert _drain(bridge) == []

    bridge.observe_nav_status(
        _snapshot(
            estop=False,
            counters={"safety_brakes": 7, "local_detours": 3, "goals_reached": 2, "plans_failed": 0},
        )
    )
    assert _drain(bridge) == [("/api/earcon", {"id": "estop_clear", "priority": "normal"})]

    # Goal arrival outside E-STOP plays dedicated goal_reached earcon.
    bridge.observe_nav_status(
        _snapshot(
            control_mode="nav",
            counters={"safety_brakes": 7, "local_detours": 3, "goals_reached": 3, "plans_failed": 0},
        )
    )
    assert _drain(bridge) == [("/api/earcon", {"id": "goal_reached", "priority": "normal"})]

    # Localization lost -> nav_error; recovery -> nav_ready.
    bridge.observe_nav_status(
        _snapshot(
            localization_health={"state": "LOST"},
            counters={"safety_brakes": 7, "local_detours": 3, "goals_reached": 3, "plans_failed": 0},
        )
    )
    assert _drain(bridge) == [("/api/earcon", {"id": "nav_error", "priority": "normal"})]
    bridge.observe_nav_status(
        _snapshot(
            localization_health={"state": "TRACKING"},
            counters={"safety_brakes": 7, "local_detours": 3, "goals_reached": 3, "plans_failed": 0},
        )
    )
    assert _drain(bridge) == [("/api/earcon", {"id": "nav_ready", "priority": "normal"})]


# Explicit operation cues: relocalization, map save, and RC center-unlock.
def test_explicit_operation_cues():
    bridge = VoiceCueBridge("http://127.0.0.1:8780", sender=lambda _p, _d: None)
    bridge.notify_relocalized(True)
    bridge.notify_relocalized(False)
    bridge.notify_map_saved(True)
    bridge.notify_center_unlock(True)
    bridge.notify_center_unlock(False)

    assert _drain(bridge) == [
        ("/api/earcon", {"id": "nav_ready", "priority": "normal"}),
        ("/api/earcon", {"id": "nav_error", "priority": "normal"}),
        ("/api/earcon", {"id": "nav_ready", "priority": "normal"}),
        ("/api/earcon", {"id": "obstacle_warn", "priority": "ambient", "preserve_mic": True}),
        ("/api/earcon", {"id": "ack_ding", "priority": "ambient", "preserve_mic": True}),
    ]


# Critical E-STOP drops stale queued cues so safety alarm plays immediately.
def test_critical_preempts_queue():
    bridge = VoiceCueBridge("http://127.0.0.1:8780", sender=lambda _p, _d: None)
    bridge.observe_nav_status(_snapshot())
    bridge.notify_mode("nav")
    bridge.notify_center_unlock(True)
    bridge.observe_nav_status(_snapshot(estop=True))

    queued = _drain(bridge)
    assert queued == [
        (
            "/api/earcon",
            {
                "id": "estop_alarm",
                "priority": "critical",
                "interrupt": True,
                "ignore_quiet": True,
            },
        )
    ]


def test_background_worker_dispatches(tmp_path):
    received: list[tuple[str, dict]] = []
    status_file = tmp_path / "nav_status.json"
    status_file.write_text(
        '{"control_mode":"teleop_avoid","estop":false,"counters":{"safety_brakes":0}}',
        encoding="utf-8",
    )

    bridge = VoiceCueBridge(
        "http://127.0.0.1:8780",
        status_path=status_file,
        enable_tts=False,
        poll_interval_s=0.05,
        sender=lambda p, d: received.append((p, d)),
    )
    bridge.start()
    try:
        time.sleep(0.12)
        status_file.write_text(
            '{"control_mode":"teleop_avoid","estop":false,"counters":{"safety_brakes":1}}',
            encoding="utf-8",
        )
        deadline = time.monotonic() + 2.0
        while len(received) < 1 and time.monotonic() < deadline:
            time.sleep(0.05)
        assert (
            "/api/earcon",
            {"id": "obstacle_warn", "priority": "ambient", "preserve_mic": True},
        ) in received
    finally:
        bridge.stop()


# Product modes (nav/map/explore) must not collide with navd control_mode (autonomy/teleop_avoid).
def test_mode_avoids_nav_status_double():
    bridge = VoiceCueBridge("http://127.0.0.1:8780", sender=lambda _p, _d: None)
    bridge.seed_mode("teleop_avoid")
    bridge.notify_mode("teleop_avoid")
    assert _drain(bridge) == []

    bridge.observe_nav_status(_snapshot(control_mode="teleop_avoid"))
    assert _drain(bridge) == []

    bridge.notify_mode("nav")
    assert _drain(bridge) == [("/api/earcon", {"id": "mode_nav", "priority": "normal"})]

    bridge.observe_nav_status(_snapshot(control_mode="autonomy"))
    bridge.observe_nav_status(_snapshot(control_mode="teleop_avoid"))
    assert _drain(bridge) == []


# Explicit mode switch works even before nav_endpoint_status.json has been polled.
def test_notify_mode_before_baseline():
    bridge = VoiceCueBridge("http://127.0.0.1:8780", sender=lambda _p, _d: None)
    bridge.notify_mode("map")
    assert _drain(bridge) == [("/api/earcon", {"id": "mode_map", "priority": "normal"})]
    bridge.notify_mode("map")
    assert _drain(bridge) == []


# Stale nav_endpoint_status.json snapshots must not trigger spurious cues.
def test_stale_nav_status_ignored():
    bridge = VoiceCueBridge("http://127.0.0.1:8780", sender=lambda _p, _d: None)
    bridge.observe_nav_status(_snapshot(stamp_s=time.time(), estop=False))
    assert _drain(bridge) == []

    bridge.observe_nav_status(_snapshot(stamp_s=time.time() - 30.0, estop=True))
    assert _drain(bridge) == []


# Unknown earcon 400 falls back to a legacy core earcon; skipped 400 does NOT trigger fallback.
def test_http_400_fallback_vs_skipped():
    seen: list[tuple[str, dict]] = []

    def sender(path: str, payload: dict) -> None:
        seen.append((path, payload))
        cue_id = payload.get("id")
        if cue_id == "mode_explore":
            raise _http_error(400, {"ok": False, "error": "unknown_earcon"})
        if cue_id == "estop_alarm":
            raise _http_error(400, {"ok": False, "error": "unknown_earcon"})
        if cue_id == "mode_map":
            raise _http_error(400, {"ok": False, "skipped": True, "reason": "voice_busy"})

    bridge = VoiceCueBridge("http://127.0.0.1:8780", sender=sender)
    bridge.start()
    try:
        bridge.notify_mode("explore")
        deadline = time.monotonic() + 2.0
        while len(seen) < 2 and time.monotonic() < deadline:
            time.sleep(0.05)

        bridge.observe_nav_status(_snapshot(estop=False))
        bridge.observe_nav_status(_snapshot(estop=True))
        deadline = time.monotonic() + 2.0
        while len(seen) < 4 and time.monotonic() < deadline:
            time.sleep(0.05)

        # Wait past mode_switch cooldown (0.8s) so mode_map emits and returns skipped=True.
        time.sleep(0.85)
        bridge.notify_mode("map")
        deadline = time.monotonic() + 2.0
        while len(seen) < 5 and time.monotonic() < deadline:
            time.sleep(0.05)
        time.sleep(0.15)

        assert seen == [
            ("/api/earcon", {"id": "mode_explore", "priority": "normal"}),
            ("/api/earcon", {"id": "ack_ding", "priority": "normal"}),
            (
                "/api/earcon",
                {
                    "id": "estop_alarm",
                    "priority": "critical",
                    "interrupt": True,
                    "ignore_quiet": True,
                },
            ),
            (
                "/api/earcon",
                {
                    "id": "reminder_bell",
                    "priority": "critical",
                    "interrupt": True,
                    "ignore_quiet": True,
                },
            ),
            ("/api/earcon", {"id": "mode_map", "priority": "normal"}),
        ]
    finally:
        bridge.stop()


def _drain_emotions(bridge: VoiceCueBridge) -> list[dict]:
    out = []
    while not bridge._emotion_queue.empty():
        item = bridge._emotion_queue.get_nowait()
        if item is not None:
            out.append(item)
    return out


# Avoid degradation and key nav events push matching /api/emotion cues alongside earcons.
def test_avoid_degraded_and_emotions():
    bridge = VoiceCueBridge("http://127.0.0.1:8780", sender=lambda _p, _d: None)
    bridge.observe_nav_status(_snapshot())

    bridge.notify_avoid_degraded(True)
    bridge.notify_avoid_degraded(False)
    bridge.notify_mode("nav")
    assert _drain(bridge) == [
        ("/api/earcon", {"id": "nav_error", "priority": "normal"}),
        ("/api/earcon", {"id": "nav_ready", "priority": "normal"}),
        ("/api/earcon", {"id": "mode_nav", "priority": "normal"}),
    ]
    assert _drain_emotions(bridge) == [
        {"emotion": "sad", "text": "避障离线"},
        {"emotion": "happy", "text": "已就绪"},
        {"emotion": "wink"},
    ]

    bridge.observe_nav_status(_snapshot(counters={"safety_brakes": 1, "local_detours": 0, "goals_reached": 0, "plans_failed": 0}))
    bridge.observe_nav_status(_snapshot(estop=True, counters={"safety_brakes": 1, "local_detours": 0, "goals_reached": 0, "plans_failed": 0}))
    assert _drain_emotions(bridge) == [{"emotion": "surprised", "text": "急停"}]
    _drain(bridge)

    bridge.observe_nav_status(_snapshot(estop=False, counters={"safety_brakes": 1, "local_detours": 0, "goals_reached": 1, "plans_failed": 1}, localization_health={"state": "LOST"}))
    assert _drain_emotions(bridge) == [
        {"emotion": "happy", "text": "已就绪"},
        {"emotion": "happy", "text": "已到达"},
        {"emotion": "sad", "text": "规划失败"},
        {"emotion": "sad", "text": "定位丢失"},
    ]


# Emotion endpoint failures stay isolated and never disrupt earcon dispatch.
def test_emotion_failure_isolates_earcon():
    earcons: list[tuple[str, dict]] = []
    emotion_calls: list[dict] = []

    def _broken_emotion(_path: str, payload: dict) -> None:
        emotion_calls.append(payload)
        raise RuntimeError("emotion endpoint down")

    bridge = VoiceCueBridge(
        "http://127.0.0.1:8780",
        sender=lambda p, d: earcons.append((p, d)),
        emotion_sender=_broken_emotion,
    )
    bridge.start()
    try:
        bridge.notify_avoid_degraded(True)
        deadline = time.monotonic() + 2.0
        while (len(earcons) < 1 or len(emotion_calls) < 1) and time.monotonic() < deadline:
            time.sleep(0.05)
        assert earcons == [("/api/earcon", {"id": "nav_error", "priority": "normal"})]
        assert emotion_calls == [{"emotion": "sad", "text": "避障离线"}]
    finally:
        bridge.stop()


# Non-obstacle safety holds stay quiet; restarted odometry on a static map alerts localization loss.
def test_safety_filter_and_static_loc_drop():
    bridge = VoiceCueBridge("http://127.0.0.1:8780", sender=lambda _p, _d: None)
    bridge.observe_nav_status(
        _snapshot(
            planner_map="/maps/office/map.pcd",
            input_gate={"require_localization_health": True},
            localization_health={"state": "TRACKING", "mode": "localization", "map_loaded": True},
        )
    )

    bridge.observe_nav_status(
        _snapshot(
            planner_map="/maps/office/map.pcd",
            input_gate={"require_localization_health": True},
            last_local={"near_field_stop": False, "final_safety": {"stopped": True, "reason": "inside_geofence"}},
            localization_health={"state": "TRACKING", "mode": "localization", "map_loaded": True},
        )
    )
    assert _drain(bridge) == []

    bridge.observe_nav_status(
        _snapshot(
            planner_map="/maps/office/map.pcd",
            input_gate={"require_localization_health": True},
            last_local={"near_field_stop": False, "final_safety": {"stopped": True, "reason": "brake_blocked"}},
            localization_health={"state": "TRACKING", "mode": "odometry", "map_loaded": False},
        )
    )
    assert _drain(bridge) == [
        ("/api/earcon", {"id": "obstacle_warn", "priority": "ambient", "preserve_mic": True}),
        ("/api/earcon", {"id": "nav_error", "priority": "normal"}),
    ]


# Non-nav modes (teleop_avoid/map/explore) with no planner_map must not emit loc_lost.
def test_non_nav_odom_health_gate_no_false_loc_lost():
    bridge = VoiceCueBridge("http://127.0.0.1:8780", sender=lambda _p, _d: None)
    bridge.observe_nav_status(
        _snapshot(
            control_mode="teleop_avoid",
            planner_map="",
            input_gate={"require_localization_health": True},
            localization_health={"state": "TRACKING", "mode": "odometry", "map_loaded": False},
        )
    )
    bridge.observe_nav_status(
        _snapshot(
            control_mode="teleop_avoid",
            planner_map="",
            input_gate={"require_localization_health": True},
            localization_health={"state": "TRACKING", "mode": "mapping", "map_loaded": False},
        )
    )
    assert _drain(bridge) == []
    assert _drain_emotions(bridge) == []


# SaveMap voice helper notifies both success and failure once per job without requiring nav prewarm.
def test_map_save_voice_notify_helper():
    from gateway.maps.routes import _notify_map_save_voice

    events: list[bool] = []
    gw = SimpleNamespace(_voice_cue_bridge=SimpleNamespace(notify_map_saved=events.append))

    _notify_map_save_voice(gw, {"success": True, "status": {"job_id": "op-1", "state": "RUNNING"}})
    assert events == []

    _notify_map_save_voice(gw, {"success": True, "status": {"job_id": "op-1", "state": "SUCCEEDED"}})
    _notify_map_save_voice(gw, {"success": True, "status": {"job_id": "op-1", "state": "SUCCEEDED"}})
    assert events == [True]

    _notify_map_save_voice(gw, {"success": True, "status": {"job_id": "op-2", "state": "FAILED"}})
    _notify_map_save_voice(gw, {"success": True, "status": {"job_id": "op-2", "state": "FAILED"}})
    assert events == [True, False]


# Relocalization timeout and exception both emit notify_relocalized(False).
def test_relocalize_timeout_and_error_notify_voice(monkeypatch):
    import asyncio

    from gateway.routes import operations
    from gateway.schemas import LocalizationRelocalizationRequest

    events: list[bool] = []
    monkeypatch.setattr(operations, "localization_map_id", lambda _gw, _name: ("office", None))
    monkeypatch.setattr(operations, "_relocalization_service_unavailable_response", lambda _gw: None)

    gw = SimpleNamespace(
        _voice_cue_bridge=SimpleNamespace(notify_relocalized=events.append),
        localization=SimpleNamespace(
            trigger_global_relocalize=lambda timeout_s=45.0: SimpleNamespace(
                timed_out=True, success=False, message="timeout", quality=None, details={}
            )
        ),
    )
    resp = asyncio.run(operations.relocalize(gw, LocalizationRelocalizationRequest(mode="global", map_name="office")))
    assert resp.status_code == 504
    assert events == [False]

    def _boom(timeout_s=45.0):
        raise RuntimeError("slam down")

    gw.localization.trigger_global_relocalize = _boom
    resp2 = asyncio.run(operations.relocalize(gw, LocalizationRelocalizationRequest(mode="global", map_name="office")))
    assert resp2.status_code == 500
    assert events == [False, False]

    # Successful manual relocalization releases navd hold via mode controller.
    released: list[str] = []
    gw._mode_controller = SimpleNamespace(
        notify_relocalization_succeeded=lambda *, reason="": released.append(reason)
    )
    gw.localization.trigger_global_relocalize = lambda timeout_s=45.0: SimpleNamespace(
        timed_out=False, success=True, message="ok", quality=0.9, details={}
    )
    resp3 = asyncio.run(operations.relocalize(gw, LocalizationRelocalizationRequest(mode="global", map_name="office")))
    assert resp3["ok"] is True
    assert released == ["manual_relocalize:global"]
    assert events == [False, False, True]


# Map-mode avoid toggle, nav start/recovery/cancel, follow transitions, and motor overtemp/fault emit cues.
def test_extended_safety_and_interaction_cues():
    sent: list[tuple[str, dict]] = []
    emotions: list[dict] = []
    bridge = VoiceCueBridge(
        "http://127.0.0.1:8780",
        sender=lambda path, payload: sent.append((path, dict(payload))),
        emotion_sender=lambda _path, payload: emotions.append(dict(payload)),
    )
    bridge._send_thread = None

    def _drain():
        out = []
        while not bridge._queue.empty():
            out.append(bridge._queue.get_nowait())
        return out

    # Map mode teleop_avoid toggle is no longer swallowed by mode dedupe.
    bridge.seed_mode("map", teleop_avoid=True)
    bridge.notify_mode("map", teleop_avoid=True)
    assert _drain() == []
    bridge.notify_mode("map", teleop_avoid=False)
    assert [p["id"] for _, p in _drain()] == ["avoid_disabled"]
    bridge.notify_mode("map", teleop_avoid=True)
    assert [p["id"] for _, p in _drain()] == ["avoid_enabled"]

    # Nav start, RotateRecovery, and explicit cancel.
    bridge.observe_nav_status({"counters": {"plans_started": 1, "recoveries": 0}, "recovery_state": 0})
    assert _drain() == []
    bridge.observe_nav_status({"counters": {"plans_started": 2, "recoveries": 0}, "recovery_state": 0})
    assert [p["id"] for _, p in _drain()] == ["nav_start"]
    bridge.observe_nav_status({"counters": {"plans_started": 2, "recoveries": 1}, "recovery_state": 1})
    assert [p["id"] for _, p in _drain()] == ["recovery_pulse"]
    bridge.notify_nav_cancelled()
    assert [p["id"] for _, p in _drain()] == ["nav_cancel"]

    # Visual follow locked -> lost -> stopped transitions.
    bridge.observe_visual_servo({"mode": "following", "target_visible": True, "task_terminal": False})
    assert [p["id"] for _, p in _drain()] == ["follow_locked"]
    bridge.observe_visual_servo({"mode": "searching", "target_visible": False, "task_terminal": False})
    assert [p["id"] for _, p in _drain()] == ["follow_lost"]
    bridge.observe_visual_servo({"mode": "idle", "target_visible": False, "task_terminal": True})
    assert [p["id"] for _, p in _drain()] == ["follow_stopped"]

    # Motor overtemp hysteresis (>65C trigger, <60C reset) and hardware fault.
    bridge.observe_robot_status({"temperature": 62.0, "fault": False, "motors_online": 16, "motors_total": 16})
    assert _drain() == []
    bridge.observe_robot_status({"temperature": 67.0, "fault": False, "motors_online": 16, "motors_total": 16})
    assert [p["id"] for _, p in _drain()] == ["motor_overtemp"]
    bridge.observe_robot_status({"temperature": 66.0, "fault": False, "motors_online": 16, "motors_total": 16})
    assert _drain() == []
    bridge.observe_robot_status({"temperature": 59.0, "fault": True, "motors_online": 15, "motors_total": 16})
    assert [p["id"] for _, p in _drain()] == ["hardware_fault"]

