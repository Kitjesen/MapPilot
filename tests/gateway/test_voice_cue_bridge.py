from __future__ import annotations

import time
import urllib.error
from types import SimpleNamespace

from gateway.services.voice_cue_bridge import VoiceCueBridge, start_voice_cue_bridge, stop_voice_cue_bridge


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


def test_bridge_disabled_without_env(monkeypatch):
    monkeypatch.delenv("LINGTU_VOICE_AUDIO_URL", raising=False)
    gw = SimpleNamespace()
    assert start_voice_cue_bridge(gw) is None
    assert not hasattr(gw, "_voice_cue_bridge")
    stop_voice_cue_bridge(gw)


def test_bridge_baseline_silent_and_emits_cues_without_arrival():
    sent: list[tuple[str, dict]] = []
    bridge = VoiceCueBridge("http://127.0.0.1:8780", enable_tts=False, sender=lambda p, d: sent.append((p, d)))

    # First snapshot seeds baseline silently (even with nonzero historical counters).
    bridge.observe_nav_status(_snapshot(counters={"safety_brakes": 5, "local_detours": 2, "goals_reached": 1, "plans_failed": 0}))
    assert _drain(bridge) == []

    # Obstacle brake triggers barge_tap only when cloud TTS is disabled; rapid repeat is debounced.
    bridge.observe_nav_status(_snapshot(counters={"safety_brakes": 6, "local_detours": 2, "goals_reached": 1, "plans_failed": 0}))
    assert _drain(bridge) == [("/api/earcon", {"id": "barge_tap"})]
    bridge.observe_nav_status(_snapshot(counters={"safety_brakes": 7, "local_detours": 2, "goals_reached": 1, "plans_failed": 0}))
    assert _drain(bridge) == []

    # Local detour emits subtle thinking_tick only.
    bridge.observe_nav_status(_snapshot(counters={"safety_brakes": 7, "local_detours": 3, "goals_reached": 1, "plans_failed": 0}))
    assert _drain(bridge) == [("/api/earcon", {"id": "thinking_tick"})]

    # E-STOP activate & clear emit distinct earcons.
    bridge.observe_nav_status(_snapshot(estop=True, counters={"safety_brakes": 7, "local_detours": 3, "goals_reached": 1, "plans_failed": 0}))
    assert _drain(bridge) == [("/api/earcon", {"id": "reminder_bell"})]
    bridge.observe_nav_status(_snapshot(estop=False, counters={"safety_brakes": 7, "local_detours": 3, "goals_reached": 1, "plans_failed": 0}))
    assert _drain(bridge) == [("/api/earcon", {"id": "ack_ding"})]

    # Mode change emits local offline voice cue even with enable_tts=False.
    bridge.notify_mode("nav")
    assert _drain(bridge) == [("/api/earcon", {"id": "mode_nav"})]

    # Goal arrival must stay completely silent.
    bridge.observe_nav_status(_snapshot(control_mode="nav", counters={"safety_brakes": 7, "local_detours": 3, "goals_reached": 2, "plans_failed": 0}))
    assert _drain(bridge) == []


def test_bridge_background_worker_dispatches(tmp_path):
    received: list[tuple[str, dict]] = []
    status_file = tmp_path / "nav_status.json"
    status_file.write_text('{"control_mode":"teleop_avoid","estop":false,"counters":{"safety_brakes":0}}', encoding="utf-8")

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
        status_file.write_text('{"control_mode":"teleop_avoid","estop":false,"counters":{"safety_brakes":1}}', encoding="utf-8")
        deadline = time.monotonic() + 2.0
        while len(received) < 1 and time.monotonic() < deadline:
            time.sleep(0.05)
        assert ("/api/earcon", {"id": "barge_tap"}) in received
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
    assert _drain(bridge) == [("/api/earcon", {"id": "mode_nav"})]

    bridge.observe_nav_status(_snapshot(control_mode="autonomy"))
    bridge.observe_nav_status(_snapshot(control_mode="teleop_avoid"))
    assert _drain(bridge) == []


# Explicit mode switch works even before nav_endpoint_status.json has been polled.
def test_notify_mode_before_baseline():
    bridge = VoiceCueBridge("http://127.0.0.1:8780", sender=lambda _p, _d: None)
    bridge.notify_mode("map")
    assert _drain(bridge) == [("/api/earcon", {"id": "mode_map"})]
    bridge.notify_mode("map")
    assert _drain(bridge) == []


# Stale nav_endpoint_status.json snapshots must not trigger spurious cues.
def test_stale_nav_status_ignored():
    bridge = VoiceCueBridge("http://127.0.0.1:8780", sender=lambda _p, _d: None)
    bridge.observe_nav_status(_snapshot(stamp_s=time.time(), estop=False))
    assert _drain(bridge) == []

    bridge.observe_nav_status(_snapshot(stamp_s=time.time() - 30.0, estop=True))
    assert _drain(bridge) == []


def test_mode_cue_falls_back_to_ack_ding_on_http_400():
    seen: list[tuple[str, dict]] = []

    def sender(path: str, payload: dict) -> None:
        seen.append((path, payload))
        if payload.get("id") == "mode_explore":
            raise urllib.error.HTTPError("http://127.0.0.1:8780/api/earcon", 400, "Bad Request", {}, None)

    bridge = VoiceCueBridge("http://127.0.0.1:8780", sender=sender)
    bridge.start()
    try:
        bridge.notify_mode("explore")
        deadline = time.monotonic() + 2.0
        while len(seen) < 2 and time.monotonic() < deadline:
            time.sleep(0.05)
        assert seen == [
            ("/api/earcon", {"id": "mode_explore"}),
            ("/api/earcon", {"id": "ack_ding"}),
        ]
    finally:
        bridge.stop()
