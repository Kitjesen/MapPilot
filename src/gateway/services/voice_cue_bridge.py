"""Optional non-blocking bridge from LingTu runtime events to local voice audio cues."""

from __future__ import annotations

import json
import logging
import math
import os
import queue
import threading
import time
import urllib.error
import urllib.request
from collections.abc import Mapping
from pathlib import Path
from typing import Any

logger = logging.getLogger(__name__)

_DEFAULT_NAV_STATUS_FILE = "/dev/shm/lingtu/nav_endpoint_status.json"
_POLL_INTERVAL_S = 0.15
_HTTP_TIMEOUT_S = 1.2
_NAV_STATUS_MAX_AGE_S = 5.0

_MODE_CUE_IDS: dict[str, str] = {
    "teleop": "mode_teleop",
    "teleop_avoid": "mode_teleop_avoid",
    "map": "mode_map",
    "nav": "mode_nav",
    "explore": "mode_explore",
}

_MODE_LABELS: dict[str, str] = {
    "teleop": "纯遥控模式",
    "teleop_avoid": "遥控避障模式",
    "map": "建图模式",
    "nav": "自主导航模式",
    "explore": "自主探索模式",
}

_LOCALIZATION_BAD_STATES = frozenset({"LOST", "FAILED", "DIVERGED"})


def _voice_audio_url() -> str:
    return (os.environ.get("LINGTU_VOICE_AUDIO_URL") or "").strip().rstrip("/")


def _tts_enabled() -> bool:
    raw = (os.environ.get("LINGTU_VOICE_CUE_TTS") or "0").strip().lower()
    return raw not in {"0", "false", "no", "off"}


def _nav_status_path() -> Path:
    raw = (os.environ.get("LINGTU_NAV_STATUS_FILE") or _DEFAULT_NAV_STATUS_FILE).strip()
    return Path(raw or _DEFAULT_NAV_STATUS_FILE)


class VoiceCueBridge:
    """Watches native navigation status and dispatches offline earcons/voice cues off the control path."""

    def __init__(
        self,
        base_url: str,
        *,
        status_path: Path | None = None,
        enable_tts: bool = False,
        poll_interval_s: float = _POLL_INTERVAL_S,
        sender: Any | None = None,
    ) -> None:
        self._base_url = base_url.rstrip("/")
        self._status_path = status_path or _nav_status_path()
        self._enable_tts = enable_tts
        self._poll_interval_s = max(0.05, float(poll_interval_s))
        self._sender = sender or self._post_json
        self._stop = threading.Event()
        self._queue: queue.Queue[tuple[str, dict[str, Any]]] = queue.Queue(maxsize=12)
        self._state_lock = threading.Lock()
        self._cooldowns: dict[str, float] = {}
        self._baseline_ready = False
        self._last_mode: str = ""
        self._last_estop: bool = False
        self._last_obstacle_stop: bool = False
        self._last_safety_brakes: int = 0
        self._last_local_detours: int = 0
        self._last_plans_failed: int = 0
        self._last_loc_bad: bool = False
        self._poll_thread: threading.Thread | None = None
        self._send_thread: threading.Thread | None = None

    def start(self) -> None:
        if self._poll_thread is not None and self._poll_thread.is_alive():
            return
        self._stop.clear()
        self._send_thread = threading.Thread(
            target=self._send_loop,
            name="voice-cue-sender",
            daemon=True,
        )
        self._poll_thread = threading.Thread(
            target=self._poll_loop,
            name="voice-cue-watcher",
            daemon=True,
        )
        self._send_thread.start()
        self._poll_thread.start()
        logger.info("VoiceCueBridge started -> %s", self._base_url)

    def stop(self) -> None:
        self._stop.set()
        self._enqueue_raw("", {})
        for thread in (self._poll_thread, self._send_thread):
            if thread is not None and thread.is_alive():
                thread.join(timeout=1.5)
        self._poll_thread = None
        self._send_thread = None

    def seed_mode(self, mode: str) -> None:
        """Record initial boot mode silently so unchanged mode requests do not play a cue."""
        normalized = str(mode or "").strip().lower()
        if not normalized:
            return
        with self._state_lock:
            if not self._last_mode:
                self._last_mode = normalized

    def notify_mode(self, mode: str) -> None:
        """Emit the local pre-recorded voice cue for an explicit mode transition."""
        normalized = str(mode or "").strip().lower()
        if not normalized:
            return
        with self._state_lock:
            if normalized == self._last_mode:
                return
            self._last_mode = normalized
        cue_id = _MODE_CUE_IDS.get(normalized)
        if cue_id:
            self._emit("mode_switch", earcon=cue_id, cooldown_s=0.8)
            return
        label = _MODE_LABELS.get(normalized)
        self._emit("mode_switch", earcon="ack_ding", tts=label, cooldown_s=0.8)

    def observe_nav_status(self, snapshot: Mapping[str, Any]) -> None:
        """Process one nav_endpoint_status snapshot; first sample seeds baseline silently."""
        raw_stamp = snapshot.get("stamp_s")
        if raw_stamp is not None:
            try:
                stamp_s = float(raw_stamp)
            except (TypeError, ValueError):
                return
            if not math.isfinite(stamp_s):
                return
            age_s = time.time() - stamp_s
            if age_s > _NAV_STATUS_MAX_AGE_S or age_s < -1.0:
                return

        counters = snapshot.get("counters")
        counters = counters if isinstance(counters, Mapping) else {}
        last_local = snapshot.get("last_local")
        last_local = last_local if isinstance(last_local, Mapping) else {}
        final_safety = last_local.get("final_safety")
        final_safety = final_safety if isinstance(final_safety, Mapping) else {}
        loc = snapshot.get("localization_health")
        loc = loc if isinstance(loc, Mapping) else {}
        authority = snapshot.get("control_authority")
        authority = authority if isinstance(authority, Mapping) else {}

        estop = bool(snapshot.get("estop") or authority.get("estop_latched"))
        obstacle_stop = bool(last_local.get("near_field_stop") or final_safety.get("stopped"))
        safety_brakes = int(counters.get("safety_brakes") or 0)
        local_detours = int(counters.get("local_detours") or 0)
        plans_failed = int(counters.get("plans_failed") or 0)
        loc_bad = str(loc.get("state") or "").strip().upper() in _LOCALIZATION_BAD_STATES

        events: list[tuple[str, str, str | None, float, float]] = []
        with self._state_lock:
            if not self._baseline_ready:
                self._baseline_ready = True
                self._last_estop = estop
                self._last_obstacle_stop = obstacle_stop
                self._last_safety_brakes = safety_brakes
                self._last_local_detours = local_detours
                self._last_plans_failed = plans_failed
                self._last_loc_bad = loc_bad
                return

            if estop != self._last_estop:
                self._last_estop = estop
                if estop:
                    events.append(("estop_on", "reminder_bell", "急停已触发", 1.0, 2.0))
                else:
                    events.append(("estop_off", "ack_ding", "急停已解除", 1.0, 2.0))

            brake_fired = safety_brakes > self._last_safety_brakes
            stop_entered = obstacle_stop and not self._last_obstacle_stop
            self._last_safety_brakes = safety_brakes
            self._last_obstacle_stop = obstacle_stop
            if (brake_fired or stop_entered) and not estop:
                events.append(("obstacle_brake", "barge_tap", "前方有障碍", 2.0, 6.0))

            if local_detours > self._last_local_detours:
                self._last_local_detours = local_detours
                if not estop:
                    events.append(("local_detour", "thinking_tick", None, 4.0, 0.0))
            else:
                self._last_local_detours = local_detours

            if plans_failed > self._last_plans_failed:
                self._last_plans_failed = plans_failed
                events.append(("plan_failed", "mute_pip", "路径规划失败", 3.0, 5.0))
            else:
                self._last_plans_failed = plans_failed

            if loc_bad and not self._last_loc_bad:
                events.append(("loc_lost", "mute_pip", "定位异常", 5.0, 8.0))
            self._last_loc_bad = loc_bad

        for key, earcon, tts, earcon_cd, tts_cd in events:
            self._emit(key, earcon=earcon, tts=tts, cooldown_s=earcon_cd, tts_cooldown_s=tts_cd)

    def _emit(
        self,
        key: str,
        *,
        earcon: str | None = None,
        tts: str | None = None,
        cooldown_s: float = 2.0,
        tts_cooldown_s: float | None = None,
    ) -> None:
        now = time.monotonic()
        if earcon and self._allow(f"earcon:{key}", cooldown_s, now):
            self._enqueue_raw("/api/earcon", {"id": earcon})
        if tts and self._enable_tts:
            cd = cooldown_s if tts_cooldown_s is None else tts_cooldown_s
            if self._allow(f"tts:{key}", cd, now):
                self._enqueue_raw("/api/tts", {"text": tts, "return_idle": True})

    def _allow(self, bucket: str, cooldown_s: float, now: float) -> bool:
        with self._state_lock:
            last = self._cooldowns.get(bucket, -1e9)
            if now - last < cooldown_s:
                return False
            self._cooldowns[bucket] = now
            return True

    def _enqueue_raw(self, path: str, payload: dict[str, Any]) -> None:
        try:
            self._queue.put_nowait((path, payload))
        except queue.Full:
            try:
                self._queue.get_nowait()
                self._queue.put_nowait((path, payload))
            except queue.Empty:
                pass

    def _poll_loop(self) -> None:
        while not self._stop.is_set():
            try:
                raw = self._status_path.read_text(encoding="utf-8")
                data = json.loads(raw)
                if isinstance(data, Mapping):
                    self.observe_nav_status(data)
            except (OSError, ValueError):
                pass
            self._stop.wait(self._poll_interval_s)

    def _send_loop(self) -> None:
        while not self._stop.is_set():
            try:
                path, payload = self._queue.get(timeout=0.5)
            except queue.Empty:
                continue
            if not path:
                continue
            try:
                self._sender(path, payload)
            except urllib.error.HTTPError as exc:
                # Fall back to standard ack_ding if the audio runtime lacks a local mode WAV cue.
                cue_id = str(payload.get("id") or "") if path == "/api/earcon" else ""
                if exc.code == 400 and cue_id.startswith("mode_"):
                    try:
                        self._sender("/api/earcon", {"id": "ack_ding"})
                    except Exception:
                        logger.debug("VoiceCueBridge fallback ack_ding failed", exc_info=True)
                else:
                    logger.debug("VoiceCueBridge HTTP %s for %s", exc.code, path, exc_info=True)
            except Exception:
                logger.debug("VoiceCueBridge send failed for %s", path, exc_info=True)

    def _post_json(self, path: str, payload: dict[str, Any]) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        req = urllib.request.Request(
            f"{self._base_url}{path}",
            data=body,
            method="POST",
            headers={"Content-Type": "application/json"},
        )
        with urllib.request.urlopen(req, timeout=_HTTP_TIMEOUT_S) as resp:
            resp.read()


def start_voice_cue_bridge(gw: Any) -> VoiceCueBridge | None:
    """Start VoiceCueBridge when LINGTU_VOICE_AUDIO_URL is configured."""
    existing = getattr(gw, "_voice_cue_bridge", None)
    if existing is not None:
        return existing
    url = _voice_audio_url()
    if not url:
        return None
    bridge = VoiceCueBridge(url, enable_tts=_tts_enabled())
    controller = getattr(gw, "_mode_controller", None)
    current_mode = getattr(controller, "current_mode", None)
    if callable(current_mode):
        try:
            state = current_mode()
            bridge.seed_mode(getattr(state, "mode", ""))
        except Exception:
            pass
    bridge.start()
    gw._voice_cue_bridge = bridge
    return bridge


def stop_voice_cue_bridge(gw: Any) -> None:
    bridge = getattr(gw, "_voice_cue_bridge", None)
    if bridge is None:
        return
    try:
        bridge.stop()
    finally:
        gw._voice_cue_bridge = None
