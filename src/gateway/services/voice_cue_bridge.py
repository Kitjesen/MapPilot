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
# Local mode WAV cues last ~1.34s and play synchronously on :8780; allow headroom for lock wait.
_HTTP_TIMEOUT_S = 3.5
_EMOTION_TIMEOUT_S = 0.8
_NAV_STATUS_MAX_AGE_S = 5.0
_WARN_INTERVAL_S = 30.0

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

# Fallback to legacy core earcons if an older askme audio runtime lacks the newer navigation DSP cues.
_FALLBACK_EARCONS: dict[str, str] = {
    "estop_alarm": "reminder_bell",
    "estop_clear": "ack_ding",
    "obstacle_warn": "barge_tap",
    "detour_chime": "thinking_tick",
    "nav_error": "mute_pip",
    "nav_ready": "ack_ding",
    "goal_reached": "ack_ding",
    "nav_start": "ack_ding",
    "nav_cancel": "mute_pip",
    "recovery_pulse": "thinking_tick",
    "follow_locked": "ack_ding",
    "follow_lost": "mute_pip",
    "follow_stopped": "ack_ding",
    "avoid_enabled": "ack_ding",
    "avoid_disabled": "barge_tap",
    "motor_overtemp": "reminder_bell",
    "hardware_fault": "reminder_bell",
}

_LOCALIZATION_BAD_STATES = frozenset({"LOST", "FAILED"})
_OBSTACLE_SAFETY_TOKENS = ("brake", "obstacle", "collision", "blocked")
_MOTOR_OVERTEMP_ON_C = 65.0
_MOTOR_OVERTEMP_OFF_C = 60.0


def _voice_audio_url() -> str:
    return (os.environ.get("LINGTU_VOICE_AUDIO_URL") or "").strip().rstrip("/")


def _tts_enabled() -> bool:
    raw = (os.environ.get("LINGTU_VOICE_CUE_TTS") or "0").strip().lower()
    return raw not in {"0", "false", "no", "off"}


def _nav_status_path() -> Path:
    raw = (os.environ.get("LINGTU_NAV_STATUS_FILE") or _DEFAULT_NAV_STATUS_FILE).strip()
    return Path(raw or _DEFAULT_NAV_STATUS_FILE)


def _read_http_error_body(exc: urllib.error.HTTPError) -> dict[str, Any]:
    try:
        raw = exc.read()
        if not raw:
            return {}
        data = json.loads(raw.decode("utf-8", errors="replace"))
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def _is_unknown_earcon_error(exc: urllib.error.HTTPError) -> bool:
    if exc.code != 400:
        return False
    body = _read_http_error_body(exc)
    if body.get("skipped") is True:
        return False
    err = str(body.get("error") or "").strip().lower()
    if err:
        return err == "unknown_earcon"
    msg = str(body.get("message") or "")
    if not body:
        return True
    return "未知提示音" in msg or "unknown" in msg.lower()


class VoiceCueBridge:
    """Watches native navigation status and dispatches offline earcons/voice cues off the control path."""

    def __init__(
        self,
        base_url: str,
        *,
        status_path: Path | None = None,
        enable_tts: bool = False,
        enable_emotion: bool = True,
        poll_interval_s: float = _POLL_INTERVAL_S,
        sender: Any | None = None,
        emotion_sender: Any | None = None,
    ) -> None:
        self._base_url = base_url.rstrip("/")
        self._status_path = status_path or _nav_status_path()
        self._enable_tts = enable_tts
        self._enable_emotion = bool(enable_emotion)
        self._poll_interval_s = max(0.05, float(poll_interval_s))
        self._sender = sender or self._post_json
        self._emotion_sender = (
            emotion_sender
            if emotion_sender is not None
            else (self._post_emotion if sender is None else None)
        )
        self._stop = threading.Event()
        self._queue: queue.Queue[tuple[str, dict[str, Any]]] = queue.Queue(maxsize=12)
        self._emotion_queue: queue.Queue[dict[str, Any] | None] = queue.Queue(maxsize=6)
        self._state_lock = threading.Lock()
        self._cooldowns: dict[str, float] = {}
        self._baseline_ready = False
        self._last_mode: str = ""
        self._last_teleop_avoid: bool | None = None
        self._last_estop: bool = False
        self._last_obstacle_stop: bool = False
        self._last_safety_brakes: int = 0
        self._last_local_detours: int = 0
        self._last_goals_reached: int = 0
        self._last_plans_started: int = 0
        self._last_plans_failed: int = 0
        self._last_recoveries: int = 0
        self._last_recovery_active: bool = False
        self._last_loc_bad: bool = False
        self._last_follow_phase: str = "idle"
        self._last_motor_overtemp: bool = False
        self._last_hw_fault: bool = False
        self._last_warn_mono: float = 0.0
        self._last_warn_key: str | None = None
        self._poll_thread: threading.Thread | None = None
        self._send_thread: threading.Thread | None = None
        self._emotion_thread: threading.Thread | None = None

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
        if self._enable_emotion and self._emotion_sender is not None:
            self._emotion_thread = threading.Thread(
                target=self._emotion_loop,
                name="voice-cue-emotion",
                daemon=True,
            )
            self._emotion_thread.start()
        logger.info("VoiceCueBridge started -> %s", self._base_url)

    def stop(self) -> None:
        self._stop.set()
        self._enqueue_raw("", {})
        self._enqueue_emotion(None)
        for thread in (self._poll_thread, self._send_thread, self._emotion_thread):
            if thread is not None and thread.is_alive():
                thread.join(timeout=1.5)
        self._poll_thread = None
        self._send_thread = None
        self._emotion_thread = None

    def seed_mode(self, mode: str, *, teleop_avoid: bool | None = None) -> None:
        """Record initial boot mode silently so unchanged mode requests do not play a cue."""
        normalized = str(mode or "").strip().lower()
        if not normalized:
            return
        with self._state_lock:
            if not self._last_mode:
                self._last_mode = normalized
            if self._last_teleop_avoid is None and teleop_avoid is not None:
                self._last_teleop_avoid = bool(teleop_avoid)

    def notify_mode(self, mode: str, *, teleop_avoid: bool | None = None) -> None:
        """Emit the local pre-recorded voice cue for an explicit mode or map-avoid transition."""
        normalized = str(mode or "").strip().lower()
        if not normalized:
            return
        avoid_toggled: bool | None = None
        with self._state_lock:
            if normalized == self._last_mode:
                if (
                    normalized == "map"
                    and teleop_avoid is not None
                    and self._last_teleop_avoid is not None
                    and bool(teleop_avoid) != self._last_teleop_avoid
                ):
                    self._last_teleop_avoid = bool(teleop_avoid)
                    avoid_toggled = self._last_teleop_avoid
                else:
                    if teleop_avoid is not None:
                        self._last_teleop_avoid = bool(teleop_avoid)
                    return
            else:
                self._last_mode = normalized
                if teleop_avoid is not None:
                    self._last_teleop_avoid = bool(teleop_avoid)
        if avoid_toggled is not None:
            if avoid_toggled:
                self._emit(
                    "map_avoid_on",
                    earcon="avoid_enabled",
                    tts="避障已开启",
                    emotion="happy",
                    emotion_text="避障开启",
                    priority="normal",
                    cooldown_s=1.0,
                )
            else:
                self._emit(
                    "map_avoid_off",
                    earcon="avoid_disabled",
                    tts="避障已关闭",
                    emotion="neutral",
                    emotion_text="避障关闭",
                    priority="normal",
                    cooldown_s=1.0,
                )
            return
        cue_id = _MODE_CUE_IDS.get(normalized)
        if cue_id:
            self._emit("mode_switch", earcon=cue_id, emotion="wink", priority="normal", cooldown_s=0.8)
            return
        label = _MODE_LABELS.get(normalized)
        self._emit(
            "mode_switch",
            earcon="ack_ding",
            tts=label,
            emotion="wink",
            priority="normal",
            cooldown_s=0.8,
        )

    def notify_nav_cancelled(self) -> None:
        """Emit distinct feedback when a navigation goal is explicitly cancelled."""
        self._emit(
            "nav_cancel",
            earcon="nav_cancel",
            emotion="neutral",
            emotion_text="已取消",
            priority="normal",
            cooldown_s=1.5,
        )

    def observe_visual_servo(self, status: Mapping[str, Any]) -> None:
        """Emit follow-person cues on locked/lost/stopped transitions."""
        if not isinstance(status, Mapping):
            return
        mode = str(status.get("mode") or status.get("state") or "").strip().lower()
        task_state = str(status.get("task_state") or "").strip().lower()
        terminal = status.get("task_terminal") is True
        visible = status.get("target_visible") is True
        active_follow = (
            not terminal
            and task_state not in {"cancelled", "failed", "succeeded", "completed", "stopped"}
            and (
                "follow" in mode
                or "track" in mode
                or "search" in mode
                or task_state in {"running", "active", "tracking", "searching", "starting"}
            )
        )
        if not active_follow:
            phase = "idle"
        elif visible or mode in {"following", "tracking", "locked"}:
            phase = "locked"
        else:
            phase = "searching"

        event: dict[str, Any] | None = None
        with self._state_lock:
            prev = self._last_follow_phase
            if phase == prev:
                return
            self._last_follow_phase = phase
            if phase == "locked" and prev in {"idle", "searching"}:
                event = {
                    "key": "follow_locked",
                    "earcon": "follow_locked",
                    "tts": "开始跟随",
                    "emotion": "happy",
                    "emotion_text": "跟人中",
                    "priority": "normal",
                    "cooldown_s": 2.0,
                }
            elif phase == "searching" and prev == "locked":
                event = {
                    "key": "follow_lost",
                    "earcon": "follow_lost",
                    "tts": "目标丢失",
                    "emotion": "thinking",
                    "emotion_text": "寻人中",
                    "priority": "ambient",
                    "preserve_mic": True,
                    "cooldown_s": 4.0,
                }
            elif phase == "idle" and prev in {"locked", "searching"}:
                event = {
                    "key": "follow_stopped",
                    "earcon": "follow_stopped",
                    "tts": "停止跟随",
                    "emotion": "neutral",
                    "emotion_text": "已停止",
                    "priority": "normal",
                    "cooldown_s": 1.5,
                }
        if event is not None:
            self._emit(**event)

    def observe_robot_status(self, payload: Mapping[str, Any]) -> None:
        """Emit safety alerts when motor temperature exceeds 65C or a hardware fault occurs."""
        if not isinstance(payload, Mapping):
            return
        raw_temp = payload.get("temperature")
        temp_c: float | None = None
        if isinstance(raw_temp, (int, float)) and math.isfinite(float(raw_temp)):
            temp_c = float(raw_temp)
        motors_online = payload.get("motors_online")
        motors_total = payload.get("motors_total")
        motor_offline = (
            isinstance(motors_online, int)
            and isinstance(motors_total, int)
            and motors_total > 0
            and motors_online < motors_total
        )
        hw_fault = bool(payload.get("fault") is True or motor_offline)

        events: list[dict[str, Any]] = []
        with self._state_lock:
            if temp_c is not None:
                if temp_c >= _MOTOR_OVERTEMP_ON_C and not self._last_motor_overtemp:
                    self._last_motor_overtemp = True
                    events.append(
                        {
                            "key": "motor_overtemp",
                            "earcon": "motor_overtemp",
                            "tts": "电机过温",
                            "emotion": "sad",
                            "emotion_text": "电机过温",
                            "priority": "normal",
                            "cooldown_s": 30.0,
                            "tts_cooldown_s": 30.0,
                        }
                    )
                elif temp_c <= _MOTOR_OVERTEMP_OFF_C:
                    self._last_motor_overtemp = False

            if hw_fault and not self._last_hw_fault:
                events.append(
                    {
                        "key": "hardware_fault",
                        "earcon": "hardware_fault",
                        "tts": "机身异常",
                        "emotion": "surprised",
                        "emotion_text": "机身异常",
                        "priority": "critical",
                        "interrupt": True,
                        "ignore_quiet": True,
                        "cooldown_s": 10.0,
                        "tts_cooldown_s": 10.0,
                    }
                )
            self._last_hw_fault = hw_fault

        for ev in events:
            self._emit(**ev)

    def notify_relocalized(self, ok: bool) -> None:
        """Emit distinct feedback when an explicit relocalization finishes."""
        if ok:
            self._emit(
                "relocalized",
                earcon="nav_ready",
                emotion="happy",
                emotion_text="已就绪",
                priority="normal",
                cooldown_s=1.5,
            )
        else:
            self._emit(
                "relocalize_failed",
                earcon="nav_error",
                emotion="sad",
                emotion_text="定位失败",
                priority="normal",
                cooldown_s=2.0,
            )

    def notify_map_saved(self, ok: bool = True) -> None:
        """Emit feedback when SaveMap completes or fails."""
        if ok:
            self._emit(
                "map_saved",
                earcon="nav_ready",
                emotion="happy",
                emotion_text="已保存",
                priority="normal",
                cooldown_s=2.0,
            )
        else:
            self._emit(
                "map_save_failed",
                earcon="nav_error",
                emotion="sad",
                emotion_text="保存失败",
                priority="normal",
                cooldown_s=2.0,
            )

    def notify_avoid_degraded(self, degraded: bool) -> None:
        """Emit alert when RC avoidance delegation degrades and clear cue on recovery."""
        if degraded:
            self._emit(
                "avoid_degraded",
                earcon="nav_error",
                emotion="sad",
                emotion_text="避障离线",
                priority="normal",
                cooldown_s=3.0,
            )
        else:
            self._emit(
                "avoid_recovered",
                earcon="nav_ready",
                emotion="happy",
                emotion_text="已就绪",
                priority="normal",
                cooldown_s=3.0,
            )

    def notify_center_unlock(self, locked: bool) -> None:
        """Emit subtle cue when physical RC delegation requires centering sticks or unlocks."""
        if locked:
            self._emit(
                "rc_center_locked",
                earcon="obstacle_warn",
                priority="ambient",
                preserve_mic=True,
                cooldown_s=2.5,
            )
        else:
            self._emit(
                "rc_center_unlocked",
                earcon="ack_ding",
                priority="ambient",
                preserve_mic=True,
                cooldown_s=1.0,
            )

    def observe_nav_status(self, snapshot: Mapping[str, Any]) -> None:
        """Process one nav_endpoint_status snapshot; first sample seeds baseline silently."""
        stamp_s = snapshot.get("stamp_s")
        if stamp_s is not None:
            try:
                age_s = time.time() - float(stamp_s)
            except (TypeError, ValueError):
                return
            if age_s > _NAV_STATUS_MAX_AGE_S:
                return

        counters = snapshot.get("counters")
        counters = counters if isinstance(counters, Mapping) else {}
        last_local = snapshot.get("last_local")
        last_local = last_local if isinstance(last_local, Mapping) else {}
        final_safety = last_local.get("final_safety")
        final_safety = final_safety if isinstance(final_safety, Mapping) else {}
        loc = snapshot.get("localization_health")
        loc = loc if isinstance(loc, Mapping) else {}
        input_gate = snapshot.get("input_gate")
        input_gate = input_gate if isinstance(input_gate, Mapping) else {}
        authority = snapshot.get("control_authority")
        authority = authority if isinstance(authority, Mapping) else {}

        estop = bool(snapshot.get("estop") or authority.get("estop_latched"))
        safety_reason = str(final_safety.get("reason") or "").strip().lower()
        safety_obstacle = bool(final_safety.get("stopped")) and (
            not safety_reason
            or any(tok in safety_reason for tok in _OBSTACLE_SAFETY_TOKENS)
        )
        obstacle_stop = bool(last_local.get("near_field_stop") or safety_obstacle)
        safety_brakes = int(counters.get("safety_brakes") or 0)
        local_detours = int(counters.get("local_detours") or 0)
        goals_reached = int(counters.get("goals_reached") or 0)
        plans_started = int(counters.get("plans_started") or 0)
        plans_failed = int(counters.get("plans_failed") or 0)
        recoveries = int(counters.get("recoveries") or 0)
        recovery_active = int(snapshot.get("recovery_state") or 0) > 0
        loc_state = str(loc.get("state") or "").strip().upper()
        loc_mode = str(loc.get("mode") or "").strip().lower()
        # Only require static-map localization when a static planner map is loaded;
        # teleop_avoid/map/explore also enable require_localization_health for live odom.
        requires_static_loc = bool(snapshot.get("planner_map"))
        static_loc_dropped = requires_static_loc and (
            (bool(loc_mode) and loc_mode != "localization")
            or loc.get("map_loaded") is False
        )
        loc_bad = loc_state in _LOCALIZATION_BAD_STATES or static_loc_dropped

        events: list[dict[str, Any]] = []
        with self._state_lock:
            if not self._baseline_ready:
                self._baseline_ready = True
                self._last_estop = estop
                self._last_obstacle_stop = obstacle_stop
                self._last_safety_brakes = safety_brakes
                self._last_local_detours = local_detours
                self._last_goals_reached = goals_reached
                self._last_plans_started = plans_started
                self._last_plans_failed = plans_failed
                self._last_recoveries = recoveries
                self._last_recovery_active = recovery_active
                self._last_loc_bad = loc_bad
                return

            if estop != self._last_estop:
                self._last_estop = estop
                if estop:
                    events.append(
                        {
                            "key": "estop_on",
                            "earcon": "estop_alarm",
                            "tts": "急停已触发",
                            "emotion": "surprised",
                            "emotion_text": "急停",
                            "priority": "critical",
                            "interrupt": True,
                            "ignore_quiet": True,
                            "cooldown_s": 1.0,
                            "tts_cooldown_s": 2.0,
                        }
                    )
                else:
                    events.append(
                        {
                            "key": "estop_off",
                            "earcon": "estop_clear",
                            "tts": "急停已解除",
                            "emotion": "happy",
                            "emotion_text": "已就绪",
                            "priority": "normal",
                            "cooldown_s": 1.0,
                            "tts_cooldown_s": 2.0,
                        }
                    )

            brake_fired = safety_brakes > self._last_safety_brakes
            stop_entered = obstacle_stop and not self._last_obstacle_stop
            self._last_safety_brakes = safety_brakes
            self._last_obstacle_stop = obstacle_stop
            if (brake_fired or stop_entered) and not estop:
                events.append(
                    {
                        "key": "obstacle_brake",
                        "earcon": "obstacle_warn",
                        "tts": "前方有障碍",
                        "emotion": "sad",
                        "emotion_text": "前方障碍",
                        "priority": "ambient",
                        "preserve_mic": True,
                        "cooldown_s": 2.0,
                        "tts_cooldown_s": 6.0,
                    }
                )

            if local_detours > self._last_local_detours:
                self._last_local_detours = local_detours
                if not estop:
                    events.append(
                        {
                            "key": "local_detour",
                            "earcon": "detour_chime",
                            "tts": None,
                            "priority": "ambient",
                            "preserve_mic": True,
                            "cooldown_s": 4.0,
                            "tts_cooldown_s": 0.0,
                        }
                    )
            else:
                self._last_local_detours = local_detours

            if plans_started > self._last_plans_started:
                self._last_plans_started = plans_started
                if not estop:
                    events.append(
                        {
                            "key": "nav_start",
                            "earcon": "nav_start",
                            "tts": None,
                            "priority": "ambient",
                            "preserve_mic": True,
                            "cooldown_s": 1.5,
                            "tts_cooldown_s": 0.0,
                        }
                    )
            else:
                self._last_plans_started = plans_started

            recovery_entered = (recovery_active and not self._last_recovery_active) or (
                recoveries > self._last_recoveries
            )
            self._last_recovery_active = recovery_active
            self._last_recoveries = recoveries
            if recovery_entered and not estop:
                events.append(
                    {
                        "key": "recovery_rotate",
                        "earcon": "recovery_pulse",
                        "tts": None,
                        "emotion": "thinking",
                        "emotion_text": "脱困中",
                        "priority": "ambient",
                        "preserve_mic": True,
                        "cooldown_s": 3.0,
                        "tts_cooldown_s": 0.0,
                    }
                )

            if goals_reached > self._last_goals_reached:
                self._last_goals_reached = goals_reached
                if not estop:
                    events.append(
                        {
                            "key": "goal_reached",
                            "earcon": "goal_reached",
                            "tts": None,
                            "emotion": "happy",
                            "emotion_text": "已到达",
                            "priority": "normal",
                            "cooldown_s": 2.0,
                            "tts_cooldown_s": 0.0,
                        }
                    )
            else:
                self._last_goals_reached = goals_reached

            if plans_failed > self._last_plans_failed:
                self._last_plans_failed = plans_failed
                events.append(
                    {
                        "key": "plan_failed",
                        "earcon": "nav_error",
                        "tts": "路径规划失败",
                        "emotion": "sad",
                        "emotion_text": "规划失败",
                        "priority": "normal",
                        "cooldown_s": 3.0,
                        "tts_cooldown_s": 5.0,
                    }
                )
            else:
                self._last_plans_failed = plans_failed

            if loc_bad and not self._last_loc_bad:
                events.append(
                    {
                        "key": "loc_lost",
                        "earcon": "nav_error",
                        "tts": "定位异常",
                        "emotion": "sad",
                        "emotion_text": "定位丢失",
                        "priority": "normal",
                        "cooldown_s": 5.0,
                        "tts_cooldown_s": 8.0,
                    }
                )
            elif (not loc_bad) and self._last_loc_bad:
                events.append(
                    {
                        "key": "loc_recovered",
                        "earcon": "nav_ready",
                        "tts": None,
                        "emotion": "happy",
                        "emotion_text": "已就绪",
                        "priority": "normal",
                        "cooldown_s": 5.0,
                        "tts_cooldown_s": 0.0,
                    }
                )
            self._last_loc_bad = loc_bad

        for ev in events:
            self._emit(**ev)

    def _emit(
        self,
        key: str,
        *,
        earcon: str | None = None,
        tts: str | None = None,
        emotion: str | None = None,
        emotion_text: str | None = None,
        priority: str = "normal",
        interrupt: bool | None = None,
        ignore_quiet: bool | None = None,
        preserve_mic: bool | None = None,
        cooldown_s: float = 2.0,
        tts_cooldown_s: float | None = None,
    ) -> None:
        now = time.monotonic()
        if earcon and self._allow(f"earcon:{key}", cooldown_s, now):
            payload: dict[str, Any] = {"id": earcon, "priority": priority}
            if interrupt is not None:
                payload["interrupt"] = bool(interrupt)
            if ignore_quiet is not None:
                payload["ignore_quiet"] = bool(ignore_quiet)
            if preserve_mic is not None:
                payload["preserve_mic"] = bool(preserve_mic)
            self._enqueue_raw("/api/earcon", payload, preempt=(priority == "critical"))
        if emotion and self._enable_emotion and self._allow(f"emotion:{key}", cooldown_s, now):
            emo_payload: dict[str, Any] = {"emotion": emotion}
            if emotion_text:
                emo_payload["text"] = emotion_text
            self._enqueue_emotion(emo_payload, preempt=(priority == "critical"))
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

    def _enqueue_raw(self, path: str, payload: dict[str, Any], *, preempt: bool = False) -> None:
        if preempt:
            # Drop stale low-priority queued cues so critical safety alarms play immediately.
            while True:
                try:
                    self._queue.get_nowait()
                except queue.Empty:
                    break
        try:
            self._queue.put_nowait((path, payload))
        except queue.Full:
            try:
                self._queue.get_nowait()
                self._queue.put_nowait((path, payload))
            except queue.Empty:
                pass

    def _enqueue_emotion(self, payload: dict[str, Any] | None, *, preempt: bool = False) -> None:
        if preempt:
            while True:
                try:
                    self._emotion_queue.get_nowait()
                except queue.Empty:
                    break
        try:
            self._emotion_queue.put_nowait(payload)
        except queue.Full:
            try:
                self._emotion_queue.get_nowait()
                self._emotion_queue.put_nowait(payload)
            except queue.Empty:
                pass

    def _warn_send_failure(self, key: str, msg: str) -> None:
        now = time.monotonic()
        if key != self._last_warn_key or (now - self._last_warn_mono) >= _WARN_INTERVAL_S:
            logger.warning("VoiceCueBridge %s", msg)
            self._last_warn_mono = now
            self._last_warn_key = key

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

    def _fallback_earcon_id(self, cue_id: str) -> str | None:
        if cue_id.startswith("mode_"):
            return "ack_ding"
        return _FALLBACK_EARCONS.get(cue_id)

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
                if self._last_warn_key is not None:
                    logger.info("VoiceCueBridge audio endpoint recovered (%s)", self._base_url)
                    self._last_warn_key = None
            except urllib.error.HTTPError as exc:
                cue_id = str(payload.get("id") or "") if path == "/api/earcon" else ""
                fallback = self._fallback_earcon_id(cue_id) if _is_unknown_earcon_error(exc) else None
                if fallback:
                    fb_payload = dict(payload)
                    fb_payload["id"] = fallback
                    try:
                        self._sender("/api/earcon", fb_payload)
                    except Exception:
                        logger.debug("VoiceCueBridge fallback %s failed", fallback, exc_info=True)
                elif exc.code >= 500:
                    self._warn_send_failure(f"http:{exc.code}", f"HTTP {exc.code} for {path}")
                else:
                    logger.debug("VoiceCueBridge HTTP %s for %s", exc.code, path)
            except Exception as exc:
                self._warn_send_failure(
                    f"exc:{type(exc).__name__}",
                    f"send failed for {path} ({type(exc).__name__})",
                )

    def _emotion_loop(self) -> None:
        while not self._stop.is_set():
            try:
                payload = self._emotion_queue.get(timeout=0.5)
            except queue.Empty:
                continue
            if payload is None or self._emotion_sender is None:
                continue
            try:
                self._emotion_sender("/api/emotion", payload)
            except Exception:
                logger.debug("VoiceCueBridge optional /api/emotion failed", exc_info=True)

    def _post_emotion(self, path: str, payload: dict[str, Any]) -> None:
        self._post_json(path, payload, timeout_s=_EMOTION_TIMEOUT_S)

    def _post_json(
        self,
        path: str,
        payload: dict[str, Any],
        *,
        timeout_s: float = _HTTP_TIMEOUT_S,
    ) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        req = urllib.request.Request(
            f"{self._base_url}{path}",
            data=body,
            method="POST",
            headers={"Content-Type": "application/json"},
        )
        with urllib.request.urlopen(req, timeout=timeout_s) as resp:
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
            bridge.seed_mode(
                getattr(state, "mode", ""),
                teleop_avoid=getattr(state, "teleop_avoid", None),
            )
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
