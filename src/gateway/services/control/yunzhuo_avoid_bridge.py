"""Delegate physical Yunzhuo RC sticks through navd obstacle avoidance.

In avoidance/autonomy modes (teleop_avoid, map with avoidance, nav, explore),
this bridge keeps Brainstem's TTL-guarded stick delegation active so physical
Yunzhuo sticks do not bypass navd, and forwards stick intent as typed
OperatorMotion samples (manual_mode=False) to navd. Switching to raw teleop
or stopping Gateway immediately disables delegation so Brainstem restores
direct manual RC control.
"""

from __future__ import annotations

import http.client
import json
import logging
import math
import os
import threading
import time
from collections.abc import Mapping
from typing import Any
from urllib.parse import urlparse

from gateway.services.runtime.runtime_status import robot_model as gateway_robot_model

logger = logging.getLogger(__name__)

SOURCE_ID = "yunzhuo:rc"
DEFAULT_ADMIN_URL = "http://127.0.0.1:5054"
DEFAULT_POLL_HZ = 30.0
DEFAULT_DELEGATION_TTL_MS = 1500
DEFAULT_HEARTBEAT_INTERVAL_S = 0.4
DEFAULT_REFUSED_RETRY_S = 1.0
DEFAULT_CLAIM_RENEW_S = 0.5
DEFAULT_CENTER_RELEASE_S = 0.15
DEFAULT_MAX_LINEAR_MPS = 1.0
DEFAULT_MAX_ANGULAR_RPS = 1.0
_DELEGATION_DEGRADE_FAILURES = 3


def _current_mode_state(gw: Any) -> Any:
    mode_ctrl = getattr(gw, "_mode_controller", None)
    if mode_ctrl is None:
        return None
    getter = getattr(mode_ctrl, "current_mode", None)
    if callable(getter):
        return getter()
    return getattr(mode_ctrl, "state", None)


def should_delegate_mode(gw: Any) -> tuple[bool, bool]:
    """Return (want_delegation, mode_switching) from Gateway's mode controller."""
    state = _current_mode_state(gw)
    if state is None:
        return False, False
    mode = str(getattr(state, "mode", "") or "").strip().lower()
    switching = bool(getattr(state, "switching", False))
    teleop_avoid = bool(getattr(state, "teleop_avoid", mode != "teleop"))
    if switching:
        target = str(getattr(state, "target_mode", "") or "").strip().lower()
        if target == "teleop":
            return False, True
        return mode != "teleop" and teleop_avoid, True
    return mode != "teleop" and teleop_avoid, False


def _clamp_finite(value: Any, limit: float) -> float:
    try:
        num = float(value)
    except (TypeError, ValueError):
        return 0.0
    if not math.isfinite(num):
        return 0.0
    bound = abs(float(limit))
    return max(-bound, min(bound, num))


_NON_BRAINSTEM_MODEL_TOKENS = ("go2", "b2", "unitree", "paxini", "tora")
_COLD_BOOT_PROBE_INTERVAL_S = 1.0
_COLD_BOOT_PROBE_MAX_ATTEMPTS = 30


def _is_non_brainstem_model(model: str) -> bool:
    return any(tok in model for tok in _NON_BRAINSTEM_MODEL_TOKENS)


def _gateway_real_env(gw: Any) -> bool:
    state = _current_mode_state(gw)
    env = (
        str(
            getattr(gw, "_compiled_env", "")
            or getattr(state, "env", "")
            or getattr(gw, "_runtime_env", "")
            or ""
        )
        .strip()
        .lower()
    )
    return env == "real"


def _resolve_admin_url(gw: Any) -> str | None:
    if os.environ.get("LINGTU_YUNZHUO_AVOID_BRIDGE", "1").strip().lower() in {
        "0",
        "false",
        "off",
        "no",
    }:
        return None
    explicit = os.environ.get("LINGTU_BRAINSTEM_ADMIN_URL", "").strip()
    if explicit:
        return explicit.rstrip("/")
    if not _gateway_real_env(gw):
        return None
    source = getattr(gw, "_observations", None)
    if source is not None:
        try:
            caps = source.capabilities()
        except Exception:
            caps = None
        if isinstance(caps, Mapping) and caps.get("provider") == "brainstem":
            return DEFAULT_ADMIN_URL
    model = str(gateway_robot_model(gw) or "").strip().lower()
    if _is_non_brainstem_model(model):
        return None
    if "thunder" in model or "doso" in model:
        return DEFAULT_ADMIN_URL
    return None


def _can_cold_boot_probe(gw: Any) -> bool:
    """True only in env=real when platform identity is not yet known to be non-DOSO."""
    if os.environ.get("LINGTU_YUNZHUO_AVOID_BRIDGE", "1").strip().lower() in {
        "0",
        "false",
        "off",
        "no",
    }:
        return False
    if not _gateway_real_env(gw):
        return False
    model = str(gateway_robot_model(gw) or "").strip().lower()
    return not _is_non_brainstem_model(model)


def _resolve_admin_token() -> str | None:
    for key in ("LINGTU_BRAINSTEM_ADMIN_TOKEN", "DOSO_POLICY_ADMIN_TOKEN"):
        token = os.environ.get(key, "").strip()
        if token:
            return token
    return None


class BrainstemRemoteClient:
    """Keep-alive loopback HTTP client for Brainstem's /v1/remote/* endpoints."""

    def __init__(
        self,
        base_url: str,
        *,
        timeout_s: float = 0.25,
        admin_token: str | None = None,
        quiet: bool = False,
    ) -> None:
        parsed = urlparse(base_url)
        self._host = parsed.hostname or "127.0.0.1"
        self._port = int(parsed.port or (443 if parsed.scheme == "https" else 80))
        self._timeout_s = max(0.05, float(timeout_s))
        resolved_token = _resolve_admin_token() if admin_token is None else str(admin_token).strip()
        self._admin_token: str | None = resolved_token or None
        self._quiet = bool(quiet)
        self._conn: http.client.HTTPConnection | None = None
        self._last_warn_mono = 0.0
        self._last_warn_key: tuple[str, str, str] | None = None

    def _warn_failure(self, method: str, path: str, detail: str) -> None:
        if self._quiet:
            logger.debug("YunzhuoAvoidBridge probe %s %s failed (%s)", method, path, detail)
            return
        now = time.monotonic()
        key = (method, path, detail)
        if key != self._last_warn_key or (now - self._last_warn_mono) >= 30.0:
            logger.warning(
                "YunzhuoAvoidBridge Brainstem %s %s failed (%s); physical RC bypasses avoidance",
                method,
                path,
                detail,
            )
            self._last_warn_mono = now
            self._last_warn_key = key

    def close(self) -> None:
        conn = self._conn
        self._conn = None
        if conn is not None:
            try:
                conn.close()
            except Exception:
                pass

    def _request_json(
        self,
        method: str,
        path: str,
        payload: Mapping[str, Any] | None = None,
    ) -> dict[str, Any] | None:
        body = json.dumps(payload).encode("utf-8") if payload is not None else None
        headers: dict[str, str] = {}
        if body is not None:
            headers["Content-Type"] = "application/json"
        if self._admin_token:
            headers["Authorization"] = f"Bearer {self._admin_token}"
        for attempt in range(2):
            try:
                if self._conn is None:
                    self._conn = http.client.HTTPConnection(
                        self._host, self._port, timeout=self._timeout_s
                    )
                self._conn.request(method, path, body=body, headers=headers)
                resp = self._conn.getresponse()
                raw = resp.read()
                if resp.status != 200:
                    self._warn_failure(method, path, f"HTTP {resp.status}")
                    return None
                data = json.loads(raw.decode("utf-8"))
                if self._last_warn_key is not None:
                    logger.info("YunzhuoAvoidBridge Brainstem endpoint recovered (%s %s)", method, path)
                    self._last_warn_key = None
                return data if isinstance(data, dict) else None
            except Exception as exc:
                self.close()
                if attempt == 1:
                    self._warn_failure(method, path, type(exc).__name__)
                    return None
        return None

    def set_delegation(self, enabled: bool, *, ttl_ms: int = DEFAULT_DELEGATION_TTL_MS) -> dict[str, Any] | None:
        return self._request_json(
            "POST",
            "/v1/remote/delegation",
            {"enabled": bool(enabled), "ttl_ms": int(ttl_ms)},
        )

    def get_state(self) -> dict[str, Any] | None:
        return self._request_json("GET", "/v1/remote/state")

    def get_health(self) -> dict[str, Any] | None:
        return self._request_json("GET", "/health")


class YunzhuoAvoidBridge:
    """Syncs Brainstem stick delegation with mode and routes sticks into navd."""

    def __init__(
        self,
        gw: Any,
        client: Any,
        *,
        poll_hz: float = DEFAULT_POLL_HZ,
        delegation_ttl_ms: int = DEFAULT_DELEGATION_TTL_MS,
        heartbeat_interval_s: float = DEFAULT_HEARTBEAT_INTERVAL_S,
        refused_retry_s: float = DEFAULT_REFUSED_RETRY_S,
        claim_renew_s: float = DEFAULT_CLAIM_RENEW_S,
        center_release_s: float = DEFAULT_CENTER_RELEASE_S,
        max_linear_mps: float = DEFAULT_MAX_LINEAR_MPS,
        max_angular_rps: float = DEFAULT_MAX_ANGULAR_RPS,
    ) -> None:
        self._gw = gw
        self._client = client
        self._poll_period_s = 1.0 / max(5.0, float(poll_hz))
        self._delegation_ttl_ms = max(200, int(delegation_ttl_ms))
        self._heartbeat_interval_s = max(0.1, float(heartbeat_interval_s))
        self._refused_retry_s = max(self._heartbeat_interval_s, float(refused_retry_s))
        self._claim_renew_s = max(0.1, float(claim_renew_s))
        self._center_release_s = max(0.0, float(center_release_s))
        self._max_linear_mps = max(0.1, float(max_linear_mps))
        self._max_angular_rps = max(0.1, float(max_angular_rps))

        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._delegated = False
        self._delegation_refused = False
        self._delegation_reason = ""
        self._active_profile = ""
        self._delegation_failures = 0
        self._delegation_degraded = False
        self._last_heartbeat_mono = 0.0
        self._claimed = False
        self._last_claim_mono = 0.0
        self._centered_since_mono: float | None = None
        self._await_center_unlock = False
        self._last_motion_allowed = False
        self._epoch = max(1, time.monotonic_ns())
        self._seq = 0
        self._snapshot_lock = threading.Lock()
        self._snapshot: dict[str, Any] = {
            "available": False,
            "delegated": False,
            "delegation_degraded": False,
            "delegation_reason": "",
            "active_profile": "",
            "handstand_cmd": False,
            "claimed": False,
            "await_center_unlock": False,
            "remote_active": False,
            "stick_active": False,
            "brainstem_owner": "none",
            "cms_state": "",
            "motor_output_enabled": None,
            "updated_mono": 0.0,
        }

    def snapshot(self) -> dict[str, Any]:
        with self._snapshot_lock:
            return dict(self._snapshot)

    def _record_snapshot(
        self,
        *,
        now: float,
        state: Mapping[str, Any] | None,
        delegated: bool,
    ) -> None:
        remote = state.get("remote") if isinstance(state, Mapping) and isinstance(state.get("remote"), Mapping) else {}
        data = {
            "available": state is not None,
            "delegated": bool(delegated),
            "delegation_degraded": bool(self._delegation_degraded),
            "delegation_reason": self._delegation_reason,
            "active_profile": self._active_profile,
            "handstand_cmd": bool(state.get("handstand_cmd")) if isinstance(state, Mapping) else False,
            "claimed": bool(self._claimed),
            "await_center_unlock": bool(self._await_center_unlock),
            "remote_active": bool(remote.get("active")),
            "stick_active": bool(remote.get("stick_active")),
            "brainstem_owner": str(state.get("control_owner") or "none").strip().lower()
            if isinstance(state, Mapping)
            else "none",
            "cms_state": str(state.get("cms_state") or "").strip().lower()
            if isinstance(state, Mapping)
            else "",
            "motor_output_enabled": state.get("motor_output_enabled")
            if isinstance(state, Mapping)
            else None,
            "updated_mono": float(now),
        }
        with self._snapshot_lock:
            self._snapshot = data

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(
            target=self._loop,
            name="yunzhuo-avoid-bridge",
            daemon=True,
        )
        self._thread.start()
        logger.info("YunzhuoAvoidBridge started")

    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None and thread is not threading.current_thread() and thread.is_alive():
            thread.join(timeout=2.0)
        self._thread = None
        self._release_navd("bridge_stop")
        if self._delegated:
            try:
                self._client.set_delegation(False, ttl_ms=self._delegation_ttl_ms)
            except Exception:
                pass
            self._delegated = False
        self._delegation_refused = False
        self._delegation_reason = ""
        self._active_profile = ""
        self._delegation_failures = 0
        self._delegation_degraded = False
        close = getattr(self._client, "close", None)
        if callable(close):
            close()

    def _inspect_refusal(self, state: Mapping[str, Any]) -> tuple[str, str]:
        profile = ""
        get_health = getattr(self._client, "get_health", None)
        if callable(get_health):
            try:
                health = get_health()
                if isinstance(health, Mapping):
                    profile = str(health.get("active_profile") or "").strip()
            except Exception:
                logger.debug("YunzhuoAvoidBridge health lookup failed", exc_info=True)
        if state.get("handstand_cmd") is True or "handstand" in profile.lower():
            return "policy_disables_delegation", profile
        return "delegation_refused", profile

    def _next_seq(self) -> int:
        self._seq += 1
        return self._seq

    def _release_navd(self, reason: str) -> None:
        if not self._claimed:
            self._centered_since_mono = None
            return
        publisher = getattr(self._gw, "_teleop_native_publisher", None)
        if publisher is not None:
            try:
                publisher.quiesce_and_send_zero(
                    source_id=SOURCE_ID,
                    source_epoch=self._epoch,
                    sequence=self._next_seq(),
                    reason=reason,
                    timeout_s=0.5,
                )
            except Exception:
                logger.debug("YunzhuoAvoidBridge hold failed (%s)", reason, exc_info=True)
            try:
                publisher.release_source(
                    source_id=SOURCE_ID,
                    source_epoch=self._epoch,
                    sequence=self._next_seq(),
                    reason=reason,
                )
            except Exception:
                logger.debug("YunzhuoAvoidBridge release failed (%s)", reason, exc_info=True)
        self._claimed = False
        self._centered_since_mono = None
        self._epoch = max(self._epoch + 1, time.monotonic_ns())

    def step_once(self, now_mono: float | None = None) -> None:
        now = time.monotonic() if now_mono is None else float(now_mono)
        want_delegated, switching = should_delegate_mode(self._gw)

        if not want_delegated:
            if self._claimed:
                self._release_navd("mode_teleop")
            self._await_center_unlock = False
            self._last_motion_allowed = False
            self._delegation_refused = False
            self._delegation_reason = ""
            self._active_profile = ""
            self._delegation_failures = 0
            was_degraded = self._delegation_degraded
            self._set_delegation_degraded(False)
            state: dict[str, Any] | None = None
            if self._delegated:
                resp = self._client.set_delegation(False, ttl_ms=self._delegation_ttl_ms)
                if resp is not None:
                    self._delegated = False
                    self._last_heartbeat_mono = now
                    state = resp
            elif (now - self._last_heartbeat_mono) >= self._heartbeat_interval_s:
                state = self._client.get_state()
                self._last_heartbeat_mono = now
            if state is not None:
                self._record_snapshot(now=now, state=state, delegated=self._delegated)
            elif was_degraded:
                with self._snapshot_lock:
                    self._snapshot["delegation_degraded"] = False
                    self._snapshot["delegation_reason"] = ""
                    self._snapshot["active_profile"] = ""
            return

        was_delegated = self._delegated
        was_refused = self._delegation_refused
        if self._delegated:
            need_heartbeat = (now - self._last_heartbeat_mono) >= self._heartbeat_interval_s
        elif self._delegation_refused:
            # Back off POST retries while Brainstem explicitly refuses delegation
            # (e.g. active handstand policy), keeping GET polling alive for state.
            need_heartbeat = (now - self._last_heartbeat_mono) >= self._refused_retry_s
        else:
            need_heartbeat = True
        if need_heartbeat:
            state = self._client.set_delegation(True, ttl_ms=self._delegation_ttl_ms)
            if state is None:
                self._delegated = False
                self._delegation_refused = False
                self._active_profile = ""
                self._delegation_failures += 1
                if was_delegated or self._delegation_failures >= _DELEGATION_DEGRADE_FAILURES:
                    self._delegation_reason = "brainstem_unreachable"
                    self._set_delegation_degraded(True)
                if self._claimed:
                    self._release_navd("brainstem_unreachable")
                self._record_snapshot(now=now, state=None, delegated=False)
                return
            self._delegated = bool(state.get("delegated", True))
            self._last_heartbeat_mono = now
            if self._delegated:
                if was_refused:
                    logger.info("YunzhuoAvoidBridge Brainstem RC delegation recovered")
                self._delegation_refused = False
                self._delegation_reason = ""
                self._active_profile = ""
                self._delegation_failures = 0
                self._set_delegation_degraded(False)
            else:
                self._delegation_refused = True
                self._delegation_failures += 1
                if not was_refused:
                    reason, profile = self._inspect_refusal(state)
                    self._delegation_reason = reason
                    self._active_profile = profile
                    logger.warning(
                        "YunzhuoAvoidBridge Brainstem refused RC delegation "
                        "(reason=%s, profile=%s, handstand_cmd=%s); physical RC bypasses avoidance",
                        reason,
                        profile or "unknown",
                        bool(state.get("handstand_cmd")),
                    )
                self._set_delegation_degraded(True)
        else:
            state = self._client.get_state()
            if state is None:
                self._delegation_refused = False
                self._active_profile = ""
                self._delegation_failures += 1
                if self._delegation_failures >= _DELEGATION_DEGRADE_FAILURES:
                    self._delegation_reason = "brainstem_unreachable"
                    self._set_delegation_degraded(True)
                if self._claimed:
                    self._release_navd("brainstem_unreachable")
                self._record_snapshot(now=now, state=None, delegated=self._delegated)
                return
            if state.get("delegated") is False:
                if self._delegation_refused:
                    if self._claimed:
                        self._release_navd("delegation_inactive")
                    self._record_snapshot(now=now, state=state, delegated=False)
                    return
                self._delegated = False
                self._await_center_unlock = False
                self._last_heartbeat_mono = 0.0
                self._delegation_failures += 1
                self._delegation_reason = "delegation_lost"
                self._set_delegation_degraded(True)
                if self._claimed:
                    self._release_navd("delegation_lost")
                self._record_snapshot(now=now, state=state, delegated=False)
                return
            if state.get("delegated") is True:
                self._delegated = True
            self._delegation_refused = False
            self._delegation_reason = ""
            self._active_profile = ""
            self._delegation_failures = 0
            self._set_delegation_degraded(False)

        if switching:
            if self._claimed:
                self._release_navd("mode_switching")
            self._record_snapshot(now=now, state=state, delegated=self._delegated)
            return

        if not bool(state.get("delegated", True)):
            if self._claimed:
                self._release_navd("delegation_inactive")
            self._record_snapshot(now=now, state=state, delegated=False)
            return

        remote = state.get("remote") if isinstance(state.get("remote"), Mapping) else {}
        active = bool(remote.get("active"))
        stick_active = bool(remote.get("stick_active"))

        motor_enabled = state.get("motor_output_enabled")
        cms_state = str(state.get("cms_state") or "").strip().lower()
        motion_allowed = (motor_enabled is not False) and (
            not cms_state or cms_state in {"standing", "walking"}
        )
        if not motion_allowed:
            self._last_motion_allowed = False
            if self._claimed:
                self._release_navd("robot_not_ready")
            self._record_snapshot(now=now, state=state, delegated=self._delegated)
            return

        # Require one centered-stick observation before forwarding velocity when
        # entering delegation or transitioning from grounded/disabled to standing.
        was_center_locked = self._await_center_unlock
        if (not was_delegated or not self._last_motion_allowed) and active and stick_active:
            self._await_center_unlock = True
        self._last_motion_allowed = True

        if self._await_center_unlock:
            if not active or not stick_active:
                self._await_center_unlock = False
                if was_center_locked:
                    self._notify_voice_center_unlock(False)
            else:
                if not was_center_locked:
                    self._notify_voice_center_unlock(True)
                if self._claimed:
                    self._release_navd("await_center_unlock")
                self._record_snapshot(now=now, state=state, delegated=self._delegated)
                return

        if active and stick_active:
            self._centered_since_mono = None
            publisher = getattr(self._gw, "_teleop_native_publisher", None)
            if publisher is None:
                return
            if not self._claimed or (now - self._last_claim_mono) >= self._claim_renew_s:
                try:
                    receipt = publisher.claim(
                        source_id=SOURCE_ID,
                        source_epoch=self._epoch,
                        sequence=self._next_seq(),
                        lease_ttl_ms=self._delegation_ttl_ms,
                    )
                except Exception:
                    logger.debug("YunzhuoAvoidBridge claim failed", exc_info=True)
                    return
                if not getattr(receipt, "source_accepted", False):
                    if getattr(receipt, "reason", "") in {"stale_epoch", "authority_lease_expired"}:
                        self._epoch = max(self._epoch + 1, time.monotonic_ns())
                    return
                resume = getattr(publisher, "resume", None)
                if callable(resume):
                    resume()
                self._claimed = True
                self._last_claim_mono = now
            vx = _clamp_finite(remote.get("vx_mps"), self._max_linear_mps)
            vy = _clamp_finite(remote.get("vy_mps"), self._max_linear_mps)
            wz = _clamp_finite(remote.get("yaw_rps"), self._max_angular_rps)
            try:
                accepted = publisher.submit(
                    vx,
                    vy,
                    wz,
                    source_id=SOURCE_ID,
                    source_epoch=self._epoch,
                    sequence=self._next_seq(),
                    manual_mode=False,
                    freshness_budget_ms=350,
                )
                if accepted is False:
                    self._last_claim_mono = 0.0
            except Exception:
                logger.debug("YunzhuoAvoidBridge sample submit failed", exc_info=True)
        elif self._claimed:
            if not active:
                self._release_navd("yunzhuo_inactive")
                return
            if self._centered_since_mono is None:
                self._centered_since_mono = now
                publisher = getattr(self._gw, "_teleop_native_publisher", None)
                if publisher is not None:
                    try:
                        publisher.submit(
                            0.0,
                            0.0,
                            0.0,
                            source_id=SOURCE_ID,
                            source_epoch=self._epoch,
                            sequence=self._next_seq(),
                            manual_mode=False,
                            freshness_budget_ms=350,
                        )
                    except Exception:
                        pass
            if (now - self._centered_since_mono) >= self._center_release_s:
                self._release_navd("yunzhuo_centered")
        self._record_snapshot(now=now, state=state, delegated=self._delegated)

    def _set_delegation_degraded(self, degraded: bool) -> None:
        if degraded == self._delegation_degraded:
            return
        self._delegation_degraded = degraded
        voice_bridge = getattr(self._gw, "_voice_cue_bridge", None)
        notify = getattr(voice_bridge, "notify_avoid_degraded", None)
        if callable(notify):
            try:
                notify(degraded)
            except Exception:
                logger.debug("YunzhuoAvoidBridge voice cue notify failed", exc_info=True)

    def _notify_voice_center_unlock(self, locked: bool) -> None:
        voice_bridge = getattr(self._gw, "_voice_cue_bridge", None)
        notify = getattr(voice_bridge, "notify_center_unlock", None)
        if callable(notify):
            try:
                notify(locked)
            except Exception:
                logger.debug("YunzhuoAvoidBridge voice cue notify failed", exc_info=True)

    def _loop(self) -> None:
        while not self._stop.is_set():
            started = time.monotonic()
            try:
                self.step_once(started)
            except Exception:
                logger.debug("YunzhuoAvoidBridge tick error", exc_info=True)
            remaining = self._poll_period_s - (time.monotonic() - started)
            if remaining > 0.0:
                self._stop.wait(remaining)


def _attach_and_start_bridge(gw: Any, url: str) -> YunzhuoAvoidBridge:
    existing = getattr(gw, "_yunzhuo_avoid_bridge", None)
    if existing is not None:
        return existing
    if getattr(gw, "_mode_controller", None) is None:
        try:
            from gateway.routes.mode import ensure_mode_controller

            ensure_mode_controller(gw)
        except Exception:
            logger.debug("YunzhuoAvoidBridge: ensure_mode_controller skipped", exc_info=True)
    max_lin = _clamp_finite(
        os.environ.get("LINGTU_YUNZHUO_MAX_LINEAR", DEFAULT_MAX_LINEAR_MPS), 2.5
    ) or DEFAULT_MAX_LINEAR_MPS
    max_ang = _clamp_finite(
        os.environ.get("LINGTU_YUNZHUO_MAX_ANGULAR", DEFAULT_MAX_ANGULAR_RPS), 2.5
    ) or DEFAULT_MAX_ANGULAR_RPS
    bridge = YunzhuoAvoidBridge(
        gw,
        BrainstemRemoteClient(url),
        max_linear_mps=max_lin,
        max_angular_rps=max_ang,
    )
    gw._yunzhuo_avoid_bridge = bridge
    bridge.start()
    return bridge


def _probe_brainstem_remote_ready(url: str) -> bool:
    client = BrainstemRemoteClient(url, timeout_s=0.2, quiet=True)
    try:
        return client.get_state() is not None
    finally:
        client.close()


def _cold_boot_probe_loop(
    gw: Any,
    stop_event: threading.Event,
    *,
    interval_s: float = _COLD_BOOT_PROBE_INTERVAL_S,
    max_attempts: int = _COLD_BOOT_PROBE_MAX_ATTEMPTS,
) -> None:
    for _ in range(max(1, int(max_attempts))):
        if stop_event.wait(interval_s):
            return
        if getattr(gw, "_yunzhuo_avoid_bridge", None) is not None:
            return
        if not _can_cold_boot_probe(gw):
            return
        url = _resolve_admin_url(gw)
        if url is None and _probe_brainstem_remote_ready(DEFAULT_ADMIN_URL):
            url = DEFAULT_ADMIN_URL
        if url:
            logger.info("YunzhuoAvoidBridge detected Brainstem after cold boot (%s)", url)
            _attach_and_start_bridge(gw, url)
            return


def start_yunzhuo_avoid_bridge(
    gw: Any,
    *,
    allow_cold_boot_probe: bool = True,
) -> YunzhuoAvoidBridge | None:
    """Start the Yunzhuo RC -> navd avoidance bridge when running on DOSO real robot."""
    existing = getattr(gw, "_yunzhuo_avoid_bridge", None)
    if existing is not None:
        return existing
    url = _resolve_admin_url(gw)
    if url:
        return _attach_and_start_bridge(gw, url)
    if not allow_cold_boot_probe or not _can_cold_boot_probe(gw):
        return None
    existing_probe = getattr(gw, "_yunzhuo_probe_thread", None)
    if existing_probe is not None and existing_probe.is_alive():
        return None
    probe_stop = threading.Event()
    gw._yunzhuo_probe_stop = probe_stop
    probe = threading.Thread(
        target=_cold_boot_probe_loop,
        args=(gw, probe_stop),
        name="yunzhuo-cold-boot-probe",
        daemon=True,
    )
    gw._yunzhuo_probe_thread = probe
    probe.start()
    return None


def stop_yunzhuo_avoid_bridge(gw: Any) -> None:
    probe_stop = getattr(gw, "_yunzhuo_probe_stop", None)
    if probe_stop is not None:
        probe_stop.set()
    probe = getattr(gw, "_yunzhuo_probe_thread", None)
    if probe is not None and probe.is_alive() and probe is not threading.current_thread():
        probe.join(timeout=1.5)
    gw._yunzhuo_probe_thread = None
    gw._yunzhuo_probe_stop = None
    bridge = getattr(gw, "_yunzhuo_avoid_bridge", None)
    if bridge is not None:
        bridge.stop()
        gw._yunzhuo_avoid_bridge = None
