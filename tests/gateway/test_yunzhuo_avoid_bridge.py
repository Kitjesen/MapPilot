"""Tests for the Yunzhuo RC -> navd obstacle-avoidance bridge."""

from __future__ import annotations

from types import SimpleNamespace

from gateway.services.control.yunzhuo_avoid_bridge import (
    DEFAULT_ADMIN_URL,
    SOURCE_ID,
    YunzhuoAvoidBridge,
    _resolve_admin_url,
    should_delegate_mode,
)


class _FakeRemoteClient:
    def __init__(self) -> None:
        self.delegation_calls: list[tuple[bool, int]] = []
        self.state_calls = 0
        self.cms_state = "standing"
        self.motor_output_enabled = True
        self.remote: dict = {
            "active": True,
            "stick_active": False,
            "vx_mps": 0.0,
            "vy_mps": 0.0,
            "yaw_rps": 0.0,
        }
        self.delegated = False
        self.closed = False

    def set_delegation(self, enabled: bool, *, ttl_ms: int = 1500) -> dict:
        self.delegation_calls.append((enabled, ttl_ms))
        self.delegated = enabled
        return {
            "ok": True,
            "delegated": enabled,
            "cms_state": self.cms_state,
            "motor_output_enabled": self.motor_output_enabled,
            "remote": dict(self.remote),
        }

    def get_state(self) -> dict:
        self.state_calls += 1
        return {
            "ok": True,
            "delegated": self.delegated,
            "cms_state": self.cms_state,
            "motor_output_enabled": self.motor_output_enabled,
            "remote": dict(self.remote),
        }

    def close(self) -> None:
        self.closed = True


class _FakeTeleopPublisher:
    def __init__(self) -> None:
        self.claims: list[dict] = []
        self.samples: list[dict] = []
        self.holds: list[dict] = []
        self.releases: list[dict] = []

    def claim(self, **kwargs):
        self.claims.append(kwargs)
        return SimpleNamespace(source_accepted=True, reason="claimed")

    def submit(self, vx: float, vy: float, wz: float, **kwargs) -> bool:
        self.samples.append({"vx": vx, "vy": vy, "wz": wz, **kwargs})
        return True

    def quiesce_and_send_zero(self, **kwargs):
        self.holds.append(kwargs)
        return SimpleNamespace(source_accepted=True, reason="holding")

    def release_source(self, **kwargs):
        self.releases.append(kwargs)
        return SimpleNamespace(source_accepted=True, reason="released")


def _make_gw(mode: str = "teleop_avoid", teleop_avoid: bool = True, switching: bool = False):
    pub = _FakeTeleopPublisher()
    state = SimpleNamespace(
        mode=mode,
        teleop_avoid=teleop_avoid,
        switching=switching,
        target_mode=None,
        env="real",
    )
    gw = SimpleNamespace(
        _mode_controller=SimpleNamespace(current_mode=lambda: state),
        _teleop_native_publisher=pub,
        _compiled_env="real",
        _observations=SimpleNamespace(capabilities=lambda: {"provider": "brainstem"}),
    )
    return gw, state, pub


def test_resolve_admin_url_detects_real_brainstem_and_skips_sim(monkeypatch):
    monkeypatch.delenv("LINGTU_YUNZHUO_AVOID_BRIDGE", raising=False)
    monkeypatch.delenv("LINGTU_BRAINSTEM_ADMIN_URL", raising=False)
    gw, _, _ = _make_gw()
    assert _resolve_admin_url(gw) == DEFAULT_ADMIN_URL

    sim_gw = SimpleNamespace(
        _mode_controller=SimpleNamespace(current_mode=lambda: SimpleNamespace(env="sim")),
        _compiled_env="sim",
        _observations=SimpleNamespace(capabilities=lambda: {"provider": "brainstem"}),
    )
    assert _resolve_admin_url(sim_gw) is None


def test_mode_policy_delegates_in_avoid_and_autonomy_modes():
    for mode, avoid, expected in [
        ("teleop", False, False),
        ("teleop_avoid", True, True),
        ("map", True, True),
        ("map", False, False),
        ("nav", True, True),
        ("explore", True, True),
    ]:
        gw, _, _ = _make_gw(mode=mode, teleop_avoid=avoid)
        want, switching = should_delegate_mode(gw)
        assert (want, switching) == (expected, False), (mode, avoid)


def test_sticks_forward_to_navd_and_release_on_center():
    gw, _, pub = _make_gw(mode="teleop_avoid", teleop_avoid=True)
    client = _FakeRemoteClient()
    bridge = YunzhuoAvoidBridge(
        gw,
        client,
        heartbeat_interval_s=0.4,
        claim_renew_s=0.5,
        center_release_s=0.15,
        max_linear_mps=1.0,
        max_angular_rps=1.0,
    )

    # First tick enables delegation while sticks are centered (no navd claim yet).
    bridge.step_once(now_mono=1.0)
    assert client.delegation_calls == [(True, 1500)]
    assert pub.claims == []

    # Deflect stick forward + yaw beyond limits -> claims navd and submits clamped sample with manual_mode=False.
    client.remote = {
        "active": True,
        "stick_active": True,
        "vx_mps": 1.6,
        "vy_mps": -0.2,
        "yaw_rps": 0.45,
    }
    bridge.step_once(now_mono=1.05)
    assert len(pub.claims) == 1
    assert pub.claims[0]["source_id"] == SOURCE_ID
    assert len(pub.samples) == 1
    assert pub.samples[0]["vx"] == 1.0
    assert pub.samples[0]["vy"] == -0.2
    assert pub.samples[0]["wz"] == 0.45
    assert pub.samples[0]["manual_mode"] is False

    # Stick returns to center -> immediate zero sample, then hold+release after center_release_s.
    client.remote = {"active": True, "stick_active": False, "vx_mps": 0.0, "vy_mps": 0.0, "yaw_rps": 0.0}
    bridge.step_once(now_mono=1.10)
    assert pub.samples[-1]["vx"] == 0.0
    assert pub.holds == []
    bridge.step_once(now_mono=1.26)
    assert len(pub.holds) == 1
    assert len(pub.releases) == 1


def test_switching_to_raw_teleop_disables_delegation_and_releases_navd():
    gw, state, pub = _make_gw(mode="nav", teleop_avoid=True)
    client = _FakeRemoteClient()
    bridge = YunzhuoAvoidBridge(gw, client)

    bridge.step_once(now_mono=9.9)
    client.remote = {"active": True, "stick_active": True, "vx_mps": 0.5, "vy_mps": 0.0, "yaw_rps": 0.0}
    bridge.step_once(now_mono=10.0)
    assert client.delegated is True
    assert len(pub.claims) == 1

    # Switch to raw teleop -> releases navd and turns off Brainstem stick delegation.
    state.mode = "teleop"
    state.teleop_avoid = False
    bridge.step_once(now_mono=10.05)
    assert len(pub.holds) == 1
    assert len(pub.releases) == 1
    assert client.delegation_calls[-1][0] is False
    assert client.delegated is False


def test_stop_disables_delegation_and_closes_client():
    gw, _, pub = _make_gw(mode="teleop_avoid", teleop_avoid=True)
    client = _FakeRemoteClient()
    bridge = YunzhuoAvoidBridge(gw, client)
    bridge.step_once(now_mono=4.9)
    client.remote = {"active": True, "stick_active": True, "vx_mps": 0.4, "vy_mps": 0.0, "yaw_rps": 0.0}
    bridge.step_once(now_mono=5.0)
    bridge.stop()
    assert len(pub.holds) == 1
    assert len(pub.releases) == 1
    assert client.delegated is False
    assert client.closed is True


def test_grounded_or_disabled_robot_blocks_sticks_and_releases_active_claim():
    gw, _, pub = _make_gw(mode="teleop_avoid", teleop_avoid=True)
    client = _FakeRemoteClient()
    client.cms_state = "grounded"
    client.motor_output_enabled = False
    client.remote = {"active": True, "stick_active": True, "vx_mps": 0.6, "vy_mps": 0.0, "yaw_rps": 0.0}
    bridge = YunzhuoAvoidBridge(gw, client)

    # While grounded/disabled, delegation still arms, but sticks never claim navd.
    bridge.step_once(now_mono=1.0)
    assert client.delegated is True
    assert pub.claims == []
    assert pub.samples == []

    # Stand up while stick is still held -> blocked by center-unlock until stick centers once.
    client.cms_state = "standing"
    client.motor_output_enabled = True
    bridge.step_once(now_mono=1.02)
    assert pub.claims == []
    assert bridge.snapshot()["await_center_unlock"] is True

    # Center once, then push -> claims and forwards through navd.
    client.remote = {"active": True, "stick_active": False, "vx_mps": 0.0, "vy_mps": 0.0, "yaw_rps": 0.0}
    bridge.step_once(now_mono=1.04)
    assert bridge.snapshot()["await_center_unlock"] is False
    client.remote = {"active": True, "stick_active": True, "vx_mps": 0.6, "vy_mps": 0.0, "yaw_rps": 0.0}
    bridge.step_once(now_mono=1.05)
    assert len(pub.claims) == 1
    assert len(pub.samples) == 1

    # Sit down (L2) or disable motors -> immediately releases navd claim.
    client.cms_state = "transitioning"
    bridge.step_once(now_mono=1.10)
    assert len(pub.holds) == 1
    assert len(pub.releases) == 1


def test_lost_brainstem_delegation_releases_navd_and_rearms():
    gw, _, pub = _make_gw(mode="teleop_avoid", teleop_avoid=True)
    client = _FakeRemoteClient()
    bridge = YunzhuoAvoidBridge(gw, client, heartbeat_interval_s=0.4)

    bridge.step_once(now_mono=0.95)
    client.remote = {"active": True, "stick_active": True, "vx_mps": 0.5, "vy_mps": 0.0, "yaw_rps": 0.0}
    bridge.step_once(now_mono=1.0)
    assert len(pub.claims) == 1
    assert len(client.delegation_calls) == 1

    # Simulate Brainstem restart resetting delegated=False before heartbeat fires.
    client.delegated = False
    bridge.step_once(now_mono=1.05)
    assert len(pub.holds) == 1
    assert len(pub.releases) == 1

    # Next tick re-arms delegation immediately instead of waiting for heartbeat_interval_s.
    bridge.step_once(now_mono=1.08)
    assert len(client.delegation_calls) == 2
    assert client.delegated is True


def test_delegation_transition_requires_center_unlock():
    gw, state, pub = _make_gw(mode="teleop", teleop_avoid=False)
    client = _FakeRemoteClient()
    bridge = YunzhuoAvoidBridge(gw, client)

    # Operator pushes stick while in raw teleop, then switches to teleop_avoid.
    client.remote = {"active": True, "stick_active": True, "vx_mps": 0.8, "vy_mps": 0.0, "yaw_rps": 0.0}
    bridge.step_once(now_mono=1.0)
    state.mode = "teleop_avoid"
    state.teleop_avoid = True
    bridge.step_once(now_mono=1.05)
    assert client.delegated is True
    assert bridge.snapshot()["await_center_unlock"] is True
    assert pub.claims == []
    assert pub.samples == []

    # Releasing to center unlocks forwarding on the next push.
    client.remote = {"active": True, "stick_active": False, "vx_mps": 0.0, "vy_mps": 0.0, "yaw_rps": 0.0}
    bridge.step_once(now_mono=1.10)
    assert bridge.snapshot()["await_center_unlock"] is False
    client.remote = {"active": True, "stick_active": True, "vx_mps": 0.4, "vy_mps": 0.0, "yaw_rps": 0.0}
    bridge.step_once(now_mono=1.15)
    assert len(pub.claims) == 1
    assert pub.samples[-1]["vx"] == 0.4


# Heartbeat failure (e.g. HTTP 404 or Brainstem down) clears delegated immediately.
def test_heartbeat_failure_clears_delegated():
    gw, _, pub = _make_gw(mode="teleop_avoid", teleop_avoid=True)
    client = _FakeRemoteClient()
    bridge = YunzhuoAvoidBridge(gw, client, heartbeat_interval_s=0.4)

    bridge.step_once(now_mono=1.0)
    assert bridge.snapshot()["delegated"] is True
    assert bridge.snapshot()["available"] is True

    client.set_delegation = lambda enabled, *, ttl_ms=1500: None
    bridge.step_once(now_mono=1.5)
    snap = bridge.snapshot()
    assert snap["available"] is False
    assert snap["delegated"] is False
    assert pub.holds == []


# Entering and clearing RC center-unlock notifies VoiceCueBridge once per transition.
def test_center_unlock_voice_cue():
    gw, state, _ = _make_gw(mode="teleop", teleop_avoid=False)
    cues: list[bool] = []
    gw._voice_cue_bridge = SimpleNamespace(notify_center_unlock=lambda locked: cues.append(locked))
    client = _FakeRemoteClient()
    bridge = YunzhuoAvoidBridge(gw, client)

    client.remote = {"active": True, "stick_active": True, "vx_mps": 0.6, "vy_mps": 0.0, "yaw_rps": 0.0}
    bridge.step_once(now_mono=1.0)
    state.mode = "teleop_avoid"
    state.teleop_avoid = True
    bridge.step_once(now_mono=1.05)
    bridge.step_once(now_mono=1.08)
    assert cues == [True]

    client.remote = {"active": True, "stick_active": False, "vx_mps": 0.0, "vy_mps": 0.0, "yaw_rps": 0.0}
    bridge.step_once(now_mono=1.10)
    bridge.step_once(now_mono=1.12)
    assert cues == [True, False]


# BrainstemRemoteClient attaches Bearer auth from env when configured and omits it otherwise.
def test_remote_client_bearer_auth(monkeypatch):
    from gateway.services.control.yunzhuo_avoid_bridge import BrainstemRemoteClient

    captured: list[dict[str, str]] = []

    class _FakeResp:
        status = 200

        def read(self) -> bytes:
            return b'{"ok":true,"delegated":true}'

    class _FakeConn:
        def __init__(self, _host: str, _port: int, timeout: float = 0.25) -> None:
            pass

        def request(self, _method: str, _path: str, body=None, headers=None) -> None:
            captured.append(dict(headers or {}))

        def getresponse(self) -> _FakeResp:
            return _FakeResp()

        def close(self) -> None:
            pass

    monkeypatch.setattr("http.client.HTTPConnection", _FakeConn)
    monkeypatch.delenv("LINGTU_BRAINSTEM_ADMIN_TOKEN", raising=False)
    monkeypatch.delenv("DOSO_POLICY_ADMIN_TOKEN", raising=False)

    cli_open = BrainstemRemoteClient("http://127.0.0.1:5054")
    assert cli_open.set_delegation(True) == {"ok": True, "delegated": True}
    assert "Authorization" not in captured[-1]

    monkeypatch.setenv("DOSO_POLICY_ADMIN_TOKEN", "policy-secret")
    cli_policy = BrainstemRemoteClient("http://127.0.0.1:5054")
    assert cli_policy.set_delegation(True) == {"ok": True, "delegated": True}
    assert captured[-1]["Authorization"] == "Bearer policy-secret"

    monkeypatch.setenv("LINGTU_BRAINSTEM_ADMIN_TOKEN", "bridge-secret")
    cli_bridge = BrainstemRemoteClient("http://127.0.0.1:5054")
    assert cli_bridge.get_state() == {"ok": True, "delegated": True}
    assert captured[-1]["Authorization"] == "Bearer bridge-secret"


# Delegation degrades after 3 consecutive failures or immediate delegated->false drop, and notifies voice once.
def test_delegation_degraded_alert():
    gw, state, _ = _make_gw(mode="teleop_avoid", teleop_avoid=True)
    alerts: list[bool] = []
    gw._voice_cue_bridge = SimpleNamespace(notify_avoid_degraded=alerts.append)
    client = _FakeRemoteClient()
    fail_mode = {"fail": True}
    orig_set = client.set_delegation

    def _flaky_set(enabled: bool, *, ttl_ms: int = 1500):
        if fail_mode["fail"]:
            return None
        return orig_set(enabled, ttl_ms=ttl_ms)

    client.set_delegation = _flaky_set
    bridge = YunzhuoAvoidBridge(gw, client, heartbeat_interval_s=0.4)

    # First two failures stay below threshold; 3rd enters delegation_degraded.
    bridge.step_once(now_mono=1.0)
    bridge.step_once(now_mono=1.1)
    assert bridge.snapshot()["delegation_degraded"] is False
    assert alerts == []

    bridge.step_once(now_mono=1.2)
    assert bridge.snapshot()["delegation_degraded"] is True
    assert alerts == [True]

    # Recovery clears delegation_degraded and notifies once.
    fail_mode["fail"] = False
    bridge.step_once(now_mono=1.3)
    assert bridge.snapshot()["delegation_degraded"] is False
    assert alerts == [True, False]

    # Drop from delegated -> not delegated degrades immediately.
    client.delegated = False
    bridge.step_once(now_mono=1.35)
    assert bridge.snapshot()["delegation_degraded"] is True
    assert alerts == [True, False, True]

    # Switching to raw teleop clears degraded even if Brainstem is unreachable.
    fail_mode["fail"] = True
    state.mode = "teleop"
    state.teleop_avoid = False
    bridge.step_once(now_mono=1.40)
    assert bridge.snapshot()["delegation_degraded"] is False
    assert alerts == [True, False, True, False]


# Cold-boot probe retries until Brainstem appears, while non-DOSO robots (Go2) skip probing entirely.
def test_cold_boot_probe_recovers_and_skips_non_brainstem_models(monkeypatch):
    import threading

    import gateway.services.control.yunzhuo_avoid_bridge as ymod

    monkeypatch.delenv("LINGTU_BRAINSTEM_ADMIN_URL", raising=False)
    monkeypatch.delenv("LINGTU_YUNZHUO_AVOID_BRIDGE", raising=False)

    # Go2 in env=real must never start a Brainstem probe thread.
    go2_gw = SimpleNamespace(_compiled_env="real", _robot_model="unitree/go2")
    monkeypatch.setattr(ymod, "gateway_robot_model", lambda g: getattr(g, "_robot_model", ""))
    assert ymod.start_yunzhuo_avoid_bridge(go2_gw) is None
    assert getattr(go2_gw, "_yunzhuo_probe_thread", None) is None

    # Unknown real board cold-boot race: Brainstem becomes ready on attempt 2.
    started_urls: list[str] = []
    probe_calls = {"n": 0}

    def _probe_ready(url: str) -> bool:
        probe_calls["n"] += 1
        return probe_calls["n"] >= 2

    def _fake_attach(gw, url: str):
        started_urls.append(url)
        gw._yunzhuo_avoid_bridge = SimpleNamespace(stop=lambda: None)
        return gw._yunzhuo_avoid_bridge

    monkeypatch.setattr(ymod, "_probe_brainstem_remote_ready", _probe_ready)
    monkeypatch.setattr(ymod, "_attach_and_start_bridge", _fake_attach)

    gw = SimpleNamespace(_compiled_env="real", _robot_model="")
    stop_evt = threading.Event()
    ymod._cold_boot_probe_loop(gw, stop_evt, interval_s=0.001, max_attempts=5)
    assert probe_calls["n"] == 2
    assert started_urls == [ymod.DEFAULT_ADMIN_URL]
    ymod.stop_yunzhuo_avoid_bridge(gw)


# Cold-boot probe failure stays quiet instead of spamming Brainstem warnings every second.
def test_cold_boot_probe_quiet_on_error(monkeypatch, caplog):
    import logging

    import gateway.services.control.yunzhuo_avoid_bridge as ymod

    class _RefusedConn:
        def __init__(self, _host: str, _port: int, timeout: float = 0.25) -> None:
            pass

        def request(self, *_args, **_kwargs) -> None:
            raise ConnectionRefusedError("refused")

        def close(self) -> None:
            pass

    monkeypatch.setattr("http.client.HTTPConnection", _RefusedConn)
    with caplog.at_level(logging.WARNING, logger=ymod.__name__):
        assert ymod._probe_brainstem_remote_ready("http://127.0.0.1:5054") is False
    assert caplog.records == []


# Handstand policy refusal backs off POST retries, logs once with profile, and recovers cleanly.
def test_policy_refusal_backoff(caplog):
    import logging

    import gateway.services.control.yunzhuo_avoid_bridge as ymod

    gw, _, pub = _make_gw(mode="teleop_avoid", teleop_avoid=True)
    client = _FakeRemoteClient()
    refuse = {"active": True}
    health_calls = {"n": 0}
    orig_set = client.set_delegation

    def _set_delegation(enabled: bool, *, ttl_ms: int = 1500) -> dict:
        if enabled and refuse["active"]:
            client.delegation_calls.append((enabled, ttl_ms))
            client.delegated = False
            return {
                "ok": True,
                "delegated": False,
                "cms_state": client.cms_state,
                "motor_output_enabled": client.motor_output_enabled,
                "handstand_cmd": False,
                "remote": dict(client.remote),
            }
        return orig_set(enabled, ttl_ms=ttl_ms)

    def _get_health() -> dict:
        health_calls["n"] += 1
        return {"ok": True, "active_profile": "thunder_handstand_v2_13_3501_wkd22_rl10"}

    client.set_delegation = _set_delegation
    client.get_health = _get_health

    bridge = YunzhuoAvoidBridge(gw, client, heartbeat_interval_s=0.4, refused_retry_s=1.0)
    with caplog.at_level(logging.WARNING, logger=ymod.__name__):
        bridge.step_once(now_mono=1.0)
        snap = bridge.snapshot()
        assert snap["delegated"] is False
        assert snap["delegation_degraded"] is True
        assert snap["delegation_reason"] == "policy_disables_delegation"
        assert snap["active_profile"] == "thunder_handstand_v2_13_3501_wkd22_rl10"
        assert len(client.delegation_calls) == 1
        assert health_calls["n"] == 1
        assert len(caplog.records) == 1
        assert "thunder_handstand_v2_13_3501_wkd22_rl10" in caplog.records[0].message

        # Intermediate ticks stay on GET state without spamming POST or warnings.
        client.remote["stick_active"] = True
        bridge.step_once(now_mono=1.2)
        bridge.step_once(now_mono=1.5)
        assert len(client.delegation_calls) == 1
        assert client.state_calls == 2
        assert bridge.snapshot()["stick_active"] is True
        assert pub.claims == []
        assert len(caplog.records) == 1

        # Next retry fires once refused_retry_s elapses; still refused -> no extra warning/health call.
        bridge.step_once(now_mono=2.05)
        assert len(client.delegation_calls) == 2
        assert health_calls["n"] == 1
        assert len(caplog.records) == 1

        # Switching Brainstem off handstand allows delegation on the next retry tick.
        refuse["active"] = False
        client.remote["stick_active"] = False
        bridge.step_once(now_mono=3.1)
        recovered = bridge.snapshot()
        assert len(client.delegation_calls) == 3
        assert recovered["delegated"] is True
        assert recovered["delegation_degraded"] is False
        assert recovered["delegation_reason"] == ""
        assert recovered["active_profile"] == ""


