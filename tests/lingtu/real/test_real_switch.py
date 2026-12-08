from __future__ import annotations

import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from lingtu.assembly.compile_plan import compile_run_plan
from lingtu.real.switch import (
    build_session_environment,
    session_env_path,
    start_real_stack,
    stop_native_motion,
    stop_real_stack,
)
from lingtu.switch_contracts import ProcessReport, SwitchFailed, SwitchRequest


class _FakeRunner:
    def __init__(self, *, start_ok: bool = True, stop_ok: bool = True) -> None:
        self.start_ok = start_ok
        self.stop_ok = stop_ok
        self.calls: list[tuple[str, str]] = []

    def apply(self, plan, *, dry_run: bool = False):
        self.calls.append(("apply", plan.product))
        return ProcessReport(
            product=plan.product,
            env=plan.env,
            action="apply",
            dry_run=dry_run,
            ok=self.start_ok,
            status="active" if self.start_ok else "failed",
            error=None if self.start_ok else "unit_failed",
        )

    def stop(self, plan, *, dry_run: bool = False):
        self.calls.append(("stop", plan.product))
        return ProcessReport(
            product=plan.product,
            env=plan.env,
            action="stop",
            dry_run=dry_run,
            ok=self.stop_ok,
            status="stopped" if self.stop_ok else "failed",
            stopped=[p.target for p in plan.processes],
        )


class _FakeControl:
    env = "real"

    def __init__(self, runner: _FakeRunner) -> None:
        self._runner = runner

    def _systemd_runner(self) -> _FakeRunner:
        return self._runner


def test_build_session_environment_defaults_to_persistent_teleop_avoid(tmp_path: Path) -> None:
    plan = compile_run_plan("teleop_avoid", "real", robot="unitree/go2")
    plan_path = plan.write(tmp_path / "plan.json")
    env = build_session_environment(
        run_plan_path=plan_path,
        plan=plan,
        product_session_id="ps-1234",
        profile="camera",
    )
    assert env["LINGTU_ENV"] == "real"
    assert env["LINGTU_PROFILE"] == "camera"
    assert env["LINGTU_MODE"] == "teleop_avoid"
    assert env["LINGTU_SLAM_MODE"] == "odometry"
    assert env["LINGTU_SLAM_MAP"] == ""
    assert env["OCTOPLANNER_MAP_PATH"] == ""
    assert env["LINGTU_NAV_SENSOR_OFFSET_Z_M"]


def test_start_real_stack_dry_run_writes_no_files(tmp_path: Path) -> None:
    plan = compile_run_plan("teleop_avoid", "real", robot="unitree/go2")
    runner = _FakeRunner()
    report = start_real_stack(
        _FakeControl(runner),
        SwitchRequest(target_product="teleop_avoid"),
        environment={"LINGTU_SESSION_ROOT": str(tmp_path)},
        state_dir=tmp_path,
        dry_run=True,
        resolved_plan=plan,
    )
    assert report.ok is True
    assert report.status == "planned"
    assert runner.calls == []
    assert not session_env_path({"LINGTU_SESSION_ROOT": str(tmp_path)}).exists()


def test_start_and_stop_real_stack_commits_and_cleans_session(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    plan = compile_run_plan("teleop_avoid", "real", robot="unitree/go2")
    runner = _FakeRunner()
    env = {"LINGTU_SESSION_ROOT": str(tmp_path)}
    report = start_real_stack(
        _FakeControl(runner),
        SwitchRequest(target_product="teleop_avoid"),
        environment=env,
        state_dir=tmp_path,
        resolved_plan=plan,
    )
    assert report.ok is True
    assert report.status == "active"
    assert runner.calls == [("apply", "teleop_avoid")]
    assert session_env_path(env).is_file()
    current = json.loads((tmp_path / "current.json").read_text(encoding="utf-8"))
    assert current["product"] == "teleop_avoid"
    assert current["product_session_id"] == report.product_session_id

    stopped_motion: list[str] = []
    monkeypatch.setattr("lingtu.real.switch.stop_native_motion", lambda _env: stopped_motion.append("called"))
    stop_report = stop_real_stack(
        _FakeControl(runner),
        plan,
        environment=env,
        state_dir=tmp_path,
    )
    assert stop_report.ok is True
    assert stopped_motion == ["called"]
    assert not session_env_path(env).exists()
    assert not (tmp_path / "current.json").exists()


def test_start_real_stack_cleans_up_on_unit_failure(tmp_path: Path) -> None:
    plan = compile_run_plan("teleop_avoid", "real", robot="unitree/go2")
    runner = _FakeRunner(start_ok=False)
    env = {"LINGTU_SESSION_ROOT": str(tmp_path)}
    with pytest.raises(SwitchFailed) as exc_info:
        start_real_stack(
            _FakeControl(runner),
            SwitchRequest(target_product="teleop_avoid"),
            environment=env,
            state_dir=tmp_path,
            resolved_plan=plan,
        )
    assert exc_info.value.report.status == "failed"
    assert runner.calls == [("apply", "teleop_avoid"), ("stop", "teleop_avoid")]
    assert not session_env_path(env).exists()
    assert not (tmp_path / "current.json").exists()


def test_stop_native_motion_invokes_nav_control_when_nav_unit_active(tmp_path: Path) -> None:
    import json
    import time

    commands: list[list[str]] = []
    nav_status = tmp_path / "nav_status.json"

    def fake_run(cmd, **_kwargs):
        cmd_list = list(cmd)
        commands.append(cmd_list)
        if len(cmd_list) >= 2 and cmd_list[1] == "stop":
            rid = cmd_list[cmd_list.index("--request-id") + 1]
            nav_status.write_text(
                json.dumps({
                    "stamp_s": time.time(),
                    "motion_stop_evidence": {"request_id": rid, "state": "CONFIRMED", "reason": "confirmed"},
                }),
                encoding="utf-8",
            )
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    stop_native_motion(
        {"LINGTU_DDS_DOMAIN_ID": "7", "LINGTU_NAV_STATUS_FILE": str(nav_status)},
        runner=fake_run,
    )
    assert commands[0][:3] == ["systemctl", "is-active", "--quiet"]
    assert "--domain-id" in commands[1] and "7" in commands[1]
    assert "--request-id" in commands[1]


# Zero exit without matching CONFIRMED motion_stop_evidence must raise before halting units.
def test_stop_native_motion_rejects_unconfirmed_stop(tmp_path: Path) -> None:
    import json
    import time

    nav_status = tmp_path / "nav_status.json"
    nav_status.write_text(
        json.dumps({
            "stamp_s": time.time(),
            "motion_stop_evidence": {"request_id": "stale-req", "state": "PENDING"},
        }),
        encoding="utf-8",
    )

    def fake_run(_cmd, **_kwargs):
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    with pytest.raises(RuntimeError, match="not confirmed"):
        stop_native_motion(
            {
                "LINGTU_NAV_STATUS_FILE": str(nav_status),
                "LINGTU_STOP_CONFIRM_TIMEOUT_S": "0.1",
            },
            runner=fake_run,
        )


def test_start_real_stack_clears_webrtc_url_when_optional_video_binary_is_missing(tmp_path: Path) -> None:
    from lingtu.assembly.compile_plan import compile_profile_run_plan

    plan = compile_profile_run_plan("semantic", "real", robot="doso/thunder_v4")
    runner = _FakeRunner()
    env = {
        "LINGTU_SESSION_ROOT": str(tmp_path),
        "LINGTU_VIDEO_BIN": str(tmp_path / "missing_lingtu_camera_webrtc"),
    }
    start_real_stack(
        _FakeControl(runner),
        SwitchRequest(target_product="teleop_avoid", variant="semantic"),
        environment=env,
        state_dir=tmp_path,
        resolved_plan=plan,
    )
    content = session_env_path(env).read_text(encoding="utf-8")
    assert 'LINGTU_WEBRTC_URL=""' in content

    present = tmp_path / "lingtu_camera_webrtc"
    present.write_bytes(b"bin")
    present.chmod(0o755)
    env_present = {
        "LINGTU_SESSION_ROOT": str(tmp_path / "with_bin"),
        "LINGTU_VIDEO_BIN": str(present),
    }
    start_real_stack(
        _FakeControl(runner),
        SwitchRequest(target_product="teleop_avoid", variant="semantic"),
        environment=env_present,
        state_dir=tmp_path / "with_bin_state",
        resolved_plan=plan,
    )
    content_present = session_env_path(env_present).read_text(encoding="utf-8")
    assert 'LINGTU_WEBRTC_URL="http://127.0.0.1:9090/whep/endpoint"' in content_present


# Verify gateway_impl session env wiring and lt-agent sidecar sync on rust+semantic.
def test_session_env_gateway_impl(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    from lingtu.assembly.compile_plan import compile_profile_run_plan

    plan_std = compile_profile_run_plan("standard", "real", robot="doso/thunder_v4")
    plan_std_path = plan_std.write(tmp_path / "plan-std.json")
    env_std = build_session_environment(
        run_plan_path=plan_std_path,
        plan=plan_std,
        product_session_id="ps-rust-std",
        profile="standard",
        gateway_impl="rust",
    )
    assert env_std["LINGTU_GATEWAY_IMPL"] == "rust"
    assert env_std["LINGTU_ENABLE_AGENT_SIDECAR"] == "0"
    assert "LINGTU_AGENT_UPSTREAM_URL" not in env_std

    plan_sem = compile_profile_run_plan("semantic", "real", robot="doso/thunder_v4")
    plan_sem_path = plan_sem.write(tmp_path / "plan-sem.json")
    env_sem = build_session_environment(
        run_plan_path=plan_sem_path,
        plan=plan_sem,
        product_session_id="ps-rust-sem",
        profile="semantic",
        gateway_impl="rust",
    )
    assert env_sem["LINGTU_GATEWAY_IMPL"] == "rust"
    assert env_sem["LINGTU_ENABLE_AGENT_SIDECAR"] == "1"
    assert env_sem["LINGTU_AGENT_UPSTREAM_URL"] == "http://127.0.0.1:5051"

    synced: list[tuple[str, bool]] = []

    class _SyncRunner(_FakeRunner):
        def sync_target(self, target: str, *, active: bool) -> bool:
            synced.append((target, active))
            return True

    runner = _SyncRunner()
    env = {"LINGTU_SESSION_ROOT": str(tmp_path / "sem")}
    start_real_stack(
        _FakeControl(runner),
        SwitchRequest(target_product="teleop_avoid", variant="semantic"),
        environment=env,
        state_dir=tmp_path / "sem",
        resolved_plan=plan_sem,
        gateway_impl="rust",
    )
    assert ("lt-agent.service", True) in synced

    monkeypatch.setattr("lingtu.real.switch.stop_native_motion", lambda _env: None)
    stop_real_stack(
        _FakeControl(runner),
        plan_sem,
        environment=env,
        state_dir=tmp_path / "sem",
    )
    assert ("lt-agent.service", False) in synced


# Verify GatewayModule sidecar mode enforces loopback host and agent port.
def test_gateway_stack_sidecar_loopback(monkeypatch: pytest.MonkeyPatch) -> None:
    from lingtu.assembly.host.stacks.gateway import gateway

    monkeypatch.setenv("LINGTU_AGENT_SIDECAR", "1")
    monkeypatch.setenv("LINGTU_AGENT_HOST", "127.0.0.1")
    monkeypatch.setenv("LINGTU_AGENT_PORT", "5051")
    bp = gateway(port=5050)
    gw_entry = next(entry for entry in bp._entries if entry.alias == "GatewayModule")
    assert gw_entry.config["host"] == "127.0.0.1"
    assert gw_entry.config["port"] == 5051

    monkeypatch.setenv("LINGTU_AGENT_HOST", "0.0.0.0")
    with pytest.raises(ValueError, match="loopback"):
        gateway(port=5050)


# Verify _format_env_file -> _read_session_env_file round-trips quoted values for shutdown stop.
def test_session_env_roundtrip_and_shutdown_stop(tmp_path: Path) -> None:
    import json
    import time
    from types import SimpleNamespace

    from lingtu.real.switch import _format_env_file, _read_session_env_file, stop_native_motion

    status_file = tmp_path / "nav_endpoint_status.json"
    env_file = tmp_path / "session.env"
    original = {
        "LINGTU_DDS_DOMAIN_ID": "17",
        "LINGTU_NAV_STATUS_FILE": str(status_file),
        "LINGTU_EXTRA": r'a\b"c$d',
    }
    env_file.write_text(_format_env_file(original), encoding="utf-8")
    decoded = _read_session_env_file(env_file)
    assert decoded == original

    captured_cmds: list[list[str]] = []

    def fake_runner(cmd, **_kwargs):
        captured_cmds.append(list(cmd))
        if cmd[:2] == ["systemctl", "is-active"]:
            return SimpleNamespace(returncode=0, stdout="", stderr="")
        req_id = cmd[cmd.index("--request-id") + 1]
        status_file.write_text(
            json.dumps({
                "stamp_s": time.time(),
                "motion_stop_evidence": {
                    "request_id": req_id,
                    "state": "CONFIRMED",
                    "reason": "zero_output_confirmed",
                },
            }),
            encoding="utf-8",
        )
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    stop_native_motion(decoded, runner=fake_runner)
    stop_cmd = captured_cmds[1]
    assert stop_cmd[stop_cmd.index("--domain-id") + 1] == "17"
