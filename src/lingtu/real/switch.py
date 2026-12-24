"""Persistent-stack startup and safe shutdown for the real/systemd runtime."""

from __future__ import annotations

import json
import os
import re
import subprocess
import tempfile
import time
import uuid
from collections.abc import Mapping
from pathlib import Path
from typing import Any, Protocol

from lingtu.mode_controller import resolve_nav_status_path
from lingtu.product_lock import resolve_current_run_path, resolve_product_state_dir
from lingtu.products import product_name
from lingtu.real.systemd import SystemdRunner
from lingtu.run_plan import CURRENT_RUN_SCHEMA, RUN_PLAN_SCHEMA, RunPlan
from lingtu.switch_contracts import (
    ProcessFailed,
    ProcessReport,
    SwitchFailed,
    SwitchReport,
    SwitchRequest,
    new_product_session_id,
)

_DEFAULT_SESSION_ROOT = Path("/run/lingtu")
_STACK_TARGET = "lt-stack.target"
_AGENT_SIDECAR_UNIT = "lt-agent.service"
_GATEWAY_IMPLS = frozenset({"python", "rust"})


class SwitchControl(Protocol):
    """Minimal control-plane surface used by real-stack start/stop."""

    env: str

    def _systemd_runner(self) -> SystemdRunner: ...


def session_env_path(environment: Mapping[str, str] | None = None) -> Path:
    env = environment if environment is not None else os.environ
    raw = str(env.get("LINGTU_SESSION_ROOT") or "").strip()
    root = Path(raw).expanduser() if raw else _DEFAULT_SESSION_ROOT
    return root / "session.env"


def build_session_environment(
    *,
    run_plan_path: Path,
    plan: RunPlan,
    product_session_id: str,
    profile: str | None = None,
    gateway_impl: str | None = None,
) -> dict[str, str]:
    """Build the hardware and native-process environment written to session.env."""

    if plan.schema_version != RUN_PLAN_SCHEMA:
        raise RuntimeError(f"unsupported RunPlan schema: {plan.schema_version!r}")
    host_config = plan.host_config
    command_output_mode = str(host_config.get("command_output_mode") or "").strip()
    hardware_control_boundary = str(host_config.get("hardware_control_boundary") or "").strip()
    if not command_output_mode or not hardware_control_boundary:
        raise RuntimeError("RunPlan host_config requires command_output_mode and hardware_control_boundary")

    resolved_profile = (
        str(profile or plan.product_variant or "standard").strip().lower() or "standard"
    )
    environment: dict[str, str] = {
        **{str(k): str(v) for k, v in plan.native_process_environment.items()},
        "LINGTU_ENV": plan.env,
        "LINGTU_ROBOT": plan.robot,
        "LINGTU_PROFILE": resolved_profile,
        "LINGTU_PRODUCT": plan.product,
        "LINGTU_MODE": "teleop_avoid",
        "LINGTU_RUN_PLAN": str(run_plan_path),
        "LINGTU_SESSION_ROOT": str(run_plan_path.parent),
        "LINGTU_PRODUCT_SESSION_ID": product_session_id,
        "LINGTU_ENDPOINT_TRANSPORT": str(host_config.get("_endpoint_transport") or "dds").strip(),
        "LINGTU_ENDPOINT_CONTRACT": str(host_config.get("_endpoint_contract") or "").strip(),
        "LINGTU_COMMAND_OUTPUT_MODE": command_output_mode,
        "LINGTU_HARDWARE_CONTROL_BOUNDARY": hardware_control_boundary,
        "LINGTU_SLAM_MODE": "odometry",
        "LINGTU_SLAM_MAP": "",
        "OCTOPLANNER_MAP_PATH": "",
        "EXPLORE_OCCUPANCY_PATH": "",
    }
    if gateway_impl is not None:
        clean_impl = str(gateway_impl).strip().lower()
        if clean_impl not in _GATEWAY_IMPLS:
            raise ValueError(f"gateway_impl must be 'python' or 'rust', got {gateway_impl!r}")
        environment["LINGTU_GATEWAY_IMPL"] = clean_impl
        if clean_impl == "rust":
            if resolved_profile == "semantic":
                environment["LINGTU_ENABLE_AGENT_SIDECAR"] = "1"
                environment["LINGTU_AGENT_UPSTREAM_URL"] = "http://127.0.0.1:5051"
            else:
                environment["LINGTU_ENABLE_AGENT_SIDECAR"] = "0"
    environment.setdefault("OMP_NUM_THREADS", "1")
    environment.setdefault("OPENBLAS_NUM_THREADS", "1")
    environment.setdefault("MKL_NUM_THREADS", "1")
    environment.setdefault("LINGTU_SLAM_THREADS", "3")
    environment.setdefault("LINGTU_NAV_THREADS", "3")
    environment.setdefault("LINGTU_MLS_THREADS", "2")
    environment.setdefault("LINGTU_MAP_THREADS", "2")
    environment.setdefault("LINGTU_GATEWAY_THREADS", "1")
    environment.setdefault("LINGTU_GATEWAY_WORKER_THREADS", "2")
    return dict(sorted(environment.items()))


def _format_env_file(values: Mapping[str, str]) -> str:
    lines: list[str] = []
    for key, value in values.items():
        if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", key) is None:
            raise ValueError(f"invalid environment variable name: {key!r}")
        if "\n" in value or "\r" in value or "\x00" in value:
            raise ValueError(f"environment variable {key} cannot contain newlines or NUL")
        escaped = value.replace("\\", "\\\\").replace('"', '\\"').replace("$", "\\$")
        lines.append(f'{key}="{escaped}"')
    return "\n".join(lines) + "\n"


def _write_atomic_text(path: Path, content: str, *, mode: int = 0o640) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=path.parent)
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(content)
            fh.flush()
            os.fsync(fh.fileno())
        try:
            os.chmod(tmp_path, mode)
        except OSError:
            pass
        os.replace(tmp_path, path)
    finally:
        tmp_path.unlink(missing_ok=True)


def _decode_env_value(raw: str) -> str:
    value = raw.strip()
    if len(value) >= 2 and value[0] == '"' and value[-1] == '"':
        inner = value[1:-1]
        out: list[str] = []
        idx = 0
        while idx < len(inner):
            ch = inner[idx]
            if ch == "\\" and idx + 1 < len(inner):
                out.append(inner[idx + 1])
                idx += 2
            else:
                out.append(ch)
                idx += 1
        return "".join(out)
    if len(value) >= 2 and value[0] == "'" and value[-1] == "'":
        return value[1:-1]
    return value


def _read_session_env_file(path: Path) -> dict[str, str]:
    loaded: dict[str, str] = {}
    try:
        raw = path.read_text(encoding="utf-8")
    except OSError:
        return loaded
    for line in raw.splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith("#") or "=" not in stripped:
            continue
        key, value = stripped.split("=", 1)
        key = key.strip()
        if key:
            loaded[key] = _decode_env_value(value)
    return loaded


def _status_snapshot_fresh(snapshot: Mapping[str, Any]) -> bool:
    boot_ns = snapshot.get("boottime_ns")
    clock_boottime = getattr(time, "CLOCK_BOOTTIME", None)
    if (
        clock_boottime is not None
        and isinstance(boot_ns, (int, float))
        and not isinstance(boot_ns, bool)
        and boot_ns > 0
    ):
        try:
            now_boot_ns = time.clock_gettime_ns(clock_boottime)
            age_s = (now_boot_ns - int(boot_ns)) / 1e9
            return -0.5 <= age_s <= 1.0
        except OSError:
            pass
    stamp_s = snapshot.get("stamp_s")
    now = time.time()
    return (
        isinstance(stamp_s, (int, float))
        and not isinstance(stamp_s, bool)
        and -0.5 <= (now - float(stamp_s)) <= 1.0
    )


def stop_native_motion(
    environment: Mapping[str, str],
    *,
    reason: str = "persistent_stack_down",
    runner: Any = subprocess.run,
) -> None:
    """Confirm zero-speed stop with driver evidence before halting systemd units."""

    nav_unit = str(environment.get("LINGTU_NAV_SERVICE") or "lt-nav.service")
    active = runner(["systemctl", "is-active", "--quiet", nav_unit], check=False)
    if getattr(active, "returncode", 1) != 0:
        return
    nav_control = str(
        environment.get("LINGTU_NAV_CONTROL_BIN") or "/opt/lingtu/current/bin/lingtu_nav_control"
    )
    request_id = f"stack-down-{uuid.uuid4().hex[:12]}"
    cmd = [nav_control, "stop", reason, "--timeout-ms", "5000", "--request-id", request_id]
    domain_id = str(environment.get("LINGTU_DDS_DOMAIN_ID") or "").strip()
    if domain_id:
        cmd.extend(("--domain-id", domain_id))
    result = runner(cmd, check=False, capture_output=True, text=True, timeout=10.0)
    if getattr(result, "returncode", 0) != 0:
        detail = str(getattr(result, "stderr", "") or getattr(result, "stdout", "")).strip()
        raise RuntimeError(f"native navigation stop failed before shutdown: {detail or result.returncode}")

    status_path = resolve_nav_status_path(env="real", environment=environment)
    timeout_s = max(0.05, float(environment.get("LINGTU_STOP_CONFIRM_TIMEOUT_S") or 3.0))
    deadline = time.monotonic() + timeout_s
    detail = f"nav status missing at {status_path}"
    while True:
        try:
            snapshot = json.loads(status_path.read_text(encoding="utf-8"))
        except (OSError, ValueError, json.JSONDecodeError) as exc:
            detail = f"nav status unreadable ({exc})"
        else:
            if isinstance(snapshot, Mapping):
                fresh = _status_snapshot_fresh(snapshot)
                ev = snapshot.get("motion_stop_evidence")
                if not fresh:
                    detail = "nav status stale while waiting for stop confirmation"
                elif not isinstance(ev, Mapping) or str(ev.get("request_id") or "") != request_id:
                    detail = f"motion_stop_evidence missing request_id {request_id}"
                elif str(ev.get("state") or "").upper() == "CONFIRMED":
                    return
                else:
                    detail = str(ev.get("reason") or ev.get("state") or "stop unconfirmed")
            else:
                detail = "nav status is not a JSON object"
        if time.monotonic() >= deadline:
            raise RuntimeError(f"native navigation zero-speed stop not confirmed before shutdown: {detail}")
        time.sleep(0.05)


def start_real_stack(
    control: SwitchControl,
    request: SwitchRequest,
    *,
    environment: Mapping[str, str] | None = None,
    state_dir: str | Path | None = None,
    dry_run: bool = False,
    resolved_plan: RunPlan,
    gateway_impl: str | None = None,
) -> SwitchReport:
    """Launch the persistent real systemd stack once in default teleop_avoid mode."""

    env = environment if environment is not None else os.environ
    target_product = product_name(str(request.target_product or resolved_plan.product).strip())
    if resolved_plan.env != "real" or resolved_plan.process_control != "systemd":
        raise RuntimeError("real stack launch requires env=real and process_control=systemd")

    report = SwitchReport(
        current_product=None,
        target_product=target_product,
        env=resolved_plan.env,
        product_variant=resolved_plan.product_variant,
        local_planner=resolved_plan.native_nav.get("local_planner"),
        dry_run=dry_run,
    )
    if dry_run:
        report.ok = True
        report.status = "planned"
        report.phases = ["preflight", "plan_ready"]
        return report

    root = resolve_product_state_dir(state_dir, environment=env)
    root.mkdir(parents=True, exist_ok=True)
    session_id = new_product_session_id()
    plan_path = resolved_plan.write(root / f"plan-{session_id}.json")
    env_path = session_env_path(env)
    raw_gateway_impl = (
        gateway_impl
        if gateway_impl is not None
        else str(env.get("LINGTU_GATEWAY_IMPL") or "").strip() or None
    )
    if raw_gateway_impl is None:
        stack_env = Path(str(env.get("LINGTU_STACK_ENV") or "/etc/lingtu/stack.env"))
        if stack_env.is_file():
            try:
                for line in stack_env.read_text(encoding="utf-8", errors="ignore").splitlines():
                    stripped = line.strip()
                    if stripped.startswith("LINGTU_GATEWAY_IMPL="):
                        val = stripped.split("=", 1)[1].strip().strip('"').strip("'")
                        if val:
                            raw_gateway_impl = val
                            break
            except OSError:
                pass
    effective_gateway_impl = (
        str(raw_gateway_impl).strip().lower() if raw_gateway_impl is not None else "rust"
    )
    if effective_gateway_impl not in _GATEWAY_IMPLS:
        raise ValueError(f"gateway_impl must be 'python' or 'rust', got {raw_gateway_impl!r}")
    session_values = build_session_environment(
        run_plan_path=plan_path,
        plan=resolved_plan,
        product_session_id=session_id,
        profile=request.product_variant,
        gateway_impl=effective_gateway_impl,
    )
    if (
        resolved_plan.has_process("video")
        and not resolved_plan.process("video").required
        and session_values.get("LINGTU_WEBRTC_URL")
    ):
        video_bin = Path(str(env.get("LINGTU_VIDEO_BIN") or "/opt/lingtu/current/bin/lingtu_camera_webrtc"))
        video_available = video_bin.is_file() and (os.name == "nt" or os.access(video_bin, os.X_OK))
        if not video_available:
            session_values["LINGTU_WEBRTC_URL"] = ""
    systemd_runner = control._systemd_runner()
    try:
        _write_atomic_text(env_path, _format_env_file(session_values))
        report.phases.append("session_env_written")
        start_report = systemd_runner.apply(resolved_plan)
        if not start_report.ok:
            raise ProcessFailed(start_report)
        sync_target = getattr(systemd_runner, "sync_target", None)
        if callable(sync_target):
            sync_target(_STACK_TARGET, active=True)
            resolved_profile = session_values.get("LINGTU_PROFILE", "standard")
            sync_target(
                _AGENT_SIDECAR_UNIT,
                active=effective_gateway_impl == "rust" and resolved_profile == "semantic",
            )
        report.phases.append("services_started")
        report.degraded = dict(start_report.degraded)
        current_record = {
            "schema_version": CURRENT_RUN_SCHEMA,
            "product": resolved_plan.product,
            "product_variant": resolved_plan.product_variant,
            "env": resolved_plan.env,
            "run_plan_path": str(plan_path),
            "committed_at": time.time(),
            "product_session_id": session_id,
            "map_name": None,
        }
        _write_atomic_text(
            resolve_current_run_path(root, environment=env),
            json.dumps(current_record, ensure_ascii=False, indent=2) + "\n",
        )
        report.product_session_id = session_id
        report.ok = True
        report.status = "active"
        report.phases.append("committed")
        return report
    except Exception as exc:
        try:
            sync_target = getattr(systemd_runner, "sync_target", None)
            if callable(sync_target):
                sync_target(_AGENT_SIDECAR_UNIT, active=False)
            systemd_runner.stop(resolved_plan)
        except Exception as stop_exc:
            report.cleanup.append(f"stop_failed:{stop_exc}")
        env_path.unlink(missing_ok=True)
        plan_path.unlink(missing_ok=True)
        report.ok = False
        report.status = "failed"
        report.error = str(exc) or type(exc).__name__
        raise SwitchFailed(report) from exc


def stop_real_stack(
    control: SwitchControl,
    plan: RunPlan,
    *,
    environment: Mapping[str, str] | None = None,
    state_dir: str | Path | None = None,
    dry_run: bool = False,
) -> ProcessReport:
    """Confirm zero-speed stop, stop real systemd units, and remove session.env."""

    env = environment if environment is not None else os.environ
    if not dry_run:
        stop_env: dict[str, str] = {
            **{str(k): str(v) for k, v in plan.native_process_environment.items()},
            **_read_session_env_file(session_env_path(env)),
            **{str(k): str(v) for k, v in env.items()},
        }
        stop_native_motion(stop_env)
    systemd_runner = control._systemd_runner()
    report = systemd_runner.stop(plan, dry_run=dry_run)
    if report.ok and not dry_run:
        sync_target = getattr(systemd_runner, "sync_target", None)
        if callable(sync_target):
            sync_target(_AGENT_SIDECAR_UNIT, active=False)
            sync_target(_STACK_TARGET, active=False)
        session_env_path(env).unlink(missing_ok=True)
        root = resolve_product_state_dir(state_dir, environment=env)
        resolve_current_run_path(root, environment=env).unlink(missing_ok=True)
    return report
