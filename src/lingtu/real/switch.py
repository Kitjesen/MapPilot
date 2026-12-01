"""Persistent-stack startup and safe shutdown for the real/systemd runtime."""

from __future__ import annotations

import json
import os
import re
import subprocess
import tempfile
import time
from collections.abc import Mapping
from pathlib import Path
from typing import Any, Protocol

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
    environment.setdefault("OMP_NUM_THREADS", "1")
    environment.setdefault("OPENBLAS_NUM_THREADS", "1")
    environment.setdefault("MKL_NUM_THREADS", "1")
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


def stop_native_motion(
    environment: Mapping[str, str],
    *,
    reason: str = "persistent_stack_down",
    runner: Any = subprocess.run,
) -> None:
    """Best-effort zero-speed stop confirmation before halting systemd units."""

    nav_unit = str(environment.get("LINGTU_NAV_SERVICE") or "lt-nav.service")
    active = runner(["systemctl", "is-active", "--quiet", nav_unit], check=False)
    if getattr(active, "returncode", 1) != 0:
        return
    nav_control = str(
        environment.get("LINGTU_NAV_CONTROL_BIN") or "/opt/lingtu/current/bin/lingtu_nav_control"
    )
    cmd = [nav_control, "stop", reason, "--timeout-ms", "5000"]
    domain_id = str(environment.get("LINGTU_DDS_DOMAIN_ID") or "").strip()
    if domain_id:
        cmd.extend(("--domain-id", domain_id))
    result = runner(cmd, check=False, capture_output=True, text=True, timeout=10.0)
    if getattr(result, "returncode", 0) != 0:
        detail = str(getattr(result, "stderr", "") or getattr(result, "stdout", "")).strip()
        raise RuntimeError(f"native navigation stop failed before shutdown: {detail or result.returncode}")


def start_real_stack(
    control: SwitchControl,
    request: SwitchRequest,
    *,
    environment: Mapping[str, str] | None = None,
    state_dir: str | Path | None = None,
    dry_run: bool = False,
    resolved_plan: RunPlan,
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
    session_values = build_session_environment(
        run_plan_path=plan_path,
        plan=resolved_plan,
        product_session_id=session_id,
        profile=request.product_variant,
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
        stop_native_motion(env)
    systemd_runner = control._systemd_runner()
    report = systemd_runner.stop(plan, dry_run=dry_run)
    if report.ok and not dry_run:
        sync_target = getattr(systemd_runner, "sync_target", None)
        if callable(sync_target):
            sync_target(_STACK_TARGET, active=False)
        session_env_path(env).unlink(missing_ok=True)
        root = resolve_product_state_dir(state_dir, environment=env)
        resolve_current_run_path(root, environment=env).unlink(missing_ok=True)
    return report


# Legacy alias retained only for internal callers during transition.
execute_switch = start_real_stack
