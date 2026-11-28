"""Lean simulation stack start/stop for the subprocess/MuJoCo runtime."""

from __future__ import annotations

import json
import os
import tempfile
import time
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol

from lingtu.product_lock import CURRENT_RUN_FILE_ENV, CURRENT_RUN_FILE_NAME
from lingtu.products import product_name
from lingtu.run_plan import CURRENT_RUN_SCHEMA, RunPlan
from lingtu.switch_contracts import (
    ProcessReport,
    SwitchFailed,
    SwitchReport,
    SwitchRequest,
    is_product_session_id,
    new_product_session_id,
)


class SimSwitchRunner(Protocol):
    """Path-only process runner used by the simulation supervisor seam."""

    def apply(
        self,
        run_plan_path: Path,
        *,
        product_session_id: str,
        timeout_s: float | None = None,
    ) -> ProcessReport: ...

    def quiesce(
        self,
        run_plan_path: Path,
        *,
        product_session_id: str,
        timeout_s: float | None = None,
    ) -> ProcessReport: ...

    def stop(
        self,
        run_plan_path: Path,
        *,
        product_session_id: str,
        timeout_s: float | None = None,
    ) -> ProcessReport: ...


@dataclass(frozen=True)
class _CommittedPlan:
    """Validated committed simulation RunPlan identity."""

    path: Path
    plan: RunPlan
    product_session_id: str


def _plan_switch(
    request: SwitchRequest,
    *,
    resolved_plan: RunPlan,
) -> SwitchReport:
    """Return a side-effect-free preview for one simulation stack plan."""

    _validate_target(resolved_plan, request)
    phases = ["preflight"]
    if request.map_name is not None:
        phases.append("saved_map_configured")
    return SwitchReport(
        current_product=None,
        target_product=product_name(resolved_plan.product),
        env=resolved_plan.env,
        product_variant=resolved_plan.product_variant,
        local_planner=resolved_plan.native_nav.get("local_planner"),
        dry_run=True,
        ok=True,
        status="planned",
        phases=phases,
    )


def _execute_locked_switch(
    request: SwitchRequest,
    *,
    runner: SimSwitchRunner,
    environment: Mapping[str, str],
    state_root: Path,
    resolved_plan: RunPlan,
) -> SwitchReport:
    """Stop any prior sim session, launch the target sim stack, and record current.json."""

    target_product = product_name(str(request.target_product or resolved_plan.product).strip())
    report = SwitchReport(
        current_product=None,
        target_product=target_product,
        env="sim",
        product_variant=resolved_plan.product_variant,
        local_planner=resolved_plan.native_nav.get("local_planner"),
        dry_run=False,
    )
    plan = resolved_plan
    plan_path: Path | None = None
    target_attempted = False
    product_session_id = new_product_session_id()
    try:
        _validate_target(plan, request)
        report.phases.append("preflight")
        root = state_root
        if not root.is_absolute() or root != root.resolve() or not root.is_dir():
            raise RuntimeError("locked simulation state root is invalid")

        previous = _load_committed_plan(root, environment)
        if previous is not None:
            report.current_product = product_name(previous.plan.product)
            stop_prev = runner.stop(previous.path, product_session_id=previous.product_session_id)
            if not stop_prev.ok:
                raise RuntimeError(f"stop previous sim session failed: {stop_prev.error or stop_prev.status}")
            (root / CURRENT_RUN_FILE_NAME).unlink(missing_ok=True)
            if previous.path != plan_path:
                previous.path.unlink(missing_ok=True)
            report.phases.append("previous_stopped")

        if request.map_name is not None:
            plan = _with_saved_map_env(plan, request, environment)
            report.phases.append("saved_map_configured")

        plan_path = plan.write(root / f"plan-{product_session_id}.json")
        target_attempted = True
        launch = runner.apply(plan_path, product_session_id=product_session_id)
        if not launch.ok:
            raise RuntimeError(f"apply sim stack failed: {launch.error or launch.status}")
        report.readiness = dict(launch.ready)
        report.phases.append("processes_active")

        _commit_current(
            plan_path,
            plan,
            root,
            product_session_id=product_session_id,
            map_name=request.map_name,
        )
        report.phases.append("committed")
        report.product_session_id = product_session_id
        report.ok = True
        report.status = "active"
        return report
    except Exception as exc:
        report.error = str(exc) or exc.__class__.__name__
        if target_attempted and plan_path is not None:
            try:
                cleanup = runner.stop(plan_path, product_session_id=product_session_id)
                report.cleanup.append("target:stopped" if cleanup.ok else f"target_stop_failed:{cleanup.error}")
            except Exception as cleanup_exc:
                report.cleanup.append(f"target_stop_failed:{cleanup_exc}")
            plan_path.unlink(missing_ok=True)
        report.ok = False
        report.status = "failed"
        raise SwitchFailed(report) from exc


def _validate_target(plan: RunPlan, request: SwitchRequest) -> None:
    if plan.env != "sim" or plan.process_control != "subprocess":
        raise RuntimeError("simulation launch requires env=sim and process_control=subprocess")
    if request.product_variant is not None and plan.product_variant != request.product_variant:
        raise RuntimeError("resolved RunPlan variant does not match request")


def _with_saved_map_env(
    plan: RunPlan,
    request: SwitchRequest,
    environment: Mapping[str, str],
) -> RunPlan:
    map_name = str(request.map_name or "").strip()
    if not map_name or "/" in map_name or "\\" in map_name or map_name in {".", ".."}:
        raise ValueError(f"invalid simulation map_name: {request.map_name!r}")
    maps_root = Path(
        str(plan.process_environment.get("NAV_MAP_DIR") or environment.get("NAV_MAP_DIR") or Path.home() / "data" / "lingtu" / "maps")
    ).expanduser()
    map_dir = maps_root / map_name
    pcd_path = (map_dir / "map.pcd").as_posix()
    updated = dict(plan.process_environment)
    updated["LINGTU_SLAM_MODE"] = "mapping" if plan.product == "map" else "localization"
    updated["LINGTU_SLAM_MAP"] = pcd_path
    updated["OCTOPLANNER_MAP_PATH"] = "" if plan.product == "map" else pcd_path
    if plan.product == "explore":
        updated["EXPLORE_OCCUPANCY_PATH"] = (map_dir / "occupancy.npz").as_posix()
        updated["LINGTU_EXPLORE_ROUTE"] = "map"
    if request.initial_pose is not None:
        pose = request.initial_pose
        x, y, z, yaw = (pose[0], pose[1], pose[2], pose[3]) if len(pose) == 4 else (pose[0], pose[1], 0.0, pose[2])
        updated.update(
            {
                "LINGTU_SLAM_TRACK_INITIAL_X": f"{x:.17g}",
                "LINGTU_SLAM_TRACK_INITIAL_Y": f"{y:.17g}",
                "LINGTU_SLAM_TRACK_INITIAL_Z": f"{z:.17g}",
                "LINGTU_SLAM_TRACK_INITIAL_YAW": f"{yaw:.17g}",
            }
        )
    return plan.with_process_environment(dict(sorted(updated.items())))


def _load_committed_plan(
    state_dir: Path,
    environment: Mapping[str, str],
) -> _CommittedPlan | None:
    if environment.get(CURRENT_RUN_FILE_ENV):
        raise RuntimeError(f"{CURRENT_RUN_FILE_ENV} is not supported for sim state")
    current_path = state_dir / CURRENT_RUN_FILE_NAME
    try:
        raw = current_path.read_text(encoding="utf-8")
    except FileNotFoundError:
        return None
    payload = json.loads(raw)
    if not isinstance(payload, Mapping) or payload.get("schema_version") != CURRENT_RUN_SCHEMA:
        raise RuntimeError(f"invalid simulation current record: {current_path}")
    plan_path = Path(str(payload.get("run_plan_path") or "")).expanduser()
    if not plan_path.is_absolute():
        raise RuntimeError("simulation current RunPlan path must be absolute")
    plan = RunPlan.load(plan_path.resolve())
    session_id = str(payload.get("product_session_id") or "").strip()
    if not is_product_session_id(session_id):
        raise RuntimeError("simulation current product_session_id is invalid")
    if plan.env != "sim" or str(payload.get("product") or "").strip() != plan.product:
        raise RuntimeError("simulation current record does not match RunPlan")
    return _CommittedPlan(path=plan_path.resolve(), plan=plan, product_session_id=session_id)


def _commit_current(
    plan_path: Path,
    plan: RunPlan,
    root: Path,
    *,
    product_session_id: str,
    map_name: str | None = None,
) -> None:
    record = {
        "schema_version": CURRENT_RUN_SCHEMA,
        "product": plan.product,
        "product_variant": plan.product_variant,
        "env": plan.env,
        "run_plan_path": str(plan_path),
        "committed_at": time.time(),
        "product_session_id": product_session_id,
        "map_name": map_name,
    }
    target = root / CURRENT_RUN_FILE_NAME
    fd, tmp_name = tempfile.mkstemp(prefix=".current.", suffix=".tmp", dir=root)
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as fh:
            json.dump(record, fh, ensure_ascii=False, indent=2)
            fh.write("\n")
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp_path, target)
    finally:
        tmp_path.unlink(missing_ok=True)
