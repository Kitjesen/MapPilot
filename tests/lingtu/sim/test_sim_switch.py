from __future__ import annotations

import json
from pathlib import Path

import pytest

from lingtu.assembly.graph import ProcessSpec
from lingtu.assembly.graph.processes import (
    ProcessArtifact,
    ProcessCommand,
    ProcessReadiness,
    ProcessShutdown,
)
from lingtu.control import ProductControl
from lingtu.run_plan import RunPlan
from lingtu.sim.switch import _execute_locked_switch, _load_committed_plan, _plan_switch
from lingtu.switch_contracts import ProcessReport, SwitchFailed, SwitchRequest


def _sim_plan(product: str = "teleop_avoid") -> RunPlan:
    proc = ProcessSpec(
        name="nav",
        manager="direct",
        target="nav_runtime",
        order=20,
        timeout_s=30,
        lifecycle="mode",
        provides=("nav",),
        command=ProcessCommand(
            argv=("python", "src/lingtu/sim/host.py"),
            cwd=".",
            env=(("LINGTU_DDS_DOMAIN_ID", "231"),),
            artifact=ProcessArtifact("src/lingtu/sim/host.py"),
            readiness=ProcessReadiness(kind="process"),
            shutdown=ProcessShutdown(kind="process"),
        ),
    )
    return RunPlan.create(
        product=product,
        product_variant="standard",
        env="sim",
        robot="doso/thunder_v4",
        process_control="subprocess",
        modules=(),
        processes=(proc,),
        available_processes=(proc,),
        stop_before_start=("nav_runtime",),
        required_topics=(),
        required_capabilities=(),
        critical_modules=(),
        process_environment={"LINGTU_DDS_DOMAIN_ID": "231"},
        route_contract="robot",
        host_config={"command_output_mode": "endpoint_only", "hardware_control_boundary": "driver"},
        lifecycle={"product": product, "product_variant": "standard", "session_mode": "idle"},
        native_nav={
            "control_mode": "teleop_avoid",
            "local_planner": "scan",
            "global_planner": "octoplanner3d",
            "publish_cmd_vel": True,
            "check_obstacle": True,
            "use_traversability_cost": False,
            "allow_teleop_takeover": True,
            "teleop_local_planner": True,
        },
        simulation={
            "schema": "lingtu.run_plan.simulation.v1",
            "session_source": "sim/sessions/products/doso/thunder_v4/default.yaml",
            "session": {"session_id": "sim-test-1"},
            "physics_plan": {"session_id": "sim-test-1"},
        },
    )


class _FakeSimRunner:
    def __init__(self, *, apply_ok: bool = True) -> None:
        self.apply_ok = apply_ok
        self.calls: list[tuple[str, str, str]] = []

    def apply(self, run_plan_path: Path, *, product_session_id: str, timeout_s: float | None = None) -> ProcessReport:
        self.calls.append(("apply", run_plan_path.name, product_session_id))
        return ProcessReport(
            product="teleop_avoid",
            env="sim",
            action="apply",
            ok=self.apply_ok,
            status="active" if self.apply_ok else "failed",
            error=None if self.apply_ok else "sim_apply_failed",
            ready={"nav": {"ready": True}} if self.apply_ok else {},
        )

    def quiesce(self, run_plan_path: Path, *, product_session_id: str, timeout_s: float | None = None) -> ProcessReport:
        return self.stop(run_plan_path, product_session_id=product_session_id, timeout_s=timeout_s)

    def stop(self, run_plan_path: Path, *, product_session_id: str, timeout_s: float | None = None) -> ProcessReport:
        self.calls.append(("stop", run_plan_path.name, product_session_id))
        return ProcessReport(
            product="teleop_avoid",
            env="sim",
            action="stop",
            ok=True,
            status="stopped",
            stopped=["nav_runtime"],
        )


def test_plan_switch_dry_run_reports_planned() -> None:
    plan = _sim_plan("teleop_avoid")
    report = _plan_switch(SwitchRequest(target_product="teleop_avoid"), resolved_plan=plan)
    assert report.ok is True
    assert report.dry_run is True
    assert report.status == "planned"
    assert report.phases == ["preflight"]


def test_execute_locked_switch_starts_replaces_and_stops_cleanly(tmp_path: Path) -> None:
    plan = _sim_plan("teleop_avoid")
    runner = _FakeSimRunner()
    first = _execute_locked_switch(
        SwitchRequest(target_product="teleop_avoid"),
        runner=runner,
        environment={},
        state_root=tmp_path.resolve(),
        resolved_plan=plan,
    )
    assert first.ok is True
    assert first.status == "active"
    committed = _load_committed_plan(tmp_path.resolve(), {})
    assert committed is not None
    assert committed.product_session_id == first.product_session_id

    second = _execute_locked_switch(
        SwitchRequest(target_product="teleop_avoid"),
        runner=runner,
        environment={},
        state_root=tmp_path.resolve(),
        resolved_plan=plan,
    )
    assert second.ok is True
    assert second.product_session_id != first.product_session_id
    assert [c[0] for c in runner.calls] == ["apply", "stop", "apply"]

    control = ProductControl(
        robot="doso/thunder_v4",
        env="sim",
        env_config={"backend": "mujoco"},
        simulation_runner=runner,
    )
    stopped = control.down(state_dir=tmp_path.resolve())
    assert stopped["ok"] is True
    assert stopped["action"] == "down"
    assert _load_committed_plan(tmp_path.resolve(), {}) is None


def test_execute_locked_switch_cleans_up_on_apply_failure(tmp_path: Path) -> None:
    plan = _sim_plan("teleop_avoid")
    runner = _FakeSimRunner(apply_ok=False)
    with pytest.raises(SwitchFailed) as exc_info:
        _execute_locked_switch(
            SwitchRequest(target_product="teleop_avoid"),
            runner=runner,
            environment={},
            state_root=tmp_path.resolve(),
            resolved_plan=plan,
        )
    assert exc_info.value.report.status == "failed"
    assert [c[0] for c in runner.calls] == ["apply", "stop"]
    assert not (tmp_path / "current.json").exists()


def test_execute_locked_switch_injects_saved_map_env(tmp_path: Path) -> None:
    plan = _sim_plan("nav")
    runner = _FakeSimRunner()
    report = _execute_locked_switch(
        SwitchRequest(target_product="nav", map_name="factory", initial_pose=(1.0, 2.0, 0.5)),
        runner=runner,
        environment={"NAV_MAP_DIR": "/maps"},
        state_root=tmp_path.resolve(),
        resolved_plan=plan,
    )
    assert report.ok is True
    committed = _load_committed_plan(tmp_path.resolve(), {})
    assert committed is not None
    assert committed.plan.process_environment["LINGTU_SLAM_MAP"] == "/maps/factory/map.pcd"
    assert committed.plan.process_environment["OCTOPLANNER_MAP_PATH"] == "/maps/factory/map.pcd"
    assert committed.plan.process_environment["LINGTU_SLAM_TRACK_INITIAL_X"] == "1"
    current = json.loads((tmp_path / "current.json").read_text(encoding="utf-8"))
    assert current["map_name"] == "factory"
