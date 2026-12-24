from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest

from lingtu.assembly.compile_plan import compile_profile_run_plan, host_builder_from_run_plan
from lingtu.assembly.profiles import load_mode, load_profile
from lingtu.control import ProductControl, main
from lingtu.switch_contracts import ProcessReport


class _StubRunner:
    def __init__(self) -> None:
        self.calls: list[str] = []

    def apply(self, plan, *, dry_run: bool = False) -> ProcessReport:
        self.calls.append(f"apply:{plan.product}")
        return ProcessReport(product=plan.product, env=plan.env, action="apply", dry_run=dry_run, ok=True, status="active")

    def stop(self, plan, *, dry_run: bool = False) -> ProcessReport:
        self.calls.append(f"stop:{plan.product}")
        return ProcessReport(product=plan.product, env=plan.env, action="stop", dry_run=dry_run, ok=True, status="stopped")


def test_profile_and_mode_declarations_load_cleanly() -> None:
    std = load_profile("standard")
    cam = load_profile("camera")
    sem = load_profile("semantic")
    assert std.default_mode == "teleop_avoid"
    assert std.gateway_port == 5050
    assert "camera" not in std.processes
    assert "camera" in cam.processes
    assert "conversation" in std.capabilities
    assert "conversation" in cam.capabilities
    assert "conversation" in sem.capabilities
    assert "semantic" in sem.capabilities
    assert "inspection_evidence" in sem.capabilities
    assert "inspection_evidence_capture_and_result_ack" in sem.capabilities

    for mode_name in ("teleop", "teleop_avoid", "map", "nav", "explore"):
        spec = load_mode(mode_name)
        assert spec.name == mode_name
    assert load_mode("nav").requires_map is True
    assert load_mode("teleop_avoid").teleop_local_planner is True
    assert load_mode("teleop").teleop_local_planner is False
    exp_mode = load_mode("explore")
    assert exp_mode.map_save_allowed is True
    assert exp_mode.slam_mode_with_map == "localization"
    assert exp_mode.map_save_allowed_with_map is False


def test_up_and_down_real_stack_via_product_control(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    runner = _StubRunner()
    monkeypatch.setattr("lingtu.real.switch.stop_native_motion", lambda _env: None)
    control = ProductControl(
        runner=runner,  # type: ignore[arg-type]
        robot="unitree/go2",
        env="real",
        process_env={"LINGTU_SESSION_ROOT": str(tmp_path)},
    )
    up = control.up(profile="standard", state_dir=tmp_path)
    assert up["ok"] is True
    assert up["action"] == "up"
    assert up["profile"] == "standard"
    assert up["mode"] == "teleop_avoid"
    assert runner.calls == ["apply:teleop_avoid"]

    down = control.down(state_dir=tmp_path)
    assert down["ok"] is True
    assert down["action"] == "down"
    assert runner.calls == ["apply:teleop_avoid", "stop:teleop_avoid"]


def test_cli_mode_and_status_use_gateway_http(monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]) -> None:
    seen: list[tuple[str, str, dict[str, Any] | None]] = []

    def fake_request(method: str, path: str, *, body=None, gateway_url=None, timeout_s=10.0):
        seen.append((method, path, dict(body) if body is not None else None))
        if path == "/api/v1/mode":
            return {"mode": "teleop_avoid", "teleop_avoid": True}
        return {"ok": True, "mode": body["mode"], "active_map": body.get("map_name"), "teleop_avoid": True}

    monkeypatch.setattr("lingtu.control._gateway_json_request", fake_request)
    assert main(["mode", "nav", "--map", "plant-a", "--initial-pose", "1", "2", "0.5", "--json"]) == 0
    payload = json.loads(capsys.readouterr().out)
    assert payload["mode"] == "nav"
    assert payload["active_map"] == "plant-a"
    assert seen[0] == (
        "POST",
        "/api/v1/mode/switch",
        {"mode": "nav", "reason": "cli_mode_switch", "map_name": "plant-a", "initial_pose": [1.0, 2.0, 0.5]},
    )

    assert main(["status", "--json"]) == 0
    status = json.loads(capsys.readouterr().out)
    assert status["status"] == "active"
    assert status["mode"] == "teleop_avoid"


@pytest.mark.parametrize("profile", ["standard", "camera", "semantic"])
def test_compile_profile_run_plan_real_includes_full_persistent_stack(profile: str) -> None:
    plan = compile_profile_run_plan(profile, "real", robot="unitree/go2")
    assert plan.product == "teleop_avoid"
    assert plan.product_variant == profile
    assert plan.native_nav["control_mode"] == "teleop_avoid"
    assert plan.native_nav["teleop_local_planner"] is True
    assert plan.lifecycle["slam_mode"] == "odometry"
    # Persistent online stacks leave LINGTU_EXPLORE_ROUTE unset so traversability tracks /maps/state.
    assert "LINGTU_EXPLORE_ROUTE" not in plan.native_process_environment
    assert plan.native_process_environment["LINGTU_EXPLORE_REPLAN_PERIOD_S"] == "1.5"
    assert plan.native_process_environment["LINGTU_NAV_SEGMENT_MAX_DISTANCE_M"] == "12.0"
    assert plan.native_process_environment["LINGTU_NAV_SEGMENT_MAX_WAYPOINTS"] == "128"
    assert plan.native_process_environment["LINGTU_NAV_SEGMENT_RISK_STOP"] == "75.0"
    assert plan.native_process_environment["LINGTU_NAV_SEGMENT_RISK_RESUME"] == "68.0"
    for role in ("lidar", "imu", "slam", "maps", "traversability", "nav", "driver", "explore", "host"):
        assert plan.has_process(role), f"{profile} missing persistent role {role}"
    assert plan.has_process("camera") is (profile in {"camera", "semantic"})
    assert plan.has_process("video") is (profile in {"camera", "semantic"})
    for mod in ("nav.commands", "nav.goals", "GatewayModule", "SlamAdapterModule", "AgentPlannerModule"):
        assert mod in plan.modules
    assert plan.modules.count("AgentPlannerModule") == 1
    assert plan.host_config["enable_conversation"] is True
    assert ("SemanticPlannerModule" in plan.modules) is (profile == "semantic")
    assert ("LLMModule" in plan.modules) is (profile == "semantic")
    assert ("VisualServoModule" in plan.modules) is (profile == "semantic")
    assert ("InspectionEvidenceModule" in plan.modules) is (profile == "semantic")
    assert ("nav.inspection" in plan.modules) is (profile == "semantic")
    assert ("inspection_evidence_capture_and_result_ack" in plan.required_capabilities) is (profile == "semantic")
    if profile == "semantic":
        assert plan.host_config["detector"] == "yolo_trt"
    assert plan.native_process_environment["OMP_NUM_THREADS"] == "1"
    assert plan.native_process_environment["OPENBLAS_NUM_THREADS"] == "1"
    assert plan.native_process_environment["MKL_NUM_THREADS"] == "1"
    assert plan.native_process_environment["LINGTU_SLAM_THREADS"] == "3"
    assert plan.native_process_environment["LINGTU_NAV_THREADS"] == "3"
    assert plan.native_process_environment["LINGTU_MAP_THREADS"] == "2"
    assert plan.native_process_environment["LINGTU_GATEWAY_THREADS"] == "1"
    assert plan.native_process_environment["LINGTU_NAV_SMOOTHER_ENABLED"] == "1"
    assert plan.native_process_environment["LINGTU_MAP_SAVE_PROFILE"] == "native_dds"
    assert "LINGTU_PROFILE" not in plan.native_process_environment
    assert "LINGTU_NAV_LOCAL_PLANNER_THREADS" not in plan.native_process_environment
    builder = host_builder_from_run_plan(plan)
    assert builder.module_names == plan.modules


def test_compile_profile_run_plan_sim_includes_persistent_processes(monkeypatch: pytest.MonkeyPatch) -> None:
    from lingtu.assembly.graph.processes import ProcessArtifact

    monkeypatch.setattr("lingtu.assembly.graph.processes._host_process_platform", lambda: "linux")
    monkeypatch.setattr(
        ProcessArtifact,
        "from_repository_path",
        classmethod(lambda cls, _root, path: cls(path)),
    )
    plan = compile_profile_run_plan("standard", "sim", robot="doso/thunder_v4")
    assert plan.product == "teleop_avoid"
    assert plan.product_variant == "standard"
    assert plan.native_nav["control_mode"] == "teleop_avoid"
    assert plan.native_process_environment["LINGTU_SLAM_MODE"] == "odometry"
    assert "LINGTU_EXPLORE_ROUTE" not in plan.native_process_environment
    assert plan.native_process_environment["LINGTU_EXPLORE_REPLAN_PERIOD_S"] == "1.5"
    assert plan.native_process_environment["LINGTU_NAV_SEGMENT_MAX_DISTANCE_M"] == "12.0"
    assert plan.native_process_environment["LINGTU_NAV_SEGMENT_MAX_WAYPOINTS"] == "128"
    assert plan.native_process_environment["LINGTU_NAV_SEGMENT_RISK_STOP"] == "75.0"
    assert plan.native_process_environment["LINGTU_NAV_SEGMENT_RISK_RESUME"] == "68.0"
    for role in ("lidar", "imu", "slam", "maps", "traversability", "nav", "driver", "explore", "host"):
        assert plan.has_process(role)
    assert "AgentPlannerModule" in plan.modules
    assert plan.host_config["enable_conversation"] is True
    assert host_builder_from_run_plan(plan).module_names == plan.modules


def test_compile_profile_online_stack_preserves_autonomous_scan_vx_ceiling() -> None:
    import copy

    from lingtu.assembly.graph import load_runtime_graph

    graph = load_runtime_graph()
    nav_spec = copy.deepcopy(graph.products["nav"])
    nav_spec["native_nav"]["teleop_max_speed_mps"] = 0.4
    nav_spec["native_nav"]["path_follower_max_speed_mps"] = 1.0
    nav_spec["parameters"].pop("scan_follower.max_vx_mps", None)
    graph.products["nav"] = nav_spec

    plan = compile_profile_run_plan("standard", "real", robot="unitree/go2", graph=graph)
    assert plan.native_nav["control_mode"] == "teleop_avoid"
    assert plan.parameters["scan_follower.max_vx_mps"] == pytest.approx(1.0)


def test_thunder_v4_semantic_profile_selects_bpu_and_camera_rotation() -> None:
    plan = compile_profile_run_plan("semantic", "real", robot="doso/thunder_v4")
    assert plan.host_config["detector"] == "bpu"
    assert "VisualServoModule" in plan.modules
    assert "PerceptionModule" in plan.modules
    builder = host_builder_from_run_plan(plan)
    camera_entry = next(entry for entry in builder._entries if entry.alias == "camera")
    assert camera_entry.config["rotate"] == 0
