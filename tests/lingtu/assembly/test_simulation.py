from __future__ import annotations

import ast
import json
from pathlib import Path
from typing import Any

import pytest
from sim.catalog import CatalogResolver

from lingtu.assembly.compile_plan import compile_run_plan
from lingtu.assembly.config.product import resolve_product_host_runtime
from lingtu.assembly.config.simulation import compile_simulation_snapshot
from lingtu.run_plan import RunPlan

pytestmark = pytest.mark.usefixtures("allow_unbuilt_process_artifacts")

REPO_ROOT = Path(__file__).resolve().parents[3]
SESSION_SOURCE = "sim/sessions/examples/thunder_omni_contract/session.yaml"
SCENARIO_SESSION_SOURCE = "sim/sessions/examples/open_field_pedestrian_crossing/session.yaml"
SIMULATION_SCHEMA = "lingtu.run_plan.simulation.v1"
REAL_ROBOT = "unitree/go2"
SIM_ROBOT = "doso/thunder_v4"


def test_assembly_does_not_reauthor_catalog_generation_fields() -> None:
    assembly_source = REPO_ROOT / "src" / "lingtu" / "assembly" / "config" / "simulation.py"
    tree = ast.parse(assembly_source.read_text(encoding="utf-8"))
    string_literals = {
        node.value for node in ast.walk(tree) if isinstance(node, ast.Constant) and isinstance(node.value, str)
    }

    assert "model_generation" not in string_literals
    assert "reset_generation" not in string_literals


def _catalog_snapshot(
    session_source: str = SESSION_SOURCE,
) -> dict[str, Any]:
    resolved = CatalogResolver.from_repository(REPO_ROOT).resolve(REPO_ROOT / session_source)
    return {
        "schema": SIMULATION_SCHEMA,
        "session_source": session_source,
        "session": resolved.session,
        "physics_plan": dict(resolved.physics_plan),
        "visual_plan": resolved.visual_plan,
        "sensor_plan": resolved.sensor_plan,
        "control_plan": resolved.control_plan,
        "transport_intent": resolved.transport_intent,
        "scenario_plan": resolved.scenario_plan,
    }


def _compiled_plan(product: str, env: str) -> RunPlan:
    env_config = {"backend": "mujoco"} if env == "sim" else None
    robot = SIM_ROBOT if env == "sim" else REAL_ROBOT
    resolved = resolve_product_host_runtime(
        product,
        env,
        robot=robot,
        env_config=env_config,
    )
    return compile_run_plan(
        resolved.product,
        resolved.env,
        robot=robot,
        env_config=env_config,
    )


def _recreate(
    base: RunPlan,
    *,
    simulation: dict[str, Any],
    env: str | None = None,
    process_control: str | None = None,
    host_config: dict[str, Any] | None = None,
) -> RunPlan:
    return RunPlan.create(
        product=base.product,
        product_variant=base.product_variant,
        env=env or base.env,
        robot=base.robot,
        process_control=process_control or base.process_control,
        modules=base.modules,
        processes=base.processes,
        available_processes=base.available_processes,
        support_processes=base.support_processes,
        stop_before_start=base.stop_before_start,
        required_topics=base.required_topics,
        required_capabilities=base.required_capabilities,
        critical_modules=base.critical_modules,
        route_contract=base.route_contract,
        host_config=host_config or base.host_config,
        lifecycle=base.lifecycle,
        process_environment=base.process_environment,
        native_nav=base.native_nav,
        parameters=base.parameters,
        simulation=simulation,
    )


def _snapshot_plan() -> RunPlan:
    return _recreate(_compiled_plan("nav", "sim"), simulation=_catalog_snapshot())


def test_actual_catalog_snapshot_roundtrips_through_run_plan() -> None:
    plan = _snapshot_plan()

    restored = RunPlan.from_dict(plan.as_dict())

    assert restored == plan
    assert restored.simulation == _catalog_snapshot()
    assert restored.as_dict()["launch"]["simulation"] == plan.simulation


def test_explicit_stair_session_is_resolved_with_real_policy_bindings(tmp_path: Path) -> None:
    from sim.runtime.control.plan import load_control_plan

    source = "sim/sessions/examples/thunderv4_stairs/session.yaml"
    plan = compile_run_plan("nav", "sim", robot=SIM_ROBOT, env_config={
        "backend": "mujoco", "localization": "truth", "session": source,
    })
    assert plan.simulation["session_source"] == source
    assert plan.simulation["session"]["world"] == "stair_showcase@1.0.0"
    saved = tmp_path / "control.json"
    saved.write_text(json.dumps(plan.simulation["control_plan"]), encoding="utf-8")
    policy = load_control_plan(saved).controllers[0].policy
    assert policy.artifact.endswith("policy_locomotion_v0_0_14k_m1251.onnx")
    assert policy.manifest.endswith("policy_v0_0_14k_m1251_manifest.json")
    assert policy.profiles["stairs_up"] == {"artifact": policy.artifact, "manifest": policy.manifest}
    assert policy.profiles["stairs_down"] == policy.profiles["stairs_up"]
    assert RunPlan.from_dict(plan.as_dict()) == plan


def test_sim_session_cannot_change_real_platform_selection() -> None:
    with pytest.raises(ValueError, match=r"real Env does not accept env_config\.session"):
        compile_run_plan("nav", "real", robot=REAL_ROBOT, env_config={
            "session": "sim/sessions/examples/thunderv4_stairs/session.yaml",
        })


def test_assembly_compiles_complete_catalog_bundle_without_runtime_generation() -> None:
    snapshot = compile_simulation_snapshot(
        env="sim",
        robot=SIM_ROBOT,
        process_control="subprocess",
        backend="mujoco",
        implementation={
            "presets": {
                SIM_ROBOT: {"default": SESSION_SOURCE},
            }
        },
        repository_root=REPO_ROOT,
    )

    assert snapshot == _catalog_snapshot()
    session_id = snapshot["session"]["session_id"]
    for field in ("physics_plan", "visual_plan", "sensor_plan", "control_plan", "transport_intent"):
        assert snapshot[field]["session_id"] == session_id
    assert "model_generation" not in snapshot["physics_plan"]
    assert "reset_generation" not in snapshot["physics_plan"]
    assert snapshot["scenario_plan"] is None


@pytest.mark.parametrize("viewer", [False, True])
def test_simulation_viewer_changes_only_the_runtime_mode(viewer: bool) -> None:
    source = "sim/sessions/products/doso/thunder_v4/nav.yaml"
    snapshot = compile_simulation_snapshot(
        env="sim",
        robot=SIM_ROBOT,
        process_control="subprocess",
        backend="mujoco",
        implementation={
            "presets": {
                SIM_ROBOT: {"default": source},
            }
        },
        repository_root=REPO_ROOT,
        viewer=viewer,
    )

    expected = _catalog_snapshot(source)
    expected["session"]["runtime"]["mode"] = "preview" if viewer else "headless"
    assert snapshot == expected


def test_simulation_preset_is_selected_by_robot_then_product() -> None:
    snapshot = compile_simulation_snapshot(
        env="sim",
        robot=SIM_ROBOT,
        process_control="subprocess",
        backend="mujoco",
        implementation={
            "presets": {
                "unitree/go2": {"default": SCENARIO_SESSION_SOURCE},
                SIM_ROBOT: {
                    "default": SCENARIO_SESSION_SOURCE,
                    "teleop_avoid": SESSION_SOURCE,
                },
            }
        },
        repository_root=REPO_ROOT,
        product="teleop_avoid",
    )

    assert snapshot["session_source"] == SESSION_SOURCE


def test_simulation_reports_missing_robot_preset() -> None:
    with pytest.raises(ValueError, match=r"simulation preset|unitree/go2"):
        compile_simulation_snapshot(
            env="sim",
            robot="unitree/go2",
            process_control="subprocess",
            backend="mujoco",
            implementation={
                "presets": {
                    SIM_ROBOT: {"default": SESSION_SOURCE},
                }
            },
            repository_root=REPO_ROOT,
        )


def test_scenario_bundle_generation_identity_roundtrips() -> None:
    snapshot = _catalog_snapshot(SCENARIO_SESSION_SOURCE)
    plan = _recreate(_compiled_plan("nav", "sim"), simulation=snapshot)

    restored = RunPlan.from_dict(plan.as_dict())

    assert restored.simulation == snapshot
    scenario_plan = restored.simulation["scenario_plan"]
    assert scenario_plan["model_generation"] == 0
    assert scenario_plan["reset_generation"] == 0


def test_run_plan_v3_launch_requires_simulation_field() -> None:
    payload = _compiled_plan("nav", "real").as_dict()
    payload["launch"].pop("simulation")

    with pytest.raises(ValueError, match="simulation"):
        RunPlan.from_dict(payload)


def test_real_run_plan_rejects_nonempty_simulation_snapshot() -> None:
    with pytest.raises(ValueError, match="env=sim"):
        _recreate(_compiled_plan("nav", "real"), simulation=_catalog_snapshot())


def test_formal_mujoco_subprocess_requires_simulation_snapshot() -> None:
    base = _compiled_plan("nav", "sim")

    with pytest.raises(ValueError, match="simulation"):
        _recreate(base, process_control="subprocess", simulation={})


def test_sim_subprocess_requires_snapshot_without_private_host_backend() -> None:
    base = _compiled_plan("nav", "sim")

    with pytest.raises(ValueError, match=r"launch\.simulation"):
        _recreate(
            base,
            process_control="subprocess",
            simulation={},
            host_config=base.host_config,
        )


def test_deserialized_sim_subprocess_cannot_bypass_snapshot_with_host_tamper() -> None:
    base = _compiled_plan("nav", "sim")
    payload = base.as_dict()
    payload["launch"]["controller"] = "subprocess"
    payload["launch"]["simulation"] = {}
    with pytest.raises(ValueError, match=r"launch\.simulation"):
        RunPlan.from_dict(payload)


def test_simulation_snapshot_rejects_unknown_fields_and_unsafe_source() -> None:
    base = _compiled_plan("nav", "sim")
    snapshot = _catalog_snapshot()
    snapshot["extra"] = True
    with pytest.raises(ValueError, match="unsupported fields"):
        _recreate(base, simulation=snapshot)

    snapshot = _catalog_snapshot()
    snapshot["session_source"] = "../session.yaml"
    with pytest.raises(ValueError, match="session_source"):
        _recreate(base, simulation=snapshot)


def test_simulation_snapshot_rejects_session_id_mismatch() -> None:
    snapshot = _catalog_snapshot()
    snapshot["physics_plan"]["session_id"] = "other"

    with pytest.raises(ValueError, match="session_id"):
        _recreate(_compiled_plan("nav", "sim"), simulation=snapshot)


def test_session_change_is_preserved_by_run_plan_parser() -> None:
    plan = _snapshot_plan()
    payload = plan.as_dict()
    payload["launch"]["simulation"]["session"]["seed"] += 1

    changed = RunPlan.from_dict(payload)
    assert changed.simulation["session"]["seed"] == plan.simulation["session"]["seed"] + 1


def test_physics_plan_schema_excludes_runtime_generation_fields() -> None:
    schema = json.loads((REPO_ROOT / "sim/contracts/schemas/physics-plan.v1.json").read_text(encoding="utf-8"))

    assert "model_generation" not in schema["required"]
    assert "reset_generation" not in schema["required"]
    assert "model_generation" not in schema["properties"]
    assert "reset_generation" not in schema["properties"]


@pytest.mark.parametrize(
    ("field", "path", "value"),
    (
        ("visual_plan", ("coordinate_system", "position_scale"), 101.0),
        ("sensor_plan", ("backends", "physics"), "other"),
        (
            "control_plan",
            ("stale_stop_authority", "safe_stop_on_stale"),
            False,
        ),
        (
            "transport_intent",
            ("allocation_boundary", "runtime_values_external"),
            False,
        ),
    ),
)
def test_complete_bundle_change_is_preserved_by_run_plan_parser(
    field: str,
    path: tuple[str, ...],
    value: object,
) -> None:
    payload = _snapshot_plan().as_dict()
    target = payload["launch"]["simulation"][field]
    for component in path[:-1]:
        target = target[component]
    target[path[-1]] = value

    changed = RunPlan.from_dict(payload)
    target = changed.simulation[field]
    for component in path:
        target = target[component]
    assert target == value
