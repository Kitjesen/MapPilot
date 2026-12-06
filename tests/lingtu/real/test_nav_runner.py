from __future__ import annotations

import os
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from lingtu.assembly.compile_plan import compile_run_plan
from lingtu.assembly.graph import ProcessSpec
from lingtu.real.switch import build_session_environment
from lingtu.run_plan import RunPlan

ROOT = Path(__file__).resolve().parents[3]
DEPLOY = ROOT / "scripts" / "deploy" / "thunder"


@pytest.mark.parametrize(
    ("product", "use_defaults"),
    [("teleop_avoid", False), ("map", False), ("teleop", False), ("teleop", True)],
    ids=["assisted", "map", "manual", "runner-defaults"],
)
@pytest.mark.parametrize("missing_geometry", [False, True], ids=["complete", "missing-geometry"])
def test_nav_runner_consumes_compiled_product_session(
    tmp_path: Path, product: str, use_defaults: bool, missing_geometry: bool
) -> None:
    bash = shutil.which("bash")
    if os.name == "nt":
        git = shutil.which("git")
        bash = str(Path(git).resolve().parents[1] / "bin" / "bash.exe") if git else None
    if not bash or not Path(bash).is_file():
        pytest.skip("The navigation wrapper requires Bash")

    plan = compile_run_plan(product, "real", robot="unitree/go2")
    session_id = "nav-runner-test"
    plan_path = tmp_path / f"plan-{session_id}.json"
    plan.write(plan_path)
    session = build_session_environment(
        run_plan_path=plan_path,
        plan=plan,
        product_session_id=session_id,
    )
    assert "LINGTU_TELEOP_SLOW_DISTANCE_M" not in session
    assert "LINGTU_TELEOP_STOP_DISTANCE_M" not in session

    # Relocate deployment files for isolated test execution.
    runtime_env = DEPLOY / "runtime-env.sh"
    runner = (DEPLOY / "run_nav_dds.sh").read_text(encoding="utf-8").replace(
        "/opt/lingtu/config/thunder-runtime-env.sh",
        shlex.quote(runtime_env.as_posix()),
    )
    script = tmp_path / "run_nav_dds.sh"
    script.write_text(runner, encoding="utf-8", newline="\n")
    endpoint = tmp_path / "navd"
    endpoint.write_text(
        '#!/usr/bin/env bash\nprintf "nav-started:%s %s %s\\n" "$LINGTU_NAV_LOCAL_PLANNER_BACKEND" '
        '"$LINGTU_NAV_CONTROL_MODE" "$LINGTU_TELEOP_LOCAL_PLANNER"\n',
        encoding="utf-8",
        newline="\n",
    )
    endpoint.chmod(0o755)
    session.update(
        {
            "LINGTU_RUN_PLAN": plan_path.as_posix(),
            "LINGTU_SESSION_ROOT": tmp_path.as_posix(),
            "LINGTU_REPO": ROOT.as_posix(),
            "LINGTU_CONFIG_DIR": tmp_path.as_posix(),
            "LINGTU_RUNTIME_ENV_FILE": runtime_env.as_posix(),
            "LINGTU_PYTHON": Path(sys.executable).as_posix(),
            "LINGTU_NAV_DDS_BIN": endpoint.as_posix(),
        }
    )
    if use_defaults:
        del session["LINGTU_NAV_CONTROL_MODE"], session["LINGTU_TELEOP_LOCAL_PLANNER"]
    if missing_geometry:
        del session["LINGTU_NAV_SENSOR_OFFSET_Z_M"]
    environment = {key: value for key, value in os.environ.items() if not key.startswith("LINGTU_")}
    completed = subprocess.run(
        [bash, script.as_posix()],
        env={**environment, **session},
        capture_output=True,
        text=True,
        timeout=15,
        check=False,
    )

    if missing_geometry:
        assert completed.returncode != 0
        assert "Stack config is missing LINGTU_NAV_SENSOR_OFFSET_Z_M" in completed.stderr
        assert "nav-started" not in completed.stdout
    else:
        assert completed.returncode == 0, completed.stderr
        assert completed.stdout.strip() == (
            f"nav-started:{plan.native_nav['local_planner']} {plan.native_nav['control_mode']} "
            f"{int(plan.native_nav['teleop_local_planner'])}"
        )


def test_nav_runner_accepts_pcd_only_localization_session_without_octomap(tmp_path: Path) -> None:
    bash = shutil.which("bash")
    if os.name == "nt":
        git = shutil.which("git")
        bash = str(Path(git).resolve().parents[1] / "bin" / "bash.exe") if git else None
    if not bash or not Path(bash).is_file():
        pytest.skip("The navigation wrapper requires Bash")

    nav_process = ProcessSpec(
        name="nav",
        manager="systemd",
        target="lt-nav.service",
        order=40,
        timeout_s=20,
        lifecycle="mode",
        provides=("nav",),
    )
    plan = RunPlan.create(
        product="nav",
        product_variant="standard",
        env="real",
        robot="unitree/go2",
        process_control="systemd",
        modules=(),
        processes=(nav_process,),
        available_processes=(nav_process,),
        stop_before_start=("lt-nav.service",),
        required_topics=(),
        required_capabilities=("saved_map_relocalization", "octoplanner3d_global_planning"),
        critical_modules=(),
        process_environment={
            "LINGTU_NAV_VEHICLE_LENGTH_M": "0.70",
            "LINGTU_NAV_VEHICLE_WIDTH_M": "0.45",
            "LINGTU_NAV_SENSOR_OFFSET_X_M": "0.28",
            "LINGTU_NAV_SENSOR_OFFSET_Y_M": "0.0",
            "LINGTU_NAV_SENSOR_OFFSET_Z_M": "0.18",
        },
        route_contract="robot",
        host_config={
            "_endpoint_transport": "dds",
            "_endpoint_contract": "field_dds_v1",
            "command_output_mode": "endpoint_only",
            "hardware_control_boundary": "driver",
        },
        lifecycle={
            "product": "nav",
            "product_variant": "standard",
            "label": "Nav",
            "session_mode": "navigating",
            "native_control_mode": "autonomy",
            "slam_mode": "localization",
            "requires_map": True,
            "switch_policy": "cold_restart",
            "default_for_session_mode": True,
            "online_hot_switch_supported": False,
        },
        native_nav={
            "control_mode": "autonomy",
            "global_planner": "octoplanner3d",
            "local_planner": "scan",
            "publish_cmd_vel": True,
            "check_obstacle": True,
            "use_traversability_cost": False,
            "allow_teleop_takeover": True,
            "teleop_local_planner": True,
        },
    )
    session_id = "nav-runner-pcd-only"
    plan_path = tmp_path / f"plan-{session_id}.json"
    plan.write(plan_path)
    session = build_session_environment(
        run_plan_path=plan_path,
        plan=plan,
        product_session_id=session_id,
    )
    session["LINGTU_SLAM_MODE"] = "localization"
    session["LINGTU_SLAM_MAP"] = "/maps/plant-a/map.pcd"
    session["OCTOPLANNER_MAP_PATH"] = "/maps/plant-a/map.pcd"
    assert session["LINGTU_SLAM_MAP"] == "/maps/plant-a/map.pcd"
    assert session["OCTOPLANNER_MAP_PATH"] == "/maps/plant-a/map.pcd"

    runtime_env = DEPLOY / "runtime-env.sh"
    runner = (DEPLOY / "run_nav_dds.sh").read_text(encoding="utf-8").replace(
        "/opt/lingtu/config/thunder-runtime-env.sh",
        shlex.quote(runtime_env.as_posix()),
    )
    script = tmp_path / "run_nav_dds.sh"
    script.write_text(runner, encoding="utf-8", newline="\n")
    endpoint = tmp_path / "navd"
    endpoint.write_text(
        '#!/usr/bin/env bash\nprintf "nav-started:%s:%s:%s\\n" "$LINGTU_NAV_LOCAL_PLANNER_BACKEND" "$OCTOPLANNER_MAP_PATH" "$LINGTU_SLAM_MAP"\n',
        encoding="utf-8",
        newline="\n",
    )
    endpoint.chmod(0o755)
    session.update(
        {
            "LINGTU_RUN_PLAN": plan_path.as_posix(),
            "LINGTU_SESSION_ROOT": tmp_path.as_posix(),
            "LINGTU_REPO": ROOT.as_posix(),
            "LINGTU_CONFIG_DIR": tmp_path.as_posix(),
            "LINGTU_RUNTIME_ENV_FILE": runtime_env.as_posix(),
            "LINGTU_PYTHON": Path(sys.executable).as_posix(),
            "LINGTU_NAV_DDS_BIN": endpoint.as_posix(),
        }
    )
    environment = {key: value for key, value in os.environ.items() if not key.startswith("LINGTU_")}
    completed = subprocess.run(
        [bash, script.as_posix()],
        env={**environment, **session},
        capture_output=True,
        text=True,
        timeout=15,
        check=False,
    )

    assert completed.returncode == 0, completed.stderr
    assert completed.stdout.strip() == "nav-started:scan:/maps/plant-a/map.pcd:/maps/plant-a/map.pcd"
