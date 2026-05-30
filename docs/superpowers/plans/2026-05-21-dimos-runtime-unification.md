# Dimos-Style Runtime Unification Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make LingTu run more like Dimos: one product task graph, selectable runtime endpoints, uniform replay/simulation/real-robot safety boundaries, and evidence that proves the dataflow actually ran.

**Architecture:** Keep the Module-First algorithm graph unchanged: SLAM/localization feeds canonical `/nav/*` topics, Navigation publishes `global_path`, LocalPlanner publishes `local_path`, PathFollower/CmdVelMux publish `cmd_vel`, and only the runtime endpoint owns the sensor source plus command sink. Add a small runtime run-spec and evidence layer around the existing `runtime_interface.py`, `runtime_endpoint.py`, CLI external launcher path, and gate reports.

**Tech Stack:** Python 3.10, pytest, existing LingTu Module/Blueprint system, existing MuJoCo/Fast-LIO/Gazebo/CMU simulation scripts, no new dependencies.

---

## Execution Status - 2026-05-21

Completed in this implementation slice:
- Runtime run-spec resolver and CLI external-launcher routing.
- First-class `replay` endpoint with `rosbag_fastlio2_replay` data source and simulation contract.
- `switch-plan` dry-run diff for sim/replay/real command-sink boundaries.
- Shared runtime evidence validator and focused tests.
- MuJoCo Fast-LIO live gate runtime evidence output, hardware-safety report, spin-control quality gate, and dynamic-obstacle sweep summary.
- Operator docs for the one-task-plus-one-endpoint model and validation ladder.
- Policy full-stack validation aligned to the production gait speed floor (`0.15 m/s`) so the ONNX gait does not pass tests while only spinning or creeping.

Deferred from this slice:
- `sim/scripts/server_sim_closure.py` still has its existing closure checks. The live MuJoCo gate now emits the shared `runtime_evidence` block, but replacing all duplicate closure checks should be a separate small cleanup after current gate reports are reviewed.
- No commit was made by this slice; commit/push should happen after the user reviews the current diff and accepts the remaining closure-cleanup boundary.

Fresh validation evidence:
- `python -m pytest src/core/tests/test_sim_runtime_compat.py -q` -> 92 passed.
- `python -m pytest src/core/tests/test_cli_no_repl.py src/core/tests/test_profile_graph_snapshots.py src/core/tests/test_ros_frame_and_gazebo_contract.py src/core/tests/test_runtime_switch.py src/core/tests/test_runtime_evidence.py -q` -> 77 passed.
- `python -m py_compile src\core\runtime_evidence.py src\core\runtime_switch.py src\core\runtime_interface.py src\core\blueprints\runtime_endpoint.py src\core\blueprints\simulation_contract.py cli\main.py sim\scripts\mujoco_fastlio2_live_gate.py src\core\tests\test_sim_runtime_compat.py` -> passed.
- `python lingtu.py switch-plan nav nav --endpoint replay` -> target validation ok.
- `python lingtu.py switch-plan sim_mujoco_live explore` -> target validation ok.
- `git diff --check` -> no whitespace errors; Git only reported existing LF-to-CRLF normalization warnings.

---

## Current Gaps

1. `src/core/runtime_interface.py` already defines data-source contracts, but there is no single executable run-spec object that the CLI, gates, and reports all consume.
2. `src/core/blueprints/runtime_endpoint.py` already has Dimos-style endpoint definitions, but `cli/main.py` still assembles external launcher args and env inline.
3. Replay is not a first-class runtime endpoint, even though replay scripts already exist under `sim/scripts/fastlio2_rosbag_replay_gate.py` and `sim/scripts/rosbag_slam_bridge_replay.py`.
4. Runtime evidence is fragmented across `sim/scripts/mujoco_fastlio2_live_gate.py`, `sim/scripts/server_sim_closure.py`, and individual reports.
5. The current gates can prove command/dataflow activity but did not strictly reject visually bad control such as high yaw-per-meter spinning.
6. Dynamic obstacle validation exists, but density/speed sweeps are not yet part of a single endpoint evidence contract.
7. Operator docs mention the contract, but the default mental model is still "many scripts" instead of "one task plus one endpoint".
8. Fast switching between simulation, replay, and real robot is not explicit. Operators can choose profiles/endpoints, but there is no switch manifest, dry-run diff, or hard guard proving that a simulation command sink cannot survive when switching to real hardware, and real hardware settings cannot leak into simulation.

## File Map

- Modify `src/core/blueprints/runtime_endpoint.py`: add `RuntimeRunSpec` and resolver.
- Modify `cli/main.py`: run external endpoints from `RuntimeRunSpec`.
- Modify `src/core/runtime_interface.py`: add replay data-source contract.
- Modify `src/core/blueprints/simulation_contract.py`: add replay simulation/runtime contract.
- Create `src/core/runtime_switch.py`: compare and validate sim/replay/real switch targets.
- Create `src/core/runtime_evidence.py`: shared evidence validator.
- Modify `sim/scripts/mujoco_fastlio2_live_gate.py`: emit unified evidence and control-quality gates.
- Modify `sim/scripts/server_sim_closure.py`: consume unified evidence for closure summaries.
- Modify `src/core/tests/test_profile_graph_snapshots.py`: runtime endpoint and replay contract tests.
- Modify `src/core/tests/test_cli_no_repl.py`: CLI run-spec routing tests.
- Create `src/core/tests/test_runtime_switch.py`: fast switch safety and diff tests.
- Create `src/core/tests/test_runtime_evidence.py`: evidence validator tests.
- Modify `src/core/tests/test_sim_runtime_compat.py`: control-quality and obstacle sweep gate tests.
- Modify `docs/architecture/SIMULATION_INTEGRATION_CONTRACT.md`: operator-facing runtime model.
- Modify `docs/07-testing/ALGORITHM_VALIDATION_FLOW.md`: updated validation flow.

---

### Task 1: Add A Runtime Run Spec

**Files:**
- Modify: `src/core/blueprints/runtime_endpoint.py`
- Modify: `src/core/tests/test_profile_graph_snapshots.py`

- [ ] **Step 1: Write the failing test**

Append this test to `src/core/tests/test_profile_graph_snapshots.py`:

```python
def test_runtime_run_spec_carries_endpoint_command_and_safety_boundary():
    from core.blueprints.profile_graph import resolve_profile_config
    from core.blueprints.runtime_endpoint import resolve_runtime_run_spec

    config = resolve_profile_config("explore", runtime_endpoint="mujoco_live")
    spec = resolve_runtime_run_spec(
        "explore",
        config,
        record=True,
        extra_args=(),
    )

    assert spec.profile == "explore"
    assert spec.endpoint == "mujoco_live"
    assert spec.data_source == "mujoco_fastlio2_live"
    assert spec.runtime_contract == "mujoco_fastlio2_live"
    assert spec.simulation_only is True
    assert spec.command_sink == "mujoco_velocity_adapter"
    assert spec.launcher == "sim/scripts/launch_mujoco_fastlio2_live.sh"
    assert spec.launcher_args == ("video",)
    assert spec.env["LINGTU_PROFILE"] == "explore"
    assert spec.env["LINGTU_ENDPOINT"] == "mujoco_live"
    assert spec.env["LINGTU_DATA_SOURCE"] == "mujoco_fastlio2_live"
    assert spec.env["LINGTU_RUNTIME_CONTRACT"] == "mujoco_fastlio2_live"
    assert spec.as_command() == [
        "bash",
        "sim/scripts/launch_mujoco_fastlio2_live.sh",
        "video",
    ]
```

- [ ] **Step 2: Run the test and confirm it fails for the missing resolver**

Run:

```bash
python -m pytest src/core/tests/test_profile_graph_snapshots.py::test_runtime_run_spec_carries_endpoint_command_and_safety_boundary -q
```

Expected: failure with `ImportError` or `AttributeError` for `resolve_runtime_run_spec`.

- [ ] **Step 3: Implement the run-spec**

Add this to `src/core/blueprints/runtime_endpoint.py`:

```python
from core.runtime_interface import DATA_SOURCE_CONTRACTS


@dataclass(frozen=True)
class RuntimeRunSpec:
    profile: str
    endpoint: str | None
    data_source: str
    runtime_contract: str | None
    robot_preset: str | None
    simulation_only: bool
    command_sink: str
    launcher: str | None
    launcher_args: tuple[str, ...]
    env: Mapping[str, str]

    def as_command(self) -> list[str]:
        if not self.launcher:
            return []
        return ["bash", self.launcher, *self.launcher_args]


def _launcher_args_for_config(
    config: Mapping[str, Any],
    *,
    record: bool,
    extra_args: tuple[str, ...],
) -> tuple[str, ...]:
    if extra_args:
        return extra_args
    if record:
        return tuple(
            config.get("_external_record_args")
            or config.get("_external_default_args")
            or ("gate",)
        )
    return tuple(config.get("_external_default_args") or ("gate",))


def resolve_runtime_run_spec(
    profile: str,
    config: Mapping[str, Any],
    *,
    record: bool = False,
    extra_args: tuple[str, ...] = (),
) -> RuntimeRunSpec:
    data_source_name = str(
        config.get("_endpoint_data_source")
        or config.get("_runtime_contract")
        or profile_data_source_name(profile)
    )
    source = DATA_SOURCE_CONTRACTS[data_source_name]
    endpoint_name = config.get("_runtime_endpoint")
    runtime_contract = config.get("_runtime_contract")
    launcher = config.get("_external_launcher")
    env = {
        "LINGTU_PROFILE": profile,
        "LINGTU_DATA_SOURCE": data_source_name,
    }
    if endpoint_name:
        env["LINGTU_ENDPOINT"] = str(endpoint_name)
    if runtime_contract:
        env["LINGTU_RUNTIME_CONTRACT"] = str(runtime_contract)
    return RuntimeRunSpec(
        profile=profile,
        endpoint=str(endpoint_name) if endpoint_name else None,
        data_source=data_source_name,
        runtime_contract=str(runtime_contract) if runtime_contract else None,
        robot_preset=None,
        simulation_only=source.provider != "hardware",
        command_sink=source.command_sink,
        launcher=str(launcher) if launcher else None,
        launcher_args=_launcher_args_for_config(
            config,
            record=record,
            extra_args=extra_args,
        ),
        env=env,
    )
```

Also add this helper below the existing imports or near the resolver:

```python
def profile_data_source_name(profile: str) -> str:
    from core.runtime_interface import profile_data_source

    return profile_data_source(profile).data_source
```

- [ ] **Step 4: Run the focused test**

Run:

```bash
python -m pytest src/core/tests/test_profile_graph_snapshots.py::test_runtime_run_spec_carries_endpoint_command_and_safety_boundary -q
```

Expected: pass.

- [ ] **Step 5: Commit**

```bash
git add src/core/blueprints/runtime_endpoint.py src/core/tests/test_profile_graph_snapshots.py
git commit -m "Unify runtime launch specs around endpoint contracts"
```

---

### Task 2: Route CLI External Launchers Through The Run Spec

**Files:**
- Modify: `cli/main.py`
- Modify: `src/core/tests/test_cli_no_repl.py`

- [ ] **Step 1: Write the failing CLI test**

Append this test to `src/core/tests/test_cli_no_repl.py`:

```python
def test_external_launcher_uses_runtime_run_spec_env(monkeypatch):
    import subprocess

    import cli.main as main_mod

    captured = {}

    def _fake_run(cmd, *, cwd, env, check):
        captured["cmd"] = cmd
        captured["cwd"] = cwd
        captured["env"] = env
        captured["check"] = check
        return types.SimpleNamespace(returncode=0)

    monkeypatch.setattr(subprocess, "run", _fake_run)
    monkeypatch.setattr(
        sys,
        "argv",
        ["lingtu.py", "explore", "--endpoint", "mujoco_live", "--record"],
    )

    main_mod.main()

    assert captured["cmd"] == [
        "bash",
        "sim/scripts/launch_mujoco_fastlio2_live.sh",
        "video",
    ]
    assert captured["env"]["LINGTU_PROFILE"] == "explore"
    assert captured["env"]["LINGTU_ENDPOINT"] == "mujoco_live"
    assert captured["env"]["LINGTU_DATA_SOURCE"] == "mujoco_fastlio2_live"
    assert captured["env"]["LINGTU_RUNTIME_CONTRACT"] == "mujoco_fastlio2_live"
    assert "LINGTU_COMMAND_SINK" in captured["env"]
    assert captured["env"]["LINGTU_COMMAND_SINK"] == "mujoco_velocity_adapter"
```

- [ ] **Step 2: Run the test and confirm it fails on the missing command sink env**

Run:

```bash
python -m pytest src/core/tests/test_cli_no_repl.py::test_external_launcher_uses_runtime_run_spec_env -q
```

Expected: failure because `LINGTU_COMMAND_SINK` is not set.

- [ ] **Step 3: Modify CLI external launcher path**

In `cli/main.py`, import the resolver inside `_run_external_profile_launcher` and replace the inline launcher/env assembly with:

```python
    from core.blueprints.runtime_endpoint import resolve_runtime_run_spec

    spec = resolve_runtime_run_spec(
        profile_name,
        cfg,
        record=bool(getattr(args, "record", False)),
        extra_args=tuple(args.extra or ()),
    )
    if not spec.launcher:
        raise RuntimeError("external profile missing launcher")
    launcher_path = (repo_root / spec.launcher).resolve()
    if not launcher_path.exists():
        print(f"  {T.red('Error')}: launcher not found: {launcher_path}")
        sys.exit(1)
```

Build the environment from the spec:

```python
    env = os.environ.copy()
    for key, value in spec.env.items():
        env.setdefault(key, value)
    env.setdefault("LINGTU_COMMAND_SINK", spec.command_sink)
    env.setdefault("LINGTU_SIMULATION_ONLY", "1" if spec.simulation_only else "0")
```

Use the spec command:

```python
    command = spec.as_command()
    print(f"  Launcher: {spec.launcher}", flush=True)
    print(f"  Command:  {' '.join(command)}", flush=True)
    proc = subprocess.run(command, cwd=str(repo_root), env=env, check=False)
```

- [ ] **Step 4: Run CLI tests**

Run:

```bash
python -m pytest src/core/tests/test_cli_no_repl.py -q
```

Expected: all existing external launcher tests still pass, including the new command-sink assertion.

- [ ] **Step 5: Commit**

```bash
git add cli/main.py src/core/tests/test_cli_no_repl.py
git commit -m "Route external runtime launches through run specs"
```

---

### Task 3: Make Replay A First-Class Endpoint

**Files:**
- Modify: `src/core/runtime_interface.py`
- Modify: `src/core/blueprints/runtime_endpoint.py`
- Modify: `src/core/blueprints/simulation_contract.py`
- Modify: `src/core/tests/test_profile_graph_snapshots.py`
- Modify: `cli/main.py`

- [ ] **Step 1: Write the failing contract test**

Append this test to `src/core/tests/test_profile_graph_snapshots.py`:

```python
def test_replay_endpoint_is_no_actuation_runtime():
    from core.blueprints.profile_graph import resolve_profile_config
    from core.blueprints.runtime_endpoint import runtime_endpoint, resolve_runtime_run_spec
    from core.runtime_interface import DATA_SOURCE_CONTRACTS

    endpoint = runtime_endpoint("replay")
    config = resolve_profile_config("nav", runtime_endpoint="replay")
    spec = resolve_runtime_run_spec("nav", config, extra_args=("status",))

    assert endpoint.simulation_only is True
    assert endpoint.data_source == "rosbag_fastlio2_replay"
    assert DATA_SOURCE_CONTRACTS["rosbag_fastlio2_replay"].command_sink == "no_actuation_replay_sink"
    assert spec.command_sink == "no_actuation_replay_sink"
    assert spec.as_command() == [
        "bash",
        "sim/scripts/fastlio2_rosbag_replay_gate.py",
        "status",
    ]
```

- [ ] **Step 2: Run the test and confirm it fails because the endpoint is absent**

Run:

```bash
python -m pytest src/core/tests/test_profile_graph_snapshots.py::test_replay_endpoint_is_no_actuation_runtime -q
```

Expected: failure for unknown endpoint `replay`.

- [ ] **Step 3: Add replay data source**

In `src/core/runtime_interface.py`, add a `DATA_SOURCE_CONTRACTS` entry:

```python
    "rosbag_fastlio2_replay": DataSourceContract(
        name="rosbag_fastlio2_replay",
        provider="replay",
        owns=("recorded_lidar_imu", "recorded_slam_outputs", "no_actuation"),
        normalized_outputs=(TOPICS.raw_lidar_points, TOPICS.raw_imu),
        command_sink="no_actuation_replay_sink",
        source_outputs=(TOPICS.raw_lidar_points, TOPICS.raw_imu),
        algorithm_entry_outputs=(TOPICS.odometry, TOPICS.registered_cloud, TOPICS.map_cloud),
        algorithm_context_outputs=(),
        lidar_extrinsic_profile="mujoco_thunder_v3",
        slam_source="fastlio2_replay_or_recorded_slam",
        localization_source="replayed_fastlio2_odometry",
        mapping_source="replayed_fastlio2_map_cloud",
    ),
```

- [ ] **Step 4: Add replay endpoint**

In `src/core/blueprints/runtime_endpoint.py`, add:

```python
    "replay": RuntimeEndpointSpec(
        name="replay",
        description="No-actuation rosbag/log replay endpoint.",
        data_source="rosbag_fastlio2_replay",
        robot_preset="sim_gazebo",
        supported_profiles=("map", "nav", "explore", "tare_explore"),
        simulation_only=True,
        external_launcher="sim/scripts/fastlio2_rosbag_replay_gate.py",
        runtime_contract="rosbag_fastlio2_replay",
        config_overrides=_MUJOCO_LIVE_CONFIG,
        default_actions={
            "map": ("gate",),
            "nav": ("gate",),
            "explore": ("gate",),
            "tare_explore": ("gate",),
        },
        record_actions={
            "map": ("report",),
            "nav": ("report",),
            "explore": ("report",),
            "tare_explore": ("report",),
        },
    ),
```

- [ ] **Step 5: Add replay simulation contract**

In `src/core/blueprints/simulation_contract.py`, add a `SimulationRuntimeContract` for `rosbag_fastlio2_replay`:

```python
    "rosbag_fastlio2_replay": SimulationRuntimeContract(
        name="rosbag_fastlio2_replay",
        provider="replay",
        profile=None,
        world=None,
        launch_script="sim/scripts/fastlio2_rosbag_replay_gate.py",
        rviz_config=None,
        adapter_script="sim/scripts/rosbag_slam_bridge_replay.py",
        data_source_contract="rosbag_fastlio2_replay",
        command_topic="no_actuation_replay_sink",
        canonical_topics=CANONICAL_NAV_TOPICS,
        native_topics=_source_outputs("rosbag_fastlio2_replay"),
        required_runtime_topics=_runtime_topics_for(
            "rosbag_fastlio2_replay",
            TOPICS.global_path,
            TOPICS.local_path,
            TOPICS.cmd_vel,
        ),
        required_path_topics=(TOPICS.global_path, TOPICS.local_path),
        required_slam_topics=(
            *DATA_SOURCE_CONTRACTS["rosbag_fastlio2_replay"].source_outputs,
            "/Odometry",
            "/cloud_map",
        ),
        simulation_only=True,
        contract_role="no_actuation_replay_validation",
        runtime_stage="recorded_sensor_or_slam_replay",
        map_dependency="replayed_same_source_map",
        world_sensor_owner="recorded_log",
        slam_source="fastlio2_replay_or_recorded_slam",
        localization_source="replayed_fastlio2_odometry",
        mapping_source="replayed_fastlio2_map_cloud",
        slam_validated=True,
        requires_live_slam=False,
        requires_saved_map=False,
        cmd_vel_owner="lingtu_cmd_vel_mux_to_no_actuation_sink",
        validated_claims=("same_graph_no_actuation_replay",),
        forbidden_claims=("real_robot_motion", "hardware_command_output"),
    ),
```

- [ ] **Step 6: Update CLI help text**

In `cli/main.py`, add `--endpoint replay` to the runtime endpoint examples:

```text
              --endpoint replay       Run product graph against no-actuation replay logs
```

Add one example:

```text
              python lingtu.py nav --endpoint replay status
```

- [ ] **Step 7: Run contract tests**

Run:

```bash
python -m pytest src/core/tests/test_profile_graph_snapshots.py src/core/tests/test_ros_frame_and_gazebo_contract.py -q
```

Expected: pass.

- [ ] **Step 8: Commit**

```bash
git add src/core/runtime_interface.py src/core/blueprints/runtime_endpoint.py src/core/blueprints/simulation_contract.py src/core/tests/test_profile_graph_snapshots.py cli/main.py
git commit -m "Add no-actuation replay as a runtime endpoint"
```

---

### Task 4: Add Shared Runtime Evidence Validation

**Files:**
- Create: `src/core/runtime_evidence.py`
- Create: `src/core/tests/test_runtime_evidence.py`
- Modify: `sim/scripts/server_sim_closure.py`
- Modify: `sim/scripts/mujoco_fastlio2_live_gate.py`

- [ ] **Step 1: Write the evidence tests**

Create `src/core/tests/test_runtime_evidence.py`:

```python
from core.runtime_evidence import validate_runtime_evidence


def test_runtime_evidence_accepts_safe_simulation_report():
    report = {
        "runtime_contract": {"name": "mujoco_fastlio2_live", "ok": True},
        "simulation_only": True,
        "real_robot_motion": False,
        "cmd_vel_sent_to_hardware": False,
        "outputs": {
            "global_path_count": 2,
            "local_path_count": 3,
            "nav_cmd_vel_nonzero": 12,
        },
        "hardware_safety": {
            "blocked_hardware_nodes": [],
            "unexpected_command_publishers": [],
        },
    }

    result = validate_runtime_evidence(report, expected_contract="mujoco_fastlio2_live")

    assert result.ok is True
    assert result.blockers == ()


def test_runtime_evidence_rejects_hardware_command_in_simulation():
    report = {
        "runtime_contract": {"name": "mujoco_fastlio2_live", "ok": True},
        "simulation_only": True,
        "real_robot_motion": False,
        "cmd_vel_sent_to_hardware": True,
        "outputs": {
            "global_path_count": 2,
            "local_path_count": 3,
            "nav_cmd_vel_nonzero": 12,
        },
        "hardware_safety": {"blocked_hardware_nodes": ["ThunderDriver"]},
    }

    result = validate_runtime_evidence(report, expected_contract="mujoco_fastlio2_live")

    assert result.ok is False
    assert "cmd_vel_sent_to_hardware is not false" in result.blockers
    assert "hardware-looking command subscriber present" in result.blockers
```

- [ ] **Step 2: Run the tests and confirm module import fails**

Run:

```bash
python -m pytest src/core/tests/test_runtime_evidence.py -q
```

Expected: failure because `core.runtime_evidence` does not exist.

- [ ] **Step 3: Implement evidence validator**

Create `src/core/runtime_evidence.py`:

```python
from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping, Sequence


@dataclass(frozen=True)
class RuntimeEvidenceResult:
    ok: bool
    blockers: tuple[str, ...]


def _as_mapping(value: object) -> Mapping[str, object]:
    if isinstance(value, Mapping):
        return value
    return {}


def _positive_int(mapping: Mapping[str, object], key: str) -> bool:
    try:
        return int(mapping.get(key) or 0) > 0
    except (TypeError, ValueError):
        return False


def validate_runtime_evidence(
    report: Mapping[str, object],
    *,
    expected_contract: str,
    require_paths: bool = True,
    require_command: bool = True,
) -> RuntimeEvidenceResult:
    blockers: list[str] = []
    contract = _as_mapping(report.get("runtime_contract"))
    if contract.get("name") != expected_contract:
        blockers.append(f"runtime_contract.name is not {expected_contract}")
    if contract.get("ok") is not True:
        blockers.append("runtime_contract.ok is not true")
    if report.get("simulation_only") is not True:
        blockers.append("simulation_only is not true")
    if report.get("real_robot_motion") is not False:
        blockers.append("real_robot_motion is not false")
    if report.get("cmd_vel_sent_to_hardware") is not False:
        blockers.append("cmd_vel_sent_to_hardware is not false")

    outputs = _as_mapping(report.get("outputs"))
    if require_paths:
        if not _positive_int(outputs, "global_path_count"):
            blockers.append("outputs.global_path_count missing")
        if not _positive_int(outputs, "local_path_count"):
            blockers.append("outputs.local_path_count missing")
    if require_command and not _positive_int(outputs, "nav_cmd_vel_nonzero"):
        blockers.append("outputs.nav_cmd_vel_nonzero missing")

    hardware = _as_mapping(report.get("hardware_safety"))
    blocked_nodes = hardware.get("blocked_hardware_nodes") or ()
    unexpected_publishers = hardware.get("unexpected_command_publishers") or ()
    if isinstance(blocked_nodes, Sequence) and blocked_nodes:
        blockers.append("hardware-looking command subscriber present")
    if isinstance(unexpected_publishers, Sequence) and unexpected_publishers:
        blockers.append("unexpected command publisher present")

    return RuntimeEvidenceResult(ok=not blockers, blockers=tuple(blockers))
```

- [ ] **Step 4: Wire the validator into closure and gate reports**

In `sim/scripts/mujoco_fastlio2_live_gate.py`, after the report has `runtime_contract`, `simulation_only`, `outputs`, and `hardware_safety`, add:

```python
        from core.runtime_evidence import validate_runtime_evidence

        evidence = validate_runtime_evidence(
            report,
            expected_contract=str(report["runtime_contract"]["name"]),
        )
        report["runtime_evidence"] = {
            "ok": evidence.ok,
            "blockers": list(evidence.blockers),
        }
        if not evidence.ok:
            blockers.extend(evidence.blockers)
```

In `sim/scripts/server_sim_closure.py`, replace duplicate simulation/hardware checks in the strict MuJoCo closure path with:

```python
    from core.runtime_evidence import validate_runtime_evidence

    evidence = validate_runtime_evidence(
        report,
        expected_contract="mujoco_fastlio2_live",
    )
    blockers.extend(evidence.blockers)
    runtime_evidence = {"ok": evidence.ok, "blockers": list(evidence.blockers)}
```

- [ ] **Step 5: Run evidence and closure tests**

Run:

```bash
python -m pytest src/core/tests/test_runtime_evidence.py src/core/tests/test_server_sim_closure.py -q
```

Expected: pass.

- [ ] **Step 6: Commit**

```bash
git add src/core/runtime_evidence.py src/core/tests/test_runtime_evidence.py sim/scripts/server_sim_closure.py sim/scripts/mujoco_fastlio2_live_gate.py
git commit -m "Centralize runtime evidence validation"
```

---

### Task 5: Add Sim/Replay/Real Fast Switch Safety

**Files:**
- Create: `src/core/runtime_switch.py`
- Create: `src/core/tests/test_runtime_switch.py`
- Modify: `cli/main.py`
- Modify: `src/core/tests/test_cli_no_repl.py`
- Modify: `docs/architecture/SIMULATION_INTEGRATION_CONTRACT.md`

- [ ] **Step 1: Write the switch safety tests**

Create `src/core/tests/test_runtime_switch.py`:

```python
from core.blueprints.profile_graph import resolve_profile_config
from core.blueprints.runtime_endpoint import resolve_runtime_run_spec
from core.runtime_switch import compare_runtime_switch, validate_runtime_switch


def test_sim_to_real_switch_changes_command_sink_and_robot_boundary():
    sim_cfg = resolve_profile_config("explore", runtime_endpoint="mujoco_live")
    real_cfg = resolve_profile_config("explore")
    sim_spec = resolve_runtime_run_spec("explore", sim_cfg)
    real_spec = resolve_runtime_run_spec("explore", real_cfg)

    diff = compare_runtime_switch(sim_spec, real_spec)

    assert diff["from"]["data_source"] == "mujoco_fastlio2_live"
    assert diff["to"]["data_source"] == "real_s100p"
    assert diff["from"]["command_sink"] == "mujoco_velocity_adapter"
    assert diff["to"]["command_sink"] == "hardware_driver_after_cmd_vel_mux"
    assert "command_sink" in diff["changed"]
    assert "simulation_only" in diff["changed"]


def test_switch_guard_rejects_simulation_target_with_hardware_sink():
    sim_cfg = resolve_profile_config("explore", runtime_endpoint="mujoco_live")
    sim_spec = resolve_runtime_run_spec("explore", sim_cfg)
    bad_spec = sim_spec.__class__(
        **{
            **sim_spec.__dict__,
            "command_sink": "hardware_driver_after_cmd_vel_mux",
        }
    )

    result = validate_runtime_switch(bad_spec)

    assert result.ok is False
    assert "simulation endpoint uses hardware command sink" in result.blockers
```

- [ ] **Step 2: Run the tests and confirm module import fails**

Run:

```bash
python -m pytest src/core/tests/test_runtime_switch.py -q
```

Expected: failure because `core.runtime_switch` does not exist.

- [ ] **Step 3: Implement runtime switch diff and guard**

Create `src/core/runtime_switch.py`:

```python
from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping

from core.blueprints.runtime_endpoint import RuntimeRunSpec


@dataclass(frozen=True)
class RuntimeSwitchValidation:
    ok: bool
    blockers: tuple[str, ...]


def _summary(spec: RuntimeRunSpec) -> dict[str, object]:
    return {
        "profile": spec.profile,
        "endpoint": spec.endpoint or "in_process",
        "data_source": spec.data_source,
        "runtime_contract": spec.runtime_contract,
        "simulation_only": spec.simulation_only,
        "command_sink": spec.command_sink,
        "launcher": spec.launcher,
        "launcher_args": list(spec.launcher_args),
    }


def compare_runtime_switch(
    current: RuntimeRunSpec,
    target: RuntimeRunSpec,
) -> dict[str, object]:
    left = _summary(current)
    right = _summary(target)
    changed = sorted(key for key in left if left.get(key) != right.get(key))
    return {
        "from": left,
        "to": right,
        "changed": changed,
    }


def validate_runtime_switch(spec: RuntimeRunSpec) -> RuntimeSwitchValidation:
    blockers: list[str] = []
    is_hardware_sink = spec.command_sink == "hardware_driver_after_cmd_vel_mux"
    if spec.simulation_only and is_hardware_sink:
        blockers.append("simulation endpoint uses hardware command sink")
    if not spec.simulation_only and spec.command_sink != "hardware_driver_after_cmd_vel_mux":
        blockers.append("real endpoint does not use hardware command sink")
    if spec.simulation_only and spec.env.get("LINGTU_SIMULATION_ONLY") == "0":
        blockers.append("simulation endpoint exports real-mode flag")
    return RuntimeSwitchValidation(ok=not blockers, blockers=tuple(blockers))
```

- [ ] **Step 4: Add CLI dry-run switch output**

In `cli/main.py`, add `switch-plan` to `_SPECIAL_COMMANDS`:

```python
_SPECIAL_COMMANDS = {
    "stop",
    "restart",
    "status",
    "show-config",
    "log",
    "health",
    "doctor",
    "rerun",
    "switch-plan",
}
```

Add this helper:

```python
def _cmd_switch_plan(args: argparse.Namespace) -> None:
    import json

    from core.blueprints.profile_graph import resolve_profile_config
    from core.blueprints.runtime_endpoint import resolve_runtime_run_spec
    from core.runtime_switch import compare_runtime_switch, validate_runtime_switch

    if len(args.extra) < 2:
        print("  Usage: lingtu switch-plan <current-profile> <target-profile> [--endpoint ENDPOINT]")
        sys.exit(1)
    current_profile, target_profile = args.extra[:2]
    current_cfg = resolve_profile_config(current_profile)
    target_cfg = resolve_profile_config(target_profile, runtime_endpoint=args.endpoint)
    current_spec = resolve_runtime_run_spec(current_profile, current_cfg)
    target_spec = resolve_runtime_run_spec(target_profile, target_cfg)
    validation = validate_runtime_switch(target_spec)
    payload = compare_runtime_switch(current_spec, target_spec)
    payload["target_validation"] = {
        "ok": validation.ok,
        "blockers": list(validation.blockers),
    }
    print(json.dumps(payload, ensure_ascii=False, indent=2))
    if not validation.ok:
        sys.exit(2)
```

In `main()`, before `show-config`, add:

```python
    if args.target == "switch-plan":
        _cmd_switch_plan(args)
        return
```

- [ ] **Step 5: Add CLI switch-plan test**

Append to `src/core/tests/test_cli_no_repl.py`:

```python
def test_switch_plan_prints_sim_to_real_boundary(monkeypatch, capsys):
    import cli.main as main_mod

    monkeypatch.setattr(
        sys,
        "argv",
        ["lingtu.py", "switch-plan", "sim_mujoco_live", "explore"],
    )

    main_mod.main()

    out = capsys.readouterr().out
    assert '"data_source": "mujoco_fastlio2_live"' in out
    assert '"data_source": "real_s100p"' in out
    assert '"command_sink": "hardware_driver_after_cmd_vel_mux"' in out
    assert '"ok": true' in out
```

- [ ] **Step 6: Run switch tests**

Run:

```bash
python -m pytest src/core/tests/test_runtime_switch.py src/core/tests/test_cli_no_repl.py::test_switch_plan_prints_sim_to_real_boundary -q
```

Expected: pass.

- [ ] **Step 7: Add operator docs for fast switching**

In `docs/architecture/SIMULATION_INTEGRATION_CONTRACT.md`, add:

```markdown
## Fast Switching Between Sim, Replay, And Real

Fast switch means the task graph stays stable while the endpoint changes. Before
moving from simulation or replay to real hardware, run:

```bash
python lingtu.py switch-plan sim_mujoco_live explore
python lingtu.py switch-plan nav nav --endpoint replay
```

The switch plan must show the changed data source, runtime contract, command
sink, and `simulation_only` flag. Simulation and replay targets must never use
`hardware_driver_after_cmd_vel_mux`; real targets must use it only through
`CmdVelMux`.
```

- [ ] **Step 8: Commit**

```bash
git add src/core/runtime_switch.py src/core/tests/test_runtime_switch.py cli/main.py src/core/tests/test_cli_no_repl.py docs/architecture/SIMULATION_INTEGRATION_CONTRACT.md
git commit -m "Add runtime fast-switch safety checks"
```

---

### Task 6: Add Control-Quality Gates For Spinning And Dynamic Obstacles

**Files:**
- Modify: `sim/scripts/mujoco_fastlio2_live_gate.py`
- Modify: `src/core/tests/test_sim_runtime_compat.py`
- Modify: `sim/scripts/server_sim_closure.py`

- [ ] **Step 1: Write spinning rejection test**

Append this to `src/core/tests/test_sim_runtime_compat.py`:

```python
def test_mujoco_fastlio2_live_gate_rejects_spin_without_translation():
    from sim.scripts.mujoco_fastlio2_live_gate import _control_quality_report

    report = _control_quality_report(
        applied_cmd_stats={
            "linear_distance_integral_m": 1.1,
            "angular_abs_integral_rad": 3.2,
            "max_angular_abs": 0.45,
            "angular_saturation_samples": 80,
            "cmd_samples": 100,
        },
        max_yaw_per_meter=1.2,
        max_angular_saturation_ratio=0.35,
    )

    assert report["ok"] is False
    assert "yaw_per_meter too high" in report["blockers"]
    assert "angular saturation ratio too high" in report["blockers"]
```

- [ ] **Step 2: Write dynamic obstacle sweep acceptance test**

Append this to `src/core/tests/test_sim_runtime_compat.py`:

```python
def test_mujoco_fastlio2_live_gate_summarizes_dynamic_obstacle_sweep_quality():
    from sim.scripts.mujoco_fastlio2_live_gate import _dynamic_obstacle_sweep_quality

    report = _dynamic_obstacle_sweep_quality(
        cases=[
            {"density": 2, "speed_mps": 0.2, "collision": False, "runtime_evidence_ok": True},
            {"density": 6, "speed_mps": 0.5, "collision": False, "runtime_evidence_ok": True},
            {"density": 10, "speed_mps": 0.8, "collision": False, "runtime_evidence_ok": True},
        ],
        required_densities=(2, 6, 10),
        required_speeds=(0.2, 0.5, 0.8),
    )

    assert report["ok"] is True
    assert report["covered_density_count"] == 3
    assert report["covered_speed_count"] == 3
```

- [ ] **Step 3: Run both tests and confirm imports fail**

Run:

```bash
python -m pytest src/core/tests/test_sim_runtime_compat.py::test_mujoco_fastlio2_live_gate_rejects_spin_without_translation src/core/tests/test_sim_runtime_compat.py::test_mujoco_fastlio2_live_gate_summarizes_dynamic_obstacle_sweep_quality -q
```

Expected: failure because helper functions are missing.

- [ ] **Step 4: Implement control quality helpers**

Add to `sim/scripts/mujoco_fastlio2_live_gate.py` near existing report-summary helpers:

```python
def _control_quality_report(
    *,
    applied_cmd_stats: dict[str, float | int],
    max_yaw_per_meter: float,
    max_angular_saturation_ratio: float,
) -> dict[str, object]:
    linear_m = float(applied_cmd_stats.get("linear_distance_integral_m") or 0.0)
    angular_rad = float(applied_cmd_stats.get("angular_abs_integral_rad") or 0.0)
    cmd_samples = int(applied_cmd_stats.get("cmd_samples") or 0)
    sat_samples = int(applied_cmd_stats.get("angular_saturation_samples") or 0)
    yaw_per_meter = angular_rad / max(linear_m, 1e-6)
    saturation_ratio = sat_samples / max(cmd_samples, 1)
    blockers: list[str] = []
    if yaw_per_meter > max_yaw_per_meter:
        blockers.append("yaw_per_meter too high")
    if saturation_ratio > max_angular_saturation_ratio:
        blockers.append("angular saturation ratio too high")
    return {
        "ok": not blockers,
        "blockers": blockers,
        "linear_distance_integral_m": linear_m,
        "angular_abs_integral_rad": angular_rad,
        "yaw_per_meter": yaw_per_meter,
        "angular_saturation_ratio": saturation_ratio,
        "max_yaw_per_meter": max_yaw_per_meter,
        "max_angular_saturation_ratio": max_angular_saturation_ratio,
    }
```

Add:

```python
def _dynamic_obstacle_sweep_quality(
    *,
    cases: list[dict[str, object]],
    required_densities: tuple[int, ...],
    required_speeds: tuple[float, ...],
) -> dict[str, object]:
    blockers: list[str] = []
    passed = [
        case
        for case in cases
        if case.get("collision") is False and case.get("runtime_evidence_ok") is True
    ]
    covered_densities = {int(case["density"]) for case in passed if "density" in case}
    covered_speeds = {round(float(case["speed_mps"]), 3) for case in passed if "speed_mps" in case}
    for density in required_densities:
        if density not in covered_densities:
            blockers.append(f"missing passed density {density}")
    for speed in required_speeds:
        if round(float(speed), 3) not in covered_speeds:
            blockers.append(f"missing passed speed {speed}")
    return {
        "ok": not blockers,
        "blockers": blockers,
        "covered_density_count": len(covered_densities),
        "covered_speed_count": len(covered_speeds),
        "passed_case_count": len(passed),
    }
```

- [ ] **Step 5: Attach control report to runtime report**

Near report assembly in `sim/scripts/mujoco_fastlio2_live_gate.py`, add:

```python
    control_quality = _control_quality_report(
        applied_cmd_stats=applied_cmd_stats,
        max_yaw_per_meter=float(args.max_yaw_per_meter),
        max_angular_saturation_ratio=float(args.max_angular_saturation_ratio),
    )
    report["control_quality"] = control_quality
    if not control_quality["ok"]:
        blockers.extend(control_quality["blockers"])
```

Add parser defaults:

```python
    parser.add_argument("--max-yaw-per-meter", type=float, default=1.2)
    parser.add_argument("--max-angular-saturation-ratio", type=float, default=0.35)
```

- [ ] **Step 6: Run focused tests**

Run:

```bash
python -m pytest src/core/tests/test_sim_runtime_compat.py::test_mujoco_fastlio2_live_gate_rejects_spin_without_translation src/core/tests/test_sim_runtime_compat.py::test_mujoco_fastlio2_live_gate_summarizes_dynamic_obstacle_sweep_quality -q
```

Expected: pass.

- [ ] **Step 7: Run broader simulation compatibility tests**

Run:

```bash
python -m pytest src/core/tests/test_sim_runtime_compat.py -q
```

Expected: pass.

- [ ] **Step 8: Commit**

```bash
git add sim/scripts/mujoco_fastlio2_live_gate.py sim/scripts/server_sim_closure.py src/core/tests/test_sim_runtime_compat.py
git commit -m "Reject unstable control in runtime gates"
```

---

### Task 7: Update Operator Docs Around One Task Plus One Endpoint

**Files:**
- Modify: `docs/architecture/SIMULATION_INTEGRATION_CONTRACT.md`
- Modify: `docs/07-testing/ALGORITHM_VALIDATION_FLOW.md`

- [ ] **Step 1: Add the runtime model section**

In `docs/architecture/SIMULATION_INTEGRATION_CONTRACT.md`, add:

```markdown
## Dimos-Style Operator Model

Use product task plus endpoint as the primary mental model:

```bash
python lingtu.py explore --endpoint mujoco_live --record
python lingtu.py nav --endpoint replay status
python lingtu.py tare_explore --endpoint cmu_unity --record
python lingtu.py nav --robot thunder --dog-host 192.168.66.190
```

The algorithm graph remains the same. The endpoint supplies sensors/state and
owns the command sink. Simulation and replay endpoints must report
`cmd_vel_sent_to_hardware=false`; real endpoints must route commands only
through `CmdVelMux` and the hardware driver.
```

- [ ] **Step 2: Add the validation ladder**

In `docs/07-testing/ALGORITHM_VALIDATION_FLOW.md`, add:

```markdown
## Runtime Validation Ladder

1. Replay endpoint: no actuation, prove the graph consumes recorded
   localization/map data and emits `global_path`, `local_path`, and `cmd_vel`.
2. MuJoCo raw endpoint: raw LiDAR/IMU feed Fast-LIO, then the same graph runs
   navigation and local planning.
3. Dynamic obstacle sweep: run density and speed matrix, reject collisions and
   unstable control.
4. Real S100P dry safety: confirm startup, SLAM health, map source, mux route,
   and no auto-actuation.
5. Real S100P controlled run: operator-enabled actuation only after the above
   evidence passes.
```

- [ ] **Step 3: Check docs for stale script-only framing**

Run:

```bash
rg -n "sim_mujoco_live|launch_mujoco_fastlio2_live|cmd_vel_sent_to_hardware|endpoint replay" docs/architecture/SIMULATION_INTEGRATION_CONTRACT.md docs/07-testing/ALGORITHM_VALIDATION_FLOW.md
```

Expected: docs show endpoint-oriented examples and still mention compatibility scripts only as launchers.

- [ ] **Step 4: Commit**

```bash
git add docs/architecture/SIMULATION_INTEGRATION_CONTRACT.md docs/07-testing/ALGORITHM_VALIDATION_FLOW.md
git commit -m "Document runtime endpoint validation flow"
```

---

### Task 8: Final Verification

**Files:**
- No new source files beyond previous tasks.

- [ ] **Step 1: Run focused contract tests**

```bash
python -m pytest src/core/tests/test_profile_graph_snapshots.py src/core/tests/test_cli_no_repl.py src/core/tests/test_runtime_switch.py src/core/tests/test_runtime_evidence.py -q
```

Expected: pass.

- [ ] **Step 2: Run simulation compatibility tests**

```bash
python -m pytest src/core/tests/test_sim_runtime_compat.py -q
```

Expected: pass.

- [ ] **Step 3: Run core tests**

```bash
python -m pytest src/core/tests/ -q
```

Expected: pass. Existing nanobind reference warnings may print; test exit code must be zero.

- [ ] **Step 4: Smoke check CLI config resolution**

```bash
python lingtu.py show-config explore --endpoint mujoco_live --json
python lingtu.py show-config nav --endpoint replay --json
python lingtu.py switch-plan sim_mujoco_live explore
```

Expected: JSON output contains `_runtime_endpoint`, `_endpoint_data_source`, and no hardware driver for simulation/replay endpoints. The switch plan shows command sink and data-source changes explicitly.

- [ ] **Step 5: Commit final docs or test-only fixes**

```bash
git status --short
git add docs src sim cli
git commit -m "Validate Dimos-style runtime endpoint flow"
```

Use the Lore commit protocol required by `AGENTS.md` for the final commit message.

---

## Acceptance Criteria

- `python lingtu.py explore --endpoint mujoco_live --record` resolves to MuJoCo raw MID-360 + Fast-LIO launcher through `RuntimeRunSpec`.
- `python lingtu.py nav --endpoint replay ...` resolves to a no-actuation replay endpoint.
- Simulation/replay reports include `simulation_only=true`, `real_robot_motion=false`, and `cmd_vel_sent_to_hardware=false`.
- Runtime evidence rejects any simulation/replay report with hardware-looking command subscribers or unexpected command publishers.
- MuJoCo live gates fail when yaw-per-meter or angular saturation exceeds configured limits.
- Dynamic obstacle sweep reports density and speed coverage and fails missing coverage.
- `python lingtu.py switch-plan ...` shows a machine-readable diff for sim/replay/real switches and blocks invalid command-sink combinations.
- Product profiles still do not enable simulation-only bypass flags.
- Real robot profiles still use `ThunderDriver`, `SlamBridgeModule`/real SLAM source, and no auto-actuation on startup.

## Risks And Mitigations

- Risk: adding replay as an endpoint accidentally implies real-robot readiness.
  Mitigation: `command_sink="no_actuation_replay_sink"`, `simulation_only=True`, and forbidden claims in the replay contract.
- Risk: centralizing evidence changes strict gate behavior unexpectedly.
  Mitigation: first add validator tests, then replace duplicate checks one path at a time.
- Risk: yaw-per-meter threshold blocks valid tight-turn inspection routes.
  Mitigation: expose threshold as gate args and report the measured ratio; default threshold rejects the observed bad spin case.
- Risk: endpoint abstraction grows into a second orchestration system.
  Mitigation: keep `RuntimeRunSpec` small and keep Module/Blueprint graph ownership unchanged.

## Self-Review

- Spec coverage: Dimos-style task/endpoint split, replay, simulation safety, live Fast-LIO dataflow, dynamic obstacles, and control-quality validation are each mapped to a task.
- Red-flag scan: every task names concrete files, functions, commands, and expected results.
- Type consistency: `RuntimeRunSpec`, `RuntimeEvidenceResult`, and helper function names are introduced before they are referenced by later tasks.
- Verification coverage: focused tests, full simulation compatibility tests, and core tests are listed with exact commands.
