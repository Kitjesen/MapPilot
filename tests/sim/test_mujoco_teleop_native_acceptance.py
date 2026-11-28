
from __future__ import annotations

import inspect
import json
import os
import shutil
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest
from sim.scripts.mujoco import teleop_native_acceptance as acceptance


def _platform_os(name: str) -> SimpleNamespace:
    platform_os = SimpleNamespace(**vars(os))
    platform_os.name = name
    return platform_os


def _valid_case() -> dict:
    status = {
        "snapshot_written_at_s": 10.0,
        "final_cmd_vel": {"vx": 0.0, "vy": 0.0, "wz": 0.0},
    }
    return {
        "startup_ok": True,
        "physical_arm": {"ok": True, "reason": "physical_arm_acknowledged"},
        "forbidden_goal": {"returncode": 1, "stderr": "goal rejected: control_mode_teleop"},
        "operator_motion": {
            "returncode": 0,
            "events": [{"action": action, "accepted": True} for action in ("claim", "sample", "hold", "release")],
        },
        "stop": {"returncode": 0, "stdout": "accepted stop: test"},
        "post_stop_samples": [dict(status, snapshot_written_at_s=10.0 + index) for index in range(4)],
        "sensor_report": {
            "ok": True,
            "command_source": "dds",
            "policy_loaded": True,
            "external_arm": {"acknowledged": True, "scenario": "teleop"},
            "motion": {"sim_path_length_xy_m": 0.3},
            "cmd_vel": {
                "driver_ready": False,
                "driver_ready_observed": True,
                "accepted_sequence": 0,


                "nonzero_samples": 8,
                "stopped_evidence": {
                    "bridge_boot_id": "a" * 32,
                    "controller_boot_id": "b" * 32,
                    "bridge_command_seq": 9,
                    "applied_step_seq": 10,
                    "kind": "deactivate_zero",
                },
                "process_cleanup": {"clean": True},
            },
        },
        "process_cleanup": [
            {"name": "navigation", "clean": True},
            {"name": "sensor", "clean": True},
        ],
    }


def test_manifest_is_pure_teleop_and_component_scoped() -> None:
    manifest = json.loads(acceptance.DEFAULT_MANIFEST.read_text(encoding="utf-8"))

    assert acceptance._contract_evidence(manifest)["ok"] is True
    assert manifest["acceptance_scope"]["coverage"] == "component"
    assert "exact ProductControl RunPlan process realization" in manifest["acceptance_scope"]["excluded_claims"]
    assert set(manifest["binaries"]) == set(acceptance.REQUIRED_BINARIES)
    assert "slam" not in manifest
    assert "traversability" not in manifest
    assert manifest["contracts"]["driver_state"] == "rt/driver/control_state"
    assert "driver_ack" not in manifest["contracts"]


@pytest.mark.parametrize("value", ["-1", "233", "not-an-integer"])
def test_cli_rejects_unusable_dds_domain(value: str) -> None:
    with pytest.raises(SystemExit):
        acceptance.build_parser().parse_args(["--domain-id", value])


@pytest.mark.parametrize("value", ["nan", "inf", "-inf", "0", "-0.1"])
def test_parser_rejects_non_finite_or_non_positive_motion_threshold(value: str) -> None:
    with pytest.raises(SystemExit):
        acceptance.build_parser().parse_args(["--min-motion-m", value])


def test_operator_motion_events_are_parsed_before_bounded_output_truncation(
    monkeypatch,
) -> None:
    event = (
        "LT_OPERATOR_MOTION_EVENT_V1 action=claim accepted=true source_id=test "
        "source_epoch=1 source_sequence=1 sample_count=0\n"
    )
    tail = "x" * 9000
    monkeypatch.setattr(
        subprocess,
        "run",
        lambda *_args, **_kwargs: SimpleNamespace(
            returncode=0,
            stdout=event + tail,
            stderr="",
        ),
    )

    result = acceptance._run_native_command(
        ["trusted-native-command"],
        {},
        timeout_s=1.0,
    )

    assert [item["action"] for item in result["events"]] == ["claim"]
    assert result["output_truncated"] is True
    assert len(result["stdout"]) < 8100


def test_windows_native_library_path_uses_only_pinned_binary_directories(
    tmp_path: Path,
    monkeypatch,
) -> None:
    nav_dir = tmp_path / "nav"
    bridge_dir = tmp_path / "bridge"
    nav_dir.mkdir()
    bridge_dir.mkdir()
    binaries = {
        "navigation": nav_dir / "navd.exe",
        "driver_bridge": bridge_dir / "bridge.exe",
    }
    monkeypatch.setattr(acceptance, "os", _platform_os("nt"))

    evidence = acceptance._native_library_evidence(binaries)
    environment = acceptance._process_environment({"IDENTITY": "x"}, binaries["navigation"])

    assert evidence["ok"] is True
    assert evidence["required"] is False
    assert evidence["runtime_dlls"] == {}
    assert environment["PATH"].split(acceptance.os.pathsep)[0] == str(nav_dir)


def test_nav_runtime_links_static_zenoh_bus() -> None:
    root_cmake = (acceptance.ROOT / "src/nav/cpp/CMakeLists.txt").read_text(encoding="utf-8")
    nav_rt_cargo = (acceptance.ROOT / "src/kernels/nav/nav_rt/Cargo.toml").read_text(
        encoding="utf-8"
    )

    assert not (acceptance.ROOT / "src/nav/cpp/endpoint").exists()
    assert "lingtu_zenoh_bus" in nav_rt_cargo
    assert "CycloneDDS::ddsc" not in root_cmake
    assert "CycloneDDS::ddsc" not in nav_rt_cargo


def test_mujoco_dds_targets_use_an_app_local_runtime_closure() -> None:
    manifest = (acceptance.ROOT / "src/kernels/sim/sim_adapters/Cargo.toml").read_text(
        encoding="utf-8"
    )
    assert not (acceptance.ROOT / "sim/adapters/dds").exists()
    assert 'name = "lingtu_sim_adapters"' in manifest
    assert "lingtu_zenoh_bus" in manifest
    assert "lingtu_motion_core_rs" in manifest

    expected_binaries = (
        "lingtu_mujoco_driver_bridge",
        "lingtu_mujoco_sensor_publisher",
        "lingtu_truth_odom_publisher",
        "lingtu_imu_publisher",
        "lingtu_gnss_publisher",
        "lingtu_mujoco_cmd_vel_tap",
        "sensor_topic_rate_probe",
    )
    for binary in expected_binaries:
        assert f'name = "{binary}"' in manifest

    win_script = (
        acceptance.ROOT / "scripts/build/build_mujoco_native_dds_windows.ps1"
    ).read_text(encoding="utf-8")
    linux_script = (
        acceptance.ROOT / "scripts/build/build_mujoco_native_dds.sh"
    ).read_text(encoding="utf-8")

    for script in (win_script, linux_script):
        assert "lingtu_sim_adapters" in script
        assert "--locked" in script
        assert "cmake" not in script.lower() or "CMAKE_BUILD_TYPE" in script
        assert "ctest" not in script.lower()
        assert "CycloneDDS" not in script
        for binary in expected_binaries:
            assert binary in script

    assert "[Environment]::Is64BitProcess" in win_script
    assert "src\\kernels\\sim\\sim_adapters\\Cargo.toml" in win_script
    assert "build\\windows-native-dds-adapter" in win_script
    assert "cmake" not in win_script.lower()
    assert "src/kernels/sim/sim_adapters/Cargo.toml" in linux_script
    assert "build/mujoco_native_dds" in linux_script


@pytest.mark.skipif(os.name != "nt", reason="Windows PowerShell contract")
@pytest.mark.parametrize(
    ("configuration", "profile_dir", "skip_tests"),
    (
        ("Release", "release", True),
        ("Debug", "debug", False),
    ),
)
def test_windows_adapter_build_stages_pure_rust_binaries(
    tmp_path: Path,
    configuration: str,
    profile_dir: str,
    skip_tests: bool,
) -> None:
    pwsh = shutil.which("pwsh") or shutil.which("powershell")
    if pwsh is None:
        pytest.skip("PowerShell is required for the Windows build-script contract")

    expected_binaries = (
        "lingtu_mujoco_driver_bridge.exe",
        "lingtu_mujoco_sensor_publisher.exe",
        "lingtu_truth_odom_publisher.exe",
        "lingtu_imu_publisher.exe",
        "lingtu_gnss_publisher.exe",
        "lingtu_mujoco_cmd_vel_tap.exe",
        "sensor_topic_rate_probe.exe",
    )
    fake_bin = tmp_path / "fake-bin"
    fake_bin.mkdir()
    cargo_target = tmp_path / "cargo-target"
    profile_output = cargo_target / profile_dir
    profile_output.mkdir(parents=True)
    for binary in expected_binaries:
        (profile_output / binary).write_bytes(b"MZ-fake")

    command_log = tmp_path / "cargo-commands.txt"
    fake_cargo = fake_bin / "cargo.cmd"
    fake_cargo.write_text(
        '@echo off\r\necho %*>>"%LINGTU_FAKE_CARGO_LOG%"\r\nexit /b 0\r\n',
        encoding="ascii",
    )
    build_directory = tmp_path / "staged"
    env = os.environ.copy()
    env["CARGO_TARGET_DIR"] = str(cargo_target)
    env["LINGTU_FAKE_CARGO_LOG"] = str(command_log)

    command = [
        pwsh,
        "-NoProfile",
        "-ExecutionPolicy",
        "Bypass",
        "-File",
        str(acceptance.ROOT / "scripts/build/build_mujoco_native_dds_windows.ps1"),
        "-CargoExecutable",
        str(fake_cargo),
        "-BuildDirectory",
        str(build_directory),
        "-Configuration",
        configuration,
    ]
    if skip_tests:
        command.append("-SkipTests")

    result = subprocess.run(
        command,
        cwd=acceptance.ROOT,
        env=env,
        capture_output=True,
        text=True,
        timeout=30,
        check=False,
    )

    assert result.returncode == 0, result.stderr
    logged = command_log.read_text(encoding="utf-8").splitlines()
    assert len(logged) == (1 if skip_tests else 2)
    assert logged[0].startswith("build ")
    assert ("--release" in logged[0]) is (configuration == "Release")
    assert "--locked" in logged[0]
    assert "--bins" in logged[0]
    assert "sim_adapters" in logged[0]
    if not skip_tests:
        assert logged[1].startswith("test ")
        assert "-p lingtu_sim_adapters" in logged[1]
        assert "--locked" in logged[1]
    staged_dir = build_directory / configuration
    for binary in expected_binaries:
        assert (staged_dir / binary).is_file()
    assert f"Built Windows native MuJoCo DDS adapter in {staged_dir}" in result.stdout


def test_attach_only_case_uses_existing_product_processes(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    calls: list[tuple[str, ...]] = []
    native_calls: list[tuple[tuple[str, ...], float]] = []
    post_stop_timeouts: list[float] = []
    post_stop_boundaries: list[float] = []

    def control(_binary, command, **_kwargs):
        calls.append(tuple(command))
        if command[0] == "goal":
            return {"returncode": 1, "stderr": "goal rejected: control_mode_teleop"}
        return {"returncode": 0, "stdout": "accepted stop: attach-only"}

    monkeypatch.setattr(acceptance.shared, "_run_control", control)

    def run_native(command, _environment, *, timeout_s):
        native_calls.append((tuple(command), float(timeout_s)))
        return {
            "returncode": 0,
            "events": [{"action": action, "accepted": True} for action in ("claim", "sample", "hold", "release")],
        }

    monkeypatch.setattr(acceptance, "_run_native_command", run_native)

    def post_stop_samples(_path, *, after_stamp_s, timeout_s):
        post_stop_boundaries.append(float(after_stamp_s))
        post_stop_timeouts.append(float(timeout_s))
        return [
            {
                "stamp_s": 101.0 + index,
                "final_cmd_vel": {"vx": 0.0, "vy": 0.0, "wz": 0.0},
            }
            for index in range(acceptance.POST_STOP_SAMPLES)
        ]

    monkeypatch.setattr(acceptance, "_post_stop_samples", post_stop_samples)
    monkeypatch.setattr(
        acceptance,
        "_read_json",
        lambda _path: {
            "stamp_s": 90.0,
            "final_cmd_vel": {"vx": 0.1, "vy": 0.0, "wz": 0.0},
        },
    )
    monkeypatch.setattr(acceptance.time, "time", lambda: 100.0)
    args = SimpleNamespace(
        domain_id=231,
        command_vx=0.18,
        duration_s=16.0,
        min_motion_m=0.15,
    )
    plan = SimpleNamespace(
        product="teleop",
        native_process_environment={},
        processes=(
            SimpleNamespace(
                name="nav_runtime",
                command=SimpleNamespace(argv=("navd", "--status-s", "1")),
            ),
        ),
    )

    result = acceptance.run_attached(
        plan=plan,
        run_plan_path=tmp_path / "plan.json",
        product_session_id="a" * 32,
        prepared={
            "binaries": {"navigation_control": tmp_path / "navctl.exe"},
        },
        args=args,
    )

    assert result["ok"] is True
    assert [command[0] for command in calls] == ["goal", "stop"]
    assert native_calls[0][0][native_calls[0][0].index("--duration-s") + 1] == "16.0"
    assert native_calls[0][1] >= 22.0
    assert post_stop_boundaries == [100.0]
    assert post_stop_timeouts == [5.5]
    assert result["pre_stop_status_stamp_s"] == 90.0
    assert result["stop_ack_wall_s"] == 100.0
    source = inspect.getsource(acceptance.run_attached)
    assert "ManagedProcess" not in source
    assert "Popen" not in source


def test_post_stop_samples_require_fresh_strictly_increasing_stamps(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    statuses = iter(
        [
            {"stamp_s": 99.0, "final_cmd_vel": {"vx": 0.0, "vy": 0.0, "wz": 0.0}},
            {"final_cmd_vel": {"vx": 0.0, "vy": 0.0, "wz": 0.0}},
            {"stamp_s": 101.0, "final_cmd_vel": {"vx": 0.0, "vy": 0.0, "wz": 0.0}},
            {"stamp_s": 101.0, "final_cmd_vel": {"vx": 0.0, "vy": 0.0, "wz": 0.0}},
            {"stamp_s": 100.5, "final_cmd_vel": {"vx": 0.0, "vy": 0.0, "wz": 0.0}},
            {"stamp_s": 102.0, "final_cmd_vel": {"vx": 0.0, "vy": 0.0, "wz": 0.0}},
            {"stamp_s": 103.0, "final_cmd_vel": {"vx": 0.0, "vy": 0.0, "wz": 0.0}},
            {"stamp_s": 104.0, "final_cmd_vel": {"vx": 0.0, "vy": 0.0, "wz": 0.0}},
        ]
    )
    monotonic = iter([0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9])
    monkeypatch.setattr(acceptance, "_read_json", lambda _path: next(statuses))
    monkeypatch.setattr(acceptance.time, "monotonic", lambda: next(monotonic))
    monkeypatch.setattr(acceptance.time, "sleep", lambda _seconds: None)

    samples = acceptance._post_stop_samples(
        tmp_path / "nav.status.json",
        after_stamp_s=100.0,
        timeout_s=1.0,
    )

    assert [sample["stamp_s"] for sample in samples] == [101.0, 102.0, 103.0, 104.0]


def test_attach_only_evaluation_does_not_count_stale_or_unstamped_zero_samples() -> None:
    zero = {"final_cmd_vel": {"vx": 0.0, "vy": 0.0, "wz": 0.0}}
    case = {
        "forbidden_goal": {
            "returncode": 1,
            "stderr": "goal rejected: control_mode_teleop",
        },
        "operator_motion": {
            "returncode": 0,
            "events": [{"action": action, "accepted": True} for action in ("claim", "sample", "hold", "release")],
        },
        "stop": {"returncode": 0, "stdout": "accepted stop: attach-only"},
        "pre_stop_status_stamp_s": 90.0,
        "stop_ack_wall_s": 100.0,
        "post_stop_not_before_stamp_s": 100.0,
        "post_stop_samples": [
            dict(zero),
            dict(zero, stamp_s=99.0),
            dict(zero, stamp_s=100.0),
            dict(zero, stamp_s=101.0),
        ],
    }

    blockers = acceptance._evaluate_attached_case(case)

    assert "post_stop_status_samples_missing" in blockers

    case["post_stop_samples"] = [dict(zero, stamp_s=101.0 + index) for index in range(acceptance.POST_STOP_SAMPLES)]
    assert acceptance._evaluate_attached_case(case) == []

    case["stop_ack_wall_s"] = 200.0
    blockers = acceptance._evaluate_attached_case(case)
    assert "post_stop_status_samples_missing" in blockers


@pytest.mark.parametrize(
    "argv",
    (
        ("navd",),
        ("navd", "--status-s", "1", "--status-s", "2"),
        ("navd", "--status-s", "nan"),
        ("navd", "--status-s", "60"),
    ),
)
def test_attach_only_rejects_invalid_exact_nav_status_period(
    argv: tuple[str, ...],
) -> None:
    plan = SimpleNamespace(
        processes=(
            SimpleNamespace(
                name="nav_runtime",
                command=SimpleNamespace(argv=argv),
            ),
        ),
    )

    with pytest.raises(ValueError, match="status"):
        acceptance._attached_post_stop_timeout_s(plan)
